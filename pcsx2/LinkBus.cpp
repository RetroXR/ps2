/*  PCSX2 - PS2 Emulator for PCs
 *  Copyright (C) 2002-2026  PCSX2 Dev Team
 *
 *  PCSX2 is free software: you can redistribute it and/or modify it under the terms
 *  of the GNU Lesser General Public License as published by the Free Software Found-
 *  ation, either version 3 of the License, or (at your option) any later version.
 *
 *  PCSX2 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 *  without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR
 *  PURPOSE.  See the GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License along with PCSX2.
 *  If not, see <http://www.gnu.org/licenses/>.
 */

/* The frontend's link bus, for every link port of the console. See
 * LinkBus.h.
 *
 * Who runs what:
 *
 *   - retro_run's thread makes every call into the bus. At the start of a
 *     retro_run it makes the frame-start advance, then lets the EE run; while
 *     the EE runs it answers the EE's hand-overs; once the EE has paused
 *     itself at the span's end it makes the frame-end publish.
 *   - The EE meets the bus from an IOP event (fwInterrupt, ethInterrupt),
 *     armed for LinkDeadline(). When the clock has reached a port's grant it
 *     hands an advance over and waits for the answer; when it has reached the
 *     span's end it pauses the VM. What it sends goes into a queue that the
 *     retro_run thread sends before its next advance, stamped no earlier
 *     than the promise already published, and what comes in is queued for it
 *     by the retro_run thread after every advance, to be taken at its
 *     landing tick.
 *
 * The EE is paused or waiting on a hand-over whenever retro_run's thread
 * touches anything here, so the queues need no lock of their own: the
 * hand-over's lock orders them, and a pause orders them at a frame edge. */

#include <stdlib.h>
#include <string.h>

#include <deque>
#include <vector>

#include <libretro.h>
#include <retro_atomic.h>
#include <rthreads/rthreads.h>

#include "common/Pcsx2Defs.h"
#include "R3000A.h"
#include "R5900.h"
#include "SaveState.h"
#include "VMManager.h"
#include "../libretro/audio_queue.h"

#include "LinkBus.h"

extern retro_log_printf_t log_cb;

/* Messages received and not yet taken, a port's limit: past it the newest
 * are dropped, as a full receive buffer drops them. */
#define LINK_INBOX_MAX 4096

static const struct retro_link_port_info link_port_ilink = {
	LINK_PORT_ILINK, RETRO_LINK_PROTOCOL_PS2_ILINK_1394, "i.LINK", LINK_IOP_HZ, 0, 0, 0};
static const struct retro_link_port_info link_port_eth = {
	LINK_PORT_ETH, RETRO_LINK_PROTOCOL_ETHERNET, "Network Adapter", LINK_IOP_HZ, 0,
	RETRO_LINK_PORT_SHARED_MEDIUM, 0};
static const struct retro_link_port_info* const link_port_list[] = {
	&link_port_ilink, &link_port_eth, NULL};

struct link_msg
{
	u64 tick;
	u32 from;
	std::vector<u8> data;
};

struct link_port
{
	const struct retro_link_port_info* info;
	retro_link_port_t* handle;
	bool attached;
	u64 ahead;          /* how far the promise runs ahead of the clock */
	u64 grain;          /* how far each advance asks to run           */
	u64 safe;           /* the promise published                      */
	u64 last_stamp;
	u64 grant;          /* RETRO_LINK_UNBOUNDED, or how far it may run */
	int self;
	unsigned count;
	std::deque<link_msg> inbox;
	std::deque<link_msg> outbox;
	u64 sent, received, dropped;
	void (*hook)(void);
};

static struct
{
	struct retro_link_interface iface;
	bool have;
	link_port port[LINK_PORTS];

	/* The clock, counted on from psxRegs.cycle, which is 32 bits and
	 * wraps: only forward steps are taken. */
	u64 now;
	u32 last_raw;
	bool have_raw;

	/* The span: where this retro_run started and where it ends. */
	u64 frame_start;
	u64 frame_end;
	u32 advances;
	u32 audio_mark;

	/* The hand-over: 0 nothing, 1 posted, 2 answered. */
	slock_t* lock;
	scond_t* cond;
	int ho;
	u64 ho_local;
	retro_atomic_int_t posted;
	void (*wake)(void);
} lk;

/* ---- the thread running the core's entry points ---- */

void LinkInit(bool (*env_cb)(unsigned cmd, void* data))
{
	unsigned p;
	for (p = 0; p < LINK_PORTS; p++)
	{
		lk.port[p].self = -1;
		lk.port[p].grant = RETRO_LINK_UNBOUNDED;
	}
	lk.have = false;
	memset(&lk.iface, 0, sizeof(lk.iface));
	lk.iface.interface_version = RETRO_LINK_INTERFACE_VERSION;
	lk.iface.ports = link_port_list;
	lk.iface.flags = 0;
	if (env_cb(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &lk.iface) && lk.iface.interface_version >= 1)
		lk.have = true;
	if (!lk.lock)
	{
		lk.lock = slock_new();
		lk.cond = scond_new();
	}
}

bool LinkAttach(unsigned port, u64 ahead)
{
	link_port* k;
	const struct retro_link_port_info* const* i;
	if (port >= LINK_PORTS || !lk.have)
		return false;
	k = &lk.port[port];
	if (k->attached)
		return true;
	k->info = NULL;
	for (i = link_port_list; *i; i++)
		if ((*i)->port == port)
			k->info = *i;
	if (!k->info)
		return false;
	k->handle = lk.iface.attach(port, k->info->protocol_id, k->info->clock_rate);
	if (!k->handle)
	{
		if (log_cb)
			log_cb(RETRO_LOG_WARN, "Link: the frontend refused port %u (%s)\n", port, k->info->protocol_id);
		return false;
	}
	if (!LinkPaced())
	{
		/* The first port of a new machine: its IOP counts from zero, and
		 * the clock goes on from where it stands. */
		lk.have_raw = false;
		lk.frame_start = lk.now;
		lk.frame_end = lk.frame_start + LINK_SPAN;
	}
	k->attached = true;
	k->ahead = ahead ? ahead : 1;
	k->grain = k->ahead / 2 ? k->ahead / 2 : 1;
	k->grant = RETRO_LINK_UNBOUNDED;
	k->self = -1;
	k->count = 0;
	k->sent = k->received = k->dropped = 0;
	/* The ticks go on from where the other ports, if any, have them. */
	if (k->safe < lk.frame_start)
		k->safe = lk.frame_start;
	if (k->last_stamp < k->safe)
		k->last_stamp = k->safe;
	if (log_cb)
		log_cb(RETRO_LOG_INFO, "Link: %s attached to port %u\n", k->info->protocol_id, port);
	return true;
}

void LinkDetach(unsigned port)
{
	link_port* k;
	if (port >= LINK_PORTS)
		return;
	k = &lk.port[port];
	if (!k->attached)
		return;
	k->attached = false;
	lk.iface.detach(k->handle);
	k->grant = RETRO_LINK_UNBOUNDED;
	k->self = -1;
	k->count = 0;
	k->inbox.clear();
	k->outbox.clear();
	if (log_cb)
		log_cb(RETRO_LOG_INFO, "Link: %s detached (%llu sent, %llu received, %llu dropped)\n",
			k->info ? k->info->protocol_id : "port", (unsigned long long)k->sent,
			(unsigned long long)k->received, (unsigned long long)k->dropped);
}

bool LinkAttached(unsigned port)
{
	return port < LINK_PORTS && lk.port[port].attached;
}

bool LinkPaced(void)
{
	unsigned p;
	for (p = 0; p < LINK_PORTS; p++)
		if (lk.port[p].attached)
			return true;
	return false;
}

static unsigned link_console = 1;

void LinkSetConsole(unsigned number)
{
	link_console = number >= 1 && number <= 16 ? number : 1;
}

unsigned LinkConsole(void)
{
	return link_console;
}

void LinkSetWake(void (*wake)(void))
{
	lk.wake = wake;
}

/* Sends what the EE queued, then advances every attached port in one
 * call: from `local`, asking for `request`. Then takes in everything
 * the grants made receivable, and reads the membership again. */
static void link_advance(u64 local, u64 request)
{
	struct retro_link_wait w[LINK_PORTS];
	struct retro_link_wait* list[LINK_PORTS];
	unsigned idx[LINK_PORTS];
	unsigned n = 0, p, i;
	u64 earliest = (u64)-1;

	for (p = 0; p < LINK_PORTS; p++)
	{
		link_port* k = &lk.port[p];
		if (!k->attached)
			continue;
		while (!k->outbox.empty())
		{
			const link_msg& m = k->outbox.front();
			if (lk.iface.send_msg(k->handle, m.tick, RETRO_LINK_BROADCAST,
					m.data.empty() ? NULL : m.data.data(), m.data.size()))
				k->sent++;
			k->outbox.pop_front();
		}
		if (k->safe < local + k->ahead)
			k->safe = local + k->ahead;
		if (k->safe < earliest)
			earliest = k->safe;
		w[n].handle = k->handle;
		w[n].local_tick = local;
		w[n].safe_tick = k->safe;
		w[n].request_tick = request;
		w[n].grant = 0;
		w[n].wake_flags = RETRO_LINK_WAKE_MESSAGE;
		list[n] = &w[n];
		idx[n] = p;
		n++;
	}
	if (!n)
		return;
	/* Never past a promise: with one clock for every port the earliest
	 * promise among the entries bounds them all. */
	for (i = 0; i < n; i++)
		if (w[i].request_tick > earliest)
			w[i].request_tick = earliest;

	if (n == 1)
		w[0].grant = lk.iface.advance(w[0].handle, w[0].local_tick, w[0].safe_tick,
			w[0].request_tick, &w[0].wake_flags);
	else
		lk.iface.advance_multi(list, n);
	lk.advances++;

	for (i = 0; i < n; i++)
	{
		link_port* k = &lk.port[idx[i]];
		static u8 buf[RETRO_LINK_MAX_PAYLOAD];
		unsigned count = 0;
		k->grant = w[i].grant;
		k->self = lk.iface.peers(k->handle, &count);
		k->count = k->self < 0 ? 0 : count;
		for (;;)
		{
			u64 tick = 0;
			unsigned from = 0;
			size_t len = sizeof(buf);
			if (!lk.iface.recv_msg(k->handle, &tick, &from, buf, &len))
				break;
			k->received++;
			if (k->inbox.size() >= LINK_INBOX_MAX)
			{
				k->dropped++;
				continue;
			}
			link_msg m;
			m.tick = tick;
			m.from = from;
			m.data.assign(buf, buf + len);
			k->inbox.push_back(std::move(m));
		}
	}
}

/* The request a port at `local` makes: a grain on, never past the span's
 * end. */
static u64 link_request(u64 local)
{
	u64 grain = (u64)-1;
	u64 r;
	unsigned p;
	for (p = 0; p < LINK_PORTS; p++)
		if (lk.port[p].attached && lk.port[p].grain < grain)
			grain = lk.port[p].grain;
	r = local + grain;
	return r < lk.frame_end ? r : lk.frame_end;
}

void LinkFrameStart(void)
{
	if (!LinkPaced())
		return;
	lk.frame_end = lk.frame_start + LINK_SPAN;
	link_advance(lk.frame_start, link_request(lk.frame_start));
}

int LinkRequested(void)
{
	return retro_atomic_load_acquire_int(&lk.posted);
}

void LinkServe(void)
{
	u64 local;
	if (!retro_atomic_load_acquire_int(&lk.posted))
		return;
	slock_lock(lk.lock);
	if (lk.ho != 1)
	{
		slock_unlock(lk.lock);
		return;
	}
	local = lk.ho_local;
	retro_atomic_store_release_int(&lk.posted, 0);
	slock_unlock(lk.lock);

	link_advance(local, link_request(local));

	slock_lock(lk.lock);
	lk.ho = 2;
	scond_signal(lk.cond);
	slock_unlock(lk.lock);
}

void LinkFrameEnd(void)
{
	if (!LinkPaced())
		return;
	/* Asks for nothing: local and request are the span's end, even when
	 * the IOP finished an instruction past it. */
	link_advance(lk.frame_end, lk.frame_end);
	lk.frame_start = lk.frame_end;
}

u32 LinkAudioMark(void)
{
	return lk.audio_mark;
}

/* ---- the EE thread ---- */

u64 LinkClock(void)
{
	const u32 raw = psxRegs.cycle;
	s32 delta;
	if (!lk.have_raw)
	{
		lk.have_raw = true;
		lk.last_raw = raw;
		return lk.now;
	}
	delta = (s32)(raw - lk.last_raw);
	lk.last_raw = raw;
	if (delta > 0)
		lk.now += (u32)delta;
	return lk.now;
}

void LinkClockRebase(void)
{
	lk.have_raw = false;
}

static u64 link_min_grant(void)
{
	u64 g = RETRO_LINK_UNBOUNDED;
	unsigned p;
	for (p = 0; p < LINK_PORTS; p++)
		if (lk.port[p].attached && lk.port[p].grant < g)
			g = lk.port[p].grant;
	return g;
}

u64 LinkDeadline(void)
{
	const u64 g = link_min_grant();
	if (!LinkPaced())
		return (u64)-1;
	return g < lk.frame_end ? g : lk.frame_end;
}

void LinkSetHook(unsigned port, void (*hook)(void))
{
	if (port < LINK_PORTS)
		lk.port[port].hook = hook;
}

u32 LinkAdvances(void)
{
	return lk.advances;
}

/* The EE's side of an advance: the retro_run thread makes it while the EE
 * waits. retro_run waits for the EE in turn, so the wait always ends. */
static void link_hand_over(u64 local)
{
	unsigned p;
	slock_lock(lk.lock);
	lk.ho_local = local;
	lk.ho = 1;
	retro_atomic_store_release_int(&lk.posted, 1);
	slock_unlock(lk.lock);
	if (lk.wake)
		lk.wake();
	slock_lock(lk.lock);
	while (lk.ho != 2)
		scond_wait(lk.cond, lk.lock);
	lk.ho = 0;
	slock_unlock(lk.lock);
	for (p = 0; p < LINK_PORTS; p++)
		if (lk.port[p].attached && lk.port[p].hook)
			lk.port[p].hook();
}

/* The span is over: the IOP gives the rest of its slice back, the EE
 * leaves its loop when this event test is over, and the VM pauses until
 * the next retro_run. */
static void link_span_stop(void)
{
	lk.audio_mark = retro_audio_mark();
	psxRegs.iopBreak += psxRegs.iopCycleEE;
	psxRegs.iopCycleEE = 0;
	Cpu->ExitExecution();
	VMManager::SetPaused(true);
}

bool LinkPoll(void)
{
	u64 now;
	if (!LinkPaced())
		return true;
	now = LinkClock();
	for (;;)
	{
		const u64 g = link_min_grant();
		if (now < g && now < lk.frame_end)
			return true;
		if (g < lk.frame_end)
		{
			/* At or past the grant: stopped there, as far as the bus is
			 * concerned, and asking for more. */
			link_hand_over(g);
			continue;
		}
		link_span_stop();
		return false;
	}
}

int LinkMembership(unsigned port, unsigned* count)
{
	if (!LinkAttached(port))
	{
		if (count)
			*count = 0;
		return -1;
	}
	if (count)
		*count = lk.port[port].count;
	return lk.port[port].self;
}

u64 LinkStampFloor(unsigned port)
{
	u64 t = LinkClock();
	if (port >= LINK_PORTS)
		return t;
	if (t < lk.port[port].safe)
		t = lk.port[port].safe;
	if (t < lk.port[port].last_stamp)
		t = lk.port[port].last_stamp;
	return t;
}

void LinkSend(unsigned port, u64 tick, const void* buf, size_t len)
{
	link_port* k;
	u64 floor;
	if (!LinkAttached(port) || len > RETRO_LINK_MAX_PAYLOAD)
		return;
	k = &lk.port[port];
	floor = LinkStampFloor(port);
	if (tick < floor)
		tick = floor;
	k->last_stamp = tick;
	link_msg m;
	m.tick = tick;
	m.from = 0;
	if (len)
		m.data.assign((const u8*)buf, (const u8*)buf + len);
	k->outbox.push_back(std::move(m));
}

bool LinkPeekIn(unsigned port, u64* tick)
{
	if (port >= LINK_PORTS || lk.port[port].inbox.empty())
		return false;
	if (tick)
		*tick = lk.port[port].inbox.front().tick;
	return true;
}

bool LinkTakeIn(unsigned port, u64* tick, unsigned* from, std::vector<u8>* data)
{
	link_port* k;
	if (port >= LINK_PORTS || lk.port[port].inbox.empty())
		return false;
	k = &lk.port[port];
	link_msg& m = k->inbox.front();
	if (tick)
		*tick = m.tick;
	if (from)
		*from = m.from;
	if (data)
		data->swap(m.data);
	k->inbox.pop_front();
	return true;
}

/* ---- save states ----
 *
 * Where every port stands on the bus: the clock and the span, each port's
 * promise, last stamp, grant and membership, and the messages queued both
 * ways. Ticks are saved as they are: the bus saves its own contents in the
 * same numbering, and the load puts both back together. Which ports are
 * attached is the content's, not the state's. */

#define LINK_STATE_VERSION 1

static bool link_freeze_queue(SaveStateBase* s, std::deque<link_msg>& q)
{
	u32 n = (u32)q.size(), i;
	SaveState_Freeze(s, n);
	if (SaveState_IsLoading(s))
	{
		if ((u64)n * 16 > SaveState_BytesLeft(s))
		{
			s->error = true;
			return false;
		}
		q.clear();
	}
	for (i = 0; i < n; i++)
	{
		link_msg m;
		link_msg& e = SaveState_IsSaving(s) ? q[i] : m;
		u32 len = (u32)e.data.size();
		SaveState_Freeze(s, e.tick);
		SaveState_Freeze(s, e.from);
		SaveState_Freeze(s, len);
		if (len > RETRO_LINK_MAX_PAYLOAD)
		{
			s->error = true;
			return false;
		}
		if (SaveState_IsLoading(s))
			e.data.resize(len);
		if (len)
			SaveState_FreezeMem(s, e.data.data(), (int)len);
		if (SaveState_IsLoading(s))
			q.push_back(std::move(m));
	}
	return SaveState_IsOkay(s);
}

bool linkFreeze(SaveStateBase* s)
{
	u32 version = LINK_STATE_VERSION;
	u32 ports = LINK_PORTS;
	unsigned p;

	/* Optional on a load: a state from before has none, and the ports go
	 * on as they stand. */
	if (SaveState_IsLoading(s) && !SaveState_PeekTag(s, "LinkBus"))
		return SaveState_IsOkay(s);
	if (!SaveState_FreezeTag(s, "LinkBus"))
		return false;
	SaveState_Freeze(s, version);
	SaveState_Freeze(s, ports);
	if (SaveState_IsLoading(s) && (version != LINK_STATE_VERSION || ports != LINK_PORTS))
	{
		if (log_cb)
			log_cb(RETRO_LOG_WARN, "Link: state has version %u with %u ports, not %u with %u\n",
				version, ports, LINK_STATE_VERSION, LINK_PORTS);
		s->error = true;
		return false;
	}

	if (SaveState_IsSaving(s))
		LinkClock();
	SaveState_Freeze(s, lk.now);
	SaveState_Freeze(s, lk.frame_start);
	for (p = 0; p < LINK_PORTS; p++)
	{
		link_port* k = &lk.port[p];
		s32 self = k->self;
		u32 count = k->count;
		SaveState_Freeze(s, k->safe);
		SaveState_Freeze(s, k->last_stamp);
		SaveState_Freeze(s, k->grant);
		SaveState_Freeze(s, self);
		SaveState_Freeze(s, count);
		if (!link_freeze_queue(s, k->inbox) || !link_freeze_queue(s, k->outbox))
			return false;
		if (SaveState_IsLoading(s))
		{
			k->self = self;
			k->count = count;
		}
	}
	if (SaveState_IsLoading(s))
	{
		/* The restored psxRegs.cycle is another counter: count on from it. */
		lk.have_raw = false;
		lk.frame_end = lk.frame_start + LINK_SPAN;
	}
	return SaveState_IsOkay(s);
}
