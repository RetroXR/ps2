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

/* The network adapter's Ethernet cable.
 *
 * The cable is port 1 on the frontend's link bus (LinkBus.h), protocol
 * "ethernet", a shared medium on the IOP's 36.864 MHz: every frame a console
 * puts on the cable reaches every other console on it, as a hub repeats it,
 * and each keeps what is addressed to it, to a group or to everybody. Each
 * frame is stamped on the bus's clock and handed to the SMAP when this
 * console reaches that tick, so what a game hears depends on emulated time
 * and not on how the host's threads happened to run.
 *
 * The pacing is LinkBus's, shared with the i.LINK cable: this port promises a
 * millisecond ahead of itself -- an Ethernet frame carries its own timing and
 * no driver waits on a split transaction -- and the cable's event renews the
 * grants and ends the span when the i.LINK cable is not there to. */

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdint.h>

#include <algorithm>
#include <vector>

#include <libretro.h>

#include "common/Pcsx2Defs.h"
#include "IopHw.h"
#include "R3000A.h"
#include "../LinkBus.h"

#include "DEV9.h"
#include "link_adapter.h"

using namespace PacketReader;
using namespace PacketReader::IP;

/* ---- timing, in IOP cycles (36.864 MHz) ---- */

/* How far ahead of itself each console promises not to originate a frame,
 * which is the longest a frame takes to cross: a millisecond, a long way
 * inside anything a LAN game waits on and short against a frame. */
#define ETH_AHEAD_LINKED  (LINK_IOP_HZ / 1000)

/* ---- frames ---- */

/* The longest frame the SMAP sends, and a tagged one besides; anything longer
 * on the cable is not Ethernet and is dropped. The shortest is what the wire
 * pads every frame to. */
#define ETH_FRAME_MAX     1518
#define ETH_FRAME_MIN     60

/* ---- state ---- */

/* The cable outlives a VM: attach and detach follow the content, the adapter
 * follows the machine. What is on the cable and not yet taken is LinkBus's,
 * and saved with it. */
static struct
{
	bool attached;
	unsigned peers;    /* consoles on the bus, this one included; 0 alone */

	/* This console's address on the cable: the adapter's MAC, and the IP its
	 * DHCP is answered with. */
	u8 mac[6];

	u64 sent, received, filtered;
} eth;

/* LRPS2_ETH_PCAP=<path>: every frame this console puts on or takes off the
 * cable, in a capture file a packet analyser opens -- <path>.<MAC tail>.pcap,
 * one per console. Stamped with the bus's clock, not the host's. */
static FILE* eth_pcap;

static void eth_pcap_open(void)
{
	const char* base = getenv("LRPS2_ETH_PCAP");
	char path[1024];
	if (!base || eth_pcap)
		return;
	snprintf(path, sizeof(path), "%s.%02x%02x%02x.pcap", base, eth.mac[3], eth.mac[4], eth.mac[5]);
	eth_pcap = fopen(path, "wb");
	if (eth_pcap)
	{
		/* Classic pcap, microseconds, Ethernet. */
		const u32 hdr[6] = {0xa1b2c3d4u, 0x00040002u, 0, 0, 65535, 1};
		fwrite(hdr, sizeof(hdr), 1, eth_pcap);
	}
}

static void eth_pcap_frame(const u8* f, size_t len, u64 tick)
{
	u64 us;
	u32 rec[4];
	if (!eth_pcap)
		return;
	us = tick / (LINK_IOP_HZ / 1000000u);
	rec[0] = (u32)(us / 1000000u);
	rec[1] = (u32)(us % 1000000u);
	rec[2] = rec[3] = (u32)len;
	fwrite(rec, sizeof(rec), 1, eth_pcap);
	fwrite(f, len, 1, eth_pcap);
	fflush(eth_pcap);
}

static void eth_log_frame(const char* what, const u8* f, size_t len, u64 tick)
{
	static int trace = -1;
	eth_pcap_frame(f, len, tick);
	if (trace < 0)
		trace = getenv("LRPS2_ETH_LOG") != NULL;
	if (!trace || !log_cb || len < 14)
		return;
	log_cb(RETRO_LOG_WARN, "Ethernet: %s @%llu %02x:%02x:%02x:%02x:%02x:%02x <- %02x:%02x:%02x:%02x:%02x:%02x type %02x%02x, %u bytes\n",
		what, (unsigned long long)tick, f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9], f[10], f[11],
		f[12], f[13], (unsigned)len);
}

/* ---- the cable ---- */

/* Who is on the cable, as the last advance left it. */
static void eth_refresh_peers(void)
{
	unsigned count = 0;
	const unsigned was = eth.peers;
	const int self = LinkMembership(LINK_PORT_ETH, &count);
	eth.peers = self < 0 || count < 2 ? 0 : count;
	if (eth.peers != was && log_cb)
		log_cb(RETRO_LOG_INFO, "Ethernet: the cable now joins %u console(s)%s\n", eth.peers ? eth.peers : 1,
			eth.peers >= 2 ? "" : " -- nothing on the other end");
}

static void eth_send(const u8* frame, size_t len)
{
	u8 buf[ETH_FRAME_MAX];
	u64 tick;

	if (!eth.attached || len < 14 || len > ETH_FRAME_MAX)
		return;
	/* A frame onto a cable with nobody at the far end goes nowhere, as it
	 * would on a hub with nothing else plugged in. */
	eth_refresh_peers();
	if (eth.peers < 2)
		return;
	memcpy(buf, frame, len);
	if (len < ETH_FRAME_MIN)
	{
		memset(buf + len, 0, ETH_FRAME_MIN - len);
		len = ETH_FRAME_MIN;
	}
	/* Stamped no earlier than the promise last published (LinkSend). */
	tick = LinkStampFloor(LINK_PORT_ETH);
	eth_log_frame("out", buf, len, tick);
	LinkSend(LINK_PORT_ETH, tick, buf, len);
	eth.sent++;
}

/* ---- the cable's event ----
 *
 * The bus's deadline -- a grant to renew or the span's end -- is met here
 * as well as by the i.LINK cable's event, so a console with only this cable
 * attached is paced all the same. Frames that come in wait in LinkBus's
 * queue for the SMAP to take them at their tick (LinkAdapter::recvDue). */

static void eth_schedule(void)
{
	u64 now, next;
	s64 delta;

	if (!eth.attached)
		return;
	now = LinkClock();
	next = LinkDeadline();
	if (next == (u64)-1)
		return;
	delta = next > now ? (s64)(next - now) : 0;
	if (delta < 16)
		delta = 16;
	if (delta > 0x10000000)
		delta = 0x10000000;
	if ((psxRegs.interrupt & (1 << IopEvt_ETH)) &&
	    (s64)(psxRegs.sCycle[IopEvt_ETH] + psxRegs.eCycle[IopEvt_ETH] - psxRegs.cycle) <= delta)
		return;
	PSX_INT(IopEvt_ETH, (s32)delta);
}

/* After any advance, from this event or the i.LINK cable's. */
static void eth_link_hook(void)
{
	eth_schedule();
}

void ethInterrupt(void)
{
	/* Grants renewed, or the span over, in which case the VM pauses here
	 * and this event comes back when it runs again. */
	if (eth.attached)
		LinkPoll();
	eth_schedule();
}

/* The boot's psxReset wipes every pending IOP event, the cable's with it. */
void ETHiopReset(void)
{
	if (!eth.attached)
		return;
	LinkClockRebase();
	eth_schedule();
}

/* ---- attach and detach ---- */

void ETHlinkAttach(void)
{
	unsigned n;
	u64 ahead = ETH_AHEAD_LINKED;
	if (eth.attached)
		return;
	{
		const char* us = getenv("LRPS2_ETH_AHEAD_US");
		const long v = us ? strtol(us, NULL, 10) : 0;
		if (v > 0)
		{
			ahead = (u64)LINK_IOP_HZ * (u64)v / 1000000u;
			if (log_cb)
				log_cb(RETRO_LOG_WARN, "Ethernet: promise %ld us (LRPS2_ETH_AHEAD_US)\n", v);
		}
	}
	if (!LinkAttach(LINK_PORT_ETH, ahead))
		return;
	LinkSetHook(LINK_PORT_ETH, eth_link_hook);
	eth.attached = true;
	eth.peers = 0;
	eth.sent = eth.received = eth.filtered = 0;

	/* A Sony OUI, as the adapter's own default has, and the rest from this
	 * console's number on the link (LinkConsole): the same on every run, and
	 * distinct for every console given a number of its own, where every
	 * console otherwise reads the same EEPROM default and two of them on one
	 * hub would share an address. The tail is also this console's IP,
	 * 10.1.0.<number>. */
	n = LinkConsole();
	eth.mac[0] = 0x00;
	eth.mac[1] = 0x04;
	eth.mac[2] = 0x1f;
	eth.mac[3] = 0x01;
	eth.mac[4] = 0x00;
	eth.mac[5] = (u8)n;
	if (log_cb)
		log_cb(RETRO_LOG_INFO, "Ethernet: cable attached to port %u as %02x:%02x:%02x:%02x:%02x:%02x\n",
			(unsigned)LINK_PORT_ETH, eth.mac[0], eth.mac[1], eth.mac[2], eth.mac[3], eth.mac[4], eth.mac[5]);
	eth_pcap_open();
}

/* retro_unload_game, with the EE paused. */
void ETHlinkDetach(void)
{
	if (!eth.attached)
		return;
	eth.attached = false;
	LinkDetach(LINK_PORT_ETH);
	if (eth_pcap)
	{
		fclose(eth_pcap);
		eth_pcap = NULL;
	}
	if (log_cb)
		log_cb(RETRO_LOG_INFO, "Ethernet: cable detached (%llu frames sent, %llu received, %llu for other consoles)\n",
			(unsigned long long)eth.sent, (unsigned long long)eth.received, (unsigned long long)eth.filtered);
}

/* ---- the adapter ---- */

LinkAdapter::LinkAdapter()
{
	InitAddresses();
}

void LinkAdapter::InitAddresses()
{
	/* Without a cable the adapter keeps its default MAC; with one, the
	 * console's own. */
	if (eth.attached)
	{
		MAC_Address mac;
		memcpy(mac.bytes, eth.mac, 6);
		SetMACAddress(&mac);
	}

	/* DHCP answered here, inside the console, so no two consoles ever answer
	 * each other and a game set to configure itself gets an address at once.
	 * 10.x.y.z/8, where x.y.z is the tail of the MAC: as distinct as the MACs
	 * are, and all of them one subnet. Nothing at the gateway answers -- there
	 * is no router on a hub -- but a lease with none is one some stacks
	 * refuse. */
	{
		IP_Address ip{{{10, ps2MAC.bytes[3], ps2MAC.bytes[4], ps2MAC.bytes[5]}}};
		IP_Address mask{{{255, 0, 0, 0}}};
		IP_Address gateway{{{10, 0, 0, 1}}};
		InitInternalServer(nullptr, true, ip, mask, gateway);
		if (log_cb)
			log_cb(RETRO_LOG_WARN, "Ethernet: DHCP offers %u.%u.%u.%u/8\n", ip.bytes[0], ip.bytes[1], ip.bytes[2], ip.bytes[3]);
	}
}

void LinkAdapter::reloadSettings()
{
	InitAddresses();
}

bool LinkAdapter::send(NetPacket* pkt)
{
	/* DHCP and DNS for this console are answered inside it, never on the
	 * cable. */
	if (NetAdapter::send(pkt))
		return true;
	if (pkt->size > 0)
		eth_send((const u8*)pkt->buffer, (size_t)pkt->size);
	return true;
}

bool LinkAdapter::recvDue(NetPacket* pkt)
{
	const u64 now = LinkClock();
	u64 tick;
	unsigned from;
	std::vector<u8> data;

	/* A hub repeats every frame to every port; the adapter keeps a frame for
	 * its own address, and any for a group, broadcast among them. */
	while (eth.attached && LinkPeekIn(LINK_PORT_ETH, &tick) && tick <= now)
	{
		LinkTakeIn(LINK_PORT_ETH, &tick, &from, &data);
		if (data.size() < 14 || data.size() > ETH_FRAME_MAX)
			continue;
		if (!(data[0] & 1) && memcmp(data.data(), eth.mac, 6) != 0)
		{
			eth.filtered++;
			continue;
		}
		const size_t len = std::min(data.size(), sizeof(pkt->buffer));
		memcpy(pkt->buffer, data.data(), len);
		pkt->size = (int)len;
		eth_log_frame("in", data.data(), data.size(), tick);
		eth.received++;
		return true;
	}
	return false;
}
