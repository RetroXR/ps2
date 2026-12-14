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

/* The frontend's link bus (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, version 1),
 * shared by the console's link ports: the i.LINK cable (FW.cpp) and the
 * network adapter's Ethernet cable (DEV9/link_eth.cpp).
 *
 * Every port counts ticks of the IOP's nominal clock, so one clock serves
 * them all. While a port is attached each retro_run covers LINK_SPAN ticks
 * of it, ending by emulated time: the EE runs on its own thread and pauses
 * itself at the span's end. Every call into the bus is made on the thread
 * running retro_run: the EE hands its advances over and waits for them,
 * queues what it sends, and takes what it receives from a queue the
 * retro_run thread fills. */

#pragma once

#include <stddef.h>
#include <vector>

#include "common/Pcsx2Types.h"

/* The clock of every port: the IOP's nominal 36.864 MHz. */
#define LINK_IOP_HZ 36864000u
/* Ticks a retro_run covers while a port is attached: 59.94 frames a
 * second, as near as a whole number of ticks comes. */
#define LINK_SPAN   615014u

enum
{
	LINK_PORT_ILINK = 0, /* "ps2-ilink-1394" */
	LINK_PORT_ETH   = 1, /* "ethernet" */
	LINK_PORTS
};

/* ---- the thread running the core's entry points ---- */

/* retro_init: the handshake, with the port list. */
void LinkInit(bool (*env_cb)(unsigned cmd, void* data));
/* retro_load_game: attach a port, promising `ahead` ticks; false when
 * the frontend has no bus or refused. */
bool LinkAttach(unsigned port, u64 ahead);
/* retro_unload_game. */
void LinkDetach(unsigned port);
bool LinkAttached(unsigned port);
/* A port is attached: retro_run covers LINK_SPAN. */
bool LinkPaced(void);
/* This console's number on the link, 1 to 16 (the core option
 * pcsx2_link_console): the i.LINK ID and the adapter's MAC are made from
 * it, so consoles cabled together need numbers of their own. Taken before
 * the ports attach. */
void LinkSetConsole(unsigned number);
unsigned LinkConsole(void);
/* The interface itself, for the Ethernet cable, not yet on this module;
 * NULL without a bus. */
const struct retro_link_interface* LinkInterface(void);

/* retro_run: the frame-start advance, before the EE runs. */
void LinkFrameStart(void);
/* retro_run: answer the EE's hand-over, if one is waiting. */
void LinkServe(void);
/* Nonzero while a hand-over waits. Any thread. */
int LinkRequested(void);
/* retro_run, the EE stopped at the span's end: the frame-end publish. */
void LinkFrameEnd(void);
/* The audio mark at the span's end. */
u32 LinkAudioMark(void);
/* Called by the EE after it posts a hand-over, to wake retro_run's wait. */
void LinkSetWake(void (*wake)(void));

/* ---- the EE thread ---- */

/* Ticks of the IOP's clock, counted on from psxRegs.cycle. */
u64 LinkClock(void);
/* psxRegs.cycle has been reset or loaded: count on from where it stands. */
void LinkClockRebase(void);
/* The next tick at which LinkPoll has work: a grant to renew or the span's
 * end. (u64)-1 for none. */
u64 LinkDeadline(void);
/* Renew grants that have run out, and stop the EE at the span's end.
 * False when it stopped: the caller returns and re-arms its event. */
bool LinkPoll(void);
/* Called on the EE after every advance, so a port can re-arm its event
 * for what has come in. */
void LinkSetHook(unsigned port, void (*hook)(void));
/* How many advances have been made; changes after each. */
u32 LinkAdvances(void);

/* This console's index on the port's bus, -1 if cabled to nothing; *count
 * the ports on the bus. As the last advance left them. */
int LinkMembership(unsigned port, unsigned* count);
/* The earliest tick a message sent now can be stamped at. */
u64 LinkStampFloor(unsigned port);
/* Queue a message, stamped at `tick` or the floor above; sent before the
 * next advance. Broadcast. */
void LinkSend(unsigned port, u64 tick, const void* buf, size_t len);
/* The next message received, in landing order. */
bool LinkPeekIn(unsigned port, u64* tick);
bool LinkTakeIn(unsigned port, u64* tick, unsigned* from, std::vector<u8>* data);

/* The ports' state in the save state is linkFreeze (SaveState.h). */
