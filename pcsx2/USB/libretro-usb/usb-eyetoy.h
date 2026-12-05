// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "common/Pcsx2Defs.h"
#include "USB/libretro-usb/qusb.h"

namespace usb_eyetoy
{
	// subtype: 0 the Sony EyeToy, 1 Konami's Capture Eye (TYPE_EYETOY,
	// TYPE_OV511P). Its picture is the frontend's camera (cam-libretro.h).
	USBDevice* CreateDevice(u32 port, u32 subtype);
} // namespace usb_eyetoy
