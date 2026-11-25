/*
  clearcore_map.h - board map

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#if N_AXIS > 4
#error "ClearCore has four motor connectors (M0-M3)!"
#endif

// A-9: E-stop, normally closed (see ESTOP_CONNECTOR in clearcore_shim.cpp).
// Reserved: DI-6..8 X, Y, Z limits, IO-5 A limit, A-10 probe, A-11 feed hold, A-12 cycle start,
// IO-0..2 spindle PWM, enable, direction, IO-3 flood, IO-4 mist.

#define BOARD_NAME "Teknic ClearCore"
#define BOARD_URL  "https://teknic.com/products/io-motion-controller/"
