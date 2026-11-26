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

#if N_AXIS < 3
#error "Three or four axes: X, Y, Z on M0-M2 and A on M3"
#endif

// Inputs (active low: pulled to ground = active, $5/$6/$14 invert): DI-6, DI-7, DI-8 X, Y, Z limits, A-10 probe,
// A-11 feed hold, A-12 cycle start, IO-5 A limit (4 axes). A-9: E-stop, normally closed to ground (open = active).
// Outputs: IO-0 spindle speed 4-20 mA, IO-1 spindle enable, IO-2 spindle direction (on = CCW),
// IO-3 flood, IO-4 mist coolant. Connectors are mapped in clearcore_shim.cpp.

// Spindle speed current at 0 % and 100 % of the PWM range ($34-$36 apply): 4-20 mA by default,
// set SPINDLE_CURRENT_MIN_UA to 0 for 0-20 mA.
#ifndef SPINDLE_CURRENT_MIN_UA
#define SPINDLE_CURRENT_MIN_UA 4000
#endif
#define SPINDLE_CURRENT_MAX_UA 20000

#define BOARD_NAME "Teknic ClearCore"
#define BOARD_URL  "https://teknic.com/products/io-motion-controller/"
