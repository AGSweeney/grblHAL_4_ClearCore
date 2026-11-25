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

#define BOARD_NAME "Teknic ClearCore"
#define BOARD_URL  "https://teknic.com/products/io-motion-controller/"
