/*
  ccio.h - CCIO-8 expansion boards as grblHAL auxiliary I/O

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#include <stdint.h>

void ccio_init (void);     // driver_init, after the other NVS allocations
uint8_t ccio_boards (void); // Boards found at boot

#include "grbl/hal.h"
void ccio_enumerate_pins (pin_info_ptr pin_info, void *data, uint32_t *id); // For $PINS
