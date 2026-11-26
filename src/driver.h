/*
  driver.h - driver configuration

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "sam.h"
#include "grbl/hal.h"

#ifndef OVERRIDE_MY_MACHINE
#include "my_machine.h"
#endif

#include "grbl/driver_opts.h"
#include "boards/clearcore_map.h"
#include "grbl/driver_opts2.h"

const io_stream_t *usb_stream_init (void);
void usb_stream_poll (void);

#if ETHERNET_ENABLE
uint32_t sys_now (void); // lwIP time base, ms (enet.c). Not declared by lwIP with NO_SYS.
#endif

bool nvs_flash_init (void);
bool nvs_flash_read_raw (uint32_t nvs_address, uint8_t *dest, uint32_t size); // Before the core loads NVS.
bool nvs_flash_scratch_test (void);
uint32_t nvs_flash_bank_faults (uint32_t *last_pc);
