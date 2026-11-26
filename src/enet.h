/*
  enet.h - Ethernet for the grblHAL networking plugin

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#include <stdbool.h>

bool enet_init (void);  // driver_init: registers the network settings
bool enet_start (void); // driver_setup: starts the interface and services
