/*
  my_machine.h - machine configuration

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#define BOARD_CLEARCORE

// Spindle, probe, control and coolant are enabled when their drivers are added.
#define SPINDLE0_ENABLE SPINDLE_NONE
#define PROBE_ENABLE    0
#define CONTROL_ENABLE  0
#define COOLANT_ENABLE  0

// Networking: Ethernet with DHCP, Telnet (port 23) and WebSocket (port 80). See $70-$76.
#define ETHERNET_ENABLE  1
#define TELNET_ENABLE    1
#define WEBSOCKET_ENABLE 1
