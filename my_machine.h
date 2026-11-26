/*
  my_machine.h - machine configuration

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#pragma once

#define BOARD_CLEARCORE

// Spindle speed on IO-0 as 4-20 mA; uncomment for 0-20 mA.
//#define SPINDLE_CURRENT_MIN_UA 0

// Networking: Ethernet with DHCP, Telnet (port 23) and WebSocket (port 80). See $70-$76.
#define ETHERNET_ENABLE  1
#define TELNET_ENABLE    1
#define WEBSOCKET_ENABLE 1

// CCIO-8 expansion boards on COM-1, found at boot: auxiliary I/O, directions in $450-$457.
#define CCIO_ENABLE      1
