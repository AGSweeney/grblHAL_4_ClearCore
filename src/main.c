/*
  main.c - startup

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  GPL-3.0-or-later, see COPYING.
*/

#include "grbl/grbllib.h"

// Called by the ClearCore library's Reset_Handler when the board is initialized.
int main (void)
{
    grbl_enter();

    while(1);
}
