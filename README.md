# grblHAL for Teknic ClearCore

A [grblHAL](https://github.com/grblHAL/core) driver for the
[Teknic ClearCore](https://teknic.com/products/io-motion-controller/) industrial I/O and
motion controller (Microchip ATSAME53N19A, Cortex-M4F at 120 MHz). It is built on the
[Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary),
which provides the board support, the motor connector step output, USB and Ethernet.
Primary target: ClearPath-SD servos on the M-connectors.

> [!WARNING]
> **Early development, not for production machines.** Limits, homing, probe, spindle and
> coolant are not implemented yet. The E-stop input is a firmware stop, not a safety
> function: always have an E-stop that removes motor power.

## Status

| Area | State |
|------|-------|
| grblHAL core (build 20261123, HAL 10) | Runs |
| USB serial (CDC) | Works, flow control and realtime commands tested |
| Settings | Stored in flash, kept over power cycle and reflash |
| Step output, M0-M2 (X, Y, Z) | Works, up to 200 kHz per axis |
| Motor enable, HLFB readiness and fault (`$744`) | Works, tested with ClearPath-SD |
| E-stop input, A-9 | Works, tested idle and in motion |
| Limits, homing, probe, control inputs | Not yet |
| Spindle, coolant, auxiliary I/O | Not yet |
| Ethernet (Telnet, WebSocket) | Not yet |
| 4th axis (M3) | Compiles with `N_AXIS 4` but does not fit the flash layout yet, see Building |

What has been checked on hardware, so far with two uncoupled ClearPath-SD motors on M0 and
M1, 6400 steps/rev:

- grblHAL position agrees exactly with the steps the library sent: single, coordinated and
  arc moves, 300 random moves, 400 one-step reversals, feed holds and jog cancels. A
  reset during motion loses at most one step per axis, which the core flags as position lost.
- Motors turned the commanded distance, by eye.
- 200 kHz on one axis with a sample interrupt of 146 us out of 200 us.

Not measured: step pulse width and timing at the connector (no oscilloscope yet), and the
step count received by the motor (MSP).

## How step output works

grblHAL normally runs a timer interrupt for each step. Here its step interrupt routine is
instead run from the library's 5 kHz sample interrupt, as many times as step events are due
in that 200 us sample, and the net steps per axis go to the library's external step mode
(`MotorDriver::SetExternalSteps`). The library then sends them as a burst at its step clock,
keeping direction changes clear of pulses. This is the way ClearCore drives ClearPath-SD
motors anyway, and needs no change to the grblHAL core or the library.

Consequences:

- Motion, and the reaction to inputs, is quantized to 200 us. The reported position leads
  the motor by one to two samples, three on a reversal.
- The step rate is limited by processor time: about 2 us per step event, on top of about
  70 us of library work per sample. The limit is 200 kHz per axis (1875 rpm at 6400
  steps/rev); several axes at that rate together have not been measured. Use a lower motor
  resolution when the speed is not needed.
- `$0` (step pulse time) only limits the step rate: the core requires pulse + 2 us to fit
  the step period. Set it to 1.

## Connections

| Signal | Connector |
|--------|-----------|
| X, Y, Z motors | M0, M1, M2 (M3 for A when built with 4 axes) |
| E-stop, normally closed | A-9: open is E-stop |
| Reserved, not implemented | DI-6..8 X/Y/Z limits, IO-5 A limit, A-10 probe, A-11 feed hold, A-12 cycle start, IO-0..2 spindle PWM/enable/direction, IO-3 flood, IO-4 mist |

## Settings and behaviour specific to this driver

- `$1=255` (default for new settings) keeps the servos enabled, **including from
  power-up**. Other values disable them after each move, and the next move then waits for
  the library's 250 ms enable delay.
- `$744` turns on motor fault detection per axis (off by default). Motion then waits up to
  10 s after enabling for HLFB, a loss of HLFB raises alarm 17 and disables that motor, and
  a reset clears it. Set HLFB in MSP to *Servo On* or *ASG-Position with Measured Torque*.
  Modes that drop HLFB during moves, such as plain ASG, cause false faults.
- E-stop: steps stop within the sample, the alarm latches, the motors hold for 250 ms and
  are then disabled. Closing the circuit is not enough to continue: send a reset, then `$X`.
- Only direction invert (`$3`) of the polarity settings is used; the library handles the
  step and enable signals.
- `$CCSTAT` reports the longest handler and sample interrupt time and step events since
  the last call, step overruns, and per motor the steps sent, enable (`E`) and HLFB (`H`).

## Building

Requires:

- Arm GNU Toolchain (tested with 14.3.Rel1)
- CMake 3.21 or later and Ninja (the copy bundled with Visual Studio works)
- Microchip Studio device packs SAME53_DFP 1.1.118 and CMSIS 4.5.0. The default location is
  `C:/Program Files (x86)/Atmel/Studio/7.0/packs`; set `ATMEL_PACKS` otherwise.

```
git clone --recurse-submodules https://github.com/AGSweeney/grblHAL_4_ClearCore.git
cd grblHAL_4_ClearCore
cmake --preset clearcore
cmake --build --preset clearcore
```

This builds `build/clearcore/grblHAL.bin`, linked to run after the ClearCore USB bootloader
at 0x4000, and `blink.bin`, a toolchain check that drives no outputs. Machine options go in
`my_machine.h`.

Flash layout: the program must fit in the lower flash bank (below 0x40000), so that the
interrupts keep running while settings are written to the top 8 KB block (0x7E000) in the
upper bank. The linker stops the build if it does not fit. Little space is left: moving
code that does not run in interrupts to the upper bank is the next task.

## Flashing and testing

```
pwsh tools/flash.ps1                 # flash over USB, settings are kept
pwsh tools/flash.ps1 -Erase          # erase first (settings will normally be lost too)
pwsh tests/host/run.ps1              # PC tests of the step clock (Visual Studio C compiler)
python tools/smoke_test.py COM3      # USB, settings and streaming; commands no motion
python tools/motion_test.py COM3 --i-have-checked-the-bench
```

`motion_test.py` moves all axes at up to 200 kHz to compare positions and step counts. It
refuses to run while a motor reports HLFB unless `--with-motors` is given: only use that
with nothing attached to the motors and an E-stop in reach. The tools need Python 3 with
pyserial.

## Repository layout

| Path | Contents |
|------|----------|
| `src/` | Driver: HAL (`driver.c`), step clock, USB stream, flash settings, C interface to the library (`clearcore_shim.cpp`) |
| `boards/`, `my_machine.h` | Board map and machine configuration |
| `startup/` | Vector table and linker script |
| `cmake/` | Toolchain file and the library and lwIP build |
| `grbl/`, `networking/` | grblHAL core and networking plugin (submodules, unmodified) |
| `lib/EnhancedClearCore/` | Enhanced ClearCore Library and lwIP (submodule, unmodified) |
| `tests/host/`, `tools/` | PC tests, flashing and hardware test scripts |
| `examples/blink/` | Toolchain check |

## Licence

GPL-3.0-or-later, see [COPYING](COPYING). The submodules keep their own licences: the
grblHAL core is GPL-3.0-or-later, the ClearCore library MIT, lwIP BSD.

The ClearCore library includes Microchip ASF code (USB and low-level drivers) whose licence
limits its use to Microchip products. Whether that is compatible with distributing GPL
binaries is unresolved, so no firmware binaries are published.
