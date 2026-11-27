# grblHAL for Teknic ClearCore

A [grblHAL](https://github.com/grblHAL/core) driver for the
[Teknic ClearCore](https://teknic.com/products/io-motion-controller/) industrial I/O and
motion controller (Microchip ATSAME53N19A, Cortex-M4F at 120 MHz). It is built on the
[Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary),
which provides the board support, the motor connector step output, USB and Ethernet.
Primary target: ClearPath-SD servos on the M-connectors.

> [!WARNING]
> **Early development, tested on a bench board only, not for production machines.** Every
> input and output is implemented and tested on the bench (see Status), but the driver has not
> run a real machine yet. The E-stop input is a firmware stop, not a safety function: always
> have an E-stop that removes motor power.

## Status

| Area | State |
|------|-------|
| grblHAL core (build 20261123, HAL 10) | Runs |
| USB serial (CDC) | Works, flow control and realtime commands tested |
| Settings | Stored in flash, kept over power cycle and reflash |
| Step output, M0-M3 (X, Y, Z, A) | Works, up to 200 kHz per axis (see the step rate limit below) |
| Motor enable, HLFB readiness and fault (`$744`) | Works, tested with ClearPath-SD |
| E-stop input, A-9 | Works, tested idle and in motion |
| Limits, homing, probe, feed hold, cycle start | Tested: homing on X (`$HX`, DI-6) and on Y (`$H` with Y in the first homing cycle, DI-7) with a normally-closed proximity sensor (`$5` inverted); probe (A-10, G38.2) with the same sensor (`$6` inverted), see below; A limit (IO-5); feed hold (A-11) and cycle start (A-12) during a move, which completed exactly; Z limit (DI-8). All inputs tested |
| Spindle (4-20 mA speed, enable, direction), coolant | Tested: IO-1 to IO-4 follow M3/M4/M5/M7/M8/M9 (LEDs), IO-0 current follows the speed (mA meter), enable and direction both off after M5 |
| Tool table (16 tools: `G43 H`, `G10 L1` length and radius) | Tested: length and radius written with `G10 L1` and read back with `$#` (stored in flash with the settings) |
| CCIO-8 expansion (aux I/O, M62-M66) | Tested with one board: inputs, outputs, link loss and recovery |
| Ethernet: Telnet, WebSocket | Works with DHCP, tested with gSender during motion |
| 4th axis A (M3) | Built by default; works, run with a ClearPath-SD motor on M3, exact step counts at 200 kHz with the other axes (below) |

What has been checked on hardware, with two ClearPath-SD motors on M0 and M1 (uncoupled, 5:1
gearboxes, 3200 steps/rev):

- grblHAL position agrees exactly with the steps the library sent: single, coordinated and
  arc moves, random moves, one-step reversals, feed holds and jog cancels. A reset during
  motion loses at most one step per axis, which the core flags as position lost.
- Motors turned the commanded distance, by eye at the gearbox output.
- X and Y together at 2000 rpm and 100 rev/s^2, then 17 minutes of random lines, circles and
  feed holds, with exact step counts, no missed samples and no upper flash bank access from
  interrupts, while flash was being erased and written every second.
- A 5166-move laser vector program (89 contours, mostly short G1 segments, 363 in of path),
  streamed by gSender over Ethernet at up to 3750 motor rpm and 2500 rev/s^2 (the
  200 kHz step rate limit): both ClearPath motors were back at position 0 in MSP at the end,
  so no step was lost or added between grblHAL and the motors. Measured over the run: longest
  sample interrupt 126 us of 200 us, step handler 73 us, no missed samples, no step rate
  overruns, no upper flash bank access from interrupts.
- Worst case: X, Y, Z and A together at the 200 kHz step rate limit, one CCIO-8 board and a
  Telnet status flood: longest sample interrupt 165 us of 200 us (step handler 104 us), exact
  step counts on all four axes, no missed samples. With 4 axes and no CCIO-8: 149 us; 2 axes:
  126 us. One CCIO-8 board added about 10 us; more boards not measured.
- Probe (`G38.2`, normally-closed inductive sensor on A-10, a bolt on the motor as the target):
  10 probes at F100 and 5 at F25 each repeated within 0.001 mm (one step is 0.00125 mm). The
  trigger point was 0.020 mm later at F100 than at F25, a delay of about 16 ms of which the
  firmware accounts for at most about 1 ms (200 us sampling plus the library's 600 us filter);
  the rest is the sensor's response. Probe at a fixed feed rate.
- Telnet and WebSocket at idle: 10,000 status reports in 30 s over Telnet, about 3 ms round
  trip, sample interrupt 50 us, no missed samples.

Not measured: step pulse width and timing at the connector (no oscilloscope yet).

## How step output works

grblHAL normally runs a timer interrupt for each step. Here its step interrupt routine is
instead run from the library's 5 kHz sample interrupt, as many times as step events are due
in that 200 us sample, and the net steps per axis go to the library's external step mode.
The library then sends them as a burst at its step clock, keeping direction changes clear of
pulses, through the same hardware path that Teknic's own moves use for ClearPath-SD motors.

This depends on two additions in the
[Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary) that the
original Teknic library does not have (see its `MODIFICATIONS.md`, sections 8 and 9):

- `SysMgr.SampleCallbackSet()`: runs an application function in the sample interrupt, just
  before the connectors are refreshed. The driver's `sample_handler()` runs from it.
- `MotorDriver::ExternalStepMode()` and `SetExternalSteps()`: the application supplies each
  motor's steps for every sample, instead of the library's own step generator profiling a
  move. Steps over the per-sample maximum are carried, and a reversal waits until no pulses
  are in flight. Used for M0-M3 (`clearcore_shim.cpp`).

The stock library can only be given whole moves (`Move()`, `MoveVelocity()`), so this driver
does not build or run with it. No change to the grblHAL core or to the library is needed.
After updating the library submodule, run `tools/servo_test.py`: these two features carry
every step.

Consequences:

- Motion, and the reaction to inputs, is quantized to 200 us. The reported position leads
  the motor by one to two samples, three on a reversal.
- The step rate is limited by processor time. The library's sample interrupt takes about
  60 us of every 200 us when idle, and each step event adds about 1 to 2 us. Measured worst
  case: 132 us, with X and Y at 106 kHz each (2000 rpm at 3200 steps/rev) and flash being
  written every second, which slows all code; grblHAL itself only writes settings when idle.
  An interrupt that runs past the next sample can make the library output uncommanded step
  pulses, so keep a margin: choose the motor resolution so that the rates needed stay well
  below the 200 kHz per axis limit, and check `$CCSTAT` (`LIB us`, `GAP us`, `MISS`).
- `$0` (step pulse time) only limits the step rate: the core requires pulse + 2 us to fit
  the step period. Set it to 1.

## Networking

Ethernet uses the library's MAC, PHY, lwIP and network interface, and the grblHAL networking
plugin for the Telnet (port 23) and WebSocket (port 80) servers. DHCP by default: `$I` shows the
address (`[IP:...]`). The network settings are `$70` (services), `$300` (hostname), `$301` (IP mode:
0 static, 1 DHCP), `$302`-`$304` (static address, gateway, netmask), `$305` (Telnet port) and
`$307` (WebSocket port); they take effect after a reset.

Telnet and WebSocket each take one client at a time: a second connection is refused while one is
open. TCP keepalive (probes after 10 s idle, every 2 s, 3 tries) drops a client that has gone away
without closing, such as a PC that went to sleep, so that a sender can connect again. Tested: with
the path to the client cut and the ClearCore's own link up, the client was dropped after about 12 s
and a new connection was accepted. When the ClearCore's own link goes down the client is dropped
too (tested, time not measured).

All lwIP processing runs in the foreground every millisecond; the library's Ethernet interrupt
only flags received frames. `tools/net_test.py <ip>` checks both servers with read-only commands.

## CCIO-8 expansion

Up to 8 CCIO-8 boards on COM-1 become grblHAL auxiliary ports: `M62`-`M65` switch outputs, `M66`
reads or waits for inputs, `$PINSTATE` lists them. They are found at boot: with none found the port
is closed again (otherwise the library would run a blocking search every second), so a board added
later needs a reset. Each pin is an input or an output: `$450`-`$457` (boards 1-8, one bit per pin,
set = output), default all inputs, applied at the next reset.

The library refreshes the boards from the sample interrupt (about 10 us per sample with one
board). There are no input interrupts: use the ClearCore's own inputs for limits, probe and E-stop.
If the link breaks, every CCIO input reads 0 at once and `$CCSTAT` shows `CCIO=n,broken`; the
library reconnects by itself when the cable is back, and the driver then clears the CCIO error blink
code that the library leaves on the underglow LED.

## Connections

| Signal | Connector |
|--------|-----------|
| Ethernet | RJ45 |
| CCIO-8 boards | COM-1 |
| X, Y, Z, A motors | M0, M1, M2, M3 |
| E-stop, normally closed | A-9: open is E-stop |
| X, Y, Z, A limit (also homing) | DI-6, DI-7, DI-8, IO-5 |
| Probe | A-10 |
| Feed hold, cycle start | A-11, A-12 |
| Spindle speed | IO-0: 4-20 mA (0-20 mA with `SPINDLE_CURRENT_MIN_UA 0`) |
| Spindle enable, direction | IO-1, IO-2 (on = CCW; both off when the spindle stops) |
| Flood, mist coolant | IO-3, IO-4 |

The ClearCore's inputs are active low: an input is active when it is pulled to ground (0 V), for
example by a switch to ground. `$5` (limits), `$6` (probe) and `$14` (control) invert them for
normally-closed wiring. The E-stop is the exception: normally closed to ground, open is active.
Inputs are filtered by the library over 3 samples (600 us) and polled every sample, so limit,
probe and control reactions take up to about 1 ms.

The spindle speed output uses grblHAL's PWM spindle calculations with a 4096 step range: `$30`
and `$31` set the RPM range, `$34`-`$36` the off, minimum and maximum output in percent of the
4-20 mA span, and `$33` (PWM frequency) has no effect. With the spindle off the output is at the
off value, 4 mA by default.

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
- `$CCSTAT` reports, since the last call: the driver's step handler time (`ISR us`), the
  library's sample interrupt time (`LIB us`), the longest interval between sample interrupts
  (`GAP us`, 200 when none was late) and the step events in one sample (`EV`); and since
  power-up: missed samples (`MISS`), step overruns (`OVR`) and interrupt accesses to the
  upper flash bank (`BANK`). Then per motor: steps sent, enable (`E`) and HLFB (`H`).
- `$CCPTR` lists the `hal` and `grbl` function pointers that point into the upper flash bank:
  none of them may be called from an interrupt.
- `$PINS` lists every connector in use with its ClearCore label (M-0, DI-6, IO-0, CCIO1-0, ...).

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

The tool table size is a CMake option, `-DN_TOOLS=16` by default (0 for none): it enables `G43 H`,
`G10 L1` and the tool lines in `$#`. Like the axis count, changing it can reset settings. Each tool
has a length (`G10 L1 P<n> Z<z>`, used by `G43 H<n>`) and a radius (`G10 L1 P<n> R<r>`). grblHAL
stores the radius but does not use it in motion (no G41/G42); senders can read it from `$#`.

The number of axes is a CMake option, `-DN_AXIS=3` or `4` (default 4: A on M3). Whether A is
rotary (degrees) or linear is a setting, `$376`. Changing the number of axes makes grblHAL reset
all settings and offsets on the next boot: back them up first and restore them afterwards with
`tools/settings_backup.py` (`backup`, `restore`, `verify`; settings, work offsets and the tool
table).

This builds `build/clearcore/grblHAL.bin`, linked to run after the ClearCore USB bootloader
at 0x4000, and `blink.bin`, a toolchain check that drives no outputs. Machine options go in
`my_machine.h`.

Each build also writes `grblHAL.uf2` (same format as Teknic's `uf2-builder`).

A prebuilt image is in `bin/grblHAL_4_ClearCore.uf2`: the default configuration (4 axes, 16 tools),
built from the commit that adds or updates it (SHA-256 `1adfba90851d5562f675fc984eb2216e48f7f58745646f9aa16842aa500ac7e1`). It is
the firmware that was tested on the bench board.

Flash layout: settings are kept in the top 8 KB block (0x7E000) of the upper flash bank. While
flash is erased or written, code and constants in that bank cannot be read, so everything that
runs in interrupts is placed in the lower bank (vectors, the library, the grblHAL functions
marked `ISR_CODE` and the driver), and foreground-only code (G-code parser, settings, reports,
lwIP, printf) in the upper bank, below a scratch block at 0x7C000. Two checks keep it that way:

- `tools/check_banks.py` runs after every build and fails it if a function reachable from an
  interrupt by a direct call, or a constant it loads, is in the upper bank.
- At run time the MPU blocks the upper bank while the flash is busy, and counts (`$CCSTAT`
  `BANK=`) any interrupt that accesses it; the access then proceeds and waits as it would have.
  `$CCBANK=<s>` erases and writes the scratch block every second for s seconds, to check this
  during motion. `$CCBANK=P10` also makes the sample interrupt read the upper bank, which must
  be counted: a test of the check itself.

## Flashing and testing

```
pwsh tools/flash.ps1                 # flash over USB with bossac, settings are kept
pwsh tools/flash.ps1 -Erase          # erase first (settings will normally be lost too)
pwsh tests/host/run.ps1              # PC tests of the step clock (Visual Studio C compiler)
python tools/smoke_test.py COM3      # USB, settings and streaming; commands no motion
python tools/motion_test.py COM3 --i-have-checked-the-bench
python tools/servo_test.py COM3 --steps-per-rev 3200 --rpm 2000 --accel 100 --bank-test --i-have-checked-the-bench
```

`servo_test.py` moves X and Y: a resolution check, speed steps up to `--rpm`, then random lines,
circles and feed holds, checking step counts, HLFB, overruns and the sample interrupt time
throughout. It leaves its settings in place, as a starting point.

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
| `tests/host/`, `tools/` | PC tests; flashing, UF2, bank check and hardware test scripts |
| `examples/blink/` | Toolchain check |

## Licence

GPL-3.0-or-later, see [COPYING](COPYING). The submodules keep their own licences: the
grblHAL core is GPL-3.0-or-later, the ClearCore library MIT, lwIP BSD.

The ClearCore library includes Microchip ASF code (USB and low-level drivers) licensed for use
with Microchip devices. The ClearCore is built on one (the ATSAME53N19A), and firmware binaries
are provided on that basis.
