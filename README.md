<p align="center">
  <img src="assets/grblhal-clearcore-readme.png" alt="grblHAL for ClearCore logo" width="780">
</p>

# grblHAL for ClearCore

**CNC motion control for Teknic ClearCore, powered by grblHAL.**

This project brings the [grblHAL](https://github.com/grblHAL/core) G-code controller to the
[Teknic ClearCore](https://teknic.com/products/io-motion-controller/). It connects grblHAL's
planner and machine controls to ClearCore's motor connectors, onboard I/O, USB and Ethernet.
The primary target is ClearPath-SD step-and-direction servos. It is an independent driver,
built on the [Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary).

> [!WARNING]
> **Bench-tested firmware, not yet validated on a machine.** The tests below used a ClearCore
> and ClearPath motors without a machine load. The A-9 E-stop input stops motion in firmware;
> it is not a safety-rated E-stop. A machine needs an independent circuit that removes motor power.

## What it provides

| Capability | Implementation |
|---|---|
| Motion | X/Y/Z/A on M0-M3, with 3- or 4-axis builds; ClearPath-SD enable and optional HLFB fault monitoring |
| Machine I/O | Limits and homing, probe, feed hold, cycle start, E-stop, spindle control and coolant |
| Connections | USB CDC serial, Ethernet Telnet and WebSocket; DHCP by default |
| Expansion | Up to eight CCIO-8 boards for auxiliary inputs and outputs, including `M62`-`M66` |
| Persistent data | Flash-backed settings, work offsets and a 16-tool table by default |
| Diagnostics | `$CCSTAT` timing and step counters, `$PINS` connector map and flash-bank checks |

The firmware keeps grblHAL's G-code and settings interface. The grblHAL core, networking
plugin and Enhanced ClearCore Library are Git submodules; this repository supplies the
ClearCore driver and integration.

## Hardware status

**What has been exercised:** all onboard inputs and outputs on a bench board; X and Y with
ClearPath-SD motors on M0/M1; the A axis with a motor on M3; one CCIO-8 expansion board;
USB and Ethernet streaming; settings persistence across power cycles and reflashes. Z step
output and the four-axis step-clock load were tested, but a four-motor machine has not been
run. Step pulse width and timing at the connector have not been measured with an oscilloscope.

Selected measurements from the bench tests:

- X/Y single-axis, coordinated, arc and random moves, one-step reversals, feed holds and jog
  cancels matched the library's exact step counts. A reset during motion lost at most one
  step per axis, and grblHAL flagged the position as lost.
- A 5,166-move laser vector program streamed over Ethernet returned both ClearPath motors
  to position zero in MSP. Peak motion was 3,750 motor rpm and 2,500 rev/s² at the 200 kHz
  step-rate limit; no missed samples or step-rate overruns were recorded.
- With all four axes at the 200 kHz step-rate limit, one CCIO-8 board and a Telnet status
  flood, the longest sample interrupt was 165 µs of the 200 µs period. Step counts were
  exact on all four axes, with no missed samples. More than one CCIO-8 board has not been
  measured under this load.
- Fifteen `G38.2` probes with an inductive sensor repeated within 0.001 mm at each feed
  rate. The trigger position changed by 0.020 mm between F25 and F100, mostly due to
  sensor response; probe at a fixed feed rate.

These are bench observations, not machine accuracy or safety ratings. The practical step
rate depends on the configured motor resolution and interrupt load. Monitor `$CCSTAT`
(`LIB us`, `GAP us`, `MISS` and `OVR`) while qualifying a configuration.

## Start here

1. Read [Connections](#connections) and [Settings and behaviour specific to this driver](#settings-and-behaviour-specific-to-this-driver).
2. [Build from source](#building) with the submodules and required toolchain.
3. [Flash and run the non-motion checks](#flashing-and-testing) on a disconnected bench board.
4. Configure the motor and I/O wiring, verify E-stop behavior, then run motion tests only in
   a controlled bench setup.

The detailed timing model, network behavior, pin map and test commands follow.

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
does not build or run with it. No changes to the grblHAL core or to the enhanced library
are required by this driver.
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
`$307` (WebSocket port); they take effect after a hard reset.

A sender can find an Ethernet-only board without opening the single-client Telnet stream.
It sends `GRBLHAL_DISCOVER/1` to UDP port 27320 on the local network; this firmware replies
`GRBLHAL_CLEARCORE/1 <telnet-port>` to the requester's UDP source port. The sender uses the
reply's source IP as the board address. Discovery does not change settings or start motion.
The request and reply are versioned; older firmware builds do not answer. Broadcast discovery
normally stays within the local subnet, so a board across a router may need its address entered manually.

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

From the root of a clone of this repository:

```
git submodule update --init --recursive
cmake --preset clearcore
cmake --build --preset clearcore
```

The `clearcore` preset builds the standard (mill) configuration into `build/clearcore`. The `mill`
preset builds the same configuration into `build/mill`, with `LATHE=OFF` set explicitly, so it can sit
next to the `lathe` build (see Lathe build below):

```
cmake --preset mill
cmake --build --preset mill
pwsh tools/flash.ps1 -Bin build/mill/grblHAL.bin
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

### Lathe build (work in progress)

The `lathe` preset (`-DLATHE=ON`, output in `build/lathe`) builds a lathe configuration. The spindle is
a ClearPath-SD servo on M2, driven in step and direction by `src/spindle_servo.c`:

```
cmake --preset lathe
cmake --build --preset lathe
pwsh tools/flash.ps1 -Bin build/lathe/grblHAL.bin
```

- **Axes:** X on M0, Z on M1, Y has no motor, C is the spindle motor on M2 (4 axes, `AXS:4:XYZC`), and
  lathe mode (`$32=2`) is on by default. Switching between this build and the standard one, or from the
  earlier 3-axis lathe build, resets the grblHAL settings, so back them up first
  (`tools/settings_backup.py`).
- **Spindle speed:** a velocity ramp in the sample interrupt gives the steps for each sample.
  - M3/M4/M5, S changes, overrides and constant surface speed updates all ramp at `$459`.
  - With `$340` (at-speed tolerance) above 0, M3/M4 wait for the speed, and M5 returns once the
    spindle has stopped.
- **Settings:**
  - `$458`: steps per spindle revolution, i.e. the servo's input resolution × the gear ratio. It may be
    fractional.
  - `$459`: acceleration, rev/s².
  - `$30`/`$31`: the speed range. The top speed is also capped at the step-rate limit:
    200 kHz × 60 / `$458`.
  - `$16` ccw bit: inverts the direction.
- **E-stop:** X and Z stop and are disabled as in the standard build. The spindle ramps down at `$459`
  and M2 is then disabled, or after the ramp time + 1 s if it hasn't stopped by then.
  - The safety circuit that removes motor power must allow for this ramp, e.g. with a time-delayed
    safety relay.
- **Spindle-synchronised motion without an encoder:** G33, G76 and G95 work, and so does G96 constant
  surface speed.
  - grblHAL's `SPINDLE_SYNC_ENABLE` is on, with no encoder input. The spindle angle reported to the core
    is the commanded one.
  - The index is at whole revolutions of that angle.
  - Each synchronised move starts exactly on the index, at the fraction of the sample where the angle
    crosses it. The core's own index wait runs in the foreground, so without this the start would vary
    with the main loop's latency.
  - `$90`-`$92` (the sync loop's PID) can stay at 0: the angle has no measurement error to correct.
  - The angle is only as good as the servo's tracking: lag under load becomes pitch error.
- **Phase epoch:** it counts the times the angle stopped being valid, e.g. M2 disabled by the E-stop or a
  fault, or `$458` changed. The angle restarts at power-up. A sender can re-cut a thread only while the
  epoch is unchanged.
- **Diagnostics:**
  - `$CCSTAT` adds `SP rpm=…,target=…,steps=…,phase=…,epoch=…` and `SYNC=<starts>,timeouts=…,first=<phase at
    the first Z step>`. It also answers during an E-stop alarm.
  - The status report adds `|SP:<Z steps>,<spindle steps>,<epoch>,<load>`, the first two read together
    with interrupts off. Load is M2's HLFB measured torque in % of peak (signed), or `?` without an HLFB
    PWM signal; `$CCSTAT` shows it as `LOAD=`.
- **C axis (spindle motor as a rotary axis, degrees):**
  - C moves turn M2 only while the spindle is stopped and off (M5). A C move while it turns or is on is
    dropped and stops everything with alarm 17 (counted as `C refused=` in `$CCSTAT`).
  - C steps move the same angle as the spindle, so the index stays at the same place on the spindle and
    the phase epoch is unchanged: a thread cut before C moves can be cut again after them.
  - Each time the spindle has run and stopped again, with the machine idle, C is set to the spindle's
    angle from the index, 0-360 (one step at most off). C then reads the absolute angle, e.g. to measure a
    thread pickup offset.
  - `$103` (C steps per degree) follows `$458` / 360; a value written to it is replaced. `$113`/`$123`
    set C's rate (deg/min) and acceleration (deg/s²). `$3` bit 3 inverts C against the spindle's angle.
  - M2's enable stays with the spindle: a C move enables it, only the E-stop (or a fault) disables it.
  - **Resolution:** C can only stop on whole motor steps, multiples of 360 / `$458` degrees (0.45° at
    800 step/rev). A programmed angle between two steps ends on the nearest one: from C0, `G0 C10` is
    22.2 steps at 800 step/rev, so C stops at 22 steps and reads 9.900. The core does this on every axis;
    it only shows on C because its steps are coarse.
    - The core keeps the programmed angle as its position, so that relative moves don't add up the
      rounding, and `G10 L20` measures from that, not from the step the motor is on. After the `G0 C10`
      above, `G10 L20 P1 C0` makes C read -0.100, not 0.
    - For an offset that matches the motor exactly, write the coordinate system with `G10 L2`, worked out
      from the reported machine position (TurnDesk's SET and ZERO for C do this). Or program only angles
      that are whole steps.
    - A higher `$458` (a finer servo input resolution, or the real gear ratio) makes the rounding
      smaller, but it never goes away.
- **Programs:**
  - G76 needs G18, as lathe programs set anyway.
  - Z starts on the index from rest, so in cruise it lags the ideal thread line by v²/(2a) (measured
    2.249 mm against 2.250 mm theory). Use the same rpm and Z acceleration for every pass of a thread,
    and a run-in of at least that distance.
  - On a taper, G33's K applies along the path, not along Z: program K = lead / cos(taper half-angle).
  - After G96, grblHAL keeps the previous speed until the first move. Set the starting speed with
    `G97 S<rpm>` before G96.
- **Bench tests:**
  - `python tools/spindle_test.py COM3 --axes --i-have-checked-the-bench`, with `--estop` for a guided
    E-stop check.
  - `python tools/spindle_sync_test.py COM3 --i-have-checked-the-bench`: G95 timing, G33 passes (index
    starts, the phase at the first Z step on every pass, cruise pitch, end position) and G76.
  - `python tools/caxis_test.py COM3 --i-have-checked-the-bench`: C against the angle, C moves, the G33
    start phase before and after them, the interlock, and the load report.
- **Not done yet:**
  - HLFB fault monitoring of the spindle motor

This builds `build/clearcore/grblHAL.bin`, linked to run after the ClearCore USB bootloader
at 0x4000, and `blink.bin`, a toolchain check that drives no outputs. Machine options go in
`my_machine.h`.

Each build also writes `grblHAL.uf2` (same format as Teknic's `uf2-builder`).

A prebuilt image is in `bin/grblHAL_4_ClearCore.uf2`: the default configuration (4 axes, 16 tools),
built from the commit that adds or updates it (SHA-256 `51ae0eff67097fbeb74404d986a5f56bb634b391614631f81ec5b1403acac30a`).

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
