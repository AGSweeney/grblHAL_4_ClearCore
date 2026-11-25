# grblHAL for Teknic ClearCore

grblHAL driver for the Teknic ClearCore (ATSAME53N19A), based on the
[Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary).

**Status: early development, no motion yet.** grblHAL boots on the ClearCore and
talks over USB, with settings stored in flash. No motor, spindle, coolant, limit
or probe I/O is driven. A motion command stays in `Run` until a soft reset.

## Layout

| Path | Contents |
|------|----------|
| `grbl/`, `networking/` | grblHAL core and networking plugin (submodules) |
| `lib/EnhancedClearCore/` | ClearCore library and lwIP (submodule, built unmodified) |
| `cmake/`, `startup/` | Toolchain, library targets, vector table, linker script |
| `examples/blink/` | Toolchain check, drives no motor outputs |

## Build

Needs Arm GNU Toolchain (tested: 14.3), CMake 3.21+, Ninja, and the Microchip
Studio packs SAME53_DFP 1.1.118 and CMSIS 4.5.0 (set `ATMEL_PACKS` if they are
not in the default Studio location).

    git submodule update --init
    cmake --preset clearcore
    cmake --build --preset clearcore

The image is `build/clearcore/grblHAL.bin`, linked for the bootloader at 0x4000. The last 8 KB
of flash (0x7E000) is reserved for grblHAL settings.

## Flash and test

    pwsh tools/flash.ps1            # keeps the settings
    pwsh tools/flash.ps1 -Erase     # chip erase first, do not rely on settings surviving
    python tools/smoke_test.py COM3 # needs pyserial; commands no motion

## Licence

GPL-3.0-or-later, see [COPYING](COPYING). The submodules keep their own
licences. Microchip ASF code in the ClearCore library is restricted to
Microchip products; its compatibility with the GPL is unresolved, so no
binaries are published.
