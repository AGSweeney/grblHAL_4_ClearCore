# grblHAL for Teknic ClearCore

grblHAL driver for the Teknic ClearCore (ATSAME53N19A), based on the
[Enhanced ClearCore Library](https://github.com/AGSweeney/EnhancedClearCoreLibrary).

**Status: build scaffold only.** The library, lwIP and a blink example build with
GCC and CMake. The grblHAL driver itself is not written yet.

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

The image is `build/clearcore/blink.bin`, linked for the bootloader at 0x4000. The last 8 KB
of flash (0x7E000) is reserved for grblHAL settings.

## Licence

GPL-3.0-or-later, see [COPYING](COPYING). The submodules keep their own
licences. Microchip ASF code in the ClearCore library is restricted to
Microchip products; its compatibility with the GPL is unresolved, so no
binaries are published.
