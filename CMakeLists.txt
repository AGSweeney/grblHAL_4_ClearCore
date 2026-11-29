cmake_minimum_required(VERSION 3.21)
project(grblHAL_ClearCore C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Size for cold code; the sample interrupt path is raised to -O2 below and in clearcore.cmake.
set(CMAKE_C_FLAGS_RELEASE "-Os -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELEASE "-Os -DNDEBUG")
add_compile_options(-fno-unwind-tables -fno-asynchronous-unwind-tables)

include(cmake/clearcore.cmake)

# Firmware image: bootloader-relative link, .bin for bossac at 0x4000.
function(clearcore_image target)
  set(ld "${CMAKE_SOURCE_DIR}/startup/flash_grblhal.ld")
  target_sources(${target} PRIVATE ${CMAKE_SOURCE_DIR}/startup/startup_same53.c)
  target_link_libraries(${target} PRIVATE clearcore "${CMSIS_DSP}" m)
  target_link_options(${target} PRIVATE -T${ld} --specs=nosys.specs
    -Wl,--gc-sections -Wl,-Map=$<TARGET_FILE:${target}>.map -Wl,--print-memory-usage)
  set_target_properties(${target} PROPERTIES SUFFIX .elf LINK_DEPENDS ${ld})
  add_custom_command(TARGET ${target} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xff $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>)
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND)
    add_custom_command(TARGET ${target} POST_BUILD
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/make_uf2.py $<TARGET_FILE_DIR:${target}>/${target}.bin $<TARGET_FILE_DIR:${target}>/${target}.uf2)
  endif()
endfunction()

add_executable(blink examples/blink/main.cpp)
clearcore_image(blink)

# grblHAL
include(grbl/CMakeLists.txt)
include(networking/CMakeLists.txt)
add_executable(grblHAL src/main.c src/driver.c src/step_clock.c src/usb_stream.c src/nvs_flash.c src/enet.c src/ccio.c src/spindle_servo.c src/clearcore_shim.cpp)
# AMASS is pointless when steps are output per sample. Idle lock 255: keep servos enabled.
# Pulse width is set by the library; the core only uses the setting to limit the step rate.
# Axes: 3 (X, Y, Z on M0-M2) or 4 (A on M3). Changing it resets the grblHAL settings and offsets.
set(N_AXIS 4 CACHE STRING "Number of axes, 3 or 4")
set_property(CACHE N_AXIS PROPERTY STRINGS 3 4)
# Lathe: X on M0, Z on M1, the spindle is a ClearPath-SD servo on M2 (src/spindle_servo.c), Y has no
# motor, lathe mode by default. The 4th axis is C: the same M2 as a rotary axis in degrees while the
# spindle is stopped. Forces 4 axes; switching resets the grblHAL settings.
option(LATHE "Lathe build: servo spindle on M2" OFF)
if(LATHE)
  set(N_AXIS 4) # Shadows the cache value for this build only.
  # Spindle sync from the commanded angle: no encoder input (SPINDLE_ENCODER_ENABLE 0).
  # AXIS3_LETTER 67 is 'C' (a quoted character does not survive the command line).
  target_compile_definitions(grblHAL PRIVATE LATHE_SPINDLE=1 DEFAULT_LATHE_MODE=1 SPINDLE_SYNC_ENABLE=1 SPINDLE_ENCODER_ENABLE=0
    AXIS3_LETTER=67)
endif()
target_compile_definitions(grblHAL PRIVATE N_AXIS=${N_AXIS})
# Tool table (G43 H, G10 L1, $TT), stored with the settings. Changing it can reset the driver and
# plugin settings: back them up first (tools/settings_backup.py).
set(N_TOOLS 16 CACHE STRING "Tool table size, 0 for none")
target_compile_definitions(grblHAL PRIVATE N_TOOLS=${N_TOOLS})
target_compile_definitions(grblHAL PRIVATE "ISR_CODE=__attribute__((section(\".text.isr\")))" MAX_AMASS_LEVEL=1 DEFAULT_STEPPER_IDLE_LOCK_TIME=255 DEFAULT_STEP_PULSE_MICROSECONDS=1.0f)
target_include_directories(grblHAL PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(grblHAL PRIVATE grbl networking)
clearcore_image(grblHAL)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  string(REPLACE "objcopy" "objdump" OBJDUMP "${CMAKE_OBJCOPY}")
  add_custom_command(TARGET grblHAL POST_BUILD
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/check_banks.py $<TARGET_FILE:grblHAL> ${OBJDUMP}
    COMMENT "Checking that interrupt code is in the lower flash bank")
endif()
set_source_files_properties(grbl/stepper.c src/driver.c src/step_clock.c src/usb_stream.c src/spindle_servo.c src/clearcore_shim.cpp
  PROPERTIES COMPILE_OPTIONS -O2)
# UsbManager.h needs the library's internal USB headers; keep them away from the C sources.
set_source_files_properties(src/clearcore_shim.cpp PROPERTIES INCLUDE_DIRECTORIES
  "${CC}/config;${CC}/hal/include;${CC}/hal/utils/include;${CC}/hpl/core;${CC}/hpl/port;${CC}/hpl/usb;${CC}/hri;${CC}/usb;${CC}/usb/class/cdc;${CC}/usb/class/cdc/device;${CC}/usb/device")
