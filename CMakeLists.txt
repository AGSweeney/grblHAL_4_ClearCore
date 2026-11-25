cmake_minimum_required(VERSION 3.21)
project(grblHAL_ClearCore C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_EXTENSIONS ON)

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
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>)
endfunction()

add_executable(blink examples/blink/main.cpp)
clearcore_image(blink)
