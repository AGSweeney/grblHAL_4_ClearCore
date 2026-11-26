# EnhancedClearCoreLibrary and its lwIP, built from the unmodified submodule.
set(CC_ROOT "${CMAKE_CURRENT_LIST_DIR}/../lib/EnhancedClearCore")
get_filename_component(CC_ROOT "${CC_ROOT}" ABSOLUTE)
set(CC "${CC_ROOT}/libClearCore")
set(LW "${CC_ROOT}/LwIP/LwIP")

set(ATMEL_PACKS "C:/Program Files (x86)/Atmel/Studio/7.0/packs" CACHE PATH
    "Directory holding atmel/SAME53_DFP/1.1.118 and arm/CMSIS/4.5.0")
set(DFP   "${ATMEL_PACKS}/atmel/SAME53_DFP/1.1.118/include")
set(CMSIS "${ATMEL_PACKS}/arm/CMSIS/4.5.0/CMSIS/Include")
set(CMSIS_DSP "${ATMEL_PACKS}/arm/CMSIS/4.5.0/CMSIS/Lib/GCC/libarm_cortexM4lf_math.a")
foreach(d "${CMSIS_DSP}" "${DFP}/sam.h" "${CMSIS}/core_cm4.h" "${CC}/src/SysManager.cpp")
  if(NOT EXISTS "${d}")
    message(FATAL_ERROR "Missing ${d}: install the packs / run git submodule update --init, or set ATMEL_PACKS")
  endif()
endforeach()

file(GLOB CC_CPP CONFIGURE_DEPENDS "${CC}/src/*.cpp")
add_library(clearcore STATIC ${CC_CPP}
  ${CC}/src/system_same53.c
  ${CC}/hpl/core/hpl_core_m4.c ${CC}/hpl/core/hpl_init.c
  ${CC}/hpl/gclk/hpl_gclk.c ${CC}/hpl/mclk/hpl_mclk.c ${CC}/hpl/usb/hpl_usb.c
  ${CC}/usb/class/cdc/device/cdcdf_acm.c ${CC}/usb/device/usbdc.c ${CC}/usb/usb_protocol.c
  ${CC}/hal/src/hal_atomic.c ${CC}/hal/src/hal_cache.c ${CC}/hal/src/hal_gpio.c
  ${CC}/hal/src/hal_init.c ${CC}/hal/src/hal_io.c ${CC}/hal/src/hal_sleep.c
  ${CC}/hal/src/hal_usb_device.c
  ${CC}/hal/utils/src/utils_assert.c ${CC}/hal/utils/src/utils_event.c
  ${CC}/hal/utils/src/utils_list.c ${CC}/hal/utils/src/utils_syscalls.c)
target_include_directories(clearcore SYSTEM PUBLIC ${DFP} ${CMSIS})
target_include_directories(clearcore PUBLIC
  ${CC}/inc ${LW}/src/include ${LW}/port/include)
target_include_directories(clearcore PRIVATE
  ${CC}/config ${CC}/hal/include ${CC}/hal/utils/include ${CC}/hpl/core ${CC}/hpl/gclk
  ${CC}/hpl/mclk ${CC}/hpl/port ${CC}/hpl/usb ${CC}/hri ${CC}/usb ${CC}/usb/class/cdc
  ${CC}/usb/class/cdc/device ${CC}/usb/device)
target_compile_definitions(clearcore PUBLIC __SAME53N19A__ ARM_MATH_CM4)
target_compile_options(clearcore PRIVATE -O2) # 5 kHz sample interrupt
target_compile_features(clearcore PUBLIC cxx_std_11)

# IPv4 only: same stack as the library, without PPP, 6LoWPAN and the threaded APIs.
file(GLOB LW_SRC CONFIGURE_DEPENDS "${LW}/src/core/*.c" "${LW}/src/core/ipv4/*.c")
add_library(lwip STATIC ${LW_SRC} ${LW}/src/netif/ethernet.c ${LW}/src/api/err.c
  ${LW}/port/include/ethernetif.c)
# Options over the library's lwipopts.h, for the Telnet and WebSocket servers: a larger heap for
# TCP send data (4 KB by default) and the DHCP hostname. Applied to every user of lwIP.
target_compile_definitions(lwip PUBLIC MEM_SIZE=16384 MEMP_NUM_TCP_SEG=32 LWIP_NETIF_HOSTNAME=1)
# TCP keepalive: the Telnet and WebSocket servers take one client each and only enable keepalive when
# lwIP has it. Without it a client that disappears without closing (PC asleep, network drop, crashed
# sender) holds the server until the board is reset. Probes after 10 s idle, every 2 s, 3 tries.
target_compile_definitions(lwip PUBLIC LWIP_TCP_KEEPALIVE=1 TCP_KEEPIDLE_DEFAULT=10000UL
  TCP_KEEPINTVL_DEFAULT=2000UL TCP_KEEPCNT_DEFAULT=3U)
target_link_libraries(lwip PUBLIC clearcore)
target_link_libraries(clearcore PUBLIC lwip)
