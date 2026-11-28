/*
  Copyright (c) 2014-2015 Arduino LLC.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

/* Linker script to configure memory regions.
 * Need modifying for a specific board.
 *   FLASH.ORIGIN: starting address of flash
 *   FLASH.LENGTH: length of flash
 *   RAM.ORIGIN: starting address of RAM bank 0
 *   RAM.LENGTH: length of RAM bank 0
 */
MEMORY
{
  /* 16 KB bootloader below. Lower bank: vectors and everything interrupts may run or read.
     Upper bank: code that only runs in the foreground, a scratch block for testing and the
     grblHAL settings block. Flash writes go to the upper bank while interrupts run from the lower. */
  FLASH    (rx)  : ORIGIN = 0x00004000, LENGTH = 0x40000-0x4000
  FLASH_HI (rx)  : ORIGIN = 0x00040000, LENGTH = 0x7C000-0x40000
  RAM      (rwx) : ORIGIN = 0x20000000, LENGTH = 0x30000
}

/* Linker script to place sections and symbol values. Should be used together
 * with other linker script that defines memory regions FLASH and RAM.
 * It references following symbols, which must be defined in code:
 *   Reset_Handler : Entry of reset handler
 *
 * It defines following symbols, which code can use without definition:
 *   __exidx_start
 *   __exidx_end
 *   __copy_table_start__
 *   __copy_table_end__
 *   __zero_table_start__
 *   __zero_table_end__
 *   __etext
 *   __data_start__
 *   __preinit_array_start
 *   __preinit_array_end
 *   __init_array_start
 *   __init_array_end
 *   __fini_array_start
 *   __fini_array_end
 *   __data_end__
 *   __bss_start__
 *   __bss_end__
 *   __end__
 *   end
 *   __HeapLimit
 *   __StackLimit
 *   __StackTop
 *   __stack
 */
__nvs_start__ = 0x7E000;
__nvs_size__ = 0x2000;
__scratch_start__ = 0x7C000; /* $CCBANK test */

ENTRY(Reset_Handler)
EXTERN(exception_table)

SECTIONS
{
	.text :
	{
		__text_start__ = .;

		KEEP(*(.sketch_boot))

		. = ALIGN(0x4000);
		KEEP(*(.vectors))
		/* Interrupt context code in foreground-only files: grblHAL ISR_CODE, and callees found
		   by tools/check_banks.py. grbllib.c stays in this bank as a whole: it holds the core's
		   default hooks, called through pointers (stepperEnable wraps hal.stepper.enable). */
		*(.text.isr .text.isr.*)
		*(.text.gc_spindle_get .text.report_get_rt_flags_all .text.report_add_realtime)
		*(.text.pidf .text.pidf_reset .text.plan_get_current_block) /* Spindle sync (lathe build): called from the step interrupt. */
		*(EXCLUDE_FILE(*grbl/gcode.c.obj *grbl/settings.c.obj *grbl/report.c.obj *grbl/ngc_params.c.obj *grbl/ngc_expr.c.obj
		*grbl/ngc_flowctrl.c.obj *grbl/messages.c.obj *grbl/errors.c.obj *grbl/alarms.c.obj *grbl/crossbar.c.obj
		*grbl/kinematics/*.obj *grbl/vfs.c.obj *grbl/fs_embedded.c.obj *grbl/fs_ram.c.obj *grbl/fs_device.c.obj
		*grbl/stream_file.c.obj *grbl/stream_json.c.obj *grbl/stream_passthru.c.obj *grbl/regex.c.obj *grbl/utf8.c.obj
		*grbl/tool_change.c.obj *grbl/sleep.c.obj *grbl/strutils.c.obj *grbl/modbus.c.obj *grbl/modbus_rtu.c.obj
		*grbl/canbus.c.obj *grbl/encoders.c.obj *grbl/pid.c.obj *grbl/my_plugin.c.obj *grbl/nvs_buffer.c.obj
		*grbl/planner.c.obj *grbl/stepper2.c.obj
		*libclearcore.a:CoordinatedMotionController.cpp.obj *libclearcore.a:ArcInterpolator.cpp.obj
		*libclearcore.a:LinearInterpolator.cpp.obj *libclearcore.a:TrigLUT.cpp.obj *libclearcore.a:UnitConverter.cpp.obj
		*libclearcore.a:NvmManager.cpp.obj *libclearcore.a:EthernetTcp.cpp.obj *libclearcore.a:EthernetTcpClient.cpp.obj
		*libclearcore.a:EthernetTcpServer.cpp.obj *libclearcore.a:EthernetUdp.cpp.obj *libclearcore.a:EthernetUtils.cpp.obj
		*liblwip.a:* *networking/networking.c.obj *networking/sha1.c.obj *networking/base64.c.obj *networking/utils.c.obj *networking/dhcpserver.c.obj *src/enet.c.obj *libm.a:* *libstdc++.a:* *libc.a:libc_a-*printf*.o *libc.a:libc_a-dtoa.o *libc.a:libc_a-mprec.o
		*libc.a:libc_a-strtod.o *libc.a:libc_a-locale.o *libc.a:libc_a-*scanf*.o) .text*)

		KEEP(*(.init))
		KEEP(*(.fini))

		/* .ctors */
		*crtbegin.o(.ctors)
		*crtbegin?.o(.ctors)
		*(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
		*(SORT(.ctors.*))
		*(.ctors)

		/* .dtors */
 		*crtbegin.o(.dtors)
 		*crtbegin?.o(.dtors)
 		*(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
 		*(SORT(.dtors.*))
 		*(.dtors)

		. = ALIGN(4);
		/* preinit data */
		PROVIDE_HIDDEN (__preinit_array_start = .);
		KEEP(*(.preinit_array))
		PROVIDE_HIDDEN (__preinit_array_end = .);

		. = ALIGN(4);
		/* init data */
		PROVIDE_HIDDEN (__init_array_start = .);
		KEEP(*(SORT(.init_array.*)))
		KEEP(*(.init_array))
		PROVIDE_HIDDEN (__init_array_end = .);


		. = ALIGN(4);
		/* finit data */
		PROVIDE_HIDDEN (__fini_array_start = .);
		KEEP(*(SORT(.fini_array.*)))
		KEEP(*(.fini_array))
		PROVIDE_HIDDEN (__fini_array_end = .);

		*(EXCLUDE_FILE(*grbl/gcode.c.obj *grbl/settings.c.obj *grbl/report.c.obj *grbl/ngc_params.c.obj *grbl/ngc_expr.c.obj
		*grbl/ngc_flowctrl.c.obj *grbl/messages.c.obj *grbl/errors.c.obj *grbl/alarms.c.obj *grbl/crossbar.c.obj
		*grbl/kinematics/*.obj *grbl/vfs.c.obj *grbl/fs_embedded.c.obj *grbl/fs_ram.c.obj *grbl/fs_device.c.obj
		*grbl/stream_file.c.obj *grbl/stream_json.c.obj *grbl/stream_passthru.c.obj *grbl/regex.c.obj *grbl/utf8.c.obj
		*grbl/tool_change.c.obj *grbl/sleep.c.obj *grbl/strutils.c.obj *grbl/modbus.c.obj *grbl/modbus_rtu.c.obj
		*grbl/canbus.c.obj *grbl/encoders.c.obj *grbl/pid.c.obj *grbl/my_plugin.c.obj *grbl/nvs_buffer.c.obj
		*grbl/planner.c.obj *grbl/stepper2.c.obj
		*libclearcore.a:CoordinatedMotionController.cpp.obj *libclearcore.a:ArcInterpolator.cpp.obj
		*libclearcore.a:LinearInterpolator.cpp.obj *libclearcore.a:TrigLUT.cpp.obj *libclearcore.a:UnitConverter.cpp.obj
		*libclearcore.a:NvmManager.cpp.obj *libclearcore.a:EthernetTcp.cpp.obj *libclearcore.a:EthernetTcpClient.cpp.obj
		*libclearcore.a:EthernetTcpServer.cpp.obj *libclearcore.a:EthernetUdp.cpp.obj *libclearcore.a:EthernetUtils.cpp.obj
		*liblwip.a:* *networking/networking.c.obj *networking/sha1.c.obj *networking/base64.c.obj *networking/utils.c.obj *networking/dhcpserver.c.obj *src/enet.c.obj *libm.a:* *libstdc++.a:* *libc.a:libc_a-*printf*.o *libc.a:libc_a-dtoa.o *libc.a:libc_a-mprec.o
		*libc.a:libc_a-strtod.o *libc.a:libc_a-locale.o *libc.a:libc_a-*scanf*.o) .rodata*)
	} > FLASH

	/* Foreground only: may stall while settings are written */
	.text_hi :
	{
		*(.text*)
		*(.rodata*)
		KEEP(*(.eh_frame*))
	} > FLASH_HI

	.ARM.extab :
	{
		*(.ARM.extab* .gnu.linkonce.armextab.*)
	} > FLASH

	__exidx_start = .;
	.ARM.exidx :
	{
		*(.ARM.exidx* .gnu.linkonce.armexidx.*)
	} > FLASH
	__exidx_end = .;

	/* To copy multiple ROM to RAM sections,
	 * uncomment .copy.table section and,
	 * define __STARTUP_COPY_MULTIPLE in startup_ARMCMx.S */
	/*
	.copy.table :
	{
		. = ALIGN(4);
		__copy_table_start__ = .;
		LONG (__etext)
		LONG (__data_start__)
		LONG (__data_end__ - __data_start__)
		LONG (__etext2)
		LONG (__data2_start__)
		LONG (__data2_end__ - __data2_start__)
		__copy_table_end__ = .;
	} > FLASH
	*/

	/* To clear multiple BSS sections,
	 * uncomment .zero.table section and,
	 * define __STARTUP_CLEAR_BSS_MULTIPLE in startup_ARMCMx.S */
	/*
	.zero.table :
	{
		. = ALIGN(4);
		__zero_table_start__ = .;
		LONG (__bss_start__)
		LONG (__bss_end__ - __bss_start__)
		LONG (__bss2_start__)
		LONG (__bss2_end__ - __bss2_start__)
		__zero_table_end__ = .;
	} > FLASH
	*/

	__etext = .;

	.data : AT (__etext)
	{
		__data_start__ = .;
		*(vtable)
		*(.data*)

		KEEP(*(.jcr*))
		. = ALIGN(16);
		/* All data end */
		__data_end__ = .;

	} > RAM

	.bss :
	{
		. = ALIGN(4);
		__bss_start__ = .;
		*(.bss*)
		*(COMMON)
		. = ALIGN(4);
		__bss_end__ = .;
	} > RAM

	.heap (COPY):
	{
		__end__ = .;
		PROVIDE(end = .);
		*(.heap*)
		__HeapLimit = .;
	} > RAM

	/* .stack_dummy section doesn't contains any symbols. It is only
	 * used for linker to calculate size of stack sections, and assign
	 * values to stack symbols later */
	.stack_dummy (COPY):
	{
		*(.stack*)
	} > RAM

	/* Set stack top to end of RAM, and stack limit move down by
	 * size of stack_dummy section */
	__StackTop = ORIGIN(RAM) + LENGTH(RAM);
	__StackLimit = __StackTop - SIZEOF(.stack_dummy);
	PROVIDE(__stack = __StackTop);

	__ram_end__ = ORIGIN(RAM) + LENGTH(RAM) -1 ;

	/* Check if data + heap + stack exceeds RAM limit */
	ASSERT(__StackLimit >= __HeapLimit, "region RAM overflowed with stack")

	/* Settings are erased in the upper bank while interrupts run from the lower one */
	ASSERT(__etext + SIZEOF(.data) <= 0x40000, "interrupt code must fit in the lower flash bank")
}
