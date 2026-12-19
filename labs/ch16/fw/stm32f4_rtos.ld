/* stm32f4_rtos.ld: Chapter 15's memory layout plus a .noinit section.
 * Variables in .noinit are neither copied nor zeroed at reset, so on a real
 * chip they survive a watchdog or software reset (not a power cut): a place
 * for the "black box" note about why the chip reset (Section 16.6). */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
  CCM   (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
}
_estack = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text   : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  _sidata = LOADADDR(.data);
  .data   : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > SRAM AT > FLASH
  .bss    : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > SRAM
  .noinit (NOLOAD) : { . = ALIGN(4); *(.noinit*) . = ALIGN(4); } > SRAM
  .ccm (NOLOAD) : { *(.ccm*) } > CCM
  _stack_check = ADDR(.noinit) + SIZEOF(.noinit) + 2K;   /* main stack: 2 KB */
  ASSERT(_stack_check <= _estack, "RAM full: less than 2 KB left for the main stack")
}
