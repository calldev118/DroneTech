/* stm32f4.ld: where everything goes in an STM32F405/407 (1 MB flash, 128 KB SRAM).
 * CCM RAM (64 KB at 0x10000000) is fast but the DMA cannot reach it, so nothing
 * that a DMA stream touches may be placed there. */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
  CCM   (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
}
_estack = ORIGIN(SRAM) + LENGTH(SRAM);        /* the stack grows down from the top */

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH          /* vector table first */
  .text   : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  _sidata = LOADADDR(.data);                              /* initial values in flash */
  .data   : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > SRAM AT > FLASH
  .bss    : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > SRAM
  .ccm (NOLOAD) : { *(.ccm*) } > CCM
  _heap_stack_check = _ebss + 4K;                         /* keep >= 4 KB for the stack */
  ASSERT(_heap_stack_check <= _estack, "RAM full: less than 4 KB left for the stack")
}
