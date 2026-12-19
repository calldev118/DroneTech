ENTRY(Reset_Handler)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 256K
         SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 64K }
_estack = ORIGIN(SRAM) + LENGTH(SRAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) } > FLASH
  .data : { *(.data*) } > SRAM AT > FLASH
  .bss  : { *(.bss*) *(COMMON) } > SRAM
}
