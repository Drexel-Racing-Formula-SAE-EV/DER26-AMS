/* DER26 bootloader: first 32 KB. RAM is the top 4 KB (SRAM2 end) only, so the
 * AMS application's .noinit records in the main RAM survive. Author: Mahad Faisal* (2026) */
ENTRY(Reset_Handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
  RAM   (xrw) : ORIGIN = 0x2007F000, LENGTH = 4K - 32  /* top 32 B: DFU request */
}
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >FLASH
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } >RAM AT>FLASH
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } >RAM
  ASSERT(_ebss + 1024 <= _estack, "less than 1 KB of bootloader stack")
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) }
}
