/* Test address space for emulator, not a P3041 or TMS570 board map. */
ENTRY(reset_model)
SECTIONS {
  . = 0x10000;
  .text : { KEEP(*(.text*)) }
  .rodata : { *(.rodata*) *(.srodata*) }
  .data : { *(.data*) *(.sdata*) }
  .bss : { KEEP(*(.bss*)) *(.sbss*) *(COMMON) }
  /DISCARD/ : { *(.comment*) *(.note*) }
}
