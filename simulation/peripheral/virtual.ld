/* SPDX-License-Identifier: GPL-3.0-or-later
 * Test address space for a freestanding ARM image. */
ENTRY(start)
MEMORY {
    ROM (rx)  : ORIGIN = 0x10000, LENGTH = 16K
    RAM (rw)  : ORIGIN = 0x20000, LENGTH = 16K
}
SECTIONS {
    .text : { KEEP(*(.start)) *(.text*) *(.rodata*) } > ROM
    .ARM.exidx : { *(.ARM.exidx*) } > ROM
    .data : { *(.data*) } > RAM
    .bss (NOLOAD) : {
        . = ALIGN(8);
        bss_begin = .;
        *(.bss*) *(COMMON)
        . = ALIGN(8);
        bss_end = .;
    } > RAM
    stack_top = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(SIZEOF(.data) == 0, "This startup only initializes BSS")
    ASSERT(bss_end <= stack_top - 1024, "Reserve stack space")
    /DISCARD/ : { *(.comment*) *(.note*) }
}
