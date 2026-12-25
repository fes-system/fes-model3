/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for freestanding C torture test (torture.c). */
OUTPUT_ARCH(powerpc:common)
ENTRY(_start)
SECTIONS
{
    .text   0x00010000 : { *(.text.boot) *(.text*) *(.rodata*) }
    .data   0x00030000 : { *(.data*) *(.sdata*) }
    .bss    0x00040000 : { *(.bss*) *(.sbss*) }
    .vec_hi 0xFFF00000 : { *(.vec_hi) }
}
