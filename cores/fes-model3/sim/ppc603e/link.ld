/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for directed exception test (program.S). */
OUTPUT_ARCH(powerpc:common)
ENTRY(_start)
SECTIONS
{
    .vec_lo 0x00000000 : { *(.vec_lo) }
    .text   0x00010000 : { *(.text*) *(.rodata*) }
    .data   0x00030000 : { *(.data*) *(.sdata*) }
    .bss    0x00040000 : { *(.bss*) *(.sbss*) }
    .vec_hi 0xFFF00000 : { *(.vec_hi) }
}
