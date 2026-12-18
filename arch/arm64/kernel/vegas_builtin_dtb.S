/* SPDX-License-Identifier: GPL-2.0 */
	.section .rodata, "a"
	.balign 8
	.globl __vegas_builtin_dtb_start
__vegas_builtin_dtb_start:
	.incbin "$HOME/mt6835-mainline/build/mt6835-motorola-vegas.dtb"
	.globl __vegas_builtin_dtb_end
__vegas_builtin_dtb_end:
	.balign 8
