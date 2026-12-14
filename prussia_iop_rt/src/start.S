# IOP module entry (_start): set $gp from the linker `_gp` symbol, then
# tail-jump to the module's `iop_main(argc, argv)` (arguments already in
# $a0/$a1, return address preserved for the loadcore caller).
# Absolute lui/addiu loads are used instead of `la`: in abicalls mode
# `la` expands to GOT-relative addressing that depends on a preset $gp.
	.set noreorder
	.section .text
	.global _start
_start:
	lui	$gp, %hi(_gp)
	addiu	$gp, $gp, %lo(_gp)
	j	iop_main
	nop
