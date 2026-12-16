# The assembler tries to reorder our instructions around delay slots.
# Since we want to preserve this order, disable the reordering feature.
.set noreorder

# Bootstrap routine for PruSSia. LLVM only needs a stack pointer, and the rest we can do in Rust.
.extern _rust_start
.global _start
_start:
	lui	$gp, %hi(_gp)
	addiu	$gp, $gp, %lo(_gp)
	lui	$sp, %hi(_stack_top)
	addiu	$sp, $sp, %lo(_stack_top)
	j	_rust_start		# Call Rust ($a0 = loader args ptr, preserved)
	nop

# Read coprocessor 0 Status register. This *could* be done with inline assembly, but I'm going to
# aim for compilation on stable.
.global _read_status
_read_status:
	jr	$ra			# Return to Rust...
	mfc0	$2, $12			# with the Status register value.

# Write coprocessor 0 Status register.
# $4 (a0) = value.
.global _write_status
_write_status:
	jr	$ra			# Return to Rust...
	mtc0	$4, $12			# after setting the Status register.

# Read coprocessor 0 BadVAddr register.
.global _read_badvaddr
_read_badvaddr:
	jr $ra
	mfc0	$2, $8

# Read coprocessor 0 Count register.
.global _read_timercount
_read_timercount:
	jr $ra
	mfc0	$2, $9

# Write coprocessor 0 Count register.
.global _write_timercount
_write_timercount:
	jr	$ra
	mtc0	$4, $9

# Read coprocessor 0 Compare register.
.global _read_compare
_read_compare:
	jr $ra
	mfc0	$2, $11

# Write coprocessor 0 Compare register.
.global _write_compare
_write_compare:
	jr	$ra
	mtc0	$4, $11

# Read coprocessor 0 EPC register.
.global _read_epc
_read_epc:
	jr $ra
	mfc0	$2, $14

# Write coprocessor 0 EPC register.
.global _write_epc
_write_epc:
	jr	$ra
	mtc0	$4, $14

# Read coprocessor 0 BadPAddr register.
.global _read_badpaddr
_read_badpaddr:
	jr $ra
	mfc0	$2, $23

# Write coprocessor 0 BadPAddr register.
.global _write_badpaddr
_write_badpaddr:
	jr	$ra
	mtc0	$4, $23

# Read coprocessor 0 ErrorEPC register.
.global _read_errorepc
_read_errorepc:
	jr $ra
	mfc0	$2, $30

# Write coprocessor 0 ErrorEPC register.
.global _write_errorepc
_write_errorepc:
	jr	$ra
	mtc0	$4, $30

# Read EE debug BPC register (hwbp.S equivalents).
.global _read_bpc
_read_bpc:
	jr $ra
	mfbpc	$2

# Write EE debug BPC register (sync.p in the delay slot).
.global _write_bpc
_write_bpc:
	mtbpc	$4
	jr	$ra
	sync.p

# Read EE debug IAB register.
.global _read_iab
_read_iab:
	jr $ra
	mfiab	$2

# Write EE debug IAB register.
.global _write_iab
_write_iab:
	jr	$ra
	mtiab	$4

# Read EE debug IABM register.
.global _read_iabm
_read_iabm:
	jr $ra
	mfiabm	$2

# Write EE debug IABM register.
.global _write_iabm
_write_iabm:
	jr	$ra
	mtiabm	$4

# Read EE debug DAB register.
.global _read_dab
_read_dab:
	jr $ra
	mfdab	$2

# Write EE debug DAB register.
.global _write_dab
_write_dab:
	jr	$ra
	mtdab	$4

# Read EE debug DABM register.
.global _read_dabm
_read_dabm:
	jr $ra
	mfdabm	$2

# Write EE debug DABM register.
.global _write_dabm
_write_dabm:
	jr	$ra
	mtdabm	$4

# Read EE debug DVB register.
.global _read_dvb
_read_dvb:
	jr $ra
	mfdvb	$2

# Write EE debug DVB register.
.global _write_dvb
_write_dvb:
	jr	$ra
	mtdvb	$4

# Read EE debug DVBM register.
.global _read_dvbm
_read_dvbm:
	jr $ra
	mfdvbm	$2

# Write EE debug DVBM register.
.global _write_dvbm
_write_dvbm:
	jr	$ra
	mtdvbm	$4

# Read coprocessor 0 Perf/PCCR register.
.global _read_pccr
_read_pccr:
	jr $ra
	mfps	$2, 0

# Write coprocessor 0 Perf/PCCR register.
.global _write_pccr
_write_pccr:
	jr $ra
	mtps	$4, 0

# Read coprocessor 0 PCR0 register.
.global _read_pcr0
_read_pcr0:
	jr $ra
	mfpc	$2, 0

# Write coprocessor 0 PCR0 register.
.global _write_pcr0
_write_pcr0:
	jr $ra
	mtpc	$4, 0

# Read coprocessor 1 PCR1 register.
.global _read_pcr1
_read_pcr1:
	jr $ra
	mfpc	$2, 1

# Write coprocessor 1 PCR1 register.
.global _write_pcr1
_write_pcr1:
	jr $ra
	mtpc	$4, 1


# Read a u64 atomically. In mips32 mode GAS would expand a plain `ld`
# into an lw pair (and the original mask/shift dance then discarded the
# high half), so select mips64 explicitly to emit one real `ld` into the
# even/odd return pair $2/$3 (o32 u64 return: lo=$2, hi=$3).
# $4 (a0) = address.
.global _read_u64
_read_u64:
	.set mips64
	ld	$2, 0($4)
	.set mips32
	jr	$ra			# And return to caller.
	nop

# Write a u64 atomically as ONE doubleword store. This matters for
# device registers such as the GS privileged set, which ps2sdk and the
# kernel always access with a single `sd`; two 32-bit stores (which is
# what GAS expands `sd` to in mips32 mode, and what LLVM emits for a
# volatile u64 store on this target) are not equivalent on hardware.
# Argument layout (o32): $4 = address, then the u64 value in the next
# even/odd pair, i.e. $6 = low bits, $7 = high bits ($5 is the o32
# alignment gap for a 64-bit argument after one 32-bit argument).
.global _write_u64
_write_u64:
	.set mips64
	sd	$6, 0($4)
	.set mips32
	jr	$ra
	nop
