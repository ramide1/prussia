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

# ---------------------------------------------------------------------
# EEDEBUG exception stubs (transliteration of
# ps2sdk ee/eedebug/src/ee_exceptions.S, AFL 2.0): frame save/restore
# plus level-1/level-2 vectors. Frame/stack buffers and the two
# dispatcher entry points are defined in prussia_kernel::eedebug.
# COP0 register numbers: Status=12, Cause=13, EPC=14, ErrorEPC=30,
# BadVAddr=8 (EE_COP0_* in ee_cop0_defs.h). EE_BPC_BED = (1 << 15).
# Absolute addressing only below (exception stubs): nopic makes
# lui/addiu absolute instead of GOT-relative (R_MIPS_GOT16
# truncation with the static EE link, verified 2026-12-16).
# sq/lq/mfhi1 are R5900 EE opcodes: the _read_u64 section above left
# the assembler in generic mips32 mode, which rejects them, so
# re-select the r5900 arch explicitly (verified 2026-12-16).
	.set arch=r5900
	.set nopic

.local _ee_save_frame
.ent _ee_save_frame
_ee_save_frame:
			sq	$zero, 0x000($s0)
.set push
.set noat
			sq	$at,   0x010($s0)
.set pop
			sq	$v0,   0x020($s0)
			sq	$v1,   0x030($s0)
			sq	$a0,   0x040($s0)
			sq	$a1,   0x050($s0)
			sq	$a2,   0x060($s0)
			sq	$a3,   0x070($s0)
			sq	$t0,   0x080($s0)
			sq	$t1,   0x090($s0)
			sq	$t2,   0x0A0($s0)
			sq	$t3,   0x0B0($s0)
			sq	$t4,   0x0C0($s0)
			sq	$t5,   0x0D0($s0)
			sq	$t6,   0x0E0($s0)
			sq	$t7,   0x0F0($s0)
			sq	$s1,   0x110($s0)
			sq	$s2,   0x120($s0)
			sq	$s3,   0x130($s0)
			sq	$s4,   0x140($s0)
			sq	$s5,   0x150($s0)
			sq	$s6,   0x160($s0)
			sq	$s7,   0x170($s0)
			sq	$t8,   0x180($s0)
			sq	$t9,   0x190($s0)
			sq	$k1,   0x1B0($s0)
			sq	$gp,   0x1C0($s0)
			sq	$fp,   0x1E0($s0)
			mfc0	$t1, $12
			sw	$t1,   0x200($s0)
			mfc0	$t1, $13
			sw	$t1,   0x204($s0)
			mfc0	$t1, $14
			sw	$t1,   0x208($s0)
			mfc0	$t1, $30
			sw	$t1,   0x20C($s0)
			mfc0	$t1, $8
			sw	$t1,   0x210($s0)
			mfhi	$t1
			sw	$t1,   0x214($s0)
			mfhi1	$t1
			sw	$t1,   0x218($s0)
			mflo	$t1
			sw	$t1,   0x21C($s0)
			mflo1	$t1
			sw	$t1,   0x220($s0)
			mfsa	$t1
			sw	$t1,   0x224($s0)
			mfbpc	$t1
			sw	$t1,   0x228($s0)
			sync.l
			li	$t1, (1 << 15)
			mtbpc	$t1
			mfiab	$t1
			sw	$t1,   0x22C($s0)
			mfiabm	$t1
			sw	$t1,   0x230($s0)
			mfdab	$t1
			sw	$t1,   0x234($s0)
			mfdabm	$t1
			sw	$t1,   0x238($s0)
			mfdvb	$t1
			sw	$t1,   0x23C($s0)
			mfdvbm	$t1
			sw	$t1,   0x240($s0)
			jr	$ra
			nop
.end _ee_save_frame

.global _ee_load_frame
.ent _ee_load_frame
_ee_load_frame:
			lq	$zero, 0x000($s0)
.set push
.set noat
			lq	$at,   0x010($s0)
.set pop
			lq	$v0,   0x020($s0)
			lq	$v1,   0x030($s0)
			lq	$a0,   0x040($s0)
			lq	$a1,   0x050($s0)
			lq	$a2,   0x060($s0)
			lq	$a3,   0x070($s0)
			lq	$t1,   0x090($s0)
			lq	$t2,   0x0A0($s0)
			lq	$t3,   0x0B0($s0)
			lq	$t4,   0x0C0($s0)
			lq	$t5,   0x0D0($s0)
			lq	$t6,   0x0E0($s0)
			lq	$t7,   0x0F0($s0)
			lq	$s1,   0x110($s0)
			lq	$s2,   0x120($s0)
			lq	$s3,   0x130($s0)
			lq	$s4,   0x140($s0)
			lq	$s5,   0x150($s0)
			lq	$s6,   0x160($s0)
			lq	$s7,   0x170($s0)
			lq	$t8,   0x180($s0)
			lq	$t9,   0x190($s0)
			lq	$k0,   0x1A0($s0)
			lq	$k1,   0x1B0($s0)
			lq	$gp,   0x1C0($s0)
			lq	$sp,   0x1D0($s0)
			lq	$fp,   0x1E0($s0)
			lw	$t0,   0x200($s0)
			mtc0	$t0, $12
			lw	$t0,   0x204($s0)
			mtc0	$t0, $13
			lw	$t0,   0x208($s0)
			mtc0	$t0, $14
			lw	$t0,   0x20C($s0)
			mtc0	$t0, $30
			lw	$t0,   0x210($s0)
			mtc0	$t0, $8
			lw	$t0,   0x214($s0)
			mthi	$t0
			lw	$t0,   0x218($s0)
			mthi1	$t0
			lw	$t0,   0x21C($s0)
			mtlo	$t0
			lw	$t0,   0x220($s0)
			mtlo1	$t0
			lw	$t0,   0x224($s0)
			mtsa	$t0
			lw	$t0,   0x22C($s0)
			mtiab	$t0
			lw	$t0,   0x230($s0)
			mtiabm	$t0
			lw	$t0,   0x234($s0)
			mtdab	$t0
			lw	$t0,   0x238($s0)
			mtdabm	$t0
			lw	$t0,   0x23C($s0)
			mtdvb	$t0
			lw	$t0,   0x240($s0)
			mtdvbm	$t0
			sync.p
			lw	$t0,   0x228($s0)
			mtbpc	$t0
			sync.p
			jr	$ra
			lq	$t0,   0x080($s0)
.end _ee_load_frame

.global __ee_level2_ex_vector
.ent __ee_level2_ex_vector
__ee_level2_ex_vector:
			nop
			nop
			nop
			j	__ee_level2_ex_handler
			nop
			nop
			nop
			nop
.end __ee_level2_ex_vector

.global __ee_level1_ex_vector
.ent __ee_level1_ex_vector
__ee_level1_ex_vector:
			nop
			nop
			lui	$k0, %hi(__ee_ex_l1_frame)
			addiu	$k0, $k0, %lo(__ee_ex_l1_frame)
			sq	$s0, 0x100($k0)
			sq	$zero, 0x1A0($k0)
			sq	$sp, 0x1D0($k0)
			sq	$ra, 0x1F0($k0)
			lui	$sp, %hi(__ee_ex_l1_stack + (8 * 1024))
			addiu	$sp, $sp, %lo(__ee_ex_l1_stack + (8 * 1024))
			move	$s0, $k0
			bal	_ee_save_frame
			nop
			lui	$t9, %hi(ee_level1_ex_dispatcher)
			addiu	$t9, $t9, %lo(ee_level1_ex_dispatcher)
			jalr	$t9
			move	$a0, $s0
			bal	_ee_load_frame
			nop
			lq	$ra, 0x1F0($s0)
			lq	$s0, 0x100($s0)
			sync.l
			eret
			nop
			nop
.end __ee_level1_ex_vector

.global __ee_level2_ex_handler
.ent __ee_level2_ex_handler
__ee_level2_ex_handler:
			nop
			nop
			sq	$k0, -0x20($0)
			lui	$k0, %hi(__ee_ex_l2_frame)
			addiu	$k0, $k0, %lo(__ee_ex_l2_frame)
			sq	$s0, 0x100($k0)
			sq	$sp, 0x1D0($k0)
			lq	$sp, -0x20($0)
			sq	$sp, 0x1A0($k0)
			sq	$ra, 0x1F0($k0)
			lui	$sp, %hi(__ee_ex_l2_stack + (16 * 1024))
			addiu	$sp, $sp, %lo(__ee_ex_l2_stack + (16 * 1024))
			move	$s0, $k0
			bal	_ee_save_frame
			nop
			lui	$t9, %hi(ee_level2_ex_dispatcher)
			addiu	$t9, $t9, %lo(ee_level2_ex_dispatcher)
			jalr	$t9
			move	$a0, $s0
			bal	_ee_load_frame
			nop
			lq	$ra, 0x1F0($s0)
			lq	$s0, 0x100($s0)
			sync.l
			eret
			nop
			nop
.end __ee_level2_ex_handler

# _mcount stub (transliteration of ee/libprofglue prof.c asm):
# saves ra/at/a0-a3, calls __mcount(frompc=$at, selfpc=$ra),
# restores, and returns to the caller's return address held in
# $at at entry (GCC -pg convention: ra was already decremented
# by 8 by the generated prologue stub).
.set push
.set noreorder
.set noat
.global _mcount
.ent _mcount
_mcount:
	daddiu $sp, $sp, -56
	sd   $ra, 0($sp)
	sd   $at, 8($sp)
	sd   $a0, 16($sp)
	sd   $a1, 24($sp)
	sd   $a2, 32($sp)
	sd   $a3, 40($sp)
	move $a0, $at
	move $a1, $ra
	jal  __mcount
	nop
	ld   $ra, 0($sp)
	ld   $at, 8($sp)
	ld   $a0, 16($sp)
	ld   $a1, 24($sp)
	ld   $a2, 32($sp)
	ld   $a3, 40($sp)
	daddiu $sp, $sp, 56
	jr   $ra
	move $ra, $at
.end _mcount
.set pop
	
# Weak fallbacks so binaries that do not link prussia_kernel
# (eedebug frames/stacks/dispatchers) or prussia_libc (__mcount)
# still link: routines.o is one object pulled in by _start.
# Strong definitions in those crates win when linked.
.weak __ee_ex_l1_frame
.weak __ee_ex_l2_frame
.weak __ee_ex_l1_stack
.weak __ee_ex_l2_stack
.weak ee_level1_ex_dispatcher
.weak ee_level2_ex_dispatcher
.weak __mcount
	.bss
	.align 7
__ee_ex_l1_frame:
	.space 580
__ee_ex_l2_frame:
	.space 580
	.align 7
__ee_ex_l1_stack:
	.space 8192
__ee_ex_l2_stack:
	.space 16384
	.text
ee_level1_ex_dispatcher:
ee_level2_ex_dispatcher:
__mcount:
	jr	$ra
	nop
	.set pic
