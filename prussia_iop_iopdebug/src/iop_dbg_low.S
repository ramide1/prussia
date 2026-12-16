/* Low-level IOP "debug" helper functions.
 *
 * Transliteration of ps2sdk iop/debug/iopdebug/src/iop_dbg_low.S
 * (AFL 2.0, ps2dev). Register names are the plain o32 names GNU as
 * uses with `-mabi=32 -march=mips1`, so upstream's as_reg_compat.h
 * macros are unnecessary here; the COP0 register numbers are spelled
 * inline (IOP_COP0_BPC=$3, BDA=$5, DCIC=$7, BADVADDR=$8, BDAM=$9,
 * BPCM=$11, STATUS=$12).
 */

	.set push
	.set noreorder
	.set noat

	.global iop_dbg_get_dcic
	.ent iop_dbg_get_dcic
iop_dbg_get_dcic:
			mfc0	$v0, $7
			nop
			jr	$ra
			nop
	.end iop_dbg_get_dcic

	.global iop_dbg_get_bpc
	.ent iop_dbg_get_bpc
iop_dbg_get_bpc:
			mfc0	$v0, $3
			nop
			jr	$ra
			nop
	.end iop_dbg_get_bpc

	.global iop_dbg_get_bpcm
	.ent iop_dbg_get_bpcm
iop_dbg_get_bpcm:
			mfc0	$v0, $11
			nop
			jr	$ra
			nop
	.end iop_dbg_get_bpcm

	.global iop_dbg_get_bda
	.ent iop_dbg_get_bda
iop_dbg_get_bda:
			mfc0	$v0, $5
			nop
			jr	$ra
			nop
	.end iop_dbg_get_bda

	.global iop_dbg_get_bdam
	.ent iop_dbg_get_bdam
iop_dbg_get_bdam:
			mfc0	$v0, $9
			nop
			jr	$ra
			nop
	.end iop_dbg_get_bdam

	.global iop_dbg_set_dcic
	.ent iop_dbg_set_dcic
iop_dbg_set_dcic:
			mtc0	$a0, $7
			nop
			jr	$ra
			nop
	.end iop_dbg_set_dcic

	.global iop_dbg_set_bpc
	.ent iop_dbg_set_bpc
iop_dbg_set_bpc:
			mtc0	$a0, $3
			nop
			jr	$ra
			nop
	.end iop_dbg_set_bpc

	.global iop_dbg_set_bpcm
	.ent iop_dbg_set_bpcm
iop_dbg_set_bpcm:
			mtc0	$a0, $11
			nop
			jr	$ra
			nop
	.end iop_dbg_set_bpcm

	.global iop_dbg_set_bda
	.ent iop_dbg_set_bda
iop_dbg_set_bda:
			mtc0	$a0, $5
			nop
			jr	$ra
			nop
	.end iop_dbg_set_bda

	.global iop_dbg_set_bdam
	.ent iop_dbg_set_bdam
iop_dbg_set_bdam:
			mtc0	$a0, $9
			nop
			jr	$ra
			nop
	.end iop_dbg_set_bdam

	.global _iop_dbg_set_bpda
	.ent _iop_dbg_set_bpda
_iop_dbg_set_bpda:
			mfc0	$t0, $7
			nop
			nop
			mtc0	$zero, $7
			nop
			nop

			mtc0	$a0, $5
			mtc0	$a1, $9

			li	$t1, ~(0x04000000 | 0x08000000)	/* ~(DR | DW) */
			and	$t0, $t0, $t1

			li	$t1, (0x80000000 | 0x02000000 | 0x00800000)	/* TR | DAE | DE */
			or	$t0, $t0, $t1
			or	$t0, $t0, $a2
			mtc0	$t0, $7
			nop
			jr	$ra
			nop
	.end _iop_dbg_set_bpda

	.global _iop_dbg_set_bpx
	.ent _iop_dbg_set_bpx
_iop_dbg_set_bpx:
			mfc0	$t0, $7
			nop
			nop
			mtc0	$zero, $7
			nop
			nop

			mtc0	$a0, $3
			mtc0	$a1, $11
			nop

			li	$t1, ~(0x00000002)	/* ~(PC) */
			and	$t0, $t0, $t1

			li	$t1, (0x80000000 | 0x01000000 | 0x00800000)	/* TR | PCE | DE */
			or	$t0, $t0, $t1
			or	$t0, $t0, $a2
			mtc0	$t0, $7
			nop
			jr	$ra
			nop
	.end _iop_dbg_set_bpx

	.set pop