//! Stack-trace unwinding (`ps2GetStackTrace` equivalent).
//!
//! Transcription of ps2sdk `ee/debug/src/callstack.c`
//! (Keith Packard's getretmips algorithm, AFL/ps2dev tree):
//! MIPS frames carry no frame pointers, so each return
//! address is scanned forward in the caller's code for the
//! epilogue patterns that restore `$ra` (`lw $31,off($sp)`
//! forms) and adjust `$sp` (`addiu`/`addu` forms, incl. the
//! `lui`/`ori $at` constant materialisation), yielding the
//! saved-`$ra` offset and stack adjustment for that frame.
//!
//! Deviations: upstream caches per-PC frame info in a 256
//! entry hash (perf only; omitted here, recomputed per
//! call), and stops when the chain reaches the `jal main`
//! call site. This port has no `main` symbol to compare
//! against, so unwinding stops at the first frame whose
//! info cannot be determined or whose saved `$ra` is null
//! (a `0` entry is written there, as upstream). The first
//! stored entry is the return address one level above the
//! direct caller of [`get_stack_trace`] — identical to
//! upstream, whose scan also starts from its own caller.

/// `lw $31,const($sp)` opcode mask/value.
const RESTORE_RETURNVAL: u32 = 0x8fbf_0000;
/// `ld $31,const($sp)` (EE 64-bit load form).
const RESTORE_RETURNVAL2: u32 = 0xdfbf_0000;
/// `lq $31,const($sp)` (EE quadword load form).
const RESTORE_RETURNVAL3: u32 = 0x7bbf_0000;
/// Immediate mask for the restore forms.
const RESTORE_MASK: u32 = 0xffff_0000;
/// `addiu $sp,$sp,const`.
const ADJUST_STACKP_C: u32 = 0x27bd_0000;
/// `addu $sp,$sp,$at`.
const ADJUST_STACKP_V: u32 = 0x03a1_e821;
/// `lui $at,const`.
const SET_UPPER_C: u32 = 0x3c01_0000;
/// `ori $at,$at,const`.
const OR_LOWER_C: u32 = 0x3421_0000;
/// `ori $at,$zero,const`.
const SET_LOWER_C: u32 = 0x3401_0000;
/// `jr $ra`.
const RETURN: u32 = 0x03e0_0008;
/// Upstream scan bound: instructions are only scanned
/// below this program-area address.
const RA_SCAN_LIMIT: u32 = 0x20_0000;

/// Leaf capture of the caller's `$ra`/`$sp`: returns the
/// return address into the direct caller of this helper
/// plus the stack pointer at the call site. A `global_asm`
/// definition was tried first but its bytes land in a
/// section biostation's kernel linkfile rejects (BSS
/// non-zero error), so this uses a plain leaf `asm!`
/// (no frame is emitted for it: `nostack`, register-only).
#[inline(never)]
fn caller_ra_sp() -> (u32, u32) {
    let ra: u32;
    let sp: u32;
    unsafe {
        core::arch::asm!(
            "move {ra}, $31",
            "move {sp}, $29",
            ra = out(reg) ra,
            sp = out(reg) sp,
            options(nomem, nostack),
        );
    }
    (ra, sp)
}

fn load32(addr: u32) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

/// Scan the code at `ra` for one frame's restore offset
/// (bytes) and stack adjustment (bytes); `None` when the
/// adjustment cannot be determined (upstream's "punt").
fn frame_info(ra: u32) -> Option<(i32, i32)> {
    let mut addr = ra;
    let mut limit = RA_SCAN_LIMIT;
    let mut ra_offset: i32 = 0;
    let mut sp_adjust: i32 = -1;
    let mut found_ra = false;
    let mut found_sp = false;
    let mut const_upper: u32 = 0;
    let mut const_lower: u32 = 0;
    let mut found_upper = false;
    let mut found_lower = false;
    while !(found_ra && found_sp) && addr < limit {
        let inst = load32(addr);
        if inst & RESTORE_MASK == RESTORE_RETURNVAL
            || inst & RESTORE_MASK == RESTORE_RETURNVAL2
            || inst & RESTORE_MASK == RESTORE_RETURNVAL3
        {
            ra_offset = (inst & !RESTORE_MASK) as i32;
            found_ra = true;
        } else if inst & RESTORE_MASK == ADJUST_STACKP_C {
            sp_adjust = (inst & !RESTORE_MASK) as i32;
            // sign-extend the 16-bit immediate
            if sp_adjust & 0x8000 != 0 {
                sp_adjust -= 0x1_0000;
            }
            found_sp = true;
        } else if inst == ADJUST_STACKP_V {
            sp_adjust = 0;
            found_sp = true;
        } else if inst & RESTORE_MASK == SET_UPPER_C {
            const_upper = inst & !RESTORE_MASK;
            const_lower = 0;
            found_upper = true;
        } else if inst & RESTORE_MASK == OR_LOWER_C {
            const_lower = inst & !RESTORE_MASK;
            found_lower = true;
        } else if inst & RESTORE_MASK == SET_LOWER_C {
            const_lower = inst & !RESTORE_MASK;
            const_upper = 0;
            found_lower = true;
        } else if inst == RETURN {
            limit = addr + 8;
        }
        addr += 4;
    }
    if sp_adjust == 0 && (found_upper || found_lower) {
        sp_adjust = ((const_upper << 16) | const_lower) as i32;
    }
    if sp_adjust <= 0 {
        None
    } else {
        Some((ra_offset, sp_adjust))
    }
}

/// Fill `results` with the return-address chain starting
/// one level above the caller (upstream `ps2GetStackTrace`
/// semantics: each stored entry is the saved `$ra` minus
/// 8, the caller's delay-slot discount). Unwinding stops
/// by writing a null entry when a frame cannot be decoded
/// or yields a null `$ra`; entries past the stop point are
/// left untouched (zero-init the buffer, as upstream
/// callers do, to get a clean null-terminated trace).
#[inline(never)]
pub fn get_stack_trace(results: &mut [*mut u32]) {
    if results.is_empty() {
        return;
    }
    // Naked capture: $ra points into this function (after
    // the jal), $sp is this function's frame base. One
    // manual unwind step from there lands exactly on the
    // upstream starting state (caller's return address +
    // caller's frame base) without storing an entry.
    let (ra0, sp0) = caller_ra_sp();
    let Some((off, adj)) = frame_info(ra0) else {
        results[0] = core::ptr::null_mut();
        return;
    };
    let mut sp = sp0.wrapping_add(adj as u32);
    let mut ra = load32(sp0.wrapping_add(off as u32));
    let mut idx = 0usize;
    loop {
        if ra == 0 {
            if idx < results.len() {
                results[idx] = core::ptr::null_mut();
            }
            break;
        }
        let Some((off, adj)) = frame_info(ra) else {
            if idx < results.len() {
                results[idx] = core::ptr::null_mut();
            }
            break;
        };
        let next_ra = load32(sp.wrapping_add(off as u32));
        sp = sp.wrapping_add(adj as u32);
        if idx >= results.len() {
            break;
        }
        if next_ra == 0 {
            results[idx] = core::ptr::null_mut();
            break;
        }
        results[idx] = (next_ra.wrapping_sub(8)) as *mut u32;
        idx += 1;
        ra = next_ra;
        if idx >= results.len() {
            break;
        }
    }
}
