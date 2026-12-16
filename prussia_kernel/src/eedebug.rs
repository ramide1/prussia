//! EEDEBUG register/dispatcher layer (`ee/eedebug/src/ee_debug.c`
//! + `ee_dbg_low.S` setters, AFL 2.0): BPC accessors and
//! clear/set helpers over [`crate::hwbp`], plus eedebug's own
//! level-1/level-2 handler tables and dispatchers.
//!
//! Install/remove transliterate upstream exactly (2026-12-16
//! fifth pass): level 2 copies the 32-byte
//! `__ee_level2_ex_vector` stub over the kernel debug vector
//! at 0x80000100 under `ee_set_opmode(0)` (original 128 bytes
//! saved); level 1 patches the per-cause kernel handler table
//! entries (VTLB refill 1..=3, common 4..=7 and 10..=13) to
//! `__ee_level1_ex_vector`, saving the old entries. The asm
//! stubs live in `prussia_rt::routines.S`; frames/stacks are
//! the statics below. **Warning**: after install, exceptions
//! reach these dispatchers instead of the BIOS handlers for
//! the hooked causes — handlers registered via
//! `set_level1_handler` must handle or safely ignore every
//! hooked cause, or the program will misbehave. The stub
//! epilogue re-enters via `eret` with the loaded frame, it
//! does not chain to the old BIOS handler (upstream design).

use crate::hwbp::*;

/// `EE_ExceptionHandler` — handler receiving the register frame.
pub type ExceptionHandler = fn(&mut RegFrame) -> i32;

/// `EE_RegFrame` (`ps2_debug.h`): 32 GPRs as 128-bit slots, then
/// the COP0 scalar fields.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RegFrame {
    /// `$zero` slot.
    pub zero: [u32; 4],
    /// `$at` slot.
    pub at: [u32; 4],
    /// `$v0` slot.
    pub v0: [u32; 4],
    /// `$v1` slot.
    pub v1: [u32; 4],
    /// `$a0` slot.
    pub a0: [u32; 4],
    /// `$a1` slot.
    pub a1: [u32; 4],
    /// `$a2` slot.
    pub a2: [u32; 4],
    /// `$a3` slot.
    pub a3: [u32; 4],
    /// `$t0` slot.
    pub t0: [u32; 4],
    /// `$t1` slot.
    pub t1: [u32; 4],
    /// `$t2` slot.
    pub t2: [u32; 4],
    /// `$t3` slot.
    pub t3: [u32; 4],
    /// `$t4` slot.
    pub t4: [u32; 4],
    /// `$t5` slot.
    pub t5: [u32; 4],
    /// `$t6` slot.
    pub t6: [u32; 4],
    /// `$t7` slot.
    pub t7: [u32; 4],
    /// `$s0` slot.
    pub s0: [u32; 4],
    /// `$s1` slot.
    pub s1: [u32; 4],
    /// `$s2` slot.
    pub s2: [u32; 4],
    /// `$s3` slot.
    pub s3: [u32; 4],
    /// `$s4` slot.
    pub s4: [u32; 4],
    /// `$s5` slot.
    pub s5: [u32; 4],
    /// `$s6` slot.
    pub s6: [u32; 4],
    /// `$s7` slot.
    pub s7: [u32; 4],
    /// `$t8` slot.
    pub t8: [u32; 4],
    /// `$t9` slot.
    pub t9: [u32; 4],
    /// `$k0` slot.
    pub k0: [u32; 4],
    /// `$k1` slot.
    pub k1: [u32; 4],
    /// `$gp` slot.
    pub gp: [u32; 4],
    /// `$sp` slot.
    pub sp: [u32; 4],
    /// `$fp` slot.
    pub fp: [u32; 4],
    /// `$ra` slot.
    pub ra: [u32; 4],
    /// COP0 Status.
    pub status: u32,
    /// COP0 Cause.
    pub cause: u32,
    /// COP0 EPC.
    pub epc: u32,
    /// COP0 ErrorEPC.
    pub errorepc: u32,
    /// COP0 BadVAddr.
    pub badvaddr: u32,
    /// HI register.
    pub hi: u32,
    /// HI1.
    pub hi1: u32,
    /// LO register.
    pub lo: u32,
    /// LO1.
    pub lo1: u32,
    /// Sa field.
    pub sa: u32,
    /// Debug BPC.
    pub bpc: u32,
    /// Debug IAB.
    pub iab: u32,
    /// Debug IABM.
    pub iabm: u32,
    /// Debug DAB.
    pub dab: u32,
    /// Debug DABM.
    pub dabm: u32,
    /// Debug DVB.
    pub dvb: u32,
    /// Debug DVBM.
    pub dvbm: u32,
}

const _: () = assert!(core::mem::size_of::<RegFrame>() == 32 * 16 + 17 * 4);

static mut L1_HANDLERS: [Option<ExceptionHandler>; 16] = [None; 16];
static mut L2_HANDLERS: [Option<ExceptionHandler>; 4] = [None; 4];

/// Default eedebug handler (`_def_ee_ex_handler`): spins forever,
/// exactly upstream.
pub fn default_handler(_frame: &mut RegFrame) -> i32 {
    loop {}
}

/// `M_EE_GET_CAUSE_EXCODE` (`ee_cop0_defs.h`).
pub fn cause_excode(cause: u32) -> u32 {
    (cause >> 2) & 0x1f
}

/// `M_EE_GET_CAUSE_EXC2` (`ee_cop0_defs.h`).
pub fn cause_exc2(cause: u32) -> u32 {
    (cause >> 16) & 0x7
}

/// Level-1 dispatcher (`ee_level1_ex_dispatcher`): routes by
/// Cause.ExcCode (0..=15 tabled; upstream indexes unchecked —
/// out-of-table codes are dropped here, documented guard).
pub fn level1_dispatcher(frame: &mut RegFrame) {
    let excode = cause_excode(frame.cause) as usize;
    if excode < 16 {
        let handler = unsafe { L1_HANDLERS[excode] };
        if let Some(h) = handler {
            let _ = h(frame);
        }
    }
}

/// Level-2 dispatcher (`ee_level2_ex_dispatcher`): routes by
/// Cause.Exc2 (0..=3 tabled, same guard as level 1).
pub fn level2_dispatcher(frame: &mut RegFrame) {
    let exc2 = cause_exc2(frame.cause) as usize;
    if exc2 < 4 {
        let handler = unsafe { L2_HANDLERS[exc2] };
        if let Some(h) = handler {
            let _ = h(frame);
        }
    }
}

/// `ee_dbg_get_level1_handler` (causes 0..=13, upstream range).
pub fn get_level1_handler(cause: i32) -> Option<ExceptionHandler> {
    if !(0..=13).contains(&cause) {
        return None;
    }
    unsafe { L1_HANDLERS[cause as usize] }
}

/// `ee_dbg_set_level1_handler`: installs and returns the old
/// handler (upstream wraps the swap in DIntr/EIntr; here the
/// swap runs under `interrupts::free`).
pub fn set_level1_handler(cause: i32, handler: Option<ExceptionHandler>) -> Option<ExceptionHandler> {
    if !(0..=13).contains(&cause) {
        return None;
    }
    prussia_rt::interrupts::free(|| {
        let old = unsafe { L1_HANDLERS[cause as usize] };
        unsafe { L1_HANDLERS[cause as usize] = handler };
        old
    })
}

/// `ee_dbg_get_level2_handler` (causes 0..=3).
pub fn get_level2_handler(cause: i32) -> Option<ExceptionHandler> {
    if !(0..=3).contains(&cause) {
        return None;
    }
    unsafe { L2_HANDLERS[cause as usize] }
}

/// `ee_dbg_set_level2_handler`.
pub fn set_level2_handler(cause: i32, handler: Option<ExceptionHandler>) -> Option<ExceptionHandler> {
    if !(0..=3).contains(&cause) {
        return None;
    }
    prussia_rt::interrupts::free(|| {
        let old = unsafe { L2_HANDLERS[cause as usize] };
        unsafe { L2_HANDLERS[cause as usize] = handler };
        old
    })
}

/// Level-1 register frame (asm stub target; `__ee_ex_l1_frame`).
#[no_mangle]
pub static mut __ee_ex_l1_frame: RegFrame = unsafe { core::mem::zeroed() };
/// Level-2 register frame (asm stub target; `__ee_ex_l2_frame`).
#[no_mangle]
pub static mut __ee_ex_l2_frame: RegFrame = unsafe { core::mem::zeroed() };
/// Level-1 exception stack (8 KiB; `__ee_ex_l1_stack`).
#[no_mangle]
pub static mut __ee_ex_l1_stack: [u128; 512] = [0; 512];
/// Level-2 exception stack (16 KiB; `__ee_ex_l2_stack`).
#[no_mangle]
pub static mut __ee_ex_l2_stack: [u128; 1024] = [0; 1024];

static mut SAVED_DBG_VECTOR: [u8; 128] = [0; 128];
static mut OLD_L1_HANDLERS: [usize; 16] = [0; 16];
static mut INSTALLED_LEVELS: i32 = 0;

extern "C" {
    static __ee_level1_ex_vector: u8;
    static __ee_level2_ex_vector: u8;
}

/// C ABI dispatcher entry used by the asm level-1 stub
/// (`ee_level1_ex_dispatcher` in ee_debug.c).
#[no_mangle]
pub extern "C" fn ee_level1_ex_dispatcher(frame: *mut RegFrame) {
    if !frame.is_null() {
        level1_dispatcher(unsafe { &mut *frame });
    }
}

/// C ABI dispatcher entry used by the asm level-2 stub.
#[no_mangle]
pub extern "C" fn ee_level2_ex_dispatcher(frame: *mut RegFrame) {
    if !frame.is_null() {
        level2_dispatcher(unsafe { &mut *frame });
    }
}

fn intr_was_enabled() -> bool {
    prussia_rt::cop0::Status::load().contains(prussia_rt::cop0::Status::IE)
}

/// `ee_dbg_install(levels)` (ee_debug.c): bit 1 installs the
/// level-1 table hook, bit 2 the level-2 vector. Returns 0 on
/// success, -1 when any requested level is already installed.
pub fn install(levels: i32) -> i32 {
    if unsafe { *core::ptr::addr_of!(INSTALLED_LEVELS) } & levels != 0 {
        return -1;
    }
    if levels & 1 != 0 {
        prussia_rt::interrupts::free(|| unsafe {
            *core::ptr::addr_of_mut!(L1_HANDLERS) = [None; 16];
        });
    }
    if levels & 2 != 0 {
        prussia_rt::interrupts::free(|| unsafe {
            *core::ptr::addr_of_mut!(L2_HANDLERS) = [None; 4];
        });
        let oldintr = intr_was_enabled();
        prussia_rt::interrupts::disable();
        let oldop = crate::ee_set_opmode(0);
        clr_bps();
        // Save the original debug vector (0x80 bytes at
        // 0x80000100), then copy our 32-byte stub over its head.
        unsafe {
            let src = 0x8000_0100usize as *const u8;
            let saved = core::ptr::addr_of_mut!(SAVED_DBG_VECTOR) as *mut u8;
            for i in 0..128 {
                *saved.add(i) = core::ptr::read_volatile(src.add(i));
            }
            let stub = core::ptr::addr_of!(__ee_level2_ex_vector);
            let dst = 0x8000_0100usize as *mut u8;
            for i in 0..32 {
                core::ptr::write_volatile(dst.add(i), core::ptr::read(stub.add(i)));
            }
        }
        crate::ee_set_opmode(oldop);
        if oldintr {
            prussia_rt::interrupts::enable();
        }
    }
    if levels & 1 != 0 {
        let vec1 = unsafe { core::ptr::addr_of!(__ee_level1_ex_vector) as *const u8 };
        for i in 1..=3i32 {
            unsafe {
                (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] =
                    crate::handlers::get_exception_handler(i);
            }
            crate::set_vtlb_refill_handler(i, vec1);
        }
        for i in 4..=7i32 {
            unsafe {
                (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] =
                    crate::handlers::get_exception_handler(i);
            }
            crate::set_vcommon_handler(i, vec1);
        }
        for i in 10..=13i32 {
            unsafe {
                (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] =
                    crate::handlers::get_exception_handler(i);
            }
            crate::set_vcommon_handler(i, vec1);
        }
    }
    crate::flush_cache(0);
    crate::flush_cache(2);
    unsafe { *core::ptr::addr_of_mut!(INSTALLED_LEVELS) |= levels };
    0
}

/// `ee_dbg_remove(levels)` (ee_debug.c), including upstream's
/// `_installed_levels &= other_bit` bookkeeping quirks.
pub fn remove(levels: i32) -> i32 {
    if !(1..=3).contains(&levels) {
        return -1;
    }
    let installed = unsafe { *core::ptr::addr_of!(INSTALLED_LEVELS) };
    if installed & levels == 0 {
        return -1;
    }
    if levels & installed & 2 != 0 {
        let oldintr = intr_was_enabled();
        prussia_rt::interrupts::disable();
        let oldop = crate::ee_set_opmode(0);
        clr_bps();
        unsafe {
            let saved = core::ptr::addr_of!(SAVED_DBG_VECTOR) as *const u8;
            let dst = 0x8000_0100usize as *mut u8;
            for i in 0..128 {
                core::ptr::write_volatile(dst.add(i), *saved.add(i));
            }
        }
        crate::ee_set_opmode(oldop);
        if oldintr {
            prussia_rt::interrupts::enable();
        }
        crate::flush_cache(0);
        crate::flush_cache(2);
        unsafe { *core::ptr::addr_of_mut!(INSTALLED_LEVELS) &= 1 };
    }
    if levels & installed & 1 != 0 {
        for i in 1..=3i32 {
            let old = unsafe { (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] };
            if old != 0 {
                crate::set_vtlb_refill_handler(i, old as *const u8);
                unsafe {
                    (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] = 0;
                }
            }
        }
        for i in 4..=7i32 {
            let old = unsafe { (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] };
            if old != 0 {
                crate::set_vcommon_handler(i, old as *const u8);
                unsafe {
                    (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] = 0;
                }
            }
        }
        for i in 10..=13i32 {
            let old = unsafe { (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] };
            if old != 0 {
                crate::set_vcommon_handler(i, old as *const u8);
                unsafe {
                    (*core::ptr::addr_of_mut!(OLD_L1_HANDLERS))[i as usize] = 0;
                }
            }
        }
        crate::flush_cache(0);
        crate::flush_cache(2);
        unsafe { *core::ptr::addr_of_mut!(INSTALLED_LEVELS) &= 2 };
    }
    0
}

/// `ee_dbg_get_bpc` (alias of [`get_bpc`]).
pub fn ee_dbg_get_bpc() -> u32 {
    get_bpc()
}

/// `ee_dbg_set_bpc` (alias of [`set_bpc`]).
pub fn ee_dbg_set_bpc(v: u32) {
    set_bpc(v);
}

/// `ee_dbg_get_iab`.
pub fn ee_dbg_get_iab() -> u32 {
    get_iab()
}

/// `ee_dbg_set_iab`.
pub fn ee_dbg_set_iab(v: u32) {
    set_iab(v);
}

/// `ee_dbg_get_iabm`.
pub fn ee_dbg_get_iabm() -> u32 {
    get_iabm()
}

/// `ee_dbg_set_iabm`.
pub fn ee_dbg_set_iabm(v: u32) {
    set_iabm(v);
}

/// `ee_dbg_get_dab`.
pub fn ee_dbg_get_dab() -> u32 {
    get_dab()
}

/// `ee_dbg_set_dab`.
pub fn ee_dbg_set_dab(v: u32) {
    set_dab(v);
}

/// `ee_dbg_get_dabm`.
pub fn ee_dbg_get_dabm() -> u32 {
    get_dabm()
}

/// `ee_dbg_set_dabm`.
pub fn ee_dbg_set_dabm(v: u32) {
    set_dabm(v);
}

/// `ee_dbg_get_dvb`.
pub fn ee_dbg_get_dvb() -> u32 {
    get_dvb()
}

/// `ee_dbg_set_dvb`.
pub fn ee_dbg_set_dvb(v: u32) {
    set_dvb(v);
}

/// `ee_dbg_get_dvbm`.
pub fn ee_dbg_get_dvbm() -> u32 {
    get_dvbm()
}

/// `ee_dbg_set_dvbm`.
pub fn ee_dbg_set_dvbm(v: u32) {
    set_dvbm(v);
}

/// `_ee_dbg_set_bpda` (ee_dbg_low.S): BED-locked data-address
/// breakpoint with DTE set and `opmode` ORed in, preserving
/// unrelated BPC bits read before the lock (upstream order).
pub fn set_bpda(addr: u32, mask: u32, opmode: u32) {
    let mut t0 = get_bpc();
    set_bpc(BPC_BED);
    set_dab(addr);
    set_dabm(mask);
    t0 &= !(BPC_DRE | BPC_DWE | BPC_DUE | BPC_DSE | BPC_DKE | BPC_DXE | BPC_DTE | BPC_DWB | BPC_DRB);
    t0 |= BPC_DTE | opmode;
    set_bpc(t0);
}

/// `_ee_dbg_set_bpdv` (ee_dbg_low.S).
pub fn set_bpdv(value: u32, mask: u32, opmode: u32) {
    let mut t0 = get_bpc();
    set_bpc(BPC_BED);
    set_dvb(value);
    set_dvbm(mask);
    t0 |= BPC_DVE | BPC_DTE | opmode;
    set_bpc(t0);
}

/// `_ee_dbg_set_bpx` (ee_dbg_low.S).
pub fn set_bpx(addr: u32, mask: u32, opmode: u32) {
    let mut t0 = get_bpc();
    set_bpc(BPC_BED);
    set_iab(addr);
    set_iabm(mask);
    t0 |= BPC_IAE | BPC_ITE | opmode;
    set_bpc(t0);
}

/// `ee_dbg_set_bpr`: data-read breakpoint.
pub fn set_bpr(addr: u32, mask: u32, opmode_mask: u32) {
    set_bpda(addr, mask, BPC_DRE | opmode_mask);
}

/// `ee_dbg_set_bpw`: data-write breakpoint.
pub fn set_bpw(addr: u32, mask: u32, opmode_mask: u32) {
    set_bpda(addr, mask, BPC_DWE | opmode_mask);
}

/// `ee_dbg_set_bprw`: data read+write breakpoint (in ee_debug.c;
/// not in ee_debug.h).
pub fn set_bprw(addr: u32, mask: u32, opmode_mask: u32) {
    set_bpda(addr, mask, BPC_DRE | BPC_DWE | opmode_mask);
}

/// `ee_dbg_set_bpv`: data-value breakpoint.
pub fn set_bpv(value: u32, mask: u32, opmode_mask: u32) {
    set_bpdv(value, mask, opmode_mask);
}

/// `ee_dbg_clr_bpda` (ee_debug.c).
pub fn clr_bpda() {
    let mut bpc = ee_dbg_get_bpc();
    bpc &= !(BPC_DWE | BPC_DRE);
    if bpc & BPC_DVE == 0 {
        bpc &= !(BPC_DUE | BPC_DSE | BPC_DKE | BPC_DXE | BPC_DTE);
    }
    ee_dbg_set_bpc(bpc);
}

/// `ee_dbg_clr_bpdv` (ee_debug.c).
pub fn clr_bpdv() {
    let mut bpc = ee_dbg_get_bpc();
    bpc &= !BPC_DVE;
    if bpc & (BPC_DWE | BPC_DRE) == 0 {
        bpc &= !(BPC_DUE | BPC_DSE | BPC_DKE | BPC_DXE | BPC_DTE);
    }
    ee_dbg_set_bpc(bpc);
}

/// `ee_dbg_clr_bpx` (ee_debug.c).
pub fn clr_bpx() {
    let mut bpc = ee_dbg_get_bpc();
    bpc &= !(BPC_IXE | BPC_IUE | BPC_ISE | BPC_IKE | BPC_ITE);
    ee_dbg_set_bpc(bpc);
}

/// `ee_dbg_clr_bps` (ee_debug.c): BED-only BPC, all registers 0.
pub fn clr_bps() {
    ee_dbg_set_bpc(BPC_BED);
    ee_dbg_set_iab(0);
    ee_dbg_set_iabm(0);
    ee_dbg_set_dab(0);
    ee_dbg_set_dabm(0);
    ee_dbg_set_dvb(0);
    ee_dbg_set_dvbm(0);
}
