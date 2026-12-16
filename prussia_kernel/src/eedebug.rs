//! EEDEBUG register/dispatcher layer (`ee/eedebug/src/ee_debug.c`
//! + `ee_dbg_low.S` setters, AFL 2.0): BPC accessors and
//! clear/set helpers over [`crate::hwbp`], plus eedebug's own
//! level-1/level-2 handler tables and dispatchers.
//!
//! Deviation (install/remove): upstream `ee_dbg_install`
//! hijacks the EE debug exception vector with asm stubs
//! (`__ee_level1_ex_vector`/`__ee_level2_ex_vector` in
//! `ee_exceptions.S`) that fill the register frames and call
//! the dispatchers here. Prussia EE programs run under the
//! BIOS/OSD exception vectors, which this crate deliberately
//! does not own, so `install`/`remove` return -1 (not
//! installed) instead of taking over the vectors. The tables
//! and dispatchers are fully usable by code that wires its
//! own exception entry to them.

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

/// `ee_dbg_install(levels)`: **not installed** — see the module
/// deviation note (Prussia does not own the EE exception
/// vectors). Always returns -1.
pub fn install(_levels: i32) -> i32 {
    -1
}

/// `ee_dbg_remove(levels)`: counterpart of [`install`]; always
/// returns -1 (nothing was installed).
pub fn remove(_levels: i32) -> i32 {
    -1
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
