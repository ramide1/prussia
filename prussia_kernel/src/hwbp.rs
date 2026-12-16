//! EE hardware breakpoints (`ee/debug/src/hwbp.S`, AFL 2.0):
//! BPC/IAB/IABM/DAB/DABM/DVB/DVBM register access plus the
//! instruction/data breakpoint setters, transliterated from
//! the upstream asm (bit operations preserved exactly).
//!
//! Deviation: `set_data_value_bp` takes `options` as an
//! explicit parameter — upstream's asm reads it from `$t0`
//! (caller-saved register, so C callers effectively pass
//! garbage unless written in asm); the Rust API makes it
//! explicit. `sync.p`/`sync.l` sequencing is carried by the
//! COP0 register wrappers in `prussia_rt::cop0`.

use prussia_rt::cop0::{Bpc, Dab, DabM, Dvb, DvbM, Iab, IabM};

/// `BPC_IAE`: instruction address enable.
pub const BPC_IAE: u32 = 1 << 31;
/// `BPC_DRE`: data read enable.
pub const BPC_DRE: u32 = 1 << 30;
/// `BPC_DWE`: data write enable.
pub const BPC_DWE: u32 = 1 << 29;
/// `BPC_DVE`: data value enable.
pub const BPC_DVE: u32 = 1 << 28;
/// `BPC_IUE`: instruction user enable.
pub const BPC_IUE: u32 = 1 << 26;
/// `BPC_ISE`: instruction supervisor enable.
pub const BPC_ISE: u32 = 1 << 25;
/// `BPC_IKE`: instruction kernel enable.
pub const BPC_IKE: u32 = 1 << 24;
/// `BPC_IXE`: instruction exception enable.
pub const BPC_IXE: u32 = 1 << 23;
/// `BPC_DUE`: data user enable.
pub const BPC_DUE: u32 = 1 << 21;
/// `BPC_DSE`: data supervisor enable.
pub const BPC_DSE: u32 = 1 << 20;
/// `BPC_DKE`: data kernel enable.
pub const BPC_DKE: u32 = 1 << 19;
/// `BPC_DXE`: data exception enable.
pub const BPC_DXE: u32 = 1 << 18;
/// `BPC_ITE`: instruction trap enable.
pub const BPC_ITE: u32 = 1 << 17;
/// `BPC_DTE`: data trap enable.
pub const BPC_DTE: u32 = 1 << 16;
/// `BPC_BED`: breakpoint exception disable.
pub const BPC_BED: u32 = 1 << 15;
/// `BPC_DWB`: data write hit.
pub const BPC_DWB: u32 = 1 << 2;
/// `BPC_DRB`: data read hit.
pub const BPC_DRB: u32 = 1 << 1;
/// `BPC_IAB`: instruction address hit.
pub const BPC_IAB: u32 = 1;

/// `InitBPC`: disable breakpoint exceptions and clear all
/// breakpoint registers (masks to all-ones).
pub fn init_bpc() {
    Bpc::from_raw(BPC_BED).store();
    Iab::from_raw(0).store();
    IabM::from_raw(u32::MAX).store();
    Dab::from_raw(0).store();
    DabM::from_raw(u32::MAX).store();
    Dvb::from_raw(0).store();
    DvbM::from_raw(u32::MAX).store();
}

/// `SetInstructionBP(addr, mask, options)`.
pub fn set_instruction_bp(addr: u32, mask: u32, options: u32) {
    let mut t0 = Bpc::load().value();
    if t0 & BPC_IAE != 0 {
        t0 ^= BPC_IAE;
        Bpc::from_raw(t0).store();
    }
    Iab::from_raw(addr).store();
    IabM::from_raw(mask).store();
    t0 = Bpc::load().value();
    t0 &= !((1 << 26) | (1 << 25) | (1 << 24) | (1 << 23) | (1 << 17) | (1 << 15) | 1);
    let opt = options & ((1 << 26) | (1 << 25) | (1 << 24) | (1 << 23));
    t0 |= BPC_IAE | opt;
    Bpc::from_raw(t0).store();
}

/// `SetDataAddrBP(addr, mask, options)`.
pub fn set_data_addr_bp(addr: u32, mask: u32, options: u32) {
    let mut t0 = Bpc::load().value();
    t0 &= !((1 << 30) | (1 << 29) | (1 << 28) | (1 << 21) | (1 << 20) | (1 << 19) | (1 << 18) | (1 << 16) | (1 << 15) | (1 << 2) | (1 << 1));
    Bpc::from_raw(t0).store();
    Dab::from_raw(addr).store();
    DabM::from_raw(mask).store();
    let t1 = options & ((1 << 30) | (1 << 29) | (1 << 21) | (1 << 20) | (1 << 19) | (1 << 18));
    let mut t0 = Bpc::load().value();
    t0 |= t1;
    Bpc::from_raw(t0).store();
}

/// `SetDataValueBP(addr, mask, value, vmask, options)` (see the
/// module deviation note on `options`).
pub fn set_data_value_bp(addr: u32, mask: u32, value: u32, vmask: u32, options: u32) {
    let mut t1 = Bpc::load().value();
    t1 &= !((1 << 30) | (1 << 29) | (1 << 28) | (1 << 21) | (1 << 20) | (1 << 19) | (1 << 18) | (1 << 16) | (1 << 15) | (1 << 2) | (1 << 1));
    Bpc::from_raw(t1).store();
    Dab::from_raw(addr).store();
    DabM::from_raw(mask).store();
    Dvb::from_raw(value).store();
    DvbM::from_raw(vmask).store();
    let mut t2 = options & ((1 << 30) | (1 << 29) | (1 << 21) | (1 << 20) | (1 << 19) | (1 << 18));
    t2 |= 1 << 28; // BPC_DVE
    let mut t1 = Bpc::load().value();
    t1 |= t2;
    Bpc::from_raw(t1).store();
}

/// `GetBPC`.
pub fn get_bpc() -> u32 {
    Bpc::load().value()
}

/// `SetBPC`.
pub fn set_bpc(v: u32) {
    Bpc::from_raw(v).store();
}

/// `GetIAB`.
pub fn get_iab() -> u32 {
    Iab::load().value()
}

/// `SetIAB`.
pub fn set_iab(v: u32) {
    Iab::from_raw(v).store();
}

/// `GetIABM`.
pub fn get_iabm() -> u32 {
    IabM::load().value()
}

/// `SetIABM`.
pub fn set_iabm(v: u32) {
    IabM::from_raw(v).store();
}

/// `GetDAB`.
pub fn get_dab() -> u32 {
    Dab::load().value()
}

/// `SetDAB`.
pub fn set_dab(v: u32) {
    Dab::from_raw(v).store();
}

/// `GetDABM`.
pub fn get_dabm() -> u32 {
    DabM::load().value()
}

/// `SetDABM`.
pub fn set_dabm(v: u32) {
    DabM::from_raw(v).store();
}

/// `GetDVB`.
pub fn get_dvb() -> u32 {
    Dvb::load().value()
}

/// `SetDVB`.
pub fn set_dvb(v: u32) {
    Dvb::from_raw(v).store();
}

/// `GetDVBM`.
pub fn get_dvbm() -> u32 {
    DvbM::load().value()
}

/// `SetDVBM`.
pub fn set_dvbm(v: u32) {
    DvbM::from_raw(v).store();
}
