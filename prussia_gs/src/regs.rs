//! GS privileged registers and bit-field setters.
//! Addresses/macros ported from ps2sdk `gs_privileged.h` (AFL 2.0).

use prussia_rt::atomic;

/// PMODE register.
pub const REG_PMODE: usize = 0x1200_0000;
/// SMODE1 register.
pub const REG_SMODE1: usize = 0x1200_0010;
/// DISPFB1 register.
pub const REG_DISPFB1: usize = 0x1200_0070;
/// DISPLAY1 register.
pub const REG_DISPLAY1: usize = 0x1200_0080;
/// DISPFB2 register.
pub const REG_DISPFB2: usize = 0x1200_0090;
/// DISPLAY2 register.
pub const REG_DISPLAY2: usize = 0x1200_00A0;
/// BGCOLOR register.
pub const REG_BGCOLOR: usize = 0x1200_00E0;
/// CSR register.
pub const REG_CSR: usize = 0x1200_1000;

/// Read a 64-bit GS privileged register.
///
/// Goes through `prussia_rt::atomic::read_u64` (a single `ld` in
/// `routines.S`): the upstream graph library and the kernel both
/// access these registers with one 64-bit load/store, while a plain
/// volatile u64 access on this mips32/o32 target compiles to two
/// 32-bit halves — a sequence PCSX2 tolerates but real GS hardware
/// is not documented to accept for the privileged register file.
///
/// Under PCSX2 the readback is NOT usable as evidence: every
/// privileged address (PMODE, SMODE1, DISPLAY1, DISPFB1, CSR...)
/// returns the same 64-bit value, and writes are not reflected
/// (verified by writing known patterns to three registers and
/// reading them back). Use it only on real hardware.
pub fn read_reg(addr: usize) -> u64 {
    atomic::read_u64(addr)
}

/// Write a 64-bit GS privileged register (single `sd`; see
/// [`read_reg`]).
pub fn write_reg(addr: usize, val: u64) {
    atomic::write_u64(addr, val);
}

/// `GS_SET_PMODE(en1, en2, mmod, amod, slbg, alp)` (crtmd always 1).
pub const fn set_pmode(en1: u64, en2: u64, mmod: u64, amod: u64, slbg: u64, alp: u64) -> u64 {
    (en1 & 1) | ((en2 & 1) << 1) | (1 << 2) | ((mmod & 1) << 5) | ((amod & 1) << 6) | ((slbg & 1) << 7) | ((alp & 0xff) << 8)
}

/// `GS_SET_DISPLAY(dx, dy, magh, magv, dw, dh)`.
pub const fn set_display(dx: u64, dy: u64, magh: u64, magv: u64, dw: u64, dh: u64) -> u64 {
    ((dx & 0xfff) << 0)
        | ((dy & 0x7ff) << 12)
        | ((magh & 0xf) << 23)
        | ((magv & 0x3) << 27)
        | ((dw & 0xfff) << 32)
        | ((dh & 0x7ff) << 44)
}

/// `GS_SET_DISPFB(fbp, fbw, psm, dbx, dby)` (fbp/psm pre-shifted by caller).
pub const fn set_dispfb(fbp: u64, fbw: u64, psm: u64, dbx: u64, dby: u64) -> u64 {
    ((fbp & 0x1ff) << 0)
        | ((fbw & 0x3f) << 9)
        | ((psm & 0x1f) << 15)
        | ((dbx & 0x7ff) << 32)
        | ((dby & 0x7ff) << 43)
}

/// `GS_SET_BGCOLOR(r, g, b)`.
pub const fn set_bgcolor(r: u64, g: u64, b: u64) -> u64 {
    (r & 0xff) | ((g & 0xff) << 8) | ((b & 0xff) << 16)
}

/// `GS_SET_SMODE1(...)` (sync-generator control; fields in
/// `gs_privileged.h` order).
#[allow(clippy::too_many_arguments)]
pub const fn set_smode1(
    rc: u64,
    lc: u64,
    t1248: u64,
    slck: u64,
    cmod: u64,
    ex: u64,
    prst: u64,
    sint: u64,
    xpck: u64,
    pck2: u64,
    spml: u64,
    gcont: u64,
    phs: u64,
    pvs: u64,
    pehs: u64,
    pevs: u64,
    clksel: u64,
    nvck: u64,
    slck2: u64,
    vcksell: u64,
    vhp: u64,
) -> u64 {
    (rc & 7)
        | ((lc & 0x7f) << 3)
        | ((t1248 & 3) << 10)
        | ((slck & 1) << 12)
        | ((cmod & 3) << 13)
        | ((ex & 1) << 15)
        | ((prst & 1) << 16)
        | ((sint & 1) << 17)
        | ((xpck & 1) << 18)
        | ((pck2 & 3) << 19)
        | ((spml & 0xf) << 21)
        | ((gcont & 1) << 25)
        | ((phs & 1) << 26)
        | ((pvs & 1) << 27)
        | ((pehs & 1) << 28)
        | ((pevs & 1) << 29)
        | ((clksel & 3) << 30)
        | ((nvck & 1) << 32)
        | ((slck2 & 1) << 33)
        | ((vcksell & 3) << 34)
        | ((vhp & 3) << 36)
}

/// `GS_SET_CSR(...)` with all-zero fields (used for GS reset sequence).
pub const fn set_csr_zero() -> u64 {
    0
}
