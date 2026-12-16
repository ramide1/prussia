//! Literal `libgs` surface: transliteration of ps2sdk
//! `ee/libgs` (`libgs.c`, `lowlevel.c`, `draw.c`, `packets.c`,
//! `dma.c`, `primitives.c`, `texture.c`, `Zbuffer.c`, `sync.c`,
//! `DoubleBuff.c`, `ResetPath.s`) on top of this crate's GS
//! register accessors and the kernel display syscalls.
//!
//! AFL 2.0 attribution: transliterated from ps2sdk `ee/libgs`
//! (Lion, 2009).
//!
//! Deviations from upstream, all documented at the site:
//! - DMA goes through the raw `dma.c` register path
//!   ([`dma_send`]/[`dma_send_tag`]/[`dma_wait`]/[`dma_init`])
//!   staging into a `GsPrimWorkArea` accessed uncached, exactly
//!   like upstream, instead of the token-owning
//!   `prussia_dma::Transfer` path used by [`crate::packet`].
//!   Both program the same GIF channel; do not interleave an
//!   in-flight token transfer with a raw send.
//! - [`gs_load_image`] syncs the D-cache for the source range
//!   before each chunk send (upstream relies on the caller
//!   passing coherent/uncached data; same compensating sync
//!   `prussia_dma` applies).
//! - Register/env structs are stored as decoded Rust fields
//!   instead of C bitfields; every wire encoding is identical.
//! - [`GsPacketTable`] carries one extra Rust-only field
//!   (`packet_qwords`, the per-packet capacity, defaulting to
//!   `GS_PACKET_DATA_QWORD_MAX`) so callers are not forced to
//!   allocate 32000-qword packets.
//! - Upstream bugs preserved verbatim, each flagged in docs:
//!   `GsPutZBufferEnv2` NLOOP=4, `GsVSync`/`GsHSync` mode 1
//!   no-op, and the `GsResetPath` second VIF1 store
//!   overwriting the first.
//! - [`gs_set_default_display_env`] zeroes the display fields
//!   for unsupported modes instead of leaving caller garbage
//!   (upstream `printf`s and leaves them untouched); there is
//!   no `printf` in this `no_std` context.

use crate::packet::{gif_set_prim, gif_set_rgbaq, gif_set_xyz, gs_set_bitbltbuf, gs_set_tex0};
use crate::regs;

/// GS reset mode: full GS/GIF reset.
pub const GS_INIT_RESET: i16 = 0;
/// GS reset mode: flush drawing operations only.
pub const GS_INIT_DRAW_RESET: i16 = 1;
/// Non-interlaced output.
pub const GS_NONINTERLACED: u8 = 0x00;
/// Interlaced output.
pub const GS_INTERLACED: u8 = 0x01;
/// FIELD display mode (every other line).
pub const GS_FFMD_FIELD: u8 = 0x00;
/// FRAME display mode (every line).
pub const GS_FFMD_FRAME: u8 = 0x01;
/// NTSC video mode (`SetGsCrt` code).
pub const GS_MODE_NTSC: u8 = 0x02;
/// PAL video mode (`SetGsCrt` code).
pub const GS_MODE_PAL: u8 = 0x03;
/// DTV 480P video mode (`SetGsCrt` code).
pub const GS_MODE_DTV_480P: u8 = 0x50;
/// Feature disabled.
pub const GS_DISABLE: u16 = 0;
/// Feature enabled.
pub const GS_ENABLE: u16 = 1;

/// Point primitive.
pub const GS_PRIM_POINT: u64 = 0;
/// Line primitive.
pub const GS_PRIM_LINE: u64 = 1;
/// Line strip primitive.
pub const GS_PRIM_LINE_STRIP: u64 = 2;
/// Triangle primitive.
pub const GS_PRIM_TRI: u64 = 3;
/// Triangle strip primitive.
pub const GS_PRIM_TRI_STRIP: u64 = 4;
/// Triangle fan primitive.
pub const GS_PRIM_TRI_FAN: u64 = 5;
/// Sprite primitive.
pub const GS_PRIM_SPRITE: u64 = 6;

/// 32-bit pixel storage mode.
pub const GS_PIXMODE_32: u8 = 0;
/// 24-bit pixel storage mode.
pub const GS_PIXMODE_24: u8 = 1;
/// 16-bit pixel storage mode.
pub const GS_PIXMODE_16: u8 = 2;
/// 16-bit swizzled pixel storage mode.
pub const GS_PIXMODE_16S: u8 = 10;
/// 32-bit texture pixel storage mode.
pub const GS_TEX_32: u8 = 0;
/// 24-bit texture pixel storage mode.
pub const GS_TEX_24: u8 = 1;
/// 16-bit texture pixel storage mode.
pub const GS_TEX_16: u8 = 2;
/// 16-bit swizzled texture pixel storage mode.
pub const GS_TEX_16S: u8 = 10;
/// 8-bit paletted texture pixel storage mode.
pub const GS_TEX_8: u8 = 19;
/// 4-bit paletted texture pixel storage mode.
pub const GS_TEX_4: u8 = 20;
/// 8-bit high paletted texture pixel storage mode.
pub const GS_TEX_8H: u8 = 27;
/// 4-bit high/low paletted texture pixel storage mode.
pub const GS_TEX_4HL: u8 = 36;
/// 4-bit high/high paletted texture pixel storage mode.
pub const GS_TEX_4HH: u8 = 44;
/// 32-bit Z-buffer pixel storage mode.
pub const GS_ZBUFF_32: u8 = 48;
/// 24-bit Z-buffer pixel storage mode.
pub const GS_ZBUFF_24: u8 = 49;
/// 16-bit Z-buffer pixel storage mode.
pub const GS_ZBUFF_16: u8 = 50;
/// 16-bit swizzled Z-buffer pixel storage mode.
pub const GS_ZBUFF_16S: u8 = 58;

/// Alpha test: never pass.
pub const GS_ALPHA_NEVER: u16 = 0;
/// Alpha test: always pass.
pub const GS_ALPHA_ALWAYS: u16 = 1;
/// Alpha test: less.
pub const GS_ALPHA_LESS: u16 = 2;
/// Alpha test: less or equal.
pub const GS_ALPHA_LEQUAL: u16 = 3;
/// Alpha test: equal.
pub const GS_ALPHA_EQUAL: u16 = 4;
/// Alpha test: greater or equal.
pub const GS_ALPHA_GEQUAL: u16 = 5;
/// Alpha test: greater.
pub const GS_ALPHA_GREATER: u16 = 6;
/// Alpha test: not equal.
pub const GS_ALPHA_NOTEQUAL: u16 = 7;
/// Alpha test fail: no update.
pub const GS_ALPHA_NO_UPDATE: u16 = 0;
/// Alpha test fail: frame buffer only.
pub const GS_ALPHA_FB_ONLY: u16 = 1;
/// Alpha test fail: Z-buffer only.
pub const GS_ALPHA_ZB_ONLY: u16 = 2;
/// Alpha test fail: RGB only.
pub const GS_ALPHA_RGB_ONLY: u16 = 3;

/// Packed GIF format.
pub const GS_GIF_PACKED: u64 = 0;
/// Reglist GIF format.
pub const GS_GIF_REGLIST: u64 = 1;
/// Image GIF format.
pub const GS_GIF_IMAGE: u64 = 2;

/// CRTC settings: enable read circuit 1.
pub const CRTC_SETTINGS_EN1: u64 = 1 << 0;
/// CRTC settings: enable read circuit 2.
pub const CRTC_SETTINGS_EN2: u64 = 1 << 1;
/// CRTC settings: enable both read circuits.
pub const CRTC_SETTINGS_ENBOTH: u64 = CRTC_SETTINGS_EN1 | CRTC_SETTINGS_EN2;
/// CRTC settings: blend with RC1 alpha.
pub const CRTC_SETTINGS_BLENDRC1: u64 = 0 << 5;
/// CRTC settings: blend with the fixed blend value.
pub const CRTC_SETTINGS_BLENDVAL: u64 = 1 << 5;
/// CRTC settings: output final image to RC1.
pub const CRTC_SETTINGS_OUTRC1: u64 = 0 << 6;
/// CRTC settings: output final image to RC2.
pub const CRTC_SETTINGS_OUTRC2: u64 = 1 << 6;
/// CRTC settings: blend with RC1 output.
pub const CRTC_SETTINGS_STYLERC1: u64 = 0 << 7;
/// CRTC settings: blend with background.
pub const CRTC_SETTINGS_STYLEBG: u64 = 1 << 7;
/// CRTC settings: upstream default 1 (RC1 + blend value).
pub const CRTC_SETTINGS_DEFAULT1: u64 =
    CRTC_SETTINGS_EN1 | CRTC_SETTINGS_BLENDVAL | CRTC_SETTINGS_OUTRC1 | CRTC_SETTINGS_STYLERC1;
/// CRTC settings: upstream default 2 (RC2 + blend value).
pub const CRTC_SETTINGS_DEFAULT2: u64 =
    CRTC_SETTINGS_EN2 | CRTC_SETTINGS_BLENDVAL | CRTC_SETTINGS_OUTRC1 | CRTC_SETTINGS_STYLERC1;

/// Qwords of data per `GS_GIF_PACKET` (upstream constant).
pub const GS_PACKET_DATA_QWORD_MAX: usize = 32000;

/// GIF A+D register descriptor.
pub const GIF_RD_AD: u64 = 0x0e;
/// GIF NOP register descriptor.
pub const GIF_RD_NOP: u64 = 0x0f;

/// GS general-purpose register ids (`gs_g_*` in `libgs.h`).
pub mod reg {
    /// PRIM.
    pub const PRIM: u64 = 0x00;
    /// RGBAQ.
    pub const RGBAQ: u64 = 0x01;
    /// ST.
    pub const ST: u64 = 0x02;
    /// UV.
    pub const UV: u64 = 0x03;
    /// XYZF2.
    pub const XYZF2: u64 = 0x04;
    /// XYZ2.
    pub const XYZ2: u64 = 0x05;
    /// TEX0_1.
    pub const TEX0_1: u64 = 0x06;
    /// TEX0_2.
    pub const TEX0_2: u64 = 0x07;
    /// CLAMP_1.
    pub const CLAMP_1: u64 = 0x08;
    /// CLAMP_2.
    pub const CLAMP_2: u64 = 0x09;
    /// FOG.
    pub const FOG: u64 = 0x0a;
    /// XYZF3.
    pub const XYZF3: u64 = 0x0c;
    /// XYZ3.
    pub const XYZ3: u64 = 0x0d;
    /// TEX1_1.
    pub const TEX1_1: u64 = 0x14;
    /// TEX1_2.
    pub const TEX1_2: u64 = 0x15;
    /// TEX2_1.
    pub const TEX2_1: u64 = 0x16;
    /// TEX2_2.
    pub const TEX2_2: u64 = 0x17;
    /// XYOFFSET_1.
    pub const XYOFFSET_1: u64 = 0x18;
    /// XYOFFSET_2.
    pub const XYOFFSET_2: u64 = 0x19;
    /// PRMODECONT.
    pub const PRMODECONT: u64 = 0x1a;
    /// PRMODE.
    pub const PRMODE: u64 = 0x1b;
    /// TEXCLUT.
    pub const TEXCLUT: u64 = 0x1c;
    /// SCANMSK.
    pub const SCANMSK: u64 = 0x22;
    /// MIPTBP1_1.
    pub const MIPTBP1_1: u64 = 0x34;
    /// MIPTBP1_2.
    pub const MIPTBP1_2: u64 = 0x35;
    /// MIPTBP2_1.
    pub const MIPTBP2_1: u64 = 0x36;
    /// MIPTBP2_2.
    pub const MIPTBP2_2: u64 = 0x37;
    /// TEXA.
    pub const TEXA: u64 = 0x3b;
    /// FOGCOLOR.
    pub const FOGCOLOR: u64 = 0x3d;
    /// TEXFLUSH.
    pub const TEXFLUSH: u64 = 0x3f;
    /// SCISSOR_1.
    pub const SCISSOR_1: u64 = 0x40;
    /// SCISSOR_2.
    pub const SCISSOR_2: u64 = 0x41;
    /// ALPHA_1.
    pub const ALPHA_1: u64 = 0x42;
    /// ALPHA_2.
    pub const ALPHA_2: u64 = 0x43;
    /// DIMX.
    pub const DIMX: u64 = 0x44;
    /// DTHE.
    pub const DTHE: u64 = 0x45;
    /// COLCLAMP.
    pub const COLCLAMP: u64 = 0x46;
    /// TEST_1.
    pub const TEST_1: u64 = 0x47;
    /// TEST_2.
    pub const TEST_2: u64 = 0x48;
    /// PABE.
    pub const PABE: u64 = 0x49;
    /// FBA_1.
    pub const FBA_1: u64 = 0x4a;
    /// FBA_2.
    pub const FBA_2: u64 = 0x4b;
    /// FRAME_1.
    pub const FRAME_1: u64 = 0x4c;
    /// FRAME_2.
    pub const FRAME_2: u64 = 0x4d;
    /// ZBUF_1.
    pub const ZBUF_1: u64 = 0x4e;
    /// ZBUF_2.
    pub const ZBUF_2: u64 = 0x4f;
    /// BITBLTBUF.
    pub const BITBLTBUF: u64 = 0x50;
    /// TRXPOS.
    pub const TRXPOS: u64 = 0x51;
    /// TRXREG.
    pub const TRXREG: u64 = 0x52;
    /// TRXDIR.
    pub const TRXDIR: u64 = 0x53;
    /// HWREG.
    pub const HWREG: u64 = 0x54;
    /// SIGNAL.
    pub const SIGNAL: u64 = 0x60;
    /// FINISH.
    pub const FINISH: u64 = 0x61;
    /// LABEL.
    pub const LABEL: u64 = 0x62;
    /// NOP.
    pub const NOP: u64 = 0x7f;
}

/// `QWORD`: one 128-bit GIF/address qword (`lo` then `hi`).
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsQword {
    /// Low 64 bits.
    pub lo: u64,
    /// High 64 bits (register word for packet entries).
    pub hi: u64,
}

impl GsQword {
    /// Build from halves.
    pub const fn new(lo: u64, hi: u64) -> Self {
        Self { lo, hi }
    }
}

/// Uncached-segment alias of `p` (`UNCACHED_SEG` in ps2sdk):
/// packet data staged through this alias reaches RAM without
/// D-cache writeback, which is what `GsDmaSend` reads.
pub fn uncached<T>(p: *mut T) -> *mut T {
    ((p as usize) | 0x2000_0000) as *mut T
}

fn write_qword(p: *mut GsQword, lo: u64, hi: u64) {
    let w = p as *mut u64;
    unsafe {
        core::ptr::write_volatile(w, lo);
        core::ptr::write_volatile(w.add(1), hi);
    }
}

/// `gs_setGIF_TAG`: write a GIF tag qword at `p`.
pub fn set_gif_tag(p: *mut GsQword, nloop: u64, eop: u64, pre: u64, prim: u64, flg: u64, nreg: u64, reg: u64) {
    let lo = (nloop & 0x7fff)
        | ((eop & 1) << 15)
        | ((pre & 1) << 46)
        | ((prim & 0x7ff) << 47)
        | ((flg & 3) << 58)
        | ((nreg & 0xf) << 60);
    write_qword(p, lo, reg);
}

/// Generic `gs_setR_*` escape: write `data` + register id `reg`.
pub fn set_r(p: *mut GsQword, data: u64, reg: u64) {
    write_qword(p, data, reg);
}

/// `gs_setR_PRIM`.
pub fn set_r_prim(p: *mut GsQword, prim_type: u64, iip: u64, tme: u64, fge: u64, abe: u64, aa1: u64, fst: u64, ctxt: u64, fix: u64) {
    set_r(p, gif_set_prim(prim_type, iip, tme, fge, abe, aa1, fst, ctxt, fix), reg::PRIM);
}

/// `gs_setR_RGBAQ`.
pub fn set_r_rgbaq(p: *mut GsQword, r: u8, g: u8, b: u8, a: u8, q: f32) {
    set_r(p, gif_set_rgbaq(r as u64, g as u64, b as u64, a as u64, q.to_bits() as u64), reg::RGBAQ);
}

/// `gs_setR_ST`.
pub fn set_r_st(p: *mut GsQword, s: f32, t: f32) {
    set_r(p, (s.to_bits() as u64) | (((t.to_bits() as u64)) << 32), reg::ST);
}

/// `gs_setR_XYZ2` (12.4/shifted coordinates, raw z).
pub fn set_r_xyz2(p: *mut GsQword, x: u32, y: u32, z: u32) {
    set_r(p, gif_set_xyz(x as u64, y as u64, z as u64), reg::XYZ2);
}

/// `gs_setR_XYZF2` (fog byte in bits 56..63 of the low word).
pub fn set_r_xyzf2(p: *mut GsQword, x: u32, y: u32, z: u32, f: u8) {
    set_r(p, gif_set_xyz(x as u64, y as u64, z as u64) | ((f as u64) << 56), reg::XYZF2);
}

/// `gs_setR_TEX0_1` (parameters in `gs_set_tex0` order).
pub fn set_r_tex0_1(p: *mut GsQword, tba: u64, tbw: u64, psm: u64, tw: u64, th: u64, tcc: u64, tfx: u64, cba: u64, cpsm: u64, csm: u64, csa: u64, cld: u64) {
    set_r(p, gs_set_tex0(tba, tbw, psm, tw, th, tcc, tfx, cba, cpsm, csm, csa, cld), reg::TEX0_1);
}

/// `gs_setR_TEX0_2` (parameters in `gs_set_tex0` order).
pub fn set_r_tex0_2(p: *mut GsQword, tba: u64, tbw: u64, psm: u64, tw: u64, th: u64, tcc: u64, tfx: u64, cba: u64, cpsm: u64, csm: u64, csa: u64, cld: u64) {
    set_r(p, gs_set_tex0(tba, tbw, psm, tw, th, tcc, tfx, cba, cpsm, csm, csa, cld), reg::TEX0_2);
}

const fn enc_frame(fb_addr: u64, fb_width: u64, psm: u64, draw_mask: u64) -> u64 {
    (fb_addr & 0x1ff) | ((fb_width & 0x3f) << 16) | ((psm & 0x3f) << 24) | ((draw_mask & 0xffff_ffff) << 32)
}

const fn enc_zbuf(fb_addr: u64, psm: u64, update_mask: u64) -> u64 {
    // GS_ZBUF's psm bitfield is 4 bits wide upstream: ZBUFF_32
    // (0x30) truncates to the hardware ZPSM code 0. Preserved.
    (fb_addr & 0x1ff) | ((psm & 0xf) << 24) | ((update_mask & 1) << 32)
}

const fn enc_test(aten: u64, atmeth: u64, atref: u64, atfail: u64, daten: u64, datmd: u64, zten: u64, ztmeth: u64) -> u64 {
    (aten & 1)
        | ((atmeth & 7) << 1)
        | ((atref & 0xff) << 4)
        | ((atfail & 3) << 12)
        | ((daten & 1) << 14)
        | ((datmd & 1) << 15)
        | ((zten & 1) << 16)
        | ((ztmeth & 3) << 17)
}

const fn enc_alpha(a: u64, b: u64, c: u64, d: u64, alpha: u64) -> u64 {
    (a & 3) | ((b & 3) << 2) | ((c & 3) << 4) | ((d & 3) << 6) | ((alpha & 0xff) << 32)
}

const fn enc_texa(a0: u64, am: u64, a1: u64) -> u64 {
    (a0 & 0xff) | ((am & 1) << 15) | ((a1 & 0xff) << 32)
}

const fn enc_scissor(x0: u64, x1: u64, y0: u64, y1: u64) -> u64 {
    (x0 & 0x7ff) | ((x1 & 0x7ff) << 16) | ((y0 & 0x7ff) << 32) | ((y1 & 0x7ff) << 48)
}

const fn enc_xyoffset(x: u64, y: u64) -> u64 {
    (x & 0xffff) | ((y & 0xffff) << 32)
}

const fn enc_prmode(iip: u64, tme: u64, fge: u64, abe: u64, aa1: u64, fst: u64, ctxt: u64, fix: u64) -> u64 {
    ((iip & 1) << 3)
        | ((tme & 1) << 4)
        | ((fge & 1) << 5)
        | ((abe & 1) << 6)
        | ((aa1 & 1) << 7)
        | ((fst & 1) << 8)
        | ((ctxt & 1) << 9)
        | ((fix & 1) << 10)
}

const fn enc_dimx(flat: [u64; 16]) -> u64 {
    let mut v = 0u64;
    let mut i = 0;
    while i < 16 {
        v |= (flat[i] & 3) << (4 * i);
        i += 1;
    }
    v
}

const fn enc_trxpos(sx: u64, sy: u64, dx: u64, dy: u64, dir: u64) -> u64 {
    (sx & 0x7ff) | ((sy & 0x7ff) << 16) | ((dx & 0x7ff) << 32) | ((dy & 0x7ff) << 48) | ((dir & 3) << 60)
}

// ---------- dma.c (raw GIF DMAC path) ----------

const GIF_CHCR: usize = 0x1000_A000;
const GIF_MADR: usize = 0x1000_A010;
const GIF_QWC: usize = 0x1000_A020;
const GIF_TADR: usize = 0x1000_A030;
const EE_D_STAT: usize = 0x1000_E010;
const EE_D_CTRL: usize = 0x1000_E000;
const EE_D_PCR: usize = 0x1000_E020;
const EE_D_SQWC: usize = 0x1000_E030;
const EE_D_RBSR: usize = 0x1000_E040;
const EE_D_RBOR: usize = 0x1000_E050;
const EE_D2_SADR: usize = 0x1000_A080;

fn wr32(addr: usize, val: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) };
}

fn rd32(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn fence() {
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// `GsDmaInit` (dma.c): reset DMAC channel 2 and controller state.
pub fn dma_init() {
    wr32(EE_D2_SADR, 0); // D2_SADR: documented to not exist, but is done.
    wr32(GIF_CHCR, 0); // R_EE_D2_CHCR
    wr32(GIF_TADR, 0); // R_EE_D2_TADR
    wr32(GIF_MADR, 0); // R_EE_D2_MADR
    wr32(0x1000_A050, 0); // R_EE_D2_ASR1
    wr32(0x1000_A040, 0); // R_EE_D2_ASR0
    wr32(EE_D_STAT, 0xFF1F);
    wr32(EE_D_STAT, rd32(EE_D_STAT) & (0xFF1Fu32 << 16));
    wr32(EE_D_CTRL, 0);
    wr32(EE_D_PCR, 0);
    wr32(EE_D_SQWC, 0);
    wr32(EE_D_RBOR, 0);
    wr32(EE_D_RBSR, 0);
    wr32(EE_D_CTRL, rd32(EE_D_CTRL) | 1); // DMAE
}

fn spr_bit(addr: usize) -> u32 {
    if (0x7000_0000..=0x7000_3fff).contains(&addr) {
        1
    } else {
        0
    }
}

fn dma_chcr(mode: u32) -> u32 {
    // direction=1 (bit0), mode bits 2..3, start bit 8; rest zero.
    1 | (mode << 2) | (1 << 8)
}

/// `GsDmaSend` (dma.c): normal-mode GIF DMA from `addr`.
pub fn dma_send(addr: *const u8, qwords: u32) {
    let a = addr as usize;
    wr32(GIF_MADR, ((a as u32) & 0x7fff_ffff) | (spr_bit(a) << 31));
    wr32(GIF_QWC, qwords);
    fence();
    wr32(GIF_CHCR, dma_chcr(0));
}

/// `GsDmaSend_tag` (dma.c): chain-mode GIF DMA starting at `tag`.
pub fn dma_send_tag(addr: *const u8, qwords: u32, tag: *const u8) {
    let a = addr as usize;
    wr32(GIF_MADR, ((a as u32) & 0x7fff_ffff) | (spr_bit(a) << 31));
    wr32(GIF_QWC, qwords);
    wr32(GIF_TADR, (tag as usize as u32) & 0x7fff_ffff);
    fence();
    wr32(GIF_CHCR, dma_chcr(1));
}

/// `GsDmaWait` (dma.c): spin until the GIF channel STR bit clears.
pub fn dma_wait() {
    while rd32(GIF_CHCR) & (1 << 8) != 0 {}
    fence();
}

// ---------- GsPrimWorkArea staging ----------

#[repr(C, align(64))]
struct PrimWorkArea {
    qwords: [GsQword; 64],
}

static mut GS_PRIM_WORK_AREA: PrimWorkArea = PrimWorkArea {
    qwords: [GsQword { lo: 0, hi: 0 }; 64],
};

fn prim_area() -> *mut GsQword {
    let base = core::ptr::addr_of_mut!(GS_PRIM_WORK_AREA) as *mut GsQword;
    uncached(base)
}

fn prim_cached_addr() -> *const u8 {
    core::ptr::addr_of!(GS_PRIM_WORK_AREA) as *const u8
}

/// Pointer offset helper for packet staging (keeps the many
/// `p.add(n)` sites out of `unsafe` blocks).
fn nth(p: *mut GsQword, i: usize) -> *mut GsQword {
    unsafe { p.add(i) }
}

fn send_workarea(qwords: u32) {
    dma_send(prim_cached_addr(), qwords);
    dma_wait();
}

/// Upstream `twh` (lowlevel.c): log2 of a texture dimension via
/// the EE `plzcw`/`__builtin_clrsb` path, transliterated with
/// `leading_zeros` on the sign-extended value.
fn twh(val: i16) -> i8 {
    let v = val as i32 as u32;
    let lz = v.leading_zeros() as i32;
    let mut res = 31 - (lz + 1);
    if (val as i32) > res {
        res += 1;
    }
    res as i8
}

// ---------- lowlevel.c ----------

/// `GsSetXYOffset1`: stage XYOFFSET_1 and flush via GIF DMA.
pub fn gs_set_xy_offset1(x: u16, y: u16) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_xyoffset(x as u64, y as u64), reg::XYOFFSET_1);
    send_workarea(2);
    0
}

/// `GsSetXYOffset2`: stage XYOFFSET_2 and flush via GIF DMA.
pub fn gs_set_xy_offset2(x: u16, y: u16) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_xyoffset(x as u64, y as u64), reg::XYOFFSET_2);
    send_workarea(2);
    0
}

/// `GsSetScissor1`.
pub fn gs_set_scissor1(upper_x: u16, upper_y: u16, lower_x: u16, lower_y: u16) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_scissor(upper_x as u64, lower_x as u64, upper_y as u64, lower_y as u64), reg::SCISSOR_1);
    send_workarea(2);
    0
}

/// `GsSetScissor2`.
pub fn gs_set_scissor2(upper_x: u16, upper_y: u16, lower_x: u16, lower_y: u16) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_scissor(upper_x as u64, lower_x as u64, upper_y as u64, lower_y as u64), reg::SCISSOR_2);
    send_workarea(2);
    0
}

/// `GsSetFrame1`: `framebuffer_addr` is in 2048-byte VRAM blocks,
/// `framebuffer_width` in 64-pixel units (upstream units).
pub fn gs_set_frame1(framebuffer_addr: u16, framebuffer_width: u8, psm: u8, draw_mask: u32) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_frame(framebuffer_addr as u64, framebuffer_width as u64, psm as u64, draw_mask as u64), reg::FRAME_1);
    send_workarea(2);
    0
}

/// `GsSetFrame2`.
pub fn gs_set_frame2(framebuffer_addr: u16, framebuffer_width: u8, psm: u8, draw_mask: u32) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_frame(framebuffer_addr as u64, framebuffer_width as u64, psm as u64, draw_mask as u64), reg::FRAME_2);
    send_workarea(2);
    0
}

/// `GsTextureFlush`.
pub fn gs_texture_flush() -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    // Upstream's setter leaves the data word untouched (ignored
    // by hardware for TEXFLUSH); we write 0.
    set_r(nth(p, 1), 0, reg::TEXFLUSH);
    send_workarea(2);
    0
}

/// `GsSetPixelTest1`.
pub fn gs_set_pixel_test1(enable_alpha_test: u8, alpha_test_method: u8, alpha_reference: u8, alpha_fail_method: u8, enable_dest_alpha_test: u8, dest_alpha_test_mode: u8, enable_zbuff_test: u8, alpha_zbuff_method: u8) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(
        nth(p, 1),
        enc_test(
            enable_alpha_test as u64,
            alpha_test_method as u64,
            alpha_reference as u64,
            alpha_fail_method as u64,
            enable_dest_alpha_test as u64,
            dest_alpha_test_mode as u64,
            enable_zbuff_test as u64,
            alpha_zbuff_method as u64,
        ),
        reg::TEST_1,
    );
    send_workarea(2);
    0
}

/// `GsSetPixelTest2`.
pub fn gs_set_pixel_test2(enable_alpha_test: u8, alpha_test_method: u8, alpha_reference: u8, alpha_fail_method: u8, enable_dest_alpha_test: u8, dest_alpha_test_mode: u8, enable_zbuff_test: u8, alpha_zbuff_method: u8) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(
        nth(p, 1),
        enc_test(
            enable_alpha_test as u64,
            alpha_test_method as u64,
            alpha_reference as u64,
            alpha_fail_method as u64,
            enable_dest_alpha_test as u64,
            dest_alpha_test_mode as u64,
            enable_zbuff_test as u64,
            alpha_zbuff_method as u64,
        ),
        reg::TEST_2,
    );
    send_workarea(2);
    0
}

/// `GsSelectTexure1` (upstream spelling): select texture context 1.
pub fn gs_select_texure1(tex_addr: u16, addr_width: u8, tex_pixmode: u8, tex_width: u16, tex_height: u16, clut_addr: u16, clut_pixmode: u8, clut_storagemode: u8, clut_offset: u8) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r_tex0_1(
        nth(p, 1),
        tex_addr as u64,
        addr_width as u64,
        tex_pixmode as u64,
        twh(tex_width as i16) as i64 as u64,
        twh(tex_height as i16) as i64 as u64,
        1,
        0,
        clut_addr as u64,
        clut_pixmode as u64,
        clut_storagemode as u64,
        clut_offset as u64,
        4,
    );
    send_workarea(2);
    0
}

/// `GsSelectTexure2` (upstream spelling): select texture context 2.
pub fn gs_select_texure2(tex_addr: u16, addr_width: u8, tex_pixmode: u8, tex_width: u16, tex_height: u16, clut_addr: u16, clut_pixmode: u8, clut_storagemode: u8, clut_offset: u8) -> i32 {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r_tex0_2(
        nth(p, 1),
        tex_addr as u64,
        addr_width as u64,
        tex_pixmode as u64,
        twh(tex_width as i16) as i64 as u64,
        twh(tex_height as i16) as i64 as u64,
        1,
        0,
        clut_addr as u64,
        clut_pixmode as u64,
        clut_storagemode as u64,
        clut_offset as u64,
        5,
    );
    send_workarea(2);
    0
}

/// `GsSelectTexture1`: correctly-spelled alias of [`gs_select_texure1`].
pub fn gs_select_texture1(tex_addr: u16, addr_width: u8, tex_pixmode: u8, tex_width: u16, tex_height: u16, clut_addr: u16, clut_pixmode: u8, clut_storagemode: u8, clut_offset: u8) -> i32 {
    gs_select_texure1(tex_addr, addr_width, tex_pixmode, tex_width, tex_height, clut_addr, clut_pixmode, clut_storagemode, clut_offset)
}

/// `GsSelectTexture2`: correctly-spelled alias of [`gs_select_texure2`].
pub fn gs_select_texture2(tex_addr: u16, addr_width: u8, tex_pixmode: u8, tex_width: u16, tex_height: u16, clut_addr: u16, clut_pixmode: u8, clut_storagemode: u8, clut_offset: u8) -> i32 {
    gs_select_texure2(tex_addr, addr_width, tex_pixmode, tex_width, tex_height, clut_addr, clut_pixmode, clut_storagemode, clut_offset)
}

/// `GsSetFogColor`.
pub fn gs_set_fog_color(r: u8, g: u8, b: u8) {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), (r as u64) | ((g as u64) << 8) | ((b as u64) << 16), reg::FOGCOLOR);
    send_workarea(2);
}

/// `GsEnableColorClamp`.
pub fn gs_enable_color_clamp(enable: u16) {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), (enable as u64) & 1, reg::COLCLAMP);
    send_workarea(2);
}

// ---------- libgs.c: GParam / reset / CRTC ----------

/// `GsGParam_t`: GS parameter block (`GsGetGParam` state).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsGParam {
    /// Interlace/non-interlace mode.
    pub interlace: u8,
    /// Video mode (`GS_MODE_*`).
    pub omode: u8,
    /// FIELD/FRAME value.
    pub ffmode: u8,
    /// GS version (0 = uninitialised).
    pub version: u8,
}

static mut GP_15: GsGParam = GsGParam {
    interlace: 0,
    omode: 0,
    ffmode: 0,
    version: 0,
};

/// `GsGetGParam`: lazily initialises defaults (interlaced NTSC
/// frame, version 3) on first use, like upstream.
pub fn gs_get_gparam() -> &'static mut GsGParam {
    let gp = unsafe { &mut *core::ptr::addr_of_mut!(GP_15) };
    if gp.version == 0 {
        gp.interlace = GS_INTERLACED;
        gp.omode = GS_MODE_NTSC;
        gp.ffmode = GS_FFMD_FRAME;
        gp.version = 3;
    }
    gp
}

/// `GsSetCRTCSettings`: PMODE = settings | (1 << 2) | alpha << 8.
pub fn gs_set_crtc_settings(settings: u64, alpha_value: u8) {
    regs::write_reg(regs::REG_PMODE, settings | (1u64 << 2) | ((alpha_value as u64) << 8));
}

/// `GsResetGraph` (`mode` is `GS_INIT_RESET` or
/// `GS_INIT_DRAW_RESET`; other values, including upstream's
/// undocumented mode 5, do nothing here as upstream).
pub fn gs_reset_graph(mode: i16, interlace: i16, omode: i16, ffmode: i16) {
    match mode {
        GS_INIT_RESET => {
            dma_init();
            let reset_bit = 1u64 << 9;
            let (f_i, f_o, f_f) = (interlace as u8, omode as u8, ffmode as u8);
            {
                let gp = gs_get_gparam();
                gp.ffmode = f_f;
                gp.interlace = f_i;
                gp.omode = f_o;
            }
            regs::write_reg(regs::REG_CSR, reset_bit);
            {
                let gp = gs_get_gparam();
                gp.version = ((regs::read_reg(regs::REG_CSR) >> 16) & 0xff) as u8;
            }
            prussia_kernel::gs_put_imr(0xFF00);
            prussia_kernel::set_gs_crt(interlace & 1, omode & 0xFF, ffmode & 1);
            gs_set_crtc_settings(CRTC_SETTINGS_DEFAULT1, 0x80);
        }
        GS_INIT_DRAW_RESET => {
            regs::write_reg(regs::REG_CSR, 1u64 << 8);
        }
        _ => {}
    }
}

/// `GsResetPath` (`ResetPath.s`): reset VIF/FIFO path state.
///
/// Faithful transliteration, including the upstream store
/// sequence: both 128-bit VIF1 register images are stored to
/// the same address `0x1000_5000`, so the second overwrites
/// the first. The `sync.p` after the COP2 control write is a
/// plain `sync` (LLVM rejects `sync.p` for this target; see
/// `display::sync_p`).
pub fn gs_reset_path() {
    wr32(0x1000_3C10, 1);
    wr32(0x1000_3C20, 2);
    let mut _ctrl: u32 = 0;
    unsafe {
        core::arch::asm!(
            "sync",
            "cfc2 {t}, $28",
            "ori {t}, {t}, 0x200",
            "ctc2 {t}, $28",
            "sync",
            t = out(reg) _ctrl,
            options(nostack)
        );
    }
    // init_vif_regs_12 qwords, as stored by the two `sq`s.
    let qw0: u64 = 0x0100_0404 | (0x2000_0000u64 << 32);
    let qw0_hi: u64 = 0x0500_0000u64 << 32;
    let qw1: u64 = 0x0600_0000 | (0x0300_0000u64 << 32);
    let qw1_hi: u64 = 0x0200_0000 | (0x0400_0000u64 << 32);
    let v1 = 0x1000_5000usize;
    unsafe {
        core::ptr::write_volatile(v1 as *mut u64, qw0);
        core::ptr::write_volatile((v1 + 8) as *mut u64, qw0_hi);
        core::ptr::write_volatile(v1 as *mut u64, qw1);
        core::ptr::write_volatile((v1 + 8) as *mut u64, qw1_hi);
    }
    wr32(0x1000_3000, 1);
}

// ---------- draw.c: environment structs ----------

/// `GS_RGBAQ` color.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsRgbaq {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// Alpha.
    pub a: u8,
    /// Q.
    pub q: f32,
}

/// `GS_URECT` unsigned rectangle.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsUrect {
    /// X.
    pub x: u16,
    /// Y.
    pub y: u16,
    /// Width.
    pub w: u16,
    /// Height.
    pub h: u16,
}

/// `GS_DISPLAY` (decoded fields; see [`GsDisplay::to_word`]).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsDisplay {
    /// Display area X position.
    pub display_x: u32,
    /// Display area Y position.
    pub display_y: u32,
    /// Horizontal magnification.
    pub magnify_h: u32,
    /// Vertical magnification.
    pub magnify_v: u32,
    /// Display area width.
    pub display_w: u32,
    /// Display area height.
    pub display_h: u32,
}

impl GsDisplay {
    /// Encode to the DISPLAY register word.
    pub fn to_word(&self) -> u64 {
        regs::set_display(
            self.display_x as u64,
            self.display_y as u64,
            self.magnify_h as u64,
            self.magnify_v as u64,
            self.display_w as u64,
            self.display_h as u64,
        )
    }

    /// Decode from a DISPLAY register word.
    pub fn from_word(w: u64) -> Self {
        Self {
            display_x: (w & 0xfff) as u32,
            display_y: ((w >> 12) & 0x7ff) as u32,
            magnify_h: ((w >> 23) & 0xf) as u32,
            magnify_v: ((w >> 27) & 0x3) as u32,
            display_w: ((w >> 32) & 0xfff) as u32,
            display_h: ((w >> 44) & 0x7ff) as u32,
        }
    }
}

/// `GS_DISPFB` (decoded fields; see [`GsDispfb::to_word`]).
/// `address`/`fbw` are in upstream units (2048-byte blocks /
/// 64-pixel units).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsDispfb {
    /// Base pointer in VRAM (2048-byte blocks).
    pub address: u32,
    /// Buffer width in VRAM (64-pixel units).
    pub fbw: u32,
    /// Pixel storage mode.
    pub psm: u32,
    /// X position in VRAM.
    pub x: u32,
    /// Y position in VRAM.
    pub y: u32,
}

impl GsDispfb {
    /// Encode to the DISPFB register word.
    pub fn to_word(&self) -> u64 {
        regs::set_dispfb(self.address as u64, self.fbw as u64, self.psm as u64, self.x as u64, self.y as u64)
    }

    /// Decode from a DISPFB register word.
    pub fn from_word(w: u64) -> Self {
        Self {
            address: (w & 0x1ff) as u32,
            fbw: ((w >> 9) & 0x3f) as u32,
            psm: ((w >> 15) & 0x1f) as u32,
            x: ((w >> 32) & 0x7ff) as u32,
            y: ((w >> 43) & 0x7ff) as u32,
        }
    }
}

/// `GS_DISPENV`: display environment (context 1 or 2).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsDispenv {
    /// DISPLAY register fields.
    pub disp: GsDisplay,
    /// DISPFB register fields.
    pub dispfb: GsDispfb,
}

/// `GS_DRAWENV`: drawing environment. `vram_addr`/`fbw` are in
/// upstream units (2048-byte blocks / 64-pixel units).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsDrawenv {
    /// Draw offset X (pixels).
    pub offset_x: u16,
    /// Draw offset Y (pixels).
    pub offset_y: u16,
    /// Clip rectangle.
    pub clip: GsUrect,
    /// VRAM address in frame buffer (2048-byte blocks).
    pub vram_addr: u16,
    /// Width of VRAM (1 = 64 pixels).
    pub fbw: u8,
    /// Pixel storage mode.
    pub psm: u8,
    /// X offset in VRAM.
    pub vram_x: u16,
    /// Y offset in VRAM.
    pub vram_y: u16,
    /// Draw mask (0 = draw, 1 = no draw, per byte lane).
    pub draw_mask: u32,
    /// Non-zero: clear with `bg_color` when put.
    pub auto_clear: u8,
    /// Background clear color.
    pub bg_color: GsRgbaq,
}

/// `GS_ZENV`: Z-buffer environment.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsZenv {
    /// VRAM address (2048-byte blocks).
    pub vram_addr: u16,
    /// Z pixel storage mode.
    pub psm: u8,
    /// Z update mask (1 = mask updates).
    pub update_mask: u8,
}

/// `GsSetDefaultDrawEnv`.
pub fn gs_set_default_draw_env(drawenv: &mut GsDrawenv, psm: u16, w: u16, h: u16) {
    drawenv.offset_x = (2048i32 - (w as i32) / 2) as u16;
    drawenv.offset_y = (2048i32 - (h as i32) / 2) as u16;
    drawenv.clip = GsUrect { x: 0, y: 0, w, h };
    drawenv.draw_mask = 0;
    drawenv.auto_clear = 1;
    drawenv.bg_color = GsRgbaq { r: 0x01, g: 0x01, b: 0x01, a: 0x80, q: 0.0 };
    drawenv.fbw = (((w as u32) + 63) / 64) as u8;
    drawenv.psm = psm as u8;
    drawenv.vram_addr = 0;
    drawenv.vram_x = 0;
    drawenv.vram_y = 0;
}

/// `GsSetDefaultDrawEnvAddress`.
pub fn gs_set_default_draw_env_address(drawenv: &mut GsDrawenv, vram_addr: u16) {
    drawenv.vram_addr = vram_addr;
}

/// `GsSetDefaultDisplayEnv`: fills the display fields for the
/// video mode recorded by [`gs_reset_graph`] (NTSC/PAL/480P
/// only upstream; offsets for other modes come from
/// `_GetGsDxDyOffset` when the kernel handler exists).
pub fn gs_set_default_display_env(dispenv: &mut GsDispenv, psm: u16, w: u16, h: u16, dx: u16, dy: u16) {
    let (interlace, omode, ffmode) = {
        let gp = gs_get_gparam();
        (gp.interlace, gp.omode, gp.ffmode)
    };
    let (mut gs_dh, mut gs_dw, mut gs_dy, mut gs_dx): (i32, i32, i32, i32) = (0, 0, 0, 0);
    if !(omode >= GS_MODE_NTSC && omode <= GS_MODE_PAL) {
        // __NR__GetGsDxDyOffset = 0x80 (prussia_kernel syscall table).
        if prussia_kernel::handlers::get_syscall_handler(0x80) != 0 {
            prussia_kernel::get_gs_dxdy_offset(omode as i32, &mut gs_dx, &mut gs_dy, &mut gs_dw, &mut gs_dh);
        }
    }
    let _ = (gs_dw, gs_dh);
    dispenv.disp = GsDisplay::default();
    dispenv.dispfb = GsDispfb {
        address: 0,
        fbw: (((w as u32) + 63) / 64),
        psm: psm as u32,
        x: 0,
        y: 0,
    };
    let w32 = w as i32;
    let h32 = h as i32;
    let mag_h_base = if w32 != 0 { (w32 + 0x9FF) / w32 } else { 0 };
    let dx32 = dx as i32;
    let dy32 = dy as i32;
    let d = &mut dispenv.disp;
    match omode {
        GS_MODE_NTSC => {
            if interlace != 0 {
                d.display_y = (dy32 + gs_dy + 0x32) as u32 & 0x7ff;
                d.display_x = ((gs_dx + 0x27C) + dx32 * mag_h_base) as u32 & 0xfff;
                d.magnify_h = (mag_h_base - 1) as u32 & 0xf;
                d.magnify_v = 0;
                d.display_w = (mag_h_base * w32 - 1) as u32 & 0xfff;
                d.display_h = if ffmode != 0 { ((h32 << 1) - 1) as u32 & 0x7ff } else { (h32 - 1) as u32 & 0x7ff };
            } else {
                d.display_h = (h32 - 1) as u32 & 0x7ff;
                d.display_x = ((gs_dx + 0x27C) + dx32 * mag_h_base) as u32 & 0xfff;
                d.display_y = (gs_dy + dy32 + 0x19) as u32 & 0x7ff;
                d.magnify_h = (mag_h_base - 1) as u32 & 0xf;
                d.magnify_v = 0;
                d.display_w = (mag_h_base * w32 - 1) as u32 & 0xfff;
            }
        }
        GS_MODE_PAL => {
            if interlace != 0 {
                d.display_y = (gs_dy + dy32 + 0x48) as u32 & 0x7ff;
                d.display_x = ((gs_dx + 0x290) + dx32 * mag_h_base) as u32 & 0xfff;
                d.magnify_h = (mag_h_base - 1) as u32 & 0xf;
                d.magnify_v = 0;
                d.display_w = (mag_h_base * w32 - 1) as u32 & 0xfff;
                d.display_h = if ffmode != 0 { ((h32 << 1) - 1) as u32 & 0x7ff } else { (h32 - 1) as u32 & 0x7ff };
            } else {
                d.display_h = (h32 - 1) as u32 & 0x7ff;
                d.display_x = ((gs_dx + 0x290) + dx32 * mag_h_base) as u32 & 0xfff;
                d.display_y = (dy32 + gs_dy + 0x48) as u32 & 0x7ff;
                d.magnify_h = (mag_h_base - 1) as u32 & 0xf;
                d.magnify_v = 0;
                d.display_w = (mag_h_base * w32 - 1) as u32 & 0xfff;
            }
        }
        GS_MODE_DTV_480P => {
            let t = 0x2D0 - w32;
            let adj = (t + (t >> 31)) / 2 * 2;
            d.display_x = (gs_dx + adj + (dx32 << 1) + 0xE8) as u32 & 0xfff;
            d.display_h = (h32 - 1) as u32 & 0x7ff;
            d.display_w = ((w32 << 1) - 1) as u32 & 0xfff;
            d.display_y = (gs_dy + dy32 + 0x23) as u32 & 0x7ff;
            d.magnify_h = 1;
            d.magnify_v = 0;
        }
        _ => {
            // Upstream prints "Unsupported video mode" and leaves
            // the display fields untouched (garbage); the zeroed
            // defaults above replace the garbage (documented).
        }
    }
}

/// `GsSetDefaultDisplayEnvAddress`.
pub fn gs_set_default_display_env_address(dispenv: &mut GsDispenv, vram_addr: u16) {
    dispenv.dispfb.address = vram_addr as u32;
}

/// `GsSetDefaultZBufferEnv`.
pub fn gs_set_default_z_buffer_env(zenv: &mut GsZenv, update_mask: u8) {
    zenv.update_mask = update_mask;
}

/// `GsSetDefaultZBufferEnvAddress`.
pub fn gs_set_default_z_buffer_env_address(zenv: &mut GsZenv, vram_addr: u16, psm: u8) {
    zenv.vram_addr = vram_addr;
    zenv.psm = psm;
}

fn shifted16(v: u16) -> u16 {
    (((v as u32) << 4) & 0xffff) as u16
}

/// `GsPutDrawEnv1`; calls [`gs_clear_draw_env1`] when
/// `auto_clear` is set (upstream).
pub fn gs_put_draw_env1(drawenv: &GsDrawenv) {
    gs_set_xy_offset1(shifted16(drawenv.offset_x), shifted16(drawenv.offset_y));
    gs_set_scissor1(
        drawenv.clip.x,
        drawenv.clip.y,
        drawenv.clip.x.wrapping_add(drawenv.clip.w),
        drawenv.clip.y.wrapping_add(drawenv.clip.h),
    );
    gs_set_frame1(drawenv.vram_addr, drawenv.fbw, drawenv.psm, drawenv.draw_mask);
    if drawenv.auto_clear != 0 {
        gs_clear_draw_env1(drawenv);
    }
}

/// `GsPutDrawEnv2`; calls [`gs_clear_draw_env2`] when
/// `auto_clear` is set (upstream).
pub fn gs_put_draw_env2(drawenv: &GsDrawenv) {
    gs_set_xy_offset2(shifted16(drawenv.offset_x), shifted16(drawenv.offset_y));
    gs_set_scissor2(
        drawenv.clip.x,
        drawenv.clip.y,
        drawenv.clip.x.wrapping_add(drawenv.clip.w),
        drawenv.clip.y.wrapping_add(drawenv.clip.h),
    );
    gs_set_frame2(drawenv.vram_addr, drawenv.fbw, drawenv.psm, drawenv.draw_mask);
    if drawenv.auto_clear != 0 {
        gs_clear_draw_env2(drawenv);
    }
}

fn clear_draw_env(drawenv: &GsDrawenv, context: u64) {
    let p = prim_area();
    set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r_prim(nth(p, 1), GS_PRIM_SPRITE, 0, 0, 0, 1, 0, 1, context, 0);
    set_r_rgbaq(nth(p, 2), drawenv.bg_color.r, drawenv.bg_color.g, drawenv.bg_color.b, drawenv.bg_color.a, drawenv.bg_color.q);
    let x0 = ((drawenv.offset_x as u32).wrapping_add(drawenv.clip.x as u32)) << 4;
    let y0 = ((drawenv.offset_y as u32).wrapping_add(drawenv.clip.y as u32)) << 4;
    let x1 = ((drawenv.offset_x as u32).wrapping_add(drawenv.clip.x as u32).wrapping_add(drawenv.clip.w as u32)) << 4;
    let y1 = ((drawenv.offset_y as u32).wrapping_add(drawenv.clip.y as u32).wrapping_add(drawenv.clip.h as u32)) << 4;
    set_r_xyz2(nth(p, 3), x0, y0, 0);
    set_r_xyz2(nth(p, 4), x1, y1, 0);
    send_workarea(5);
}

/// `GsClearDrawEnv1`: sprite-clear context 1 with `bg_color`.
pub fn gs_clear_draw_env1(drawenv: &GsDrawenv) {
    clear_draw_env(drawenv, 0);
}

/// `GsClearDrawEnv2`: sprite-clear context 2 with `bg_color`.
pub fn gs_clear_draw_env2(drawenv: &GsDrawenv) {
    clear_draw_env(drawenv, 1);
}

/// `GsPutDisplayEnv1`: write DISPLAY1/DISPFB1 privileged regs.
pub fn gs_put_display_env1(dispenv: &GsDispenv) {
    regs::write_reg(regs::REG_DISPLAY1, dispenv.disp.to_word());
    regs::write_reg(regs::REG_DISPFB1, dispenv.dispfb.to_word());
}

/// `GsPutDisplayEnv2`: write DISPLAY2/DISPFB2 privileged regs.
pub fn gs_put_display_env2(dispenv: &GsDispenv) {
    regs::write_reg(regs::REG_DISPLAY2, dispenv.disp.to_word());
    regs::write_reg(regs::REG_DISPFB2, dispenv.dispfb.to_word());
}

// ---------- Zbuffer.c ----------

/// `GsPutZBufferEnv1`.
pub fn gs_put_z_buffer_env1(zenv: &GsZenv) {
    let p = prim_area();
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_zbuf(zenv.vram_addr as u64, zenv.psm as u64, zenv.update_mask as u64), reg::ZBUF_1);
    send_workarea(2);
}

/// `GsPutZBufferEnv2`.
///
/// Upstream bug preserved: the GIF tag declares NLOOP=4 but
/// only one register write (2 qwords total) is sent, exactly
/// as in `Zbuffer.c`.
pub fn gs_put_z_buffer_env2(zenv: &GsZenv) {
    let p = prim_area();
    set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_zbuf(zenv.vram_addr as u64, zenv.psm as u64, zenv.update_mask as u64), reg::ZBUF_2);
    send_workarea(2);
}

// ---------- primitives.c ----------

/// `GS_TEST` shadow state for the enable helpers.
#[derive(Clone, Copy, Debug, Default)]
struct GsTestShadow {
    atest_enable: u16,
    atest_method: u16,
    atest_reference: u8,
    atest_fail_method: u16,
    datest_enable: u16,
    datest_mode: u16,
    ztest_enable: u16,
    ztest_method: u16,
}

static mut GSGLOBAL_TEST1: GsTestShadow = GsTestShadow {
    atest_enable: 0,
    atest_method: 0,
    atest_reference: 0,
    atest_fail_method: 0,
    datest_enable: 0,
    datest_mode: 0,
    ztest_enable: 0,
    ztest_method: 0,
};
static mut GSGLOBAL_TEST2: GsTestShadow = GsTestShadow {
    atest_enable: 0,
    atest_method: 0,
    atest_reference: 0,
    atest_fail_method: 0,
    datest_enable: 0,
    datest_mode: 0,
    ztest_enable: 0,
    ztest_method: 0,
};

fn test1() -> &'static mut GsTestShadow {
    unsafe { &mut *core::ptr::addr_of_mut!(GSGLOBAL_TEST1) }
}

fn test2() -> &'static mut GsTestShadow {
    unsafe { &mut *core::ptr::addr_of_mut!(GSGLOBAL_TEST2) }
}

fn put_pixel_test1(t: &GsTestShadow) {
    gs_set_pixel_test1(
        t.atest_enable as u8,
        t.atest_method as u8,
        t.atest_reference,
        t.atest_fail_method as u8,
        t.datest_enable as u8,
        t.datest_mode as u8,
        t.ztest_enable as u8,
        t.ztest_method as u8,
    );
}

fn put_pixel_test2(t: &GsTestShadow) {
    gs_set_pixel_test2(
        t.atest_enable as u8,
        t.atest_method as u8,
        t.atest_reference,
        t.atest_fail_method as u8,
        t.datest_enable as u8,
        t.datest_mode as u8,
        t.ztest_enable as u8,
        t.ztest_method as u8,
    );
}

/// `GsOverridePrimAttributes`: `override_` != 0 selects PRMODE
/// (PRMODECONT=0), zero selects per-PRIM attributes
/// (PRMODECONT=1), exactly as upstream's code (its comment
/// swaps the two labels).
pub fn gs_override_prim_attributes(override_: i8, iip: i8, tme: i8, fge: i8, abe: i8, aa1: i8, fst: i8, ctxt: i8, fix: i8) {
    let p = prim_area();
    set_gif_tag(p, 2, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), if override_ != 0 { 0 } else { 1 }, reg::PRMODECONT);
    set_r(
        nth(p, 2),
        enc_prmode(iip as u64, tme as u64, fge as u64, abe as u64, aa1 as u64, fst as u64, ctxt as u64, fix as u64),
        reg::PRMODE,
    );
    send_workarea(3);
}

/// `GsEnableDithering` (`mode` unused upstream).
pub fn gs_enable_dithering(enable: u8, mode: i32) {
    let _ = mode;
    let p = prim_area();
    if enable != 0 {
        set_gif_tag(p, 3, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
        set_r(nth(p, 1), 1, reg::DTHE);
        set_r(
            nth(p, 2),
            enc_dimx([4, 2, 5, 3, 0, 6, 1, 7, 5, 3, 4, 2, 1, 7, 0, 6]),
            reg::DIMX,
        );
        set_r(nth(p, 3), 1, reg::COLCLAMP);
        dma_send(prim_cached_addr(), 4);
    } else {
        set_gif_tag(p, 2, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
        set_r(nth(p, 1), 0, reg::DTHE);
        set_r(nth(p, 2), enc_dimx([0; 16]), reg::DIMX);
        dma_send(prim_cached_addr(), 3);
    }
    dma_wait();
}

/// `GsEnableAlphaTransparency1`.
pub fn gs_enable_alpha_transparency1(enable: u16, method: u16, alpha_ref: u8, fail_method: u16) {
    let p = prim_area();
    {
        let t = test1();
        t.atest_enable = enable;
        t.atest_method = method;
        t.atest_reference = alpha_ref;
        t.atest_fail_method = fail_method;
        put_pixel_test1(t);
    }
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_texa(0x80, 0, 0x00), reg::TEXA);
    send_workarea(2);
}

/// `GsEnableAlphaTransparency2`.
pub fn gs_enable_alpha_transparency2(enable: u16, method: u16, alpha_ref: u8, fail_method: u16) {
    let p = prim_area();
    {
        let t = test2();
        t.atest_enable = enable;
        t.atest_method = method;
        t.atest_reference = alpha_ref;
        t.atest_fail_method = fail_method;
        put_pixel_test2(t);
    }
    set_gif_tag(p, 1, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(nth(p, 1), enc_texa(0x80, 0, 0x00), reg::TEXA);
    send_workarea(2);
}

/// `GsEnableZbuffer1`.
pub fn gs_enable_zbuffer1(enable: u16, test_method: u16) {
    let t = test1();
    t.ztest_enable = enable;
    t.ztest_method = test_method;
    put_pixel_test1(t);
}

/// `GsEnableZbuffer2`.
pub fn gs_enable_zbuffer2(enable: u16, test_method: u16) {
    let t = test2();
    t.ztest_enable = enable;
    t.ztest_method = test_method;
    put_pixel_test2(t);
}

/// `GsEnableAlphaBlending1`.
pub fn gs_enable_alpha_blending1(enable: u16) {
    let p = prim_area();
    set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    if enable != 0 {
        set_r(nth(p, 1), enc_alpha(0, 1, 0, 1, 0x00), reg::ALPHA_1);
    } else {
        set_r(nth(p, 1), enc_alpha(0, 0, 0, 0, 0x80), reg::ALPHA_1);
    }
    set_r(nth(p, 2), 0, reg::PABE);
    set_r(nth(p, 3), 0, reg::FBA_1);
    set_r(nth(p, 4), enc_texa(0x80, 0, 0x00), reg::TEXA);
    send_workarea(5);
}

/// `GsEnableAlphaBlending2`.
pub fn gs_enable_alpha_blending2(enable: u16) {
    let p = prim_area();
    set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    if enable != 0 {
        set_r(nth(p, 1), enc_alpha(0, 1, 0, 1, 0x00), reg::ALPHA_2);
    } else {
        set_r(nth(p, 1), enc_alpha(0, 0, 0, 0, 0x80), reg::ALPHA_2);
    }
    set_r(nth(p, 2), 0, reg::PABE);
    set_r(nth(p, 3), 0, reg::FBA_2);
    set_r(nth(p, 4), enc_texa(0x80, 0, 0x00), reg::TEXA);
    send_workarea(5);
}

// ---------- sync.c ----------

/// `GsDrawSync`: mode 0 and default both spin on the GIF DMA
/// channel (upstream `switch`).
pub fn gs_draw_sync(mode: i32) {
    let _ = mode;
    dma_wait();
}

fn csr_poll_bit(bit: u64) {
    regs::write_reg(regs::REG_CSR, bit);
    while regs::read_reg(regs::REG_CSR) & bit == 0 {}
}

/// `GsHSync`.
///
/// Upstream quirk preserved: `mode == 1` waits for nothing
/// (only mode 0 waits once and mode > 1 loops `mode` times).
pub fn gs_h_sync(mode: i32) {
    match mode {
        0 => csr_poll_bit(4),
        _ => {
            if mode > 1 {
                let mut i = 0;
                while i < mode {
                    csr_poll_bit(4);
                    i += 1;
                }
            }
        }
    }
}

/// `GsVSync`.
///
/// Upstream quirk preserved: `mode == 1` waits for nothing
/// (only mode 0 waits once and mode > 1 loops `mode` times).
pub fn gs_v_sync(mode: i32) {
    match mode {
        0 => csr_poll_bit(8),
        _ => {
            if mode > 1 {
                let mut i = 0;
                while i < mode {
                    csr_poll_bit(8);
                    i += 1;
                }
            }
        }
    }
}

// ---------- packets.c ----------

/// `GS_GIF_DMACHAIN_TAG` (source chain tag, 128 bits).
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsGifDmaChainTag {
    /// Low 64 bits (QWC/PCE/ID/IRQ/ADDR/SPR fields).
    pub lo: u64,
    /// High 64 bits (upstream pad2, zero).
    pub hi: u64,
}

impl GsGifDmaChainTag {
    /// Encode fields (pad bits zero).
    pub const fn encode(qwc: u64, pce: u64, id: u64, irq: u64, addr: u64, spr: u64) -> Self {
        Self {
            lo: (qwc & 0xffff) | ((pce & 3) << 26) | ((id & 7) << 28) | ((irq & 1) << 31) | (((addr & 0x7fff_ffff) & 0xffff_ffff) << 32) | ((spr & 1) << 63),
            hi: 0,
        }
    }
}

/// `GS_GIF_PACKET`: one chain tag plus `N` data qwords.
/// Upstream uses `N = GS_PACKET_DATA_QWORD_MAX`; smaller `N`
/// is allowed when the owning [`GsPacketTable`] is built with
/// a matching capacity.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug)]
pub struct GsGifPacket<const N: usize> {
    /// DMAC chain tag.
    pub tag: GsGifDmaChainTag,
    /// Packet data qwords.
    pub data: [GsQword; N],
}

impl<const N: usize> GsGifPacket<N> {
    /// All-zero packet (for static packet-table storage).
    pub const fn zero() -> Self {
        Self {
            tag: GsGifDmaChainTag { lo: 0, hi: 0 },
            data: [GsQword { lo: 0, hi: 0 }; N],
        }
    }
}

/// `GS_PACKET_TABLE` plus a Rust-only `packet_qwords` capacity
/// (per-packet qword capacity; upstream hardcodes
/// `GS_PACKET_DATA_QWORD_MAX`).
pub struct GsPacketTable {
    /// Number of packets in `packets`.
    pub packet_count: u32,
    /// Current packet index.
    pub packet_offset: u32,
    /// Current qword offset inside the current packet.
    pub qword_offset: u32,
    /// Base of the packet storage (`GS_GIF_PACKET` array).
    pub packets: *mut u8,
    /// Per-packet data capacity in qwords.
    pub packet_qwords: u32,
}

impl GsPacketTable {
    /// Table over `packet_count` upstream-sized packets.
    pub fn new(packets: *mut u8, packet_count: u32) -> Self {
        Self {
            packet_count,
            packet_offset: 0,
            qword_offset: 0,
            packets,
            packet_qwords: GS_PACKET_DATA_QWORD_MAX as u32,
        }
    }

    /// Table over `packet_count` packets of `packet_qwords`
    /// data qwords each (storage must match that stride).
    pub fn with_capacity(packets: *mut u8, packet_count: u32, packet_qwords: u32) -> Self {
        Self {
            packet_count,
            packet_offset: 0,
            qword_offset: 0,
            packets,
            packet_qwords,
        }
    }

    fn packet_stride(&self) -> usize {
        16 + (self.packet_qwords as usize) * 16
    }

    fn packet_base(&self, idx: u32) -> *mut u8 {
        unsafe { self.packets.add(idx as usize * self.packet_stride()) }
    }

    fn write_tag(&self, idx: u32, tag: GsGifDmaChainTag) {
        let base = uncached(self.packet_base(idx)) as *mut u64;
        unsafe {
            core::ptr::write_volatile(base, tag.lo);
            core::ptr::write_volatile(base.add(1), tag.hi);
        }
    }

    /// `GsGifPacketsAlloc`: carve `num_qwords` from the current
    /// packet (closing it with a NEXT tag when full). Returns
    /// the cached pointer; stage through [`uncached`], like
    /// upstream samples, or sync before executing.
    pub fn alloc(&mut self, num_qwords: u32) -> *mut GsQword {
        if num_qwords <= self.packet_qwords.saturating_sub(self.qword_offset) {
            let ptr = unsafe {
                let base = self.packet_base(self.packet_offset) as *mut GsQword;
                base.add(1).add(self.qword_offset as usize)
            };
            self.qword_offset += num_qwords;
            ptr
        } else if self.packet_offset + 1 == self.packet_count {
            core::ptr::null_mut()
        } else {
            let next_addr = uncached(self.packet_base(self.packet_offset + 1)) as u64;
            self.write_tag(
                self.packet_offset,
                GsGifDmaChainTag::encode(self.qword_offset as u64, 0, 0x02, 0, next_addr, 0),
            );
            self.qword_offset = 0;
            self.packet_offset += 1;
            if num_qwords <= self.packet_qwords {
                let ptr = unsafe {
                    let base = self.packet_base(self.packet_offset) as *mut GsQword;
                    base.add(1)
                };
                self.qword_offset = num_qwords;
                ptr
            } else {
                core::ptr::null_mut()
            }
        }
    }

    /// `GsGifPacketsClear`: restart at packet 0, offset 0.
    pub fn clear(&mut self) {
        self.packet_offset = 0;
        self.qword_offset = 0;
    }

    /// `GsGifPacketsExecute`: close the current packet with an
    /// END tag and chain-DMA the table from packet 0.
    pub fn execute(&mut self, wait: u16) -> i32 {
        if self.packet_offset == 0 && self.qword_offset == 0 {
            return 0;
        }
        if self.packets.is_null() {
            return -1;
        }
        self.write_tag(
            self.packet_offset,
            GsGifDmaChainTag::encode(self.qword_offset as u64, 0, 0x07, 0, 0, 0),
        );
        dma_send_tag(core::ptr::null(), 0, self.packet_base(0));
        if wait != 0 {
            dma_wait();
        }
        0
    }
}

// ---------- texture.c: image upload + VRAM allocator ----------

/// `GS_IMAGE`: image upload descriptor. `vram_addr`/`vram_width`
/// are in upstream units (2048-byte blocks / 64-pixel units).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GsImage {
    /// X offset in VRAM.
    pub x: u16,
    /// Y offset in VRAM.
    pub y: u16,
    /// Image width in pixels.
    pub width: u16,
    /// Image height in pixels.
    pub height: u16,
    /// Address in frame buffer (2048-byte blocks).
    pub vram_addr: u16,
    /// Width of VRAM (1 = 64 pixels).
    pub vram_width: u8,
    /// Pixel storage mode.
    pub psm: u8,
}

/// `GsLoadImage`: upload `source` (packed pixels,
/// `width` x `height` at `dest.psm`) to VRAM. Returns 1 on
/// success, -1 for an unsupported PSM (upstream exactly:
/// only TEX_32/24/16/8/4).
pub fn gs_load_image(source: &[u8], dest: &GsImage) -> i32 {
    let npix = dest.width as u32 * dest.height as u32;
    let img_qwc: u32 = match dest.psm {
        GS_TEX_32 => (npix * 4) / 16,
        GS_TEX_24 => (npix * 3) / 16,
        GS_TEX_16 => (npix * 2) / 16,
        GS_TEX_8 => npix / 16,
        GS_TEX_4 => (npix / 2) / 16,
        _ => return -1,
    };
    let p = prim_area();
    set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
    set_r(
        nth(p, 1),
        gs_set_bitbltbuf(0, 0, 0, dest.vram_addr as u64, dest.vram_width as u64, dest.psm as u64),
        reg::BITBLTBUF,
    );
    set_r(nth(p, 2), enc_trxpos(0, 0, dest.x as u64, dest.y as u64, 0), reg::TRXPOS);
    set_r(nth(p, 3), (dest.width as u64 & 0xfff) | (((dest.height as u64) & 0xfff) << 32), reg::TRXREG);
    set_r(nth(p, 4), 0, reg::TRXDIR);
    send_workarea(5);

    let mut src_off: usize = 0;
    let send_chunk = |count: u32, src_off: &mut usize| {
        set_gif_tag(p, count as u64, 1, 0, 0, GS_GIF_IMAGE, 0, 0);
        dma_send(prim_cached_addr(), 1);
        dma_wait();
        let bytes = (count as usize) * 16;
        let src_ptr = unsafe { source.as_ptr().add(*src_off) };
        // Deviation (documented): upstream assumes coherent
        // source data; write back so HW DMAC reads fresh RAM.
        prussia_kernel::sync_dcache(src_ptr, unsafe { src_ptr.add(bytes) });
        dma_send(src_ptr, count);
        dma_wait();
        *src_off += bytes;
    };
    let max = img_qwc / 16384;
    let remainder = img_qwc % 16384;
    for _ in 0..max {
        send_chunk(16384, &mut src_off);
    }
    if remainder != 0 {
        send_chunk(remainder, &mut src_off);
    }
    1
}

// VRAM allocator state (texture.c statics). Units follow
// upstream formulas verbatim (see the alloc fns).
static mut VR_ADDR: u32 = 0;
static mut VR_TEX_START: u32 = 0;
static mut VR_2NDTOLAST_ALLOC: u32 = 0;

fn vr_addr() -> u32 {
    unsafe { *core::ptr::addr_of!(VR_ADDR) }
}

fn vr_set(v: u32) {
    unsafe { *core::ptr::addr_of_mut!(VR_ADDR) = v };
}

/// `GsVramAllocFrameBuffer`: bump-allocate a frame buffer.
/// Returns the address in 2048-byte blocks (frame-buffer
/// units), or `-EINVAL` (-22) for an unknown PSM. The size
/// arithmetic (words for >=8bpp, bytes for 4bpp) is upstream's.
pub fn gs_vram_alloc_frame_buffer(w: i16, h: i16, psm: i16) -> i32 {
    let byte_pp: i32 = match psm as u8 {
        GS_PIXMODE_32 | GS_TEX_4HH | GS_TEX_4HL | GS_TEX_8H | GS_ZBUFF_32 | GS_ZBUFF_24 | GS_PIXMODE_24 => 4,
        GS_PIXMODE_16 | GS_PIXMODE_16S | GS_ZBUFF_16 => 2,
        GS_TEX_8 => 1,
        GS_TEX_4 => 0,
        _ => return -22,
    };
    let size: i32 = if byte_pp > 0 {
        ((w as i32 * h as i32) * byte_pp) / 4
    } else {
        (w as i32 * h as i32) / 2
    };
    let mut addr = vr_addr();
    let remainder = addr % 2048;
    if remainder != 0 {
        addr += 2048 - remainder;
    }
    let ret = (addr / 2048) as i32;
    addr = addr.wrapping_add(size as u32);
    vr_set(addr);
    unsafe { *core::ptr::addr_of_mut!(VR_TEX_START) = addr };
    ret
}

/// `GsVramAllocTextureBuffer`: bump-allocate a texture buffer.
/// Returns the address in 64-byte blocks (texture units), or
/// `-EINVAL` (-22) for an unknown PSM (Z-buffer PSMs are not
/// accepted here, upstream).
pub fn gs_vram_alloc_texture_buffer(w: i16, h: i16, psm: i16) -> i32 {
    let byte_pp: i32 = match psm as u8 {
        GS_PIXMODE_32 | GS_PIXMODE_24 | GS_TEX_8H | GS_TEX_4HH | GS_TEX_4HL => 4,
        GS_PIXMODE_16 | GS_PIXMODE_16S => 2,
        GS_TEX_8 => 1,
        GS_TEX_4 => 0,
        _ => return -22,
    };
    let size: i32 = if byte_pp > 0 {
        ((w as i32 * h as i32) * byte_pp) / 4
    } else {
        (w as i32 * h as i32) / 2
    };
    let mut addr = vr_addr();
    unsafe { *core::ptr::addr_of_mut!(VR_2NDTOLAST_ALLOC) = addr };
    let remainder = addr % 64;
    if remainder != 0 {
        addr += 64 - remainder;
    }
    let ret = (addr / 64) as i32;
    addr = addr.wrapping_add(size as u32);
    vr_set(addr);
    ret
}

/// `GsVramFreeAllTextureBuffer`: rewind to the end of the last
/// frame-buffer allocation (upstream).
pub fn gs_vram_free_all_texture_buffer() {
    let start = unsafe { *core::ptr::addr_of!(VR_TEX_START) };
    vr_set(start);
}

/// `GsVramFreeAll`: reset the allocator (upstream leaves
/// `vr_2ndtolast_alloc` untouched).
pub fn gs_vram_free_all() {
    vr_set(0);
    unsafe { *core::ptr::addr_of_mut!(VR_TEX_START) = 0 };
}

// ---------- DoubleBuff.c ----------

static mut GS_DB_DRAW_BUFFER: i32 = 0;

/// `GsDbGetDrawBuffer`.
pub fn gs_db_get_draw_buffer() -> i32 {
    unsafe { *core::ptr::addr_of!(GS_DB_DRAW_BUFFER) }
}

/// `GsDbGetDisplayBuffer`.
pub fn gs_db_get_display_buffer() -> i32 {
    if gs_db_get_draw_buffer() != 0 {
        0
    } else {
        1
    }
}

/// `GsDbSwapBuffer`.
pub fn gs_db_swap_buffer() {
    let cur = gs_db_get_draw_buffer();
    unsafe { *core::ptr::addr_of_mut!(GS_DB_DRAW_BUFFER) = if cur != 0 { 0 } else { 1 } };
}
