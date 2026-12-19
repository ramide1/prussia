//! GIF packet builder (packed mode) and the GIF DMA sender.
//! Tag/register encodings ported from ps2sdk `gif_tags.h`/`gs_gp.h` and
//! the drawing-environment sequence from `ee/draw/src/draw.c`.

use crate::display::{Framebuffer, Psm};
use aligned::{Aligned, A16};
use core::ptr;
use prussia_dma::{Gif, Transfer, Vif1};

/// GIF register ids.
pub mod gifreg {
    /// PRIM
    pub const PRIM: u64 = 0x00;
    /// RGBAQ
    pub const RGBAQ: u64 = 0x01;
    /// ST (texture coordinates, with Q in RGBAQ)
    pub const ST: u64 = 0x02;
    /// UV (texture coordinates, fixed point)
    pub const UV: u64 = 0x03;
    /// XYZF2 (with fog, drawing kick)
    pub const XYZF2: u64 = 0x04;
    /// XYZ2
    pub const XYZ2: u64 = 0x05;
    /// XYZF3 (with fog, no drawing kick)
    pub const XYZF3: u64 = 0x0C;
    /// XYZ3 (no drawing kick)
    pub const XYZ3: u64 = 0x0D;
    /// AD (A+D register)
    pub const AD: u64 = 0x0E;
    /// NOP
    pub const NOP: u64 = 0x0F;
}

/// GS primitive types (`GIF_PRIM_*` in gif_tags.h).
pub mod primtype {
    /// Point.
    pub const POINT: u64 = 0x00;
    /// Line.
    pub const LINE: u64 = 0x01;
    /// Line strip.
    pub const LINESTRIP: u64 = 0x02;
    /// Triangle.
    pub const TRIANGLE: u64 = 0x03;
    /// Triangle strip.
    pub const TRISTRIP: u64 = 0x04;
    /// Triangle fan.
    pub const TRIFAN: u64 = 0x05;
    /// Sprite.
    pub const SPRITE: u64 = 0x06;
}

/// GS giftag register ids used by the drawing environment.
pub mod gsreg {
    /// TEX0_1
    pub const TEX0: u64 = 0x06;
    /// TEX1_1 (sampling/LOD)
    pub const TEX1: u64 = 0x14;
    /// TEX2_1 (CLUT-only texture register)
    pub const TEX2: u64 = 0x16;
    /// SCANMSK
    pub const SCANMSK: u64 = 0x22;
    /// MIPTBP1_1
    pub const MIPTBP1: u64 = 0x34;
    /// MIPTBP2_1
    pub const MIPTBP2: u64 = 0x36;
    /// CLAMP_1
    pub const CLAMP: u64 = 0x08;
    /// XYOFFSET_1
    pub const XYOFFSET: u64 = 0x18;
    /// PRMODECONT
    pub const PRMODECONT: u64 = 0x1A;
    /// PRMODE
    pub const PRMODE: u64 = 0x1B;
    /// TEXA
    pub const TEXA: u64 = 0x3B;
    /// FOGCOL
    pub const FOGCOL: u64 = 0x3D;
    /// SCISSOR_1
    pub const SCISSOR: u64 = 0x40;
    /// ALPHA_1
    pub const ALPHA: u64 = 0x42;
    /// DIMX
    pub const DIMX: u64 = 0x44;
    /// DTHE
    pub const DTHE: u64 = 0x45;
    /// COLCLAMP
    pub const COLCLAMP: u64 = 0x46;
    /// TEST_1
    pub const TEST: u64 = 0x47;
    /// PABE
    pub const PABE: u64 = 0x49;
    /// FBA_1
    pub const FBA: u64 = 0x4A;
    /// FRAME_1
    pub const FRAME: u64 = 0x4C;
    /// ZBUF_1
    pub const ZBUF: u64 = 0x4E;
    /// FINISH
    pub const FINISH: u64 = 0x61;
    /// TEXFLUSH
    pub const TEXFLUSH: u64 = 0x3F;
    /// TEXCLUT
    pub const TEXCLUT: u64 = 0x1C;
    /// BITBLTBUF
    pub const BITBLTBUF: u64 = 0x50;
    /// TRXPOS
    pub const TRXPOS: u64 = 0x51;
    /// TRXREG
    pub const TRXREG: u64 = 0x52;
    /// TRXDIR
    pub const TRXDIR: u64 = 0x53;
}

/// `GIF_SET_TAG(nloop, eop, pre, prim, flg, nreg)`; flg 0 = packed.
pub const fn gif_set_tag(nloop: u64, eop: u64, pre: u64, prim: u64, flg: u64, nreg: u64) -> u64 {
    (nloop & 0x7fff) | ((eop & 1) << 15) | ((pre & 1) << 46) | ((prim & 0x7ff) << 47) | ((flg & 3) << 58) | ((nreg & 0xf) << 60)
}

/// `GIF_SET_PRIM(...)`.
pub const fn gif_set_prim(prim: u64, iip: u64, tme: u64, fge: u64, abe: u64, aa1: u64, fst: u64, ctxt: u64, fix: u64) -> u64 {
    (prim & 7)
        | ((iip & 1) << 3)
        | ((tme & 1) << 4)
        | ((fge & 1) << 5)
        | ((abe & 1) << 6)
        | ((aa1 & 1) << 7)
        | ((fst & 1) << 8)
        | ((ctxt & 1) << 9)
        | ((fix & 1) << 10)
}

/// `GIF_SET_RGBAQ(r, g, b, a, q)`.
pub const fn gif_set_rgbaq(r: u64, g: u64, b: u64, a: u64, q: u64) -> u64 {
    (r & 0xff) | ((g & 0xff) << 8) | ((b & 0xff) << 16) | ((a & 0xff) << 24) | ((q & 0xffff_ffff) << 32)
}

/// `GIF_SET_XYZ(x, y, z)` (12.4 fixed point fields).
pub const fn gif_set_xyz(x: u64, y: u64, z: u64) -> u64 {
    (x & 0xffff) | ((y & 0xffff) << 16) | ((z & 0xffff_ffff) << 32)
}

const fn gs_set_frame(fba: u64, fbw: u64, psm: u64, fmsk: u64) -> u64 {
    (fba & 0x1ff) | ((fbw & 0x3f) << 16) | ((psm & 0x3f) << 24) | ((fmsk & 0xffff_ffff) << 32)
}

const fn gs_set_zbuf(zba: u64, zsm: u64, zmsk: u64) -> u64 {
    (zba & 0x1ff) | ((zsm & 0xf) << 24) | ((zmsk & 1) << 32)
}

const fn gs_set_test(aten: u64, atmeth: u64, atref: u64, atfail: u64, daten: u64, datmd: u64, zten: u64, ztmeth: u64) -> u64 {
    (aten & 1)
        | ((atmeth & 7) << 1)
        | ((atref & 0xff) << 4)
        | ((atfail & 3) << 12)
        | ((daten & 1) << 14)
        | ((datmd & 1) << 15)
        | ((zten & 1) << 16)
        | ((ztmeth & 3) << 17)
}

const fn gs_set_alpha(a: u64, b: u64, c: u64, d: u64, alpha: u64) -> u64 {
    (a & 3) | ((b & 3) << 2) | ((c & 3) << 4) | ((d & 3) << 6) | ((alpha & 0xff) << 32)
}

const fn gs_set_scissor(x0: u64, x1: u64, y0: u64, y1: u64) -> u64 {
    (x0 & 0x7ff) | ((x1 & 0x7ff) << 16) | ((y0 & 0x7ff) << 32) | ((y1 & 0x7ff) << 48)
}

const fn gs_set_xyoffset(x: u64, y: u64) -> u64 {
    (x & 0xffff) | ((y & 0xffff) << 32)
}

const fn gs_set_dimx(
    d00: u64, d01: u64, d02: u64, d03: u64,
    d10: u64, d11: u64, d12: u64, d13: u64,
    d20: u64, d21: u64, d22: u64, d23: u64,
    d30: u64, d31: u64, d32: u64, d33: u64,
) -> u64 {
    (d00 & 3)
        | ((d01 & 3) << 4)
        | ((d02 & 3) << 8)
        | ((d03 & 3) << 12)
        | ((d10 & 3) << 16)
        | ((d11 & 3) << 20)
        | ((d12 & 3) << 24)
        | ((d13 & 3) << 28)
        | ((d20 & 3) << 32)
        | ((d21 & 3) << 36)
        | ((d22 & 3) << 40)
        | ((d23 & 3) << 44)
        | ((d30 & 3) << 48)
        | ((d31 & 3) << 52)
        | ((d32 & 3) << 56)
        | ((d33 & 3) << 60)
}

const fn gs_set_texa(a0: u64, am: u64, a1: u64) -> u64 {
    (a0 & 0xff) | ((am & 1) << 15) | ((a1 & 0xff) << 32)
}

/// `GS_SET_TEX0(...)` (full form; CLUT fields zero for direct-color PSMs).
pub const fn gs_set_tex0(
    tba: u64,
    tbw: u64,
    psm: u64,
    tw: u64,
    th: u64,
    tcc: u64,
    tfx: u64,
    cba: u64,
    cpsm: u64,
    csm: u64,
    csa: u64,
    cld: u64,
) -> u64 {
    (tba & 0x3fff)
        | ((tbw & 0x3f) << 14)
        | ((psm & 0x3f) << 20)
        | ((tw & 0xf) << 26)
        | ((th & 0xf) << 30)
        | ((tcc & 1) << 34)
        | ((tfx & 3) << 35)
        | ((cba & 0x3fff) << 37)
        | ((cpsm & 0xf) << 51)
        | ((csm & 1) << 55)
        | ((csa & 0x1f) << 56)
        | ((cld & 7) << 61)
}

/// `GS_SET_BITBLTBUF(...)`.
pub const fn gs_set_bitbltbuf(sba: u64, sbw: u64, spsm: u64, dba: u64, dbw: u64, dpsm: u64) -> u64 {
    (sba & 0x3fff)
        | ((sbw & 0x3f) << 16)
        | ((spsm & 0x3f) << 24)
        | ((dba & 0x3fff) << 32)
        | ((dbw & 0x3f) << 48)
        | ((dpsm & 0x3f) << 56)
}

/// `GS_SET_TRXPOS(...)` (DIR=0: host to GS).
pub const fn gs_set_trxpos(sx: u64, sy: u64, dx: u64, dy: u64) -> u64 {
    (sx & 0x7ff) | ((sy & 0x7ff) << 16) | ((dx & 0x7ff) << 32) | ((dy & 0x7ff) << 48)
}

/// `GS_SET_TRXREG(W, H)`.
pub const fn gs_set_trxreg(w: u64, h: u64) -> u64 {
    (w & 0xfff) | ((h & 0xfff) << 32)
}

/// `GS_SET_TEX1(LCM, MXL, MMAG, MMIN, MTBA, L, K)`; `k` is the
/// already-scaled K value (`(int)(lod.k * 16)` upstream).
pub const fn gs_set_tex1(lcm: u64, mxl: u64, mmag: u64, mmin: u64, mtba: u64, l: u64, k: u64) -> u64 {
    (lcm & 1)
        | ((mxl & 7) << 2)
        | ((mmag & 1) << 5)
        | ((mmin & 7) << 6)
        | ((mtba & 1) << 9)
        | ((l & 3) << 19)
        | ((k & 0xfff) << 32)
}

/// `draw_convert_rgbq` for one vertex: colour floats scaled by
/// 128 into RGBA bytes, `q` passed through (upstream computes
/// `q = 1/w` per vertex before calling conventions).
pub fn convert_rgbq(r: f32, g: f32, b: f32, alpha: u8, q: f32) -> u64 {
    gif_set_rgbaq(
        (r * 128.0) as i32 as u64,
        (g * 128.0) as i32 as u64,
        (b * 128.0) as i32 as u64,
        alpha as u64,
        q.to_bits() as u64,
    )
}

/// `draw_convert_rgbaq` for one vertex: like [`convert_rgbq`]
/// but alpha comes from the vertex colour float
/// (`(int)(a * 128.0f)` upstream, truncated to a byte).
pub fn convert_rgbaq(r: f32, g: f32, b: f32, a: f32, q: f32) -> u64 {
    gif_set_rgbaq(
        (r * 128.0) as i32 as u64,
        (g * 128.0) as i32 as u64,
        (b * 128.0) as i32 as u64,
        (a * 128.0) as i32 as u64,
        q.to_bits() as u64,
    )
}

/// `draw_convert_st` for one vertex: texture coords scaled by
/// `q` (upstream passes `q = 1/w`).
pub fn convert_st(s: f32, t: f32, q: f32) -> u64 {
    ((s * q).to_bits() as u64) | (((t * q).to_bits() as u64) << 32)
}

/// `draw_convert_xyz` for one vertex: NDC-ish floats mapped with
/// `center_x`/`center_y` in pixels (upstream `ftoi4` = px*16) and
/// `z_bits` depth bits (`max_z = 1 << (z_bits - 1)`).
pub fn convert_xyz(x: f32, y: f32, z: f32, center_x: f32, center_y: f32, z_bits: u32) -> u64 {
    let cx = (center_x * 16.0) as i32;
    let cy = (center_y * 16.0) as i32;
    let max_z = 1u32 << (z_bits - 1);
    let xf = (((x + 1.0) * cx as f32) as i32) as u16 as u64;
    let yf = (((y + 1.0) * (-cy) as f32) as i32) as u16 as u64;
    let zf = (((z + 1.0) * max_z as f32) as i32) as u32 as u64;
    gif_set_xyz(xf, yf, zf)
}

/// `DRAW_XYZ_REGLIST` (draw3d.h): XYZ2, XYZ2.
pub const DRAW_XYZ_REGLIST: u64 = gifreg::XYZ2 | (gifreg::XYZ2 << 4);
/// `DRAW_RGBAQ_REGLIST` (draw3d.h): RGBAQ, XYZ2.
pub const DRAW_RGBAQ_REGLIST: u64 = gifreg::RGBAQ | (gifreg::XYZ2 << 4);
/// `DRAW_UV_REGLIST` (draw3d.h): UV, XYZ2.
pub const DRAW_UV_REGLIST: u64 = gifreg::UV | (gifreg::XYZ2 << 4);
/// `DRAW_RGBAQ_UV_REGLIST` (draw3d.h): RGBAQ, UV, XYZ2.
pub const DRAW_RGBAQ_UV_REGLIST: u64 = gifreg::RGBAQ | (gifreg::UV << 4) | (gifreg::XYZ2 << 8);
/// `DRAW_STQ_REGLIST` (draw3d.h): RGBAQ, ST, XYZ2.
pub const DRAW_STQ_REGLIST: u64 = gifreg::RGBAQ | (gifreg::ST << 4) | (gifreg::XYZ2 << 8);
/// `DRAW_STQ2_REGLIST` (draw3d.h): ST, RGBAQ, XYZ2 (VU1 order).
pub const DRAW_STQ2_REGLIST: u64 = gifreg::ST | (gifreg::RGBAQ << 4) | (gifreg::XYZ2 << 8);

/// `GIF_SET_UV(U, V)` (14.2 fixed-point fields).
pub const fn gif_set_uv(u: u64, v: u64) -> u64 {
    (u & 0x3fff) | ((v & 0x3fff) << 16)
}

/// `GS_SET_TEX2(PSM, CBA, CPSM, CSM, CSA, CLD)`.
pub const fn gs_set_tex2(psm: u64, cba: u64, cpsm: u64, csm: u64, csa: u64, cld: u64) -> u64 {
    ((psm & 0x3f) << 20)
        | ((cba & 0x3fff) << 37)
        | ((cpsm & 0xf) << 51)
        | ((csm & 1) << 55)
        | ((csa & 0x1f) << 56)
        | ((cld & 7) << 61)
}

/// `GS_SET_MIPTBP1`/`GS_SET_MIPTBP2` (identical field layout).
pub const fn gs_set_miptbp(tba1: u64, tbw1: u64, tba2: u64, tbw2: u64, tba3: u64, tbw3: u64) -> u64 {
    (tba1 & 0x3fff)
        | ((tbw1 & 0x3f) << 14)
        | ((tba2 & 0x3fff) << 20)
        | ((tbw2 & 0x3f) << 34)
        | ((tba3 & 0x3fff) << 40)
        | ((tbw3 & 0x3f) << 54)
}

/// `GS_SET_FOGCOL(R, G, B)`.
pub const fn gs_set_fogcol(r: u64, g: u64, b: u64) -> u64 {
    (r & 0xff) | ((g & 0xff) << 8) | ((b & 0xff) << 16)
}

/// `GS_SET_PRMODE(IIP, TME, FGE, ABE, AA1, FST, CTXT, FIX)`.
pub const fn gs_set_prmode(iip: u64, tme: u64, fge: u64, abe: u64, aa1: u64, fst: u64, ctxt: u64, fix: u64) -> u64 {
    ((iip & 1) << 3)
        | ((tme & 1) << 4)
        | ((fge & 1) << 5)
        | ((abe & 1) << 6)
        | ((aa1 & 1) << 7)
        | ((fst & 1) << 8)
        | ((ctxt & 1) << 9)
        | ((fix & 1) << 10)
}

/// `GS_SET_TEXCLUT(CBW, CU, CV)`.
pub const fn gs_set_texclut(cbw: u64, cu: u64, cv: u64) -> u64 {
    (cbw & 0x3f) | ((cu & 0x3f) << 6) | ((cv & 0xfff) << 12)
}

/// log2 of a power-of-two texture dimension (0 for 1, 6 for 64).
pub const fn log2_pow2(v: u32) -> u64 {
    let mut r = 0u64;
    let mut x = v;
    while x > 1 {
        x >>= 1;
        r += 1;
    }
    r
}

/// A drawing vertex: vertex color + perspective `q`, position in
/// pixels (sample-style coordinates, 2048-pixel GS origin folded in
/// like `Packet::fill_rect`), and texture `s`/`t` (floats when the
/// primitive is textured with FST=0).
#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    /// RGBA color bytes.
    pub rgba: [u8; 4],
    /// X position in pixels.
    pub x: f32,
    /// Y position in pixels.
    pub y: f32,
    /// Z position (12.4-style units pre-shifted by caller via `z` raw
    /// integer in the low field; 0.0 is the framebuffer plane here).
    pub z: f32,
    /// Texture S coordinate.
    pub s: f32,
    /// Texture T coordinate.
    pub t: f32,
    /// Perspective divide Q (pass 1.0 for affine).
    pub q: f32,
}

impl Vertex {
    /// Untextured vertex with color and pixel position.
    pub const fn colored(rgba: [u8; 4], x: f32, y: f32) -> Self {
        Self {
            rgba,
            x,
            y,
            z: 0.0,
            s: 0.0,
            t: 0.0,
            q: 1.0,
        }
    }

    /// Textured vertex (affine, q=1).
    pub const fn textured(rgba: [u8; 4], x: f32, y: f32, s: f32, t: f32) -> Self {
        Self {
            rgba,
            x,
            y,
            z: 0.0,
            s,
            t,
            q: 1.0,
        }
    }
}

/// `blend_t` (`draw_alpha_blending`): colour = (c1-c2)*a>>7 + c3.
#[derive(Clone, Copy, Debug, Default)]
pub struct Blend {
    /// Colour 1 (`BLEND_COLOR_*`).
    pub color1: u64,
    /// Colour 2 (`BLEND_COLOR_*`).
    pub color2: u64,
    /// Alpha source (`BLEND_ALPHA_*`).
    pub alpha: u64,
    /// Colour 3 (`BLEND_COLOR_*`).
    pub color3: u64,
    /// Fixed alpha value (when `alpha` is FIXED).
    pub fixed_alpha: u8,
}

/// `prim_t` (`draw_primitive_override_setting`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Prim {
    /// Primitive type (`PRIM_*`).
    pub typ: u8,
    /// Shading (`PRIM_SHADE_*`).
    pub shading: u8,
    /// Texture mapping on/off.
    pub mapping: u8,
    /// Fogging on/off.
    pub fogging: u8,
    /// Blending on/off.
    pub blending: u8,
    /// Antialiasing on/off.
    pub antialiasing: u8,
    /// Mapping type (`PRIM_MAP_*`).
    pub mapping_type: u8,
    /// Fixed colour value (`PRIM_FIXED`/`PRIM_UNFIXED`).
    pub colorfix: u8,
}

/// `lod_t` (`draw_texture_sampling`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Lod {
    /// Calculation (`LOD_FORMULAIC`/`LOD_USE_K`).
    pub calculation: u8,
    /// Max mipmap level.
    pub max_level: u8,
    /// Magnification filter (`LOD_MAG_*`).
    pub mag_filter: u8,
    /// Minification filter (`LOD_MIN_*`).
    pub min_filter: u8,
    /// Mipmap register select (`LOD_MIPMAP_*`).
    pub mipmap_select: u8,
    /// L value.
    pub l: u8,
    /// K value (scaled by 16 when encoded, as upstream).
    pub k: f32,
}

/// `mipmap_t` (`draw_mipmap1`/`draw_mipmap2` use the same fields
/// for levels 1-3 and 4-6 respectively, upstream quirk preserved).
#[derive(Clone, Copy, Debug, Default)]
pub struct Mipmap {
    /// Level 1/4 buffer address (already shifted, as upstream).
    pub address1: u32,
    /// Level 1/4 buffer width (log-ish raw value, as upstream).
    pub width1: i8,
    /// Level 2/5 buffer address.
    pub address2: u32,
    /// Level 2/5 buffer width.
    pub width2: i8,
    /// Level 3/6 buffer address.
    pub address3: u32,
    /// Level 3/6 buffer width.
    pub width3: i8,
}

/// `texwrap_t` (`draw_texture_wrapping`).
#[derive(Clone, Copy, Debug, Default)]
pub struct TexWrap {
    /// Horizontal wrap (`WRAP_*`).
    pub horizontal: u64,
    /// Vertical wrap (`WRAP_*`).
    pub vertical: u64,
    /// Minimum U (region modes).
    pub minu: u64,
    /// Maximum U (region modes).
    pub maxu: u64,
    /// Minimum V (region modes).
    pub minv: u64,
    /// Maximum V (region modes).
    pub maxv: u64,
}

/// `atest_t` (`draw_pixel_test`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Atest {
    /// Alpha test enable.
    pub enable: u64,
    /// Method (`ATEST_METHOD_*`).
    pub method: u64,
    /// Comparison value.
    pub compval: u64,
    /// Keep method (`ATEST_KEEP_*`).
    pub keep: u64,
}

/// `dtest_t` (`draw_pixel_test`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Dtest {
    /// Destination alpha test enable.
    pub enable: u64,
    /// Pass mode (`DTEST_METHOD_*`).
    pub pass: u64,
}

/// `ztest_t` (`draw_pixel_test`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Ztest {
    /// Z test enable.
    pub enable: u64,
    /// Method (`ZTEST_METHOD_*`).
    pub method: u64,
}

/// `zbuffer_t` subset used by `draw_zbuffer` (upstream `enable`
/// is not consulted by that function).
#[derive(Clone, Copy, Debug, Default)]
pub struct ZBuffer {
    /// VRAM word address of the Z buffer (32-bit words).
    pub address: u32,
    /// Z pixel storage mode (`GS_ZBUF_*`).
    pub zsm: u64,
    /// Mask.
    pub mask: u32,
}

/// `texinfo_t` (`draw_texturebuffer`).
#[derive(Clone, Copy, Debug, Default)]
pub struct TexInfo {
    /// log2 width.
    pub width: u8,
    /// log2 height.
    pub height: u8,
    /// Components (`TEXTURE_COMPONENTS_*`).
    pub components: u8,
    /// Function (`TEXTURE_FUNCTION_*`).
    pub function: u8,
}

/// `texbuffer_t` (`draw_texturebuffer`).
#[derive(Clone, Copy, Debug, Default)]
pub struct TexBuffer {
    /// VRAM word address (32-bit words; TBP0 is `address >> 6`).
    pub address: u32,
    /// Width in pixels.
    pub width: u32,
    /// Pixel storage mode.
    pub psm: u64,
    /// Texture info.
    pub info: TexInfo,
}

/// `clutbuffer_t` (`draw_texturebuffer`/`draw_clutbuffer`).
#[derive(Clone, Copy, Debug, Default)]
pub struct ClutBuffer {
    /// VRAM word address (32-bit words; CBP is `address >> 6`).
    pub address: u32,
    /// CLUT pixel storage mode.
    pub psm: u64,
    /// Storage mode (`CLUT_STORAGE_MODE1`/`2`).
    pub storage_mode: u64,
    /// CLUT start index (forced to 0 by the draw setters when
    /// `storage_mode == CLUT_STORAGE_MODE2`, as upstream).
    pub start: u64,
    /// Load method (`CLUT_LOAD_*` etc.).
    pub load_method: u64,
}

/// Pixel coordinate to GS 12.4 fixed point with the 2048 origin:
/// `(px << 4) | (2048 << 4)` — as a signed 16-bit field this is
/// `(px - 2048) << 4`, which the XYOFFSET (2048) then cancels to
/// `px << 4` on screen (same convention as `fill_rect`).
fn coord12(px: f32) -> u64 {
    (((px * 16.0) as i32) & 0xffff) as u64 | (2048 << 4)
}

fn coordz(z: f32) -> u64 {
    ((z * 16.0) as i32 & 0xffffff) as u32 as u64
}

const fn gs_set_clamp(wms: u64, wmt: u64, minu: u64, maxu: u64, minv: u64, maxv: u64) -> u64 {
    (wms & 3) | ((wmt & 3) << 2) | ((minu & 0x3ff) << 4) | ((maxu & 0x3ff) << 14) | ((minv & 0x3ff) << 24) | ((maxv & 0x3ff) << 34)
}

/// Capacity of the static packet buffer in qwords.
pub const PACKET_QWORDS: usize = 1024;

static mut PACKET_DATA: Aligned<A16, [u64; PACKET_QWORDS]> = Aligned([0; PACKET_QWORDS]);

/// A GIF packet under construction. Storage is a single static buffer
/// (like ps2sdk's `packet_init` singleton usage): do not keep two live
/// packets; build, send (waits for DMA), reuse.
pub struct Packet {
    len: usize,
}

impl Packet {
    /// Start a fresh packet (resets the shared buffer length).
    pub fn new() -> Self {
        Self { len: 0 }
    }

    /// Number of qwords currently in the packet.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the packet is empty.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Append one register write (`data` to GIF register `reg`)
    /// as its own packed tag when the caller drives tagging
    /// (the typed setters stage their own tags; this is the
    /// escape hatch for register writes the typed surface does
    /// not cover, e.g. raw TEX0/TEXCLUT words).
    pub fn push_reg(&mut self, data: u64, reg: u64) {
        self.push(data, reg);
    }

    fn push(&mut self, data: u64, reg: u64) {
        if self.len + 1 >= PACKET_QWORDS {
            debug_assert!(false, "packet overflow: increase PACKET_QWORDS");
            return;
        }
        let base = unsafe { core::ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        unsafe {
            core::ptr::write_volatile(base.add(self.len), data);
            core::ptr::write_volatile(base.add(self.len + 1), reg);
        }
        self.len += 2;
    }

    /// Packed-mode GIF tag header followed by `n` register writes
    /// (the writes themselves are pushed separately).
    pub fn tag_packed(&mut self, nloop: u64) {
        self.push(gif_set_tag(nloop, 0, 0, 0, 0, 1), gifreg::AD);
    }

    /// Finish tag + FINISH register (`draw_finish`).
    pub fn finish(&mut self) {
        self.push(gif_set_tag(1, 1, 0, 0, 0, 1), gifreg::AD);
        self.push(1, gsreg::FINISH);
    }

    /// Drawing-environment setup for `fb` with Z-buffer disabled
    /// (`draw_setup_environment` with z->enable = 0).
    pub fn setup_environment(&mut self, fb: &Framebuffer) {
        self.tag_packed(15);
        self.push(
            gs_set_frame((fb.address >> 11) as u64, (fb.width >> 6) as u64, fb.psm as u64, 0),
            gsreg::FRAME,
        );
        self.push(gs_set_zbuf(0, 0, 1), gsreg::ZBUF);
        // PRIM_OVERRIDE_DISABLE (1): primitive attributes come from
        // the PRIM register, not PRMODE (draw_setup_environment).
        self.push(1, gsreg::PRMODECONT);
        self.push(gs_set_xyoffset(2048 << 4, 2048 << 4), gsreg::XYOFFSET);
        self.push(
            gs_set_scissor(0, fb.width as u64 - 1, 0, fb.height as u64 - 1),
            gsreg::SCISSOR,
        );
        // atest NOTEQUAL(7) keep-FB(2), dtest off, ztest on ALLPASS(1) w/ mask.
        self.push(gs_set_test(1, 7, 0, 2, 0, 0, 1, 1), gsreg::TEST);
        self.push(0, gsreg::FOGCOL);
        self.push(0, gsreg::PABE);
        // blend: color1=SRC(0) color2=DEST(1) alpha=SRC(0) color3=DEST(1) fixed 0x80
        self.push(gs_set_alpha(0, 1, 0, 1, 0x80), gsreg::ALPHA);
        self.push(0, gsreg::DTHE);
        self.push(gs_set_dimx(4, 2, 5, 3, 0, 6, 1, 7, 5, 3, 4, 2, 1, 7, 0, 6), gsreg::DIMX);
        self.push(1, gsreg::COLCLAMP);
        let fba = match fb.psm {
            Psm::Ps16 | Psm::Ps16S => 1,
            _ => 0,
        };
        self.push(fba, gsreg::FBA);
        self.push(gs_set_clamp(1, 1, 0, 0, 0, 0), gsreg::CLAMP);
        self.push(gs_set_texa(0x80, 0, 0x80), gsreg::TEXA);
    }

    /// `draw_framebuffer`: write FRAME_1 for `fb` (context 1 only).
    pub fn set_framebuffer(&mut self, fb: &Framebuffer) {
        self.tag_packed(1);
        self.push(
            gs_set_frame((fb.address >> 11) as u64, (fb.width >> 6) as u64, fb.psm as u64, 0),
            gsreg::FRAME,
        );
    }

    /// `draw_enable_tests`: alpha test NOTEQUAL/keep-FB plus
    /// z-test with `zmethod` (context 1 only).
    pub fn enable_tests(&mut self, zmethod: u64) {
        self.tag_packed(1);
        self.push(gs_set_test(1, 7, 0, 2, 0, 0, 1, zmethod), gsreg::TEST);
    }

    /// `draw_disable_tests`: same alpha test, z-test ALLPASS
    /// (context 1 only; mirrors upstream exactly).
    pub fn disable_tests(&mut self) {
        self.tag_packed(1);
        self.push(gs_set_test(1, 7, 0, 2, 0, 0, 1, 1), gsreg::TEST);
    }

    /// `draw_texture_sampling`: write TEX1_1 (context 1 only).
    /// `k` is pre-scaled (`(lod.k * 16) as i64` upstream).
    pub fn set_texture_sampling(
        &mut self,
        lcm: u64,
        mxl: u64,
        mmag: u64,
        mmin: u64,
        mtba: u64,
        l: u64,
        k: i64,
    ) {
        self.tag_packed(1);
        self.push(
            gs_set_tex1(lcm, mxl, mmag, mmin, mtba, l, k as u64),
            gsreg::TEX1,
        );
    }

    /// Set XYOFFSET_1 (drawing context 1) in pixels
    /// (`draw_primitive_xyoffset`); coordinates are stored 12.4.
    pub fn set_xyoffset1(&mut self, x_px: u32, y_px: u32) {
        self.tag_packed(1);
        self.push(gs_set_xyoffset((x_px as u64) << 4, (y_px as u64) << 4), gsreg::XYOFFSET);
    }

    /// Patch one already-emitted qword at `index` (for REGLIST
    /// giftag backpatching in `draw2d` strips/arcs).
    pub(crate) fn patch_raw(&mut self, index: usize, value: u64) {
        debug_assert!(index < self.len);
        let base = unsafe { core::ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        unsafe {
            core::ptr::write_volatile(base.add(index), value);
        }
    }

    fn ctx_reg(base: u64, context: u32) -> u64 {
        debug_assert!((1..=2).contains(&context));
        base + (context as u64).saturating_sub(1)
    }

    /// `draw_pixel_alpha_control`: PABE (per-pixel alpha MSB).
    pub fn pixel_alpha_control(&mut self, enable: u64) {
        self.tag_packed(1);
        self.push(enable & 1, gsreg::PABE);
    }

    /// `draw_alpha_blending` for drawing context `context` (1 or 2).
    pub fn alpha_blending(&mut self, context: u32, blend: &Blend) {
        self.tag_packed(1);
        self.push(
            gs_set_alpha(blend.color1, blend.color2, blend.alpha, blend.color3, blend.fixed_alpha as u64),
            Self::ctx_reg(gsreg::ALPHA, context),
        );
    }

    /// `draw_alpha_correction` for context `context` (FBA register;
    /// `alpha` 0 = RGBA32, 1 = RGBA16).
    pub fn alpha_correction(&mut self, context: u32, alpha: u64) {
        self.tag_packed(1);
        self.push(alpha & 1, Self::ctx_reg(gsreg::FBA, context));
    }

    /// `draw_framebuffer` for context `context`, with explicit mask
    /// (the framebuffer `mask` field; `set_framebuffer` is the
    /// context-1/mask-0 shortcut).
    pub fn set_framebuffer_ctx(&mut self, context: u32, fb: &Framebuffer, mask: u32) {
        self.tag_packed(1);
        self.push(
            gs_set_frame((fb.address >> 11) as u64, (fb.width >> 6) as u64, fb.psm as u64, mask as u64),
            Self::ctx_reg(gsreg::FRAME, context),
        );
    }

    /// `draw_zbuffer` for context `context`.
    pub fn set_zbuffer(&mut self, context: u32, z: &ZBuffer) {
        self.tag_packed(1);
        self.push(
            gs_set_zbuf((z.address >> 11) as u64, z.zsm, z.mask as u64),
            Self::ctx_reg(gsreg::ZBUF, context),
        );
    }

    /// `draw_texturebuffer` for context `context`: TEX0 with CLUT
    /// fields from `clut`. Mutates `clut.start` to 0 when the
    /// storage mode is MODE2, exactly as upstream.
    pub fn set_texturebuffer(&mut self, context: u32, tex: &TexBuffer, clut: &mut ClutBuffer) {
        if clut.storage_mode == 1 {
            clut.start = 0;
        }
        self.tag_packed(1);
        self.push(
            gs_set_tex0(
                (tex.address >> 6) as u64,
                (tex.width >> 6) as u64,
                tex.psm,
                tex.info.width as u64,
                tex.info.height as u64,
                tex.info.components as u64,
                tex.info.function as u64,
                (clut.address >> 6) as u64,
                clut.psm,
                clut.storage_mode,
                clut.start,
                clut.load_method,
            ),
            Self::ctx_reg(gsreg::TEX0, context),
        );
    }

    /// `draw_clutbuffer` for context `context`: TEX2 register with
    /// CLUT fields from `clut` (same MODE2 start mutation).
    pub fn set_clutbuffer(&mut self, context: u32, psm: u64, clut: &mut ClutBuffer) {
        if clut.storage_mode == 1 {
            clut.start = 0;
        }
        self.tag_packed(1);
        self.push(
            gs_set_tex2(psm, (clut.address >> 6) as u64, clut.psm, clut.storage_mode, clut.start, clut.load_method),
            Self::ctx_reg(gsreg::TEX2, context),
        );
    }

    /// `draw_clut_offset`: TEXCLUT register.
    pub fn clut_offset(&mut self, cbw: u64, u: u64, v: u64) {
        self.tag_packed(1);
        self.push(gs_set_texclut(cbw, u, v), gsreg::TEXCLUT);
    }

    /// `draw_dithering`: DTHE register.
    pub fn set_dithering(&mut self, enable: u64) {
        self.tag_packed(1);
        self.push(enable & 1, gsreg::DTHE);
    }

    /// `draw_dither_matrix`: DIMX register from 16 dither values
    /// (upstream `char dm[16]`, each masked to 2 bits).
    pub fn dither_matrix(&mut self, dm: &[u8; 16]) {
        self.tag_packed(1);
        self.push(
            gs_set_dimx(
                dm[0] as u64, dm[1] as u64, dm[2] as u64, dm[3] as u64,
                dm[4] as u64, dm[5] as u64, dm[6] as u64, dm[7] as u64,
                dm[8] as u64, dm[9] as u64, dm[10] as u64, dm[11] as u64,
                dm[12] as u64, dm[13] as u64, dm[14] as u64, dm[15] as u64,
            ),
            gsreg::DIMX,
        );
    }

    /// `draw_fog_color`: FOGCOL register.
    pub fn fog_color(&mut self, r: u8, g: u8, b: u8) {
        self.tag_packed(1);
        self.push(gs_set_fogcol(r as u64, g as u64, b as u64), gsreg::FOGCOL);
    }

    /// `draw_scan_masking`: SCANMSK register.
    pub fn scan_masking(&mut self, mask: u64) {
        self.tag_packed(1);
        self.push(mask & 3, gsreg::SCANMSK);
    }

    /// `draw_color_clamping`: COLCLAMP register.
    pub fn color_clamping(&mut self, enable: u64) {
        self.tag_packed(1);
        self.push(enable & 1, gsreg::COLCLAMP);
    }

    /// `draw_primitive_override`: PRMODECONT register (1 =
    /// PRMODE values apply, 0 = PRIM register values apply).
    pub fn primitive_override(&mut self, mode: u64) {
        self.tag_packed(1);
        self.push(mode & 1, gsreg::PRMODECONT);
    }

    /// `draw_primitive_override_setting`: PRMODE register from
    /// `prim`; `context` is the CTXT field (1 or 2), as upstream.
    pub fn primitive_override_setting(&mut self, context: u32, prim: &Prim) {
        self.tag_packed(1);
        self.push(
            gs_set_prmode(
                prim.shading as u64,
                prim.mapping as u64,
                prim.fogging as u64,
                prim.blending as u64,
                prim.antialiasing as u64,
                prim.mapping_type as u64,
                context as u64,
                prim.colorfix as u64,
            ),
            gsreg::PRMODE,
        );
    }

    /// `draw_primitive_xyoffset` for context `context`: XYOFFSET
    /// from float pixel coordinates (stored 12.4).
    pub fn primitive_xyoffset(&mut self, context: u32, x: f32, y: f32) {
        self.tag_packed(1);
        self.push(
            gs_set_xyoffset(((x * 16.0) as i32) as u64, ((y * 16.0) as i32) as u64),
            Self::ctx_reg(gsreg::XYOFFSET, context),
        );
    }

    /// `draw_mipmap1` for context `context` (levels 1-3 fields).
    pub fn set_mipmap1(&mut self, context: u32, m: &Mipmap) {
        self.tag_packed(1);
        self.push(
            gs_set_miptbp(
                m.address1 as u64,
                m.width1 as u64,
                m.address2 as u64,
                m.width2 as u64,
                m.address3 as u64,
                m.width3 as u64,
            ),
            Self::ctx_reg(gsreg::MIPTBP1, context),
        );
    }

    /// `draw_mipmap2` for context `context` (same struct fields,
    /// levels 4-6, upstream quirk preserved).
    pub fn set_mipmap2(&mut self, context: u32, m: &Mipmap) {
        self.tag_packed(1);
        self.push(
            gs_set_miptbp(
                m.address1 as u64,
                m.width1 as u64,
                m.address2 as u64,
                m.width2 as u64,
                m.address3 as u64,
                m.width3 as u64,
            ),
            Self::ctx_reg(gsreg::MIPTBP2, context),
        );
    }

    /// `draw_scissor_area` for context `context`.
    pub fn scissor_area(&mut self, context: u32, x0: u64, x1: u64, y0: u64, y1: u64) {
        self.tag_packed(1);
        self.push(gs_set_scissor(x0, x1, y0, y1), Self::ctx_reg(gsreg::SCISSOR, context));
    }

    /// `draw_pixel_test` for context `context`.
    pub fn pixel_test(&mut self, context: u32, atest: &Atest, dtest: &Dtest, ztest: &Ztest) {
        self.tag_packed(1);
        self.push(
            gs_set_test(
                atest.enable,
                atest.method,
                atest.compval,
                atest.keep,
                dtest.enable,
                dtest.pass,
                ztest.enable,
                ztest.method,
            ),
            Self::ctx_reg(gsreg::TEST, context),
        );
    }

    /// `draw_texture_wrapping` for context `context` (CLAMP).
    pub fn texture_wrapping(&mut self, context: u32, wrap: &TexWrap) {
        self.tag_packed(1);
        self.push(
            gs_set_clamp(wrap.horizontal, wrap.vertical, wrap.minu, wrap.maxu, wrap.minv, wrap.maxv),
            Self::ctx_reg(gsreg::CLAMP, context),
        );
    }

    /// `draw_texture_expand_alpha`: TEXA register.
    pub fn texture_expand_alpha(&mut self, zero_value: u8, expand: u64, one_value: u8) {
        self.tag_packed(1);
        self.push(gs_set_texa(zero_value as u64, expand, one_value as u64), gsreg::TEXA);
    }

    /// Fill a rectangle with a sprite primitive (sample-style coords:
    /// pixel coords pre-offset by the 2048px GS origin).
    pub fn fill_rect(&mut self, x: u32, y: u32, w: u32, h: u32, r: u8, g: u8, b: u8) {
        self.push(gif_set_tag(4, 1, 0, 0, 0, 1), gifreg::AD);
        self.push(gif_set_prim(6, 0, 0, 0, 0, 0, 0, 0, 0), gifreg::PRIM);
        self.push(gif_set_rgbaq(r as u64, g as u64, b as u64, 0x80, 0x3f80_0000), gifreg::RGBAQ);
        let ox: u64 = 2048 << 4;
        let oy: u64 = 2048 << 4;
        self.push(gif_set_xyz((x as u64) << 4 | ox, (y as u64) << 4 | oy, 0), gifreg::XYZ2);
        self.push(
            gif_set_xyz(((x + w) as u64) << 4 | ox, ((y + h) as u64) << 4 | oy, 0),
            gifreg::XYZ2,
        );
    }

    /// Open an IMAGE-mode GIF tag for `nloop` following raw qwords
    /// (texture/CLUT data; see `GifSender::send_texture_psm32`).
    pub fn tag_image(&mut self, nloop: u64) {
        self.push(gif_set_tag(nloop, 0, 0, 0, 2, 1), 0);
    }

    /// Append one raw qword (image data; no register word follows).
    pub fn push_raw(&mut self, data: u64) {
        if self.len >= PACKET_QWORDS {
            debug_assert!(false, "packet overflow: increase PACKET_QWORDS");
            return;
        }
        let base = unsafe { core::ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        unsafe {
            core::ptr::write_volatile(base.add(self.len), data);
        }
        self.len += 1;
    }

    /// Write the TEX0_1 register for a direct-color texture upload
    /// target (no CLUT): `vram_addr` is a VRAM word address
    /// (TBP0 is `vram_addr >> 6`), `width` in pixels.
    pub fn set_texture_psm32(&mut self, vram_addr: u32, width: u32, height: u32) {
        self.push(gif_set_tag(1, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(
            gs_set_tex0(
                (vram_addr >> 6) as u64,
                (width >> 6) as u64,
                Psm::Ps32 as u64,
                log2_pow2(width),
                log2_pow2(height),
                1,
                0,
                0,
                0,
                0,
                0,
                0,
            ),
            gsreg::TEX0,
        );
    }

    /// `draw_prim_start`: packed PRIM + initial RGBAQ, followed by
    /// a placeholder REGLIST giftag. Returns the placeholder
    /// index for [`Packet::prim_end`]; the caller fills raw
    /// vertex qwords with `push_raw` between the two calls
    /// (upstream's cursor protocol, idx instead of `qword_t *`).
    pub fn prim_start(&mut self, context: u32, prim: &Prim, color_rgbaq: u64) -> usize {
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(
            gif_set_prim(
                prim.typ as u64,
                prim.shading as u64,
                prim.mapping as u64,
                prim.fogging as u64,
                prim.blending as u64,
                prim.antialiasing as u64,
                prim.mapping_type as u64,
                context as u64,
                prim.colorfix as u64,
            ),
            gifreg::PRIM,
        );
        self.push(color_rgbaq, gifreg::RGBAQ);
        let idx = self.len;
        self.push_raw(0);
        self.push_raw(0);
        idx
    }

    /// `draw_prim_end`: backpatch the REGLIST giftag at `start`
    /// (from [`Packet::prim_start`]): loops = vertex qwords /
    /// `nreg` (upstream `(vertex_qwords * 2) / nreg` in 128-bit
    /// units, identical in 64-bit qword counting).
    pub fn prim_end(&mut self, start: usize, nreg: u64, reglist: u64) {
        debug_assert!(nreg > 0);
        debug_assert!(start + 1 < self.len || start + 1 == self.len);
        let data_qwords = self.len.saturating_sub(start + 2) as u64;
        let loops = if nreg == 0 { 0 } else { data_qwords / nreg };
        self.patch_raw(start, gif_set_tag(loops, 1, 0, 0, 1, nreg));
        self.patch_raw(start + 1, reglist);
    }

    /// Emit one vertex in reglist order: RGBAQ, ST (when textured),
    /// XYZ2 (DRAW_STQ_REGLIST, as in ps2sdk draw3d).
    fn push_vertex(&mut self, v: &Vertex, textured: bool) {
        self.push_raw(gif_set_rgbaq(
            v.rgba[0] as u64,
            v.rgba[1] as u64,
            v.rgba[2] as u64,
            v.rgba[3] as u64,
            v.q.to_bits() as u64,
        ));
        if textured {
            self.push_raw((v.s.to_bits() as u64) | ((v.t.to_bits() as u64) << 32));
        }
        self.push_raw(gif_set_xyz(coord12(v.x), coord12(v.y), coordz(v.z)));
    }

    /// draw_prim_start equivalent: PACKED+AD packet setting PRIM and
    /// the first vertex color, followed by the REGLIST tag for the
    /// vertex stream (`first` supplies the initial RGBAQ).
    fn prim_header(&mut self, prim: u64, textured: bool, vert_count: usize, first: &Vertex) {
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        // IIP=1 (Gouraud), TME=textured, FGE=0, ABE=0, AA1=0, FST=0,
        // CTXT=0, FIX=0.
        self.push(
            gif_set_prim(prim, 1, textured as u64, 0, 0, 0, 0, 0, 0),
            gifreg::PRIM,
        );
        self.push(
            gif_set_rgbaq(
                first.rgba[0] as u64,
                first.rgba[1] as u64,
                first.rgba[2] as u64,
                first.rgba[3] as u64,
                first.q.to_bits() as u64,
            ),
            gifreg::RGBAQ,
        );
        // REGLIST tag for the vertex stream.
        let per: u64 = if textured { 3 } else { 2 };
        let nreg = per * vert_count as u64;
        let mut reglist: u64 = 0;
        let mut shift = 0;
        for _ in 0..vert_count {
            reglist |= gifreg::RGBAQ << shift;
            shift += 4;
            if textured {
                reglist |= gifreg::ST << shift;
                shift += 4;
            }
            reglist |= gifreg::XYZ2 << shift;
            shift += 4;
        }
        self.push(gif_set_tag(1, 1, 0, 0, 1, nreg), reglist);
    }

    /// Draw a line from `a` to `b` (textured when `textured`).
    pub fn prim_line(&mut self, a: &Vertex, b: &Vertex, textured: bool) {
        self.prim_header(primtype::LINE, textured, 2, a);
        self.push_vertex(a, textured);
        self.push_vertex(b, textured);
    }

    /// Draw a triangle (textured when `textured`).
    pub fn prim_triangle(&mut self, verts: [Vertex; 3], textured: bool) {
        self.prim_header(primtype::TRIANGLE, textured, 3, &verts[0]);
        for v in &verts {
            self.push_vertex(v, textured);
        }
    }

    /// Draw a triangle strip (at least 3 vertices).
    pub fn prim_triangle_strip(&mut self, verts: &[Vertex], textured: bool) {
        if verts.len() < 3 {
            return;
        }
        self.prim_header(primtype::TRISTRIP, textured, verts.len(), &verts[0]);
        for v in verts {
            self.push_vertex(v, textured);
        }
    }

    /// `draw_setup_environment` with a real Z-buffer (`z->enable`):
    /// like [`Packet::setup_environment`] but ZBUF points at
    /// `zbuf_addr` (VRAM word address) with pixel-storage mode `zsm`
    /// (`GS_ZBUF_*`) and mask 0, and TEST uses z-test method
    /// `zmethod` (`ZTEST_METHOD_*`).
    pub fn setup_environment_z(&mut self, fb: &Framebuffer, zbuf_addr: u32, zsm: u64, zmethod: u64) {
        self.tag_packed(15);
        self.push(
            gs_set_frame((fb.address >> 11) as u64, (fb.width >> 6) as u64, fb.psm as u64, 0),
            gsreg::FRAME,
        );
        self.push(gs_set_zbuf((zbuf_addr >> 11) as u64, zsm, 0), gsreg::ZBUF);
        self.push(1, gsreg::PRMODECONT);
        self.push(gs_set_xyoffset(2048 << 4, 2048 << 4), gsreg::XYOFFSET);
        self.push(
            gs_set_scissor(0, fb.width as u64 - 1, 0, fb.height as u64 - 1),
            gsreg::SCISSOR,
        );
        self.push(gs_set_test(1, 7, 0, 2, 0, 0, 1, zmethod), gsreg::TEST);
        self.push(0, gsreg::FOGCOL);
        self.push(0, gsreg::PABE);
        self.push(gs_set_alpha(0, 1, 0, 1, 0x80), gsreg::ALPHA);
        self.push(0, gsreg::DTHE);
        self.push(gs_set_dimx(4, 2, 5, 3, 0, 6, 1, 7, 5, 3, 4, 2, 1, 7, 0, 6), gsreg::DIMX);
        self.push(1, gsreg::COLCLAMP);
        let fba = match fb.psm {
            Psm::Ps16 | Psm::Ps16S => 1,
            _ => 0,
        };
        self.push(fba, gsreg::FBA);
        self.push(gs_set_clamp(1, 1, 0, 0, 0, 0), gsreg::CLAMP);
        self.push(gs_set_texa(0x80, 0, 0x80), gsreg::TEXA);
    }

    /// Fill the whole `w`x`h` area at the current XYOFFSET origin
    /// with a sprite primitive in relative coordinates
    /// (`draw_clear` with x=y=0): PRMODECONT(enable) +
    /// PRMODE(...,context=1,colorfix=1), then
    /// [`crate::draw2d::rect_filled_strips`] with a sprite from
    /// (0,0) to (w-0.9375, h-0.9375) (12.4 coords 0..w<<4-15,
    /// 0..h<<4-15), then PRMODECONT(disable).
    pub fn clear_rect(&mut self, w: u32, h: u32, r: u8, g: u8, b: u8) {
        use crate::draw2d::{rect_filled_strips, DrawColor, DrawVertex, Rect};
        let rect = Rect {
            v0: DrawVertex { x: 0.0, y: 0.0, z: 0 },
            v1: DrawVertex {
                x: w as f32 - 0.9375,
                y: h as f32 - 0.9375,
                z: 0,
            },
            color: DrawColor::opaque(r, g, b),
        };
        // PRIM_OVERRIDE_ENABLE (0) = PRMODE values apply.
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(0, gsreg::PRMODECONT);
        self.push(gs_set_prmode(0, 0, 0, 0, 0, 0, 1, 1), gsreg::PRMODE);
        rect_filled_strips(self, 1, &rect);
        // PRIM_OVERRIDE_DISABLE (1) = restore PRIM-register attributes.
        self.push(gif_set_tag(1, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(1, gsreg::PRMODECONT);
    }

    /// Emit a Gouraud-shaded triangle stream in the
    /// `draw_prim_start`/`draw_prim_end` (DRAW_RGBAQ_REGLIST)
    /// format: packed PRIM (AA1 on, untextured) + initial RGBAQ
    /// `color`, then a REGLIST tag (RGBAQ, XYZ2) with one vertex
    /// per loop from pre-converted qwords (`convert_rgbq` /
    /// `convert_xyz` outputs). `rgbaqs` and `xyzs` must have the
    /// same length.
    pub fn prim_triangles_rgbxyz(&mut self, color: u64, rgbaqs: &[u64], xyzs: &[u64]) {
        // TRIANGLE=3, IIP=1, TME=0, FGE=0, ABE=0, AA1=1, FST=0,
        // CTXT=0, FIX=0 (cube.c prim setup).
        self.prim_triangles_rgbxyz_prim(
            gif_set_prim(3, 1, 0, 0, 0, 1, 0, 0, 0),
            color,
            rgbaqs,
            xyzs,
        );
    }

    /// Point-list primitive (`draw_prim_start` POINT +
    /// `draw_prim_end` XYZ REGLIST, as in ps2sdk fontx): one
    /// REGLIST loop per pre-encoded XYZ qword (`gif_set_xyz`
    /// output), all sharing the PRIM color.
    pub fn prim_points(&mut self, prim: u64, color: u64, xyzs: &[u64]) {
        if xyzs.is_empty() {
            return;
        }
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(prim, gifreg::PRIM);
        self.push(color, gifreg::RGBAQ);
        // REGLIST tag: loops = point count, EOP=1, nreg=1, XYZ2(5).
        self.push(gif_set_tag(xyzs.len() as u64, 1, 0, 0, 1, 1), gifreg::XYZ2);
        for &xyz in xyzs {
            self.push_raw(xyz);
        }
    }

    /// Fixed-UV sprite list (FontStudio `draw_fontstudio_char`):
    /// per-vertex (ST 12.4, XYZ2) qword pairs under one REGLIST
    /// tag. `sts`/`xyzs` must have the same length (2 per sprite).
    pub fn prim_sprites_uv12(&mut self, prim: u64, color: u64, sts: &[u64], xyzs: &[u64]) {
        debug_assert_eq!(sts.len(), xyzs.len());
        if sts.is_empty() {
            return;
        }
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(prim, gifreg::PRIM);
        self.push(color, gifreg::RGBAQ);
        // REGLIST tag: loops = vertex count, EOP=1, nreg=2, ST(2), XYZ2(5) -> 0x52.
        self.push(gif_set_tag(sts.len() as u64, 1, 0, 0, 1, 2), 0x52);
        for i in 0..sts.len() {
            self.push_raw(sts[i]);
            self.push_raw(xyzs[i]);
        }
    }

    /// [`Packet::prim_triangles_rgbxyz`] with a caller-computed
    /// PRIM word (e.g. teapot.c's blended, non-antialiased
    /// triangle prim: `gif_set_prim(3, 1, 0, 0, 1, 0, 0, 0, 0)`).
    pub fn prim_triangles_rgbxyz_prim(
        &mut self,
        prim: u64,
        color: u64,
        rgbaqs: &[u64],
        xyzs: &[u64],
    ) {
        debug_assert_eq!(rgbaqs.len(), xyzs.len());
        self.push(gif_set_tag(2, 0, 0, 0, 0, 1), gifreg::AD);
        self.push(prim, gifreg::PRIM);
        self.push(color, gifreg::RGBAQ);
        // REGLIST tag: loops = vertex count, EOP=1, nreg=2,
        // registers RGBAQ(1), XYZ2(5) -> 0x51.
        self.push(gif_set_tag(rgbaqs.len() as u64, 1, 0, 0, 1, 2), 0x51);
        for i in 0..rgbaqs.len() {
            self.push_raw(rgbaqs[i]);
            self.push_raw(xyzs[i]);
        }
    }

    /// The built qwords (for copying into chain images).
    pub fn as_slice(&self) -> &[u64] {
        let base = unsafe { ptr::addr_of!(PACKET_DATA) as *const u64 };
        unsafe { core::slice::from_raw_parts(base, self.len) }
    }

    fn as_aligned(&self) -> &'static mut Aligned<A16, [u64]> {
        let base = unsafe { ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        let slice = core::ptr::slice_from_raw_parts_mut(base, self.len);
        // SAFETY: PACKET_DATA is 16-aligned; slice lies within it; the
        // caller (GifSender::send) waits for DMA completion before reuse.
        unsafe { &mut *(slice as *mut Aligned<A16, [u64]>) }
    }
}

/// Owner of the GIF and VIF1 DMA channels; sends packets and
/// waits for completion. (One `Channels::take()` per program, so
/// VU1 traffic shares this sender.)
pub struct GifSender {
    gif: Option<Gif>,
    vif1: Option<Vif1>,
}

impl GifSender {
    /// Take the DMA channels (once) and keep the GIF and VIF1 channels.
    pub fn new() -> Option<Self> {
        let channels = prussia_dma::Channels::take()?;
        let (_, vif1, gif, _, _, _, _, _, _, _) = channels.split();
        Some(Self {
            gif: Some(gif),
            vif1: Some(vif1),
        })
    }

    /// Send a packet over GIF DMA and wait until the transfer completes
    /// (the packet buffer must not be touched before this returns, and
    /// the momentum of `Transfer` ownership enforces it).
    pub fn send(&mut self, packet: &mut Packet) {
        let gif = self.gif.take().expect("GIF channel present");
        let tx = Transfer::from_mem(gif, packet.as_aligned());
        let (gif, _) = tx.wait();
        self.gif = Some(gif);
    }

    /// Like [`Self::send`] but bounds the DMA wait: returns `false` if the
    /// transfer does not complete within `timeout_ticks` (COP0 count
    /// units, see [`prussia_kernel::timers::cpu_ticks`]).
    ///
    /// Meant for hardware diagnostics: a stalled GIF (wrong path state,
    /// stuck GS) would otherwise hang forever with no output. On timeout
    /// the channel is abandoned - the transfer may still be in flight, so
    /// the DMAC registers must not be reprogrammed - and every later call
    /// returns `false` immediately.
    pub fn try_send(&mut self, packet: &mut Packet, timeout_ticks: u32) -> bool {
        let Some(gif) = self.gif.take() else {
            return false;
        };
        let tx = Transfer::from_mem(gif, packet.as_aligned());
        let start = prussia_kernel::timers::cpu_ticks();
        while !tx.is_done() {
            if prussia_kernel::timers::cpu_ticks().wrapping_sub(start) > timeout_ticks {
                core::mem::forget(tx);
                return false;
            }
        }
        let (gif, _) = tx.wait();
        self.gif = Some(gif);
        true
    }

    /// Send a chain-mode image over VIF1 (packet2-style, TTE=1:
    /// required for VIF1 REF/CNT payload marking to work; see
    /// `crate::vu::VuPacket`) and wait for completion (the packet
    /// buffer must not be touched before this returns).
    pub fn send_vif1_chain(&mut self, image: prussia_dma::ChainImage) {
        let vif1 = self.vif1.take().expect("VIF1 channel present");
        let tx = Transfer::<prussia_dma::Vif1, u64>::chain_from_mem_tte(vif1, image, true);
        let (vif1, _) = tx.wait();
        self.vif1 = Some(vif1);
    }

    /// Send a normal-mode VIF1 packet and wait for completion.
    pub fn send_vif1(&mut self, data: &'static mut Aligned<A16, [u64]>) {
        let vif1 = self.vif1.take().expect("VIF1 channel present");
        let tx = Transfer::from_mem(vif1, data);
        let (vif1, _) = tx.wait();
        self.vif1 = Some(vif1);
    }

    /// Upload a PSM32 texture (`width`x`height` row-major `u32`
    /// pixels) to VRAM at `vram_addr` with row stride `fb_width`
    /// pixels, via BITBLTBUF/TRXPOS/TRXREG/TRXDIR + IMAGE packets
    /// (`draw_texture_transfer` equivalent, chunked to the packet
    /// buffer size), then a TEXFLUSH.
    pub fn send_texture_psm32(
        &mut self,
        pixels: &'static [u32],
        width: u32,
        height: u32,
        vram_addr: u32,
        fb_width: u32,
    ) {
        debug_assert_eq!(pixels.len() as u64, width as u64 * height as u64);
        let mut header = Packet::new();
        header.push(gif_set_tag(4, 1, 0, 0, 0, 1), gifreg::AD);
        header.push(
            gs_set_bitbltbuf(0, 0, 0, (vram_addr >> 6) as u64, (fb_width >> 6) as u64, Psm::Ps32 as u64),
            gsreg::BITBLTBUF,
        );
        header.push(gs_set_trxpos(0, 0, 0, 0), gsreg::TRXPOS);
        header.push(gs_set_trxreg(width as u64, height as u64), gsreg::TRXREG);
        header.push(0, gsreg::TRXDIR);
        self.send(&mut header);

        // Image data, libgs style: a one-qword IMAGE tag packet,
        // then raw pixel qwords in packet-sized chunks.
        const CHUNK_PIXELS: usize = PACKET_QWORDS * 2;
        for chunk in pixels.chunks(CHUNK_PIXELS) {
            let mut tag = Packet::new();
            // NLOOP counts 128-bit quadwords (4 PSM32 pixels each),
            // matching the DMACREF count in libgs draw_texture_transfer.
            tag.push_raw(gif_set_tag((chunk.len() / 4) as u64, 1, 0, 0, 2, 0));
            tag.push_raw(0);
            self.send(&mut tag);
            let mut pkt = Packet::new();
            for pair in chunk.chunks(2) {
                let lo = pair[0] as u64;
                let hi = if pair.len() > 1 { pair[1] as u64 } else { 0 };
                pkt.push_raw(lo | (hi << 32));
            }
            self.send(&mut pkt);
        }

        let mut flush = Packet::new();
        flush.tag_packed(1);
        flush.push(0, gsreg::TEXFLUSH);
        flush.finish();
        self.send(&mut flush);
    }

    /// Upload raw image bytes (`width`x`height`, pixel storage
    /// `psm`) to VRAM at `vram_addr` with row stride `fb_width`
    /// pixels (`draw_texture_transfer` equivalent for arbitrary
    /// PSMs; `data` is the packed pixel stream, length a whole
    /// number of 16-byte quadwords). Chunked like
    /// [`Self::send_texture_psm32`], without the trailing flush
    /// (callers add one via `send_texture_flush` when needed —
    /// texture and CLUT uploads in sequence flush together,
    /// upstream `draw_texture_flush` style).
    pub fn send_image(
        &mut self,
        data: &[u8],
        width: u32,
        height: u32,
        psm: Psm,
        vram_addr: u32,
        fb_width: u32,
    ) {
        debug_assert_eq!(data.len() % 16, 0);
        let mut header = Packet::new();
        header.push(gif_set_tag(4, 1, 0, 0, 0, 1), gifreg::AD);
        header.push(
            gs_set_bitbltbuf(0, 0, 0, (vram_addr >> 6) as u64, (fb_width >> 6) as u64, psm as u64),
            gsreg::BITBLTBUF,
        );
        header.push(gs_set_trxpos(0, 0, 0, 0), gsreg::TRXPOS);
        header.push(gs_set_trxreg(width as u64, height as u64), gsreg::TRXREG);
        header.push(0, gsreg::TRXDIR);
        self.send(&mut header);

        const CHUNK_QWORDS: usize = PACKET_QWORDS / 2;
        for chunk in data.chunks(CHUNK_QWORDS * 16) {
            let mut tag = Packet::new();
            tag.push_raw(gif_set_tag((chunk.len() / 16) as u64, 1, 0, 0, 2, 0));
            tag.push_raw(0);
            self.send(&mut tag);
            let mut pkt = Packet::new();
            for q in chunk.chunks_exact(8) {
                let mut v: u64 = 0;
                for (i, &b) in q.iter().enumerate() {
                    v |= (b as u64) << (8 * i);
                }
                pkt.push_raw(v);
            }
            self.send(&mut pkt);
        }
    }

    /// `draw_texture_flush`: TEXFLUSH + FINISH packet.
    pub fn send_texture_flush(&mut self) {
        let mut flush = Packet::new();
        flush.tag_packed(1);
        flush.push(0, gsreg::TEXFLUSH);
        flush.finish();
        self.send(&mut flush);
    }

    /// Upload a 256-entry PSM32 CLUT to VRAM at `clut_byte_addr`
    /// (image transfer after a TEXCLUT register write).
    pub fn send_clut_psm32(&mut self, pixels: &'static [u32], clut_byte_addr: u32) {
        debug_assert_eq!(pixels.len(), 256);
        let mut header = Packet::new();
        header.tag_packed(5);
        header.push(
            gs_set_bitbltbuf(0, 0, 0, (clut_byte_addr >> 6) as u64, 1, Psm::Ps32 as u64),
            gsreg::BITBLTBUF,
        );
        header.push(gs_set_trxpos(0, 0, 0, 0), gsreg::TRXPOS);
        header.push(gs_set_trxreg(16, 16), gsreg::TRXREG);
        header.push(0, gsreg::TRXDIR);
        header.push(gs_set_texclut(4, 0, 0), gsreg::TEXCLUT);
        self.send(&mut header);

        let mut tag = Packet::new();
        // 256 pixels = 64 quadwords.
        tag.push_raw(gif_set_tag(64, 1, 0, 0, 2, 0));
        tag.push_raw(0);
        self.send(&mut tag);
        let mut pkt = Packet::new();
        for pair in pixels.chunks(2) {
            pkt.push_raw(pair[0] as u64 | ((pair[1] as u64) << 32));
        }
        self.send(&mut pkt);

        let mut flush = Packet::new();
        flush.tag_packed(1);
        flush.push(0, gsreg::TEXFLUSH);
        flush.finish();
        self.send(&mut flush);
    }

    /// Send a chain-mode DMA image (`prussia_dma::ChainImage`) and wait.
    pub fn send_chain(&mut self, image: prussia_dma::ChainImage) {
        let gif = self.gif.take().expect("GIF channel present");
        let tx = Transfer::<Gif, u64>::chain_from_mem(gif, image);
        let (gif, _) = tx.wait();
        self.gif = Some(gif);
    }
}
