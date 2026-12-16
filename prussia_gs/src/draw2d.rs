//! 2D shape helpers (`draw2d.c` transliteration).
//!
//! Upstream functions take a raw `qword_t *` packet cursor and a
//! drawing context; here they take `&mut Packet` instead (the
//! Rust-idiomatic packet surface of this crate) and emit the exact
//! same GIF REGLIST streams: same tags, register lists, prim
//! words, offsets (`OFFSET`/`START_OFFSET`/`END_OFFSET`), strip
//! arithmetic (496/16 units, `+1.5f` texel shift) and the
//! arc odd-count vertex duplication. Upstream quirks preserved
//! verbatim:
//! - `line` uses `v0.z` for both endpoints.
//! - `round_rect_*` are documented upstream as "buggy with
//!   partial coordinates"; the corner geometry is transliterated
//!   as-is (corner radius fixed at 15px).
//! - The blending enable is a file-local static (upstream
//!   `static char blending`), set via [`enable_blending`] /
//!   [`disable_blending`] and stamped into every PRIM word.
//!
//! Deviation: `cosf`/`sinf` (libm) are replaced by
//! `prussia_math3d::{sin,cos}` (Taylor polynomial, no libm on this
//! target); arc vertices can differ by <1px from upstream at
//! large radii. Angle conversion constant 0.017453293f and the
//! 1-degree stepping are unchanged.

use crate::packet::{gif_set_prim, gif_set_tag, gif_set_uv, gif_set_xyz, gifreg, primtype, Packet};

// Normal offset
const OFFSET: f32 = 2048.0;
// Leftmost/Topmost offset (2048.0f - 0.4375f + 1)
const START_OFFSET: f32 = 2047.5625;
// Bottommost/Rightmost offset (2048.0f + 0.5625f + 1)
const END_OFFSET: f32 = 2048.5625;

/// `vertex_t` (`draw_types.h`): float position, raw Z.
#[derive(Clone, Copy, Debug, Default)]
pub struct DrawVertex {
    /// X in pixels.
    pub x: f32,
    /// Y in pixels.
    pub y: f32,
    /// Z (12.4-style raw value passed through, as upstream).
    pub z: u32,
}

/// `color_t` (`draw_types.h`): RGBA bytes + float q packed as RGBAQ.
#[derive(Clone, Copy, Debug, Default)]
pub struct DrawColor {
    /// Red byte.
    pub r: u8,
    /// Green byte.
    pub g: u8,
    /// Blue byte.
    pub b: u8,
    /// Alpha byte.
    pub a: u8,
    /// Perspective q (1.0 for affine).
    pub q: f32,
}

impl DrawColor {
    /// Opaque colour shorthand (q = 1.0).
    pub const fn opaque(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b, a: 0x80, q: 1.0 }
    }

    /// Packed RGBAQ qword.
    pub fn rgbaq(&self) -> u64 {
        crate::packet::gif_set_rgbaq(
            self.r as u64,
            self.g as u64,
            self.b as u64,
            self.a as u64,
            self.q.to_bits() as u64,
        )
    }
}

/// `texel_t` (`draw_types.h`): float UV (GIF_SET_UV fixed point
/// after `ftoi4`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Texel {
    /// U coordinate.
    pub u: f32,
    /// V coordinate.
    pub v: f32,
}

/// `point_t`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Point {
    /// Vertex.
    pub v0: DrawVertex,
    /// Colour.
    pub color: DrawColor,
}

/// `line_t`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Line {
    /// Start vertex.
    pub v0: DrawVertex,
    /// End vertex.
    pub v1: DrawVertex,
    /// Colour.
    pub color: DrawColor,
}

/// `triangle_t`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Triangle {
    /// Vertex 0.
    pub v0: DrawVertex,
    /// Vertex 1.
    pub v1: DrawVertex,
    /// Vertex 2.
    pub v2: DrawVertex,
    /// Colour.
    pub color: DrawColor,
}

/// `rect_t`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Rect {
    /// Corner 0 (top-left convention upstream).
    pub v0: DrawVertex,
    /// Corner 1 (bottom-right convention upstream).
    pub v1: DrawVertex,
    /// Colour.
    pub color: DrawColor,
}

/// `texrect_t`.
#[derive(Clone, Copy, Debug, Default)]
pub struct TexRect {
    /// Corner 0.
    pub v0: DrawVertex,
    /// Texel at corner 0.
    pub t0: Texel,
    /// Corner 1.
    pub v1: DrawVertex,
    /// Texel at corner 1.
    pub t1: Texel,
    /// Colour.
    pub color: DrawColor,
}

static mut BLENDING: u64 = 0;

/// `draw_enable_blending`: stamp ABE=1 into subsequent PRIM words.
pub fn enable_blending() {
    unsafe { *core::ptr::addr_of_mut!(BLENDING) = 1 };
}

/// `draw_disable_blending`: stamp ABE=0 into subsequent PRIM words.
pub fn disable_blending() {
    unsafe { *core::ptr::addr_of_mut!(BLENDING) = 0 };
}

fn blending() -> u64 {
    unsafe { *core::ptr::addr_of!(BLENDING) }
}

/// `ftoi4(F)` = `(int)(F * 16.0f)` (`draw_types.h`).
fn ftoi4(f: f32) -> i32 {
    (f * 16.0) as i32
}

fn xyz(x: i32, y: i32, z: u32) -> u64 {
    gif_set_xyz(x as u64, y as u64, z as u64)
}

/// REGLIST tag + register-list qword pair (`PACK_GIFTAG`).
fn reglist_tag(p: &mut Packet, nloop: u64, nreg: u64, reglist: u64) {
    p.push_raw(gif_set_tag(nloop, 0, 0, 0, 1, nreg));
    p.push_raw(reglist);
}

/// `draw_point`: single point (PRIM, RGBAQ, XYZ2, NOP).
pub fn point(p: &mut Packet, context: u32, pt: &Point) {
    let reglist = gifreg::PRIM | (gifreg::RGBAQ << 4) | (gifreg::XYZ2 << 8) | (gifreg::NOP << 12);
    reglist_tag(p, 1, 4, reglist);
    p.push_raw(gif_set_prim(primtype::POINT, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(pt.color.rgbaq());
    p.push_raw(xyz(ftoi4(pt.v0.x + OFFSET), ftoi4(pt.v0.y + OFFSET), pt.v0.z));
    p.push_raw(0);
}

/// `draw_line`: single line. Upstream uses `v0.z` for both ends.
pub fn line(p: &mut Packet, context: u32, l: &Line) {
    let reglist = gifreg::PRIM | (gifreg::RGBAQ << 4) | (gifreg::XYZ2 << 8) | (gifreg::XYZ2 << 12);
    reglist_tag(p, 1, 4, reglist);
    p.push_raw(gif_set_prim(primtype::LINE, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(l.color.rgbaq());
    p.push_raw(xyz(ftoi4(l.v0.x + START_OFFSET), ftoi4(l.v0.y + START_OFFSET), l.v0.z));
    p.push_raw(xyz(ftoi4(l.v1.x + END_OFFSET), ftoi4(l.v1.y + END_OFFSET), l.v0.z));
}

/// `draw_triangle_outline`: line strip closing back to v0.
pub fn triangle_outline(p: &mut Packet, context: u32, t: &Triangle) {
    let xi0 = ftoi4(t.v0.x + OFFSET);
    let yi0 = ftoi4(t.v0.y + OFFSET);
    let reglist = gifreg::PRIM
        | (gifreg::RGBAQ << 4)
        | (gifreg::XYZ2 << 8)
        | (gifreg::XYZ2 << 12)
        | (gifreg::XYZ2 << 16)
        | (gifreg::XYZ2 << 20);
    reglist_tag(p, 1, 6, reglist);
    p.push_raw(gif_set_prim(primtype::LINESTRIP, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(t.color.rgbaq());
    p.push_raw(xyz(xi0, yi0, t.v0.z));
    p.push_raw(xyz(ftoi4(t.v1.x + OFFSET), ftoi4(t.v1.y + OFFSET), t.v0.z));
    p.push_raw(xyz(ftoi4(t.v2.x + OFFSET), ftoi4(t.v2.y + OFFSET), t.v0.z));
    p.push_raw(xyz(xi0, yi0, t.v0.z));
}

/// `draw_triangle_filled`: single triangle.
pub fn triangle_filled(p: &mut Packet, context: u32, t: &Triangle) {
    let reglist = gifreg::PRIM
        | (gifreg::RGBAQ << 4)
        | (gifreg::XYZ2 << 8)
        | (gifreg::XYZ2 << 12)
        | (gifreg::XYZ2 << 16)
        | (gifreg::NOP << 20);
    reglist_tag(p, 1, 6, reglist);
    p.push_raw(gif_set_prim(primtype::TRIANGLE, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(t.color.rgbaq());
    p.push_raw(xyz(ftoi4(t.v0.x + OFFSET), ftoi4(t.v0.y + OFFSET), t.v0.z));
    p.push_raw(xyz(ftoi4(t.v1.x + OFFSET), ftoi4(t.v1.y + OFFSET), t.v0.z));
    p.push_raw(xyz(ftoi4(t.v2.x + OFFSET), ftoi4(t.v2.y + OFFSET), t.v0.z));
    p.push_raw(0);
}

/// `draw_rect_outline`: rectangle as a closed line strip.
pub fn rect_outline(p: &mut Packet, context: u32, r: &Rect) {
    let xi0 = ftoi4(r.v0.x + START_OFFSET);
    let yi0 = ftoi4(r.v0.y + START_OFFSET);
    let xi1 = ftoi4(r.v1.x + END_OFFSET);
    let yi1 = ftoi4(r.v1.y + END_OFFSET);
    let reglist = gifreg::PRIM
        | (gifreg::RGBAQ << 4)
        | (gifreg::XYZ2 << 8)
        | (gifreg::XYZ2 << 12)
        | (gifreg::XYZ2 << 16)
        | (gifreg::XYZ2 << 20)
        | (gifreg::XYZ2 << 24)
        | (gifreg::NOP << 28);
    reglist_tag(p, 1, 8, reglist);
    p.push_raw(gif_set_prim(primtype::LINESTRIP, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(r.color.rgbaq());
    p.push_raw(xyz(xi0, yi0, r.v0.z));
    p.push_raw(xyz(xi1, yi0, r.v0.z));
    p.push_raw(xyz(xi1, yi1, r.v0.z));
    p.push_raw(xyz(xi0, yi1, r.v0.z));
    p.push_raw(xyz(xi0, yi0, r.v0.z));
    p.push_raw(0);
}

/// `draw_rect_filled`: single sprite.
pub fn rect_filled(p: &mut Packet, context: u32, r: &Rect) {
    let reglist = gifreg::PRIM | (gifreg::RGBAQ << 4) | (gifreg::XYZ2 << 8) | (gifreg::XYZ2 << 12);
    reglist_tag(p, 1, 4, reglist);
    p.push_raw(gif_set_prim(primtype::SPRITE, 0, 0, 0, blending(), 0, 0, context as u64, 0));
    p.push_raw(r.color.rgbaq());
    p.push_raw(xyz(ftoi4(r.v0.x + START_OFFSET), ftoi4(r.v0.y + START_OFFSET), r.v0.z));
    p.push_raw(xyz(ftoi4(r.v1.x + END_OFFSET), ftoi4(r.v1.y + END_OFFSET), r.v0.z));
}

/// `draw_rect_textured`: single texture-mapped sprite (UV regs).
pub fn rect_textured(p: &mut Packet, context: u32, r: &TexRect) {
    let reglist = gifreg::PRIM
        | (gifreg::RGBAQ << 4)
        | (gifreg::UV << 8)
        | (gifreg::XYZ2 << 12)
        | (gifreg::UV << 16)
        | (gifreg::XYZ2 << 20);
    reglist_tag(p, 1, 6, reglist);
    // PRIM_SPRITE, IIP=0, TME=DRAW_ENABLE(1), FGE=0, ABE=blending,
    // AA1=0, FST=PRIM_MAP_UV(1), CTXT=context, FIX=0.
    p.push_raw(gif_set_prim(primtype::SPRITE, 0, 1, 0, blending(), 0, 1, context as u64, 0));
    p.push_raw(r.color.rgbaq());
    p.push_raw(gif_set_uv(ftoi4(r.t0.u) as u64, ftoi4(r.t0.v) as u64));
    p.push_raw(xyz(ftoi4(r.v0.x + START_OFFSET), ftoi4(r.v0.y + START_OFFSET), r.v0.z));
    p.push_raw(gif_set_uv(ftoi4(r.t1.u) as u64, ftoi4(r.t1.v) as u64));
    p.push_raw(xyz(ftoi4(r.v1.x + END_OFFSET), ftoi4(r.v1.y + END_OFFSET), r.v0.z));
}

/// Packed-mode header shared by the strips/arc emitters: tag(2)
/// PRIM + RGBAQ, then a placeholder REGLIST tag pair whose index
/// is returned for backpatching.
fn packed_header(p: &mut Packet, prim: u64, textured: bool, context: u32, color: u64) -> usize {
    p.push_raw(gif_set_tag(2, 0, 0, 0, 0, 1));
    p.push_raw(gifreg::AD);
    let tme = if textured { 1 } else { 0 };
    let fst = if textured { 1 } else { 0 };
    p.push_raw(gif_set_prim(prim, 0, tme, 0, blending(), 0, fst, context as u64, 0));
    p.push_raw(gifreg::PRIM);
    p.push_raw(color);
    p.push_raw(gifreg::RGBAQ);
    let idx = p.len();
    p.push_raw(0);
    p.push_raw(0);
    idx
}

/// Backpatch the placeholder REGLIST tag at `idx`:
/// NLOOP = 128-bit data quads following the tag pair (= upstream
/// `q - giftag - 1` in qword_t units).
fn patch_reglist(p: &mut Packet, idx: usize, nreg: u64, reglist: u64) {
    let nloop = ((p.len() - idx) / 2 - 1) as u64;
    p.patch_raw(idx, gif_set_tag(nloop, 0, 0, 0, 1, nreg));
    p.patch_raw(idx + 1, reglist);
}

const DRAW_XYZ_REGLIST: u64 = gifreg::XYZ2 | (gifreg::XYZ2 << 4);
const DRAW_UV_REGLIST: u64 = gifreg::UV | (gifreg::XYZ2 << 4);

/// `draw_rect_filled_strips`: sprite in 32px-wide strips
/// (upstream 496/16 12.4-unit stepping preserved).
pub fn rect_filled_strips(p: &mut Packet, context: u32, r: &Rect) {
    let mut xi0 = ftoi4(r.v0.x);
    let yi0 = ftoi4(r.v0.y + START_OFFSET);
    let xi1 = ftoi4(r.v1.x);
    let yi1 = ftoi4(r.v1.y + END_OFFSET);

    let giftag = packed_header(p, primtype::SPRITE, false, context, r.color.rgbaq());

    while xi0 < xi1 {
        let x0 = xi0 + ftoi4(START_OFFSET);
        xi0 += 496;
        if xi0 >= xi1 {
            xi0 = xi1;
        }
        p.push_raw(xyz(x0, yi0, r.v0.z));
        p.push_raw(xyz(xi0 + ftoi4(END_OFFSET), yi1, r.v0.z));
        xi0 += 16;
    }

    patch_reglist(p, giftag, 2, DRAW_XYZ_REGLIST);
}

/// `draw_rect_textured_strips`: texture-mapped sprite in 32px
/// strips (width must be a multiple of 32 - 0.9375, upstream).
pub fn rect_textured_strips(p: &mut Packet, context: u32, r: &TexRect) {
    let mut uf0 = r.t0.u;
    let vi0 = ftoi4(r.t0.v);
    let vi1 = ftoi4(r.t1.v);
    let mut xi0 = ftoi4(r.v0.x);
    let yi0 = ftoi4(r.v0.y + START_OFFSET);
    let mut xi1 = ftoi4(r.v1.x);
    let yi1 = ftoi4(r.v1.y + END_OFFSET);
    let mut strip = 0.0f32;

    let giftag = packed_header(p, primtype::SPRITE, true, context, r.color.rgbaq());

    while xi0 < xi1 {
        p.push_raw(gif_set_uv(ftoi4(uf0) as u64, vi0 as u64));
        p.push_raw(xyz(xi0 + ftoi4(START_OFFSET), yi0, r.v0.z));

        strip += 32.0f32;
        xi0 += 496;
        if xi0 >= xi1 {
            xi0 = xi1;
        }
        uf0 = r.t0.u + (strip - 1.5f32);

        p.push_raw(gif_set_uv(ftoi4(uf0) as u64, vi1 as u64));
        p.push_raw(xyz(xi0 + ftoi4(END_OFFSET), yi1, r.v0.z));

        xi0 += 16;
    }

    patch_reglist(p, giftag, 2, DRAW_UV_REGLIST);
}

/// One arc vertex (upstream `draw_arc_*` inner loop body).
fn arc_vertex(center: &Point, xi0: i32, yi0: i32, radius: f32, angle_deg: f32) -> u64 {
    let rad = angle_deg * 0.017453293f32;
    let xi1 = (prussia_math3d::cos(rad) * radius * 16.0) as i32;
    let yi1 = (prussia_math3d::sin(rad) * radius * 16.0) as i32;
    xyz(xi0 + xi1, yi0 + yi1, center.v0.z)
}

/// `draw_arc_outline`: line strip along the arc, 1-degree steps,
/// last vertex duplicated when the count is odd (upstream).
pub fn arc_outline(p: &mut Packet, context: u32, center: &Point, radius: f32, angle_start: f32, angle_end: f32) {
    let xi0 = ftoi4(center.v0.x + OFFSET);
    let yi0 = ftoi4(center.v0.y + OFFSET);
    let giftag = packed_header(p, primtype::LINESTRIP, false, context, center.color.rgbaq());

    let mut angle = angle_start;
    let mut last: u64 = 0;
    let mut count: u32 = 0;
    while angle <= angle_end {
        last = arc_vertex(center, xi0, yi0, radius, angle);
        p.push_raw(last);
        count += 1;
        angle += 1.0;
    }
    if count % 2 == 1 {
        p.push_raw(last);
    }

    patch_reglist(p, giftag, 2, DRAW_XYZ_REGLIST);
}

/// `draw_arc_filled`: triangle fan (centre + arc vertices), same
/// odd-count duplication as upstream.
pub fn arc_filled(p: &mut Packet, context: u32, center: &Point, radius: f32, angle_start: f32, angle_end: f32) {
    let xi0 = ftoi4(center.v0.x + OFFSET);
    let yi0 = ftoi4(center.v0.y + OFFSET);
    let giftag = packed_header(p, primtype::TRIFAN, false, context, center.color.rgbaq());

    p.push_raw(xyz(xi0, yi0, center.v0.z));
    let mut angle = angle_start;
    let mut last: u64 = 0;
    let mut count: u32 = 1;
    while angle <= angle_end {
        last = arc_vertex(center, xi0, yi0, radius, angle);
        p.push_raw(last);
        count += 1;
        angle += 1.0;
    }
    if count % 2 == 1 {
        p.push_raw(last);
    }

    patch_reglist(p, giftag, 2, DRAW_XYZ_REGLIST);
}

/// `draw_round_rect_filled` (buggy with partial coordinates
/// upstream; corner radius fixed at 15px). Transliterated as-is.
pub fn round_rect_filled(p: &mut Packet, context: u32, r: &Rect) {
    let corner_size = 15.0f32;
    let width = (r.v1.x - r.v0.x) as i32;
    let height = (r.v1.y - r.v0.y) as i32;
    let center_width = width - (2.0f32 * corner_size) as i32;
    let center_height = height - (2.0f32 * corner_size) as i32;

    let mut rect_center = Rect { color: r.color, ..Default::default() };
    let mut rect_side = Rect { color: r.color, ..Default::default() };
    let mut point_corner = Point { color: r.color, ..Default::default() };

    rect_center.v0 = DrawVertex { x: r.v0.x + corner_size, y: r.v0.y + corner_size, z: r.v0.z };
    rect_center.v1 = DrawVertex {
        x: rect_center.v0.x + center_width as f32,
        y: rect_center.v0.y + center_height as f32,
        z: r.v0.z,
    };

    // Inside rectangle
    rect_filled_strips(p, context, &rect_center);

    // Sides: top
    rect_side.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v0.y - corner_size, z: r.v0.z };
    rect_side.v1 = DrawVertex { x: rect_center.v1.x, y: rect_center.v0.y - 1.0, z: r.v0.z };
    rect_filled_strips(p, context, &rect_side);

    // Right
    rect_side.v0 = DrawVertex { x: rect_center.v1.x + 1.0, y: rect_center.v0.y, z: r.v0.z };
    rect_side.v1 = DrawVertex { x: rect_center.v1.x + corner_size, y: rect_center.v1.y, z: r.v0.z };
    rect_filled(p, context, &rect_side);

    // Bottom
    rect_side.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v1.y + 1.0, z: r.v0.z };
    rect_side.v1 = DrawVertex { x: rect_center.v1.x, y: rect_center.v1.y + corner_size, z: r.v0.z };
    rect_filled_strips(p, context, &rect_side);

    // Left
    rect_side.v0 = DrawVertex { x: rect_center.v0.x - corner_size, y: rect_center.v0.y, z: r.v0.z };
    rect_side.v1 = DrawVertex { x: rect_center.v0.x - 1.0, y: rect_center.v1.y, z: r.v0.z };
    rect_filled(p, context, &rect_side);

    // Corners
    point_corner.v0 = DrawVertex { x: rect_center.v1.x + 1.0, y: rect_center.v0.y, z: r.v0.z };
    arc_filled(p, context, &point_corner, corner_size, 270.0, 360.0);

    point_corner.v0 = DrawVertex { x: rect_center.v1.x + 1.0, y: rect_center.v1.y + 1.0, z: r.v0.z };
    arc_filled(p, context, &point_corner, corner_size, 0.0, 90.0);

    point_corner.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v1.y + 1.0, z: r.v0.z };
    arc_filled(p, context, &point_corner, corner_size, 90.0, 180.0);

    point_corner.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v0.y, z: r.v0.z };
    arc_filled(p, context, &point_corner, corner_size, 180.0, 270.0);
}

/// `draw_round_rect_outline` (buggy with partial coordinates
/// upstream; corner radius fixed at 15px). Transliterated as-is.
pub fn round_rect_outline(p: &mut Packet, context: u32, r: &Rect) {
    let corner_size = 15.0f32;
    let width = (r.v1.x - r.v0.x) as i32;
    let height = (r.v1.y - r.v0.y) as i32;
    let center_width = width - (2.0f32 * corner_size) as i32;
    let center_height = height - (2.0f32 * corner_size) as i32;

    let mut rect_center = Rect { color: r.color, ..Default::default() };
    let mut line_side = Line { color: r.color, ..Default::default() };
    let mut point_corner = Point { color: r.color, ..Default::default() };

    rect_center.v0 = DrawVertex { x: r.v0.x + corner_size, y: r.v0.y + corner_size, z: r.v0.z };
    rect_center.v1 = DrawVertex {
        x: rect_center.v0.x + center_width as f32,
        y: rect_center.v0.y + center_height as f32,
        z: r.v0.z,
    };

    // Sides: top
    line_side.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v0.y - corner_size + 1.0, z: r.v0.z };
    line_side.v1 = DrawVertex { x: rect_center.v1.x, y: rect_center.v0.y - corner_size, z: r.v0.z };
    line(p, context, &line_side);

    // Right
    line_side.v0 = DrawVertex { x: rect_center.v1.x + corner_size, y: rect_center.v0.y, z: r.v0.z };
    line_side.v1 = DrawVertex { x: rect_center.v1.x + corner_size - 1.0, y: rect_center.v1.y, z: r.v0.z };
    line(p, context, &line_side);

    // Bottom
    line_side.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v1.y + corner_size + 1.0, z: r.v0.z };
    line_side.v1 = DrawVertex { x: rect_center.v1.x, y: rect_center.v1.y + corner_size, z: r.v0.z };
    line(p, context, &line_side);

    // Left
    line_side.v0 = DrawVertex { x: rect_center.v0.x - corner_size, y: rect_center.v0.y, z: r.v0.z };
    line_side.v1 = DrawVertex { x: rect_center.v0.x - corner_size - 1.0, y: rect_center.v1.y, z: r.v0.z };
    line(p, context, &line_side);

    // Corners
    point_corner.v0 = DrawVertex { x: rect_center.v1.x, y: rect_center.v0.y, z: r.v0.z };
    arc_outline(p, context, &point_corner, corner_size, 270.0, 360.0);

    point_corner.v0 = DrawVertex { x: rect_center.v1.x, y: rect_center.v1.y, z: r.v0.z };
    arc_outline(p, context, &point_corner, corner_size, 0.0, 90.0);

    point_corner.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v1.y, z: r.v0.z };
    arc_outline(p, context, &point_corner, corner_size, 90.0, 180.0);

    point_corner.v0 = DrawVertex { x: rect_center.v0.x, y: rect_center.v0.y, z: r.v0.z };
    arc_outline(p, context, &point_corner, corner_size, 180.0, 270.0);
}
