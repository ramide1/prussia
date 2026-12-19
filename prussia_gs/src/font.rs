//! Bitmap font (`libfont`/`fontx` equivalent): loads the PS2 ROM
//! single-byte KROM font (8x15 glyphs) via `prussia_fileio`,
//! uploads a glyph atlas to VRAM, and draws strings as textured
//! quads. Format details follow ps2sdk `ee/font/src/fontx.c`
//! (`fontx_load_single_krom`: glyphs for codes 33..127 live at
//! `rom0:KROM` offset 0x198DE, 15 bytes per glyph, one byte per row).

use crate::display::Psm;
use crate::packet::{GifSender, Packet, Vertex};
use prussia_fileio::FileIo;

/// Glyph width in pixels (KROM single-byte font).
pub const GLYPH_W: u32 = 8;
/// Glyph height in pixels.
pub const GLYPH_H: u32 = 15;
/// First glyph code stored from KROM (space is blank).
pub const FIRST_CHAR: usize = 33;
/// Bytes of glyph data loaded from KROM (codes 33..=127).
const KROM_GLYPH_BYTES: usize = 95 * 15;
/// KROM file offset of the single-byte glyph table.
const KROM_OFFSET: u32 = 0x198DE;
/// Atlas texture width in pixels (8 glyphs per row). Kept at 64
/// (the earlier wide-stride wedges traced to GIF image NLOOP units:
/// quadwords of 128 bits, not 64 — see `send_texture_psm32`).
pub const ATLAS_W: u32 = 64;
/// Atlas texture height in pixels (16 glyph rows x 15px = 240 -> 256).
pub const ATLAS_H: u32 = 256;

#[repr(C, align(16))]
struct GlyphBuf([u8; 256 * 15]);
static mut GLYPH_DATA: GlyphBuf = GlyphBuf([0; 256 * 15]);

#[repr(C, align(16))]
struct AtlasBuf([u32; (ATLAS_W * ATLAS_H) as usize]);
static mut ATLAS: AtlasBuf = AtlasBuf([0; (ATLAS_W * ATLAS_H) as usize]);

/// Loaded bitmap font (glyphs in static storage; one font at a time,
/// like the ps2sdk singleton usage).
pub struct Font {
    /// VRAM word address of the uploaded atlas (set by `upload`).
    pub atlas_vram: u32,
}

impl Font {
    /// Load the system KROM font via fileio (`rom0:KROM` single-byte
    /// table, as `fontx_load_single_krom`): glyphs for codes
    /// 33..=127 are copied into static storage.
    pub fn load_system(io: &FileIo) -> Result<Self, prussia_sif::SifError> {
        let mut file = io.open("rom0:KROM", prussia_fileio::O_RDONLY)?;
        file.seek(KROM_OFFSET as i32, prussia_fileio::SeekFrom::Start)
            .map_err(|e| e)?;
        let glyphs = unsafe { &mut (*core::ptr::addr_of_mut!(GLYPH_DATA)).0 };
        for b in glyphs.iter_mut() {
            *b = 0;
        }
        let dest_off = FIRST_CHAR * 15;
        let mut read = 0usize;
        while read < KROM_GLYPH_BYTES {
            let n = file.read(&mut glyphs[dest_off + read..dest_off + KROM_GLYPH_BYTES])?;
            if n == 0 {
                break;
            }
            read += n;
        }
        Ok(Self { atlas_vram: 0 })
    }

    /// Load a FONTX2 single-byte font image from memory (header at
    /// offset 17 + 256 glyphs x 15 bytes); validates the `FONTX2` id
    /// and type like `fontx_load`.
    pub fn load(data: &[u8]) -> Result<Self, prussia_sif::SifError> {
        if data.len() < 17 + 256 * 15 || &data[0..6] != b"FONTX2" {
            return Err(prussia_sif::SifError(-1));
        }
        if data[18] != 0 {
            // type byte at header offset 18 (SINGLE_BYTE=0)
            return Err(prussia_sif::SifError(-1));
        }
        let glyphs = unsafe { &mut (*core::ptr::addr_of_mut!(GLYPH_DATA)).0 };
        glyphs.copy_from_slice(&data[17..17 + 256 * 15]);
        Ok(Self { atlas_vram: 0 })
    }

    /// Build the atlas pixels and upload them to VRAM at
    /// `vram_addr` (must come from `vram_allocate(ATLAS_W, ATLAS_H,
    /// Psm::Ps32, ALIGN_PAGE_WORDS)`).
    pub fn upload(&mut self, sender: &mut GifSender, vram_addr: u32) {
        let glyphs = unsafe { &*core::ptr::addr_of!(GLYPH_DATA) };
        let atlas = unsafe { &mut *core::ptr::addr_of_mut!(ATLAS) };
        for px in atlas.0.iter_mut() {
            *px = 0;
        }
        for code in 32usize..128 {
            let (col, row) = ((code as u32 % 8), (code as u32 / 8));
            let ax = col * GLYPH_W;
            let ay = row * GLYPH_H;
            let base = code * 15;
            for y in 0..GLYPH_H {
                let bits = glyphs.0[base + y as usize];
                for x in 0..GLYPH_W {
                    // MSB = leftmost pixel (fontx row bit order).
                    if bits & (0x80u8 >> x) != 0 {
                        atlas.0[((ay + y) * ATLAS_W + (ax + x)) as usize] = 0x80FF_FFFF;
                    }
                }
            }
        }
        sender.send_texture_psm32(&atlas.0, ATLAS_W, ATLAS_H, vram_addr, ATLAS_W);
        self.atlas_vram = vram_addr;
    }

    /// Pixel width of `s` at `scale` (8px glyph + 1px margin per char … margin in glyph units).
    pub fn width_of(&self, s: &str, scale: f32) -> f32 {
        s.chars().count() as f32 * (GLYPH_W as f32 + 1.0) * scale
    }

    /// Draw `s` at pixel position (`x`, `y`) with the given RGBA
    /// vertex color and uniform `scale` (1.0 = native 8x15).
    /// Glyph quads are textured triangles; unset atlas pixels have
    /// alpha 0 and are discarded by the alpha test (env NOTEQUAL 0),
    /// so the atlas background is transparent.
    pub fn draw_string(
        &self,
        packet: &mut Packet,
        x: f32,
        y: f32,
        s: &str,
        rgba: [u8; 4],
        scale: f32,
    ) {
        let adv = (GLYPH_W as f32 + 1.0) * scale;
        let gw = GLYPH_W as f32 * scale;
        let gh = GLYPH_H as f32 * scale;
        let mut cx = x;
        for ch in s.chars() {
            let code = ch as u32;
            if (32..128).contains(&code) {
                let col = (code % 8) as f32;
                let row = (code / 8) as f32;
                let u0 = col * GLYPH_W as f32 / ATLAS_W as f32;
                let u1 = (col + 1.0) * GLYPH_W as f32 / ATLAS_W as f32;
                let v0 = row * GLYPH_H as f32 / ATLAS_H as f32;
                let v1 = (row + 1.0) * GLYPH_H as f32 / ATLAS_H as f32;
                let verts = [
                    Vertex::textured(rgba, cx, y, u0, v0),
                    Vertex::textured(rgba, cx + gw, y, u1, v0),
                    Vertex::textured(rgba, cx, y + gh, u0, v1),
                    Vertex::textured(rgba, cx + gw, y + gh, u1, v1),
                ];
                packet.prim_triangle_strip(&verts, true);
            }
            cx += adv;
        }
    }
}

/// PSM of the atlas texture (direct color, no CLUT).
pub const ATLAS_PSM: Psm = Psm::Ps32;
