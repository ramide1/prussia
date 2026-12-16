//! FontX2 fonts (`libfont`/`fontx`, ps2sdk `ee/font/src/fontx.c`
//! port): file-backed single/double-byte fonts plus the ROM
//! KROM synthetic fonts, glyph lookup, and point-list string
//! printing with alignment (`fontx_print_ascii`/`fontx_print_sjis`).
//!
//! Transliterated from upstream (Academic Free License 2.0).
//! Deviations (documented): font images live in two static
//! buffers (one single-byte, one double-byte font at a time,
//! mirroring the `Font` singleton in `font`) with a capacity
//! bound instead of `malloc`; the double-byte KROM image uses
//! a struct-consistent table placement (upstream writes the
//! SJIS tables at +18 where its own header struct puts the
//! type/table_num bytes, corrupting both); alignment line
//! arrays are bounds-checked at 100 lines; `print_*` takes
//! byte slices instead of NUL-terminated strings and emits
//! one POINT REGLIST per character (visual result identical,
//! more GIF tags than upstream's one-per-string).
//! Reading `rom0:KROM` wedges on real hardware after a
//! uLaunchELF launch (known SIF2 issue): prefer FONTX2 files.

use crate::packet::{gif_set_prim, gif_set_rgbaq, gif_set_xyz, Packet};
use prussia_fileio::{FileIo, O_RDONLY};

/// `SINGLE_BYTE` font type.
pub const SINGLE_BYTE: u8 = 0;
/// `DOUBLE_BYTE` font type.
pub const DOUBLE_BYTE: u8 = 1;
/// `LEFT_ALIGN`.
pub const LEFT_ALIGN: i32 = 0;
/// `CENTER_ALIGN`.
pub const CENTER_ALIGN: i32 = 1;
/// `RIGHT_ALIGN`.
pub const RIGHT_ALIGN: i32 = 2;

const ASCII_BUF_CAP: usize = 20_000;
const KANJI_BUF_CAP: usize = 128 * 1024;
const KROM_SINGLE_OFFSET: u32 = 0x198DE;
const SJIS_TABLE: [u16; 102] = [
    0x8140, 0x817e, 0x8180, 0x81ac, 0x81b8, 0x81bf, 0x81c8, 0x81ce, 0x81da, 0x81e8, 0x81f0, 0x81f7,
    0x81fc, 0x81fc, 0x824f, 0x8258, 0x8260, 0x8279, 0x8281, 0x829a, 0x829f, 0x82f1, 0x8340, 0x837e,
    0x8380, 0x8396, 0x839f, 0x83b6, 0x83bf, 0x83d6, 0x8440, 0x8460, 0x8470, 0x847e, 0x8480, 0x8491,
    0x849f, 0x84be, 0x889f, 0x88fc, 0x8940, 0x897e, 0x8980, 0x89fc, 0x8a40, 0x8a7e, 0x8a80, 0x8afc,
    0x8b40, 0x8b7e, 0x8b80, 0x8bfc, 0x8c40, 0x8c7e, 0x8c80, 0x8cfc, 0x8d40, 0x8d7e, 0x8d80, 0x8dfc,
    0x8e40, 0x8e7e, 0x8e80, 0x8efc, 0x8f40, 0x8f7e, 0x8f80, 0x8ffc, 0x9040, 0x907e, 0x9080, 0x90fc,
    0x9140, 0x917e, 0x9180, 0x91fc, 0x9240, 0x927e, 0x9280, 0x92fc, 0x9340, 0x937e, 0x9380, 0x93fc,
    0x9440, 0x947e, 0x9480, 0x94fc, 0x9540, 0x957e, 0x9580, 0x95fc, 0x9640, 0x967e, 0x9680, 0x96fc,
    0x9740, 0x977e, 0x9780, 0x97fc, 0x9840, 0x9872,
];

#[repr(C, align(16))]
struct ImgBuf<const N: usize>([u8; N]);
static mut ASCII_IMG: ImgBuf<ASCII_BUF_CAP> = ImgBuf([0; ASCII_BUF_CAP]);
static mut KANJI_IMG: ImgBuf<KANJI_BUF_CAP> = ImgBuf([0; KANJI_BUF_CAP]);

/// A loaded FontX2 font (`fontx_t` equivalent).
pub struct FontX {
    /// Font name from the header (NUL-trimmed copy).
    pub name: [u8; 9],
    /// Bold effect enabled.
    pub bold: bool,
    /// Margin width between characters (pixels).
    pub w_margin: i32,
    /// Margin height between lines (pixels).
    pub h_margin: i32,
    /// Bytes per glyph row.
    pub rowsize: i32,
    /// Bytes per character glyph.
    pub charsize: i32,
    /// Offset of glyph data from the image start.
    pub offset: i32,
    /// Font width in pixels (header).
    pub width: u32,
    /// Font height in pixels (header).
    pub height: u32,
    /// `SINGLE_BYTE`/`DOUBLE_BYTE`.
    pub font_type: u8,
    /// Image bytes (window into a static buffer).
    pub data: &'static [u8],
}

fn err() -> prussia_sif::SifError {
    prussia_sif::SifError(-1)
}

fn header_type(data: &[u8]) -> Option<u8> {
    if data.len() < 19 {
        None
    } else if &data[0..6] != b"FONTX2" {
        None
    } else {
        Some(data[18])
    }
}

fn finish_load(
    data: &'static [u8],
    font_type: u8,
    wmargin: i32,
    hmargin: i32,
    bold: bool,
) -> Result<FontX, prussia_sif::SifError> {
    match header_type(data) {
        Some(t) if t == font_type => {}
        _ => return Err(err()),
    }
    let width = data[16] as u32;
    let height = data[17] as u32;
    let mut name = [0u8; 9];
    name.copy_from_slice(&data[7..16]);
    let rowsize = ((width + 7) >> 3) as i32;
    let offset = if font_type == SINGLE_BYTE {
        17
    } else {
        let table_num = data[19] as i32;
        20 + table_num * 4
    };
    Ok(FontX {
        name,
        bold,
        w_margin: wmargin,
        h_margin: hmargin,
        rowsize,
        charsize: rowsize * height as i32,
        offset,
        width,
        height,
        font_type,
        data,
    })
}

fn read_into(io: &FileIo, path: &str, buf: &mut [u8]) -> Result<usize, prussia_sif::SifError> {
    let mut file = io.open(path, O_RDONLY)?;
    let mut total = 0usize;
    loop {
        if total >= buf.len() {
            break;
        }
        let n = file.read(&mut buf[total..])?;
        if n == 0 {
            break;
        }
        total += n;
    }
    Ok(total)
}

/// `fontx_load_single_krom`: synthetic FONTX2 image over the
/// ROM single-byte table (codes 33..127 at 0x198DE).
pub fn load_single_krom(
    io: &FileIo,
    wmargin: i32,
    hmargin: i32,
    bold: bool,
) -> Result<FontX, prussia_sif::SifError> {
    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(ASCII_IMG)).0 };
    for b in buf.iter_mut() {
        *b = 0;
    }
    let mut file = io.open("rom0:KROM", O_RDONLY)?;
    file.seek(KROM_SINGLE_OFFSET as i32, prussia_fileio::SeekFrom::Start)?;
    let dest = 17 + 15 * 33;
    let mut read = 0usize;
    while read < 15 * 95 {
        let n = file.read(&mut buf[dest + read..dest + 15 * 95])?;
        if n == 0 {
            break;
        }
        read += n;
    }
    buf[0..6].copy_from_slice(b"FONTX2");
    buf[7..11].copy_from_slice(b"KROM");
    buf[16] = 8;
    buf[17] = 15;
    buf[18] = SINGLE_BYTE;
    let data: &'static [u8] =
        unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(ASCII_IMG)).0) as *const u8, 17 + 15 * 256) };
    finish_load(data, SINGLE_BYTE, wmargin, hmargin, bold)
}

/// `fontx_load_double_krom`: synthetic FONTX2 image over the
/// ROM double-byte table (see module docs for the placement
/// deviation).
pub fn load_double_krom(
    io: &FileIo,
    wmargin: i32,
    hmargin: i32,
    bold: bool,
) -> Result<FontX, prussia_sif::SifError> {
    const HEADER: usize = 20;
    const TABLE_NUM: usize = 51;
    const CHAR_SIZE: usize = 30;
    const CHAR_NUM: usize = 3489;
    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(KANJI_IMG)).0 };
    for b in buf.iter_mut() {
        *b = 0;
    }
    let mut file = io.open("rom0:KROM", O_RDONLY)?;
    file.seek(0, prussia_fileio::SeekFrom::Start)?;
    let dest = HEADER + TABLE_NUM * 4;
    let mut read = 0usize;
    while read < CHAR_SIZE * CHAR_NUM {
        let n = file.read(&mut buf[dest + read..dest + CHAR_SIZE * CHAR_NUM])?;
        if n == 0 {
            break;
        }
        read += n;
    }
    buf[0..6].copy_from_slice(b"FONTX2");
    buf[7..11].copy_from_slice(b"KROM");
    buf[16] = 16;
    buf[17] = 15;
    buf[18] = DOUBLE_BYTE;
    buf[19] = TABLE_NUM as u8;
    for (i, v) in SJIS_TABLE.iter().enumerate() {
        let lo = HEADER + i * 2;
        buf[lo] = (v & 0xFF) as u8;
        buf[lo + 1] = (v >> 8) as u8;
    }
    let total = dest + CHAR_SIZE * CHAR_NUM;
    let data: &'static [u8] = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(KANJI_IMG)).0) as *const u8, total) };
    finish_load(data, DOUBLE_BYTE, wmargin, hmargin, bold)
}

impl FontX {
    /// `fontx_load`: rom0:KROM paths dispatch to the synthetic
    /// loaders; anything else is read whole into the matching
    /// static buffer (bounded; larger files are truncated to
    /// the buffer and then fail validation if short).
    pub fn load(
        io: &FileIo,
        path: &str,
        font_type: u8,
        wmargin: i32,
        hmargin: i32,
        bold: bool,
    ) -> Result<FontX, prussia_sif::SifError> {
        if path == "rom0:KROM" || path == "rom0:/KROM" {
            return if font_type == SINGLE_BYTE {
                load_single_krom(io, wmargin, hmargin, bold)
            } else {
                load_double_krom(io, wmargin, hmargin, bold)
            };
        }
        if font_type == SINGLE_BYTE {
            let buf = unsafe { &mut (*core::ptr::addr_of_mut!(ASCII_IMG)).0 };
            for b in buf.iter_mut() {
                *b = 0;
            }
            let n = read_into(io, path, buf)?;
            if n < 19 {
                return Err(err());
            }
            let data: &'static [u8] = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(ASCII_IMG)).0) as *const u8, n) };
            finish_load(data, font_type, wmargin, hmargin, bold)
        } else {
            let buf = unsafe { &mut (*core::ptr::addr_of_mut!(KANJI_IMG)).0 };
            for b in buf.iter_mut() {
                *b = 0;
            }
            let n = read_into(io, path, buf)?;
            if n < 19 {
                return Err(err());
            }
            let data: &'static [u8] = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(KANJI_IMG)).0) as *const u8, n) };
            finish_load(data, font_type, wmargin, hmargin, bold)
        }
    }

    /// Load a FONTX2 image from memory (copied into the type's
    /// static buffer).
    pub fn load_from_memory(
        image: &[u8],
        font_type: u8,
        wmargin: i32,
        hmargin: i32,
        bold: bool,
    ) -> Result<FontX, prussia_sif::SifError> {
        if font_type == SINGLE_BYTE {
            let buf = unsafe { &mut (*core::ptr::addr_of_mut!(ASCII_IMG)).0 };
            if image.len() > buf.len() {
                return Err(err());
            }
            for b in buf.iter_mut() {
                *b = 0;
            }
            buf[..image.len()].copy_from_slice(image);
            let data: &'static [u8] =
                unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(ASCII_IMG)).0) as *const u8, image.len()) };
            finish_load(data, font_type, wmargin, hmargin, bold)
        } else {
            let buf = unsafe { &mut (*core::ptr::addr_of_mut!(KANJI_IMG)).0 };
            if image.len() > buf.len() {
                return Err(err());
            }
            for b in buf.iter_mut() {
                *b = 0;
            }
            buf[..image.len()].copy_from_slice(image);
            let data: &'static [u8] =
                unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(KANJI_IMG)).0) as *const u8, image.len()) };
            finish_load(data, font_type, wmargin, hmargin, bold)
        }
    }

    /// `fontx_unload`: drop the image reference (static buffer
    /// content is left for the next load to overwrite).
    pub fn unload(&mut self) {
        self.data = &[];
    }

    /// `fontx_get_char`: glyph bytes for code `c`.
    pub fn get_char(&self, c: u16) -> Option<&'static [u8]> {
        if self.data.is_empty() {
            return None;
        }
        if self.font_type == SINGLE_BYTE && c <= 0xFF {
            let start = self.offset as usize + c as usize * self.charsize as usize;
            let end = start.checked_add(self.charsize as usize)?;
            return self.data.get(start..end);
        }
        let table_num = self.data[19] as usize;
        let mut table: i32 = -1;
        let mut i = 0usize;
        while i < table_num {
            let (start, end) = self.table_range(i)?;
            if start <= c && c <= end {
                table = i as i32;
                break;
            }
            i += 1;
        }
        if table < 0 {
            return None;
        }
        let mut table_offset: usize = 0;
        let mut i = 0usize;
        while i < table as usize {
            let (s, e) = self.table_range(i)?;
            table_offset += (e - s) as usize;
            i += 1;
        }
        let (tstart, _) = self.table_range(table as usize)?;
        table_offset += table as usize + (c - tstart) as usize;
        let start = self.offset as usize + table_offset * self.charsize as usize;
        let end = start.checked_add(self.charsize as usize)?;
        self.data.get(start..end)
    }

    fn table_range(&self, i: usize) -> Option<(u16, u16)> {
        let off = 20 + i * 4;
        let start = u16::from_le_bytes([*self.data.get(off)?, *self.data.get(off + 1)?]);
        let end = u16::from_le_bytes([*self.data.get(off + 2)?, *self.data.get(off + 3)?]);
        Some((start, end))
    }

    /// Emit one glyph's set pixels as POINT primitives
    /// (`draw_fontx_char`, bold-aware, upstream bit order).
    fn draw_char_points(
        &self,
        packet: &mut Packet,
        c: u16,
        x_px: f32,
        y_px: f32,
        z: i32,
        rgba: [u8; 4],
    ) {
        let glyph = match self.get_char(c) {
            Some(g) => g,
            None => return,
        };
        let x0 = (x_px * 16.0) as i32;
        let y0 = (y_px * 16.0) as i32;
        // Per-glyph point staging (bounded; see module docs).
        let mut pts: [u64; 1024] = [0; 1024];
        let mut n = 0usize;
        let mut row = 0u32;
        while row < self.height {
            let yi = y0 + (row as i32) << 4;
            let mut col_byte = 0i32;
            while col_byte < self.rowsize {
                let byte = glyph[(row as usize) * self.rowsize as usize + col_byte as usize];
                let xi = x0 + (col_byte << 7);
                let mut mask: u8 = 0x80;
                let mut px = 0i32;
                let mut i = 0i32;
                while i < 8 {
                    if byte & mask != 0 {
                        if n < pts.len() {
                            pts[n] = gif_set_xyz(
                                (xi + (i << 4) + 32768) as u64,
                                (yi + 32768) as u64,
                                z as u64,
                            );
                            n += 1;
                        }
                        px = 1;
                    } else {
                        if self.bold && px != 0 && n < pts.len() {
                            pts[n] = gif_set_xyz(
                                (xi + (i << 4) + 32768) as u64,
                                (yi + 32768) as u64,
                                z as u64,
                            );
                            n += 1;
                        }
                        px = 0;
                    }
                    mask >>= 1;
                    i += 1;
                }
                if self.bold && px != 0 && n < pts.len() {
                    pts[n] = gif_set_xyz(
                        (xi + (i << 4) + 32768) as u64,
                        (yi + 32768) as u64,
                        z as u64,
                    );
                    n += 1;
                }
                col_byte += 1;
            }
            row += 1;
        }
        if n > 0 {
            let prim = gif_set_prim(0, 0, 0, 0, 1, 0, 0, 0, 0);
            let color = gif_set_rgbaq(
                rgba[0] as u64,
                rgba[1] as u64,
                rgba[2] as u64,
                rgba[3] as u64,
                0x3f80_0000,
            );
            packet.prim_points(prim, color, &pts[..n]);
        }
    }

    /// `fontx_print_ascii` (JIS X 201 bytes; 0xA1..0xDF route
    /// to the same single-byte font like upstream).
    pub fn print_ascii(
        &self,
        packet: &mut Packet,
        s: &[u8],
        alignment: i32,
        x: f32,
        y: f32,
        z: i32,
        rgba: [u8; 4],
    ) {
        let w = self.width as f32;
        let h = self.height as f32;
        let wm = self.w_margin as f32;
        let hm = self.h_margin as f32;
        let mut line_num = [0i32; 100];
        let mut x_orig = [0f32; 100];
        let mut line = 0usize;
        let length = s.len() as i32;
        match alignment {
            RIGHT_ALIGN | CENTER_ALIGN => {
                let mut i = 0i32;
                while i < length {
                    while s[i as usize] == b'\t' || s[i as usize] == b'\n' {
                        if s[i as usize] == b'\t' && line < 100 {
                            line_num[line] += 4;
                        }
                        if s[i as usize] == b'\n' {
                            let base = x - line_num[line] as f32 * (w + wm);
                            x_orig[line] = if alignment == CENTER_ALIGN {
                                x - (line_num[line] as f32 * (w + wm)) / 2.0
                            } else {
                                base
                            };
                            line += 1;
                            if line < 100 {
                                line_num[line] = 0;
                            }
                        }
                        i += 1;
                        if i >= length {
                            break;
                        }
                    }
                    if i < length && line < 100 {
                        line_num[line] += 1;
                    }
                    if i == length - 1 && line < 100 {
                        x_orig[line] = if alignment == CENTER_ALIGN {
                            x - (line_num[line] as f32 * (w + wm)) / 2.0
                        } else {
                            x - line_num[line] as f32 * (w + wm)
                        };
                        line += 1;
                    }
                    i += 1;
                }
            }
            _ => {
                let mut i = 0i32;
                while i < length {
                    while s[i as usize] == b'\t' || s[i as usize] == b'\n' {
                        if s[i as usize] == b'\n' && line < 100 {
                            x_orig[line] = x;
                            line += 1;
                            if line < 100 {
                                line_num[line] = 0;
                            }
                        }
                        i += 1;
                        if i >= length {
                            break;
                        }
                    }
                    if i == length - 1 && line < 100 {
                        x_orig[line] = x;
                        line += 1;
                    }
                    i += 1;
                }
            }
        }
        let mut line = 0usize;
        let mut vx = x_orig[0];
        let mut vy = y;
        let mut j = 0i32;
        while j < length {
            while s[j as usize] == b'\n' || s[j as usize] == b'\t' {
                if s[j as usize] == b'\n' {
                    line += 1;
                    vy += h + hm;
                    vx = if line < 100 { x_orig[line] } else { x };
                }
                if s[j as usize] == b'\t' {
                    vx += w * 5.0;
                }
                j += 1;
                if j >= length {
                    break;
                }
            }
            if j < length {
                let b = s[j as usize];
                if b < 0x80 || (0xA1..=0xDF).contains(&b) {
                    self.draw_char_points(packet, b as u16, vx, vy, z, rgba);
                }
            }
            vx += w + wm;
            j += 1;
        }
    }

    /// `fontx_print_sjis`: ASCII/JIS X 201 halfwidth via
    /// `ascii`, SJIS double-byte pairs via `kanji`.
    pub fn print_sjis(
        ascii: &FontX,
        kanji: &FontX,
        packet: &mut Packet,
        s: &[u8],
        alignment: i32,
        x: f32,
        y: f32,
        z: i32,
        rgba: [u8; 4],
    ) {
        let hw = ascii.width as f32;
        let fw = kanji.width as f32;
        let h = kanji.height as f32;
        let wm = kanji.w_margin as f32;
        let hm = kanji.h_margin as f32;
        let mut halfwidth = [0i32; 100];
        let mut fullwidth = [0i32; 100];
        let mut x_orig = [0f32; 100];
        let mut line = 0usize;
        let length = s.len() as i32;
        match alignment {
            RIGHT_ALIGN | CENTER_ALIGN => {
                let mut i = 0i32;
                while i < length {
                    while s[i as usize] == b'\t' || s[i as usize] == b'\n' {
                        if s[i as usize] == b'\t' && line < 100 {
                            halfwidth[line] += 4;
                        }
                        if s[i as usize] == b'\n' && line < 100 {
                            let total = halfwidth[line] as f32 * (hw + wm)
                                + fullwidth[line] as f32 * (fw + wm);
                            x_orig[line] = if alignment == CENTER_ALIGN {
                                x - total / 2.0
                            } else {
                                x - total
                            };
                            line += 1;
                            if line < 100 {
                                halfwidth[line] = 0;
                                fullwidth[line] = 0;
                            }
                        }
                        i += 1;
                        if i >= length {
                            break;
                        }
                    }
                    if i < length && line < 100 {
                        let b = s[i as usize];
                        if b < 0x80 || (0xA1..=0xDF).contains(&b) {
                            halfwidth[line] += 1;
                        } else if (0x81..=0x9F).contains(&b) || (0xE0..=0xEF).contains(&b) {
                            fullwidth[line] += 1;
                        }
                    }
                    if i == length - 1 && line < 100 {
                        let total = halfwidth[line] as f32 * (hw + wm)
                            + fullwidth[line] as f32 * (fw + wm);
                        x_orig[line] = if alignment == CENTER_ALIGN {
                            x - total / 2.0
                        } else {
                            x - total
                        };
                        line += 1;
                    }
                    i += 1;
                }
            }
            _ => {
                let mut i = 0i32;
                while i < length {
                    while s[i as usize] == b'\t' || s[i as usize] == b'\n' {
                        if s[i as usize] == b'\t' && line < 100 {
                            halfwidth[line] += 4;
                        }
                        if s[i as usize] == b'\n' && line < 100 {
                            x_orig[line] = x;
                            line += 1;
                            if line < 100 {
                                halfwidth[line] = 0;
                                fullwidth[line] = 0;
                            }
                        }
                        i += 1;
                        if i >= length {
                            break;
                        }
                    }
                    if i == length - 1 && line < 100 {
                        x_orig[line] = x;
                        line += 1;
                    }
                    i += 1;
                }
            }
        }
        let mut line = 0usize;
        let mut vx = x_orig[0];
        let mut vy = y;
        let mut j = 0i32;
        while j < length {
            while s[j as usize] == b'\n' || s[j as usize] == b'\t' {
                if s[j as usize] == b'\n' {
                    line += 1;
                    vy += h + hm;
                    vx = if line < 100 { x_orig[line] } else { x };
                }
                if s[j as usize] == b'\t' {
                    vx += hw * 5.0;
                }
                j += 1;
                if j >= length {
                    break;
                }
            }
            if j < length {
                let b = s[j as usize];
                if b < 0x80 || (0xA1..=0xDF).contains(&b) {
                    ascii.draw_char_points(packet, b as u16, vx, vy, z, rgba);
                    vx += hw + wm;
                } else if (0x81..=0x9F).contains(&b) || (0xE0..=0xEF).contains(&b) {
                    let hi = b as u16;
                    j += 1;
                    let lo = if j < length { s[j as usize] as u16 } else { 0 };
                    kanji.draw_char_points(packet, (hi << 8) | lo, vx, vy, z, rgba);
                    vx += fw + wm;
                } else {
                    vx += fw + wm;
                }
            }
            j += 1;
        }
    }
}
