//! FontStudio fonts (`ee/font/src/fsfont.c` port): `.ini`
//! texture-map parsing (`fontstudio_parse_ini`), UTF-8 decode
//! to FontStudio indices, and fixed-UV sprite string printing
//! with alignment (`fontstudio_print_string`).
//!
//! Transliterated from upstream (Academic Free License 2.0).
//! Deviations (documented): the charmap/chardata tables and
//! the cached ini text live in bounded statics (4096 chars /
//! 128 KiB ini) instead of `malloc`; `parse_ini` works on a
//! `&[u8]` with strtok-equivalent tokenization over the slice
//! (upstream mutates a NUL-terminated buffer); a character
//! missing from the charmap is skipped with a space advance
//! instead of indexing `chardata[0xFFFD]` out of bounds; the
//! trailing-whitespace overrun in `convert_to_index` is
//! bounds-checked; sprite UVs go through the same fixed-UV
//! REGLIST encoding upstream uses (`GIF_SET_UV`).

use crate::fontx::{CENTER_ALIGN, LEFT_ALIGN, RIGHT_ALIGN};
use crate::packet::{gif_set_prim, gif_set_rgbaq, gif_set_xyz, Packet};
use prussia_fileio::{FileIo, O_RDONLY};

/// Maximum FontStudio characters held at once.
pub const MAX_CHARS: usize = 4096;
/// Cached ini text capacity in bytes.
pub const INI_CAP: usize = 128 * 1024;

/// `inidata_t` (16 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IniData {
    /// Left bearing (signed char upstream).
    pub a: i8,
    /// Advance part 1.
    pub b: i8,
    /// Advance part 2.
    pub c: i8,
    /// Origin X.
    pub ox: i8,
    /// Origin Y.
    pub oy: i8,
    /// Glyph width.
    pub width: i8,
    /// Glyph height.
    pub height: i8,
    /// Texture U1 (12.4 fixed).
    pub u1: u16,
    /// Texture V1 (12.4 fixed).
    pub v1: u16,
    /// Texture U2 (12.4 fixed).
    pub u2: u16,
    /// Texture V2 (12.4 fixed).
    pub v2: u16,
}

const _: () = assert!(core::mem::size_of::<IniData>() == 16);

#[repr(C, align(16))]
struct CharMapBuf([u16; MAX_CHARS]);
#[repr(C, align(16))]
struct CharDataBuf([IniData; MAX_CHARS]);
#[repr(C, align(16))]
struct IniBuf([u8; INI_CAP]);

static mut FS_CHARMAP: CharMapBuf = CharMapBuf([0; MAX_CHARS]);
static mut FS_CHARDATA: CharDataBuf = CharDataBuf([IniData {
    a: 0,
    b: 0,
    c: 0,
    ox: 0,
    oy: 0,
    width: 0,
    height: 0,
    u1: 0,
    v1: 0,
    u2: 0,
    v2: 0,
}; MAX_CHARS]);
static mut FS_INI: IniBuf = IniBuf([0; INI_CAP]);

/// A parsed FontStudio font (`fsfont_t` equivalent; tables are
/// windows into the statics above).
pub struct FsFont {
    /// Glyph scale (1.0 = authored size).
    pub scale: f32,
    /// Nominal character height (init argument).
    pub height: i8,
    /// Unicode codepoints in charmap order.
    pub charmap: &'static [u16],
    /// Total characters.
    pub totalchars: i32,
    /// Space advance in pixels (before scale).
    pub spacewidth: i32,
    /// Per-character metrics/UVs.
    pub chardata: &'static [IniData],
}

fn charmap_buf() -> &'static mut [u16] {
    unsafe { &mut (*core::ptr::addr_of_mut!(FS_CHARMAP)).0 }
}
fn chardata_buf() -> &'static mut [IniData] {
    unsafe { &mut (*core::ptr::addr_of_mut!(FS_CHARDATA)).0 }
}

/// strtok-equivalent cursor over `=` (skips leading delimiters).
struct Strtok<'a> {
    rest: &'a [u8],
}

impl<'a> Strtok<'a> {
    fn next(&mut self) -> Option<&'a [u8]> {
        let mut start = 0usize;
        while start < self.rest.len() && self.rest[start] == b'=' {
            start += 1;
        }
        if start >= self.rest.len() {
            self.rest = &[];
            return None;
        }
        let mut end = start;
        while end < self.rest.len() && self.rest[end] != b'=' {
            end += 1;
        }
        let tok = &self.rest[start..end];
        self.rest = if end < self.rest.len() {
            &self.rest[end + 1..]
        } else {
            &[]
        };
        Some(tok)
    }
}

fn strtol_prefix(tok: &[u8]) -> i64 {
    let mut i = 0usize;
    let mut neg = false;
    while i < tok.len() && (tok[i] == b' ' || tok[i] == b'\t' || tok[i] == b'\n' || tok[i] == b'\r') {
        i += 1;
    }
    if i < tok.len() && (tok[i] == b'-' || tok[i] == b'+') {
        neg = tok[i] == b'-';
        i += 1;
    }
    let mut val: i64 = 0;
    let mut any = false;
    while i < tok.len() && tok[i].is_ascii_digit() {
        val = val * 10 + (tok[i] - b'0') as i64;
        any = true;
        i += 1;
    }
    if !any {
        0
    } else if neg {
        -val
    } else {
        val
    }
}

fn strtod_prefix(tok: &[u8]) -> f32 {
    let mut i = 0usize;
    let mut neg = false;
    while i < tok.len() && (tok[i] == b' ' || tok[i] == b'\t' || tok[i] == b'\n' || tok[i] == b'\r') {
        i += 1;
    }
    if i < tok.len() && (tok[i] == b'-' || tok[i] == b'+') {
        neg = tok[i] == b'-';
        i += 1;
    }
    let mut val: f32 = 0.0;
    let mut frac_scale: f32 = 0.1;
    let mut in_frac = false;
    while i < tok.len() {
        let c = tok[i];
        if c == b'.' {
            in_frac = true;
            i += 1;
            continue;
        }
        if !c.is_ascii_digit() {
            break;
        }
        if in_frac {
            val += (c - b'0') as f32 * frac_scale;
            frac_scale *= 0.1;
        } else {
            val = val * 10.0 + (c - b'0') as f32;
        }
        i += 1;
    }
    // Exponent part (strtod semantics; ini files rarely use it).
    if i < tok.len() && (tok[i] == b'e' || tok[i] == b'E') {
        let mut j = i + 1;
        let mut eneg = false;
        if j < tok.len() && (tok[j] == b'-' || tok[j] == b'+') {
            eneg = tok[j] == b'-';
            j += 1;
        }
        let mut exp: i32 = 0;
        let mut any = false;
        while j < tok.len() && tok[j].is_ascii_digit() {
            exp = exp * 10 + (tok[j] - b'0') as i32;
            any = true;
            j += 1;
        }
        if any {
            let mut m: f32 = 1.0;
            let mut k = 0;
            while k < exp {
                m *= 10.0;
                k += 1;
            }
            val = if eneg { val / m } else { val * m };
        }
    }
    if neg {
        -val
    } else {
        val
    }
}

fn ftoi4(x: f32) -> u16 {
    (x * 16.0) as i32 as u16
}

impl FsFont {
    /// `fontstudio_init`.
    pub fn init(char_height: i8) -> FsFont {
        FsFont {
            scale: 1.0,
            height: char_height,
            charmap: &[],
            totalchars: 0,
            spacewidth: 0,
            chardata: &[],
        }
    }

    /// `fontstudio_parse_ini`: token order per upstream —
    /// label, totalchars, spacewidth, then per character
    /// Char/A/B/C/ox/oy/Wid/Hgt/X1/Y1/X2/Y2 by `=` tokens.
    pub fn parse_ini(
        &mut self,
        ini: &[u8],
        tex_width: f32,
        tex_height: f32,
    ) -> Result<(), prussia_sif::SifError> {
        let mut tk = Strtok { rest: ini };
        let err = || prussia_sif::SifError(-1);
        let first = tk.next().ok_or_else(err)?;
        let _ = first;
        let total_tok = tk.next().ok_or_else(err)?;
        let total = strtol_prefix(total_tok);
        if total < 0 || total as usize > MAX_CHARS {
            self.charmap = &[];
            self.chardata = &[];
            self.totalchars = 0;
            return Err(err());
        }
        self.totalchars = total as i32;
        let space_tok = tk.next().ok_or_else(err)?;
        self.spacewidth = strtol_prefix(space_tok) as i32;

        let charmap = charmap_buf();
        let chardata = chardata_buf();
        for v in charmap[..total as usize].iter_mut() {
            *v = 0;
        }
        for v in chardata[..total as usize].iter_mut() {
            *v = IniData::default();
        }

        let mut i = 0usize;
        while i < total as usize {
            // Consecutive value tokens (see module trace): the
            // upstream strtok dance consumes exactly one token
            // per field after the initial discard.
            let code = tk.next().ok_or_else(err)?;
            charmap[i] = strtol_prefix(code) as u16;
            let read_i8 = |tk: &mut Strtok| -> Result<i8, prussia_sif::SifError> {
                let t = tk.next().ok_or_else(err)?;
                Ok(strtol_prefix(t) as i8)
            };
            let read_f = |tk: &mut Strtok, tex: f32| -> Result<u16, prussia_sif::SifError> {
                let t = tk.next().ok_or_else(err)?;
                Ok(ftoi4(strtod_prefix(t) * tex))
            };
            chardata[i].a = read_i8(&mut tk)?;
            chardata[i].b = read_i8(&mut tk)?;
            chardata[i].c = read_i8(&mut tk)?;
            chardata[i].ox = read_i8(&mut tk)?;
            chardata[i].oy = read_i8(&mut tk)?;
            chardata[i].width = read_i8(&mut tk)?;
            chardata[i].height = read_i8(&mut tk)?;
            chardata[i].u1 = read_f(&mut tk, tex_width)?;
            chardata[i].v1 = read_f(&mut tk, tex_height)?;
            chardata[i].u2 = read_f(&mut tk, tex_width)?;
            chardata[i].v2 = read_f(&mut tk, tex_height)?;
            i += 1;
        }

        let n = total as usize;
        self.charmap = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(FS_CHARMAP)).0) as *const u16, n) };
        self.chardata = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(FS_CHARDATA)).0) as *const IniData, n) };
        Ok(())
    }

    /// `fontstudio_load_ini`: read a whole ini file into the
    /// static cache; returns its byte length. Pair with
    /// `parse_ini` over `ini_text(..)`.
    pub fn load_ini_file(
        io: &FileIo,
        path: &str,
    ) -> Result<usize, prussia_sif::SifError> {
        let buf = unsafe { &mut (*core::ptr::addr_of_mut!(FS_INI)).0 };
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

    /// The cached ini text from `load_ini_file`.
    pub fn ini_text(len: usize) -> &'static [u8] {
        let n = if len > INI_CAP { INI_CAP } else { len };
        unsafe { core::slice::from_raw_parts(core::ptr::addr_of!((*core::ptr::addr_of!(FS_INI)).0) as *const u8, n) }
    }

    /// `fontstudio_unload_ini`.
    pub fn unload_ini(&mut self) {
        self.charmap = &[];
        self.chardata = &[];
        self.totalchars = 0;
    }

    /// `fontstudio_free` equivalent (tables are static; just
    /// drops this handle's references).
    pub fn free(&mut self) {
        self.unload_ini();
    }

    fn get_char_index(&self, c: u16) -> Option<u16> {
        let mut i = 0usize;
        while i < self.charmap.len() {
            if self.charmap[i] == c {
                return Some(i as u16);
            }
            i += 1;
        }
        None
    }

    /// `fontstudio_print_string`: UTF-8 bytes to fixed-UV
    /// sprites with LEFT/CENTER/RIGHT alignment.
    pub fn print_string(
        &self,
        packet: &mut Packet,
        s: &[u8],
        alignment: i32,
        x: f32,
        y: f32,
        z: i32,
        rgba: [u8; 4],
    ) {
        // decode_unicode (upstream semantics incl. quirks).
        let mut utf8: [u16; 2048] = [0; 2048];
        let mut length = 0usize;
        {
            let mut i = 0usize;
            let mut j = 0usize;
            while i < s.len() {
                let b = s[i];
                if b < 0x80 && j < utf8.len() {
                    utf8[j] = b as u16;
                    j += 1;
                }
                if b > 0xC1 {
                    if b < 0xE0 {
                        if j < utf8.len() {
                            let mut v = ((b & 0x1F) as u16) << 6;
                            i += 1;
                            if i < s.len() {
                                v += (s[i] & 0x3F) as u16;
                            }
                            utf8[j] = v;
                            j += 1;
                        } else {
                            i += 1;
                        }
                    } else if b < 0xF0 {
                        if j < utf8.len() {
                            let mut v = ((b & 0xF) as u16) << 12;
                            i += 1;
                            if i < s.len() {
                                v += ((s[i] & 0x3F) as u16) << 6;
                            }
                            i += 1;
                            if i < s.len() {
                                v += (s[i] & 0x3F) as u16;
                            }
                            utf8[j] = v;
                            j += 1;
                        } else {
                            i += 2;
                        }
                    } else if b < 0xF5 {
                        // Up to U+FFFF only: skip the sequence.
                        i += 3;
                    }
                }
                i += 1;
            }
            length = j;
        }

        // convert_to_index (bounds-checked deviation).
        {
            let mut i = 0usize;
            while i < length {
                while i < length && (utf8[i] == b'\n' as u16 || utf8[i] == b'\t' as u16 || utf8[i] == b' ' as u16) {
                    i += 1;
                }
                if i >= length {
                    break;
                }
                utf8[i] = self.get_char_index(utf8[i]).unwrap_or(0xFFFD);
                i += 1;
            }
        }

        let mut line_num = [0f32; 100];
        let mut x_orig = [0f32; 100];
        let mut line = 0usize;
        match alignment {
            RIGHT_ALIGN | CENTER_ALIGN => {
                let mut i = 0i32;
                while i < length as i32 {
                    while utf8[i as usize] == b'\t' as u16
                        || utf8[i as usize] == b'\n' as u16
                        || utf8[i as usize] == b' ' as u16
                    {
                        if utf8[i as usize] == b'\n' as u16 && line < 100 {
                            x_orig[line] = x - line_num[line] * self.scale
                                * if alignment == CENTER_ALIGN { 0.5 } else { 1.0 };
                            line += 1;
                            if line < 100 {
                                line_num[line] = 0.0;
                            }
                        }
                        if utf8[i as usize] == b'\t' as u16 && line < 100 {
                            line_num[line] += (self.spacewidth * 4) as f32;
                        }
                        if utf8[i as usize] == b' ' as u16 && line < 100 {
                            line_num[line] += self.spacewidth as f32;
                        }
                        i += 1;
                        if i >= length as i32 {
                            break;
                        }
                    }
                    if i < length as i32 && line < 100 {
                        let cur = utf8[i as usize] as usize;
                        if cur < self.chardata.len() {
                            let cd = &self.chardata[cur];
                            line_num[line] += (cd.a as i32 + cd.b as i32 + cd.c as i32) as f32;
                        }
                    }
                    if i == length as i32 - 1 && line < 100 {
                        x_orig[line] = x - line_num[line] * self.scale
                            * if alignment == CENTER_ALIGN { 0.5 } else { 1.0 };
                        line += 1;
                    }
                    i += 1;
                }
            }
            _ => {
                let mut i = 0i32;
                while i < length as i32 {
                    while utf8[i as usize] == b'\t' as u16 || utf8[i as usize] == b'\n' as u16 {
                        if utf8[i as usize] == b'\n' as u16 && line < 100 {
                            x_orig[line] = x;
                            line += 1;
                            if line < 100 {
                                line_num[line] = 0.0;
                            }
                        }
                        i += 1;
                        if i >= length as i32 {
                            break;
                        }
                    }
                    if i == length as i32 - 1 && line < 100 {
                        x_orig[line] = x;
                        line += 1;
                    }
                    i += 1;
                }
            }
        }

        let prim = gif_set_prim(6, 0, 1, 0, 1, 0, 1, 0, 0);
        let color = gif_set_rgbaq(
            rgba[0] as u64,
            rgba[1] as u64,
            rgba[2] as u64,
            rgba[3] as u64,
            0x3f80_0000,
        );
        let mut line = 0usize;
        let mut vx = x_orig[0];
        let mut vy = y;
        let mut j = 0i32;
        while j < length as i32 {
            while utf8[j as usize] == b'\n' as u16
                || utf8[j as usize] == b'\t' as u16
                || utf8[j as usize] == b' ' as u16
            {
                if utf8[j as usize] == b'\n' as u16 {
                    line += 1;
                    vy += self.height as f32 * self.scale;
                    vx = if line < 100 { x_orig[line] } else { x };
                }
                if utf8[j as usize] == b'\t' as u16 {
                    vx += self.spacewidth as f32 * self.scale * 4.0;
                }
                if utf8[j as usize] == b' ' as u16 {
                    vx += self.spacewidth as f32 * self.scale;
                }
                j += 1;
                if j >= length as i32 {
                    break;
                }
            }
            if j < length as i32 {
                let idx = utf8[j as usize] as usize;
                if idx < self.chardata.len() {
                    let cd = self.chardata[idx];
                    vx += cd.a as f32 * self.scale;
                    let x0 = (vx * 16.0) as i32;
                    let y0 = (vy * 16.0) as i32;
                    let x1 = x0 + ((cd.width as f32 * self.scale) * 16.0) as i32;
                    let y1 = y0 + ((cd.height as f32 * self.scale) * 16.0) as i32;
                    // Upstream ±9 (12.4) sprite inset/outset.
                    let sts = [
                        ((cd.u1 as u64) & 0x3FFF) | (((cd.v1 as u64) & 0x3FFF) << 16),
                        ((cd.u2 as u64) & 0x3FFF) | (((cd.v2 as u64) & 0x3FFF) << 16),
                    ];
                    let xyzs = [
                        gif_set_xyz((x0 + 32759) as u64, (y0 + 32759) as u64, z as u64),
                        gif_set_xyz((x1 + 32777) as u64, (y1 + 32777) as u64, z as u64),
                    ];
                    packet.prim_sprites_uv12(prim, color, &sts, &xyzs);
                    vx += cd.b as f32 * self.scale + cd.c as f32 * self.scale;
                } else {
                    vx += self.spacewidth as f32 * self.scale;
                }
            }
            j += 1;
        }
        let _ = LEFT_ALIGN;
    }
}
