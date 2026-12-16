//! `graph_config` mode-string helpers (`ee/graph/src/graph_config.c`).
//!
//! Transliteration notes (upstream bugs):
//! - `graph_make_config` overwrites the output buffer with
//!   `strcpy`/`sprintf` for every field instead of appending, so
//!   the produced string collapses to just `"<y>:"`. Preserved
//!   verbatim (see [`make_config`]); consequently `get_config`
//!   output cannot round-trip through `set_config` upstream
//!   either (it parses defaults) — same here.
//! - `graph_set_config` parses the x/y tokens but never uses
//!   them (upstream comments them out); preserved.
//!
//! Documented deviations (functional fixes, upstream behaviour
//! is unusable):
//! - `graph_load_config` upstream requires `fread` to return
//!   exactly 512 bytes or fails with `-EIO`; here any successful
//!   read length is accepted and parsed.
//! - `graph_save_config` upstream has an inverted `fwrite`
//!   check: a successful write returns `-EIO` and leaks the
//!   `FILE*` unclosed. Here a full write returns 0.
//! - File I/O goes through `prussia_fileio` instead of stdio
//!   `FILE*` (same EE fileio backend; error returns keep the
//!   upstream `-ENOENT`/`-EIO` codes).
//! - Mode AUTO (index 0) resolves via `VideoMode::for_console()`
//!   instead of upstream's `SetGsCrt(mode=0)` row.
//!
//! The upstream API is global-state based (`graph_set_mode`
//! reprograms the one display); here the functions take the
//! [`Display`] they operate on.

use crate::display::{Display, VideoMode};

/// `GRAPH_MODE_AUTO`.
pub const MODE_AUTO: u32 = 0;
/// `GRAPH_MODE_NTSC`.
pub const MODE_NTSC: u32 = 1;
/// `GRAPH_MODE_PAL`.
pub const MODE_PAL: u32 = 2;
/// `GRAPH_MODE_HDTV_480P`.
pub const MODE_HDTV_480P: u32 = 3;
/// `GRAPH_MODE_HDTV_576P`.
pub const MODE_HDTV_576P: u32 = 4;
/// `GRAPH_MODE_HDTV_720P`.
pub const MODE_HDTV_720P: u32 = 5;
/// `GRAPH_MODE_HDTV_1080I`.
pub const MODE_HDTV_1080I: u32 = 6;
/// `GRAPH_MODE_VGA_640_60`.
pub const MODE_VGA_640_60: u32 = 7;
/// `GRAPH_MODE_VGA_640_72`.
pub const MODE_VGA_640_72: u32 = 8;
/// `GRAPH_MODE_VGA_640_75`.
pub const MODE_VGA_640_75: u32 = 9;
/// `GRAPH_MODE_VGA_640_85`.
pub const MODE_VGA_640_85: u32 = 10;
/// `GRAPH_MODE_VGA_800_56`.
pub const MODE_VGA_800_56: u32 = 11;
/// `GRAPH_MODE_VGA_800_60`.
pub const MODE_VGA_800_60: u32 = 12;
/// `GRAPH_MODE_VGA_800_72`.
pub const MODE_VGA_800_72: u32 = 13;
/// `GRAPH_MODE_VGA_800_75`.
pub const MODE_VGA_800_75: u32 = 14;
/// `GRAPH_MODE_VGA_800_85`.
pub const MODE_VGA_800_85: u32 = 15;
/// `GRAPH_MODE_VGA_1024_60`.
pub const MODE_VGA_1024_60: u32 = 16;
/// `GRAPH_MODE_VGA_1024_70` (upstream string name for the 0x3C row).
pub const MODE_VGA_1024_70: u32 = 17;
/// `GRAPH_MODE_VGA_1024_75`.
pub const MODE_VGA_1024_75: u32 = 18;
/// `GRAPH_MODE_VGA_1024_85`.
pub const MODE_VGA_1024_85: u32 = 19;
/// `GRAPH_MODE_VGA_1280_60`.
pub const MODE_VGA_1280_60: u32 = 20;
/// `GRAPH_MODE_VGA_1280_75`.
pub const MODE_VGA_1280_75: u32 = 21;

/// `GRAPH_MODE_NONINTERLACED`.
pub const MODE_NONINTERLACED: u32 = 0;
/// `GRAPH_MODE_INTERLACED`.
pub const MODE_INTERLACED: u32 = 1;
/// `GRAPH_MODE_FIELD`.
pub const MODE_FIELD: u32 = 0;
/// `GRAPH_MODE_FRAME`.
pub const MODE_FRAME: u32 = 1;
/// `GRAPH_DISABLE`.
pub const GRAPH_DISABLE: u32 = 0;
/// `GRAPH_ENABLE`.
pub const GRAPH_ENABLE: u32 = 1;

fn mode_name(mode: u32) -> &'static str {
    match mode {
        MODE_NTSC => "GRAPH_MODE_NTSC:",
        MODE_PAL => "GRAPH_MODE_PAL:",
        MODE_HDTV_480P => "GRAPH_MODE_HDTV_480P:",
        MODE_HDTV_576P => "GRAPH_MODE_HDTV_576P:",
        MODE_HDTV_720P => "GRAPH_MODE_HDTV_720P:",
        MODE_HDTV_1080I => "GRAPH_MODE_HDTV_1080I:",
        MODE_VGA_640_60 => "GRAPH_MODE_VGA_640_60:",
        MODE_VGA_640_72 => "GRAPH_MODE_VGA_640_72:",
        MODE_VGA_640_75 => "GRAPH_MODE_VGA_640_75:",
        MODE_VGA_640_85 => "GRAPH_MODE_VGA_640_85:",
        MODE_VGA_800_56 => "GRAPH_MODE_VGA_800_56:",
        MODE_VGA_800_60 => "GRAPH_MODE_VGA_800_60:",
        MODE_VGA_800_72 => "GRAPH_MODE_VGA_800_72:",
        MODE_VGA_800_75 => "GRAPH_MODE_VGA_800_75:",
        MODE_VGA_800_85 => "GRAPH_MODE_VGA_800_85:",
        MODE_VGA_1024_60 => "GRAPH_MODE_VGA_1024_60:",
        MODE_VGA_1024_70 => "GRAPH_MODE_VGA_1024_70:",
        MODE_VGA_1024_75 => "GRAPH_MODE_VGA_1024_75:",
        MODE_VGA_1024_85 => "GRAPH_MODE_VGA_1024_85:",
        MODE_VGA_1280_60 => "GRAPH_MODE_VGA_1280_60:",
        MODE_VGA_1280_75 => "GRAPH_MODE_VGA_1280_75:",
        _ => "GRAPH_MODE_AUTO:",
    }
}

/// `strcpy(config, s)` at the buffer head (upstream bug: every
/// field overwrites the previous one).
fn strcpy_head(config: &mut [u8], s: &str) {
    let bytes = s.as_bytes();
    let n = core::cmp::min(bytes.len(), config.len().saturating_sub(1));
    config[..n].copy_from_slice(&bytes[..n]);
    if !config.is_empty() {
        config[n] = 0;
    }
}

/// `sprintf(config, "%d:", v)` at the buffer head.
fn sprintf_int_head(config: &mut [u8], v: i32) {
    let mut buf = [0u8; 16];
    let s = format_int(v, &mut buf);
    strcpy_head(config, s);
}

fn format_int(v: i32, buf: &mut [u8; 16]) -> &str {
    let mut n = v.unsigned_abs();
    let mut i = buf.len();
    i -= 1;
    buf[i] = b':';
    loop {
        i -= 1;
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    if v < 0 {
        i -= 1;
        buf[i] = b'-';
    }
    core::str::from_utf8(&buf[i..]).unwrap_or("")
}

/// `graph_make_config`: build the config string for the given
/// mode fields. Returns 0. **Upstream bug preserved**: each
/// field is written with `strcpy` at the buffer head (not
/// appended), so the result is always just `"<y>:"`.
pub fn make_config(
    mode: u32,
    interlace: u32,
    ffmd: u32,
    x: i32,
    y: i32,
    flicker_filter: u32,
    config: &mut [u8],
) -> i32 {
    strcpy_head(config, mode_name(mode));
    if interlace == MODE_NONINTERLACED {
        strcpy_head(config, "GRAPH_MODE_NONINTERLACED:");
    } else {
        strcpy_head(config, "GRAPH_MODE_INTERLACED:");
    }
    if ffmd == MODE_FRAME {
        strcpy_head(config, "GRAPH_MODE_FRAME:");
    } else {
        strcpy_head(config, "GRAPH_MODE_FIELD:");
    }
    if flicker_filter == GRAPH_ENABLE {
        strcpy_head(config, "GRAPH_ENABLE:");
    } else {
        strcpy_head(config, "GRAPH_DISABLE:");
    }
    sprintf_int_head(config, x);
    sprintf_int_head(config, y);
    0
}

/// `graph_get_config`: config string of `display`'s current mode.
pub fn get_config(display: &Display, config: &mut [u8]) -> i32 {
    make_config(
        display.mode_index(),
        display.is_interlaced() as u32,
        display.is_frame_mode() as u32,
        display.screen_x(),
        display.screen_y(),
        display.flicker_filter_enabled() as u32,
        config,
    )
}

fn video_mode_from_index(mode: u32) -> VideoMode {
    match mode {
        MODE_NTSC => VideoMode::NTSC,
        MODE_PAL => VideoMode::PAL,
        MODE_HDTV_480P => VideoMode::HDTV_480P,
        MODE_HDTV_576P => VideoMode::HDTV_576P,
        MODE_HDTV_720P => VideoMode::HDTV_720P,
        MODE_HDTV_1080I => VideoMode::HDTV_1080I,
        MODE_VGA_640_60 => VideoMode::VGA_640_60,
        MODE_VGA_640_72 => VideoMode::VGA_640_72,
        MODE_VGA_640_75 => VideoMode::VGA_640_75,
        MODE_VGA_640_85 => VideoMode::VGA_640_85,
        MODE_VGA_800_56 => VideoMode::VGA_800_56,
        MODE_VGA_800_60 => VideoMode::VGA_800_60,
        MODE_VGA_800_72 => VideoMode::VGA_800_72,
        MODE_VGA_800_75 => VideoMode::VGA_800_75,
        MODE_VGA_800_85 => VideoMode::VGA_800_85,
        MODE_VGA_1024_60 => VideoMode::VGA_1024_60,
        // Upstream string "GRAPH_MODE_VGA_1024_70" = CRT code 0x3C.
        MODE_VGA_1024_70 => VideoMode::VGA_1024_72,
        MODE_VGA_1024_75 => VideoMode::VGA_1024_75,
        MODE_VGA_1024_85 => VideoMode::VGA_1024_85,
        MODE_VGA_1280_60 => VideoMode::VGA_1280_60,
        MODE_VGA_1280_75 => VideoMode::VGA_1280_75,
        _ => VideoMode::for_console(),
    }
}

fn parse_mode(tok: &[u8]) -> u32 {
    const NAMES: [&[u8]; 21] = [
        b"GRAPH_MODE_NTSC",
        b"GRAPH_MODE_PAL",
        b"GRAPH_MODE_HDTV_480P",
        b"GRAPH_MODE_HDTV_576P",
        b"GRAPH_MODE_HDTV_720P",
        b"GRAPH_MODE_HDTV_1080I",
        b"GRAPH_MODE_VGA_640_60",
        b"GRAPH_MODE_VGA_640_72",
        b"GRAPH_MODE_VGA_640_75",
        b"GRAPH_MODE_VGA_640_85",
        b"GRAPH_MODE_VGA_800_56",
        b"GRAPH_MODE_VGA_800_60",
        b"GRAPH_MODE_VGA_800_72",
        b"GRAPH_MODE_VGA_800_75",
        b"GRAPH_MODE_VGA_800_85",
        b"GRAPH_MODE_VGA_1024_60",
        b"GRAPH_MODE_VGA_1024_70",
        b"GRAPH_MODE_VGA_1024_75",
        b"GRAPH_MODE_VGA_1024_85",
        b"GRAPH_MODE_VGA_1280_60",
        b"GRAPH_MODE_VGA_1280_75",
    ];
    for (i, name) in NAMES.iter().enumerate() {
        if tok == *name {
            return i as u32 + 1;
        }
    }
    MODE_AUTO
}

/// `graph_set_config`: parse `mode:interlace:ffmd:filter:x:y:`
/// (strtok-style, empty fields skipped; missing/unknown fields
/// take upstream's else-branch defaults) and apply it via
/// [`Display::set_mode`]. x/y are parsed and ignored, as
/// upstream. Returns 0.
pub fn set_config(display: &mut Display, config: &[u8]) -> i32 {
    let end = config.iter().position(|&b| b == 0).unwrap_or(config.len());
    let mut tokens = config[..end].split(|&b| b == b':').filter(|t| !t.is_empty());
    let mode_tok = tokens.next().unwrap_or(b"");
    let mode = parse_mode(mode_tok);
    let interlace_tok = tokens.next().unwrap_or(b"");
    let interlace = if interlace_tok == b"GRAPH_MODE_NONINTERLACED" {
        MODE_NONINTERLACED
    } else {
        MODE_INTERLACED
    };
    let ffmd_tok = tokens.next().unwrap_or(b"");
    let ffmd = if ffmd_tok == b"GRAPH_MODE_FRAME" { MODE_FRAME } else { MODE_FIELD };
    let filter_tok = tokens.next().unwrap_or(b"");
    let mut flicker_filter = if filter_tok == b"GRAPH_DISABLE" { GRAPH_DISABLE } else { GRAPH_ENABLE };
    // x/y tokens follow; upstream parses and discards them.
    let _ = tokens.next();
    let _ = tokens.next();
    if interlace == MODE_NONINTERLACED {
        flicker_filter = GRAPH_DISABLE;
    }
    display.set_mode(
        interlace == MODE_INTERLACED,
        video_mode_from_index(mode),
        ffmd == MODE_FRAME,
        flicker_filter == GRAPH_ENABLE,
    );
    0
}

/// `graph_load_config`: read a config file and apply it.
/// Returns 0 on success, `-ENOENT` (-2) when the file cannot be
/// opened, `-EIO` (-5) on a zero-length/failed read.
/// Deviation: upstream requires exactly 512 bytes read.
pub fn load_config(display: &mut Display, filename: &str) -> i32 {
    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(_) => return -2,
    };
    let mut file = match io.open(filename, prussia_fileio::O_RDONLY) {
        Ok(f) => f,
        Err(_) => return -2,
    };
    let mut buf = [0u8; 512];
    match file.read(&mut buf) {
        Ok(0) => -5,
        Ok(n) => set_config(display, &buf[..n]),
        Err(_) => -5,
    }
}

/// `graph_save_config`: write `display`'s config string to a
/// file. Returns 0 on success, `-ENOENT` (-2) when the file
/// cannot be opened/created, `-EIO` (-5) on a short write.
/// Deviation: upstream returns `-EIO` on success (inverted
/// `fwrite` check) and leaks the file handle.
pub fn save_config(display: &Display, filename: &str) -> i32 {
    let mut buf = [0u8; 512];
    get_config(display, &mut buf);
    let len = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(_) => return -2,
    };
    let mut file = match io.open(filename, prussia_fileio::O_WRONLY | prussia_fileio::O_CREAT | prussia_fileio::O_TRUNC) {
        Ok(f) => f,
        Err(_) => return -2,
    };
    match file.write(&buf[..len]) {
        Ok(n) if n == len => 0,
        _ => -5,
    }
}
