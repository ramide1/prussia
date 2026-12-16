//! FontX2 + FontStudio sample: builds synthetic FONTX2 images
//! and a FontStudio ini in RAM, loads them through the new
//! `prussia_gs::fontx`/`fsfont` APIs, and prints aligned
//! strings (FontX point glyphs + SJIS double-byte, FontStudio
//! fixed-UV sprites). On PCSX2 the log markers are the
//! evidence; the glyphs render on the GS framebuffer.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::fontx::{FontX, CENTER_ALIGN, LEFT_ALIGN, RIGHT_ALIGN};
use prussia_gs::fsfont::FsFont;
use prussia_gs::{Display, GifSender, Packet};

#[repr(align(16))]
struct Img([u8; 8192]);
static mut ASCII_IMG: Img = Img([0; 8192]);
static mut KANJI_IMG: Img = Img([0; 8192]);

fn build_ascii_image() -> &'static [u8] {
    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(ASCII_IMG)).0 };
    for b in buf.iter_mut() {
        *b = 0;
    }
    buf[0..6].copy_from_slice(b"FONTX2");
    buf[7..11].copy_from_slice(b"TEST");
    buf[16] = 8;
    buf[17] = 15;
    buf[18] = 0;
    // Glyphs for 'A' (0x41), 'B' (0x42), ' ' handled as blank.
    let glyph_a: [u8; 15] = [
        0x18, 0x24, 0x42, 0x42, 0x7E, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x00, 0x00,
    ];
    let glyph_b: [u8; 15] = [
        0x7C, 0x42, 0x42, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x00, 0x00, 0x00,
    ];
    buf[17 + 0x41 * 15..17 + 0x41 * 15 + 15].copy_from_slice(&glyph_a);
    buf[17 + 0x42 * 15..17 + 0x42 * 15 + 15].copy_from_slice(&glyph_b);
    &buf[..17 + 256 * 15]
}

fn build_kanji_image() -> &'static [u8] {
    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(KANJI_IMG)).0 };
    for b in buf.iter_mut() {
        *b = 0;
    }
    buf[0..6].copy_from_slice(b"FONTX2");
    buf[7..11].copy_from_slice(b"TEST");
    buf[16] = 16;
    buf[17] = 15;
    buf[18] = 1;
    buf[19] = 1;
    // One table range: 0x82A0..0x82A0 at offset 20.
    buf[20] = 0xA0;
    buf[21] = 0x82;
    buf[22] = 0xA0;
    buf[23] = 0x82;
    // Glyph at offset 24: 15 rows x 2 bytes, checker-ish border.
    for r in 0..15usize {
        buf[24 + r * 2] = 0xFF;
        buf[24 + r * 2 + 1] = 0x81;
    }
    &buf[..24 + 30]
}

const TEST_INI: &[u8] = b"FONTSTUDIO=3=8=65=1=7=0=0=0=8=12=0=0=0.125=0.1875=66=1=7=0=0=0=8=12=0.125=0=0.25=0.1875=32=0=8=0=0=0=8=12=0=0=0.03125=0.1875";

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[fontx] start");

    let fb_addr = match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[fontx] FB ALLOC FAIL");
            prussia_kernel::exit(1);
        }
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 640,
        height: 512,
        psm: Psm::Ps32,
    };
    let _display = Display::init(fb, VideoMode::NTSC);
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };

    let ascii_img = build_ascii_image();
    let ascii = match FontX::load_from_memory(ascii_img, 0, 1, 1, true) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[fontx] ascii load err {:?}", e);
            prussia_kernel::exit(3);
        }
    };
    let kanji_img = build_kanji_image();
    let kanji = match FontX::load_from_memory(kanji_img, 1, 1, 1, false) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[fontx] kanji load err {:?}", e);
            prussia_kernel::exit(4);
        }
    };
    let _ = writeln!(
        out,
        "[fontx] loaded ascii {}x{} kanji {}x{} glyphA={:?}",
        ascii.width,
        ascii.height,
        kanji.width,
        kanji.height,
        ascii.get_char(b'A' as u16).map(|g| g.len())
    );

    let mut fs = FsFont::init(12);
    match fs.parse_ini(TEST_INI, 256.0, 256.0) {
        Ok(()) => {
            let _ = writeln!(
                out,
                "[fontx] fsfont parsed total={} space={} charmap0={}",
                fs.totalchars,
                fs.spacewidth,
                fs.charmap.first().copied().unwrap_or(0)
            );
        }
        Err(e) => {
            let _ = writeln!(out, "[fontx] fsfont parse err {:?}", e);
            prussia_kernel::exit(5);
        }
    }

    // Scene: black bg + four printed lines.
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.fill_rect(0, 0, 640, 512, 10, 10, 40);
    ascii.print_ascii(&mut packet, b"ABAB", LEFT_ALIGN, 20.0, 20.0, 0, [255, 255, 255, 128]);
    ascii.print_ascii(&mut packet, b"ABAB", CENTER_ALIGN, 320.0, 60.0, 0, [255, 220, 120, 128]);
    ascii.print_ascii(&mut packet, b"ABAB", RIGHT_ALIGN, 620.0, 100.0, 0, [120, 255, 160, 128]);
    FontX::print_sjis(
        &ascii,
        &kanji,
        &mut packet,
        b"A\x82\xa0B",
        LEFT_ALIGN,
        20.0,
        140.0,
        0,
        [255, 160, 200, 128],
    );
    fs.print_string(&mut packet, b"AB A", LEFT_ALIGN, 20.0, 200.0, 0, [180, 220, 255, 128]);
    fs.print_string(&mut packet, b"AB", CENTER_ALIGN, 320.0, 240.0, 0, [255, 255, 255, 128]);
    packet.finish();
    sender.send(&mut packet);
    let _ = _display;
    let _ = writeln!(out, "[fontx] scene sent OK");
    prussia_kernel::exit(0);
}
