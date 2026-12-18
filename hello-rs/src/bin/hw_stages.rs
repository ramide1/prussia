//! Staged colour diagnostic for the HW black screen.
//!
//! Each stage fills the screen with a distinct colour and holds it for
//! 4 s; the last colour visible tells where the program stopped:
//!
//!   RED      Display::init done, BGCOLOR+SLBG path (no GIF at all)
//!   GREEN    GIF path works (env + full-screen fill)
//!   BLUE     FileIo::init returned (SIF RPC/fileio server)
//!   YELLOW   KROM font read from rom0: returned (IOP->EE bulk read)
//!   MAGENTA  full path: atlas uploaded and text drawn with the font
//!   ORANGE   FileIo::init failed
//!   CYAN     Font::load_system failed
//!
//! Any later colour missing means that stage hung or failed (a hung
//! stage keeps the previous colour on screen: reset the console).
//! No fileio is touched before the BLUE stage, so the early stages are
//! independent of SIF. No markers are written: the screen is the log.

#![no_std]
#![no_main]

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, Psm, VideoMode, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use core::fmt::Write as _;

use prussia_gs::{Display, GifSender, Packet};

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn fill(sender: &mut GifSender, fb: &Framebuffer, r: u8, g: u8, b: u8) {
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, fb.width, fb.height, r, g, b);
    packet.finish();
    sender.send(&mut packet);
}

fn park(display: &Display) -> ! {
    loop {
        display.wait_vsync();
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let (Some(atlas), Some(fb_addr)) = (
        vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS),
        vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS),
    ) else {
        prussia_kernel::exit(1);
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };
    let display = Display::init(fb, VideoMode::for_console());
    let Some(mut sender) = GifSender::new() else {
        prussia_kernel::exit(2);
    };

    // S1 RED: display output only (background colour, SLBG=1, no GIF).
    display.set_output(1, 1, 1, 0, 1, 0x80);
    display.set_bgcolor(200, 0, 0);
    let _ = writeln!(prussia_debug::EEOut, "[stages] S1 red (display)");
    delay_ms(4000);

    // S2 GREEN: GIF path (environment + full-screen fill).
    display.set_bgcolor(0, 0, 0);
    display.enable_output();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    fill(&mut sender, &fb, 0, 200, 0);
    let _ = writeln!(prussia_debug::EEOut, "[stages] S2 green (gif)");
    delay_ms(4000);

    // S3 BLUE: after FileIo::init.
    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(_) => {
            fill(&mut sender, &fb, 255, 140, 0);
            park(&display);
        }
    };
    fill(&mut sender, &fb, 0, 0, 200);
    let _ = writeln!(prussia_debug::EEOut, "[stages] S3 blue (fileio)");
    delay_ms(4000);

    // S4 YELLOW: after the KROM font read from rom0:.
    let mut font = match Font::load_system(&io) {
        Ok(font) => font,
        Err(_) => {
            fill(&mut sender, &fb, 0, 200, 200);
            park(&display);
        }
    };
    fill(&mut sender, &fb, 200, 200, 0);
    let _ = writeln!(prussia_debug::EEOut, "[stages] S4 yellow (font)");
    delay_ms(4000);

    // S5 MAGENTA: atlas uploaded, text drawn through the font.
    font.upload(&mut sender, atlas);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, fb.width, fb.height, 200, 0, 200);
    packet.set_texture_psm32(atlas, ATLAS_W, ATLAS_H);
    font.draw_string(&mut packet, 40.0, 200.0, "STAGES OK", [255, 255, 255, 128], 2.0);
    packet.finish();
    sender.send(&mut packet);
    let _ = writeln!(prussia_debug::EEOut, "[stages] S5 magenta (text)");
    park(&display);
}
