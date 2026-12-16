//! Bitmap font sample: loads the ROM KROM font (rom0:KROM via
//! fileio), uploads the glyph atlas to VRAM and draws
//! "Hello from Prussia" with textured quads.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;


use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use prussia_gs::{Display, GifSender, Packet};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[font] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[font] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    let atlas_addr = match vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[font] atlas vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let fb = match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 512,
            height: 512,
            psm: Psm::Ps32,
        },
        None => {
            let _ = writeln!(out, "[font] fb vram alloc failed");
            prussia_kernel::exit(3);
        }
    };
    let _ = writeln!(out, "[font] atlas=0x{:x} fb=0x{:x}", atlas_addr, fb.address);

    let video_mode = VideoMode::for_console();
    let _ = writeln!(out, "[font] mode={}", if video_mode == VideoMode::PAL { "PAL" } else { "NTSC" });
    let display = Display::init(fb, video_mode);
    let _ = writeln!(out, "[font] display init done");

    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let _ = writeln!(out, "[font] env sent");

    use prussia_fileio::FileIo;
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[font] fileio init failed: {:?}", e);
            prussia_kernel::exit(4);
        }
    };
    let mut font = match Font::load_system(&io) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[font] load_system failed: {:?}", e);
            prussia_kernel::exit(5);
        }
    };
    let _ = writeln!(out, "[font] KROM loaded, uploading atlas");
    font.upload(&mut sender, atlas_addr);
    let _ = writeln!(out, "[font] atlas uploaded, width(Hello)={}", font.width_of("Hello", 2.0) as i32);

    for frame in 0..600u32 {
        packet = Packet::new();
        packet.fill_rect(0, 0, 512, 512, 10, 10, 40);
        packet.set_texture_psm32(atlas_addr, ATLAS_W, ATLAS_H);
        font.draw_string(&mut packet, 60.0, 180.0, "Hello from Prussia", [255, 255, 255, 128], 2.0);
        font.draw_string(&mut packet, 60.0, 240.0, "Hello from Prussia", [255, 200, 80, 128], 1.0);
        packet.finish();
        sender.send(&mut packet);

        display.wait_vsync();
        if frame % 60 == 0 {
            let _ = writeln!(out, "[font] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[font] OK");
    prussia_kernel::exit(0);
}
