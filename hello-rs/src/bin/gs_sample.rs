#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[gs] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[gs] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    let mk_fb = |out: &mut prussia_debug::EEOut| -> Framebuffer {
        match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(address) => Framebuffer {
                address,
                width: 512,
                height: 512,
                psm: Psm::Ps32,
            },
            None => {
                let _ = writeln!(out, "[gs] vram alloc failed");
                prussia_kernel::exit(2);
            }
        }
    };
    let fb_a = mk_fb(&mut out);
    let fb_b = mk_fb(&mut out);
    let _ = writeln!(out, "[gs] fb_a=0x{:x} fb_b=0x{:x}", fb_a.address, fb_b.address);

    let mut display = Display::init(fb_a, VideoMode::for_console());
    let _ = writeln!(out, "[gs] display init done");

    // Drawing environment for fb_a, sent once (like the C sample).
    let mut packet = Packet::new();
    packet.setup_environment(&fb_a);
    packet.finish();
    sender.send(&mut packet);
    let _ = writeln!(out, "[gs] env sent");

    let mut front = fb_a;
    let mut back = fb_b;
    for frame in 0..120u32 {
        // Clear back buffer to a slowly cycling colour.
        let r = (frame * 2 % 256) as u8;
        packet = Packet::new();
        packet.fill_rect(0, 0, 512, 512, r, 0, 255 - r);
        packet.finish();
        sender.send(&mut packet);

        // 20 squares, positions/colours as in ps2sdk's graph.c sample.
        for i in 0..20u32 {
            packet = Packet::new();
            packet.fill_rect(i * 20, i * 10, 100, 100, (i * 10) as u8, 0, (255 - i * 10) as u8);
            packet.finish();
            sender.send(&mut packet);
        }

        display.wait_vsync();
        // Flip: display now shows `back`; draw next frame into `front`.
        display.flip_to(back);
        core::mem::swap(&mut front, &mut back);
        let _ = front;

        // Point the drawing environment at the new back buffer.
        packet = Packet::new();
        packet.setup_environment(&back);
        packet.finish();
        sender.send(&mut packet);

        if frame % 30 == 0 {
            let _ = writeln!(out, "[gs] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[gs] OK");
    prussia_kernel::exit(0);
}
