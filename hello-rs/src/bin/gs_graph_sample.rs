//! Port of ps2sdk `ee/graph/samples/graph.c`: single-buffered
//! 512x512 PSM32, draw 20 overlapping 100x100 squares from the
//! origin (colour/position ramp identical to upstream), then
//! shut the GS down.
//!
//! Deviations: upstream ends in `SleepThread()` after
//! `graph_shutdown()`; this port exits (finite, verifiable).
//! The black clear uses `Packet::fill_rect` (sprite) instead
//! of `draw_clear`'s strip form — same visual result. DMA
//! completion is synchronous in `GifSender::send`, so the
//! upstream `dma_wait_fast`/`draw_wait_finish` pairs collapse
//! to clear-then-wait on the FINISH flag around each send.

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
    let _ = writeln!(out, "[gs-graph] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[gs-graph] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    let fb = Framebuffer {
        address: match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(a) => a,
            None => {
                let _ = writeln!(out, "[gs-graph] vram alloc failed");
                prussia_kernel::exit(2);
            }
        },
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };
    let _ = writeln!(out, "[gs-graph] fb=0x{:x}", fb.address);
    let display = Display::init(fb, VideoMode::for_console());

    // init_drawing_environment: env + finish, send, wait finish.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    display.wait_finish_flag();

    // render(): clear to black, vsync, then 20 squares.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 512, 512, 0, 0, 0);
    packet.finish();
    sender.send(&mut packet);
    display.wait_finish_flag();
    display.wait_vsync();

    for i in 0..20u32 {
        display.clear_finish_flag();
        let mut packet = Packet::new();
        packet.fill_rect(
            i * 20,
            i * 10,
            100,
            100,
            (i * 10) as u8,
            0,
            (255 - i * 10) as u8,
        );
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();
        display.wait_vsync();
    }

    display.shutdown();
    let _ = writeln!(out, "[gs-graph] OK");
    prussia_kernel::exit(0);
}
