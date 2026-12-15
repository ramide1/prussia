//! GIF/display bisect with mc0: markers (single HW run, then exits).
//! Marker file mc0:/T7.TXT is rewritten before and after each risky
//! step; the last marker present after a reset names the hanging op:
//!   "pre-send1"        -> GifSender::new/send hung (no GS reset yet)
//!   "post-send1"       -> first send completed
//!   "pre-displayinit"  -> for_console/SetGsCrt path hung
//!   "post-displayinit" -> Display::init returned
//!   "pre-green"        -> env/green send hung
//!   "post-green"       -> green sent (visible ~2 s), then shutdown
//!   "done"             -> clean exit

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

fn say(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t7] {}", s);
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn mark(io: &FileIo, text: &str) {
    if let Ok(mut f) = io.open("mc0:/T7.TXT", O_RDWR | O_CREAT | O_TRUNC) {
        let _ = f.write(text.as_bytes());
        let _ = f.close();
    }
    say(text);
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    say("start");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    mark(&io, "fileio ok");

    mark(&io, "pre-send1");
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 64, 64, 255, 0, 0);
    packet.finish();
    sender.send(&mut packet);
    mark(&io, "post-send1");
    delay_ms(1000);

    mark(&io, "pre-displayinit");
    let fb = match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 512,
            height: 512,
            psm: Psm::Ps32,
        },
        None => prussia_kernel::exit(3),
    };
    let display = Display::init(fb, VideoMode::for_console());
    mark(&io, "post-displayinit");

    mark(&io, "pre-green");
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 512, 512, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    mark(&io, "post-green");
    delay_ms(2000);

    display.shutdown();
    mark(&io, "done");
    prussia_kernel::exit(0);
}
