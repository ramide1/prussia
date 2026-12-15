//! for_console/Display::init bisect with mc0: markers (single HW
//! run, then exits). mc0:/T8.TXT is rewritten before/after each
//! sub-step; the last marker after a reset names the hanging op:
//!   "fc-init"     -> second FileIo::init (bind) hung
//!   "fc-open"     -> open rom0:ROMVER hung
//!   "fc-read"     -> fileio read rom0:ROMVER hung
//!   "pre-init"    -> Display::init hung (incl. SetGsCrt/GsPutIMR)
//!   "post-init"   -> init returned; later markers follow T7 meaning
//!   "done"        -> clean exit

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

fn say(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t8] {}", s);
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn mark(io: &FileIo, text: &str) {
    if let Ok(mut f) = io.open("mc0:/T8.TXT", O_RDWR | O_CREAT | O_TRUNC) {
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
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };

    // for_console() steps, split apart.
    mark(&io, "fc-init");
    let io2 = match FileIo::init() {
        Ok(x) => {
            mark(&io, "fc-init ok");
            x
        }
        Err(_) => {
            mark(&io, "fc-init err");
            prussia_kernel::exit(3);
        }
    };
    mark(&io, "fc-open");
    let mut mode = VideoMode::NTSC;
    match io2.open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            mark(&io, "fc-open ok");
            mark(&io, "fc-read");
            let mut buf = [0u8; 8];
            match f.read(&mut buf) {
                Ok(n) => {
                    let _ = writeln!(prussia_debug::EEOut, "[hw_t8] romver n={} b={:?}", n, buf);
                    if n == 8 && buf[4] == b'E' {
                        mode = VideoMode::PAL;
                    }
                }
                Err(_) => say("romver read err"),
            }
            mark(&io, "fc-read ok");
            let _ = f.close();
        }
        Err(_) => mark(&io, "fc-open err"),
    }

    mark(&io, "pre-init");
    let fb = match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 512,
            height: 512,
            psm: Psm::Ps32,
        },
        None => prussia_kernel::exit(4),
    };
    let display = Display::init(fb, mode);
    mark(&io, "post-init");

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
