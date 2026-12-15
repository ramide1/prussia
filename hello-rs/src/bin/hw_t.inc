// Staged hardware ladder (HW_T1..HW_T5): each level adds one
// subsystem and exits back to the launcher after fixed COP0 delays.
// Observable on HW without working video/fileio at the lower levels:
// return-to-launcher timing localises the hang. EEOut mirrors stages
// for PCSX2. Level selected by the per-binary `HW_T_STAGE` const.

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

fn say(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t{}] {}", HW_T_STAGE, s);
}

/// COP0-Count spin (147.456 MHz), independent of T2 machinery.
fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn flush_txt(io: &FileIo, tag: &str) {
    for path in ["mc0:/PRUSSIA_T.TXT", "mass:/PRUSSIA_T.TXT"] {
        if let Ok(mut f) = io.open(path, O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(tag.as_bytes());
            let _ = f.close();
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    say("start");
    delay_ms(2000);
    say("cpu ok");

    if HW_T_STAGE >= 2 {
        match FileIo::init() {
            Ok(io) => {
                say("fileio ok");
                flush_txt(&io, "HW_T FILEIO OK\n");
            }
            Err(_) => say("fileio err"),
        }
        delay_ms(1000);
    }

    if HW_T_STAGE >= 3 {
        match prussia_sif::bootstrap::exec_module_buffer(
            include_bytes!("../../assets/blink.irx"),
            b"",
        ) {
            Ok((r, m)) => {
                let _ = writeln!(
                    prussia_debug::EEOut,
                    "[hw_t{}] blink load r={} m={}",
                    HW_T_STAGE, r, m
                );
            }
            Err(_) => say("blink err"),
        }
        delay_ms(1000);
    }

    // Channels are taken once-only: T5 reuses the T4 sender.
    let mut sender: Option<GifSender> = None;
    if HW_T_STAGE >= 4 {
        sender = GifSender::new();
        match sender.as_mut() {
            Some(sender) => {
                say("gif sender ok");
                let mut packet = Packet::new();
                packet.fill_rect(0, 0, 64, 64, 255, 0, 0);
                packet.finish();
                sender.send(&mut packet);
                say("gif sent");
                if HW_T_STAGE >= 2 {
                    if let Ok(io) = FileIo::init() {
                        flush_txt(&io, "HW_T GIF OK\n");
                    }
                }
            }
            None => say("gif no channels"),
        }
        delay_ms(1000);
    }

    if HW_T_STAGE >= 5 {
        say("display init");
        if let Some(addr) = vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            let fb = Framebuffer {
                address: addr,
                width: 512,
                height: 512,
                psm: Psm::Ps32,
            };
            let display = Display::init(fb, VideoMode::for_console());
            say("display init done");
            if let Some(sender) = sender.as_mut() {
                let mut packet = Packet::new();
                packet.setup_environment(&fb);
                packet.finish();
                sender.send(&mut packet);
                let mut packet = Packet::new();
                packet.fill_rect(0, 0, 512, 512, 0, 255, 0);
                packet.finish();
                sender.send(&mut packet);
                say("green sent");
            }
            delay_ms(3000);
            display.shutdown();
            say("display shutdown");
        } else {
            say("vram fail");
        }
    }

    delay_ms(1000);
    say("exit");
    prussia_kernel::exit(0);
}
