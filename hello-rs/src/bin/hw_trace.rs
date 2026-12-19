//! Hardware display/GIF probe with two independent channels.
//!
//! Data writes to the memory card wedge on this console while directory
//! entry creation works, so the few MC markers are empty files whose
//! NAME carries the datum, and the screen carries the rest:
//!
//!   mc0:/B_<c>.TXT   boot-ROM ROMDIR region byte ('0' = scan failed)
//!   mc0:/ENV_OK|TO   GIF DMA of the environment packet completed/timed out
//!   mc0:/GRN_OK|TO   same for a full-screen green fill
//!
//! Screen sequence (background colour, no GIF needed for the first part):
//!
//!   RED      Display::init(NTSC)   - 6 s
//!   GREEN    Display::init(PAL)    - 6 s
//!   BLUE     Display::init(NTSC)   - 6 s
//!   YELLOW   Display::init(PAL)    - 6 s
//!   MAGENTA  Display::init(chosen by VideoMode::for_console) - 3 s
//!   then the GIF test in the chosen mode; final colour held:
//!   WHITE    env + fill DMA both completed
//!   ORANGE   one of them timed out
//!
//! Which of R/G/B/Y appear tells which video mode this TV locks onto,
//! even if the region guess is wrong. A run that hangs keeps the last
//! colour on screen: reset the console.

#![no_std]
#![no_main]

extern crate panic_halt;

use core::fmt::{self, Write as _};

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, Psm, VideoMode, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

/// ~1-3 s of COP0 count units (see `prussia_kernel::timers::cpu_ticks`).
const GIF_TIMEOUT_TICKS: u32 = 300_000_000;

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

/// Paint the whole screen via the background colour (PMODE SLBG+ALP),
/// exactly like upstream's flicker-filter output path. No GIF, no DMA.
fn show(display: &Display, r: u8, g: u8, b: u8, ms: u32) {
    display.set_bgcolor(r, g, b);
    // BGCOLOR is only output when SLBG=1 and MMOD=1
    // (set_output maps directly to GS_SET_PMODE fields:
    // rc1, rc2 -> EN1/EN2, alpha_select -> MMOD,
    // alpha_output -> AMOD, blend_method -> SLBG, alpha -> ALP).
    display.set_output(1, 1, 1, 0, 1, 0x80);
    delay_ms(ms);
}

struct Cursor<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl fmt::Write for Cursor<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

/// Create an empty `mc0:/<name>.TXT` when file I/O is up.
fn tag(io: Option<&FileIo>, name: &str) {
    let Some(io) = io else {
        return;
    };
    let mut path = [0u8; 160];
    path[..5].copy_from_slice(b"mc0:/");
    let n = {
        let mut c = Cursor {
            buf: &mut path[5..],
            len: 0,
        };
        let _ = write!(c, "{}", name);
        c.len
    };
    path[5 + n..5 + n + 4].copy_from_slice(b".TXT");
    let Ok(s) = core::str::from_utf8(&path[..5 + n + 4]) else {
        return;
    };
    let _ = writeln!(prussia_debug::EEOut, "[trace] {}", s);
    if let Ok(f) = io.open(s, O_RDWR | O_CREAT | O_TRUNC) {
        let _ = f.close();
    }
}

fn park() -> ! {
    loop {
        delay_ms(1000);
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let io = FileIo::init().ok();

    // First marker: did the boot-ROM ROMDIR scan find a region byte?
    let boot_region = match prussia_gs::display::romver_from_boot_rom() {
        Some(bytes) => bytes[4],
        None => b'0',
    };
    let mut name = [0u8; 8];
    name[0] = b'B';
    name[1] = b'_';
    name[2] = boot_region;
    tag(io.as_ref(), core::str::from_utf8(&name[..3]).unwrap_or("B_?"));

    let chosen = VideoMode::for_console();

    let Some(fb_addr) = vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) else {
        tag(io.as_ref(), "VRAM_ERR");
        park();
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };

    // Which video mode does this TV lock onto? Each slot re-inits the
    // GS in one mode and paints the screen with a distinct colour.
    let mut display = Display::init(fb, VideoMode::NTSC);
    show(&display, 200, 0, 0, 6000); // RED = NTSC
    display = Display::init(fb, VideoMode::PAL);
    show(&display, 0, 200, 0, 6000); // GREEN = PAL
    display = Display::init(fb, VideoMode::NTSC);
    show(&display, 0, 0, 200, 6000); // BLUE = NTSC
    display = Display::init(fb, VideoMode::PAL);
    show(&display, 200, 200, 0, 6000); // YELLOW = PAL
    display = Display::init(fb, chosen);
    show(&display, 200, 0, 200, 3000); // MAGENTA = chosen mode

    let Some(mut sender) = GifSender::new() else {
        tag(io.as_ref(), "NODMA");
        park();
    };

    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    let env = sender.try_send(&mut packet, GIF_TIMEOUT_TICKS);
    tag(io.as_ref(), if env { "ENV_OK" } else { "ENV_TO" });

    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 512, 512, 0, 200, 0);
    packet.finish();
    let green = sender.try_send(&mut packet, GIF_TIMEOUT_TICKS);
    tag(io.as_ref(), if green { "GRN_OK" } else { "GRN_TO" });

    // Hold the verdict: WHITE = both GIF transfers completed.
    if env && green {
        show(&display, 255, 255, 255, 10_000);
    } else {
        show(&display, 255, 140, 0, 10_000);
    }
    park()
}
