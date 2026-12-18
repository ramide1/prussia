//! Filename-encoded hardware trace.
//!
//! Data writes to the memory card wedge on this console while directory
//! entry creation works, so every datum is encoded in the NAME of an
//! empty file `mc0:/<NAME>.TXT`:
//!
//!   IO                     FileIo::init returned
//!   ENTRY_S/P/D/F<hex>     GS SMODE1/PMODE/DISPLAY1/DISPFB1 left by the launcher
//!   MODE_PAL / MODE_NTSC   region chosen by VideoMode::for_console
//!   INIT_S/P/D/F<hex>      same registers right after Display::init
//!   ENV_OK / ENV_TO        environment GIF DMA completed / timed out
//!   GRN_OK / GRN_TO        green fill GIF DMA completed / timed out
//!   FIN_OK_C<hex> / FIN_TO_C<hex>  CSR FINISH arrived / timed out
//!   FONT_OK / FONT_ERR     KROM font read from rom0:
//!   ATLAS_OK               atlas uploaded through the GIF
//!
//! Gossip the file list (or copy all files) to know exactly how far the
//! console got, even when the screen stays black and the run hangs.

#![no_std]
#![no_main]

extern crate panic_halt;

use core::fmt::{self, Write as _};

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, Psm, VideoMode, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use prussia_gs::{regs, Display, GifSender, Packet};

/// ~1-3 s of COP0 count units (see `prussia_kernel::timers::cpu_ticks`).
const GIF_TIMEOUT_TICKS: u32 = 300_000_000;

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

/// Create an empty `mc0:/<name>.TXT`.
fn tag(io: &FileIo, name: &str) {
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

fn tag_hex(io: &FileIo, label: &str, vals: &[u64]) {
    let mut buf = [0u8; 96];
    let n = {
        let mut c = Cursor {
            buf: &mut buf,
            len: 0,
        };
        let _ = write!(c, "{}", label);
        for v in vals {
            let _ = write!(c, "_{:016X}", v);
        }
        c.len
    };
    let s = core::str::from_utf8(&buf[..n]).unwrap_or("BAD");
    tag(io, s);
}

fn park() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => park(),
    };
    tag(&io, "IO");

    // Launcher state before we touch the GS.
    tag_hex(&io, "ENTRY_S", &[regs::read_reg(regs::REG_SMODE1)]);
    tag_hex(&io, "ENTRY_P", &[regs::read_reg(regs::REG_PMODE)]);
    tag_hex(&io, "ENTRY_D", &[regs::read_reg(regs::REG_DISPLAY1)]);
    tag_hex(&io, "ENTRY_F", &[regs::read_reg(regs::REG_DISPFB1)]);

    let mode = VideoMode::for_console();
    tag(&io, if mode == VideoMode::PAL { "MODE_PAL" } else { "MODE_NTSC" });

    let (Some(atlas), Some(fb_addr)) = (
        vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS),
        vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS),
    ) else {
        tag(&io, "VRAM_ERR");
        park();
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };
    let _display = Display::init(fb, mode);

    // What Display::init (SetGsCrt + graph_set_screen + PMODE) programmed.
    tag_hex(&io, "INIT_S", &[regs::read_reg(regs::REG_SMODE1)]);
    tag_hex(&io, "INIT_P", &[regs::read_reg(regs::REG_PMODE)]);
    tag_hex(&io, "INIT_D", &[regs::read_reg(regs::REG_DISPLAY1)]);
    tag_hex(&io, "INIT_F", &[regs::read_reg(regs::REG_DISPFB1)]);

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            tag(&io, "NODMA");
            park();
        }
    };

    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    let env = sender.try_send(&mut packet, GIF_TIMEOUT_TICKS);
    tag(&io, if env { "ENV_OK" } else { "ENV_TO" });

    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 512, 512, 0, 200, 0);
    packet.finish();
    let green = sender.try_send(&mut packet, GIF_TIMEOUT_TICKS);
    tag(&io, if green { "GRN_OK" } else { "GRN_TO" });

    // Did the GS process the packet (FINISH) or is the GIF/GS dead?
    let mut csr = 0u64;
    let mut fin = false;
    let start = prussia_kernel::timers::cpu_ticks();
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < GIF_TIMEOUT_TICKS {
        csr = regs::read_reg(regs::REG_CSR);
        if csr & 2 != 0 {
            fin = true;
            break;
        }
    }
    tag_hex(&io, if fin { "FIN_OK_C" } else { "FIN_TO_C" }, &[csr]);

    match Font::load_system(&io) {
        Ok(mut font) => {
            tag(&io, "FONT_OK");
            if green {
                font.upload(&mut sender, atlas);
                tag(&io, "ATLAS_OK");
            }
        }
        Err(_) => tag(&io, "FONT_ERR"),
    }
    park()
}
