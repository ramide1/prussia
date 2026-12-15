//! Hardware diagnostic (no-GS first): records each stage to
//! `PRUSSIA_DIAG.TXT` on mc0: (and mass: if a mass driver is resident),
//! then probes GIF DMA and finally Display init/draw, flushing the log
//! between stages. Exits to the browser when done; if it hangs, the
//! last flushed stage in the file marks where. EEOut mirrors to PCSX2.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

static mut LOG_BUF: [u8; 4096] = [0; 4096];
static mut LOG_LEN: usize = 0;

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[diag] {}", s);
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(LOG_BUF) };
    let lenp = unsafe { &mut *core::ptr::addr_of_mut!(LOG_LEN) };
    for b in s.bytes() {
        if *lenp < buf.len() {
            buf[*lenp] = b;
            *lenp += 1;
        }
    }
    if *lenp < buf.len() {
        buf[*lenp] = b'\n';
        *lenp += 1;
    }
}

fn log_bytes() -> &'static [u8] {
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    &buf[..len]
}

static mut FILEIO: Option<FileIo> = None;

fn fileio() -> Option<&'static FileIo> {
    let slot = unsafe { &mut *core::ptr::addr_of_mut!(FILEIO) };
    if slot.is_none() {
        *slot = FileIo::init().ok();
    }
    slot.as_ref()
}

/// Best-effort flush of the stage log to mc0: and mass: (errors ignored:
/// the point is that later stages are visible from earlier flushes).
/// FileIo is initialised once and cached: re-init per stage leaked a
/// semaphore per flush and repeated the bind loop.
fn flush_log() {
    let data = log_bytes();
    if let Some(io) = fileio() {
        for path in ["mc0:/PRUSSIA_DIAG.TXT", "mass:/PRUSSIA_DIAG.TXT"] {
            if let Ok(mut f) = io.open(path, O_RDWR | O_CREAT | O_TRUNC) {
                let _ = f.write(data);
                let _ = f.close();
            }
        }
    }
}

fn stage(s: &str) {
    log_line(s);
    flush_log();
    // EEOut-only marker: if a stage prints but its FLUSHED marker does
    // not, the hang is inside flush_log for that stage; if FLUSHED
    // prints but the next stage does not, the hang is in the code
    // between stages (delay/DMA/display).
    let _ = writeln!(prussia_debug::EEOut, "[diag] FLUSHED");
}

/// COP0-Count spin delay (Count ticks at bus clock, 147.456 MHz):
/// independent of the T2 system-time machinery, whose compare
/// interrupt may not dispatch while the thread runs (PCSX2) and hung
/// the v1 diagnostic after S3.
fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

#[no_mangle]
fn main() -> ! {
    stage("S1 START");
    prussia_rt::interrupts::enable();
    stage("S2 INTR ON");

    // COP0 delay sanity (no T2/timer machinery involved).
    delay_ms(200);
    stage("S3 DELAY OK");

    match fileio() {
        Some(_) => stage("S4 FILEIO OK"),
        None => stage("S4 FILEIO ERR"),
    }

    // blink.irx marker: proves a late IOP entry actually ran.
    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/blink.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let mut s = LineBuf::new();
            let _ = write!(s, "S5 BLINK LOAD r={} m={}", r, m);
            stage(s.as_str());
        }
        Err(_) => stage("S5 BLINK LOAD ERR"),
    }
    delay_ms(500);
    let marker = unsafe { core::ptr::read_volatile(0x2018_0000 as *const u32) };
    {
        let mut s = LineBuf::new();
        let _ = write!(s, "S5 MARKER 0x{:08x}", marker);
        stage(s.as_str());
    }

    // GIF DMA probe (normal-mode transfer, no display init yet).
    // GifSender::new() takes the DMA channels once-only, so keep the
    // sender alive for the display stage below.
    let mut sender = GifSender::new();
    stage("S6 GIF SEND START");
    match sender.as_mut() {
        Some(sender) => {
            let mut packet = Packet::new();
            packet.fill_rect(0, 0, 64, 64, 255, 0, 0);
            packet.finish();
            sender.send(&mut packet);
            stage("S6 GIF SEND DONE");
        }
        None => stage("S6 GIF NO CHANNELS"),
    }

    // Display init + one green fill. Bounded: no wait_vsync (polls CSR
    // unbounded in Display) — a plain delay instead.
    stage("S7 DISPLAY INIT START");
    match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(addr) => {
            let fb = Framebuffer {
                address: addr,
                width: 512,
                height: 512,
                psm: Psm::Ps32,
            };
            let mode = VideoMode::for_console();
            {
                let mut s = LineBuf::new();
                let _ = write!(
                    s,
                    "S7 VIDEO MODE {}",
                    match mode {
                        VideoMode::Pal => "PAL",
                        VideoMode::Ntsc => "NTSC",
                    }
                );
                stage(s.as_str());
            }
            let _display = Display::init(fb, mode);
            stage("S7 DISPLAY INIT DONE");
            if let Some(sender) = sender.as_mut() {
                let mut packet = Packet::new();
                packet.setup_environment(&fb);
                packet.finish();
                sender.send(&mut packet);
                let mut packet = Packet::new();
                packet.fill_rect(0, 0, 512, 512, 0, 255, 0);
                packet.finish();
                sender.send(&mut packet);
                stage("S7 GREEN FILL SENT");
            } else {
                stage("S7 NO GIF SENDER");
            }
        }
        None => stage("S7 VRAM ALLOC FAIL"),
    }
    delay_ms(3000);
    stage("S8 DONE EXIT");
    prussia_kernel::exit(0);
}

/// Tiny fixed buffer `fmt::Write` for stage lines (no alloc).
struct LineBuf {
    buf: [u8; 96],
    len: usize,
}

impl LineBuf {
    fn new() -> Self {
        Self { buf: [0; 96], len: 0 }
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("<bad>")
    }
}

impl core::fmt::Write for LineBuf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            if self.len < self.buf.len() {
                self.buf[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}
