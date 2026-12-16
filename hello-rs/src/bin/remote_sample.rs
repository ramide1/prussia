//! Port of ps2sdk `ee/rpc/remote/samples/remote`: load
//! SIO2MAN/RMMAN, init the remote manager, open port 2 slot
//! 0, and display every status/button/front-button change
//! on screen (scr_printf console), once per vsync.
//!
//! Deviations: finite frame count instead of forever;
//! loads the Rust sio2man/rmman assets instead of ROM/host
//! modules (upstream free/rom paths); the IOP reset and the
//! CD-SCMD remote-filter probe (`ensureRemoteFilter`) are
//! skipped — reset hangs PCSX2's HLE IOP (upstream skips it
//! for PCSX2 builds too) and the filter probe falls back to
//! upstream's own default (rmset 1, receiver on port 2);
//! vsync pacing uses `Display::wait_vsync` polling instead
//! of the INTC vblank semaphore pair. Screen text uses the
//! KROM font console instead of `scr_printf` (same layout:
//! lines from the top, wrap after 27 lines). On PCSX2 `-elf`
//! the rmman entry never executes, so init fails typed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::remote::{Remote, RemoteBuffer, RemoteData};
use prussia_fileio::FileIo;
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use prussia_gs::{Display, GifSender, Packet};

include!("../remote_tables.rs");

const FRAMES: u32 = 600;
const MAX_LINES: usize = 27;
const LINE_CAP: usize = 128;

static mut CONSOLE_LINES: [[u8; LINE_CAP]; MAX_LINES] = [[0; LINE_CAP]; MAX_LINES];
static mut CONSOLE_LEN: usize = 0;
static mut CONSOLE_WRAP_Y: usize = 1;

fn put_str(buf: &mut [u8], mut pos: usize, s: &str) -> usize {
    for &b in s.as_bytes() {
        if pos < buf.len() {
            buf[pos] = b;
            pos += 1;
        }
    }
    pos
}

fn put_hex(buf: &mut [u8], mut pos: usize, v: u32, digits: usize) -> usize {
    let mut shift = (digits * 4) as i32 - 4;
    while shift >= 0 {
        let nib = ((v >> shift) & 0xf) as u32;
        let c = match char::from_digit(nib, 16) {
            Some(c) => c as u8,
            None => b'?',
        };
        if pos < buf.len() {
            buf[pos] = c;
            pos += 1;
        }
        shift -= 4;
    }
    pos
}

fn rm_status_name(status: u32) -> &'static str {
    match status {
        0x0000_12ff => "INITIALIZING",
        0x005a_12ff => "READY",
        0x145a_12ff => "PRESSED",
        0xffff_ffff => "DISCONNECTED",
        _ => "UNKNOWN",
    }
}

struct Console<'a> {
    out: &'a mut prussia_debug::EEOut,
}

impl Console<'_> {
    fn print(&mut self, line: &str) {
        let _ = writeln!(self.out, "{}", line);
        let len = unsafe { *core::ptr::addr_of!(CONSOLE_LEN) };
        let wrap_y = unsafe { *core::ptr::addr_of!(CONSOLE_WRAP_Y) };
        if len >= MAX_LINES {
            // Wrapped: restart overwriting from the saved Y
            // (upstream scr_setXY(0, startY) behaviour).
            unsafe { *core::ptr::addr_of_mut!(CONSOLE_LEN) = wrap_y };
        }
        let len = unsafe { *core::ptr::addr_of!(CONSOLE_LEN) };
        let buf = unsafe { &mut (*core::ptr::addr_of_mut!(CONSOLE_LINES))[len] };
        let bytes = line.as_bytes();
        let n = core::cmp::min(bytes.len(), LINE_CAP - 1);
        buf[..n].copy_from_slice(&bytes[..n]);
        buf[n] = 0;
        unsafe { *core::ptr::addr_of_mut!(CONSOLE_LEN) = len + 1 };
    }

    fn redraw(&self, sender: &mut GifSender, display: &Display, font: &Font, fb: &Framebuffer, atlas_addr: u32) {
        // Clear packet first.
        let mut packet = Packet::new();
        packet.setup_environment(fb);
        packet.fill_rect(0, 0, 640, 448, 0, 0, 0);
        packet.finish();
        display.clear_finish_flag();
        sender.send(&mut packet);
        display.wait_finish_flag();
        // One packet per 32-char chunk (Packet buffer is 1024
        // qwords; a full 640px line of glyph quads overflows it
        // and the truncated stream never reaches FINISH).
        let lines = unsafe { &*core::ptr::addr_of!(CONSOLE_LINES) };
        let count = unsafe { *core::ptr::addr_of!(CONSOLE_LEN) };
        for (i, row) in lines.iter().take(count).enumerate() {
            let end = row.iter().position(|&b| b == 0).unwrap_or(LINE_CAP);
            if let Ok(s) = core::str::from_utf8(&row[..end]) {
                let y = 8.0 + (i as f32) * 16.0;
                let mut x = 8.0f32;
                let mut rest = s;
                while !rest.is_empty() {
                    let take = core::cmp::min(rest.len(), 32);
                    let chunk = &rest[..take];
                    let mut packet = Packet::new();
                    packet.set_texture_psm32(atlas_addr, ATLAS_W, ATLAS_H);
                    font.draw_string(&mut packet, x, y, chunk, [255, 255, 255, 128], 1.0);
                    packet.finish();
                    display.clear_finish_flag();
                    sender.send(&mut packet);
                    display.wait_finish_flag();
                    x += font.width_of(chunk, 1.0);
                    rest = &rest[take..];
                }
            }
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;

    // init_scr equivalent: GS + KROM font console.
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[remote] no DMA channels");
            prussia_kernel::exit(2);
        }
    };
    let atlas_addr = match vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => prussia_kernel::exit(3),
    };
    let fb_addr = match vram_allocate(640, 448, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => prussia_kernel::exit(4),
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 640,
        height: 448,
        psm: Psm::Ps32,
    };
    let display = Display::init(fb, VideoMode::for_console());
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[remote] fileio init failed: {:?}", e);
            prussia_kernel::exit(5);
        }
    };
    let mut font = match Font::load_system(&io) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[remote] KROM load failed: {:?}", e);
            prussia_kernel::exit(6);
        }
    };
    font.upload(&mut sender, atlas_addr);

    let mut console = Console { out: &mut out };
    console.print("Welcome to the RMMAN/RMMAN2 sample!");
    console.print("Loading modules...");
    console.print(" - Using PS2SDK modules.");
    console.redraw(&mut sender, &display, &font, &fb, atlas_addr);

    let _ = prussia_sif::rpc::init();
    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("rmman", include_bytes!("../../assets/rmman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(console.out, "[remote] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(console.out, "[remote] {}.irx load err {:?}", tag, e);
            }
        }
    }

    // ensureRemoteFilter fallback (see header): rmset = 1.
    console.print("For this demo, the IR receiver should be plugged into port 2.");
    console.print("Ensure the switch on the remote, if present, is set to the 1 position.");
    console.print("Initializing...");
    console.redraw(&mut sender, &display, &font, &fb, atlas_addr);

    let mut remote = match Remote::init() {
        Ok(r) => r,
        Err(e) => {
            let _ = writeln!(console.out, "[remote] RMMan_Init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    match remote.version() {
        Ok(v) => {
            let mut line = [0u8; 64];
            let pre = b"Module version: 0x";
            line[..pre.len()].copy_from_slice(pre);
            put_hex(&mut line, pre.len(), v, 4);
            let end = line.iter().position(|&b| b == 0).unwrap_or(64);
            if let Ok(text) = core::str::from_utf8(&line[..end]) {
                console.print(text);
            }
        }
        Err(e) => {
            let _ = writeln!(console.out, "[remote] version err {:?}", e);
        }
    }

    console.print("Opening ports...");
    let mut buffer = RemoteBuffer::new();
    // Remote can only be in slot 0; demo assumes port 2 (port 1).
    if let Err(e) = remote.open(1, 0, &mut buffer) {
        let _ = writeln!(console.out, "[remote] RMMan_Open failed: {:?}", e);
        prussia_kernel::exit(7);
    }
    console.print("done!");
    console.print("New input will be displayed here:");
    unsafe { *core::ptr::addr_of_mut!(CONSOLE_WRAP_Y) = *core::ptr::addr_of!(CONSOLE_LEN) };
    console.redraw(&mut sender, &display, &font, &fb, atlas_addr);

    let mut old = RemoteData::default();
    for _frame in 0..FRAMES {
        let data = remote.read(&buffer);
        if data != old {
            old = data;
            let mut line = [0u8; LINE_CAP];
            let mut pos = 0usize;
            pos = put_str(&mut line, pos, "\t");
            pos = put_hex(&mut line, pos, data.status, 8);
            pos = put_str(&mut line, pos, " (");
            pos = put_str(&mut line, pos, rm_status_name(data.status));
            pos = put_str(&mut line, pos, ")\t");
            pos = put_hex(&mut line, pos, data.button, 8);
            pos = put_str(&mut line, pos, " (");
            pos = put_str(&mut line, pos, rm_button_name(data.button));
            pos = put_str(&mut line, pos, ")\t");
            pos = put_hex(&mut line, pos, data.front_button, 8);
            pos = put_str(&mut line, pos, " (");
            pos = put_str(&mut line, pos, rm_front_button_name(data.front_button));
            pos = put_str(&mut line, pos, ")");
            if let Ok(text) = core::str::from_utf8(&line[..pos]) {
                console.print(text);
            }
            console.redraw(&mut sender, &display, &font, &fb, atlas_addr);
        }
        display.wait_vsync();
    }

    console.print("Shutting down...");
    let _ = writeln!(console.out, "[remote] OK");
    prussia_kernel::exit(0);
}
