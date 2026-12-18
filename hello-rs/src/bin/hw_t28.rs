//! Register-readback discriminator v3 (HW_T27 per-line mc0
//! flushes never landed a complete file on this console:
//! 36+ IOP round-trips wedge/flake after uLaunchELF launch).
//! This version accumulates the whole log in RAM and flushes
//! to mc0:/T28.TXT exactly ONCE, after the on-screen readout.
//! It never reads files (no rom0: reads: IOP->EE reads wedge,
//! HW_T26) and never loads the KROM font (also a rom0 read).
//!
//! Phases (values kept in RAM, screen rows 00..23 in order):
//!   rows 00..05  entry GS regs left by uLaunchELF
//!   rows 06..11  after Display::init(PAL)   + GREEN fill
//!   rows 12..17  after Display::init(NTSC)  + BLUE fill
//!   rows 18..23  after restoring entry values verbatim
//! Per phase the screen shows SMODE1, SMODE2, DISPLAY1,
//! DISPFB1, PMODE, CSR as 16 hex digits (row color: entry
//! white, PAL green, NTSC blue, restore yellow). The mc0 log
//! carries all 9 regs per phase. Phase 4 re-inits the display
//! with the entry CMOD mode (SMODE1 bits 13..15: 3=PAL else
//! NTSC), draws the readout with an embedded 3x5 font, holds
//! 10 s for a photo, and rewrites mc0:/T28.TXT after every phase
//! (a later phase may hang), then restores the entry registers
//! before exiting. Watchdog-guarded (started
//! before FileIo::init so an init wedge exits cleanly).

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::regs;
use prussia_gs::{Display, GifSender, Packet};
use prussia_kernel::thread::Thread;

const REG_SMODE1: usize = 0x1200_0010;
const REG_SMODE2: usize = 0x1200_0020;
const NREG: usize = 9;
const SCREEN_IDX: [usize; 6] = [0, 1, 2, 4, 6, 8];
const REG_NAMES: [&str; NREG] = [
    "SMODE1",
    "SMODE2",
    "DISPLAY1",
    "DISPLAY2",
    "DISPFB1",
    "DISPFB2",
    "PMODE",
    "BGCOLOR",
    "CSR",
];

static mut LOG_BUF: [u8; 8192] = [0; 8192];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;
static mut HEARTBEAT: u32 = 0;
static mut CAPTURED: [[u64; NREG]; 4] = [[0; NREG]; 4];

#[repr(align(16))]
struct StackBuf([u8; 16384]);
static mut WD_STACK: StackBuf = StackBuf([0; 16384]);

fn progress() {
    unsafe { *core::ptr::addr_of_mut!(HEARTBEAT) = prussia_kernel::timers::cpu_ticks() };
}

extern "C" fn watchdog(_arg: *mut core::ffi::c_void) -> ! {
    loop {
        let last = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(HEARTBEAT)) };
        let now = prussia_kernel::timers::cpu_ticks();
        if now.wrapping_sub(last) > 1_179_648_000 {
            prussia_kernel::exit(0);
        }
        core::hint::spin_loop();
    }
}

fn push_bytes(s: &[u8]) {
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(LOG_BUF) };
    let lenp = unsafe { &mut *core::ptr::addr_of_mut!(LOG_LEN) };
    for &b in s {
        if *lenp < buf.len() {
            buf[*lenp] = b;
            *lenp += 1;
        }
    }
}

fn push_nl() {
    push_bytes(&[10]);
}

/// RAM-only log line (EEOut mirror, no fileio).
fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t28] {}", s);
    push_bytes(s.as_bytes());
    push_nl();
    progress();
}

fn log_hex(label: &str, val: u64) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t28] {}={:016x}", label, val);
    push_bytes(label.as_bytes());
    push_bytes(b"=");
    let mut shift = 60i32;
    while shift >= 0 {
        let nib = ((val >> shift) & 0xf) as u8;
        let c = if nib < 10 { b'0' + nib } else { b'a' + nib - 10 };
        push_bytes(&[c]);
        shift -= 4;
    }
    push_nl();
    progress();
}

fn read_regs() -> [u64; NREG] {
    [
        regs::read_reg(REG_SMODE1),
        regs::read_reg(REG_SMODE2),
        regs::read_reg(regs::REG_DISPLAY1),
        regs::read_reg(regs::REG_DISPLAY2),
        regs::read_reg(regs::REG_DISPFB1),
        regs::read_reg(regs::REG_DISPFB2),
        regs::read_reg(regs::REG_PMODE),
        regs::read_reg(regs::REG_BGCOLOR),
        regs::read_reg(regs::REG_CSR),
    ]
}

fn log_regs(tag: &str, phase: usize, vals: &[u64; NREG]) {
    mark(tag);
    let mut i = 0;
    while i < NREG {
        log_hex(REG_NAMES[i], vals[i]);
        i += 1;
    }
    unsafe { (*core::ptr::addr_of_mut!(CAPTURED))[phase] = *vals };
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
    progress();
}

fn hold_ms(ms: u32) {
    let mut left = ms;
    while left > 0 {
        let step = if left > 1000 { 1000 } else { left };
        delay_ms(step);
        left -= step;
    }
}

fn wait_finish_bounded() -> bool {
    let start = prussia_kernel::timers::cpu_ticks();
    loop {
        if regs::read_reg(regs::REG_CSR) & 2 != 0 {
            return true;
        }
        if prussia_kernel::timers::cpu_ticks().wrapping_sub(start) > 294_912_000 {
            return false;
        }
    }
}

/// The single mc0 flush of the whole run.
fn log_flush_once() {
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T28.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
    progress();
}

// ---- embedded 3x5 font (hex digits + space + minus) ----
// Each glyph: 5 rows, 3 bits each, MSB = left pixel.
fn glyph(c: u8) -> [u8; 5] {
    match c {
        b'0' => [7, 5, 5, 5, 7],
        b'1' => [2, 6, 2, 2, 7],
        b'2' => [7, 1, 7, 4, 7],
        b'3' => [7, 1, 7, 1, 7],
        b'4' => [5, 5, 7, 1, 1],
        b'5' => [7, 4, 7, 1, 7],
        b'6' => [7, 4, 7, 5, 7],
        b'7' => [7, 1, 1, 2, 2],
        b'8' => [7, 5, 7, 5, 7],
        b'9' => [7, 5, 7, 1, 7],
        b'A' => [2, 5, 7, 5, 5],
        b'B' => [6, 5, 6, 5, 6],
        b'C' => [7, 4, 4, 4, 7],
        b'D' => [6, 5, 5, 5, 6],
        b'E' => [7, 4, 6, 4, 7],
        b'F' => [7, 4, 6, 4, 4],
        b'-' => [0, 0, 7, 0, 0],
        _ => [0, 0, 0, 0, 0],
    }
}

const PX_W: u32 = 4;
const PX_H: u32 = 3;
const CHAR_ADV: u32 = 16;
const LINE_H: u32 = 20;

struct Canvas<'a> {
    sender: &'a mut GifSender,
    packet: Packet,
    rects: u32,
}

impl<'a> Canvas<'a> {
    fn flush(&mut self) {
        self.packet.finish();
        self.sender.send(&mut self.packet);
        self.packet = Packet::new();
        self.rects = 0;
        let _ = wait_finish_bounded();
        progress();
    }

    fn rect(&mut self, x: u32, y: u32, w: u32, h: u32, r: u8, g: u8, b: u8) {
        self.packet.fill_rect(x, y, w, h, r, g, b);
        self.rects += 1;
        if self.rects >= 180 {
            self.flush();
        }
    }

    fn text(&mut self, mut x: u32, y: u32, s: &[u8], color: (u8, u8, u8)) {
        for &c in s {
            let g = glyph(c);
            let mut row = 0u32;
            while row < 5 {
                let bits = g[row as usize];
                let mut col = 0u32;
                while col < 3 {
                    if bits & (4u8 >> col) != 0 {
                        self.rect(
                            x + col * PX_W,
                            y + row * PX_H,
                            PX_W,
                            PX_H,
                            color.0,
                            color.1,
                            color.2,
                        );
                    }
                    col += 1;
                }
                row += 1;
            }
            x += CHAR_ADV;
        }
    }
}

fn hex16(val: u64) -> [u8; 16] {
    let mut out = [0u8; 16];
    let mut i = 0;
    while i < 16 {
        let nib = ((val >> (60 - 4 * i)) & 0xf) as u8;
        out[i] = if nib < 10 { b'0' + nib } else { b'A' + nib - 10 };
        i += 1;
    }
    out
}

fn draw_readout(sender: &mut GifSender, fb: &Framebuffer) {
    let mut packet = Packet::new();
    packet.setup_environment(fb);
    packet.finish();
    sender.send(&mut packet);
    let _ = wait_finish_bounded();

    let mut canvas = Canvas {
        sender,
        packet: Packet::new(),
        rects: 0,
    };
    canvas.rect(0, 0, 640, 512, 0, 0, 0);
    canvas.flush();

    let colors: [(u8, u8, u8); 4] = [
        (255, 255, 255),
        (120, 255, 120),
        (120, 200, 255),
        (255, 220, 120),
    ];
    let captured = unsafe { &*core::ptr::addr_of!(CAPTURED) };
    let mut row: u32 = 0;
    let mut phase = 0usize;
    while phase < 4 {
        let mut j = 0usize;
        while j < 6 {
            let y = 8 + row * LINE_H;
            let mut label = [b'0', b'0', b' '];
            label[0] = b'0' + (row / 10) as u8;
            label[1] = b'0' + (row % 10) as u8;
            canvas.text(16, y, &label, colors[phase]);
            let val = captured[phase][SCREEN_IDX[j]];
            canvas.text(16 + 3 * CHAR_ADV, y, &hex16(val), colors[phase]);
            row += 1;
            progress();
            j += 1;
        }
        canvas.flush();
        phase += 1;
    }
    canvas.flush();
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    progress();

    // Watchdog first: if FileIo::init wedges, we exit instead
    // of needing a power cycle (HW_T15 lesson).
    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(WD_STACK)).0 };
    if let Ok(th) = Thread::create(watchdog, stack, 60) {
        if th.start(core::ptr::null_mut()).is_ok() {
            core::mem::forget(th);
        }
    }

    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    mark("fileio ok");
    mark("wd started");

    // Entry GS state (uLaunchELF left it running; converter locked).
    let e_smode1 = regs::read_reg(REG_SMODE1);
    let e_smode2 = regs::read_reg(REG_SMODE2);
    let e_disp1 = regs::read_reg(regs::REG_DISPLAY1);
    let e_disp2 = regs::read_reg(regs::REG_DISPLAY2);
    let e_dispfb1 = regs::read_reg(regs::REG_DISPFB1);
    let e_dispfb2 = regs::read_reg(regs::REG_DISPFB2);
    let e_pmode = regs::read_reg(regs::REG_PMODE);
    let e_bgcolor = regs::read_reg(regs::REG_BGCOLOR);
    let entry = read_regs();
    log_regs("entry regs:", 0, &entry);
    // Flush after every phase: a later GIF send may hang, and the
    // mc0 file must already hold the readbacks collected so far.
    log_flush_once();

    let fb = match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 640,
            height: 512,
            psm: Psm::Ps32,
        },
        None => prussia_kernel::exit(3),
    };
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };

    // Phase 1: PAL init + GREEN fill.
    let display = Display::init(fb, VideoMode::PAL);
    let after_pal = read_regs();
    log_regs("after PAL init:", 1, &after_pal);
    log_flush_once();
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 512, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p1 pal fill finish ok" } else { "p1 pal fill TIMEOUT" });
    hold_ms(5000);

    // Phase 2: NTSC init + BLUE fill.
    let display = Display::init(fb, VideoMode::NTSC);
    let after_ntsc = read_regs();
    log_regs("after NTSC init:", 2, &after_ntsc);
    log_flush_once();
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 512, 0, 0, 255);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p2 ntsc fill finish ok" } else { "p2 ntsc fill TIMEOUT" });
    hold_ms(5000);

    // Phase 3: restore entry register values verbatim.
    if e_smode1 != 0 {
        regs::write_reg(REG_SMODE1, e_smode1);
        regs::write_reg(REG_SMODE2, e_smode2);
    } else {
        mark("entry smode1=0, skip smode restore");
    }
    regs::write_reg(regs::REG_DISPLAY1, e_disp1);
    regs::write_reg(regs::REG_DISPLAY2, e_disp2);
    regs::write_reg(regs::REG_DISPFB1, e_dispfb1);
    regs::write_reg(regs::REG_DISPFB2, e_dispfb2);
    regs::write_reg(regs::REG_BGCOLOR, e_bgcolor);
    regs::write_reg(regs::REG_PMODE, e_pmode);
    let after_restore = read_regs();
    log_regs("after restore:", 3, &after_restore);
    log_flush_once();
    hold_ms(2000);

    // Phase 4: on-screen readout in the entry CMOD timing.
    let entry_cmod = (entry[0] >> 13) & 7;
    let mode = if entry_cmod == 3 {
        VideoMode::PAL
    } else {
        VideoMode::NTSC
    };
    let display = Display::init(fb, mode);
    display.clear_finish_flag();
    mark("p4 readout drawn next");
    draw_readout(&mut sender, &fb);
    mark("p4 readout on screen, holding");
    hold_ms(10000);

    // Single mc0 flush, then restore entry timing for a clean
    // exit back to the launcher menu.
    log_flush_once();
    mark("flushed mc0:/T28.TXT");
    if e_smode1 != 0 {
        regs::write_reg(REG_SMODE1, e_smode1);
        regs::write_reg(REG_SMODE2, e_smode2);
    }
    regs::write_reg(regs::REG_DISPLAY1, e_disp1);
    regs::write_reg(regs::REG_DISPLAY2, e_disp2);
    regs::write_reg(regs::REG_DISPFB1, e_dispfb1);
    regs::write_reg(regs::REG_DISPFB2, e_dispfb2);
    regs::write_reg(regs::REG_BGCOLOR, e_bgcolor);
    regs::write_reg(regs::REG_PMODE, e_pmode);
    mark("done");
    prussia_kernel::exit(0);
}
