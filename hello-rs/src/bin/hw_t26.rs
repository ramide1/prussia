//! Register-readback discriminator after HW_T22..T25 (all
//! black / converter "no signal" on HW while the ps2sdk vu1
//! oracle renders on the same converter):
//! P0 logs rom0:ROMVER bytes + entry GS regs (SMODE1/2,
//! DISPLAY1/2, DISPFB1/2, PMODE, CSR) left by uLaunchELF.
//! P1 Display::init(PAL) + GREEN fill, readback after init.
//! P2 Display::init(NTSC) + BLUE fill, readback after init.
//! P3 restores the entry register values verbatim (no fill:
//! readout shows the last fill in entry timing if lock returns).
//! Markers+readbacks flushed to mc0:/T26.TXT, watchdog-guarded.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::regs;
use prussia_gs::{Display, GifSender, Packet};
use prussia_kernel::thread::Thread;

const REG_SMODE1: usize = 0x1200_0010;
const REG_SMODE2: usize = 0x1200_0020;

static mut LOG_BUF: [u8; 8192] = [0; 8192];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;
static mut HEARTBEAT: u32 = 0;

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

fn log_flush() {
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T26.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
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

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t26] {}", s);
    push_bytes(s.as_bytes());
    push_bytes(b"\n");
    log_flush();
    progress();
}

fn log_hex(label: &str, val: u64) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t26] {}={:016x}", label, val);
    push_bytes(label.as_bytes());
    push_bytes(b"=");
    let mut shift = 60i32;
    while shift >= 0 {
        let nib = ((val >> shift) & 0xf) as u8;
        let c = if nib < 10 { b'0' + nib } else { b'a' + nib - 10 };
        push_bytes(&[c]);
        shift -= 4;
    }
    push_bytes(b"\n");
    log_flush();
    progress();
}

fn log_regs(tag: &str) {
    mark(tag);
    log_hex("SMODE1", regs::read_reg(REG_SMODE1));
    log_hex("SMODE2", regs::read_reg(REG_SMODE2));
    log_hex("DISPLAY1", regs::read_reg(regs::REG_DISPLAY1));
    log_hex("DISPLAY2", regs::read_reg(regs::REG_DISPLAY2));
    log_hex("DISPFB1", regs::read_reg(regs::REG_DISPFB1));
    log_hex("DISPFB2", regs::read_reg(regs::REG_DISPFB2));
    log_hex("PMODE", regs::read_reg(regs::REG_PMODE));
    log_hex("BGCOLOR", regs::read_reg(regs::REG_BGCOLOR));
    log_hex("CSR", regs::read_reg(regs::REG_CSR));
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
    progress();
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

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    progress();
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    mark("fileio ok");

    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(WD_STACK)).0 };
    if let Ok(th) = Thread::create(watchdog, stack, 60) {
        if th.start(core::ptr::null_mut()).is_ok() {
            core::mem::forget(th);
            mark("wd started");
        }
    }

    // ROMVER bytes (region char at index 4 decides PAL in ps2sdk).
    match unsafe { &*core::ptr::addr_of!(IO) }.as_ref().unwrap().open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            let mut buf = [0u8; 16];
            match f.read(&mut buf) {
                Ok(n) => {
                    push_bytes(b"ROMVER=");
                    for &b in &buf[..n] {
                        let c = if (0x20..0x7f).contains(&b) { b } else { b'.' };
                        push_bytes(&[c]);
                    }
                    push_bytes(b"\n");
                    log_flush();
                }
                Err(_) => mark("romver read err"),
            }
            let _ = f.close();
        }
        Err(_) => mark("romver open err"),
    }

    // Entry GS state (uLaunchELF left it running; converter locked).
    let e_smode1 = regs::read_reg(REG_SMODE1);
    let e_smode2 = regs::read_reg(REG_SMODE2);
    let e_disp1 = regs::read_reg(regs::REG_DISPLAY1);
    let e_disp2 = regs::read_reg(regs::REG_DISPLAY2);
    let e_dispfb1 = regs::read_reg(regs::REG_DISPFB1);
    let e_dispfb2 = regs::read_reg(regs::REG_DISPFB2);
    let e_pmode = regs::read_reg(regs::REG_PMODE);
    let e_bgcolor = regs::read_reg(regs::REG_BGCOLOR);
    log_regs("entry regs:");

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
    let display = Display::init(fb, VideoMode::Pal);
    log_regs("after PAL init:");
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
    delay_ms(5000);

    // Phase 2: NTSC init + BLUE fill.
    let display = Display::init(fb, VideoMode::Ntsc);
    log_regs("after NTSC init:");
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
    delay_ms(5000);

    // Phase 3: restore entry register values verbatim.
    regs::write_reg(REG_SMODE1, e_smode1);
    regs::write_reg(REG_SMODE2, e_smode2);
    regs::write_reg(regs::REG_DISPLAY1, e_disp1);
    regs::write_reg(regs::REG_DISPLAY2, e_disp2);
    regs::write_reg(regs::REG_DISPFB1, e_dispfb1);
    regs::write_reg(regs::REG_DISPFB2, e_dispfb2);
    regs::write_reg(regs::REG_BGCOLOR, e_bgcolor);
    regs::write_reg(regs::REG_PMODE, e_pmode);
    log_regs("after restore:");
    delay_ms(5000);

    mark("done");
    prussia_kernel::exit(0);
}
