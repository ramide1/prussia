//! Display-vs-draw discriminator: after Display::init (640x448
//! NTSC FIELD), set BGCOLOR green (privileged register, no GIF
//! packet) for 3 s, then env+green fill via GIF for 3 s. Green at
//! step 1 => display path OK, GIF drawing broken. Still black =>
//! display output path (PMODE/SMODE/DISPFB) broken. Markers to
//! mc0:/T20.TXT; watchdog auto-exits after 8 s idle.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::regs;
use prussia_gs::{Display, GifSender, Packet};
use prussia_kernel::thread::Thread;

static mut LOG_BUF: [u8; 2048] = [0; 2048];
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
        if let Ok(mut f) = io.open("mc0:/T20.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t20] {}", s);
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
    log_flush();
    progress();
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
    progress();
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

    let fb = match vram_allocate(640, 448, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 640,
            height: 448,
            psm: Psm::Ps32,
        },
        None => prussia_kernel::exit(3),
    };
    let _display = Display::init(fb, VideoMode::NTSC);
    mark("post-displayinit");

    // Step 1: BGCOLOR green (no GIF involved).
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 255, 0));
    mark("bgcolor green");
    delay_ms(3000);

    // Step 2: back to black bgcolor, then GIF green fill.
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 0, 0));
    mark("pre-green");
    if let Some(mut sender) = GifSender::new() {
        let mut packet = Packet::new();
        packet.setup_environment(&fb);
        packet.finish();
        sender.send(&mut packet);
        let mut packet = Packet::new();
        packet.fill_rect(0, 0, 640, 448, 0, 255, 0);
        packet.finish();
        sender.send(&mut packet);
    }
    mark("post-green");
    delay_ms(3000);

    mark("done");
    prussia_kernel::exit(0);
}
