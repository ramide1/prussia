//! Phase discriminator after HW_T22 (all phases black on HW
//! while the ps2sdk vu1 oracle renders on the same setup):
//! P1 Display::init at upstream vu1 dims (640x512) + GIF
//! fill_rect GREEN; P2 GIF triangle BLUE (prim_triangle);
//! P3 PMODE off + SLBG + BGCOLOR RED (no GIF at all).
//! Markers to mc0:/T23.TXT, watchdog-guarded.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::packet::Vertex;
use prussia_gs::regs;
use prussia_gs::{Display, GifSender, Packet};
use prussia_kernel::thread::Thread;

static mut LOG_BUF: [u8; 4096] = [0; 4096];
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
        if let Ok(mut f) = io.open("mc0:/T23.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t23] {}", s);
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

    // Phase 1: full Display::init (upstream vu1 dims) + GIF fill GREEN.
    let display = Display::init(fb, VideoMode::Ntsc);
    mark("p1 init done");
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 512, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p1 fill finish ok" } else { "p1 fill TIMEOUT" });
    delay_ms(4000);

    // Phase 2: GIF triangle BLUE.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    let v = |x: f32, y: f32| Vertex::colored([0, 0, 255, 0x80], x, y);
    packet.prim_triangle([v(-300.0, -200.0), v(300.0, -200.0), v(0.0, 200.0)], false);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p2 tri finish ok" } else { "p2 tri TIMEOUT" });
    delay_ms(4000);

    // Phase 3: PMODE off + SLBG + BGCOLOR RED (no GIF).
    regs::write_reg(regs::REG_PMODE, regs::set_pmode(0, 0, 0, 0, 1, 0));
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(255, 0, 0));
    mark("p3 bgcolor red");
    delay_ms(4000);

    mark("done");
    prussia_kernel::exit(0);
}
