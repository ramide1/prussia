//! Reset-vs-adopt discriminator: Phase A programs DISPFB/DISPLAY/
//! PMODE onto the CRT configuration uLaunchELF left running (NO GS
//! reset, NO SetGsCrt) and draws green; Phase B PMODE-off + SLBG=1 +
//! BGCOLOR green; Phase C full Display::init (GS reset + SetGsCrt)
//! + green again. Markers to mc0:/T22.TXT.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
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
        if let Ok(mut f) = io.open("mc0:/T22.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t22] {}", s);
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

fn env_and_green(sender: &mut GifSender, fb: &Framebuffer) {
    let mut packet = Packet::new();
    packet.setup_environment(fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, fb.width, fb.height, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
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
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };

    // Phase A: adopt running CRT (no GS reset, no SetGsCrt).
    regs::write_reg(regs::REG_DISPLAY1, regs::set_display(652, 50, 3, 0, 2559, 447));
    regs::write_reg(regs::REG_DISPLAY2, regs::set_display(652, 50, 3, 0, 2559, 446));
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 0, 0));
    let fbp = (fb.address >> 11) as u64;
    regs::write_reg(regs::REG_DISPFB1, regs::set_dispfb(fbp, 10, 0, 0, 0));
    regs::write_reg(regs::REG_DISPFB2, regs::set_dispfb(fbp, 10, 0, 0, 1));
    regs::write_reg(regs::REG_PMODE, regs::set_pmode(1, 1, 1, 0, 0, 0x70));
    mark("adopt-init");
    env_and_green(&mut sender, &fb);
    mark(if wait_finish_bounded() { "adopt finish ok" } else { "adopt finish TIMEOUT" });
    delay_ms(3000);

    // Phase B: read circuits off + SLBG=1 + BGCOLOR green.
    regs::write_reg(regs::REG_PMODE, regs::set_pmode(0, 0, 0, 0, 1, 0));
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 255, 0));
    mark("pmode-off slbg bgcolor-green");
    delay_ms(2000);

    // Phase C: full reset path (control).
    let _display = Display::init(fb, VideoMode::NTSC);
    mark("reset-init");
    env_and_green(&mut sender, &fb);
    mark(if wait_finish_bounded() { "reset finish ok" } else { "reset finish TIMEOUT" });
    delay_ms(3000);

    mark("done");
    prussia_kernel::exit(0);
}
