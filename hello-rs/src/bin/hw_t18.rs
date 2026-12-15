//! Progressive (non-interlaced) display test for AV2HDMI converters
//! that reject 480i: SetGsCrt(0, NTSC, 0) with NTSC-NI geometry
//! (652,26,2560,224 from ps2sdk graph_mode table), fb 640x224,
//! PMODE non-filtered, green fill ~3 s, exit without shutdown.
//! Markers to mc0:/T18.TXT; watchdog auto-exits after 8 s idle.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::regs;
use prussia_gs::{GifSender, Packet};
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
        if let Ok(mut f) = io.open("mc0:/T18.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t18] {}", s);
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

    mark("pre-displayinit");
    let fb_addr = match vram_allocate(640, 224, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => prussia_kernel::exit(3),
    };
    // graph_set_mode(NonInterlaced, NTSC, FIELD=0, filter forced off):
    regs::write_reg(regs::REG_CSR, 1 << 9);
    regs::write_reg(regs::REG_CSR, 0);
    prussia_kernel::gs_put_imr(0x7700);
    unsafe {
        core::arch::asm!("sync", options(nostack, nomem));
        core::arch::asm!("nop", options(nostack, nomem));
    }
    prussia_kernel::set_gs_crt(0, 2, 0);
    // graph_set_screen(0,0,640,224) NTSC-NI {652,26,2560,224}, no doubling.
    let d = regs::set_display(652, 26, 3, 0, 2559, 223);
    regs::write_reg(regs::REG_DISPLAY1, d);
    regs::write_reg(regs::REG_DISPLAY2, d);
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 0, 0));
    let fbp = (fb_addr >> 11) as u64;
    regs::write_reg(regs::REG_DISPFB1, regs::set_dispfb(fbp, 10, 0, 0, 0));
    regs::write_reg(regs::REG_DISPFB2, regs::set_dispfb(fbp, 10, 0, 0, 0));
    // graph_enable_output without filter: PMODE(0,1,0,1,0,0x80).
    regs::write_reg(regs::REG_PMODE, regs::set_pmode(0, 1, 0, 1, 0, 0x80));
    mark("post-displayinit");

    mark("pre-green");
    if let Some(mut sender) = GifSender::new() {
        let fb = prussia_gs::display::Framebuffer {
            address: fb_addr,
            width: 640,
            height: 224,
            psm: Psm::Ps32,
        };
        let mut packet = Packet::new();
        packet.setup_environment(&fb);
        packet.finish();
        sender.send(&mut packet);
        let mut packet = Packet::new();
        packet.fill_rect(0, 0, 640, 224, 0, 255, 0);
        packet.finish();
        sender.send(&mut packet);
    }
    mark("post-green");
    delay_ms(3000);

    mark("done");
    prussia_kernel::exit(0);
}
