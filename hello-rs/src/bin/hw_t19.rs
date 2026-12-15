//! Draw-path discriminator (640x448 NTSC FIELD): after Display::init,
//! send env+green, bounded-poll CSR FINISH (logs csr), then a second
//! green fill with atest DISABLED. Markers to mc0:/T19.TXT in order;
//! watchdog auto-exits after 8 s idle. Green after fill2 only =>
//! atest-vs-zeroed-VRAM culprit. No FINISH => GIF path3 not processing.

#![no_std]
#![no_main]

#![feature(asm_experimental_arch)]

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
        if let Ok(mut f) = io.open("mc0:/T19.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t19] {}", s);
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

/// Bounded FINISH poll (~2 s by COP0); returns (finished, csr).
fn wait_finish_bounded() -> (bool, u64) {
    let start = prussia_kernel::timers::cpu_ticks();
    loop {
        let csr = regs::read_reg(regs::REG_CSR);
        if csr & 2 != 0 {
            return (true, csr);
        }
        if prussia_kernel::timers::cpu_ticks().wrapping_sub(start) > 294_912_000 {
            return (false, csr);
        }
    }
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
    {
        let mut s = LineBuf::new();
        let _ = write!(s, "csr={:016x}", regs::read_reg(regs::REG_CSR));
        mark(s.as_str());
    }

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };

    // Fill 1: normal environment (atest NOTEQUAL vs fb content).
    mark("pre-green1");
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 448, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    let (fin, csr) = wait_finish_bounded();
    {
        let mut s = LineBuf::new();
        let _ = write!(s, "finish1={} csr={:016x}", fin, csr);
        mark(s.as_str());
    }
    delay_ms(1000);

    // Fill 2: atest disabled (TEST aten=0), then green again.
    mark("pre-green2");
    let mut packet = Packet::new();
    packet.tag_packed(1);
    // TEST_1 = 0x47: aten=0, atmeth=0, atref=0, atfail=0(KFA), daten=0, datmd=0, zten=1, ztmeth=ALLPASS(1)
    packet.push_raw(0x0002_0000);
    packet.push_raw(0x47);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 448, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    let (fin, csr) = wait_finish_bounded();
    {
        let mut s = LineBuf::new();
        let _ = write!(s, "finish2={} csr={:016x}", fin, csr);
        mark(s.as_str());
    }
    delay_ms(3000);

    mark("done");
    prussia_kernel::exit(0);
}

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
