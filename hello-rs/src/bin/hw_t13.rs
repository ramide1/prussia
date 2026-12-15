//! SIF2 sane-arm + watchdog thread: arms EE SIF2 with MADR/QWC/TADR
//! copied from the live SIF0 channel, then reads rom0:ROMVER. A
//! watchdog thread exits the process if the main thread makes no
//! progress for 8 s (no reset needed); stage markers in mc0:/T13.TXT
//! (flushed before each risky step) localise any wedge.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};
use prussia_kernel::thread::Thread;

static mut LOG_BUF: [u8; 4096] = [0; 4096];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;
static mut HEARTBEAT: u32 = 0;
static mut STAGE: u32 = 0;

#[repr(align(16))]
struct StackBuf([u8; 16384]);
static mut WD_STACK: StackBuf = StackBuf([0; 16384]);

fn progress(stage: u32) {
    unsafe {
        *core::ptr::addr_of_mut!(STAGE) = stage;
        *core::ptr::addr_of_mut!(HEARTBEAT) = prussia_kernel::timers::cpu_ticks();
    }
    let _ = writeln!(prussia_debug::EEOut, "[hw_t13] stage {}", stage);
}

/// Watchdog: if the main thread stops advancing HEARTBEAT for 8 s
/// (wedged RPC/DMA), exit the process so the launcher regains control
/// without a reset. The last flushed marker names the stage.
extern "C" fn watchdog(_arg: *mut core::ffi::c_void) -> ! {
    loop {
        let last = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(HEARTBEAT)) };
        let now = prussia_kernel::timers::cpu_ticks();
        // Trip after 8 s without progress (147.456 MHz Count).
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
        if let Ok(mut f) = io.open("mc0:/T13.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t13] {}", s);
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
}

fn reg(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn snap(tag: &str) {
    for (name, base) in [("s0", 0x1000_c000usize), ("s1", 0x1000_c400), ("s2", 0x1000_c800)] {
        let mut s = LineBuf::new();
        let _ = write!(
            s,
            "{} {} c{:08x} m{:08x} q{:08x} t{:08x}",
            tag,
            name,
            reg(base),
            reg(base + 0x10),
            reg(base + 0x20),
            reg(base + 0x30)
        );
        log_line(s.as_str());
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    progress(1);
    snap("boot");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    log_flush();
    snap("init");
    progress(2);

    // Watchdog thread (best effort).
    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(WD_STACK)).0 };
    match Thread::create(watchdog, stack, 60) {
        Ok(th) => match th.start(core::ptr::null_mut()) {
            Ok(()) => {
                core::mem::forget(th);
                log_line("wd started");
            }
            Err(_) => log_line("wd start err"),
        },
        Err(_) => log_line("wd create err"),
    }
    progress(3);

    log_line("pre-arm");
    let (madr, tadr) = (reg(0x1000_c010), reg(0x1000_c030));
    unsafe {
        core::ptr::write_volatile(0x1000_e010 as *mut u32, 1 << 7);
        core::ptr::write_volatile(0x1000_c810 as *mut u32, madr);
        core::ptr::write_volatile(0x1000_c820 as *mut u32, 0);
        core::ptr::write_volatile(0x1000_c830 as *mut u32, tadr);
        core::ptr::write_volatile(0x1000_c800 as *mut u32, 0x184);
    }
    progress(4);
    snap("armed");

    log_line("pre-open");
    progress(5);
    let io = unsafe { (*core::ptr::addr_of!(IO)).as_ref().unwrap() };
    match io.open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            log_line("post-open pre-read");
            progress(6);
            let mut buf = [0u8; 8];
            match f.read(&mut buf) {
                Ok(n) => {
                    let mut s = LineBuf::new();
                    let _ = write!(s, "read ok n={} bytes={:02x?}", n, buf);
                    log_line(s.as_str());
                }
                Err(_) => log_line("read err"),
            }
            let _ = f.close();
        }
        Err(_) => log_line("open err"),
    }
    progress(7);
    log_line("done");
    prussia_kernel::exit(0);
}

struct LineBuf {
    buf: [u8; 160],
    len: usize,
}

impl LineBuf {
    fn new() -> Self {
        Self { buf: [0; 160], len: 0 }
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
