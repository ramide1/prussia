//! Full SIF re-init test (ps2sdk HasIopRebooted path): dump kernel
//! SIF1 chain template, normal init, then rpc::exit() +
//! FileIo::init() again (ExitCmd clears kernel chain flags; InitCmd
//! then runs the full sceSifSetDChain setup). Snapshot SIF2 regs and
//! read rom0:ROMVER. Watchdog auto-exits after 8 s without progress.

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

static mut SUPPRESS_FLUSH: bool = false;

fn log_flush() {
    if unsafe { *core::ptr::addr_of!(SUPPRESS_FLUSH) } {
        return;
    }
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T15.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t15] {}", s);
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

fn dump_words(tag: &str, addr: usize, n: usize) {
    for i in 0..n {
        let w = unsafe { core::ptr::read_volatile((addr + i * 4) as *const u32) };
        let mut s = LineBuf::new();
        let _ = write!(s, "{}[{}]={:08x}", tag, i, w);
        log_line(s.as_str());
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    progress();
    // Kernel SIF1 send-chain template left by boot/uLaunchELF.
    let s1_tadr = reg(0x1000_c430) as usize;
    {
        let mut s = LineBuf::new();
        let _ = write!(s, "boot s1 tadr={:08x}", s1_tadr);
        log_line(s.as_str());
    }
    if s1_tadr != 0 {
        dump_words("s1chain", s1_tadr, 8);
    }
    snap("boot");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    log_flush();
    snap("init");
    progress();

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
    progress();

    log_line("pre-exit");
    unsafe { *core::ptr::addr_of_mut!(SUPPRESS_FLUSH) = true; }
    prussia_sif::rpc::exit();
    progress();
    log_line("post-exit (flush suppressed)");
    let io2 = match FileIo::init() {
        Ok(io) => io,
        Err(_) => {
            log_line("reinit err");
            prussia_kernel::exit(2);
        }
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io2) };
    unsafe { *core::ptr::addr_of_mut!(SUPPRESS_FLUSH) = false; }
    progress();
    log_flush();
    snap("reinit");

    log_line("pre-open");
    progress();
    let io = unsafe { (*core::ptr::addr_of!(IO)).as_ref().unwrap() };
    match io.open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            log_line("post-open pre-read");
            progress();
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
    progress();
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
