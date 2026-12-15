//! SIF2-arming read test: logs DMAC SIF0/SIF1/SIF2 CHCR at boot and
//! after FileIo init to mc0:/T9.TXT, force-sets the SIF dchain, logs
//! again, then reads rom0:ROMVER. If the read completes only after
//! the unconditional set_dchain, the launcher-left-disarmed SIF2
//! receive channel was the hang root cause.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};

static mut LOG_BUF: [u8; 2048] = [0; 2048];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;

fn log_flush() {
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T9.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t9] {}", s);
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

fn chcr(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn snap(tag: &str) {
    let mut s = LineBuf::new();
    let _ = write!(
        s,
        "{} sif0={:08x} sif1={:08x} sif2={:08x}",
        tag,
        chcr(0x1000_c000),
        chcr(0x1000_c400),
        chcr(0x1000_c800)
    );
    log_line(s.as_str());
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    snap("boot");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    snap("init");
    log_line("pre-dchain");
    prussia_kernel::sifdma::set_dchain();
    snap("dchain");

    log_line("pre-open");
    let io = unsafe { (*core::ptr::addr_of!(IO)).as_ref().unwrap() };
    match io.open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            log_line("post-open pre-read");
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
    log_line("done");
    prussia_kernel::exit(0);
}

struct LineBuf {
    buf: [u8; 128],
    len: usize,
}

impl LineBuf {
    fn new() -> Self {
        Self { buf: [0; 128], len: 0 }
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
