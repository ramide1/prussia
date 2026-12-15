//! SIF2 arm v2: snapshot all SIF0/1/2 DMAC regs at boot/init/after
//! set_dchain (mc0:/T11.TXT), then arm SIF2 with TADR copied from the
//! kernel-armed SIF0 channel + CHCR chain|TIE|STR, then read ROMVER.
//! Last log line on the card after a reset localises the wedge.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};

static mut LOG_BUF: [u8; 4096] = [0; 4096];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;

fn log_flush() {
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T11.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t11] {}", s);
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
    let mut s = LineBuf::new();
    let _ = write!(
        s,
        "{} s0 c{:08x} m{:08x} q{:08x} t{:08x}",
        tag,
        reg(0x1000_c000),
        reg(0x1000_c010),
        reg(0x1000_c020),
        reg(0x1000_c030)
    );
    log_line(s.as_str());
    let mut s = LineBuf::new();
    let _ = write!(
        s,
        "{} s1 c{:08x} m{:08x} q{:08x} t{:08x}",
        tag,
        reg(0x1000_c400),
        reg(0x1000_c410),
        reg(0x1000_c420),
        reg(0x1000_c430)
    );
    log_line(s.as_str());
    let mut s = LineBuf::new();
    let _ = write!(
        s,
        "{} s2 c{:08x} m{:08x} q{:08x} t{:08x}",
        tag,
        reg(0x1000_c800),
        reg(0x1000_c810),
        reg(0x1000_c820),
        reg(0x1000_c830)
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
    if unsafe { (*core::ptr::addr_of!(LOG_LEN)) > 0 } {
        log_flush();
    }
    snap("init");
    prussia_kernel::sifdma::set_dchain();
    snap("dchain");

    log_line("pre-arm2");
    let sif0_tadr = reg(0x1000_c030);
    unsafe {
        core::ptr::write_volatile(0x1000_c830 as *mut u32, sif0_tadr);
        core::ptr::write_volatile(0x1000_c800 as *mut u32, 0x184);
    }
    snap("armed");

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
