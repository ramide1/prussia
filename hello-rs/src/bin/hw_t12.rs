//! SIF2 arm v3: (a) disable SIF0 + set_dchain to test whether the ROM
//! kernel then arms the SIF2 receive chain (snapshots of all SIF0/1/2
//! DMAC regs to mc0:/T12.TXT tell); (b) if SIF2 is still zero, arm it
//! manually with MADR/QWC/TADR copied from the freshly armed SIF0
//! channel (never the garbage MADR left at boot). Then read ROMVER.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC};

static mut LOG_BUF: [u8; 4096] = [0; 4096];
static mut LOG_LEN: usize = 0;
static mut IO: Option<FileIo> = None;

static mut SUPPRESS_FLUSH: bool = false;

fn log_flush() {
    if unsafe { *core::ptr::addr_of!(SUPPRESS_FLUSH) } {
        return;
    }
    let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
    let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
    if let Some(io) = unsafe { &*core::ptr::addr_of!(IO) } {
        if let Ok(mut f) = io.open("mc0:/T12.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
}

fn log_line(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t12] {}", s);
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
    snap("boot");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    log_flush();
    snap("init");

    // (a) ROM-kernel full chain setup test. Flushes are suppressed
    // while SIF0 is off (FileIo RPC needs SIF0 packet delivery).
    log_line("pre-disable");
    unsafe { *core::ptr::addr_of_mut!(SUPPRESS_FLUSH) = true; }
    unsafe { core::ptr::write_volatile(0x1000_c000 as *mut u32, 0); }
    snap("s0off");
    prussia_kernel::sifdma::set_dchain();
    unsafe { *core::ptr::addr_of_mut!(SUPPRESS_FLUSH) = false; }
    snap("redchain");

    // (b) Manual SIF2 arm from the (re)armed SIF0 template.
    if reg(0x1000_c800) & 0x100 == 0 {
        log_line("pre-arm3");
        let (madr, tadr) = (reg(0x1000_c010), reg(0x1000_c030));
        unsafe {
            core::ptr::write_volatile(0x1000_e010 as *mut u32, 1 << 7); // clear SIF2 CIS
            core::ptr::write_volatile(0x1000_c810 as *mut u32, madr);
            core::ptr::write_volatile(0x1000_c820 as *mut u32, 0);
            core::ptr::write_volatile(0x1000_c830 as *mut u32, tadr);
            core::ptr::write_volatile(0x1000_c800 as *mut u32, 0x184);
        }
        snap("armed3");
    } else {
        log_line("kernel armed s2");
    }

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
