//! SIF2 discriminator (single HW run): separates "IOP fileio
//! thread stuck in its `sceSifDmaStat` chunk loop" from "EE
//! lost the reply packet after the bulk DMA" after a
//! uLaunchELF launch. Stages, each flushed to mc0:/T29.TXT
//! before proceeding (writes work on HW; reads wedge bounded
//! by the 2 s completion timeout in `File::read`):
//!   S1 create+write+close mc0:/T29.BIN (known pattern)
//!   S2 read it back (bounded) -> ok bytes / timeout error
//!   S3 read rom0:ROMVER (bounded; historically the wedge)
//!   S4 small RPC probe (seek to 0 on the still-open file):
//!      completes => IOP handler returned (EE-side rend loss);
//!      never completes (watchdog exits) => IOP thread stuck
//!   S5 read again (channel recovery probe)
//! Watchdog exits the process after 8 s without progress, so
//! the worst case is a clean return to the launcher with
//! T29.TXT holding every flushed stage. Note: this diagnostic
//! intentionally reads rom0:, which older HW tests avoided —
//! safe here only because reads are bounded now.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, SeekFrom, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC, O_WRONLY};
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
        if let Ok(mut f) = io.open("mc0:/T29.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
    progress();
}

/// Append `s` + newline to the RAM log, mirror to EEOut, and
/// flush the whole log to mc0: (writes are the reliable
/// direction on HW; each flush re-truncates T29.TXT).
fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t29] {}", s);
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(LOG_BUF) };
    let lenp = unsafe { &mut *core::ptr::addr_of_mut!(LOG_LEN) };
    for &b in s.as_bytes() {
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

fn hex_bytes(bytes: &[u8]) -> [u8; 48] {
    let mut out = [0u8; 48];
    let mut i = 0;
    while i < bytes.len() && i < 16 {
        let b = bytes[i];
        let hi = char::from_digit((b >> 4) as u32, 16).unwrap_or('?') as u8;
        let lo = char::from_digit((b & 0xf) as u32, 16).unwrap_or('?') as u8;
        out[i * 2] = hi;
        out[i * 2 + 1] = lo;
        i += 1;
    }
    if i < 16 {
        out[i * 2] = b'.';
    }
    out
}

const PATTERN: &[u8] = b"PRUSSIA-T29-PATTERN-0123456789ABCDEF";

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    progress();

    // Watchdog first (bounded reads return errors in <=2 s, but
    // the S4 seek probe below is an unbounded small RPC).
    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(WD_STACK)).0 };
    if let Ok(th) = Thread::create(watchdog, stack, 60) {
        if th.start(core::ptr::null_mut()).is_ok() {
            core::mem::forget(th);
        }
    }

    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => prussia_kernel::exit(1),
    };
    unsafe { *core::ptr::addr_of_mut!(IO) = Some(io) };
    mark("S0 fileio ok");

    // S1: create + write the pattern file, close.
    match io_ref().open("mc0:/T29.BIN", O_WRONLY | O_CREAT | O_TRUNC) {
        Ok(mut f) => match f.write(PATTERN) {
            Ok(n) => {
                let _ = f.close();
                mark(if n == PATTERN.len() { "S1 write ok" } else { "S1 write short" });
            }
            Err(_) => mark("S1 write ERR"),
        },
        Err(_) => mark("S1 open ERR"),
    }

    // S2: read it back (bounded). Keep the file open for S4.
    let mut file2 = match io_ref().open("mc0:/T29.BIN", O_RDONLY) {
        Ok(f) => {
            mark("S2 open ok");
            Some(f)
        }
        Err(_) => {
            mark("S2 open ERR");
            None
        }
    };
    if let Some(f) = file2.as_mut() {
        let mut buf = [0u8; 64];
        match f.read(&mut buf) {
            Ok(n) => {
                let ok = n == PATTERN.len() && &buf[..n] == PATTERN;
                let hex = hex_bytes(&buf[..core::cmp::min(n, 16)]);
                let hexs = core::str::from_utf8(&hex[..32]).unwrap_or("?");
                mark(if ok {
                    "S2 read ok pattern-match"
                } else {
                    "S2 read ok MISMATCH"
                });
                let _ = writeln!(prussia_debug::EEOut, "[hw_t29] S2 hex={}", hexs);
            }
            Err(e) => {
                let mut s = [0u8; 32];
                let txt = format_read_err(e, &mut s);
                mark(txt);
            }
        }
    }

    // S3: rom0:ROMVER read (bounded). Marker flushed first: a
    // hang inside open (unbounded RPC wait) leaves this as the
    // last line, separating open-wedge from read-wedge.
    mark("S3 romver start");
    match io_ref().open("rom0:ROMVER", O_RDONLY) {
        Ok(mut f) => {
            let mut buf = [0u8; 16];
            match f.read(&mut buf) {
                Ok(n) => {
                    let hex = hex_bytes(&buf[..core::cmp::min(n, 16)]);
                    let hexs = core::str::from_utf8(&hex[..32]).unwrap_or("?");
                    let mut line = [0u8; 40];
                    let pre = b"S3 romver ok ";
                    line[..pre.len()].copy_from_slice(pre);
                    line[pre.len()..pre.len() + 32].copy_from_slice(hexs.as_bytes());
                    mark(core::str::from_utf8(&line[..pre.len() + 32]).unwrap_or("S3"));
                }
                Err(e) => {
                    let mut s = [0u8; 32];
                    mark(format_read_err(e, &mut s));
                }
            }
        }
        Err(_) => mark("S3 romver open ERR"),
    }

    // S4: small-RPC probe on the still-open S2 file (seek).
    // Flushed BEFORE the call: if this never completes, the
    // watchdog exits with S4-start as the last line, proving
    // the IOP fileio thread is stuck in the read handler.
    mark("S4 seek probe start");
    if let Some(f) = file2.as_mut() {
        match f.seek(0, SeekFrom::Start) {
            Ok(_) => mark("S4 seek ok (IOP handler returned)"),
            Err(_) => mark("S4 seek ERR (IOP handler returned)"),
        }
        // S5: recovery read on the same handle.
        let mut buf = [0u8; 16];
        match f.read(&mut buf) {
            Ok(n) => {
                let mut s = [0u8; 32];
                mark(format_read_ok("S5 read ok n=", n, &mut s));
            }
            Err(e) => {
                let mut s = [0u8; 32];
                mark(format_read_err(e, &mut s));
            }
        }
    } else {
        mark("S4 skipped (no open file)");
    }

    mark("done");
    prussia_kernel::exit(0);
}

fn io_ref() -> &'static FileIo {
    unsafe { (*core::ptr::addr_of!(IO)).as_ref().unwrap() }
}

fn put_dec(buf: &mut [u8; 32], mut pos: usize, v: i32) -> usize {
    let mut tmp = [0u8; 12];
    let mut t = 0;
    let mut x = (v as i64).unsigned_abs();
    loop {
        tmp[t] = b'0' + (x % 10) as u8;
        t += 1;
        x /= 10;
        if x == 0 {
            break;
        }
    }
    if v < 0 && pos < 32 {
        buf[pos] = b'-';
        pos += 1;
    }
    while t > 0 && pos < 32 {
        t -= 1;
        buf[pos] = tmp[t];
        pos += 1;
    }
    pos
}

fn format_read_err<'a>(e: prussia_sif::SifError, buf: &'a mut [u8; 32]) -> &'a str {
    let pre = b"read ERR ";
    buf[..pre.len()].copy_from_slice(pre);
    let end = put_dec(buf, pre.len(), e.0);
    core::str::from_utf8(&buf[..end]).unwrap_or("read ERR")
}

fn format_read_ok<'a>(prefix: &str, n: usize, buf: &'a mut [u8; 32]) -> &'a str {
    let pre = prefix.as_bytes();
    let take = core::cmp::min(pre.len(), 32);
    buf[..take].copy_from_slice(&pre[..take]);
    let end = put_dec(buf, take, n as i32);
    core::str::from_utf8(&buf[..end]).unwrap_or("read ok")
}
