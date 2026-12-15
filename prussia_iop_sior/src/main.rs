//! `sioremote_driver` IOP module (ps2sdk
//! `iop/debug/sior` port): IOP-side serial console library
//! forwarding every operation over SIF RPC (`SIOR_IRX` =
//! 0xC001510) to the EE-side SIOR server
//! (`prussia_devices::sior`), which drives the EE SIO port.
//! Exports (`sior` v1.1): `sio_init` (4), `sio_putc` (5),
//! `sio_getc` (6), `sio_getc_block` (7), `sio_write` (8),
//! `sio_read` (9), `sio_puts` (10), `sio_putsn` (11),
//! `sio_gets` (12), `sio_flush` (13), `sio_printf` (14),
//! `sio_vprintf` (15).
//!
//! Entry binds the EE server with upstream's 15-retry loop
//! (1000 us `DelayThread` between tries) and registers the
//! export table; failure at any step is non-resident
//! (`MODULE_NO_RESIDENT_END`).
//!
//! Deviations: `sio_printf`/`sio_vprintf` format with a
//! small built-in C-printf subset (flags/width/precision
//! and `d i u x X c s p %` with `l`/`ll`/`h`/`hh`/`z`
//! length parsing) instead of upstream's full `xprintf.c`
//! engine; output is truncated at the same 2048-byte
//! buffer. The EE server must be running for the bind to
//! succeed (HW/boot order identical to upstream).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o sior.irx target/iop/release/prussia_iop_sior`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]
#![feature(c_variadic)]

extern crate panic_halt;

use core::ffi::{c_void, VaList};
use prussia_iop_kernel::imports::{DelayThread, Kprintf, RegisterLibraryEntries};
use prussia_iop_rt::imports::{sceSifBindRpc, sceSifCallRpc, IrxExportTable, SifRpcClientData};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("sioremote_driver", 1, 1);

/// `SIOR_IRX` service id (sior-common.h).
const SIOR_IRX: i32 = 0x0C00_1510;
/// RPC function codes (`SIOR_*` in sior-common.h).
const CMD_INIT: i32 = 1;
const CMD_PUTC: i32 = 2;
const CMD_GETC: i32 = 3;
const CMD_GETC_BLOCK: i32 = 4;
const CMD_WRITE: i32 = 5;
const CMD_READ: i32 = 6;
const CMD_PUTS: i32 = 7;
const CMD_PUTSN: i32 = 8;
const CMD_GETS: i32 = 9;
const CMD_FLUSH: i32 = 10;

#[repr(C, align(16))]
struct Comms([u8; 64]);

static mut CD0: SifRpcClientData = SifRpcClientData {
    pkt_addr: core::ptr::null_mut(),
    rpc_id: 0,
    sema_id: 0,
    mode: 0,
    command: 0,
    buf: core::ptr::null_mut(),
    cbuf: core::ptr::null_mut(),
    end_function: None,
    end_param: core::ptr::null_mut(),
    server: core::ptr::null_mut(),
};
static mut BUFFER: Comms = Comms([0; 64]);
static mut TBUF: [u8; 2048] = [0; 2048];

#[inline(never)]
fn cd0() -> *mut SifRpcClientData {
    core::hint::black_box(core::ptr::addr_of_mut!(CD0))
}

#[inline(never)]
fn buffer() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(BUFFER) as *mut u8)
}

#[inline(never)]
fn tbuf() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(TBUF) as *mut u8)
}

fn put_word(buf: *mut u8, off: usize, v: u32) {
    let b = unsafe { buf.add(off) };
    unsafe {
        core::ptr::write_unaligned(b as *mut u32, v);
    }
}

fn get_word(buf: *mut u8, off: usize) -> i32 {
    let b = unsafe { buf.add(off) };
    unsafe { core::ptr::read_unaligned(b as *const i32) }
}

fn call(buf: *mut u8, cmd: i32, ssize: i32, rsize: i32) {
    unsafe {
        sceSifCallRpc(
            cd0(),
            cmd,
            0,
            buf as *const c_void,
            ssize,
            buf as *mut c_void,
            rsize,
            None,
            core::ptr::null_mut(),
        );
    }
}

/// `sio_init` (export 4): initialise the EE SIO parameters.
#[no_mangle]
pub extern "C" fn sio_init(baudrate: u32, lcr_ueps: u8, lcr_upen: u8, lcr_usbl: u8, lcr_umode: u8) {
    let b = buffer();
    put_word(b, 0, baudrate);
    unsafe {
        *b.add(4) = lcr_ueps;
        *b.add(5) = lcr_upen;
        *b.add(6) = lcr_usbl;
        *b.add(7) = lcr_umode;
    }
    // Upstream sends sizeof(struct siorInitArgs) = 8, no reply.
    unsafe {
        sceSifCallRpc(cd0(), CMD_INIT, 0, b as *const c_void, 8, core::ptr::null_mut(), 0, None, core::ptr::null_mut());
    }
}

/// `sio_putc` (export 5).
#[no_mangle]
pub extern "C" fn sio_putc(c: i32) -> i32 {
    let buf = buffer();
    put_word(buf, 0, c as u32);
    call(buf, CMD_PUTC, 4, 4);
    get_word(buf, 0)
}

/// `sio_getc` (export 6, non-blocking).
#[no_mangle]
pub extern "C" fn sio_getc() -> i32 {
    let buf = buffer();
    call(buf, CMD_GETC, 0, 4);
    get_word(buf, 0)
}

/// `sio_getc_block` (export 7, blocking).
#[no_mangle]
pub extern "C" fn sio_getc_block() -> i32 {
    let buf = buffer();
    call(buf, CMD_GETC_BLOCK, 0, 4);
    get_word(buf, 0)
}

/// `sio_write` (export 8): `buf` is an IOP pointer the EE
/// server reads through its IOP window.
#[no_mangle]
pub extern "C" fn sio_write(buf: *const u8, size: usize) -> usize {
    let b = buffer();
    put_word(b, 0, buf as u32);
    put_word(b, 4, size as u32);
    call(b, CMD_WRITE, 8, 4);
    get_word(b, 0).max(0) as usize
}

/// `sio_read` (export 9).
#[no_mangle]
pub extern "C" fn sio_read(buf: *mut u8, size: usize) -> usize {
    let b = buffer();
    put_word(b, 0, buf as u32);
    put_word(b, 4, size as u32);
    call(b, CMD_READ, 8, 4);
    get_word(b, 0).max(0) as usize
}

/// `sio_puts` (export 10; EE side appends the newline).
#[no_mangle]
pub extern "C" fn sio_puts(s: *const u8) -> i32 {
    let buf = buffer();
    put_word(buf, 0, s as u32);
    call(buf, CMD_PUTS, 4, 4);
    get_word(buf, 0)
}

/// `sio_putsn` (export 11; no newline).
#[no_mangle]
pub extern "C" fn sio_putsn(s: *const u8) -> i32 {
    let buf = buffer();
    put_word(buf, 0, s as u32);
    call(buf, CMD_PUTSN, 4, 4);
    get_word(buf, 0)
}

/// `sio_gets` (export 12): returns the caller's buffer.
#[no_mangle]
pub extern "C" fn sio_gets(s: *mut u8) -> *mut u8 {
    let buf = buffer();
    put_word(buf, 0, s as u32);
    call(buf, CMD_GETS, 4, 4);
    // The EE server writes the line into IOP memory at `s`
    // and replies with the same pointer at word 0.
    get_word(buf, 0) as *mut u8
}

/// `sio_flush` (export 13).
#[no_mangle]
pub extern "C" fn sio_flush() {
    let buf = buffer();
    let cd = cd0();
    unsafe {
        sceSifCallRpc(cd, CMD_FLUSH, 0, buf as *const c_void, 0, core::ptr::null_mut(), 0, None, core::ptr::null_mut());
    }
}

// --- sio_printf/sio_vprintf (xprintf subset) ---

struct FmtOut {
    buf: *mut u8,
    cap: usize,
    len: usize,
}

impl FmtOut {
    fn putc(&mut self, c: u8) {
        if self.len + 1 < self.cap {
            unsafe {
                *self.buf.add(self.len) = c;
            }
            self.len += 1;
        }
    }
    fn puts(&mut self, s: &[u8]) {
        for &c in s {
            self.putc(c);
        }
    }
    fn pad(&mut self, c: u8, n: usize) {
        for _ in 0..n {
            self.putc(c);
        }
    }
}

fn fmt_uint(out: &mut FmtOut, mut v: u64, radix: u32, upper: bool, width: usize, zero_pad: bool, left: bool) {
    // Raw-pointer scratch access: bounds-checked indexing
    // here would pull core's panic_fmt machinery, whose
    // own HI16/LO16 pairing srxfixup rejects.
    let mut tmp = [0u8; 24];
    let tmp_p = core::ptr::addr_of_mut!(tmp) as *mut u8;
    let mut n = 0usize;
    if v == 0 {
        unsafe {
            *tmp_p = b'0';
        }
        n = 1;
    } else {
        let mut rev = [0u8; 24];
        let rev_p = core::ptr::addr_of_mut!(rev) as *mut u8;
        let mut rn = 0usize;
        while v > 0 {
            let d = (v % radix as u64) as u8;
            let digit = if d < 10 { b'0' + d } else if upper { b'A' + d - 10 } else { b'a' + d - 10 };
            unsafe {
                *rev_p.add(rn) = digit;
            }
            rn += 1;
            v /= radix as u64;
        }
        while rn > 0 {
            rn -= 1;
            unsafe {
                *tmp_p.add(n) = *rev_p.add(rn);
            }
            n += 1;
        }
    }
    let pad = width.saturating_sub(n);
    if !left && !zero_pad {
        out.pad(b' ', pad);
    }
    if !left && zero_pad {
        out.pad(b'0', pad);
    }
    for i in 0..n {
        out.putc(unsafe { *tmp_p.add(i) });
    }
    if left {
        out.pad(b' ', pad);
    }
}

/// Byte equality via an opaque call: keeps LLVM from
/// folding equality chains over `u8` into jump tables
/// (whose shared-base LO16s srxfixup rejects).
#[inline(never)]
fn is_byte(c: u8, v: u8) -> bool {
    c == v
}

/// C-`vsnprintf` subset writing into `dst` (NUL-terminated);
/// returns the would-be length capped at the buffer size.
fn c_vsnprintf(dst: *mut u8, cap: usize, fmt: *const u8, mut ap: VaList) -> i32 {
    let mut out = FmtOut { buf: dst, cap, len: 0 };
    unsafe {
        let mut p = fmt;
        loop {
            let c = *p;
            if c == 0 {
                break;
            }
            p = p.add(1);
            if c != b'%' {
                out.putc(c);
                continue;
            }
            // flags
            let mut left = false;
            let mut zero_pad = false;
            loop {
                if is_byte(*p, b'-') {
                    left = true;
                } else if is_byte(*p, b'0') {
                    zero_pad = true;
                } else if is_byte(*p, b'+') || is_byte(*p, b' ') || is_byte(*p, b'#') {
                } else {
                    break;
                }
                p = p.add(1);
            }
            // width
            let mut width: usize = 0;
            if *p == b'*' {
                p = p.add(1);
                let w = ap.next_arg::<i32>();
                if w < 0 {
                    left = true;
                    width = (-w) as usize;
                } else {
                    width = w as usize;
                }
            } else {
                while *p >= b'0' && *p <= b'9' {
                    width = width * 10 + (*p - b'0') as usize;
                    p = p.add(1);
                }
            }
            // precision (value only; integer precision ignored
            // beyond string truncation for %s)
            let mut prec: Option<usize> = None;
            if *p == b'.' {
                p = p.add(1);
                if *p == b'*' {
                    p = p.add(1);
                    let pr = ap.next_arg::<i32>();
                    prec = if pr < 0 { None } else { Some(pr as usize) };
                } else {
                    let mut v = 0usize;
                    while *p >= b'0' && *p <= b'9' {
                        v = v * 10 + (*p - b'0') as usize;
                        p = p.add(1);
                    }
                    prec = Some(v);
                }
            }
            // length modifiers (parsed, mostly ignored)
            let mut ll = false;
            // if-else chain (a match here becomes a jump
            // table whose LO16s srxfixup cannot pair).
            if is_byte(*p, b'l') {
                p = p.add(1);
                if is_byte(*p, b'l') {
                    ll = true;
                    p = p.add(1);
                }
            } else if is_byte(*p, b'h') {
                p = p.add(1);
                if is_byte(*p, b'h') {
                    p = p.add(1);
                }
            } else if is_byte(*p, b'z') || is_byte(*p, b't') || is_byte(*p, b'j') || is_byte(*p, b'L') {
                p = p.add(1);
            }
            let conv = *p;
            if conv == 0 {
                break;
            }
            p = p.add(1);
            if is_byte(conv, b'd') || is_byte(conv, b'i') {
                    let v: i64 = if ll { ap.next_arg::<i64>() } else { ap.next_arg::<i32>() as i64 };
                    if v < 0 {
                        if !left && !zero_pad {
                            out.pad(b' ', width.saturating_sub(1));
                        }
                        out.putc(b'-');
                        let digits = width.saturating_sub(1);
                        fmt_uint(&mut out, (-v) as u64, 10, false, digits, zero_pad, left);
                    } else {
                        fmt_uint(&mut out, v as u64, 10, false, width, zero_pad, left);
                    }
                }
            else if is_byte(conv, b'u') {
                    let v: u64 = if ll { ap.next_arg::<u64>() } else { ap.next_arg::<u32>() as u64 };
                    fmt_uint(&mut out, v, 10, false, width, zero_pad, left);
                }
            else if is_byte(conv, b'x') {
                    let v: u64 = if ll { ap.next_arg::<u64>() } else { ap.next_arg::<u32>() as u64 };
                    fmt_uint(&mut out, v, 16, false, width, zero_pad, left);
                }
            else if is_byte(conv, b'X') {
                    let v: u64 = if ll { ap.next_arg::<u64>() } else { ap.next_arg::<u32>() as u64 };
                    fmt_uint(&mut out, v, 16, true, width, zero_pad, left);
                }
            else if is_byte(conv, b'o') {
                    let v: u64 = if ll { ap.next_arg::<u64>() } else { ap.next_arg::<u32>() as u64 };
                    fmt_uint(&mut out, v, 8, false, width, zero_pad, left);
                }
            else if is_byte(conv, b'p') {
                    let v = ap.next_arg::<*const u8>() as u64;
                    fmt_uint(&mut out, v, 16, false, width, zero_pad, left);
                }
            else if is_byte(conv, b'c') {
                    let ch = ap.next_arg::<i32>() as u8;
                    let pad = width.saturating_sub(1);
                    if !left {
                        out.pad(b' ', pad);
                    }
                    out.putc(ch);
                    if left {
                        out.pad(b' ', pad);
                    }
                }
            else if is_byte(conv, b's') {
                    let s = ap.next_arg::<*const u8>();
                    if s.is_null() {
                        out.puts(b"(null)");
                    } else {
                        let mut n = 0usize;
                        while *s.add(n) != 0 && prec.map_or(true, |pr| n < pr) {
                            n += 1;
                        }
                        let pad = width.saturating_sub(n);
                        if !left {
                            out.pad(b' ', pad);
                        }
                        for i in 0..n {
                            out.putc(*s.add(i));
                        }
                        if left {
                            out.pad(b' ', pad);
                        }
                    }
                }
            else if is_byte(conv, b'%') {
                    out.putc(b'%');
                }
            else {
                    out.putc(b'%');
                    out.putc(conv);
                }
        }
        if cap > 0 {
            *dst.add(out.len.min(cap - 1)) = 0;
        }
    }
    out.len as i32
}

/// `sio_vprintf` (export 15): format into the 2048-byte
/// buffer, mirror to the IOP console, forward to the EE.
#[no_mangle]
pub unsafe extern "C" fn sio_vprintf(fmt: *const u8, ap: VaList) -> i32 {
    let tb = tbuf();
    let res = c_vsnprintf(tb, 2048, fmt, ap);
    unsafe {
        Kprintf(b"%s\0".as_ptr(), tb);
    }
    sio_putsn(tb);
    res
}

/// `sio_printf` (export 14).
#[no_mangle]
pub unsafe extern "C" fn sio_printf(fmt: *const u8, mut ap: ...) -> i32 {
    sio_vprintf(fmt, ap)
}

/// Empty export slots (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `sior` v1.1 export table (defined in asm below).
    static _exp_sior: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_sior))
}

/// Single-use helpers (each materialises `CD0`/literals
/// once, avoiding shared-lui dual LO16 in this function).
#[inline(never)]
fn zero_cd0() {
    unsafe {
        core::ptr::write_bytes(cd0() as *mut u8, 0, core::mem::size_of::<SifRpcClientData>());
    }
}

#[inline(never)]
fn bind_once() -> i32 {
    unsafe {
        Kprintf(b"Binding RPC.\n\0".as_ptr());
        sceSifBindRpc(cd0(), SIOR_IRX, 0)
    }
}

#[inline(never)]
fn server_bound() -> bool {
    unsafe { !(*cd0()).server.is_null() }
}

#[inline(never)]
fn register_libs() -> i32 {
    unsafe { RegisterLibraryEntries(exp_ptr()) }
}

macro_rules! kprint {
    ($s:literal) => {{
        #[inline(never)]
        fn print_it() {
            unsafe {
                Kprintf($s.as_ptr());
            }
        }
        print_it();
    }};
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    zero_cd0();
    for _ in 0..15 {
        if bind_once() < 0 {
            kprint!(b"Failed!\n\0");
            return MODULE_NO_RESIDENT_END;
        }
        if server_bound() {
            kprint!(b"Registering library.\n\0");
            if register_libs() != 0 {
                kprint!(b"Couldn't register.\n\0");
                return MODULE_NO_RESIDENT_END;
            }
            return MODULE_RESIDENT_END;
        }
        kprint!(b"Huh, not available, retrying... ?\n\0");
        unsafe {
            DelayThread(1000);
        }
    }
    kprint!(b"Giving up.\n\0");
    MODULE_NO_RESIDENT_END
}

// sior v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sior\n",
    "_exp_sior:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sior\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio_init\n",
    ".word sio_putc\n",
    ".word sio_getc\n",
    ".word sio_getc_block\n",
    ".word sio_write\n",
    ".word sio_read\n",
    ".word sio_puts\n",
    ".word sio_putsn\n",
    ".word sio_gets\n",
    ".word sio_flush\n",
    ".word sio_printf\n",
    ".word sio_vprintf\n",
    ".word 0\n",
);
