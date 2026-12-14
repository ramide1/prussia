//! C stdio (`FILE`, `fopen`/.../`fprintf`) over `prussia_fileio`
//! for disk files and `prussia_debug::sio` for stdin/stdout/stderr.
//! Buffering is minimal (line-based passthrough to SIO; disk files
//! go straight to IOP fileio calls), matching ps2sdk libcglue usage.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, Ordering};
use prussia_fileio::{File, FileIo, SeekFrom, O_APPEND, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC, O_WRONLY};

const MAX_FILES: usize = 8;

enum FileKind {
    None,
    Disk(File<'static>),
    Stdin,
    Stdout,
    Stderr,
}

/// C `FILE` (opaque to C callers; layout is ours).
#[repr(C)]
pub struct FILE {
    kind: FileKind,
    eof: bool,
    err: bool,
}

impl FILE {
    const fn empty() -> Self {
        Self {
            kind: FileKind::None,
            eof: false,
            err: false,
        }
    }
    fn is_none(&self) -> bool {
        matches!(self.kind, FileKind::None)
    }
}

static mut SLOTS: [FILE; MAX_FILES] = [const { FILE::empty() }; MAX_FILES];
static mut FILEIO: Option<FileIo> = None;
static STDIO_INITED: AtomicBool = AtomicBool::new(false);

/// C `stdin` stream (SIO).
#[no_mangle]
pub static mut stdin: *mut FILE = core::ptr::null_mut();
/// C `stdout` stream (SIO).
#[no_mangle]
pub static mut stdout: *mut FILE = core::ptr::null_mut();
/// C `stderr` stream (SIO).
#[no_mangle]
pub static mut stderr: *mut FILE = core::ptr::null_mut();

fn ensure_stdio() {
    if STDIO_INITED.load(Ordering::SeqCst) {
        return;
    }
    prussia_rt::interrupts::free(|| unsafe {
        let slots = &mut *core::ptr::addr_of_mut!(SLOTS);
        slots[0].kind = FileKind::Stdin;
        slots[1].kind = FileKind::Stdout;
        slots[2].kind = FileKind::Stderr;
        stdin = &mut slots[0] as *mut FILE;
        stdout = &mut slots[1] as *mut FILE;
        stderr = &mut slots[2] as *mut FILE;
        STDIO_INITED.store(true, Ordering::SeqCst);
    });
}

fn fileio() -> Option<&'static FileIo> {
    ensure_stdio();
    unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(FILEIO);
        if slot.is_none() {
            *slot = FileIo::init().ok();
        }
        slot.as_ref()
    }
}

fn cstr<'a>(p: *const u8) -> &'a [u8] {
    if p.is_null() {
        return &[];
    }
    let mut n = 0usize;
    while unsafe { *p.add(n) } != 0 {
        n += 1;
    }
    unsafe { core::slice::from_raw_parts(p, n) }
}

fn set_errno_from(e: prussia_sif::SifError) {
    // Map the common IOP codes to newlib-style errno values.
    let code = match e.0 {
        -2 => 2,   // ENOENT-ish (fileio returns -2 for missing)
        -5 => 5,   // EIO
        -9 => 9,   // EBADF
        -12 => 12, // ENOMEM
        -17 => 17, // EEXIST
        -19 => 19, // ENODEV
        -22 => 22, // EINVAL
        -28 => 28, // ENOSPC
        _ => 5,
    };
    crate::errno::set(code);
}

fn write_to(f: &mut FILE, buf: &[u8]) -> usize {
    match &mut f.kind {
        FileKind::Disk(file) => match file.write(buf) {
            Ok(n) => n,
            Err(e) => {
                f.err = true;
                set_errno_from(e);
                0
            }
        },
        FileKind::Stdout | FileKind::Stderr => prussia_debug::sio::write_bytes(buf),
        FileKind::Stdin | FileKind::None => {
            f.err = true;
            0
        }
    }
}

fn read_from(f: &mut FILE, buf: &mut [u8]) -> usize {
    match &mut f.kind {
        FileKind::Disk(file) => match file.read(buf) {
            Ok(n) => {
                if n == 0 {
                    f.eof = true;
                }
                n
            }
            Err(e) => {
                f.err = true;
                set_errno_from(e);
                0
            }
        },
        FileKind::Stdin => {
            let n = prussia_debug::sio::read_bytes(buf);
            if n == 0 {
                f.eof = true;
            }
            n
        }
        _ => {
            f.err = true;
            0
        }
    }
}

unsafe fn file_mut(p: *mut FILE) -> Option<&'static mut FILE> {
    if p.is_null() {
        return None;
    }
    ensure_stdio();
    Some(&mut *p)
}

fn parse_mode(mode: &[u8]) -> Option<i32> {
    if mode.is_empty() {
        return None;
    }
    let plus = mode.iter().any(|&b| b == b'+');
    let mut flags = match mode[0] {
        b'r' => {
            if plus {
                O_RDWR
            } else {
                O_RDONLY
            }
        }
        b'w' => {
            let base = if plus { O_RDWR } else { O_WRONLY };
            base | O_CREAT | O_TRUNC
        }
        b'a' => {
            let base = if plus { O_RDWR } else { O_WRONLY };
            base | O_CREAT | O_APPEND
        }
        _ => return None,
    };
    if plus && mode[0] == b'r' {
        flags = O_RDWR;
    }
    Some(flags)
}

/// `fopen`: open a file (disk via fileio).
#[no_mangle]
pub extern "C" fn fopen(path: *const u8, mode: *const u8) -> *mut FILE {
    ensure_stdio();
    let path_bytes = cstr(path);
    let path_str = match core::str::from_utf8(path_bytes) {
        Ok(s) => s,
        Err(_) => {
            crate::errno::set(22);
            return core::ptr::null_mut();
        }
    };
    let flags = match parse_mode(cstr(mode)) {
        Some(f) => f,
        None => {
            crate::errno::set(22);
            return core::ptr::null_mut();
        }
    };
    // Reserve a slot first so failure paths don't leak the open.
    let slot_idx = unsafe {
        let slots = &mut *core::ptr::addr_of_mut!(SLOTS);
        slots.iter().position(|s| s.kind_is_free())
    };
    let slot_idx = match slot_idx {
        Some(i) => i,
        None => {
            crate::errno::set(12);
            return core::ptr::null_mut();
        }
    };
    let io = match fileio() {
        Some(io) => io,
        None => {
            crate::errno::set(19);
            return core::ptr::null_mut();
        }
    };
    match io.open(path_str, flags) {
        Ok(file) => {
            let slot = unsafe { &mut *core::ptr::addr_of_mut!(SLOTS) };
            slot[slot_idx].kind = FileKind::Disk(unsafe {
                core::mem::transmute::<File<'_>, File<'static>>(file)
            });
            slot[slot_idx].eof = false;
            slot[slot_idx].err = false;
            unsafe { &mut slot[slot_idx] as *mut FILE }
        }
        Err(e) => {
            set_errno_from(e);
            core::ptr::null_mut()
        }
    }
}

impl FILE {
    fn kind_is_free(&self) -> bool {
        if self.is_none() {
            return true;
        }
        // Slots 0..2 are the std streams and never free.
        false
    }
}

/// `fclose`: close a stream (std streams: no-op success).
#[no_mangle]
pub extern "C" fn fclose(f: *mut FILE) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => {
            crate::errno::set(9);
            return -1;
        }
    };
    if matches!(f.kind, FileKind::Disk(_)) {
        f.kind = FileKind::None;
        f.eof = false;
        f.err = false;
    }
    0
}

/// `fread`: read `size` x `nmemb` items; returns items read.
#[no_mangle]
pub extern "C" fn fread(ptr: *mut c_void, size: usize, nmemb: usize, f: *mut FILE) -> usize {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return 0,
    };
    if ptr.is_null() || size == 0 || nmemb == 0 {
        return 0;
    }
    let total = size * nmemb;
    let buf = unsafe { core::slice::from_raw_parts_mut(ptr as *mut u8, total) };
    let mut done = 0usize;
    while done < total {
        let n = read_from(f, &mut buf[done..]);
        if n == 0 {
            break;
        }
        done += n;
    }
    done / size
}

/// `fwrite`: write `size` x `nmemb` items; returns items written.
#[no_mangle]
pub extern "C" fn fwrite(ptr: *const c_void, size: usize, nmemb: usize, f: *mut FILE) -> usize {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return 0,
    };
    if ptr.is_null() || size == 0 || nmemb == 0 {
        return 0;
    }
    let total = size * nmemb;
    let buf = unsafe { core::slice::from_raw_parts(ptr as *const u8, total) };
    let mut done = 0usize;
    while done < total {
        let n = write_to(f, &buf[done..]);
        if n == 0 {
            break;
        }
        done += n;
    }
    done / size
}

/// `fseek` (whence: 0=SET, 1=CUR, 2=END).
#[no_mangle]
pub extern "C" fn fseek(f: *mut FILE, offset: i32, whence: i32) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => {
            crate::errno::set(9);
            return -1;
        }
    };
    let from = match whence {
        0 => SeekFrom::Start,
        1 => SeekFrom::Current,
        2 => SeekFrom::End,
        _ => {
            crate::errno::set(22);
            return -1;
        }
    };
    match &mut f.kind {
        FileKind::Disk(file) => match file.seek(offset, from) {
            Ok(_) => {
                f.eof = false;
                0
            }
            Err(e) => {
                set_errno_from(e);
                -1
            }
        },
        _ => {
            crate::errno::set(29);
            -1
        }
    }
}

/// `ftell`: current position (seek-CUR 0 query; disk only).
#[no_mangle]
pub extern "C" fn ftell(f: *mut FILE) -> i64 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return -1,
    };
    match &mut f.kind {
        FileKind::Disk(file) => match file.seek(0, SeekFrom::Current) {
            Ok(p) => p as i64,
            Err(e) => {
                set_errno_from(e);
                -1
            }
        },
        _ => -1,
    }
}

/// `fgetc`: next byte or `EOF` (-1).
#[no_mangle]
pub extern "C" fn fgetc(f: *mut FILE) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return -1,
    };
    let mut b = [0u8; 1];
    if read_from(f, &mut b) == 0 {
        -1
    } else {
        b[0] as i32
    }
}

/// `fputc`: write one byte; returns it or `EOF`.
#[no_mangle]
pub extern "C" fn fputc(c: i32, f: *mut FILE) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return -1,
    };
    let b = [(c & 0xff) as u8];
    if write_to(f, &b) == 0 {
        -1
    } else {
        b[0] as i32
    }
}

/// `fgets`: read a line (incl. newline) into `s` (size incl. NUL).
#[no_mangle]
pub extern "C" fn fgets(s: *mut u8, size: i32, f: *mut FILE) -> *mut u8 {
    if s.is_null() || size <= 0 {
        return core::ptr::null_mut();
    }
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return core::ptr::null_mut(),
    };
    let max = (size - 1) as usize;
    let mut n = 0usize;
    while n < max {
        let mut b = [0u8; 1];
        if read_from(f, &mut b) == 0 {
            break;
        }
        unsafe {
            *s.add(n) = b[0];
        }
        n += 1;
        if b[0] == b'\n' {
            break;
        }
    }
    if n == 0 {
        return core::ptr::null_mut();
    }
    unsafe {
        *s.add(n) = 0;
    }
    s
}

/// `fputs`: write a C string.
#[no_mangle]
pub extern "C" fn fputs(s: *const u8, f: *mut FILE) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return -1,
    };
    let bytes = cstr(s);
    if write_to(f, bytes) < bytes.len() && !bytes.is_empty() {
        -1
    } else {
        0
    }
}

/// `fflush`: no-op (writes are unbuffered passthrough).
#[no_mangle]
pub extern "C" fn fflush(_f: *mut FILE) -> i32 {
    0
}

/// `feof`: nonzero when the EOF flag is set.
#[no_mangle]
pub extern "C" fn feof(f: *mut FILE) -> i32 {
    match unsafe { file_mut(f) } {
        Some(f) => f.eof as i32,
        None => 1,
    }
}

/// `ferror`: nonzero when the error flag is set.
#[no_mangle]
pub extern "C" fn ferror(f: *mut FILE) -> i32 {
    match unsafe { file_mut(f) } {
        Some(f) => f.err as i32,
        None => 1,
    }
}

/// `clearerr`: clear EOF/error flags.
#[no_mangle]
pub extern "C" fn clearerr(f: *mut FILE) {
    if let Some(f) = unsafe { file_mut(f) } {
        f.eof = false;
        f.err = false;
    }
}

/// `remove`: delete a disk file.
#[no_mangle]
pub extern "C" fn remove(path: *const u8) -> i32 {
    let path_str = match core::str::from_utf8(cstr(path)) {
        Ok(s) => s,
        Err(_) => {
            crate::errno::set(22);
            return -1;
        }
    };
    match fileio() {
        Some(io) => match io.remove(path_str) {
            Ok(_) => 0,
            Err(e) => {
                set_errno_from(e);
                -1
            }
        },
        None => -1,
    }
}

fn put_dec(f: &mut FILE, mut v: u64, neg: bool) -> i32 {
    let mut buf = [0u8; 24];
    let mut n = 0usize;
    if v == 0 {
        buf[n] = b'0';
        n += 1;
    }
    while v > 0 {
        buf[n] = b'0' + (v % 10) as u8;
        v /= 10;
        n += 1;
    }
    if neg {
        buf[n] = b'-';
        n += 1;
    }
    let mut written = 0i32;
    for i in (0..n).rev() {
        written += write_to(f, &[buf[i]]) as i32;
    }
    written
}

fn put_hex(f: &mut FILE, v: u64, upper: bool) -> i32 {
    let digits = if upper { b"0123456789ABCDEF" } else { b"0123456789abcdef" };
    let mut buf = [0u8; 16];
    let mut n = 0usize;
    let mut v = v;
    if v == 0 {
        buf[n] = b'0';
        n += 1;
    }
    while v > 0 {
        buf[n] = digits[(v & 0xf) as usize];
        v >>= 4;
        n += 1;
    }
    let mut written = 0i32;
    for i in (0..n).rev() {
        written += write_to(f, &[buf[i]]) as i32;
    }
    written
}

/// `fprintf` with `%d %i %u %x %X %c %s %p %%` support.
#[no_mangle]
pub unsafe extern "C" fn fprintf(f: *mut FILE, fmt: *const u8, mut ap: ...) -> i32 {
    vfprintf_core(f, fmt, &mut ap)
}

/// `printf` (to stdout).
#[no_mangle]
pub unsafe extern "C" fn printf(fmt: *const u8, mut ap: ...) -> i32 {
    ensure_stdio();
    vfprintf_core(stdout, fmt, &mut ap)
}

/// Shared fprintf core over an open VaList (used by fprintf/printf).
pub unsafe fn vfprintf_core(f: *mut FILE, fmt: *const u8, ap: &mut core::ffi::VaList) -> i32 {
    let f = match file_mut(f) {
        Some(f) => f,
        None => return -1,
    };
    let fmt_bytes = cstr(fmt);
    let mut written: i32 = 0;
    let mut i = 0usize;
    while i < fmt_bytes.len() {
        let b = fmt_bytes[i];
        if b != b'%' {
            written += write_to(f, &[b]) as i32;
            i += 1;
            continue;
        }
        i += 1;
        if i >= fmt_bytes.len() {
            break;
        }
        match fmt_bytes[i] {
            b'%' => written += write_to(f, b"%") as i32,
            b'd' | b'i' => {
                let v = unsafe { (*ap).next_arg::<i32>() };
                let neg = v < 0;
                written += put_dec(f, (v as i64).unsigned_abs(), neg);
            }
            b'u' => {
                let v = unsafe { (*ap).next_arg::<u32>() };
                written += put_dec(f, v as u64, false);
            }
            b'x' => {
                let v = unsafe { (*ap).next_arg::<u32>() };
                written += put_hex(f, v as u64, false);
            }
            b'X' => {
                let v = unsafe { (*ap).next_arg::<u32>() };
                written += put_hex(f, v as u64, true);
            }
            b'c' => {
                let v = unsafe { (*ap).next_arg::<i32>() };
                written += write_to(f, &[(v & 0xff) as u8]) as i32;
            }
            b's' => {
                let p = unsafe { (*ap).next_arg::<*const u8>() };
                written += write_to(f, cstr(p)) as i32;
            }
            b'p' => {
                let v = unsafe { (*ap).next_arg::<usize>() };
                written += write_to(f, b"0x") as i32;
                written += put_hex(f, v as u64, false);
            }
            other => {
                written += write_to(f, &[b'%', other]) as i32;
            }
        }
        i += 1;
    }
    written
}
