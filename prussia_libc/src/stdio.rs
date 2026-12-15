//! C stdio (`FILE`, `fopen`/.../`fprintf`, `sprintf` family) over
//! `prussia_fileio` for disk files and `prussia_debug::sio` for
//! stdin/stdout/stderr.
//!
//! Buffering: each stream owns a 1 KiB internal buffer (a user
//! buffer passed to `setvbuf` is accepted but the internal one is
//! used — observable behavior is identical). Defaults follow the C
//! conventions for our devices: stdin/stdout line-buffered, stderr
//! unbuffered, disk files fully buffered. `setvbuf`/`setbuf` adjust
//! mode/capacity; `fflush`/`fclose`/`fseek` flush pending output.
//!
//! The format engine supports flags `- + space # 0`, width and
//! precision (including `*`), length modifiers `hh h l ll z t j L`,
//! conversions `d i u x X o c s p % f F e E g G n` (float `a/A`
//! unsupported). On write errors the stream error flag is set,
//! `errno` is set, and formatting returns -1.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, Ordering};
use prussia_fileio::{
    File, FileIo, SeekFrom, O_APPEND, O_CREAT, O_RDONLY, O_RDWR, O_TRUNC, O_WRONLY,
};

const MAX_FILES: usize = 8;
/// Internal stream buffer capacity.
pub const BUFSIZ: usize = 1024;

const MODE_UNBUFFERED: u8 = 0;
const MODE_LINE: u8 = 1;
const MODE_FULL: u8 = 2;

/// `setvbuf` mode: fully buffered.
#[allow(non_upper_case_globals)]
pub const _IOFBF: i32 = 0;
/// `setvbuf` mode: line buffered.
#[allow(non_upper_case_globals)]
pub const _IOLBF: i32 = 1;
/// `setvbuf` mode: unbuffered.
#[allow(non_upper_case_globals)]
pub const _IONBF: i32 = 2;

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
    buf: [u8; BUFSIZ],
    buf_len: usize,
    buf_pos: usize,
    buf_is_read: bool,
    mode: u8,
    cap: usize,
}

impl FILE {
    const fn empty() -> Self {
        Self {
            kind: FileKind::None,
            eof: false,
            err: false,
            buf: [0; BUFSIZ],
            buf_len: 0,
            buf_pos: 0,
            buf_is_read: false,
            mode: MODE_FULL,
            cap: BUFSIZ,
        }
    }
    fn is_none(&self) -> bool {
        matches!(self.kind, FileKind::None)
    }
    fn effective_cap(&self) -> usize {
        if self.mode == MODE_UNBUFFERED {
            0
        } else if self.cap == 0 {
            BUFSIZ
        } else {
            core::cmp::min(self.cap, BUFSIZ)
        }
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
        slots[0].mode = MODE_LINE;
        slots[1].kind = FileKind::Stdout;
        slots[1].mode = MODE_LINE;
        slots[2].kind = FileKind::Stderr;
        slots[2].mode = MODE_UNBUFFERED;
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
    let code = match e.0 {
        -2 => 2,
        -5 => 5,
        -9 => 9,
        -12 => 12,
        -17 => 17,
        -19 => 19,
        -22 => 22,
        -28 => 28,
        _ => 5,
    };
    crate::errno::set(code);
}

/// Unbuffered raw write to the device.
fn raw_write(f: &mut FILE, buf: &[u8]) -> usize {
    match &mut f.kind {
        FileKind::Disk(file) => {
            let mut done = 0usize;
            while done < buf.len() {
                match file.write(&buf[done..]) {
                    Ok(n) => {
                        if n == 0 {
                            break;
                        }
                        done += n;
                    }
                    Err(e) => {
                        f.err = true;
                        set_errno_from(e);
                        break;
                    }
                }
            }
            done
        }
        FileKind::Stdout | FileKind::Stderr => prussia_debug::sio::write_bytes(buf),
        FileKind::Stdin | FileKind::None => {
            f.err = true;
            0
        }
    }
}

/// Unbuffered raw read from the device.
fn raw_read(f: &mut FILE, buf: &mut [u8]) -> usize {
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

/// Flush pending buffered output. Returns 0 on success, -1 on error.
fn flush_write(f: &mut FILE) -> i32 {
    if f.buf_is_read || f.buf_len == 0 {
        return 0;
    }
    let len = f.buf_len;
    let ptr = f.buf.as_mut_ptr();
    let slice = unsafe { core::slice::from_raw_parts(ptr, len) };
    let n = raw_write(f, slice);
    if n < len {
        // Keep the unwritten tail buffered for a later retry.
        f.buf.copy_within(n..len, 0);
        f.buf_len = len - n;
        return -1;
    }
    f.buf_len = 0;
    f.buf_pos = 0;
    0
}

fn discard_read_buf(f: &mut FILE) {
    f.buf_len = 0;
    f.buf_pos = 0;
    f.buf_is_read = false;
}

/// Buffered write: returns bytes accepted (buffered or written).
fn write_to(f: &mut FILE, mut bytes: &[u8]) -> usize {
    if matches!(f.kind, FileKind::Stdin | FileKind::None) {
        f.err = true;
        return 0;
    }
    if f.buf_is_read {
        discard_read_buf(f);
    }
    if f.mode == MODE_UNBUFFERED {
        return raw_write(f, bytes);
    }
    let cap = f.effective_cap();
    let mut accepted = 0usize;
    // Append into the buffer, flushing when full or at a newline
    // (line mode). Large chunks bypass the buffer in full mode.
    while !bytes.is_empty() {
        if f.mode == MODE_FULL && f.buf_len == 0 && bytes.len() >= cap {
            let n = raw_write(f, bytes);
            accepted += n;
            if n < bytes.len() {
                return accepted;
            }
            break;
        }
        if f.buf_len >= cap {
            if flush_write(f) < 0 {
                return accepted;
            }
            continue;
        }
        let space = cap - f.buf_len;
        let mut take = core::cmp::min(space, bytes.len());
        if f.mode == MODE_LINE {
            if let Some(nl) = bytes[..take].iter().position(|&b| b == b'\n') {
                take = nl + 1;
            }
        }
        f.buf[f.buf_len..f.buf_len + take].copy_from_slice(&bytes[..take]);
        f.buf_len += take;
        accepted += take;
        bytes = &bytes[take..];
        if f.mode == MODE_LINE && f.buf[f.buf_len - 1] == b'\n' {
            if flush_write(f) < 0 {
                // Bytes were accepted into the stream; the error is
                // visible via ferror/errno, fwrite reports what it took.
                return accepted;
            }
        }
    }
    accepted
}

/// Buffered read: returns bytes read (0 at EOF/error).
fn read_from(f: &mut FILE, buf: &mut [u8]) -> usize {
    if matches!(f.kind, FileKind::Stdout | FileKind::Stderr | FileKind::None) {
        f.err = true;
        return 0;
    }
    if !f.buf_is_read && f.buf_len > 0 && flush_write(f) < 0 {
        return 0;
    }
    let mut done = 0usize;
    while done < buf.len() {
        if f.buf_is_read && f.buf_pos < f.buf_len {
            let avail = f.buf_len - f.buf_pos;
            let take = core::cmp::min(avail, buf.len() - done);
            buf[done..done + take]
                .copy_from_slice(&f.buf[f.buf_pos..f.buf_pos + take]);
            f.buf_pos += take;
            done += take;
            if f.buf_pos >= f.buf_len {
                discard_read_buf(f);
            }
            continue;
        }
        if f.mode == MODE_UNBUFFERED {
            let n = raw_read(f, &mut buf[done..]);
            done += n;
            if n == 0 {
                break;
            }
            continue;
        }
        let cap = f.effective_cap();
        if buf.len() - done >= cap {
            // Large request: bypass the buffer entirely.
            let n = raw_read(f, &mut buf[done..]);
            done += n;
            if n == 0 {
                break;
            }
            continue;
        }
        let ptr = f.buf.as_mut_ptr();
        let chunk = unsafe { core::slice::from_raw_parts_mut(ptr, cap) };
        let n = raw_read(f, chunk);
        if n == 0 {
            break;
        }
        f.buf_len = n;
        f.buf_pos = 0;
        f.buf_is_read = true;
    }
    done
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
            slot[slot_idx] = FILE::empty();
            slot[slot_idx].kind = FileKind::Disk(unsafe {
                core::mem::transmute::<File<'_>, File<'static>>(file)
            });
            slot[slot_idx].mode = MODE_FULL;
            &mut slot[slot_idx] as *mut FILE
        }
        Err(e) => {
            set_errno_from(e);
            core::ptr::null_mut()
        }
    }
}

impl FILE {
    fn kind_is_free(&self) -> bool {
        self.is_none()
    }
}

/// `fclose`: flush and close a stream (std streams: flush only).
#[no_mangle]
pub extern "C" fn fclose(f: *mut FILE) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => {
            crate::errno::set(9);
            return -1;
        }
    };
    let rc = flush_write(f);
    if matches!(f.kind, FileKind::Disk(_)) {
        // Replacing the kind drops the File, closing the descriptor.
        f.kind = FileKind::None;
        f.eof = false;
        f.err = false;
        discard_read_buf(f);
    }
    rc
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
    let total = match size.checked_mul(nmemb) {
        Some(t) => t,
        None => {
            crate::errno::set(22);
            return 0;
        }
    };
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
    let total = match size.checked_mul(nmemb) {
        Some(t) => t,
        None => {
            crate::errno::set(22);
            return 0;
        }
    };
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

/// `fseek` (whence: 0=SET, 1=CUR, 2=END). Flushes output and
/// discards buffered input; CUR accounts for unread buffered bytes.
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
    if !matches!(f.kind, FileKind::Disk(_)) {
        crate::errno::set(29);
        return -1;
    }
    if flush_write(f) < 0 {
        return -1;
    }
    let unread = if f.buf_is_read {
        f.buf_len - f.buf_pos
    } else {
        0
    };
    discard_read_buf(f);
    let adj = if whence == 1 {
        offset - unread as i32
    } else {
        offset
    };
    match &mut f.kind {
        FileKind::Disk(file) => match file.seek(adj, from) {
            Ok(_) => {
                f.eof = false;
                0
            }
            Err(e) => {
                set_errno_from(e);
                -1
            }
        },
        _ => -1,
    }
}

/// `ftell`: logical position including buffered bytes (disk only).
#[no_mangle]
pub extern "C" fn ftell(f: *mut FILE) -> i64 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => return -1,
    };
    match &mut f.kind {
        FileKind::Disk(file) => match file.seek(0, SeekFrom::Current) {
            Ok(p) => {
                let p = p as i64;
                if f.buf_is_read {
                    p - (f.buf_len - f.buf_pos) as i64
                } else {
                    p + f.buf_len as i64
                }
            }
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

/// `fflush`: flush buffered output; `NULL` flushes every open stream.
#[no_mangle]
pub extern "C" fn fflush(f: *mut FILE) -> i32 {
    if f.is_null() {
        ensure_stdio();
        let slots = unsafe { &mut *core::ptr::addr_of_mut!(SLOTS) };
        let mut rc = 0;
        for s in slots.iter_mut() {
            if !s.is_none() && flush_write(s) < 0 {
                rc = -1;
            }
        }
        return rc;
    }
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => {
            crate::errno::set(9);
            return -1;
        }
    };
    flush_write(f)
}

/// `setvbuf`: select buffering mode/capacity. The user buffer `buf`
/// is accepted but ignored (our internal 1 KiB buffer is used);
/// `size` 0 selects the default capacity.
#[no_mangle]
pub extern "C" fn setvbuf(f: *mut FILE, _buf: *mut u8, mode: i32, size: usize) -> i32 {
    let f = match unsafe { file_mut(f) } {
        Some(f) => f,
        None => {
            crate::errno::set(9);
            return -1;
        }
    };
    let new_mode = match mode {
        x if x == _IONBF => MODE_UNBUFFERED,
        x if x == _IOLBF => MODE_LINE,
        x if x == _IOFBF => MODE_FULL,
        _ => {
            crate::errno::set(22);
            return -1;
        }
    };
    if flush_write(f) < 0 {
        return -1;
    }
    discard_read_buf(f);
    f.mode = new_mode;
    f.cap = if size == 0 {
        BUFSIZ
    } else {
        core::cmp::min(size, BUFSIZ)
    };
    0
}

/// `setbuf`: `NULL` buffer means unbuffered, otherwise fully buffered.
#[no_mangle]
pub extern "C" fn setbuf(f: *mut FILE, buf: *mut u8) -> *mut FILE {
    if buf.is_null() {
        let _ = setvbuf(f, buf, _IONBF, 0);
    } else {
        let _ = setvbuf(f, buf, _IOFBF, BUFSIZ);
    }
    f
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

fn std_out() -> *mut FILE {
    ensure_stdio();
    unsafe { stdout }
}

fn std_in() -> *mut FILE {
    ensure_stdio();
    unsafe { stdin }
}

fn std_err() -> *mut FILE {
    ensure_stdio();
    unsafe { stderr }
}

/// `putchar`: write one byte to stdout.
#[no_mangle]
pub extern "C" fn putchar(c: i32) -> i32 {
    fputc(c, std_out())
}

/// `puts`: write a C string plus newline to stdout.
#[no_mangle]
pub extern "C" fn puts(s: *const u8) -> i32 {
    if fputs(s, std_out()) < 0 {
        return -1;
    }
    if fputc(b'\n' as i32, std_out()) < 0 {
        -1
    } else {
        0
    }
}

/// `getchar`: read one byte from stdin.
#[no_mangle]
pub extern "C" fn getchar() -> i32 {
    fgetc(std_in())
}

/// `strerror`: static message for common errno values.
#[no_mangle]
pub extern "C" fn strerror(errnum: i32) -> *const u8 {
    let msg: &[u8] = match errnum {
        0 => b"Success\0",
        1 => b"Operation not permitted\0",
        2 => b"No such file or directory\0",
        4 => b"Interrupted system call\0",
        5 => b"Input/output error\0",
        9 => b"Bad file descriptor\0",
        11 => b"Resource temporarily unavailable\0",
        12 => b"Cannot allocate memory\0",
        13 => b"Permission denied\0",
        16 => b"Device or resource busy\0",
        17 => b"File exists\0",
        19 => b"No such device\0",
        20 => b"Not a directory\0",
        21 => b"Is a directory\0",
        22 => b"Invalid argument\0",
        24 => b"Too many open files\0",
        28 => b"No space left on device\0",
        29 => b"Illegal seek\0",
        116 => b"Connection timed out\0",
        _ => b"Unknown error\0",
    };
    msg.as_ptr()
}

/// `perror`: print `prefix: strerror(errno)` to stderr.
#[no_mangle]
pub extern "C" fn perror(prefix: *const u8) {
    let err = std_err();
    if !prefix.is_null() && unsafe { *prefix } != 0 {
        let _ = fputs(prefix, err);
        let _ = fputs(b": \0".as_ptr(), err);
    }
    let _ = fputs(strerror(crate::errno::get()), err);
    let _ = fputc(b'\n' as i32, err);
}

// --- Format engine ---------------------------------------------------------

trait Sink {
    /// Returns bytes consumed (may be fewer on error).
    fn put(&mut self, bytes: &[u8]) -> usize;
}

struct FileSink<'a>(&'a mut FILE);

impl Sink for FileSink<'_> {
    fn put(&mut self, bytes: &[u8]) -> usize {
        write_to(self.0, bytes)
    }
}

struct MemSink {
    ptr: *mut u8,
    cap: Option<usize>,
    pos: usize,
}

impl Sink for MemSink {
    fn put(&mut self, bytes: &[u8]) -> usize {
        let limit = match self.cap {
            None => usize::MAX,
            Some(0) => 0,
            Some(c) => c - 1, // leave room for the NUL
        };
        if self.pos < limit {
            let n = core::cmp::min(limit - self.pos, bytes.len());
            unsafe {
                core::ptr::copy_nonoverlapping(bytes.as_ptr(), self.ptr.add(self.pos), n);
            }
        }
        self.pos += bytes.len();
        bytes.len()
    }
}

impl MemSink {
    fn finish(&mut self) {
        match self.cap {
            None => unsafe {
                *self.ptr.add(self.pos) = 0;
            },
            Some(0) => {}
            Some(c) => {
                let at = core::cmp::min(self.pos, c - 1);
                unsafe {
                    *self.ptr.add(at) = 0;
                }
            }
        }
    }
}

fn emit_bytes<W: Sink>(w: &mut W, written: &mut i64, bytes: &[u8]) -> bool {
    let got = w.put(bytes);
    *written += bytes.len() as i64;
    got >= bytes.len()
}

fn emit_pad<W: Sink>(w: &mut W, byte: u8, count: usize, written: &mut i64) -> bool {
    let chunk = [byte; 32];
    let mut left = count;
    while left > 0 {
        let n = core::cmp::min(left, chunk.len());
        if w.put(&chunk[..n]) < n {
            *written += (count - left) as i64;
            return false;
        }
        *written += n as i64;
        left -= n;
    }
    true
}

#[derive(Clone, Copy, PartialEq, Default)]
enum Length {
    #[default]
    None,
    Hh,
    H,
    L,
    Ll,
    Z,
    T,
    J,
    LongDouble,
}

#[derive(Clone, Copy, Default)]
struct Spec {
    minus: bool,
    plus: bool,
    space: bool,
    alt: bool,
    zero: bool,
    width: usize,
    has_width: bool,
    prec: Option<usize>,
    length: Length,
}

impl Spec {
    fn zero_pad(&self) -> bool {
        self.zero && !self.minus
    }
}

/// Format a left/right padded byte string (for %s).
fn emit_padded<W: Sink>(
    w: &mut W,
    written: &mut i64,
    spec: &Spec,
    body: &[u8],
) -> bool {
    let pad = spec.width.saturating_sub(body.len());
    if spec.minus {
        emit_bytes(w, written, body) && emit_pad(w, b' ', pad, written)
    } else {
        emit_pad(w, b' ', pad, written) && emit_bytes(w, written, body)
    }
}

#[allow(clippy::too_many_arguments)]
fn format_int<W: Sink>(
    w: &mut W,
    written: &mut i64,
    spec: &Spec,
    magnitude: u64,
    sign: Option<u8>,
    prefix: &[u8],
    conv: u8,
) -> bool {
    let base: u64 = match conv {
        b'o' => 8,
        b'x' | b'X' | b'p' => 16,
        _ => 10,
    };
    // Digits in reverse order.
    let mut rev = [0u8; 64];
    let digits = b"0123456789abcdef";
    let upper = conv == b'X';
    let mut diglen = 0usize;
    let mut v = magnitude;
    let suppress_zero = magnitude == 0 && spec.prec == Some(0);
    if v == 0 {
        if !suppress_zero {
            rev[diglen] = b'0';
            diglen += 1;
        }
    }
    while v > 0 {
        let d = (v % base) as usize;
        let mut ch = digits[d];
        if upper && (b'a'..=b'f').contains(&ch) {
            ch -= 32;
        }
        rev[diglen] = ch;
        diglen += 1;
        v /= base;
    }
    let prec_pad = match spec.prec {
        Some(p) => p.saturating_sub(diglen),
        None => 0,
    };
    // '#' octal: force a leading zero digit.
    let mut oct_extra = 0usize;
    if spec.alt && conv == b'o' && prec_pad == 0 {
        let first_is_zero = diglen > 0 && rev[diglen - 1] == b'0';
        if !first_is_zero {
            oct_extra = 1;
        }
    }
    let signlen = if sign.is_some() { 1 } else { 0 };
    let content = signlen + prefix.len() + prec_pad + oct_extra + diglen;
    let width_pad = spec.width.saturating_sub(content);
    let emit_digits = |w: &mut W, written: &mut i64| -> bool {
        let mut i = diglen;
        while i > 0 {
            i -= 1;
            if !emit_bytes(w, written, &[rev[i]]) {
                return false;
            }
        }
        true
    };
    let emit_sign_prefix = |w: &mut W, written: &mut i64| -> bool {
        if let Some(s) = sign {
            if !emit_bytes(w, written, &[s]) {
                return false;
            }
        }
        if !prefix.is_empty() {
            if !emit_bytes(w, written, prefix) {
                return false;
            }
        }
        true
    };
    if spec.minus {
        if !emit_sign_prefix(w, written) {
            return false;
        }
        if !emit_pad(w, b'0', prec_pad + oct_extra, written) {
            return false;
        }
        if !emit_digits(w, written) {
            return false;
        }
        emit_pad(w, b' ', width_pad, written)
    } else if spec.zero_pad() && spec.prec.is_none() {
        if !emit_sign_prefix(w, written) {
            return false;
        }
        if !emit_pad(w, b'0', width_pad + prec_pad + oct_extra, written) {
            return false;
        }
        emit_digits(w, written)
    } else {
        if !emit_pad(w, b' ', width_pad, written) {
            return false;
        }
        if !emit_sign_prefix(w, written) {
            return false;
        }
        if !emit_pad(w, b'0', prec_pad + oct_extra, written) {
            return false;
        }
        emit_digits(w, written)
    }
}

struct Capture {
    buf: [u8; 96],
    len: usize,
}

impl core::fmt::Write for Capture {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &b in s.as_bytes() {
            if self.len >= self.buf.len() {
                return Err(core::fmt::Error);
            }
            self.buf[self.len] = b;
            self.len += 1;
        }
        Ok(())
    }
}

fn capture(args: core::fmt::Arguments<'_>) -> Capture {
    let mut c = Capture {
        buf: [0; 96],
        len: 0,
    };
    let _ = core::fmt::write(&mut c, args);
    c
}

fn parse_exp(s: &[u8]) -> Option<i32> {
    let mut i = 0usize;
    while i < s.len() && s[i] != b'e' && s[i] != b'E' {
        i += 1;
    }
    if i >= s.len() {
        return None;
    }
    i += 1;
    let mut neg = false;
    if i < s.len() && (s[i] == b'-' || s[i] == b'+') {
        neg = s[i] == b'-';
        i += 1;
    }
    let mut v: i32 = 0;
    let mut any = false;
    while i < s.len() && s[i].is_ascii_digit() {
        v = v * 10 + (s[i] - b'0') as i32;
        any = true;
        i += 1;
    }
    if any {
        Some(if neg { -v } else { v })
    } else {
        None
    }
}

/// Normalize an exponent suffix to C form (e+02 / E-05).
fn normalize_exp(mantissa: &[u8], exp: i32, upper: bool) -> ([u8; 96], usize) {
    let mut out = [0u8; 96];
    let mut n = 0usize;
    for &b in mantissa {
        if n < out.len() {
            out[n] = b;
            n += 1;
        }
    }
    if n < out.len() {
        out[n] = if upper { b'E' } else { b'e' };
        n += 1;
    }
    if n < out.len() {
        out[n] = if exp < 0 { b'-' } else { b'+' };
        n += 1;
    }
    let ae = exp.unsigned_abs();
    let mut tmp = [0u8; 10];
    let mut tn = 0usize;
    let mut v = ae;
    if v == 0 {
        tmp[tn] = b'0';
        tn += 1;
    }
    while v > 0 {
        tmp[tn] = b'0' + (v % 10) as u8;
        tn += 1;
        v /= 10;
    }
    // At least two exponent digits.
    let need_pad = if tn < 2 { 2 - tn } else { 0 };
    let mut p = 0;
    while p < need_pad {
        if n < out.len() {
            out[n] = b'0';
            n += 1;
        }
        p += 1;
    }
    while tn > 0 {
        tn -= 1;
        if n < out.len() {
            out[n] = tmp[tn];
            n += 1;
        }
    }
    (out, n)
}

fn strip_trailing_zeros(body: &mut [u8], len: &mut usize) {
    // Only strip in the mantissa part (before 'e'), and only digits
    // after a '.'; drop a bare trailing '.'.
    let mut end = *len;
    let mut epos = end;
    let mut i = 0;
    while i < end {
        if body[i] == b'e' || body[i] == b'E' {
            epos = i;
            break;
        }
        i += 1;
    }
    let mut mant_end = epos;
    while mant_end > 0 && body[mant_end - 1] == b'0' {
        mant_end -= 1;
    }
    if mant_end > 0 && body[mant_end - 1] == b'.' {
        mant_end -= 1;
    }
    if mant_end < epos {
        // Compact: mantissa[..mant_end] + exponent[epos..]
        let mut j = mant_end;
        let mut k = epos;
        while k < end {
            body[j] = body[k];
            j += 1;
            k += 1;
        }
        end = j;
        *len = end;
    }
}

fn format_float<W: Sink>(
    w: &mut W,
    written: &mut i64,
    spec: &Spec,
    value: f64,
    conv: u8,
) -> bool {
    let upper = matches!(conv, b'F' | b'E' | b'G');
    let neg = value.is_sign_negative();
    let sign: Option<u8> = if neg {
        Some(b'-')
    } else if spec.plus {
        Some(b'+')
    } else if spec.space {
        Some(b' ')
    } else {
        None
    };
    let mag = value.abs();
    let (body_buf, body_len): ([u8; 96], usize) = if mag.is_nan() {
        let s: &[u8] = if upper { b"NAN" } else { b"nan" };
        let mut b = [0u8; 96];
        b[..s.len()].copy_from_slice(s);
        (b, s.len())
    } else if mag.is_infinite() {
        let s: &[u8] = if upper { b"INF" } else { b"inf" };
        let mut b = [0u8; 96];
        b[..s.len()].copy_from_slice(s);
        (b, s.len())
    } else {
        match conv {
            b'f' | b'F' => {
                let prec = spec.prec.unwrap_or(6).min(30);
                let c = capture(format_args!("{:.*}", prec, mag));
                (c.buf, c.len)
            }
            b'e' | b'E' => {
                let prec = spec.prec.unwrap_or(6).min(30);
                let c = capture(format_args!("{:.*e}", prec, mag));
                let exp = parse_exp(&c.buf[..c.len]).unwrap_or(0);
                let epos = c.buf[..c.len]
                    .iter()
                    .position(|&b| b == b'e' || b == b'E')
                    .unwrap_or(c.len);
                let mut mant = c.buf;
                let mlen = epos;
                mant[..mlen].copy_from_slice(&c.buf[..mlen]);
                normalize_exp(&mant[..mlen], exp, upper)
            }
            b'g' | b'G' => {
                let mut p = spec.prec.unwrap_or(6);
                if p == 0 {
                    p = 1;
                }
                p = p.min(30);
                let ce = capture(format_args!("{:.*e}", p - 1, mag));
                let x = parse_exp(&ce.buf[..ce.len]).unwrap_or(0);
                let raw: ([u8; 96], usize) = if (-4..(p as i32)).contains(&x) {
                    let c = capture(format_args!("{:.*}", (p as i32 - 1 - x) as usize, mag));
                    (c.buf, c.len)
                } else {
                    let epos = ce.buf[..ce.len]
                        .iter()
                        .position(|&b| b == b'e' || b == b'E')
                        .unwrap_or(ce.len);
                    normalize_exp(&ce.buf[..epos], x, upper)
                };
                let mut body = raw.0;
                let mut blen = raw.1;
                if !spec.alt {
                    strip_trailing_zeros(&mut body, &mut blen);
                }
                (body, blen)
            }
            _ => ([0u8; 96], 0),
        }
    };
    let body = &body_buf[..body_len];
    let content = body.len() + if sign.is_some() { 1 } else { 0 };
    let pad = spec.width.saturating_sub(content);
    if spec.minus {
        if let Some(s) = sign {
            if !emit_bytes(w, written, &[s]) {
                return false;
            }
        }
        emit_bytes(w, written, body) && emit_pad(w, b' ', pad, written)
    } else if spec.zero_pad() && !mag.is_nan() && !mag.is_infinite() {
        if let Some(s) = sign {
            if !emit_bytes(w, written, &[s]) {
                return false;
            }
        }
        emit_pad(w, b'0', pad, written) && emit_bytes(w, written, body)
    } else {
        emit_pad(w, b' ', pad, written) && {
            let sign_ok = match sign {
                Some(s) => emit_bytes(w, written, &[s]),
                None => true,
            };
            sign_ok && emit_bytes(w, written, body)
        }
    }
}

fn parse_decimal(fmt: &[u8], i: &mut usize) -> usize {
    let mut v = 0usize;
    while *i < fmt.len() && fmt[*i].is_ascii_digit() {
        v = v
            .saturating_mul(10)
            .saturating_add((fmt[*i] - b'0') as usize)
            .min(100_000);
        *i += 1;
    }
    v
}

fn format_core<W: Sink>(w: &mut W, fmt: &[u8], ap: &mut core::ffi::VaList) -> i32 {
    let mut written: i64 = 0;
    let mut i = 0usize;
    while i < fmt.len() {
        let b = fmt[i];
        if b != b'%' {
            // Emit a run of literal bytes.
            let start = i;
            while i < fmt.len() && fmt[i] != b'%' {
                i += 1;
            }
            if !emit_bytes(w, &mut written, &fmt[start..i]) {
                return -1;
            }
            continue;
        }
        i += 1;
        if i >= fmt.len() {
            break;
        }
        let mut spec = Spec {
            length: Length::None,
            ..Default::default()
        };
        // Flags.
        loop {
            if i >= fmt.len() {
                break;
            }
            match fmt[i] {
                b'-' => spec.minus = true,
                b'+' => spec.plus = true,
                b' ' => spec.space = true,
                b'#' => spec.alt = true,
                b'0' => spec.zero = true,
                _ => break,
            }
            i += 1;
        }
        // Width.
        if i < fmt.len() && fmt[i] == b'*' {
            i += 1;
            let wv = unsafe { (*ap).next_arg::<i32>() };
            if wv < 0 {
                spec.minus = true;
                spec.width = (-(wv as i64)) as usize;
            } else {
                spec.width = wv as usize;
            }
            spec.has_width = true;
        } else {
            let wv = parse_decimal(fmt, &mut i);
            if wv > 0 {
                spec.width = wv;
                spec.has_width = true;
            }
        }
        // Precision.
        if i < fmt.len() && fmt[i] == b'.' {
            i += 1;
            if i < fmt.len() && fmt[i] == b'*' {
                i += 1;
                let pv = unsafe { (*ap).next_arg::<i32>() };
                spec.prec = if pv < 0 { None } else { Some(pv as usize) };
            } else {
                spec.prec = Some(parse_decimal(fmt, &mut i));
            }
        }
        // Length modifier.
        if i < fmt.len() {
            match fmt[i] {
                b'h' => {
                    i += 1;
                    if i < fmt.len() && fmt[i] == b'h' {
                        i += 1;
                        spec.length = Length::Hh;
                    } else {
                        spec.length = Length::H;
                    }
                }
                b'l' => {
                    i += 1;
                    if i < fmt.len() && fmt[i] == b'l' {
                        i += 1;
                        spec.length = Length::Ll;
                    } else {
                        spec.length = Length::L;
                    }
                }
                b'z' => {
                    i += 1;
                    spec.length = Length::Z;
                }
                b't' => {
                    i += 1;
                    spec.length = Length::T;
                }
                b'j' => {
                    i += 1;
                    spec.length = Length::J;
                }
                b'L' => {
                    i += 1;
                    spec.length = Length::LongDouble;
                }
                _ => {}
            }
        }
        if i >= fmt.len() {
            break;
        }
        let conv = fmt[i];
        i += 1;
        match conv {
            b'%' => {
                if !emit_padded(w, &mut written, &spec, b"%") {
                    return -1;
                }
            }
            b'd' | b'i' => {
                let v: i64 = match spec.length {
                    Length::Hh => (unsafe { (*ap).next_arg::<i32>() }) as i8 as i64,
                    Length::H => (unsafe { (*ap).next_arg::<i32>() }) as i16 as i64,
                    Length::Ll | Length::J | Length::LongDouble => {
                        unsafe { (*ap).next_arg::<i64>() }
                    }
                    _ => (unsafe { (*ap).next_arg::<i32>() }) as i64,
                };
                let sign = if v < 0 {
                    Some(b'-')
                } else if spec.plus {
                    Some(b'+')
                } else if spec.space {
                    Some(b' ')
                } else {
                    None
                };
                if !format_int(w, &mut written, &spec, v.unsigned_abs(), sign, &[], b'd') {
                    return -1;
                }
            }
            b'u' | b'x' | b'X' | b'o' => {
                let v: u64 = match spec.length {
                    Length::Hh => (unsafe { (*ap).next_arg::<i32>() }) as u8 as u64,
                    Length::H => (unsafe { (*ap).next_arg::<i32>() }) as u16 as u64,
                    Length::Ll | Length::J | Length::LongDouble => {
                        (unsafe { (*ap).next_arg::<i64>() }) as u64
                    }
                    _ => (unsafe { (*ap).next_arg::<u32>() }) as u64,
                };
                let prefix: &[u8] = if spec.alt && (conv == b'x' || conv == b'X') && v != 0 {
                    if conv == b'x' {
                        b"0x"
                    } else {
                        b"0X"
                    }
                } else {
                    &[]
                };
                if !format_int(w, &mut written, &spec, v, None, prefix, conv) {
                    return -1;
                }
            }
            b'c' => {
                let v = unsafe { (*ap).next_arg::<i32>() };
                let ch = [(v & 0xff) as u8];
                if !emit_padded(w, &mut written, &spec, &ch) {
                    return -1;
                }
            }
            b's' => {
                let p = unsafe { (*ap).next_arg::<*const u8>() };
                let bytes: &[u8] = if p.is_null() {
                    // glibc-style rendering for NULL (technically UB in C).
                    b"(null)"
                } else {
                    let mut n = 0usize;
                    while unsafe { *p.add(n) } != 0 {
                        n += 1;
                    }
                    let mut slice = unsafe { core::slice::from_raw_parts(p, n) };
                    if let Some(pr) = spec.prec {
                        slice = &slice[..core::cmp::min(slice.len(), pr)];
                    }
                    slice
                };
                if !emit_padded(w, &mut written, &spec, bytes) {
                    return -1;
                }
            }
            b'p' => {
                let v = unsafe { (*ap).next_arg::<usize>() };
                if !format_int(w, &mut written, &spec, v as u64, None, b"0x", b'x') {
                    return -1;
                }
            }
            b'f' | b'F' | b'e' | b'E' | b'g' | b'G' => {
                let v = unsafe { (*ap).next_arg::<f64>() };
                if !format_float(w, &mut written, &spec, v, conv) {
                    return -1;
                }
            }
            b'n' => {
                let p = unsafe { (*ap).next_arg::<*mut c_void>() };
                match spec.length {
                    Length::Hh => unsafe { *(p as *mut i8) = written as i8 },
                    Length::H => unsafe { *(p as *mut i16) = written as i16 },
                    Length::Ll | Length::J | Length::LongDouble => unsafe {
                        *(p as *mut i64) = written
                    },
                    Length::L | Length::T => unsafe { *(p as *mut i32) = written as i32 },
                    _ => unsafe { *(p as *mut i32) = written as i32 },
                }
            }
            other => {
                // Unsupported conversion: emit literally, consume no arg.
                if !emit_padded(w, &mut written, &spec, &[b'%', other]) {
                    return -1;
                }
            }
        }
    }
    written.min(i32::MAX as i64) as i32
}

/// Shared fprintf core over an open VaList (used by fprintf/printf).
pub unsafe fn vfprintf_core(f: *mut FILE, fmt: *const u8, ap: &mut core::ffi::VaList) -> i32 {
    let f = match file_mut(f) {
        Some(f) => f,
        None => return -1,
    };
    let fmt_bytes = cstr(fmt);
    let mut sink = FileSink(f);
    format_core(&mut sink, fmt_bytes, ap)
}

/// `vfprintf`.
#[no_mangle]
pub unsafe extern "C" fn vfprintf(
    f: *mut FILE,
    fmt: *const u8,
    mut ap: core::ffi::VaList,
) -> i32 {
    vfprintf_core(f, fmt, &mut ap)
}

/// `fprintf` with the full conversion set documented at the top.
#[no_mangle]
pub unsafe extern "C" fn fprintf(f: *mut FILE, fmt: *const u8, mut ap: ...) -> i32 {
    vfprintf_core(f, fmt, &mut ap)
}

/// `vprintf`.
#[no_mangle]
pub unsafe extern "C" fn vprintf(fmt: *const u8, mut ap: core::ffi::VaList) -> i32 {
    ensure_stdio();
    vfprintf_core(stdout, fmt, &mut ap)
}

/// `printf` (to stdout).
#[no_mangle]
pub unsafe extern "C" fn printf(fmt: *const u8, mut ap: ...) -> i32 {
    ensure_stdio();
    vfprintf_core(stdout, fmt, &mut ap)
}

/// Shared memory-format core.
pub unsafe fn vsnprintf_core(
    s: *mut u8,
    size: usize,
    fmt: *const u8,
    ap: &mut core::ffi::VaList,
) -> i32 {
    if s.is_null() && size > 0 {
        crate::errno::set(22);
        return -1;
    }
    let fmt_bytes = cstr(fmt);
    let mut sink = MemSink {
        ptr: if s.is_null() {
            core::ptr::null_mut()
        } else {
            s
        },
        cap: Some(size),
        pos: 0,
    };
    let r = format_core(&mut sink, fmt_bytes, ap);
    if !s.is_null() {
        sink.finish();
    }
    r
}

/// `vsnprintf`.
#[no_mangle]
pub unsafe extern "C" fn vsnprintf(
    s: *mut u8,
    size: usize,
    fmt: *const u8,
    mut ap: core::ffi::VaList,
) -> i32 {
    vsnprintf_core(s, size, fmt, &mut ap)
}

/// `snprintf`.
#[no_mangle]
pub unsafe extern "C" fn snprintf(s: *mut u8, size: usize, fmt: *const u8, mut ap: ...) -> i32 {
    vsnprintf_core(s, size, fmt, &mut ap)
}

/// Shared unbounded memory-format core.
pub unsafe fn vsprintf_core(s: *mut u8, fmt: *const u8, ap: &mut core::ffi::VaList) -> i32 {
    if s.is_null() {
        crate::errno::set(22);
        return -1;
    }
    let fmt_bytes = cstr(fmt);
    let mut sink = MemSink {
        ptr: s,
        cap: None,
        pos: 0,
    };
    let r = format_core(&mut sink, fmt_bytes, ap);
    sink.finish();
    r
}

/// `vsprintf`.
#[no_mangle]
pub unsafe extern "C" fn vsprintf(s: *mut u8, fmt: *const u8, mut ap: core::ffi::VaList) -> i32 {
    vsprintf_core(s, fmt, &mut ap)
}

/// `sprintf`.
#[no_mangle]
pub unsafe extern "C" fn sprintf(s: *mut u8, fmt: *const u8, mut ap: ...) -> i32 {
    vsprintf_core(s, fmt, &mut ap)
}
