//! Runtime services the PS2 PAL of Rust `std` cannot provide on its own.
//!
//! `std` cannot depend on the Prussia crates, so its PAL declares a few
//! `extern "C"` hooks and an application links this crate to implement
//! them over `prussia_kernel`. Same pattern as `prussia_rt`'s
//! `prussia_std_args`.

#![no_std]

use prussia_kernel::timers;

static mut INITED: bool = false;

/// Initialise the kernel timer system on first use (T2, bus clock /256).
fn ensure_timer() {
    unsafe {
        if !INITED {
            let _ = timers::init_system_time();
            INITED = true;
        }
    }
}

/// Monotonic time in microseconds since boot.
#[no_mangle]
pub extern "C" fn prussia_std_time_usec() -> u64 {
    ensure_timer();
    let (secs, usecs) = timers::busclock_to_usec(timers::get_system_time());
    secs as u64 * 1_000_000 + usecs as u64
}

/// Sleep for at most `usec` microseconds.
#[no_mangle]
pub extern "C" fn prussia_std_sleep_usec(usec: u32) {
    ensure_timer();
    let _ = timers::delay_thread(usec as i32);
}

// --- std::fs hooks ---------------------------------------------------
//
// std's PS2 PAL calls these through `extern "C"`; the handle it gets
// back is a slot in the tables below (the fileio fd itself stays
// owned by the `File`/`Dir` value stored here, whose Drop closes it).

use prussia_fileio::{Dir, File, FileIo, SeekFrom};

const MAX_FILES: usize = 16;
const MAX_DIRS: usize = 8;

const EINVAL: i32 = 22;
const ENODEV: i32 = 19;
const EMFILE: i32 = 24;
const EBADF: i32 = 9;

static mut IO_INSTANCE: Option<FileIo> = None;
static mut FILES: [Option<File<'static>>; MAX_FILES] = [const { None }; MAX_FILES];
static mut DIRS: [Option<Dir<'static>>; MAX_DIRS] = [const { None }; MAX_DIRS];

fn io() -> Result<&'static FileIo, i32> {
    unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(IO_INSTANCE);
        if slot.is_none() {
            match FileIo::init() {
                Ok(v) => *slot = Some(v),
                Err(_) => return Err(-ENODEV),
            }
        }
        Ok(slot.as_ref().unwrap())
    }
}

/// NUL-terminated path from the caller, bounded by fileio's PATH_MAX.
unsafe fn cpath<'a>(p: *const u8) -> Option<&'a str> {
    if p.is_null() {
        return None;
    }
    let mut len = 0;
    while len < 256 && unsafe { *p.add(len) } != 0 {
        len += 1;
    }
    core::str::from_utf8(unsafe { core::slice::from_raw_parts(p, len) }).ok()
}

fn errno(e: prussia_sif::SifError) -> i32 {
    e.0
}

/// `iox_stat_t` fields std needs, C ABI.
#[repr(C)]
pub struct Ps2StdStat {
    pub mode: u32,
    pub size: u32,
    pub hisize: u32,
    pub mtime: [u8; 8],
}

/// `iox_dirent_t` entry, C ABI.
#[repr(C)]
pub struct Ps2StdDirent {
    pub stat: Ps2StdStat,
    pub name: [u8; 256],
}

fn fill_stat(out: *mut Ps2StdStat, st: &prussia_fileio::IoStat) {
    unsafe {
        *out = Ps2StdStat {
            mode: st.mode,
            size: st.size,
            hisize: st.hisize,
            mtime: st.mtime,
        };
    }
}

/// std open flag bits (mirrored in `std/src/sys/fs/ps2.rs`).
const FLAG_READ: i32 = 1;
const FLAG_WRITE: i32 = 2;
const FLAG_APPEND: i32 = 4;
const FLAG_TRUNCATE: i32 = 8;
const FLAG_CREATE: i32 = 16;
const FLAG_CREATE_NEW: i32 = 32;

#[no_mangle]
pub extern "C" fn prussia_std_fs_open(path: *const u8, flags: i32) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        let read = flags & FLAG_READ != 0;
        let write = flags & FLAG_WRITE != 0;
        let mut mode = match (read, write) {
            (true, true) => prussia_fileio::O_RDWR,
            (false, true) => prussia_fileio::O_WRONLY,
            _ => prussia_fileio::O_RDONLY,
        };
        if flags & FLAG_APPEND != 0 {
            mode |= prussia_fileio::O_APPEND;
        }
        if flags & FLAG_TRUNCATE != 0 {
            mode |= prussia_fileio::O_TRUNC;
        }
        if flags & FLAG_CREATE_NEW != 0 {
            mode |= prussia_fileio::O_CREAT | prussia_fileio::O_EXCL;
        } else if flags & FLAG_CREATE != 0 {
            mode |= prussia_fileio::O_CREAT;
        }
        let file = match io.open(p, mode) {
            Ok(f) => f,
            Err(e) => return errno(e),
        };
        let files = &mut *core::ptr::addr_of_mut!(FILES);
        for (i, slot) in files.iter_mut().enumerate() {
            if slot.is_none() {
                *slot = Some(file);
                return i as i32;
            }
        }
        -EMFILE
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_read(fd: i32, buf: *mut u8, len: u32) -> i32 {
    unsafe {
        let files = &mut *core::ptr::addr_of_mut!(FILES);
        let f = match files.get_mut(fd as usize).and_then(|s| s.as_mut()) {
            Some(f) => f,
            None => return -EBADF,
        };
        let slice = core::slice::from_raw_parts_mut(buf, len as usize);
        match f.read(slice) {
            Ok(n) => n as i32,
            Err(e) => errno(e),
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_write(fd: i32, buf: *const u8, len: u32) -> i32 {
    unsafe {
        let files = &mut *core::ptr::addr_of_mut!(FILES);
        let f = match files.get_mut(fd as usize).and_then(|s| s.as_mut()) {
            Some(f) => f,
            None => return -EBADF,
        };
        let slice = core::slice::from_raw_parts(buf, len as usize);
        match f.write(slice) {
            Ok(n) => n as i32,
            Err(e) => errno(e),
        }
    }
}

/// whence: 0 = start, 1 = current, 2 = end.
#[no_mangle]
pub extern "C" fn prussia_std_fs_lseek(fd: i32, off: i32, whence: i32) -> i32 {
    unsafe {
        let files = &mut *core::ptr::addr_of_mut!(FILES);
        let f = match files.get_mut(fd as usize).and_then(|s| s.as_mut()) {
            Some(f) => f,
            None => return -EBADF,
        };
        let from = match whence {
            1 => SeekFrom::Current,
            2 => SeekFrom::End,
            _ => SeekFrom::Start,
        };
        match f.seek(off, from) {
            Ok(pos) => pos,
            Err(e) => errno(e),
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_close(fd: i32) -> i32 {
    unsafe {
        let files = &mut *core::ptr::addr_of_mut!(FILES);
        match files.get_mut(fd as usize).and_then(|s| s.take()) {
            Some(f) => match f.close() {
                Ok(v) => v,
                Err(e) => errno(e),
            },
            None => -EBADF,
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_dopen(path: *const u8) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        let dir = match io.open_dir(p) {
            Ok(d) => d,
            Err(e) => return errno(e),
        };
        let dirs = &mut *core::ptr::addr_of_mut!(DIRS);
        for (i, slot) in dirs.iter_mut().enumerate() {
            if slot.is_none() {
                *slot = Some(dir);
                return i as i32;
            }
        }
        -EMFILE
    }
}

/// Fills `out` and returns 1, or 0 at end of directory / on error.
#[no_mangle]
pub extern "C" fn prussia_std_fs_dread(fd: i32, out: *mut Ps2StdDirent) -> i32 {
    unsafe {
        let dirs = &mut *core::ptr::addr_of_mut!(DIRS);
        let d = match dirs.get_mut(fd as usize).and_then(|s| s.as_mut()) {
            Some(d) => d,
            None => return -EBADF,
        };
        match d.next() {
            Some(entry) => {
                fill_stat(core::ptr::addr_of_mut!((*out).stat), &entry.stat);
                core::ptr::copy_nonoverlapping(entry.name.as_ptr(), (*out).name.as_mut_ptr(), 256);
                1
            }
            None => 0,
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_dclose(fd: i32) -> i32 {
    unsafe {
        let dirs = &mut *core::ptr::addr_of_mut!(DIRS);
        match dirs.get_mut(fd as usize).and_then(|s| s.take()) {
            Some(_dir) => 0,
            None => -EBADF,
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_getstat(path: *const u8, out: *mut Ps2StdStat) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        match io.getstat(p) {
            Ok(st) => {
                fill_stat(out, &st);
                0
            }
            Err(e) => errno(e),
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_mkdir(path: *const u8) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        match io.mkdir(p) {
            Ok(v) => v,
            Err(e) => errno(e),
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_remove(path: *const u8) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        match io.remove(p) {
            Ok(v) => v,
            Err(e) => errno(e),
        }
    }
}

#[no_mangle]
pub extern "C" fn prussia_std_fs_rmdir(path: *const u8) -> i32 {
    unsafe {
        let io = match io() {
            Ok(io) => io,
            Err(e) => return e,
        };
        let p = match cpath(path) {
            Some(p) => p,
            None => return -EINVAL,
        };
        match io.rmdir(p) {
            Ok(v) => v,
            Err(e) => errno(e),
        }
    }
}
