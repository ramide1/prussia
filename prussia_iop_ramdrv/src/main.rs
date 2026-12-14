//! `ramfs` IOP file driver: a tiny in-RAM filesystem registered as
//! the IOMAN device `ramfs`, so EE code can use
//! `prussia_fileio` paths like `ramfs:hello.txt`. Fixed table of
//! small files (no dynamic allocation); built on
//! `prussia_iop_kernel::ioman`. Same device name and EE-visible
//! semantics as a ps2sdk filesystem driver.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o ramfs.irx
//! target/iop/release/prussia_iop_ramdrv`.
//!
//! NOTE on statics access: every access to `FILES`/`OPENS` goes
//! through the `black_box` helpers below. `srxfixup` rejects a
//! `R_MIPS_LO16` without a paired `R_MIPS_HI16`, and LLVM otherwise
//! CSEs one `lui` across several `addiu` uses of the same global
//! address within a function. `black_box` forces one materialization
//! (one HI16/LO16 pair) per helper call site.

#![no_std]
#![no_main]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::*;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("PrussiaRamFs", 1, 1);

const MAX_FILES: usize = 8;
const NAME_MAX: usize = 32;
const FILE_CAP: usize = 2048;
const MAX_OPENS: usize = 8;

// errno values (negated on return, IOMAN convention)
const EPERM: i32 = -1;
const ENOENT: i32 = -2;
const EBADF: i32 = -9;
const ENOMEM: i32 = -12;
const EINVAL: i32 = -22;
const ENOSPC: i32 = -28;

struct RamFile {
    present: bool,
    name: [u8; NAME_MAX],
    len: usize,
    data: [u8; FILE_CAP],
}

impl RamFile {
    const fn empty() -> Self {
        Self {
            present: false,
            name: [0; NAME_MAX],
            len: 0,
            data: [0; FILE_CAP],
        }
    }
}

struct OpenState {
    file_idx: usize,
    pos: usize,
    is_dir_cursor: bool,
}

static mut FILES: [RamFile; MAX_FILES] = [const { RamFile::empty() }; MAX_FILES];
static mut OPENS: [Option<OpenState>; MAX_OPENS] = [const { None }; MAX_OPENS];

fn files_mut() -> &'static mut [RamFile; MAX_FILES] {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(FILES));
    unsafe { &mut *p }
}

fn files_ref() -> &'static [RamFile; MAX_FILES] {
    let p = core::hint::black_box(core::ptr::addr_of!(FILES));
    unsafe { &*p }
}

fn opens_mut() -> &'static mut [Option<OpenState>; MAX_OPENS] {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(OPENS));
    unsafe { &mut *p }
}

fn basename(name: &[u8]) -> &[u8] {
    let mut s = name;
    while let Some(&first) = s.first() {
        if first == b'/' || first == b'\\' {
            s = &s[1..];
        } else {
            break;
        }
    }
    let end = s.iter().position(|&b| b == 0).unwrap_or(s.len());
    &s[..end]
}

fn find_file(name: &[u8]) -> Option<usize> {
    let name = basename(name);
    if name.is_empty() || name.len() >= NAME_MAX {
        return None;
    }
    files_ref()
        .iter()
        .position(|f| f.present && &f.name[..name.len()] == name && f.name[name.len()] == 0)
}

fn alloc_open() -> Option<usize> {
    opens_mut().iter().position(|o| o.is_none())
}

fn make_stat(len: usize) -> IoStat {
    let mut st = IoStat::default();
    st.size = len as u32;
    st.hisize = 0;
    st.mode = FIO_S_IFREG | FIO_S_IRUSR | FIO_S_IWUSR;
    st
}

extern "C" fn ram_init(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn ram_deinit(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn ram_unsupported_file(_file: *mut IopFile) -> i32 {
    EPERM
}

extern "C" fn ram_open(file: *mut IopFile, name: *const u8, flags: i32) -> i32 {
    let name_slice = unsafe { core::slice::from_raw_parts(name, 256) };
    let base = basename(name_slice);
    if base.is_empty() {
        return ENOENT;
    }
    let slot = match alloc_open() {
        Some(s) => s,
        None => return ENOMEM,
    };
    let idx = match find_file(base) {
        Some(i) => i,
        None => {
            if flags & FIO_O_CREAT == 0 {
                return ENOENT;
            }
            if base.len() >= NAME_MAX {
                return EINVAL;
            }
            let files = files_mut();
            match files.iter().position(|f| !f.present) {
                Some(i) => {
                    files[i].name = [0; NAME_MAX];
                    files[i].name[..base.len()].copy_from_slice(base);
                    files[i].len = 0;
                    files[i].present = true;
                    i
                }
                None => return ENOSPC,
            }
        }
    };
    if flags & FIO_O_TRUNC != 0 {
        files_mut()[idx].len = 0;
    }
    let start_pos = if flags & FIO_O_APPEND != 0 {
        files_ref()[idx].len
    } else {
        0
    };
    opens_mut()[slot] = Some(OpenState {
        file_idx: idx,
        pos: start_pos,
        is_dir_cursor: false,
    });
    unsafe {
        (*file).privdata = (slot + 1) as *mut c_void;
    }
    0
}

fn open_state(file: *mut IopFile) -> Option<&'static mut OpenState> {
    let tag = unsafe { (*file).privdata as usize };
    if tag == 0 || tag > MAX_OPENS {
        return None;
    }
    // SAFETY: tag was validated against MAX_OPENS by ram_open/dopen.
    opens_mut()[tag - 1].as_mut()
}

extern "C" fn ram_close(file: *mut IopFile) -> i32 {
    let tag = unsafe { (*file).privdata as usize };
    if tag == 0 || tag > MAX_OPENS {
        return EBADF;
    }
    opens_mut()[tag - 1] = None;
    unsafe {
        (*file).privdata = core::ptr::null_mut();
    }
    0
}

extern "C" fn ram_read(file: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    if size < 0 {
        return EINVAL;
    }
    let state = match open_state(file) {
        Some(s) => s,
        None => return EBADF,
    };
    let idx = state.file_idx;
    let flen = match files_ref().get(idx) {
        Some(f) => f.len,
        None => return EBADF,
    };
    if state.pos >= flen {
        return 0;
    }
    let avail = flen - state.pos;
    let n = core::cmp::min(size as usize, avail);
    let pos = state.pos;
    // Copy out through a raw pointer so the borrow of FILES (via
    // files_mut below on other paths) does not alias the copy.
    let src = match files_ref().get(idx) {
        Some(f) => unsafe { f.data.get_unchecked(pos..) }.as_ptr(),
        None => return EBADF,
    };
    unsafe {
        core::ptr::copy_nonoverlapping(src, ptr, n);
    }
    state.pos += n;
    n as i32
}

extern "C" fn ram_write(file: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    if size < 0 {
        return EINVAL;
    }
    let state = match open_state(file) {
        Some(s) => s,
        None => return EBADF,
    };
    if state.pos >= FILE_CAP {
        return ENOSPC;
    }
    let idx = state.file_idx;
    let pos = state.pos;
    let n = core::cmp::min(size as usize, FILE_CAP - pos);
    let files = files_mut();
    let f = match files.get_mut(idx) {
        Some(f) => f,
        None => return EBADF,
    };
    unsafe {
        core::ptr::copy_nonoverlapping(ptr, unsafe { f.data.get_unchecked_mut(pos..) }.as_mut_ptr(), n);
    }
    state.pos += n;
    if state.pos > f.len {
        f.len = state.pos;
    }
    n as i32
}

extern "C" fn ram_lseek(file: *mut IopFile, offset: i32, mode: i32) -> i32 {
    let state = match open_state(file) {
        Some(s) => s,
        None => return EBADF,
    };
    let len = match files_ref().get(state.file_idx) {
        Some(f) => f.len as i32,
        None => return EBADF,
    };
    let base = match mode {
        FIO_SEEK_SET => 0,
        FIO_SEEK_CUR => state.pos as i32,
        FIO_SEEK_END => len,
        _ => return EINVAL,
    };
    let pos = base + offset;
    if pos < 0 {
        return EINVAL;
    }
    state.pos = pos as usize;
    pos
}

extern "C" fn ram_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    EPERM
}

extern "C" fn ram_remove(_file: *mut IopFile, name: *const u8) -> i32 {
    let name_slice = unsafe { core::slice::from_raw_parts(name, 256) };
    match find_file(name_slice) {
        Some(i) => {
            let files = files_mut();
            files[i].present = false;
            files[i].len = 0;
            files[i].name = [0; NAME_MAX];
            0
        }
        None => ENOENT,
    }
}

extern "C" fn ram_unsupported_path(_file: *mut IopFile, _path: *const u8) -> i32 {
    EPERM
}

extern "C" fn ram_dopen(file: *mut IopFile, _path: *const u8) -> i32 {
    match alloc_open() {
        Some(slot) => {
            opens_mut()[slot] = Some(OpenState {
                file_idx: 0,
                pos: 0,
                is_dir_cursor: true,
            });
            unsafe {
                (*file).privdata = (slot + 1) as *mut c_void;
            }
            0
        }
        None => ENOMEM,
    }
}

extern "C" fn ram_dread(file: *mut IopFile, buf: *mut IoDirent) -> i32 {
    let state = match open_state(file) {
        Some(s) => s,
        None => return EBADF,
    };
    if !state.is_dir_cursor {
        return EINVAL;
    }
    while state.file_idx < MAX_FILES {
        let idx = state.file_idx;
        state.file_idx += 1;
        let f = &files_ref()[idx];
        if f.present {
            let dirent = unsafe { &mut *buf };
            dirent.stat = make_stat(f.len);
            dirent.name = [0; 256];
            let n = core::cmp::min(255, NAME_MAX);
            dirent.name[..n].copy_from_slice(&f.name[..n]);
            dirent.privdata = core::ptr::null_mut();
            return 1;
        }
    }
    ENOENT
}

extern "C" fn ram_getstat(_file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32 {
    let name_slice = unsafe { core::slice::from_raw_parts(name, 256) };
    match find_file(name_slice) {
        Some(i) => {
            let len = files_ref()[i].len;
            unsafe {
                *stat = make_stat(len);
            }
            0
        }
        None => ENOENT,
    }
}

extern "C" fn ram_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    EPERM
}

static OPS: IopDeviceOps = IopDeviceOps {
    init: ram_init,
    deinit: ram_deinit,
    format: ram_unsupported_file,
    open: ram_open,
    close: ram_close,
    read: ram_read,
    write: ram_write,
    lseek: ram_lseek,
    ioctl: ram_ioctl,
    remove: ram_remove,
    mkdir: ram_unsupported_path,
    rmdir: ram_unsupported_path,
    dopen: ram_dopen,
    dclose: ram_close,
    dread: ram_dread,
    getstat: ram_getstat,
    chstat: ram_chstat,
};

static mut DEVICE: IopDevice = IopDevice {
    name: b"ramfs\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 0x0100,
    desc: b"Prussia ramfs (in-RAM files)\0".as_ptr(),
    ops: &raw const OPS,
};

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let device = unsafe { &*core::ptr::addr_of!(DEVICE) };
    match unsafe { prussia_iop_kernel::ioman::add_driver(device) } {
        Ok(()) => MODULE_RESIDENT_END,
        Err(_) => MODULE_NO_RESIDENT_END,
    }
}
