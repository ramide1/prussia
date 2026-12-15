//! `subfile_driver` IOP module (ps2sdk `iop/fs/subfile` port,
//! based on the module from PBPX-95216, Academic Free License
//! 2.0 upstream): registers the plain ioman device `subfile:`
//! which exposes a *window* into a backend file. The open name
//! is `filename,baseoffset_hex,totalsize_hex` (uppercase hex
//! only, upstream); reads are translated to backend reads at
//! `baseoffset + curpos` through a 16 KiB sector-chunked
//! bounce buffer (512-byte chunks, exactly upstream), looping
//! over the backend `open`/`read`/`lseek`/`close` user API.
//!
//! Upstream quirks preserved verbatim:
//! - Every op except open/close/read/lseek is a return-0 stub
//!   (init/deinit/format/write/ioctl/remove/mkdir/rmdir/
//!   dopen/dclose/dread/getstat/chstat all "succeed" doing
//!   nothing — including `write`).
//! - `lseek` clamps: seeking before 0 yields 0, past the end
//!   yields the window size; invalid whence -> `-EINVAL`.
//! - `read` requires a 4-byte-aligned destination (`-EINVAL`)
//!   and returns 0 at/past the window end; backend read
//!   results are ignored upstream (short backend reads copy
//!   stale bounce-buffer bytes) — preserved.
//! - At most 8 simultaneously open windows; extra opens get
//!   `-ENOMEM` (and the just-opened backend fd is closed).
//!
//! Deviations (safety only): the filename parse is bounded to
//! 127 bytes (upstream writes past its 128-byte stack buffer
//! on longer names); a non-positive computed chunk size stops
//! the read loop instead of copying a huge size (unreachable
//! for valid windows); a null bounce buffer yields `-ENOMEM`
//! instead of a null deref (only if the `_start` allocation
//! failed, which already refuses residency).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! subfile.irx target/iop/release/prussia_iop_subfile`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_lseek, io_open, io_read, AddDrv, AllocSysMemory, CpuResumeIntr, CpuSuspendIntr,
};
use prussia_iop_kernel::ioman::{
    EINVAL, IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("subfile_driver", 2, 1);

/// `ENOENT` (errno.h).
const ENOENT: i32 = 2;
/// `EBADF` (errno.h).
const EBADF: i32 = 9;
/// `ENOMEM` (errno.h).
const ENOMEM: i32 = 12;
/// Max simultaneous windows (upstream `subfile_info[8]`).
const MAX_OPEN: usize = 8;
/// Bounce-buffer size (`AllocSysMemory(ALLOC_LAST, 0x4000)`).
const TMPBUF_SIZE: i32 = 0x4000;
/// `FIO_O_RDONLY`.
const FIO_O_RDONLY: i32 = 0x0001;
/// `FIO_SEEK_SET`.
const FIO_SEEK_SET: i32 = 0;
/// `FIO_SEEK_CUR`.
const FIO_SEEK_CUR: i32 = 1;
/// `FIO_SEEK_END`.
const FIO_SEEK_END: i32 = 2;

/// `subfile_priv_fd_t` (upstream): per-open window state.
#[repr(C)]
#[derive(Clone, Copy)]
struct SubfilePriv {
    m_fd: i32,
    m_baseoffset: i32,
    m_totalsize: i32,
    m_curpos: i32,
}

impl SubfilePriv {
    const fn new() -> Self {
        Self {
            m_fd: -1,
            m_baseoffset: 0,
            m_totalsize: 0,
            m_curpos: 0,
        }
    }
}

struct Inner {
    info: [SubfilePriv; MAX_OPEN],
    tmpbuf: *mut u8,
}

static mut DATA: Inner = Inner {
    info: [SubfilePriv::new(); MAX_OPEN],
    tmpbuf: core::ptr::null_mut(),
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// `subfile_op_open` (upstream): parse `name,hexbase,hexsize`,
/// open the backend file read-only, claim a window slot.
extern "C" fn subfile_op_open(f: *mut IopFile, name: *const u8, _mode: i32) -> i32 {
    unsafe {
        let mut cur_baseoffset: i32 = 0;
        let mut cur_totalsize: i32 = 0;
        let mut curfilename = [0u8; 128];
        let mut fnlen = 0usize;
        let mut arrind: i32 = 0;
        let mut i = 0usize;
        loop {
            let c = *name.add(i);
            if c == 0 {
                break;
            }
            match arrind {
                0 => {
                    if c == b',' {
                        arrind = 1;
                    } else if fnlen < 127 {
                        *curfilename.as_mut_ptr().add(fnlen) = c;
                        fnlen += 1;
                    }
                }
                _ => {
                    if c == b',' {
                        arrind += 1;
                    } else {
                        let v: i32 = if c < b'0' {
                            return -ENOENT;
                        } else if c > b'9' {
                            if c < b'A' || c > b'F' {
                                return -ENOENT;
                            }
                            (c - b'7') as i32
                        } else {
                            (c - b'0') as i32
                        };
                        if arrind == 1 {
                            cur_baseoffset = cur_baseoffset.wrapping_mul(16).wrapping_add(v);
                        } else {
                            cur_totalsize = cur_totalsize.wrapping_mul(16).wrapping_add(v);
                        }
                    }
                }
            }
            i += 1;
        }
        let cur_fd = io_open(curfilename.as_ptr(), FIO_O_RDONLY);
        if cur_fd < 0 {
            return cur_fd;
        }
        let d = data();
        let mut slot: *mut SubfilePriv = core::ptr::null_mut();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut j = 0usize;
        while j < MAX_OPEN {
            let cand = (*d).info.as_mut_ptr().add(j);
            if (*cand).m_fd < 0 {
                slot = cand;
                break;
            }
            j += 1;
        }
        if slot.is_null() {
            CpuResumeIntr(state);
            io_close(cur_fd);
            return -ENOMEM;
        }
        (*slot).m_fd = cur_fd;
        (*slot).m_baseoffset = cur_baseoffset;
        (*slot).m_totalsize = cur_totalsize;
        (*slot).m_curpos = 0;
        CpuResumeIntr(state);
        (*f).privdata = slot as *mut c_void;
    }
    0
}

/// `subfile_op_close` (upstream).
extern "C" fn subfile_op_close(f: *mut IopFile) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SubfilePriv;
        if privdata.is_null() {
            return -EBADF;
        }
        io_close((*privdata).m_fd);
        (*privdata).m_fd = -1;
        (*f).privdata = core::ptr::null_mut();
    }
    0
}

/// `subfile_op_read` (upstream): sector-chunked window read.
extern "C" fn subfile_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SubfilePriv;
        if privdata.is_null() {
            return -EBADF;
        }
        if (ptr as u32) & 3 != 0 {
            return -EINVAL;
        }
        let d = data();
        let tmpbuf = (*d).tmpbuf;
        if tmpbuf.is_null() {
            return -ENOMEM;
        }
        let remaining0 = if (*privdata).m_totalsize - (*privdata).m_curpos < size {
            (*privdata).m_totalsize - (*privdata).m_curpos
        } else {
            size
        };
        let mut size_tmp = remaining0;
        let mut i: i32 = 0;
        while size_tmp > 0 {
            let baseoffs_plus_curpos = (*privdata)
                .m_baseoffset
                .wrapping_add((*privdata).m_curpos)
                .wrapping_add(i);
            let chunk = baseoffs_plus_curpos & !0x1FF;
            let mut sub = (*privdata)
                .m_baseoffset
                .wrapping_add((*privdata).m_totalsize)
                .wrapping_sub(chunk) as u32;
            let mut mask = sub & 0x1FF;
            if (size_tmp as u32).wrapping_add(0x400) < sub {
                sub = (size_tmp as u32).wrapping_add(0x400);
                mask = sub & 0x1FF;
            }
            if mask != 0 {
                sub = sub.wrapping_add(0x1FF) & !0x1FFu32;
            }
            if sub > 0x4000 {
                sub = 0x4000;
            }
            let mut chunk_size = chunk
                .wrapping_add(sub as i32)
                .wrapping_sub(baseoffs_plus_curpos);
            if size_tmp < chunk_size {
                chunk_size = size_tmp;
            }
            if chunk_size <= 0 {
                break;
            }
            io_lseek((*privdata).m_fd, chunk, FIO_SEEK_SET);
            io_read((*privdata).m_fd, tmpbuf as *mut c_void, sub);
            core::ptr::copy_nonoverlapping(
                tmpbuf.add((baseoffs_plus_curpos & 0x1FF) as usize),
                ptr.add(i as usize),
                chunk_size as usize,
            );
            size_tmp -= chunk_size;
            i += chunk_size;
        }
        (*privdata).m_curpos += i;
        i
    }
}

/// `subfile_op_lseek` (upstream): clamped window seek.
extern "C" fn subfile_op_lseek(f: *mut IopFile, pos: i32, mode: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SubfilePriv;
        if privdata.is_null() {
            return -EBADF;
        }
        let offs_relative = match mode {
            FIO_SEEK_SET => 0,
            FIO_SEEK_CUR => (*privdata).m_curpos,
            FIO_SEEK_END => (*privdata).m_totalsize,
            _ => return -EINVAL,
        };
        let total = (*privdata).m_totalsize as u32;
        let pos_plus = pos.wrapping_add(offs_relative);
        let mut result: u32 = 0;
        if (total as i32) >= pos_plus && pos_plus >= 0 {
            result = pos_plus as u32;
        }
        (*privdata).m_curpos = result as i32;
        result as i32
    }
}

// Upstream `IOMAN_RETURN_VALUE(0)` stubs (all return 0).
extern "C" fn sf_ret0_device(_device: *mut IopDevice) -> i32 {
    0
}
extern "C" fn sf_ret0_file(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn sf_ret0_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    0
}
extern "C" fn sf_ret0_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    0
}
extern "C" fn sf_ret0_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    0
}
extern "C" fn sf_ret0_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    0
}
extern "C" fn sf_ret0_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    0
}
extern "C" fn sf_ret0_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _statmask: u32,
) -> i32 {
    0
}

/// Upstream `subfile_devops` table (plain ioman, 17 slots).
static SF_OPS: IopDeviceOps = IopDeviceOps {
    init: sf_ret0_device,
    deinit: sf_ret0_device,
    format: sf_ret0_file,
    open: subfile_op_open,
    close: subfile_op_close,
    read: subfile_op_read,
    write: sf_ret0_write,
    lseek: subfile_op_lseek,
    ioctl: sf_ret0_ioctl,
    remove: sf_ret0_str,
    mkdir: sf_ret0_str,
    rmdir: sf_ret0_str,
    dopen: sf_ret0_str,
    dclose: sf_ret0_file,
    dread: sf_ret0_dread,
    getstat: sf_ret0_getstat,
    chstat: sf_ret0_chstat,
};

/// Upstream `subfile_dev`.
static mut SF_DEVICE: IopDevice = IopDevice {
    name: b"subfile\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"SubFile\0".as_ptr(),
    ops: core::ptr::addr_of!(SF_OPS),
};

#[inline(never)]
fn sf_device_ptr() -> *const IopDevice {
    core::hint::black_box(core::ptr::addr_of!(SF_DEVICE))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let d = data();
        let mut j = 0usize;
        while j < MAX_OPEN {
            let slot = (*d).info.as_mut_ptr().add(j);
            (*slot).m_fd = -1;
            (*slot).m_baseoffset = 0;
            (*slot).m_totalsize = 0;
            (*slot).m_curpos = 0;
            j += 1;
        }
        // AllocSysMemory(ALLOC_LAST, 0x4000, NULL) under suspend.
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*d).tmpbuf = AllocSysMemory(1, TMPBUF_SIZE, core::ptr::null_mut()) as *mut u8;
        CpuResumeIntr(state);
        if (*d).tmpbuf.is_null() {
            return MODULE_NO_RESIDENT_END;
        }
    }
    if unsafe { AddDrv(sf_device_ptr() as *const c_void) } < 0 {
        MODULE_NO_RESIDENT_END
    } else {
        MODULE_RESIDENT_END
    }
}
