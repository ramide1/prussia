//! `cddrv.c`: the `cdrom` ioman device (`cdrom0:`) backed by cdfs.

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IOP_DT_FS};
use prussia_iop_kernel::imports::{AddDrv, AllocSysMemory, DelDrv, FreeSysMemory};

use crate::cdfs::{cdfs_lookup, cdfs_read, cdfs_recover};
use crate::types::{CdfsDirent, CdfsFile};

/// `EINVAL`.
const EINVAL: i32 = 22;
/// `ENXIO`.
const ENXIO: i32 = 6;
/// `EISDIR`.
const EISDIR: i32 = 21;
/// `ENOMEM`.
const ENOMEM: i32 = 12;
/// `EROFS`.
const EROFS: i32 = 30;

extern "C" fn cddrv_adddrv(_drv: *mut IopDevice) -> i32 {
    0
}

extern "C" fn cddrv_deldrv(_drv: *mut IopDevice) -> i32 {
    0
}

extern "C" fn cddrv_ensup(_io: *mut IopFile) -> i32 {
    -EINVAL
}

extern "C" fn cddrv_open(io: *mut IopFile, name: *const u8, flg: i32) -> i32 {
    unsafe {
        let mut ret = 1;
        let mut dirent = CdfsDirent::zeroed();
        while ret > 0 {
            if (*io).unit != 0 {
                return -ENXIO;
            }
            if flg != 1 {
                return -EINVAL;
            }
            let mut namlen = 0;
            while *name.add(namlen) != 0 {
                namlen += 1;
            }
            let ret_v2 = cdfs_lookup(&mut dirent, name, namlen as i32);
            if ret_v2 >= 0 {
                break;
            }
            ret = cdfs_recover(ret_v2);
        }
        if (dirent.d_ftype & 2) != 0 {
            return -EISDIR;
        }
        let file = AllocSysMemory(1, 16, core::ptr::null_mut()) as *mut CdfsFile;
        if file.is_null() {
            return -ENOMEM;
        }
        (*io).privdata = file as *mut c_void;
        (*file).f_lsn = dirent.d_lsn;
        let d_size = dirent.d_size;
        (*file).f_pos = 0;
        (*file).f_size = d_size;
        0
    }
}

extern "C" fn cddrv_close(io: *mut IopFile) -> i32 {
    unsafe {
        let ptr = (*io).privdata;
        (*io).privdata = core::ptr::null_mut();
        if !ptr.is_null() {
            FreeSysMemory(ptr);
        }
    }
    0
}

extern "C" fn cddrv_read(io: *mut IopFile, buf: *mut u8, cnt: i32) -> i32 {
    if buf.is_null() || cnt == 0 {
        return 0;
    }
    unsafe { cdfs_read((*io).privdata as *mut CdfsFile, buf as *mut c_void, cnt) }
}

extern "C" fn cddrv_write(_io: *mut IopFile, _buf: *const u8, _cnt: i32) -> i32 {
    -EROFS
}

extern "C" fn cddrv_lseek(io: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let file = (*io).privdata as *mut CdfsFile;
        let size = (*file).f_size;
        let mut offset = offset;
        if whence == 1 {
            offset += (*file).f_pos as i32;
        } else if whence == 2 {
            offset += size as i32;
        }
        if size < offset as u32 {
            offset = (*file).f_size as i32;
        }
        (*file).f_pos = offset as u32;
        offset
    }
}

extern "C" fn cddrv_ioctl(_io: *mut IopFile, _cmd: i32, _arg: *mut c_void) -> i32 {
    -EINVAL
}

extern "C" fn cddrv_ensup2(_io: *mut IopFile, _a: *const u8) -> i32 {
    -EINVAL
}

extern "C" fn cddrv_dread(
    _io: *mut IopFile,
    _buf: *mut prussia_iop_kernel::ioman::IoDirent,
) -> i32 {
    -EINVAL
}

extern "C" fn cddrv_getstat(
    _io: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
) -> i32 {
    -EINVAL
}

extern "C" fn cddrv_chstat(
    _io: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
    _mask: u32,
) -> i32 {
    -EINVAL
}

static CDDRV_OPS: IopDeviceOps = IopDeviceOps {
    init: cddrv_adddrv,
    deinit: cddrv_deldrv,
    format: cddrv_ensup,
    open: cddrv_open,
    close: cddrv_close,
    read: cddrv_read,
    write: cddrv_write,
    lseek: cddrv_lseek,
    ioctl: cddrv_ioctl,
    remove: cddrv_ensup2,
    mkdir: cddrv_ensup2,
    rmdir: cddrv_ensup2,
    dopen: cddrv_ensup2,
    dclose: cddrv_ensup,
    dread: cddrv_dread,
    getstat: cddrv_getstat,
    chstat: cddrv_chstat,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable device descriptor; the name/desc pointers point at
// 'static literals.
unsafe impl Sync for DevWrapper {}

static CDDRV: DevWrapper = DevWrapper(IopDevice {
    name: b"cdrom\0".as_ptr(),
    device_type: 16,
    version: 0,
    desc: b"ATAPI_C/DVD-ROM\0".as_ptr(),
    ops: &CDDRV_OPS,
});

/// Address of the `cdrom` device, materialized in one place
/// (srxfixup IRX1 HI16/LO16 pairing).
#[inline(never)]
fn cddrv_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(CDDRV.0) })
}

/// `cddrv_module_start`.
pub extern "C" fn cddrv_module_start(_argc: i32, _argv: *mut *mut u8) -> i32 {
    let v2 = unsafe { AddDrv(cddrv_dev() as *const c_void) };
    if v2 < 0 {
        return -16;
    }
    0
}

/// `cddrv_module_stop`.
pub extern "C" fn cddrv_module_stop() -> i32 {
    let v0 = unsafe { DelDrv((*cddrv_dev()).name) };
    if v0 < 0 {
        return -16;
    }
    0
}

/// `cddrv_module_restart`.
pub extern "C" fn cddrv_module_restart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `cddrv_module_status`.
pub extern "C" fn cddrv_module_status() -> i32 {
    0
}
