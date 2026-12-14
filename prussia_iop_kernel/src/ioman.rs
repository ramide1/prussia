//! IOP device drivers framework (`ioman`: `AddDrv`/`DelDrv` and the
//! `iop_device_ops_t` callback table), mirroring ps2sdk's
//! `iop/system/ioman/include/ioman.h` + `common/include/io_common.h`.
//!
//! A driver defines a static [`IopDeviceOps`] table and registers an
//! [`IopDevice`] with [`add_driver`]; the IOP fileio module then
//! routes EE file operations (`prussia_fileio`) to the ops by device
//! name (`ramfs:`, `host:`, ...). Op return conventions follow C:
//! nonnegative = bytes transferred / new position / 0 success,
//! negative = negated errno.

use crate::imports as imp;
use crate::Result;
use core::ffi::c_void;

/// Device type (`IOP_DT_CHAR`).
pub const IOP_DT_CHAR: u32 = 0x01;
/// Device type (`IOP_DT_CONS`).
pub const IOP_DT_CONS: u32 = 0x02;
/// Device type (`IOP_DT_BLOCK`).
pub const IOP_DT_BLOCK: u32 = 0x04;
/// Device type (`IOP_DT_RAW`).
pub const IOP_DT_RAW: u32 = 0x08;
/// Device type (`IOP_DT_FS`): filesystem driver.
pub const IOP_DT_FS: u32 = 0x10;

/// Open flags (`FIO_O_RDONLY`).
pub const FIO_O_RDONLY: i32 = 0x0001;
/// Open flags (`FIO_O_WRONLY`).
pub const FIO_O_WRONLY: i32 = 0x0002;
/// Open flags (`FIO_O_RDWR`).
pub const FIO_O_RDWR: i32 = 0x0003;
/// Open flags (`FIO_O_APPEND`).
pub const FIO_O_APPEND: i32 = 0x0100;
/// Open flags (`FIO_O_CREAT`).
pub const FIO_O_CREAT: i32 = 0x0200;
/// Open flags (`FIO_O_TRUNC`).
pub const FIO_O_TRUNC: i32 = 0x0400;
/// Open flags (`FIO_O_EXCL`).
pub const FIO_O_EXCL: i32 = 0x0800;

/// Seek modes (`FIO_SEEK_SET`/`_CUR`/`_END`).
pub const FIO_SEEK_SET: i32 = 0;
/// Seek mode (`FIO_SEEK_CUR`).
pub const FIO_SEEK_CUR: i32 = 1;
/// Seek mode (`FIO_SEEK_END`).
pub const FIO_SEEK_END: i32 = 2;

/// `io_stat_t` (io_common.h): file status returned by getstat/dread.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct IoStat {
    /// Mode bits (`FIO_S_IFREG | FIO_S_IRUSR | FIO_S_IWUSR` etc.).
    pub mode: u32,
    /// Attributes.
    pub attr: u32,
    /// File size (low word).
    pub size: u32,
    /// Creation time (8 bytes, driver-defined format).
    pub ctime: [u8; 8],
    /// Access time.
    pub atime: [u8; 8],
    /// Modification time.
    pub mtime: [u8; 8],
    /// File size (high word).
    pub hisize: u32,
}

const _: () = assert!(core::mem::size_of::<IoStat>() == 40);

/// File-type bits for [`IoStat::mode`] (`iox_stat.h`).
pub const FIO_S_IFREG: u32 = 0x2000;
/// Directory type bit for [`IoStat::mode`].
pub const FIO_S_IFDIR: u32 = 0x1000;
/// Owner-read bit for [`IoStat::mode`].
pub const FIO_S_IRUSR: u32 = 0x0100;
/// Owner-write bit for [`IoStat::mode`].
pub const FIO_S_IWUSR: u32 = 0x0080;

/// `io_dirent_t` (io_common.h): one directory entry for dread.
#[repr(C)]
pub struct IoDirent {
    /// Entry status.
    pub stat: IoStat,
    /// Entry name (NUL-terminated).
    pub name: [u8; 256],
    /// Driver-private word.
    pub privdata: *mut c_void,
}

/// `iop_file_t` (ioman.h): per-open file object passed to every op.
#[repr(C)]
pub struct IopFile {
    /// Open mode flags the file was opened with.
    pub mode: i32,
    /// Hardware device unit number.
    pub unit: i32,
    /// Owning device.
    pub device: *mut IopDevice,
    /// Driver-private state (set by the driver's open op).
    pub privdata: *mut c_void,
}

/// `iop_device_ops_t` (ioman.h): driver callback table. Every op
/// must be present (the IOP ioman calls them unconditionally);
/// unsupported operations return a negative errno.
#[repr(C)]
pub struct IopDeviceOps {
    /// Driver init (called at registration).
    pub init: extern "C" fn(device: *mut IopDevice) -> i32,
    /// Driver deinit.
    pub deinit: extern "C" fn(device: *mut IopDevice) -> i32,
    /// Format the device.
    pub format: extern "C" fn(file: *mut IopFile) -> i32,
    /// Open `name` with `flags`.
    pub open: extern "C" fn(file: *mut IopFile, name: *const u8, flags: i32) -> i32,
    /// Close.
    pub close: extern "C" fn(file: *mut IopFile) -> i32,
    /// Read up to `size` bytes; returns bytes read or negative errno.
    pub read: extern "C" fn(file: *mut IopFile, ptr: *mut u8, size: i32) -> i32,
    /// Write `size` bytes; returns bytes written or negative errno.
    pub write: extern "C" fn(file: *mut IopFile, ptr: *const u8, size: i32) -> i32,
    /// Seek; returns the new position or negative errno.
    pub lseek: extern "C" fn(file: *mut IopFile, offset: i32, mode: i32) -> i32,
    /// Device control.
    pub ioctl: extern "C" fn(file: *mut IopFile, cmd: i32, param: *mut c_void) -> i32,
    /// Remove a file.
    pub remove: extern "C" fn(file: *mut IopFile, name: *const u8) -> i32,
    /// Create a directory.
    pub mkdir: extern "C" fn(file: *mut IopFile, path: *const u8) -> i32,
    /// Remove a directory.
    pub rmdir: extern "C" fn(file: *mut IopFile, path: *const u8) -> i32,
    /// Open a directory for listing.
    pub dopen: extern "C" fn(file: *mut IopFile, path: *const u8) -> i32,
    /// Close a directory listing.
    pub dclose: extern "C" fn(file: *mut IopFile) -> i32,
    /// Read the next directory entry; negative when exhausted.
    pub dread: extern "C" fn(file: *mut IopFile, buf: *mut IoDirent) -> i32,
    /// Fill `stat` for `name`.
    pub getstat: extern "C" fn(file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32,
    /// Change `stat` fields selected by `statmask`.
    pub chstat: extern "C" fn(
        file: *mut IopFile,
        name: *const u8,
        stat: *mut IoStat,
        statmask: u32,
    ) -> i32,
}

/// `iop_device_t` (ioman.h): a registered device.
#[repr(C)]
pub struct IopDevice {
    /// Device name (EE opens `name:path`).
    pub name: *const u8,
    /// Device type bits (`IOP_DT_*`).
    pub device_type: u32,
    /// Driver version word.
    pub version: u32,
    /// Human-readable description.
    pub desc: *const u8,
    /// Callback table.
    pub ops: *const IopDeviceOps,
}

/// Register a device driver (`AddDrv`, ioman ordinal 20).
///
/// # Safety
/// `device` must stay valid for the driver's lifetime (put it in a
/// `static`), and its ops table must implement every callback.
pub unsafe fn add_driver(device: *const IopDevice) -> Result<()> {
    crate::check(imp::AddDrv(device as *const c_void)).map(|_| ())
}

/// Unregister a device by name (`DelDrv`, ioman ordinal 21).
pub fn remove_driver(name: &[u8]) -> Result<()> {
    // Drivers are removed by C string; name here must be
    // NUL-terminated by the caller convention (we append one).
    let mut buf = [0u8; 64];
    let n = core::cmp::min(name.len(), buf.len() - 1);
    buf[..n].copy_from_slice(&name[..n]);
    buf[n] = 0;
    crate::check(unsafe { imp::DelDrv(buf.as_ptr()) }).map(|_| ())
}
