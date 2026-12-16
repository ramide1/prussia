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
//!
//! Extended (iomanX) devices use [`IopDeviceOpsX`] with
//! [`add_ext_driver`]: the type word carries [`IOP_DT_FSEXT`], the
//! stat/dirents are the wider [`IoxStat`]/[`IoxDirent`], and the 10
//! extended slots (`rename`...`ioctl2`) must all be filled (see the
//! `ext_*` stubs). Existing drivers still on the plain table are
//! migrated one by one; do not set `IOP_DT_FSEXT` behind a plain
//! 17-slot table (iomanX would read past it).

use crate::imports as imp;
use prussia_iop_rt::imports as rt_imp;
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
/// Device type (`IOP_DT_FSEXT`): filesystem driver supporting the
/// extended (iomanX) ops after `chstat` (`rename`...`ioctl2`).
pub const IOP_DT_FSEXT: u32 = 0x1000_0000;

/// `EPERM` (errno.h).
pub const EPERM: i32 = 1;
/// `EIO` (errno.h).
pub const EIO: i32 = 5;
/// `EINVAL` (errno.h).
pub const EINVAL: i32 = 22;
/// `EUNSUP` (errno.h; iomanX dispatch return for non-FSEXT devices).
pub const EUNSUP: i32 = 48;
/// `ENOSYS` (errno.h).
pub const ENOSYS: i32 = 88;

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

/// `iox_stat_t` (iox_stat.h, iomanX only): plain [`IoStat`] prefix
/// (first 40 bytes, layout-identical) plus driver-private words.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, Default)]
pub struct IoxStat {
    /// Mode bits (same encoding as [`IoStat::mode`]).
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
    /// Driver-private word 0 (e.g. subpart count/number).
    pub private_0: u32,
    /// Driver-private word 1.
    pub private_1: u32,
    /// Driver-private word 2.
    pub private_2: u32,
    /// Driver-private word 3.
    pub private_3: u32,
    /// Driver-private word 4.
    pub private_4: u32,
    /// Driver-private word 5 (sector start in some drivers).
    pub private_5: u32,
}

const _: () = assert!(core::mem::size_of::<IoxStat>() == 64);
const _: () = assert!(core::mem::offset_of!(IoxStat, private_0) == 40);

impl IoxStat {
    /// The plain-ioman prefix of this stat (what plain handlers fill).
    pub fn plain(&self) -> IoStat {
        IoStat {
            mode: self.mode,
            attr: self.attr,
            size: self.size,
            ctime: self.ctime,
            atime: self.atime,
            mtime: self.mtime,
            hisize: self.hisize,
        }
    }

    /// Build an extended stat from a plain one (privates zeroed).
    pub fn from_plain(p: &IoStat) -> Self {
        Self {
            mode: p.mode,
            attr: p.attr,
            size: p.size,
            ctime: p.ctime,
            atime: p.atime,
            mtime: p.mtime,
            hisize: p.hisize,
            private_0: 0,
            private_1: 0,
            private_2: 0,
            private_3: 0,
            private_4: 0,
            private_5: 0,
        }
    }

    /// Copy only the plain prefix (used when a plain handler filled a
    /// temporary [`IoStat`]); driver privates are left untouched.
    pub fn copy_plain_from(&mut self, p: &IoStat) {
        self.mode = p.mode;
        self.attr = p.attr;
        self.size = p.size;
        self.ctime = p.ctime;
        self.atime = p.atime;
        self.mtime = p.mtime;
        self.hisize = p.hisize;
    }
}

/// `iox_dirent_t` (iox_stat.h, iomanX only).
#[repr(C, align(64))]
pub struct IoxDirent {
    /// Entry status (extended layout; name starts at offset 64,
    /// unlike plain [`IoDirent`] where it starts at offset 40).
    pub stat: IoxStat,
    /// Entry name (NUL-terminated).
    pub name: [u8; 256],
    /// Driver-private word.
    pub privdata: *mut c_void,
}

const _: () = assert!(core::mem::offset_of!(IoxDirent, name) == 64);
const _: () = assert!(core::mem::offset_of!(IoxDirent, privdata) == 320);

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

/// `iomanX_iop_device_ops_t` (iomanX.h): the extended callback table.
/// The first 17 slots mirror plain ioman but with iomanX signatures
/// (`format`/`open`/`mkdir` take extra args; `dread`/`getstat`/
/// `chstat` use the extended stat/dirents). The 10 extended slots are
/// only dispatched by iomanX when the device type has
/// [`IOP_DT_FSEXT`]; every slot must be a valid function pointer
/// (use the `ext_*_eunsup` / `ext_*_zero` stubs below for unsupported
/// ops, exactly like upstream drivers fill the table).
#[repr(C)]
pub struct IopDeviceOpsX {
    /// Driver init (called at registration).
    pub init: extern "C" fn(device: *mut IopDevice) -> i32,
    /// Driver deinit.
    pub deinit: extern "C" fn(device: *mut IopDevice) -> i32,
    /// Format (`iomanX_format` signature).
    pub format: extern "C" fn(
        file: *mut IopFile,
        dev: *const u8,
        blockdev: *const u8,
        arg: *mut c_void,
        arglen: i32,
    ) -> i32,
    /// Open `name` with `flags` (+ creation `mode`, ignored by plain drivers).
    pub open: extern "C" fn(file: *mut IopFile, name: *const u8, flags: i32, mode: i32) -> i32,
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
    /// Create a directory (`iomanX_mkdir` signature, extra `mode`).
    pub mkdir: extern "C" fn(file: *mut IopFile, path: *const u8, mode: i32) -> i32,
    /// Remove a directory.
    pub rmdir: extern "C" fn(file: *mut IopFile, path: *const u8) -> i32,
    /// Open a directory for listing.
    pub dopen: extern "C" fn(file: *mut IopFile, path: *const u8) -> i32,
    /// Close a directory listing.
    pub dclose: extern "C" fn(file: *mut IopFile) -> i32,
    /// Read the next directory entry; negative when exhausted.
    pub dread: extern "C" fn(file: *mut IopFile, buf: *mut IoxDirent) -> i32,
    /// Fill `stat` for `name`.
    pub getstat: extern "C" fn(file: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32,
    /// Change `stat` fields selected by `statmask`.
    pub chstat: extern "C" fn(
        file: *mut IopFile,
        name: *const u8,
        stat: *mut IoxStat,
        statmask: u32,
    ) -> i32,
    /// Rename `old` to `new_` (extended).
    pub rename: extern "C" fn(file: *mut IopFile, old: *const u8, new_: *const u8) -> i32,
    /// Change directory (extended).
    pub chdir: extern "C" fn(file: *mut IopFile, name: *const u8) -> i32,
    /// Sync (extended).
    pub sync: extern "C" fn(file: *mut IopFile, dev: *const u8, flag: i32) -> i32,
    /// Mount (extended).
    pub mount: extern "C" fn(
        file: *mut IopFile,
        fsname: *const u8,
        devname: *const u8,
        flag: i32,
        arg: *mut c_void,
        arglen: i32,
    ) -> i32,
    /// Unmount (extended).
    pub umount: extern "C" fn(file: *mut IopFile, fsname: *const u8) -> i32,
    /// 64-bit seek (extended); returns new position or negative errno.
    pub lseek64: extern "C" fn(file: *mut IopFile, offset: i64, whence: i32) -> i64,
    /// Device control by name (extended).
    pub devctl: extern "C" fn(
        file: *mut IopFile,
        name: *const u8,
        cmd: i32,
        arg: *mut c_void,
        arglen: u32,
        buf: *mut c_void,
        buflen: u32,
    ) -> i32,
    /// Create a symbolic link (extended).
    pub symlink: extern "C" fn(file: *mut IopFile, old: *const u8, new_: *const u8) -> i32,
    /// Read a symbolic link (extended).
    pub readlink: extern "C" fn(
        file: *mut IopFile,
        path: *const u8,
        buf: *mut u8,
        buflen: u32,
    ) -> i32,
    /// Extended device control on an open file (extended).
    pub ioctl2: extern "C" fn(
        file: *mut IopFile,
        cmd: i32,
        arg: *mut c_void,
        arglen: u32,
        buf: *mut c_void,
        buflen: u32,
    ) -> i32,
}

const _: () = assert!(core::mem::size_of::<IopDeviceOpsX>() == 27 * 4);
const _: () = assert!(core::mem::offset_of!(IopDeviceOpsX, rename) == 17 * 4);
const _: () = assert!(core::mem::offset_of!(IopDeviceOpsX, ioctl2) == 26 * 4);

// --- Extended-slot stubs -------------------------------------------------
// iomanX dispatches extended slots unconditionally once IOP_DT_FSEXT is
// set, so every slot needs a real pointer. These mirror upstream's
// IOMANX_RETURN_VALUE fillers: `*_eunsup` returns -EUNSUP (the honest
// "not supported" default, same code iomanX itself returns for
// non-FSEXT devices) and `*_zero` returns 0 (upstream tty-style filler).

/// Unsupported `rename`/`symlink` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_str_str(
    _f: *mut IopFile,
    _a: *const u8,
    _b: *const u8,
) -> i32 {
    -EUNSUP
}
/// Unsupported `chdir`/`umount` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_file_str(_f: *mut IopFile, _a: *const u8) -> i32 {
    -EUNSUP
}
/// Unsupported `sync` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_sync(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EUNSUP
}
/// Unsupported `mount` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EUNSUP
}
/// Unsupported `lseek64` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_lseek64(_f: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EUNSUP as i64
}
/// Unsupported `devctl` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_devctl(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EUNSUP
}
/// Unsupported `readlink` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_readlink(
    _f: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EUNSUP
}
/// Unsupported `ioctl2` stub (`-EUNSUP`).
pub extern "C" fn ext_eunsup_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EUNSUP
}
/// Zero `rename`/`symlink` filler (upstream `IOMANX_RETURN_VALUE(0)` style).
pub extern "C" fn ext_zero_str_str(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    0
}
/// Zero `chdir`/`umount` filler.
pub extern "C" fn ext_zero_file_str(_f: *mut IopFile, _a: *const u8) -> i32 {
    0
}
/// Zero `sync` filler.
pub extern "C" fn ext_zero_sync(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    0
}
/// Zero `mount` filler.
pub extern "C" fn ext_zero_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    0
}
/// Zero `lseek64` filler (`IOMANX_RETURN_VALUE_S64(0)` style).
pub extern "C" fn ext_zero_lseek64(_f: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    0
}
/// Zero `devctl` filler.
pub extern "C" fn ext_zero_devctl(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    0
}
/// Zero `readlink` filler.
pub extern "C" fn ext_zero_readlink(
    _f: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    0
}
/// Zero `ioctl2` filler.
pub extern "C" fn ext_zero_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    0
}

/// Register a device driver (`AddDrv`, ioman ordinal 20).
///
/// # Safety
/// `device` must stay valid for the driver's lifetime (put it in a
/// `static`), and its ops table must implement every callback.
pub unsafe fn add_driver(device: *const IopDevice) -> Result<()> {
    crate::check(imp::AddDrv(device as *const c_void)).map(|_| ())
}

/// Register an extended (iomanX/FSEXT) device driver.
///
/// Same `AddDrv` entry point (iomanX ordinal 20 aliases it), but the
/// device must have [`IOP_DT_FSEXT`] in its type word and its `ops`
/// must point at a complete [`IopDeviceOpsX`] table: iomanX reads
/// all 27 slots, so a plain 17-slot [`IopDeviceOps`] table behind an
/// FSEXT type would be read out of bounds. Fill unsupported extended
/// slots with the `ext_*_eunsup`/`ext_*_zero` stubs above.
///
/// # Safety
/// `device` (and its ops table) must stay valid for the driver's
/// lifetime (put them in `static`s), and every callback must be
/// present.
pub unsafe fn add_ext_driver(device: *const IopDevice) -> Result<()> {
    crate::check(imp::AddDrv(device as *const c_void)).map(|_| ())
}

fn cpath(path: &str) -> ([u8; 256], *const u8) {
    let mut buf = [0u8; 256];
    let n = core::cmp::min(path.len(), 255);
    buf[..n].copy_from_slice(&path.as_bytes()[..n]);
    buf[n] = 0;
    let p = buf.as_ptr();
    (buf, p)
}

/// `iomanX_AddDrv` (iomanx ordinal 20): register a device through
/// the extended ioman entry point (same FSEXT requirements as
/// [`add_ext_driver`]).
///
/// # Safety
/// Same requirements as [`add_ext_driver`].
pub unsafe fn iomanx_add_driver(device: *const IopDevice) -> Result<()> {
    crate::check(rt_imp::iomanX_AddDrv(device as *const c_void)).map(|_| ())
}

/// `iomanX_DelDrv` (iomanx ordinal 21): unregister by name.
pub fn iomanx_del_driver(name: &str) -> Result<()> {
    let (_buf, p) = cpath(name);
    crate::check(unsafe { rt_imp::iomanX_DelDrv(p) }).map(|_| ())
}

/// `iomanX_GetDevType` (iomanx ordinal 22): device type word of
/// an open fd (`IOP_DT_*` bits).
pub fn iomanx_get_dev_type(fd: i32) -> u32 {
    unsafe { rt_imp::iomanX_GetDevType(fd) }
}

/// `iomanX_StdioInit` (iomanx ordinal 23): (re)initialise the
/// IOP stdio device table the way upstream's StdioInit does.
pub fn iomanx_stdio_init(mode: i32) {
    unsafe { rt_imp::iomanX_StdioInit(mode) }
}

/// `iomanX_GetDeviceList` (iomanx ordinal 3): pointer to the
/// kernel device-pointer array (opaque elements).
pub fn iomanx_get_device_list() -> *mut c_void {
    unsafe { rt_imp::iomanX_GetDeviceList() as *mut c_void }
}

/// `iomanX_open` (iomanx ordinal 4). `mode` is the optional
/// create-mode argument upstream passes variadically.
pub fn iomanx_open(path: &str, flags: i32, mode: i32) -> Result<i32> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_open(p, flags, mode) })
}

/// `iomanX_close` (5).
pub fn iomanx_close(fd: i32) -> Result<()> {
    crate::check(unsafe { rt_imp::iomanX_close(fd) }).map(|_| ())
}

/// `iomanX_read` (6): returns bytes read.
pub fn iomanx_read(fd: i32, buf: &mut [u8]) -> Result<i32> {
    crate::check(unsafe { rt_imp::iomanX_read(fd, buf.as_mut_ptr() as *mut c_void, buf.len() as i32) })
}

/// `iomanX_write` (7): returns bytes written.
pub fn iomanx_write(fd: i32, buf: &[u8]) -> Result<i32> {
    crate::check(unsafe { rt_imp::iomanX_write(fd, buf.as_ptr() as *const c_void, buf.len() as i32) })
}

/// `iomanX_lseek` (8).
pub fn iomanx_lseek(fd: i32, pos: i32, mode: i32) -> Result<i32> {
    crate::check(unsafe { rt_imp::iomanX_lseek(fd, pos, mode) })
}

/// `iomanX_ioctl` (9).
pub fn iomanx_ioctl(fd: i32, cmd: i32, param: *mut c_void) -> Result<i32> {
    crate::check(unsafe { rt_imp::iomanX_ioctl(fd, cmd, param) })
}

/// `iomanX_remove` (10).
pub fn iomanx_remove(path: &str) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_remove(p) }).map(|_| ())
}

/// `iomanX_mkdir` (11).
pub fn iomanx_mkdir(path: &str, mode: i32) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_mkdir(p, mode) }).map(|_| ())
}

/// `iomanX_rmdir` (12).
pub fn iomanx_rmdir(path: &str) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_rmdir(p) }).map(|_| ())
}

/// `iomanX_dopen` (13): returns a directory fd.
pub fn iomanx_dopen(path: &str) -> Result<i32> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_dopen(p) })
}

/// `iomanX_dclose` (14).
pub fn iomanx_dclose(fd: i32) -> Result<()> {
    crate::check(unsafe { rt_imp::iomanX_dclose(fd) }).map(|_| ())
}

/// `iomanX_dread` (15): >0 entry valid.
pub fn iomanx_dread(fd: i32, ent: &mut IoxDirent) -> Result<i32> {
    crate::check(unsafe { rt_imp::iomanX_dread(fd, ent as *mut IoxDirent as *mut rt_imp::IoxDirent) })
}

/// `iomanX_getstat` (16).
pub fn iomanx_getstat(path: &str, stat: &mut IoxStat) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_getstat(p, stat as *mut IoxStat as *mut rt_imp::IoxStat) }).map(|_| ())
}

/// `iomanX_chstat` (17).
pub fn iomanx_chstat(path: &str, stat: &IoxStat, mask: u32) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_chstat(p, stat as *const IoxStat as *const rt_imp::IoxStat, mask) }).map(|_| ())
}

/// `iomanX_format` (18).
pub fn iomanx_format(dev: &str, blockdev: &str, arg: *mut c_void, arglen: i32) -> Result<()> {
    let (_b1, p1) = cpath(dev);
    let (_b2, p2) = cpath(blockdev);
    crate::check(unsafe { rt_imp::iomanX_format(p1, p2, arg, arglen) }).map(|_| ())
}

/// `iomanX_rename` (25).
pub fn iomanx_rename(old: &str, new: &str) -> Result<()> {
    let (_b1, p1) = cpath(old);
    let (_b2, p2) = cpath(new);
    crate::check(unsafe { rt_imp::iomanX_rename(p1, p2) }).map(|_| ())
}

/// `iomanX_chdir` (26).
pub fn iomanx_chdir(path: &str) -> Result<()> {
    let (_buf, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_chdir(p) }).map(|_| ())
}

/// `iomanX_sync` (27).
pub fn iomanx_sync(dev: &str, flag: i32) -> Result<()> {
    let (_buf, p) = cpath(dev);
    crate::check(unsafe { rt_imp::iomanX_sync(p, flag) }).map(|_| ())
}

/// `iomanX_mount` (28).
pub fn iomanx_mount(fsname: &str, devname: &str, flag: i32, arg: *mut c_void, arglen: i32) -> Result<()> {
    let (_b1, p1) = cpath(fsname);
    let (_b2, p2) = cpath(devname);
    crate::check(unsafe { rt_imp::iomanX_mount(p1, p2, flag, arg, arglen) }).map(|_| ())
}

/// `iomanX_umount` (29).
pub fn iomanx_umount(fsname: &str) -> Result<()> {
    let (_buf, p) = cpath(fsname);
    crate::check(unsafe { rt_imp::iomanX_umount(p) }).map(|_| ())
}

/// `iomanX_lseek64` (30).
pub fn iomanx_lseek64(fd: i32, offset: i64, whence: i32) -> Result<i64> {
    let r = unsafe { rt_imp::iomanX_lseek64(fd, offset, whence) };
    if r < 0 {
        Err(crate::IopError(r as i32))
    } else {
        Ok(r)
    }
}

/// `iomanX_devctl` (31).
pub fn iomanx_devctl(name: &str, cmd: i32, arg: *mut c_void, arglen: u32, buf: *mut c_void, buflen: u32) -> Result<()> {
    let (_buf, p) = cpath(name);
    crate::check(unsafe { rt_imp::iomanX_devctl(p, cmd, arg, arglen, buf, buflen) }).map(|_| ())
}

/// `iomanX_symlink` (32).
pub fn iomanx_symlink(old: &str, new: &str) -> Result<()> {
    let (_b1, p1) = cpath(old);
    let (_b2, p2) = cpath(new);
    crate::check(unsafe { rt_imp::iomanX_symlink(p1, p2) }).map(|_| ())
}

/// `iomanX_readlink` (33): returns bytes written.
pub fn iomanx_readlink(path: &str, buf: &mut [u8]) -> Result<i32> {
    let (_b, p) = cpath(path);
    crate::check(unsafe { rt_imp::iomanX_readlink(p, buf.as_mut_ptr(), buf.len() as u32) })
}

/// `iomanX_ioctl2` (34).
pub fn iomanx_ioctl2(fd: i32, cmd: i32, arg: *mut c_void, arglen: u32, buf: *mut c_void, buflen: u32) -> Result<()> {
    crate::check(unsafe { rt_imp::iomanX_ioctl2(fd, cmd, arg, arglen, buf, buflen) }).map(|_| ())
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
