//! `devfs` IOP module (ps2sdk `iop/fs/devfs` port, v1.1): the
//! `devfs:` device filesystem — IOP modules register virtual
//! devices (`DevFSAddDevice`) with up to 16 subdevices each,
//! opened as `devfs:/<name><subdev>` by path-based clients.
//! Faithful transliteration with one documented deviation:
//! devices live in a static pool (8) instead of heap-allocated
//! linked structs (names/descs copied into fixed buffers). The
//! device registers as `IOP_DT_FS | IOP_DT_FSEXT` with a full
//! iomanX ops table (framework `IopDeviceOpsX`), so the
//! `ioctl2`-only `DEVFS_IOCTL_GETDESC` works; the upstream
//! ops-table quirk (write/lseek wired to EPERM stubs despite
//! handler functions existing) is preserved.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o devfs.irx
//! target/iop/release/prussia_iop_devfs`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, AllocSysMemory, DelDrv, FreeSysMemory, RegisterLibraryEntries};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOpsX, IopFile, IoDirent, IoStat, IoxDirent, IoxStat, FIO_S_IFREG,
    FIO_S_IRUSR, FIO_S_IWUSR, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("devfs", 1, 1);

/// Max subdevices per device.
const DEVFS_MAX_SUBDEVS: usize = 16;
/// Max device-name length.
const DEVFS_MAX_DEVNAME_LENGTH: usize = 32;
/// Max description length.
const DEVFS_MAX_DESC_LENGTH: usize = 256;
/// Max simultaneously open files per subdevice.
const MAX_OPENFILES: usize = 32;
/// Max open directory listings.
const MAX_OPEN_DIRFILES: usize = 16;
/// Device pool slots (upstream heap-allocates; port deviation).
const MAX_DEVICES: usize = 8;
/// `INVALID_HDEV`.
const INVALID_HDEV: i32 = -1;
/// `EPERM`.
const EPERM: i32 = 1;

/// Subdevice mode: exclusive.
pub const DEVFS_MODE_EX: u32 = 1 << 0;
/// Subdevice mode: writable.
pub const DEVFS_MODE_W: u32 = 1 << 1;
/// Subdevice mode: readable.
pub const DEVFS_MODE_R: u32 = 1 << 2;

/// `DEVFS_IOCTL_TYPE_1`.
const DEVFS_IOCTL_TYPE_1: i32 = 1;
/// `DEVFS_IOCTL_TYPE_2`.
const DEVFS_IOCTL_TYPE_2: i32 = 2;
/// `DEVFS_IOCTL_GETDESC`.
const DEVFS_IOCTL_GETDESC: i32 = 0;

/// Open flags (`O_RDONLY`/`O_WRONLY`/`O_RDWR`).
pub const O_RDONLY: i32 = 0x0001;
/// O_WRONLY.
pub const O_WRONLY: i32 = 0x0002;
/// O_RDWR.
pub const O_RDWR: i32 = 0x0003;

/// `devfs_loc_t` (64-bit extent/location).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DevFsLoc(pub u64);

impl DevFsLoc {
    /// Low 32 bits.
    pub fn lo(&self) -> u32 {
        self.0 as u32
    }
    /// High 32 bits.
    pub fn hi(&self) -> u32 {
        (self.0 >> 32) as u32
    }
}

/// `devfs_info_t`: per-open context handed to handlers.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DevFsInfo {
    /// Subdevice private data.
    pub data: *mut c_void,
    /// Subdevice number.
    pub subdev: i32,
    /// Open mode.
    pub mode: u32,
    /// Current location.
    pub loc: DevFsLoc,
}

/// Read handler (`read_handler`).
pub type DevFsReadHandler = extern "C" fn(*const DevFsInfo, *mut u8, i32) -> i32;
/// Write handler (`write_handler`).
pub type DevFsWriteHandler = extern "C" fn(*const DevFsInfo, *mut u8, i32) -> i32;
/// Ioctl handler (`ioctl_handler`).
pub type DevFsIoctlHandler =
    extern "C" fn(*const DevFsInfo, i32, i32, *mut c_void, usize, *mut c_void, usize) -> i32;

/// `devfs_node_t` (caller-supplied node definition).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DevFsNode {
    /// Device name (alphabetic, <= 32 chars).
    pub name: *const u8,
    /// Description (may be null).
    pub desc: *const u8,
    /// Device type (unused upstream).
    pub devtype: i32,
    /// Block size (unused upstream).
    pub blocksize: u32,
    /// Read handler.
    pub read: Option<DevFsReadHandler>,
    /// Write handler.
    pub write: Option<DevFsWriteHandler>,
    /// Ioctl handler.
    pub ioctl: Option<DevFsIoctlHandler>,
}

/// Stored node (name/desc copied by `DevFSAddDevice`).
struct StoredNode {
    name: [u8; DEVFS_MAX_DEVNAME_LENGTH + 1],
    desc: [u8; DEVFS_MAX_DESC_LENGTH + 1],
    devtype: i32,
    blocksize: u32,
    read: Option<DevFsReadHandler>,
    write: Option<DevFsWriteHandler>,
    ioctl: Option<DevFsIoctlHandler>,
}

impl StoredNode {
    const fn new() -> Self {
        Self {
            name: [0; DEVFS_MAX_DEVNAME_LENGTH + 1],
            desc: [0; DEVFS_MAX_DESC_LENGTH + 1],
            devtype: 0,
            blocksize: 0,
            read: None,
            write: None,
            ioctl: None,
        }
    }
}

/// One subdevice slot.
#[derive(Clone, Copy)]
struct Subdev {
    data: *mut c_void,
    valid: i32,
    mode: u32,
    open_refcount: u32,
    extent: DevFsLoc,
    open_files: [*mut IomanData; MAX_OPENFILES],
}

impl Subdev {
    const fn new() -> Self {
        Self {
            data: core::ptr::null_mut(),
            valid: 0,
            mode: 0,
            open_refcount: 0,
            extent: DevFsLoc(0),
            open_files: [core::ptr::null_mut(); MAX_OPENFILES],
        }
    }
}

/// `struct _ioman_data` (per-open state, heap-allocated upstream).
#[repr(C)]
pub struct IomanData {
    /// Device handle.
    pub hdev: i32,
    /// Owning device (null after device deletion).
    pub dev: *mut DevFsDevice,
    /// Subdevice number.
    pub subdev: i32,
    /// Open mode.
    pub mode: u32,
    /// Current location.
    pub loc: DevFsLoc,
}

/// `struct _devfs_device`.
pub struct DevFsDevice {
    forw: *mut DevFsDevice,
    back: *mut DevFsDevice,
    hdev: i32,
    in_use: bool,
    node: StoredNode,
    subdevs: [Subdev; DEVFS_MAX_SUBDEVS],
    subdev_count: u32,
    open_refcount: u32,
}

impl DevFsDevice {
    const fn new() -> Self {
        Self {
            forw: core::ptr::null_mut(),
            back: core::ptr::null_mut(),
            hdev: 0,
            in_use: false,
            node: StoredNode::new(),
            subdevs: [Subdev::new(); DEVFS_MAX_SUBDEVS],
            subdev_count: 0,
            open_refcount: 0,
        }
    }
}

/// `directory_file_t` (open listing state).
#[derive(Clone, Copy)]
struct DirectoryFile {
    hdev: i32,
    devno: u32,
    opened: u32,
}

struct Inner {
    root_device: *mut DevFsDevice,
    dev_count: i32,
    devices: [DevFsDevice; MAX_DEVICES],
    open_dirfiles: [DirectoryFile; MAX_OPEN_DIRFILES],
    subdev_name: [u8; 4],
}

static mut DATA: Inner = Inner {
    root_device: core::ptr::null_mut(),
    dev_count: 0,
    devices: [
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
        DevFsDevice::new(),
    ],
    open_dirfiles: [DirectoryFile {
        hdev: 0,
        devno: 0,
        opened: 0,
    }; MAX_OPEN_DIRFILES],
    subdev_name: [0; 4],
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn cstr_len(s: *const u8, max: usize) -> usize {
    let mut i = 0;
    while i < max && unsafe { *s.add(i) } != 0 {
        i += 1;
    }
    i
}
#[inline(always)]
fn copy_cstr(dst: *mut u8, src: *const u8, cap: usize) {
    let mut i = 0;
    while i + 1 < cap {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        if c == 0 {
            return;
        }
        i += 1;
    }
    unsafe { *dst.add(cap - 1) = 0 };
}
#[inline(always)]
fn str_eq_prefix(a: *const u8, b: *const u8, n: usize) -> bool {
    let mut i = 0;
    while i < n {
        if unsafe { *a.add(i) } != unsafe { *b.add(i) } {
            return false;
        }
        i += 1;
    }
    true
}

/// `devfs_subdev_to_str`: decimal subdevice suffix (upstream
/// returns a pointer into a static 4-byte buffer).
#[inline(never)]
fn subdev_to_str(d: *mut Inner, subdev: i32, out: *mut u8) -> usize {
    unsafe {
        let name = (*d).subdev_name.as_mut_ptr();
        if subdev > 999 || subdev < 0 {
            *name = 0;
            *out = 0;
            return 0;
        }
        *name = (((subdev / 100) % 10) + 0x30) as u8;
        *name.add(1) = (((subdev / 10) % 10) + 0x30) as u8;
        *name.add(2) = ((subdev % 10) + 0x30) as u8;
        *name.add(3) = 0;
        let mut skip = 0;
        if *name == b'0' {
            skip = 1;
        }
        if *name == b'0' && *name.add(1) == b'0' {
            skip = 2;
        }
        let mut n = 0;
        while *name.add(skip + n) != 0 {
            *out.add(n) = *name.add(skip + n);
            n += 1;
        }
        *out.add(n) = 0;
        n
    }
}

/// Fill a dirent for sequential entry `devno` (upstream
/// `devfs_fill_dirent`); returns name length or 0.
#[inline(never)]
fn fill_dirent(dirent: *mut IoDirent, devno: i32) -> i32 {
    unsafe {
        let d = inner();
        let mut dev_scan = (*d).root_device;
        let mut curr_no: i32 = 0;
        while !dev_scan.is_null() {
            let dev = &*dev_scan;
            if curr_no + dev.subdev_count as i32 > devno {
                let mut subdev_loop = 0usize;
                while subdev_loop < DEVFS_MAX_SUBDEVS {
                    if dev.subdevs[subdev_loop].valid != 0 {
                        if curr_no == devno {
                            break;
                        }
                        curr_no += 1;
                    }
                    subdev_loop += 1;
                }
                if subdev_loop < DEVFS_MAX_SUBDEVS {
                    let de = &mut *dirent;
                    de.stat = IoStat::default();
                    let sd = &dev.subdevs[subdev_loop];
                    de.stat.size = sd.extent.lo();
                    de.stat.hisize = sd.extent.hi();
                    de.stat.mode = FIO_S_IFREG;
                    if sd.mode & DEVFS_MODE_R != 0 {
                        de.stat.mode |= FIO_S_IRUSR;
                    }
                    if sd.mode & DEVFS_MODE_W != 0 {
                        de.stat.mode |= FIO_S_IWUSR;
                    }
                    de.name = [0; 256];
                    let nlen = cstr_len(dev.node.name.as_ptr(), 256);
                    core::ptr::copy_nonoverlapping(
                        dev.node.name.as_ptr(),
                        de.name.as_mut_ptr(),
                        nlen,
                    );
                    let mut suffix = [0u8; 4];
                    let sl = subdev_to_str(d, subdev_loop as i32, suffix.as_mut_ptr());
                    let mut k = 0;
                    while k < sl && nlen + k < 255 {
                        de.name[nlen + k] = suffix[k];
                        k += 1;
                    }
                    de.name[nlen + k] = 0;
                    de.privdata = core::ptr::null_mut();
                    return (nlen + k) as i32;
                }
            }
            curr_no += dev.subdev_count as i32;
            dev_scan = dev.forw;
        }
    }
    0
}

/// Find a device by name prefix (upstream `devfs_find_devicename`).
#[inline(never)]
fn find_devicename(name: *const u8) -> *mut DevFsDevice {
    unsafe {
        let d = inner();
        if name.is_null() {
            return core::ptr::null_mut();
        }
        let name_len = cstr_len(name, 4096);
        let mut dev_scan = (*d).root_device;
        while !dev_scan.is_null() {
            let dev = &*dev_scan;
            let dev_name_len = cstr_len(dev.node.name.as_ptr(), 64);
            if dev_name_len <= name_len
                && str_eq_prefix(dev.node.name.as_ptr(), name, dev_name_len)
            {
                return dev_scan;
            }
            dev_scan = dev.forw;
        }
    }
    core::ptr::null_mut()
}

/// Find a device by handle (upstream `devfs_find_deviceid`).
#[inline(never)]
fn find_deviceid(hdev: i32) -> *mut DevFsDevice {
    unsafe {
        let d = inner();
        let mut dev_scan = (*d).root_device;
        while !dev_scan.is_null() {
            if (*dev_scan).hdev == hdev {
                return dev_scan;
            }
            dev_scan = (*dev_scan).forw;
        }
    }
    core::ptr::null_mut()
}


// --- device registry (upstream DevFSAddDevice family) ---

#[inline(never)]
fn check_devname(name: *const u8) -> bool {
    unsafe {
        if name.is_null() || *name == 0 {
            return false;
        }
        if cstr_len(name, 4096) > DEVFS_MAX_DEVNAME_LENGTH {
            return false;
        }
        let mut i = 0;
        while *name.add(i) != 0 {
            let ch = *name.add(i);
            if !((ch >= b'a' && ch <= b'z') || (ch >= b'A' && ch <= b'Z')) {
                return false;
            }
            i += 1;
        }
    }
    true
}

/// Allocate a pool device (upstream `devfs_create_device`).
#[inline(never)]
fn create_device(node: *const DevFsNode) -> *mut DevFsDevice {
    unsafe {
        let d = inner();
        if node.is_null() || (*node).name.is_null() {
            return core::ptr::null_mut();
        }
        let mut slot: *mut DevFsDevice = core::ptr::null_mut();
        let mut i = 0;
        while i < MAX_DEVICES {
            let cand = (*d).devices.as_mut_ptr().add(i);
            if !(*cand).in_use {
                slot = cand;
                break;
            }
            i += 1;
        }
        if slot.is_null() {
            return core::ptr::null_mut();
        }
        let dev = &mut *slot;
        dev.in_use = true;
        dev.forw = core::ptr::null_mut();
        dev.back = core::ptr::null_mut();
        dev.hdev = 0;
        dev.subdev_count = 0;
        dev.open_refcount = 0;
        let mut s = 0;
        while s < DEVFS_MAX_SUBDEVS {
            dev.subdevs[s] = Subdev::new();
            s += 1;
        }
        dev.node = StoredNode::new();
        copy_cstr(
            dev.node.name.as_mut_ptr(),
            (*node).name,
            DEVFS_MAX_DEVNAME_LENGTH + 1,
        );
        if !(*node).desc.is_null() {
            copy_cstr(
                dev.node.desc.as_mut_ptr(),
                (*node).desc,
                DEVFS_MAX_DESC_LENGTH + 1,
            );
        }
        dev.node.devtype = (*node).devtype;
        dev.node.blocksize = (*node).blocksize;
        dev.node.read = (*node).read;
        dev.node.write = (*node).write;
        dev.node.ioctl = (*node).ioctl;
        slot
    }
}

#[inline(never)]
fn delete_device(dev: *mut DevFsDevice) {
    unsafe {
        if !dev.is_null() {
            (*dev).in_use = false;
        }
    }
}

/// `DevFSAddDevice` (devfs ordinal 4).
#[no_mangle]
pub extern "C" fn DevFSAddDevice(node: *const DevFsNode) -> i32 {
    unsafe {
        let d = inner();
        if node.is_null() {
            return INVALID_HDEV;
        }
        if !check_devname((*node).name) {
            return INVALID_HDEV;
        }
        if !find_devicename((*node).name).is_null() {
            return INVALID_HDEV;
        }
        let dev = create_device(node);
        if dev.is_null() {
            return INVALID_HDEV;
        }
        if (*d).root_device.is_null() {
            (*d).root_device = dev;
        } else {
            let mut scan = (*d).root_device;
            while !(*scan).forw.is_null() {
                scan = (*scan).forw;
            }
            (*scan).forw = dev;
            (*dev).back = scan;
        }
        (*dev).hdev = (*d).dev_count;
        (*d).dev_count += 1;
        if (*d).dev_count == INVALID_HDEV {
            (*d).dev_count += 1;
        }
        (*dev).hdev
    }
}

/// `DevFSDelDevice` (devfs ordinal 5).
#[no_mangle]
pub extern "C" fn DevFSDelDevice(hdev: i32) -> i32 {
    unsafe {
        let dev = find_deviceid(hdev);
        if dev.is_null() {
            return -1;
        }
        let d = inner();
        let forw = (*dev).forw;
        let back = (*dev).back;
        // detach open files (upstream sets their dev to NULL)
        let mut s = 0;
        while s < DEVFS_MAX_SUBDEVS {
            let mut f = 0;
            while f < MAX_OPENFILES {
                let od = (*dev).subdevs[s].open_files[f];
                if !od.is_null() {
                    (*od).dev = core::ptr::null_mut();
                }
                f += 1;
            }
            s += 1;
        }
        delete_device(dev);
        if !back.is_null() {
            (*back).forw = forw;
        } else {
            (*d).root_device = core::ptr::null_mut();
        }
        if !forw.is_null() {
            (*forw).back = back;
        }
    }
    0
}

/// `DevFSAddSubDevice` (devfs ordinal 6).
#[no_mangle]
pub extern "C" fn DevFSAddSubDevice(
    hdev: i32,
    subdev_no: u32,
    mode: i32,
    extent: DevFsLoc,
    data: *mut c_void,
) -> i32 {
    unsafe {
        let dev = find_deviceid(hdev);
        if dev.is_null() {
            return -1;
        }
        if subdev_no as usize >= DEVFS_MAX_SUBDEVS {
            return -1;
        }
        let sd = (*dev).subdevs.as_mut_ptr().add(subdev_no as usize);
        if (*sd).valid != 0 {
            return -1;
        }
        (*sd).data = data;
        (*sd).valid = 1;
        (*sd).mode = mode as u32;
        (*sd).open_refcount = 0;
        (*sd).extent = extent;
        let mut f = 0;
        while f < MAX_OPENFILES {
            (*sd).open_files[f] = core::ptr::null_mut();
            f += 1;
        }
        (*dev).subdev_count += 1;
    }
    0
}

/// `DevFSDelSubDevice` (devfs ordinal 7).
#[no_mangle]
pub extern "C" fn DevFSDelSubDevice(hdev: i32, subdev_no: u32) -> i32 {
    unsafe {
        let dev = find_deviceid(hdev);
        if dev.is_null() {
            return 0;
        }
        if subdev_no as usize >= DEVFS_MAX_SUBDEVS {
            return -1;
        }
        let sd = (*dev).subdevs.as_mut_ptr().add(subdev_no as usize);
        if (*sd).valid == 0 {
            return -1;
        }
        (*sd).data = core::ptr::null_mut();
        (*sd).valid = 0;
        (*sd).mode = 0;
        (*sd).open_refcount = 0;
        (*sd).extent = DevFsLoc(0);
        let mut f = 0;
        while f < MAX_OPENFILES {
            let od = (*sd).open_files[f];
            if !od.is_null() {
                (*od).dev = core::ptr::null_mut();
                (*sd).open_files[f] = core::ptr::null_mut();
            }
            f += 1;
        }
        (*dev).subdev_count -= 1;
    }
    0
}

// --- IOMAN ops ---

/// Parse a subdevice number from `s` decimal-style (upstream
/// `strtoul(..., 10)` + endptr validation).
#[inline(never)]
fn parse_subdev(s: *const u8) -> (i32, *const u8) {
    unsafe {
        let mut v: i64 = 0;
        let mut p = s;
        let mut any = false;
        while *p >= b'0' && *p <= b'9' {
            v = v * 10 + (*p - b'0') as i64;
            p = p.add(1);
            any = true;
        }
        if !any {
            return (0, s);
        }
        if v > i32::MAX as i64 {
            return (i32::MAX, p);
        }
        (v as i32, p)
    }
}

extern "C" fn devfs_open(file: *mut IopFile, name: *const u8, mode: i32) -> i32 {
    unsafe {
        let d = inner();
        let _ = d;
        if name.is_null() {
            return -EPERM;
        }
        let mut fn_offset = 0usize;
        if *name == b'\\' || *name == b'/' {
            fn_offset = 1;
        }
        let dev = find_devicename(name.add(fn_offset));
        if dev.is_null() {
            return -EPERM;
        }
        let dev_ref = &*dev;
        let name_len = cstr_len(dev_ref.node.name.as_ptr(), 64);
        let full_len = cstr_len(name, 4096);
        if name_len == full_len {
            return -EPERM;
        }
        let num_str = name.add(name_len + fn_offset);
        let (subdev, endp) = parse_subdev(num_str);
        if (subdev == 0 && *num_str != b'0') || subdev < 0 || subdev as usize >= DEVFS_MAX_SUBDEVS {
            return -EPERM;
        }
        if *endp != 0 {
            return -EPERM;
        }
        let sd = &dev_ref.subdevs[subdev as usize];
        if sd.valid == 0 {
            return -EPERM;
        }
        if sd.mode & DEVFS_MODE_EX != 0 && sd.open_refcount > 0 {
            return -EPERM;
        }
        let want_read = (mode & O_RDONLY) != 0 || (mode & O_RDWR) == O_RDWR;
        let want_write = (mode & O_WRONLY) != 0 || (mode & O_RDWR) == O_RDWR;
        if want_read && sd.mode & DEVFS_MODE_R == 0 {
            return -EPERM;
        }
        if want_write && sd.mode & DEVFS_MODE_W == 0 {
            return -EPERM;
        }
        let data_ptr = AllocSysMemory(
            1,
            core::mem::size_of::<IomanData>() as i32,
            core::ptr::null_mut(),
        ) as *mut IomanData;
        if data_ptr.is_null() {
            return -EPERM;
        }
        *data_ptr = IomanData {
            hdev: dev_ref.hdev,
            dev,
            subdev,
            mode: mode as u32,
            loc: DevFsLoc(0),
        };
        let sd_mut = (*dev).subdevs.as_mut_ptr().add(subdev as usize);
        (*sd_mut).open_refcount += 1;
        let mut slot = 0usize;
        while slot < MAX_OPENFILES && !(*sd_mut).open_files[slot].is_null() {
            slot += 1;
        }
        if slot >= MAX_OPENFILES {
            FreeSysMemory(data_ptr as *mut c_void);
            return -EPERM;
        }
        (*sd_mut).open_files[slot] = data_ptr;
        (*dev).open_refcount += 1;
        (*file).privdata = data_ptr as *mut c_void;
    }
    0
}

extern "C" fn devfs_close(file: *mut IopFile) -> i32 {
    unsafe {
        let data_ptr = (*file).privdata as *mut IomanData;
        if data_ptr.is_null() || (*data_ptr).hdev == INVALID_HDEV {
            return -EPERM;
        }
        let dev = (*data_ptr).dev;
        if dev.is_null() {
            FreeSysMemory(data_ptr as *mut c_void);
            (*file).privdata = core::ptr::null_mut();
            return -EPERM;
        }
        let sd = (*dev).subdevs.as_mut_ptr().add((*data_ptr).subdev as usize);
        if (*sd).open_refcount > 0 {
            (*sd).open_refcount -= 1;
        }
        if (*dev).open_refcount > 0 {
            (*dev).open_refcount -= 1;
        }
        let mut slot = 0;
        while slot < MAX_OPENFILES && (*sd).open_files[slot] != data_ptr {
            slot += 1;
        }
        if slot != MAX_OPENFILES {
            (*sd).open_files[slot] = core::ptr::null_mut();
        }
        FreeSysMemory(data_ptr as *mut c_void);
    }
    0
}

#[inline(never)]
fn make_info(data_ptr: *const IomanData, dev: *const DevFsDevice) -> DevFsInfo {
    unsafe {
        let sd = (*data_ptr).subdev as usize;
        DevFsInfo {
            data: (*dev).subdevs[sd].data,
            subdev: (*data_ptr).subdev,
            mode: (*data_ptr).mode,
            loc: (*data_ptr).loc,
        }
    }
}

extern "C" fn devfs_ioctl(file: *mut IopFile, cmd: i32, args: *mut c_void) -> i32 {
    unsafe {
        if cmd == DEVFS_IOCTL_GETDESC {
            return -EPERM; // upstream plain-ioctl rejection
        }
        let data_ptr = (*file).privdata as *mut IomanData;
        if data_ptr.is_null() || (*data_ptr).hdev == INVALID_HDEV {
            return -EPERM;
        }
        let dev = (*data_ptr).dev;
        if dev.is_null() {
            FreeSysMemory(data_ptr as *mut c_void);
            (*file).privdata = core::ptr::null_mut();
            return -EPERM;
        }
        if let Some(handler) = (*dev).node.ioctl {
            let info = make_info(data_ptr, dev);
            return handler(&info, DEVFS_IOCTL_TYPE_1, cmd, args, 0, core::ptr::null_mut(), 0);
        }
    }
    -EPERM
}

/// iomanX `ioctl2` handler (upstream `devfs_ioctl2`): GETDESC is
/// served here (plain `ioctl` rejects it), everything else is
/// forwarded to the node's ioctl handler as TYPE_2.
extern "C" fn devfs_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    args: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        let data_ptr = (*file).privdata as *mut IomanData;
        if data_ptr.is_null() || (*data_ptr).hdev == INVALID_HDEV {
            return -EPERM;
        }
        let dev = (*data_ptr).dev;
        if dev.is_null() {
            FreeSysMemory(data_ptr as *mut c_void);
            (*file).privdata = core::ptr::null_mut();
            return -EPERM;
        }
        if cmd == DEVFS_IOCTL_GETDESC && !buf.is_null() && buflen >= DEVFS_MAX_DESC_LENGTH as u32
        {
            // strncpy(buf, desc, buflen-1) + forced NUL, return strlen.
            // Stored desc is a zero-padded fixed buffer, so an absent
            // description reads as "" (upstream returns 0 for NULL).
            let src = (*dev).node.desc.as_ptr();
            let dst = buf as *mut u8;
            let cap = buflen as usize - 1;
            let mut n = 0usize;
            while n < cap {
                let c = *src.add(n);
                if c == 0 {
                    break;
                }
                *dst.add(n) = c;
                n += 1;
            }
            *dst.add(cap) = 0;
            return n as i32;
        }
        if let Some(handler) = (*dev).node.ioctl {
            let info = make_info(data_ptr, dev);
            return handler(
                &info,
                DEVFS_IOCTL_TYPE_2,
                cmd,
                args,
                arglen as usize,
                buf,
                buflen as usize,
            );
        }
    }
    -EPERM
}

extern "C" fn devfs_read(file: *mut IopFile, buf: *mut u8, len: i32) -> i32 {
    unsafe {
        let data_ptr = (*file).privdata as *mut IomanData;
        if data_ptr.is_null() || (*data_ptr).hdev == INVALID_HDEV {
            return -EPERM;
        }
        let dev = (*data_ptr).dev;
        if dev.is_null() {
            FreeSysMemory(data_ptr as *mut c_void);
            (*file).privdata = core::ptr::null_mut();
            return -EPERM;
        }
        let sd = (*data_ptr).subdev as usize;
        if let Some(handler) = (*dev).node.read {
            if (*dev).subdevs[sd].mode & DEVFS_MODE_R != 0 {
                let info = make_info(data_ptr, dev);
                let bytes = handler(&info, buf, len);
                if bytes > 0 {
                    (*data_ptr).loc.0 += bytes as u64;
                }
                return bytes;
            }
        }
    }
    -EPERM
}

extern "C" fn devfs_dopen(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let d = inner();
        if name.is_null() || (*name != b'\\' && *name != b'/') {
            return -EPERM;
        }
        let mut i = 0;
        while i < MAX_OPEN_DIRFILES {
            let slot = (*d).open_dirfiles.as_mut_ptr().add(i);
            if (*slot).opened == 0 {
                (*slot).devno = 0;
                (*slot).hdev = INVALID_HDEV;
                (*slot).opened = 1;
                (*file).privdata = slot as *mut c_void;
                return 0;
            }
            i += 1;
        }
    }
    -EPERM
}

extern "C" fn devfs_dclose(file: *mut IopFile) -> i32 {
    unsafe {
        let dir = (*file).privdata as *mut DirectoryFile;
        if !dir.is_null() && (*dir).hdev == INVALID_HDEV {
            (*dir).opened = 0;
            (*file).privdata = core::ptr::null_mut();
        }
    }
    0
}

extern "C" fn devfs_dread(file: *mut IopFile, buf: *mut IoDirent) -> i32 {
    unsafe {
        let dir = (*file).privdata as *mut DirectoryFile;
        if dir.is_null() || (*dir).hdev != INVALID_HDEV || buf.is_null() {
            return 0;
        }
        let ret = fill_dirent(buf, (*dir).devno as i32);
        if ret != 0 {
            (*dir).devno += 1;
        }
        ret
    }
}

extern "C" fn devfs_getstat(_file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32 {
    unsafe {
        if name.is_null() || stat.is_null() {
            return -EPERM;
        }
        let mut fn_offset = 0usize;
        if *name == b'\\' || *name == b'/' {
            fn_offset = 1;
        }
        let dev = find_devicename(name.add(fn_offset));
        if dev.is_null() {
            return 0; // upstream falls through to return 0
        }
        let dev_ref = &*dev;
        let name_len = cstr_len(dev_ref.node.name.as_ptr(), 64);
        let full_len = cstr_len(name, 4096);
        if name_len == full_len {
            return -EPERM;
        }
        let num_str = name.add(name_len + fn_offset);
        let (subdev, endp) = parse_subdev(num_str);
        if (subdev == 0 && *num_str != b'0') || subdev < 0 || subdev as usize >= DEVFS_MAX_SUBDEVS {
            return -EPERM;
        }
        if *endp != 0 {
            return -EPERM;
        }
        let sd = &dev_ref.subdevs[subdev as usize];
        if sd.valid == 0 {
            return -EPERM;
        }
        let s = &mut *stat;
        *s = IoStat::default();
        s.size = sd.extent.lo();
        s.hisize = sd.extent.hi();
        s.mode = FIO_S_IFREG;
        if sd.mode & DEVFS_MODE_R != 0 {
            s.mode |= FIO_S_IRUSR;
        }
        if sd.mode & DEVFS_MODE_W != 0 {
            s.mode |= FIO_S_IWUSR;
        }
    }
    0
}

/// EPERM stubs (upstream ops-table entries).
extern "C" fn devfs_eperm_write(_file: *mut IopFile, _buf: *const u8, _size: i32) -> i32 {
    -EPERM
}
extern "C" fn devfs_eperm_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EPERM
}
extern "C" fn devfs_ret0_dev(_dev: *mut IopDevice) -> i32 {
    0
}

/// iomanX `format` wrapper (upstream table: EPERM).
extern "C" fn devfs_format_x(
    _file: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EPERM
}

/// iomanX `open` wrapper: drops the creation-mode argument.
extern "C" fn devfs_open_x(file: *mut IopFile, name: *const u8, flags: i32, _mode: i32) -> i32 {
    devfs_open(file, name, flags)
}

/// iomanX `mkdir` wrapper (upstream table: EPERM).
extern "C" fn devfs_mkdir_x(_file: *mut IopFile, _path: *const u8, _mode: i32) -> i32 {
    -EPERM
}

/// iomanX `dread` wrapper: plain handler fills a temporary plain
/// dirent (name at offset 40); convert to the extended layout
/// (name at offset 64) only on success.
extern "C" fn devfs_dread_x(file: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    unsafe {
        if buf.is_null() {
            return devfs_dread(file, core::ptr::null_mut());
        }
        let mut tmp = IoDirent {
            stat: IoStat::default(),
            name: [0; 256],
            privdata: core::ptr::null_mut(),
        };
        let ret = devfs_dread(file, &mut tmp as *mut IoDirent);
        if ret != 0 {
            (*buf).stat = IoxStat::from_plain(&tmp.stat);
            core::ptr::copy_nonoverlapping(
                tmp.name.as_ptr(),
                (*buf).name.as_mut_ptr(),
                256,
            );
            (*buf).privdata = tmp.privdata;
        }
        ret
    }
}

/// iomanX `getstat` wrapper: plain handler fills the 40-byte prefix.
extern "C" fn devfs_getstat_x(
    file: *mut IopFile,
    name: *const u8,
    stat: *mut IoxStat,
) -> i32 {
    unsafe {
        if stat.is_null() {
            return devfs_getstat(file, name, core::ptr::null_mut());
        }
        let mut tmp = (*stat).plain();
        let ret = devfs_getstat(file, name, &mut tmp as *mut IoStat);
        if ret == 0 {
            (*stat).copy_plain_from(&tmp);
            (*stat).private_0 = 0;
            (*stat).private_1 = 0;
            (*stat).private_2 = 0;
            (*stat).private_3 = 0;
            (*stat).private_4 = 0;
            (*stat).private_5 = 0;
        }
        ret
    }
}

/// iomanX `chstat` wrapper (upstream table: EPERM).
extern "C" fn devfs_chstat_x(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _mask: u32,
) -> i32 {
    -EPERM
}

/// EPERM `rename`/`symlink` stub (upstream extended filler).
extern "C" fn devfs_eperm_str_str(
    _file: *mut IopFile,
    _old: *const u8,
    _new: *const u8,
) -> i32 {
    -EPERM
}
/// EPERM `sync` stub.
extern "C" fn devfs_eperm_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EPERM
}
/// EPERM `mount` stub.
extern "C" fn devfs_eperm_mount(
    _file: *mut IopFile,
    _fsname: *const u8,
    _devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EPERM
}
/// EPERM `lseek64` stub.
extern "C" fn devfs_eperm_lseek64(_file: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EPERM as i64
}
/// EPERM `devctl` stub.
extern "C" fn devfs_eperm_devctl(
    _file: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EPERM
}
/// EPERM `readlink` stub.
extern "C" fn devfs_eperm_readlink(
    _file: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EPERM
}

static DEVFS_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: devfs_ret0_dev,
    deinit: devfs_ret0_dev,
    format: devfs_format_x,
    open: devfs_open_x,
    close: devfs_close,
    read: devfs_read,
    // upstream wires write/lseek to EPERM stubs (handlers exist
    // in the source but are not connected).
    write: devfs_eperm_write,
    lseek: devfs_eperm_write_seek,
    ioctl: devfs_ioctl,
    remove: devfs_eperm_str,
    mkdir: devfs_mkdir_x,
    rmdir: devfs_eperm_str,
    dopen: devfs_dopen,
    dclose: devfs_dclose,
    dread: devfs_dread_x,
    getstat: devfs_getstat_x,
    chstat: devfs_chstat_x,
    // Extended slots: upstream devfs fills them with EPERM stubs
    // except ioctl2 (GETDESC + TYPE_2 forwarding).
    rename: devfs_eperm_str_str,
    chdir: devfs_eperm_str,
    sync: devfs_eperm_sync,
    mount: devfs_eperm_mount,
    umount: devfs_eperm_str,
    lseek64: devfs_eperm_lseek64,
    devctl: devfs_eperm_devctl,
    symlink: devfs_eperm_str_str,
    readlink: devfs_eperm_readlink,
    ioctl2: devfs_ioctl2,
};

extern "C" fn devfs_eperm_write_seek(_file: *mut IopFile, _off: i32, _whence: i32) -> i32 {
    -EPERM
}

static mut DEVFS_DEVICE: IopDevice = IopDevice {
    name: b"devfs\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0x100,
    desc: b"PS2 Device FS Driver\0".as_ptr(),
    // Extended table behind the plain ops pointer: iomanX reads all
    // 27 slots because IOP_DT_FSEXT is set (see IopDeviceOpsX).
    ops: core::ptr::addr_of!(DEVFS_OPS) as *const prussia_iop_kernel::ioman::IopDeviceOps,
};

#[inline(never)]
fn init_devfs() -> i32 {
    unsafe {
        let d = inner();
        (*d).root_device = core::ptr::null_mut();
        (*d).dev_count = 0;
        let mut i = 0;
        while i < MAX_OPEN_DIRFILES {
            let slot = (*d).open_dirfiles.as_mut_ptr().add(i);
            (*slot).hdev = 0;
            (*slot).devno = 0;
            (*slot).opened = 0;
            i += 1;
        }
        let _ = DelDrv(b"devfs\0".as_ptr());
        AddDrv(core::ptr::addr_of!(DEVFS_DEVICE) as *const c_void)
    }
}

extern "C" {
    /// `devfs` v1.1 export table (defined in asm below).
    static _exp_devfs: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_devfs))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(exp_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if init_devfs() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}

// devfs v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_devfs\n",
    "_exp_devfs:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"devfs\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word DevFSAddDevice\n",
    ".word DevFSDelDevice\n",
    ".word DevFSAddSubDevice\n",
    ".word DevFSDelSubDevice\n",
    ".word 0\n",
);
