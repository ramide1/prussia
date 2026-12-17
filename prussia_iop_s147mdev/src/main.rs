//! `S147MDEV` IOP module (ps2sdk `iop/arcade/s147mdev` port, v2.1):
//! System 147 multi-device file system manager. Registers the `atfile`
//! device, keeps up to ten backing device tables, and forwards file
//! operations to the unit selected by the IOP file's unit number
//! (`unit / 10`). Exports (`s147mdev` v1.1): `_start` (0),
//! `s147mdev_4_addfs` (4), `s147mdev_5_delfs` (5).
//!
//! Transliteration of `s147mdev.c` (AFL 2.0, ps2dev). The device ops
//! table is a raw-pointer table like upstream (several slots are the
//! same `nulldev` function cast to different prototypes), while calls
//! into registered client devices use the typed ioman layout. Arcade
//! hardware does not exist in this environment: evidence is build +
//! PCSX2 load.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, DelDrv, Kprintf, RegisterLibraryEntries};
use prussia_iop_kernel::ioman::{IopDevice, IopFile};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("S147MDEV", 2, 1);

/// `ENODEV`.
const ENODEV: i32 = 19;
/// `IOP_DT_FS`.
const IOP_DT_FS: u32 = 0x10;

/// Loose `iop_device_ops_t` mirror: every slot is a raw pointer so the
/// same `nulldev` function can fill slots with different prototypes
/// (exactly upstream's `(void *)&atfile_drv_op_nulldev` casts).
#[repr(C)]
struct AtFileOps {
    init: *const c_void,
    deinit: *const c_void,
    format: *const c_void,
    open: *const c_void,
    close: *const c_void,
    read: *const c_void,
    write: *const c_void,
    lseek: *const c_void,
    ioctl: *const c_void,
    remove: *const c_void,
    mkdir: *const c_void,
    rmdir: *const c_void,
    dopen: *const c_void,
    dclose: *const c_void,
    dread: *const c_void,
    getstat: *const c_void,
    chstat: *const c_void,
}

/// Loose `iop_device_t` mirror (same layout as [`IopDevice`]).
#[repr(C)]
struct AtFileDevice {
    name: *const u8,
    device_type: u32,
    version: u32,
    desc: *const u8,
    ops: *const AtFileOps,
}

/// Mutable module state.
struct State {
    device: AtFileDevice,
    unit_info: [*mut IopDevice; 10],
}

static mut STATE: State = State {
    device: AtFileDevice {
        name: core::ptr::null(),
        device_type: 0,
        version: 0,
        desc: core::ptr::null(),
        ops: core::ptr::null(),
    },
    unit_info: [core::ptr::null_mut(); 10],
};

#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

/// `atfile_drv_ops`: the registered device's callback table.
///
/// SAFETY: the table only holds function pointers into this module's
/// text; it is immutable and shared read-only with ioman.
unsafe impl Sync for AtFileOps {}

static ATFILE_DRV_OPS: AtFileOps = AtFileOps {
    init: atfile_drv_op_init as *const c_void,
    deinit: atfile_drv_op_deinit as *const c_void,
    format: atfile_drv_op_nulldev as *const c_void,
    open: atfile_drv_op_open as *const c_void,
    close: atfile_drv_op_close as *const c_void,
    read: atfile_drv_op_read as *const c_void,
    write: atfile_drv_op_write as *const c_void,
    lseek: atfile_drv_op_lseek as *const c_void,
    ioctl: atfile_drv_op_nulldev as *const c_void,
    remove: atfile_drv_op_nulldev as *const c_void,
    mkdir: atfile_drv_op_nulldev as *const c_void,
    rmdir: atfile_drv_op_nulldev as *const c_void,
    dopen: atfile_drv_op_nulldev as *const c_void,
    dclose: atfile_drv_op_nulldev as *const c_void,
    dread: atfile_drv_op_nulldev as *const c_void,
    getstat: atfile_drv_op_nulldev as *const c_void,
    chstat: atfile_drv_op_nulldev as *const c_void,
};

/// `register_atfile_ioman_device`.
unsafe fn register_atfile_ioman_device(name: *const u8, desc: *const u8) -> i32 {
    let s = st();
    for i in 0..10 {
        (*s).unit_info[i] = core::ptr::null_mut();
    }
    (*s).device.name = name;
    (*s).device.device_type = IOP_DT_FS;
    (*s).device.version = 0;
    (*s).device.desc = desc;
    (*s).device.ops = &ATFILE_DRV_OPS;
    DelDrv(name);
    AddDrv(core::ptr::addr_of!((*s).device) as *const c_void);
    0
}

/// `s147mdev_4_addfs` (export 4).
#[no_mangle]
pub extern "C" fn s147mdev_4_addfs(drv: *mut IopDevice, unit10: i32) -> i32 {
    unsafe {
        if unit10 < 0 || unit10 >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -1;
        }
        if drv.is_null() {
            Kprintf(b"s147mdev.irx: Invalid device table\n\0".as_ptr());
            return -1;
        }
        let ops = (*drv).ops;
        let res = ((*ops).init)(drv);
        if res >= 0 {
            (*st()).unit_info[(unit10 / 10) as usize] = drv;
        }
        res
    }
}

/// `s147mdev_5_delfs` (export 5).
#[no_mangle]
pub extern "C" fn s147mdev_5_delfs(unit10: i32) -> i32 {
    unsafe {
        if unit10 < 0 || unit10 >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -1;
        }
        let s = st();
        let dev = (*s).unit_info[(unit10 / 10) as usize];
        let res = if !dev.is_null() {
            (((*(*dev).ops).deinit)(dev)) as i32
        } else {
            0
        };
        if res >= 0 {
            (*s).unit_info[(unit10 / 10) as usize] = core::ptr::null_mut();
        }
        res
    }
}

/// `atfile_drv_op_nulldev`.
extern "C" fn atfile_drv_op_nulldev(f: *const IopFile) -> i32 {
    unsafe {
        let unit = (*f).unit;
        // Unofficial: add bounds check here
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        if (*st()).unit_info[(unit / 10) as usize].is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
    }
    0
}

/// `atfile_drv_op_init`.
extern "C" fn atfile_drv_op_init(_dev: *mut IopDevice) -> i32 {
    0
}

/// `atfile_drv_op_deinit`.
extern "C" fn atfile_drv_op_deinit(_dev: *mut IopDevice) -> i32 {
    0
}

/// Stack file template (upstream `iop_file_t fstk`).
fn make_fstk(f: *mut IopFile) -> IopFile {
    unsafe {
        IopFile {
            mode: (*f).mode,
            unit: (*f).unit % 10,
            device: (*f).device,
            privdata: (*f).privdata,
        }
    }
}

/// `atfile_drv_op_open`.
extern "C" fn atfile_drv_op_open(f: *mut IopFile, name: *const u8, flags: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        let mut fstk = make_fstk(f);
        fstk.privdata = core::ptr::null_mut();
        let dev = (*st()).unit_info[(unit / 10) as usize];
        if dev.is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
        let res = (((*(*dev).ops).open)(&mut fstk, name, flags)) as i32;
        (*f).privdata = fstk.privdata;
        res
    }
}

/// `atfile_drv_op_close`.
extern "C" fn atfile_drv_op_close(f: *mut IopFile) -> i32 {
    unsafe {
        let unit = (*f).unit;
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        let mut fstk = make_fstk(f);
        let dev = (*st()).unit_info[(unit / 10) as usize];
        if dev.is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
        (((*(*dev).ops).close)(&mut fstk)) as i32
    }
}

/// `atfile_drv_op_read`.
extern "C" fn atfile_drv_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        let mut fstk = make_fstk(f);
        let dev = (*st()).unit_info[(unit / 10) as usize];
        if dev.is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
        (((*(*dev).ops).read)(&mut fstk, ptr, size)) as i32
    }
}

/// `atfile_drv_op_write`.
extern "C" fn atfile_drv_op_write(f: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        let mut fstk = make_fstk(f);
        let dev = (*st()).unit_info[(unit / 10) as usize];
        if dev.is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
        (((*(*dev).ops).write)(&mut fstk, ptr, size)) as i32
    }
}

/// `atfile_drv_op_lseek`.
extern "C" fn atfile_drv_op_lseek(f: *mut IopFile, offset: i32, mode: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        if unit < 0 || unit >= 100 {
            Kprintf(b"s147mdev.irx: Invalid unit number\n\0".as_ptr());
            return -ENODEV;
        }
        let mut fstk = make_fstk(f);
        let dev = (*st()).unit_info[(unit / 10) as usize];
        if dev.is_null() {
            Kprintf(
                b"s147mdev.irx: Undefined unit number (%d), do nothing\n\0".as_ptr(),
                unit,
            );
            return -ENODEV;
        }
        (((*(*dev).ops).lseek)(&mut fstk, offset, mode)) as i32
    }
}

extern "C" {
    /// `s147mdev` v1.1 export table (defined in asm below).
    static _exp_s147mdev: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_s147mdev))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    unsafe {
        Kprintf(
            b"\ns147mdev.irx: System147 Multi Device File System Manager v%d.%d\n\0".as_ptr(),
            2,
            1,
        );
        register_atfile_ioman_device(b"atfile\0".as_ptr(), b"Multi Device File System\0".as_ptr());
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            Kprintf(b"s147mdev.irx: RegisterLibraryEntries - Failed.\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        Kprintf(b"s147mdev.irx: RegisterLibraryEntries - OK.\n\0".as_ptr());
    }
    MODULE_RESIDENT_END
}

// s147mdev v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_s147mdev\n",
    "_exp_s147mdev:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"s147mdev\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word s147mdev_4_addfs\n",
    ".word s147mdev_5_delfs\n",
    ".word 0\n",
);