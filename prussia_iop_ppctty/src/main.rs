//! `ppctty` IOP module (ps2sdk `iop/debug/ppctty` port, v1.0):
//! registers a `tty:` character device whose writes go to the
//! Deckard's PPC UART transmit register (0x1F80380C), and
//! redirects stdin/stdout (fds 0/1) to it on init.
//!
//! Transliteration of `main.c` + `tty.c` (AFL 2.0, ps2dev).
//! On a non-Deckard console (`IOP_CPU_TYPE` bit 31 of GM_IF
//! 0x1F801450 clear = MIPS R3000) the module exits
//! non-resident, exactly as upstream.
//!
//! Deviations: `memcpy` of a chunk into the 65-byte staging buffer
//! is a plain byte loop (the sysclib import table is not linked);
//! the optional upstream `KPRINTF`/`DEBUG` compile switches are
//! not carried (upstream defaults are off).

#![no_std]
#![no_main]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_open, AddDrv, CreateSema, DelDrv, DeleteSema, FlushDcache, FlushIcache, SignalSema,
    WaitSema,
};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat};
use prussia_iop_rt::imports::printf;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("ppctty", 1, 0);

/// `MODNAME`.
const MODNAME: &[u8] = b"ppctty\0";

/// `PPC_UART_TX` (main.c): PPC UART transmit register.
const PPC_UART_TX: *mut u8 = 0x1F80_380C as *mut u8;

/// `GM_IF` (iop_regs.h): bit 31 selects the IOP type.
const GM_IF: *const u32 = 0x1F80_1450 as *const u32;
/// `GM_IOP_TYPE`.
const GM_IOP_TYPE: u32 = 0x8000_0000;
/// `IOP_TYPE_MIPSR3000`.
const IOP_TYPE_MIPSR3000: u32 = 0;

/// `EPERM` (errno.h).
const EPERM: i32 = 1;

/// `O_RDONLY` (fcntl.h).
const O_RDONLY: i32 = 0x0001;
/// `O_WRONLY` (fcntl.h).
const O_WRONLY: i32 = 0x0002;

/// `IOP_MUTEX_UNLOCKED` (thsemap.h).
const IOP_MUTEX_UNLOCKED: i32 = 1;

/// `iop_sema_t` (thsemap.h).
#[repr(C)]
struct IopSema {
    attr: u32,
    option: u32,
    initial: i32,
    max: i32,
}

/// `static int tty_sema`.
static mut TTY_SEMA: i32 = -1;

/// `black_box` accessor for `TTY_SEMA`: one HI16/LO16 pair per use
/// keeps srxfixup's IRX1 relocation check happy.
#[inline(never)]
fn tty_sema_ptr() -> *mut i32 {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(TTY_SEMA)) }
}

/// `void tty_puts(const char *str)`.
extern "C" fn tty_puts(str: *const u8) {
    if str.is_null() {
        return;
    }
    unsafe {
        let mut p = str;
        while *p != 0 {
            core::ptr::write_volatile(PPC_UART_TX, *p);
            p = p.add(1);
        }
    }
}

/// `static int ttyfs_init(iop_device_t *device)`.
extern "C" fn ttyfs_init(_device: *mut IopDevice) -> i32 {
    unsafe {
        *tty_sema_ptr() = create_mutex(IOP_MUTEX_UNLOCKED);
        if *tty_sema_ptr() < 0 {
            return -1;
        }
    }
    0
}

/// `CreateMutex` (thsemap.h inline): a binary semaphore.
fn create_mutex(state: i32) -> i32 {
    let sema = IopSema {
        attr: 0,
        option: 0,
        initial: state,
        max: 1,
    };
    unsafe { CreateSema(&sema as *const IopSema as *const c_void) }
}

/// `static int ttyfs_deinit(iop_device_t *device)`.
extern "C" fn ttyfs_deinit(_device: *mut IopDevice) -> i32 {
    unsafe {
        DeleteSema(*tty_sema_ptr());
    }
    0
}

/// `static int ttyfs_write(iop_file_t *file, void *ptr, int size)`.
extern "C" fn ttyfs_write(_file: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    let mut temp = [0u8; 65];
    let mut b_count: i32 = 0;

    unsafe {
        WaitSema(*tty_sema_ptr());
        while b_count < size {
            let mut to_write = size - b_count;
            if to_write > 64 {
                to_write = 64;
            }
            // upstream memcpy(temp, &ptr[bCount], toWrite)
            let mut i = 0;
            while i < to_write {
                temp[i as usize] = *ptr.offset((b_count + i) as isize);
                i += 1;
            }
            temp[to_write as usize] = 0;
            tty_puts(temp.as_ptr());
            b_count += to_write;
        }
        SignalSema(*tty_sema_ptr());
    }

    b_count
}

/// Stub ops returning `-val` (upstream `IOMAN_RETURN_VALUE_IMPL(val)`).
extern "C" fn ttyfs_format(_file: *mut IopFile) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_open(_file: *mut IopFile, _name: *const u8, _flags: i32) -> i32 {
    0
}
extern "C" fn ttyfs_close(_file: *mut IopFile) -> i32 {
    0
}
extern "C" fn ttyfs_read(_file: *mut IopFile, _ptr: *mut u8, _size: i32) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_lseek(_file: *mut IopFile, _offset: i32, _mode: i32) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_remove(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_mkdir(_file: *mut IopFile, _path: *const u8) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_rmdir(_file: *mut IopFile, _path: *const u8) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_dopen(_file: *mut IopFile, _path: *const u8) -> i32 {
    0
}
extern "C" fn ttyfs_dclose(_file: *mut IopFile) -> i32 {
    0
}
extern "C" fn ttyfs_dread(_file: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_getstat(_file: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    -EPERM
}
extern "C" fn ttyfs_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _statmask: u32,
) -> i32 {
    -EPERM
}

/// `static iop_device_ops_t fsd_ops`.
static FSD_OPS: IopDeviceOps = IopDeviceOps {
    init: ttyfs_init,
    deinit: ttyfs_deinit,
    format: ttyfs_format,
    open: ttyfs_open,
    close: ttyfs_close,
    read: ttyfs_read,
    write: ttyfs_write,
    lseek: ttyfs_lseek,
    ioctl: ttyfs_ioctl,
    remove: ttyfs_remove,
    mkdir: ttyfs_mkdir,
    rmdir: ttyfs_rmdir,
    dopen: ttyfs_dopen,
    dclose: ttyfs_dclose,
    dread: ttyfs_dread,
    getstat: ttyfs_getstat,
    chstat: ttyfs_chstat,
};

/// `static iop_device_t tty_fsd`.
static mut TTY_FSD: IopDevice = IopDevice {
    name: b"tty\0".as_ptr(),
    // IOP_DT_CHAR | IOP_DT_CONS
    device_type: 0x01 | 0x02,
    version: 1,
    desc: b"TTY via PPC SIO\0".as_ptr(),
    ops: &FSD_OPS,
};

/// `black_box` accessor for `TTY_FSD` (single HI16/LO16 pair).
#[inline(never)]
fn tty_fsd_ptr() -> *mut IopDevice {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(TTY_FSD)) }
}

/// `int tty_init(void)`.
fn tty_init() -> i32 {
    unsafe {
        DelDrv((*tty_fsd_ptr()).name);
        DelDrv(b"dummytty\0".as_ptr());

        if AddDrv(tty_fsd_ptr() as *const c_void) != 0 {
            return -1;
        }

        // open stdin
        io_close(0);
        io_open(b"tty:\0".as_ptr(), O_RDONLY);
        // open stdout
        io_close(1);
        io_open(b"tty:\0".as_ptr(), O_WRONLY);
    }
    0
}

/// `int _start(int argc, char *argv[])`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if (*GM_IF & GM_IOP_TYPE) == IOP_TYPE_MIPSR3000 {
            print_fmt(MODNAME.as_ptr());
            print_fmt(b": THIS PS2 IS NOT DECKARD\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
    }

    if tty_init() != 0 {
        unsafe {
            print_fmt(b"Failed initializing PPC TTY system!\n\0".as_ptr());
        }
        return MODULE_NO_RESIDENT_END;
    }

    unsafe {
        FlushIcache();
        FlushDcache();
    }

    unsafe {
        print_fmt(b"IOP PPC TTY installed!\n\0".as_ptr());
    }

    MODULE_RESIDENT_END
}

/// `printf` on a static format string.
fn print_fmt(msg: *const u8) -> i32 {
    unsafe { prussia_iop_rt::imports::printf(msg) }
}
