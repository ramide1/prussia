//! `sbusdebug` IOP module (ps2sdk `iop/debug/iop_sbusdbg` port, v1.0):
//! SBUS debug console. Installs a debug exception handler that forwards
//! the IOP exception frame to the EE over SIF2 and spins (polling SBUS
//! interrupts) until the EE releases the CPU; provides a `tty:` device
//! that sends output to the EE, and a controller thread that raises a
//! `break` when woken.
//!
//! Transliteration of `main.c`, `sbus_tty.c` and `sbus_dbg.c`
//! (AFL 2.0, ps2dev). Depends on the sbus (v1.1) and iopdebug (v1.1)
//! libraries.
//!
//! Deviations: the upstream `KprintfSet(&_kPrintf, NULL)` install is
//! not carried (it needs the sysclib `prnt` formatter and the sysmem
//! `KprintfSet` import; kernel debug output keeps going to the default
//! handler). `memcpy`/`strlen` are local byte loops.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, CreateThread, DelDrv, FlushDcache, FlushIcache, SleepThread, StartThread, iWakeupThread,
    io_close, io_open,
};
use prussia_iop_rt::imports::{
    iop_dbg_get_reg_frames, iop_dbg_set_handler, SIF2_send_cmd, SIF2_set_cmd_handler, SBUS_check_intr,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("sbusdebug", 1, 0);

/// Size of `IOP_RegFrame` (ps2_debug.h).
const REG_FRAME_SIZE: usize = 0xAC;
/// Size of `SIF2_CmdPkt`.
const SIF2_CMD_PKT_SIZE: u32 = 16;
/// `SIF2_CMD_DBG_PUTS`.
const SIF2_CMD_DBG_PUTS: u32 = 1;
/// `SIF2_CMD_DBG_EXC`.
const SIF2_CMD_DBG_EXC: u32 = 2;
/// `SIF2_CMD_DBG_CTRL`.
const SIF2_CMD_DBG_CTRL: u32 = 3;
/// `EPERM`.
const EPERM: i32 = 1;
/// `IOP_EXCEPTION_HDB`.
const IOP_EXCEPTION_HDB: i32 = 15;
/// `O_RDONLY`.
const O_RDONLY: i32 = 0x0001;
/// `O_WRONLY`.
const O_WRONLY: i32 = 0x0002;

/// `struct SBUS_ControlCPU_Params`.
#[repr(C)]
struct SbusControlCpuParams {
    mode: u32,
    reg_frame: [u8; REG_FRAME_SIZE],
}

/// Mutable module state.
struct State {
    iop_controlled: i32,
    iop_exception_state: i32,
    tid: i32,
    ex_def_frame: *mut c_void,
    ex_dbg_frame: *mut c_void,
}

static mut STATE: State = State {
    iop_controlled: 0,
    iop_exception_state: 0,
    tid: 0,
    ex_def_frame: core::ptr::null_mut(),
    ex_dbg_frame: core::ptr::null_mut(),
};

/// `black_box` accessor for the module state.
#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

fn memcpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        unsafe {
            *dst.add(i) = *src.add(i);
        }
        i += 1;
    }
}

fn strlen(s: *const u8) -> usize {
    let mut n = 0;
    unsafe {
        while *s.add(n) != 0 {
            n += 1;
        }
    }
    n
}

// ---- main.c ------------------------------------------------------------

/// `M_IOP_GET_CAUSE_EXCODE`.
fn cause_excode(cause: u32) -> i32 {
    ((cause >> 2) & 0x1F) as i32
}

/// `_iop_ex_handler` (called by the iopdebug dispatcher). The frame
/// pointer is `IOP_RegFrame *`; only `cause` (offset 0xA4) is read.
extern "C" fn iop_ex_handler(frame: *mut c_void) {
    unsafe {
        let cause = *((frame as *mut u8).add(0xA4) as *const u32);
        let excode = cause_excode(cause);
        let s = st();
        if excode == IOP_EXCEPTION_HDB {
            (*s).iop_exception_state = 2;
        } else {
            (*s).iop_exception_state = 1;
        }
        (*s).iop_controlled = 1;
        // signal to the EE that an IOP exception occured.
        signal_iop_exception(frame);
        // wait for EE to send an "IOP control" command and release the IOP.
        while (*s).iop_controlled != 0 {
            // since we're spinning in an interrupt-disabled state, we have to
            // manually poll for SBUS interrupts from EE, otherwise we'll never
            // get released!
            SBUS_check_intr();
        }
    }
}

/// `_controller_thread`.
extern "C" fn controller_thread(_arg: *mut c_void) {
    loop {
        unsafe {
            SleepThread();
            soft_break();
        }
    }
}

/// `create_th`.
fn create_th() {
    #[repr(C)]
    struct IopThread {
        attr: u32,
        option: u32,
        thread: Option<extern "C" fn(*mut c_void)>,
        stacksize: u32,
        priority: u32,
    }
    // TH_C
    const TH_C: u32 = 0x0200_0000;
    let param = IopThread {
        attr: TH_C,
        thread: Some(controller_thread),
        priority: 9, // highest possible priority
        stacksize: 512, // tiny stack, not much is needed!
        option: 0,
    };
    unsafe {
        let tid = CreateThread(&param as *const IopThread as *mut c_void);
        (*st()).tid = tid;
        StartThread(tid, core::ptr::null_mut());
    }
}

/// `soft_break` (upstream inline asm).
core::arch::global_asm!(
    ".set push\n",
    ".set noreorder\n",
    ".set noat\n",
    ".global soft_break\n",
    ".ent soft_break\n",
    "soft_break:\n",
    "nop\n",
    "break\n",
    "nop\n",
    "jr $ra\n",
    "nop\n",
    ".end soft_break\n",
    ".set pop\n",
);

extern "C" {
    /// `soft_break` (asm above).
    fn soft_break();
}

// ---- sbus_tty.c --------------------------------------------------------

/// `ttyfs_init`.
extern "C" fn ttyfs_init(_device: *mut c_void) -> i32 {
    0
}

/// `ttyfs_deinit`.
extern "C" fn ttyfs_deinit(_device: *mut c_void) -> i32 {
    0
}

/// `ttyfs_open`.
extern "C" fn ttyfs_open(_file: *mut c_void, _name: *const u8, _flags: i32) -> i32 {
    0
}

/// `ttyfs_dopen`.
extern "C" fn ttyfs_dopen(_file: *mut c_void, _name: *const u8) -> i32 {
    0
}

/// `ttyfs_close`.
extern "C" fn ttyfs_close(_file: *mut c_void) -> i32 {
    0
}

/// `ttyfs_write`.
extern "C" fn ttyfs_write(_file: *mut c_void, ptr: *const u8, size: i32) -> i32 {
    let mut temp = [0u8; 65];
    let mut b_count: i32 = 0;
    while b_count < size {
        let mut to_write = size - b_count;
        if to_write > 64 {
            to_write = 64;
        }
        unsafe {
            memcpy(temp.as_mut_ptr(), ptr.offset(b_count as isize), to_write as usize);
        }
        temp[to_write as usize] = 0;
        sbus_tty_puts(temp.as_ptr());
        b_count += to_write;
    }
    b_count
}

macro_rules! retval {
    ($name:ident, $val:expr) => {
        extern "C" fn $name(_file: *mut c_void) -> i32 {
            -$val
        }
    };
}

retval!(ttyfs_format, EPERM);
retval!(ttyfs_lseek, EPERM);
retval!(ttyfs_ioctl, EPERM);
retval!(ttyfs_remove, EPERM);
retval!(ttyfs_mkdir, EPERM);
retval!(ttyfs_rmdir, EPERM);
retval!(ttyfs_dread, EPERM);
retval!(ttyfs_getstat, EPERM);
retval!(ttyfs_chstat, EPERM);

/// `ttyfs_read`.
extern "C" fn ttyfs_read(_file: *mut c_void, _ptr: *mut u8, _size: i32) -> i32 {
    -EPERM
}

/// `iop_device_ops_t fsd_ops`.
#[repr(C)]
struct IopDeviceOps {
    init: extern "C" fn(*mut c_void) -> i32,
    deinit: extern "C" fn(*mut c_void) -> i32,
    format: extern "C" fn(*mut c_void) -> i32,
    open: extern "C" fn(*mut c_void, *const u8, i32) -> i32,
    close: extern "C" fn(*mut c_void) -> i32,
    read: extern "C" fn(*mut c_void, *mut u8, i32) -> i32,
    write: extern "C" fn(*mut c_void, *const u8, i32) -> i32,
    lseek: extern "C" fn(*mut c_void) -> i32,
    ioctl: extern "C" fn(*mut c_void) -> i32,
    remove: extern "C" fn(*mut c_void) -> i32,
    mkdir: extern "C" fn(*mut c_void) -> i32,
    rmdir: extern "C" fn(*mut c_void) -> i32,
    dopen: extern "C" fn(*mut c_void, *const u8) -> i32,
    dclose: extern "C" fn(*mut c_void) -> i32,
    dread: extern "C" fn(*mut c_void) -> i32,
    getstat: extern "C" fn(*mut c_void) -> i32,
    chstat: extern "C" fn(*mut c_void) -> i32,
}

/// `fsd_ops`.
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
    dclose: ttyfs_close,
    dread: ttyfs_dread,
    getstat: ttyfs_getstat,
    chstat: ttyfs_chstat,
};

/// `iop_device_t tty_fsd`.
#[repr(C)]
struct IopDevice {
    name: *const u8,
    device_type: u32,
    version: u32,
    desc: *const u8,
    ops: *const IopDeviceOps,
}

/// `IOP_DT_FS`.
const IOP_DT_FS: u32 = 0x10;

static mut TTY_FSD: IopDevice = IopDevice {
    name: b"tty\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"TTY via EE SIO\0".as_ptr(),
    ops: &FSD_OPS,
};

/// `black_box` accessor for `TTY_FSD`.
#[inline(never)]
fn tty_fsd_ptr() -> *mut IopDevice {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(TTY_FSD)) }
}

/// `sbus_tty_init`.
fn sbus_tty_init() -> i32 {
    unsafe {
        io_close(0);
        io_close(1);
        DelDrv((*tty_fsd_ptr()).name);
        DelDrv(b"dummytty\0".as_ptr());
        if AddDrv(tty_fsd_ptr() as *const c_void) != 0 {
            return -1;
        }
        io_open(b"tty:\0".as_ptr(), O_RDONLY);
        io_open(b"tty:\0".as_ptr(), O_WRONLY);
        // Upstream also installs a Kprintf handler here; see the crate
        // docs for why that is not carried.
    }
    0
}

// ---- sbus_dbg.c --------------------------------------------------------

/// `sbus_tty_puts`: send a string to EE for output.
fn sbus_tty_puts(str: *const u8) {
    unsafe {
        SIF2_send_cmd(
            SIF2_CMD_DBG_PUTS,
            str as *mut c_void,
            (strlen(str) + 1) as i32,
        );
    }
}

/// `signal_iop_exception`.
fn signal_iop_exception(frame: *mut c_void) {
    unsafe {
        SIF2_send_cmd(SIF2_CMD_DBG_EXC, frame, REG_FRAME_SIZE as i32);
    }
}

/// `_sif2_cmd_dbg_control`.
extern "C" fn sif2_cmd_dbg_control(cmd: *mut c_void, _param: *mut c_void) {
    unsafe {
        let params = (cmd as u32 + SIF2_CMD_PKT_SIZE) as *mut SbusControlCpuParams;
        let s = st();
        if (*params).mode == 1 {
            // wake up the controller thread.
            iWakeupThread((*s).tid);
        } else {
            if (*s).iop_exception_state == 0 {
                return;
            }
            let frame = if (*s).iop_exception_state == 1 {
                (*s).ex_def_frame as *mut u8
            } else {
                (*s).ex_dbg_frame as *mut u8
            };
            // update the register frame and release the CPU.
            memcpy(
                frame,
                (*params).reg_frame.as_ptr(),
                REG_FRAME_SIZE,
            );
            FlushIcache();
            FlushDcache();
            (*s).iop_exception_state = 0;
            (*s).iop_controlled = 0;
        }
    }
}

/// `SBUS_dbg_init`.
fn sbus_dbg_init() {
    unsafe {
        let s = st();
        let mut def_frame: *mut c_void = core::ptr::null_mut();
        let mut dbg_frame: *mut c_void = core::ptr::null_mut();
        iop_dbg_get_reg_frames(&mut def_frame, &mut dbg_frame);
        (*s).ex_def_frame = def_frame;
        (*s).ex_dbg_frame = dbg_frame;
        SIF2_set_cmd_handler(
            SIF2_CMD_DBG_CTRL as i32,
            sif2_cmd_dbg_control as *mut c_void,
            core::ptr::null_mut(),
        );
    }
}

// ---- module entry ------------------------------------------------------

/// `int _start(int argc, char *argv[])`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let mut i = 2;
    while i <= 7 {
        unsafe {
            iop_dbg_set_handler(i, iop_ex_handler as *mut c_void);
        }
        i += 1;
    }
    i = 9;
    while i <= 15 {
        unsafe {
            iop_dbg_set_handler(i, iop_ex_handler as *mut c_void);
        }
        i += 1;
    }
    create_th();
    if sbus_tty_init() != 0 {
        unsafe {
            prussia_iop_rt::imports::printf(b"Failed initializing SBUS TTY system!\n\0".as_ptr());
        }
        return MODULE_NO_RESIDENT_END;
    }
    sbus_dbg_init();
    unsafe {
        FlushIcache();
        FlushDcache();
        prussia_iop_rt::imports::printf(b"IOP SBUS Debug installed!\n\0".as_ptr());
    }
    MODULE_RESIDENT_END
}