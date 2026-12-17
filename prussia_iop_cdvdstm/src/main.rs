//! `CDVDSTM` IOP module (ps2sdk `iop/cdvd/cdvdstm` port, `cdvd_st_driver`
//! 2.2): the CD-ROM streaming driver. It registers the `cdrom_stm` iomanX
//! device, whose devctl commands (0x4393/0x4394/0x4396/0x4398) drive the
//! IOP-side and EE-side streaming engines of cdvdman.
//!
//! Transliteration of `cdvdstm.c` (AFL 2.0, ps2dev; based on the SCE SDK
//! 3.1.0 module). No disc is available in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime, so `iop_main` always returns `MODULE_RESIDENT_END`; the
//! hand-written `optimized_memcpy` assembly is replaced by
//! `core::ptr::copy_nonoverlapping` (identical semantics).

#![no_std]
#![no_main]
#![allow(non_snake_case)]
#![allow(non_upper_case_globals)]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

mod ee;
mod iop;
mod state;

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    AddDrv, CancelAlarm, CpuResumeIntr, CpuSuspendIntr, DelDrv, QueryIntrContext,
    RegisterLibraryEntries, ReleaseLibraryEntries, SetEventFlag, iCancelAlarm, iSetEventFlag,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_rt::imports::{sceCdSC, sceCdStStop};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

use state::{st, CdromStmDevctl};

irx_id!("cdvd_st_driver", 2, 2);

/// `EIO` (`errno.h`).
const EIO: i32 = 5;
/// `KE_LIBRARY_NOTFOUND` (`kerr.h`).
const KE_LIBRARY_NOTFOUND: i32 = -213;

/// `SCECdSecS2048`.
const SCECdSecS2048: u8 = 0;
/// `SCECdSpinMax`.
const SCECdSpinMax: u8 = 0;

/// `vCancelAlarm` (`cdvdstm.c`): interrupt-safe `CancelAlarm`.
pub(crate) unsafe fn vCancelAlarm(
    alarm_cb: extern "C" fn(*mut c_void) -> u32,
    arg: *mut c_void,
) -> i32 {
    if QueryIntrContext() != 0 {
        iCancelAlarm(alarm_cb, arg)
    } else {
        CancelAlarm(alarm_cb, arg)
    }
}

/// `vSetEventFlag` (`cdvdstm.c`): interrupt-safe `SetEventFlag`.
pub(crate) unsafe fn vSetEventFlag() -> i32 {
    if QueryIntrContext() != 0 {
        iSetEventFlag(st().g_cdvdman_intr_efid, 8)
    } else {
        SetEventFlag(st().g_cdvdman_intr_efid, 8)
    }
}

/// `vClearEventFlag` (`cdvdstm.c`): interrupt-safe `ClearEventFlag`.
pub(crate) unsafe fn vClearEventFlag() -> i32 {
    if QueryIntrContext() != 0 {
        prussia_iop_kernel::imports::iClearEventFlag(st().g_cdvdman_intr_efid, !8u32)
    } else {
        prussia_iop_kernel::imports::ClearEventFlag(st().g_cdvdman_intr_efid, !8u32)
    }
}

/// `cdvdstm_dummyentry` (`cdvdstm.c`).
#[no_mangle]
pub extern "C" fn cdvdstm_dummyentry() -> i32 {
    0
}

/// `cdvdstm_termcall` (`cdvdstm.c`).
#[no_mangle]
pub unsafe extern "C" fn cdvdstm_termcall() -> i32 {
    let mut instruct: CdromStmDevctl = core::mem::zeroed();
    let mut outres: i32 = 0;

    instruct.m_cmdid = 3;
    instruct.m_rmode.datapattern = SCECdSecS2048;
    instruct.m_rmode.spindlctrl = SCECdSpinMax;
    instruct.m_rmode.trycount = 0;
    ee::ee_stream_handler_normal(&mut instruct, 0x14, &mut outres);
    sceCdStStop();
    0
}

/// `cdrom_stm_init` (`cdvdstm.c`).
extern "C" fn cdrom_stm_init(_device: *mut IopDevice) -> i32 {
    unsafe {
        let mut semaparam: [u32; 4] = [0; 4];

        // attr = SA_THPRI, initial = 1, max = 1, option = 0.
        semaparam[0] = 0x0200;
        semaparam[1] = 1;
        semaparam[2] = 1;
        semaparam[3] = 0;
        st().g_cdvdstm_semid =
            prussia_iop_kernel::imports::CreateSema(semaparam.as_ptr() as *const c_void);
        0
    }
}

/// `cdrom_stm_deinit` (`cdvdstm.c`).
extern "C" fn cdrom_stm_deinit(_device: *mut IopDevice) -> i32 {
    unsafe {
        prussia_iop_kernel::imports::SignalSema(st().g_cdvdstm_semid);
        prussia_iop_kernel::imports::DeleteSema(st().g_cdvdstm_semid);
        0
    }
}

/// `cdrom_stm_devctl` (`cdvdstm.c`).
extern "C" fn cdrom_stm_devctl(
    _f: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    inbuf: *mut c_void,
    inbuf_len: u32,
    outbuf: *mut c_void,
    _outbuf_len: u32,
) -> i32 {
    let instruct = inbuf as *mut CdromStmDevctl;
    let outres_ptr = outbuf as *mut i32;
    let mut retres: i32;

    unsafe {
    prussia_iop_kernel::imports::WaitSema(st().g_cdvdstm_semid);
    retres = 0;
    if st().g_cdvdstm_in_deldrv != 0 {
        prussia_iop_kernel::imports::SignalSema(st().g_cdvdstm_semid);
        return -EIO;
    }
    match cmd {
        0x4393 => {
            if (*instruct).m_cmdid == 5 || (*instruct).m_cmdid == 3 || (*instruct).m_cmdid.wrapping_sub(7) < 2 {
                vSetEventFlag();
            }
            *outres_ptr = iop::iop_stream_handler(
                (*instruct).m_posszarg1,
                (*instruct).m_posszarg2,
                (*instruct).m_buffer,
                (*instruct).m_cmdid as i32,
                &(*instruct).m_rmode,
                &mut (*instruct).m_error as *mut u32 as *mut i32,
            ) as i32;
        }
        0x4394 => {
            *outres_ptr = iop::sceCdStream0(
                (*instruct).m_posszarg2 as i32,
                (*instruct).m_buffer as *mut i8,
                (*instruct).m_cmdid as i32,
                &mut (*instruct).m_error as *mut u32 as *mut i32,
            );
        }
        0x4396 => {
            ee::ee_stream_handler_normal(instruct, inbuf_len as i32, outres_ptr);
        }
        0x4398 => {
            ee::ee_stream_handler_cdda(instruct, inbuf_len as i32, outres_ptr);
        }
        _ => {
            let mut c = prussia_iop_kernel::console::IopConsole::new();
            use core::fmt::Write;

            let _ = write!(c, "Un-support devctl {:08x}\n", cmd);
            retres = -EIO;
        }
    }
    prussia_iop_kernel::imports::SignalSema(st().g_cdvdstm_semid);
    }
    retres
}

// ---- EIO stubs for the unused iomanX slots -----------------------------

extern "C" fn eio_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}
extern "C" fn eio_open(_f: *mut IopFile, _name: *const u8, _flags: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_close(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn eio_read(_f: *mut IopFile, _ptr: *mut u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn eio_lseek(_f: *mut IopFile, _off: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn eio_file_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_mkdir(_f: *mut IopFile, _path: *const u8, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_dread(_f: *mut IopFile, _buf: *mut IoxDirent) -> i32 {
    -EIO
}
extern "C" fn eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoxStat) -> i32 {
    -EIO
}
extern "C" fn eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _statmask: u32,
) -> i32 {
    -EIO
}
extern "C" fn eio_str_str(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_sync(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO
}
extern "C" fn eio_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}
extern "C" fn eio_umount(_f: *mut IopFile, _fs: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_lseek64(_f: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EIO as i64
}
extern "C" fn eio_readlink(_f: *mut IopFile, _path: *const u8, _buf: *mut u8, _len: u32) -> i32 {
    -EIO
}
extern "C" fn eio_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EIO
}

static mut CDROM_STM_DEV_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: cdrom_stm_init,
    deinit: cdrom_stm_deinit,
    format: eio_format,
    open: eio_open,
    close: eio_close,
    read: eio_read,
    write: eio_write,
    lseek: eio_lseek,
    ioctl: eio_ioctl,
    remove: eio_file_str,
    mkdir: eio_mkdir,
    rmdir: eio_file_str,
    dopen: eio_file_str,
    dclose: eio_close,
    dread: eio_dread,
    getstat: eio_getstat,
    chstat: eio_chstat,
    rename: eio_str_str,
    chdir: eio_file_str,
    sync: eio_sync,
    mount: eio_mount,
    umount: eio_umount,
    lseek64: eio_lseek64,
    devctl: cdrom_stm_devctl,
    symlink: eio_str_str,
    readlink: eio_readlink,
    ioctl2: eio_ioctl2,
};

static mut CDROM_STM_DEVICE: IopDevice = IopDevice {
    name: b"cdrom_stm\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"CD-ROM_STM \0".as_ptr(),
    ops: core::ptr::addr_of!(CDROM_STM_DEV_OPS) as *const IopDeviceOps,
};

// ---- export table ------------------------------------------------------

extern "C" {
    static _exp_cdvdstm: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_cdvdstm))
}

/// Address of the `cdrom_stm` device registration block. Out of line so
/// the `%hi`/`%lo` pair for the `.data` address is emitted once, in this
/// tiny function, instead of being shared by several uses in `iop_main`
/// (srxfixup IRX1 needs one `R_MIPS_LO16` per `R_MIPS_HI16`).
#[inline(never)]
fn dev_ptr() -> *mut IopDevice {
    core::hint::black_box(core::ptr::addr_of_mut!(CDROM_STM_DEVICE))
}

/// `int _start(int ac, char *av[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub unsafe extern "C" fn iop_main(ac: i32, _av: *mut *mut u8) -> i32 {
    let mut last_error: i32 = 0;
    let mut scres_unused: i32 = 0;
    let mut state: i32 = 0;

    if ac < 0 {
        if sceCdSC(-1, &mut last_error) == 0 {
            return MODULE_REMOVABLE_END;
        }
        st().g_cdvdstm_in_deldrv = 1;
        DelDrv(CDROM_STM_DEVICE.name);
        CpuSuspendIntr(&mut state);
        let relres = ReleaseLibraryEntries(exp_ptr());
        CpuResumeIntr(state);
        st().g_cdvdstm_in_deldrv = 0;
        if relres != 0 && relres != KE_LIBRARY_NOTFOUND {
            st().g_cdvdstm_in_deldrv = 0;
            return MODULE_REMOVABLE_END;
        }
        return MODULE_NO_RESIDENT_END;
    }
    if RegisterLibraryEntries(exp_ptr()) != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    let dev = dev_ptr();
    DelDrv((*dev).name);
    if AddDrv(dev as *const c_void) != 0 {
        cdrom_stm_deinit(dev);
        return MODULE_NO_RESIDENT_END;
    }
    st().g_cdvdman_intr_efid = sceCdSC(-11, &mut scres_unused);
    MODULE_RESIDENT_END
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_cdvdstm\n",
    "_exp_cdvdstm:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"cdvdstm\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word cdvdstm_termcall\n",
    ".word _retonly\n",
    ".word cdvdstm_dummyentry\n",
);

/// Empty export slot (`_retonly` in exports.tab).
#[no_mangle]
pub extern "C" fn _retonly() {}
