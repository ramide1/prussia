//! `DVRDV` IOP module (ps2sdk `iop/dvrp/dvrdv` port, v1.0): the `dvr_dv`
//! iomanX device of the Digital Video Recorder, dispatching devctl
//! commands 0x5601-0x5608 to the DVRP task through pvrdrv command/ack
//! exchanges. No export table (upstream has none); `_start` registers the
//! device after the DVR task is up.
//!
//! Transliteration of `dvrdv.c` (AFL 2.0, ps2dev). DVR hardware does not
//! exist in this environment: evidence is build + PCSX2 load (`modres`),
//! not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime, so the `mi->newflags` update after `MODULE_REMOVABLE_END`
//! is not applicable (upstream's code is unreachable there anyway).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{add_ext_driver, IopDevice, IopDeviceOpsX, IopFile};
use prussia_iop_kernel::imports::{AddDrv, CreateSema, DeleteSema, DelDrv, SignalSema, WaitSema, DelayThread};
use prussia_iop_rt::imports::{
    DvrdrvExecCmdAck, DvrdrvExecCmdAckComp, DvrdrvExecCmdAckDmaRecvComp,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END};

irx_id!("DVRDV", 1, 0);

/// `IOP_DT_FS`.
const IOP_DT_FS: u32 = 0x10;
/// `IOP_DT_FSEXT`.
const IOP_DT_FSEXT: u32 = 0x1000_0000;
/// `EUNSUP` (iomanX).
const EUNSUP: i32 = 134;
/// `EINVAL`.
const EINVAL: i32 = 22;
/// `EIO`.
const EIO: i32 = 5;
/// `EADV`.
const EADV: i32 = 68;
/// `MODULE_REMOVABLE_END` (loadcore.h): stay loaded but removable.
const MODULE_REMOVABLE_END: i32 = 2;

/// `drvdrv_exec_cmd_ack` (pvrdrv.h), 432 bytes.
#[repr(C, align(4))]
pub struct DrvdrvExecCmdAck {
    pub command: u16,
    pub input_word: [u16; 64],
    pub input_word_count: u32,
    pub status_4220_ack: u16,
    pub ack_status_ack: u16,
    pub output_word: [u16; 64],
    pub status_4228_ack: u32,
    pub status_4220_comp: u16,
    pub comp_status: u16,
    pub return_result_word: [u16; 64],
    pub status_4228_comp: u32,
    pub timeout: u32,
    pub input_buffer: *mut c_void,
    pub input_buffer_length: u32,
    pub output_buffer: *mut c_void,
    pub ack_status_ack2: i32,
    pub phase: i32,
}

impl DrvdrvExecCmdAck {
    const fn zeroed() -> Self {
        Self {
            command: 0,
            input_word: [0; 64],
            input_word_count: 0,
            status_4220_ack: 0,
            ack_status_ack: 0,
            output_word: [0; 64],
            status_4228_ack: 0,
            status_4220_comp: 0,
            comp_status: 0,
            return_result_word: [0; 64],
            status_4228_comp: 0,
            timeout: 0,
            input_buffer: core::ptr::null_mut(),
            input_buffer_length: 0,
            output_buffer: core::ptr::null_mut(),
            ack_status_ack2: 0,
            phase: 0,
        }
    }
}

static mut SEMA_ID: i32 = 0;

#[inline(never)]
fn sema_id() -> *mut i32 {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(SEMA_ID) })
}

// ---- devctl command handlers ------------------------------------------

type DevctlFn = extern "C" fn(
    f: *mut IopFile,
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32;

struct DevctlCmd {
    cmd: u16,
    func: DevctlFn,
}

struct DevctlTable([DevctlCmd; 6]);

// SAFETY: immutable table of fn pointers.
unsafe impl Sync for DevctlTable {}

static DEVCTL_TBL: DevctlTable = DevctlTable([
    DevctlCmd { cmd: 0x5601, func: dvrioctl2_dv_dubb_start },
    DevctlCmd { cmd: 0x5602, func: dvrioctl2_dv_dubb_stop },
    DevctlCmd { cmd: 0x5603, func: dvrioctl2_dv_dubb_rec_start },
    DevctlCmd { cmd: 0x5604, func: dvrioctl2_dv_dubb_rec_stop },
    DevctlCmd { cmd: 0x5607, func: dvrioctl2_get_dvcam_info },
    DevctlCmd { cmd: 0x5608, func: dvrioctl2_get_dvcam_name },
]);

/// `dvrioctl2_dv_dubb_start`.
extern "C" fn dvrioctl2_dv_dubb_start(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4101;
    cmdack.input_word_count = 0;
    let cmdack_err = unsafe { DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if cmdack_err != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EADV;
    }
    0
}

/// `dvrioctl2_dv_dubb_stop`.
extern "C" fn dvrioctl2_dv_dubb_stop(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4102;
    cmdack.input_word_count = 0;
    let cmdack_err = unsafe { DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if cmdack_err != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EADV;
    }
    0
}

/// `dvrioctl2_dv_dubb_rec_start`.
extern "C" fn dvrioctl2_dv_dubb_rec_start(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4103;
    unsafe {
        let mut v8 = 4;
        let mut v9 = (arg as *mut u8).add(8) as *mut u16;
        let mut v10 = cmdack.input_word.as_mut_ptr().add(4);
        loop {
            *v10 = *v9;
            v9 = v9.add(1);
            v8 += 1;
            v10 = v10.add(1);
            if v8 >= 7 {
                break;
            }
        }
        let a = arg as *mut u16;
        cmdack.input_word[0] = *a.add(1);
        cmdack.input_word[1] = *a;
        cmdack.input_word[2] = *a.add(3);
        cmdack.input_word[3] = *a.add(2);
    }
    cmdack.input_word_count = 7;
    let cmdack_err = unsafe { DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if cmdack_err != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EADV;
    }
    0
}

/// `dvrioctl2_dv_dubb_rec_stop`.
extern "C" fn dvrioctl2_dv_dubb_rec_stop(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4104;
    cmdack.input_word_count = 0;
    cmdack.timeout = 5_000_000;
    let cmdack_err =
        unsafe { DvrdrvExecCmdAckComp(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if cmdack_err != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EADV;
    }
    0
}

/// `dvrioctl2_get_dvcam_info`.
extern "C" fn dvrioctl2_get_dvcam_info(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4107;
    cmdack.input_word_count = 0;
    let cmdack_err = unsafe { DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if cmdack_err != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EADV;
    }
    unsafe {
        let mut v11 = cmdack.output_word.as_ptr();
        let mut cpy_cnt = 0;
        let mut out = buf as *mut u16;
        loop {
            cpy_cnt += 1;
            *out = *v11;
            out = out.add(1);
            v11 = v11.add(1);
            if cpy_cnt >= 4 {
                break;
            }
        }
    }
    0
}

/// `dvrioctl2_get_dvcam_name`.
extern "C" fn dvrioctl2_get_dvcam_name(
    _a1: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x4108;
    cmdack.input_word[0] = 0;
    cmdack.input_word[1] = 0;
    cmdack.input_word[2] = ((buflen & 0xFFFF_0000) >> 16) as u16;
    cmdack.input_word[3] = buflen as u16;
    cmdack.input_word_count = 4;
    cmdack.output_buffer = buf;
    cmdack.timeout = 5_000_000;
    let ret =
        unsafe { DvrdrvExecCmdAckDmaRecvComp(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) };
    if ret != 0 {
        return -EIO;
    }
    if cmdack.comp_status != 0 {
        return -EIO;
    }
    0
}

// ---- device ops --------------------------------------------------------

extern "C" fn dvrdv_df_init(_dev: *mut IopDevice) -> i32 {
    unsafe {
        let mut param = prussia_iop_kernel::sema::IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        let v1 = CreateSema(&mut param as *mut _ as *const c_void);
        if v1 < 0 {
            return -1;
        }
        *sema_id() = v1;
    }
    0
}

extern "C" fn dvrdv_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema(*sema_id()) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn dvrdv_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

extern "C" fn dvrdv_df_devctl(
    a1: *mut IopFile,
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        let mut v10 = 0;
        let mut v11 = 0usize;
        WaitSema(*sema_id());
        let mut v12 = 0usize;
        loop {
            if DEVCTL_TBL.0[v12].cmd as i32 == cmd {
                break;
            }
            v11 += 1;
            v12 = v11;
            if v11 >= DEVCTL_TBL.0.len() {
                break;
            }
        }
        if v11 != DEVCTL_TBL.0.len() {
            v10 = (DEVCTL_TBL.0[v12].func)(a1, name, cmd, arg, arglen, buf, buflen);
        }
        if v11 == DEVCTL_TBL.0.len() {
            v10 = -EINVAL;
        }
        SignalSema(*sema_id());
        v10
    }
}

extern "C" fn dvrdv_df_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

static DVR_FUNC_TBL: IopDeviceOpsX = IopDeviceOpsX {
    init: dvrdv_df_init,
    deinit: dvrdv_df_exit,
    format: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _d: *const u8,
            _n: *const u8,
            _p: *mut c_void,
            _m: i32,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    open: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8, _fl: i32, _m: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    close: {
        extern "C" fn ensup(_f: *mut IopFile) -> i32 {
            -EUNSUP
        }
        ensup
    },
    read: {
        extern "C" fn ensup(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    write: {
        extern "C" fn ensup(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    lseek: {
        extern "C" fn ensup(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    ioctl: dvrdv_df_ioctl,
    remove: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    mkdir: {
        extern "C" fn ensup(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    rmdir: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    dopen: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    dclose: {
        extern "C" fn ensup(_f: *mut IopFile) -> i32 {
            -EUNSUP
        }
        ensup
    },
    dread: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _b: *mut prussia_iop_kernel::ioman::IoxDirent,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    getstat: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _n: *const u8,
            _s: *mut prussia_iop_kernel::ioman::IoxStat,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    chstat: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _n: *const u8,
            _s: *mut prussia_iop_kernel::ioman::IoxStat,
            _m: u32,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    rename: {
        extern "C" fn ensup(_f: *mut IopFile, _o: *const u8, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    chdir: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    sync: {
        extern "C" fn ensup(_f: *mut IopFile, _d: *const u8, _fl: i32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    mount: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _a: *const u8,
            _b: *const u8,
            _c: i32,
            _d: *mut c_void,
            _e: i32,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    umount: {
        extern "C" fn ensup(_f: *mut IopFile, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    lseek64: {
        extern "C" fn ensup(_f: *mut IopFile, _o: i64, _w: i32) -> i64 {
            -EUNSUP as i64
        }
        ensup
    },
    devctl: dvrdv_df_devctl,
    symlink: {
        extern "C" fn ensup(_f: *mut IopFile, _o: *const u8, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    readlink: {
        extern "C" fn ensup(
            _f: *mut IopFile,
            _p: *const u8,
            _b: *mut u8,
            _l: u32,
        ) -> i32 {
            -EUNSUP
        }
        ensup
    },
    ioctl2: dvrdv_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

static DVR: DevWrapper = DevWrapper(IopDevice {
    name: b"dvr_dv\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0,
    desc: b"Digital Video Recorder DVR task\0".as_ptr(),
    ops: &DVR_FUNC_TBL as *const IopDeviceOpsX as *const prussia_iop_kernel::ioman::IopDeviceOps,
});

#[inline(never)]
fn dvr_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVR.0) })
}

/// `module_start`: wait for the DVR task, then register the device.
fn module_start() -> i32 {
    unsafe {
        let mut i = 0;
        while i < 30000 {
            if (core::ptr::read_volatile(0xB000_4230 as *const u32) & 4) != 0 {
                break;
            }
            DelayThread(1000);
            i += 1;
        }
        if i == 30000 {
            return MODULE_NO_RESIDENT_END;
        }
        if !add_ext_driver(dvr_dev()).is_ok() {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_REMOVABLE_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if DelDrv((*dvr_dev()).name) != 0 {
            return MODULE_REMOVABLE_END;
        }
    }
    MODULE_NO_RESIDENT_END
}

/// `int _start(int argc, char *argv[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, _argv: *mut *mut u8) -> i32 {
    if argc >= 0 {
        module_start()
    } else {
        module_stop()
    }
}
