//! `DVRIPL` IOP module (ps2sdk `iop/dvrp/dvripl` port, v1.1): the
//! `dvr_ipl` iomanX device of the Digital Video Recorder, used to push an
//! IPL/update image to the DVRP task through pvrdrv command/ack
//! exchanges (version query, config, chunked DMA download with checksum,
//! final commit). No export table (upstream has none).
//!
//! Transliteration of `dvripl.c` (AFL 2.0, ps2dev). DVR hardware does
//! not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime, so module_start just registers the driver; the extra
//! `iomanX_open` argument is dropped (the kernel import takes name/mode);
//! `SBUF` is a static in one accessor struct (srxfixup IRX1).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{add_ext_driver, IopDevice, IopDeviceOpsX, IopFile};
use prussia_iop_kernel::imports::{
    iWakeupThread, AddDrv, AllocHardTimer, CreateSema, DeleteSema, DelDrv, FreeHardTimer,
    GetTimerCounter, io_close, io_open, io_read, Kprintf, SetupHardTimer, SignalSema,
    StartHardTimer, StopHardTimer, WaitSema,
};
use prussia_iop_rt::imports::{
    DvrdrvExecCmdAck, DvrdrvExecCmdAckDmaSendComp, DvrdrvUnregisterIntrHandler,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("DVRIPL", 1, 1);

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
/// `ENMFILE`.
const ENMFILE: i32 = 89;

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

/// One static state struct (`SBUF`, `sema_id`, `dvr_ready_flag`).
#[repr(C)]
struct State {
    sbuf: [u8; 32768],
    sema_id: i32,
    dvr_ready_flag: i32,
}

static mut STATE: State = State {
    sbuf: [0; 32768],
    sema_id: 0,
    dvr_ready_flag: 0,
};

#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

/// `dvr_ready`: DVRP interrupt callback.
extern "C" fn dvr_ready(a1: i32, a2: *mut c_void) {
    let _ = a1;
    unsafe {
        Kprintf(b"DVRRDY INTERRUPT\n\0".as_ptr());
        (*st()).dvr_ready_flag = 1;
        iWakeupThread(*(a2 as *const u32) as i32);
    }
}

/// `iplioctl2_update`: download the update image to the DVRP.
unsafe fn iplioctl2_update(_a1: *mut IopFile, _cmd: i32, arg: *mut c_void) -> i32 {
    let mut total_size = 0;
    let mut retval = 0;
    let mut csum = 0u32;
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    cmdack.command = 0x101;
    cmdack.input_word_count = 0;
    let cmdackerr1 = DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void);
    if cmdackerr1 != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EIO;
    }
    cmdack.command = 0x102;
    cmdack.input_word_count = 0;
    let cmdackerr2 = DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void);
    if cmdackerr2 != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EIO;
    }
    cmdack.command = 0x106;
    cmdack.input_word[0] = 1;
    cmdack.input_word[1] = 6;
    cmdack.input_word[2] = 0x1000;
    cmdack.input_word[3] = 0x8968;
    cmdack.input_word[4] = 0x115A;
    cmdack.input_word[5] = 0x6048;
    cmdack.input_word[6] = 0xF;
    cmdack.input_word[7] = 0x5353;
    cmdack.input_word_count = 8;
    let cmdackerr3 = DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void);
    if cmdackerr3 != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 {
        return -EIO;
    }
    let update_fd = io_open(arg as *const u8, 1);
    if update_fd >= 0 {
        let mut chunk_offset: i32 = 0x10000000;
        let hard_timer = AllocHardTimer(1, 32, 1);
        SetupHardTimer(hard_timer, 1, 0, 1);
        StartHardTimer(hard_timer);
        loop {
            let sbuf = (*st()).sbuf.as_mut_ptr();
            let read_size = io_read(update_fd, sbuf as *mut c_void, 0x8000) as i32;
            let chunk_size = read_size;
            if read_size < 0 {
                retval = -EIO;
                break;
            }
            if read_size == 0 {
                break;
            }
            let mut read_buf = sbuf as *mut u32;
            let mut read_buf_offs = 0i32;
            while read_buf_offs < chunk_size / 4 {
                read_buf_offs += 1;
                let read_buf_tmp = *read_buf;
                read_buf = read_buf.add(1);
                csum = csum.wrapping_add(
                    (read_buf_tmp << 24)
                        .wrapping_add((read_buf_tmp & 0xFF00) << 8)
                        .wrapping_add((read_buf_tmp & 0xFF0000) >> 8)
                        .wrapping_add((read_buf_tmp & 0xFF000000) >> 24),
                );
            }
            cmdack.command = 0x103;
            cmdack.input_word[0] = (chunk_offset >> 16) as u16;
            cmdack.input_word[1] = chunk_offset as u16;
            cmdack.input_word_count = 2;
            cmdack.input_buffer = sbuf as *mut c_void;
            cmdack.input_buffer_length = chunk_size as u32;
            if DvrdrvExecCmdAckDmaSendComp(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
                retval = -EIO;
                break;
            }
            chunk_offset = chunk_offset.wrapping_add(chunk_size);
            if cmdack.ack_status_ack != 0 {
                retval = -EIO;
                break;
            }
            total_size += chunk_size;
        }
        if retval == 0 {
            let _system_clock = GetTimerCounter(hard_timer);
            StopHardTimer(hard_timer);
            FreeHardTimer(hard_timer);
            cmdack.command = 0x105;
            cmdack.input_word[0] = 0x1000;
            cmdack.input_word[2] = (total_size >> 16) as u16;
            cmdack.input_word[4] = (csum >> 16) as u16;
            cmdack.input_word[1] = 0;
            cmdack.input_word[3] = total_size as u16;
            cmdack.input_word[5] = csum as u16;
            cmdack.input_word_count = 6;
            let cmdackerr4 = DvrdrvExecCmdAck(&mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void);
            if cmdackerr4 != 0 {
                retval = -EIO;
            } else if cmdack.ack_status_ack != 0 {
                retval = -EIO;
            }
        }
    } else {
        retval = -ENMFILE;
    }
    io_close(update_fd);
    DvrdrvUnregisterIntrHandler(dvr_ready as *mut c_void);
    retval
}

// ---- device ops --------------------------------------------------------

extern "C" fn dvripl_df_init(_dev: *mut IopDevice) -> i32 {
    unsafe {
        let mut v3 = prussia_iop_kernel::sema::IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        let v1 = CreateSema(&mut v3 as *mut _ as *const c_void);
        if v1 < 0 {
            return -1;
        }
        (*st()).sema_id = v1;
    }
    0
}

extern "C" fn dvripl_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema((*st()).sema_id) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn dvripl_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema((*st()).sema_id);
        SignalSema((*st()).sema_id);
    }
    -EINVAL
}

extern "C" fn dvripl_df_devctl(
    a1: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        WaitSema((*st()).sema_id);
        let mut v11 = -EINVAL;
        if cmd == 0x5602 {
            v11 = iplioctl2_update(a1, 0x5602, arg);
        }
        SignalSema((*st()).sema_id);
        v11
    }
}

extern "C" fn dvripl_df_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        WaitSema((*st()).sema_id);
        SignalSema((*st()).sema_id);
    }
    -EINVAL
}

static DVR_FUNC_TBL: IopDeviceOpsX = IopDeviceOpsX {
    init: dvripl_df_init,
    deinit: dvripl_df_exit,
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
    ioctl: dvripl_df_ioctl,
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
    devctl: dvripl_df_devctl,
    symlink: {
        extern "C" fn ensup(_f: *mut IopFile, _o: *const u8, _n: *const u8) -> i32 {
            -EUNSUP
        }
        ensup
    },
    readlink: {
        extern "C" fn ensup(_f: *mut IopFile, _p: *const u8, _b: *mut u8, _l: u32) -> i32 {
            -EUNSUP
        }
        ensup
    },
    ioctl2: dvripl_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

static DVRMAN: DevWrapper = DevWrapper(IopDevice {
    name: b"dvr_ipl\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0,
    desc: b"Digital Video Recorder\0".as_ptr(),
    ops: &DVR_FUNC_TBL as *const IopDeviceOpsX as *const prussia_iop_kernel::ioman::IopDeviceOps,
});

#[inline(never)]
fn dvrman_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRMAN.0) })
}

/// `module_start`.
fn module_start() -> i32 {
    unsafe {
        if !add_ext_driver(dvrman_dev()).is_ok() {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if DelDrv((*dvrman_dev()).name) != 0 {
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
