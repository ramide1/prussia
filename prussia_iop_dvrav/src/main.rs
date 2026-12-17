//! `DVRAV` IOP module (ps2sdk `iop/dvrp/dvrav` port, v1.1): the `dvr_av`
//! iomanX device of the Digital Video Recorder. Devctl commands are
//! despatched to the DVRP AV task through pvrdrv command/ack exchanges
//! (tuner offset/scan, audio/video source selection, preset and position
//! info, recording source, and the generic `0x31xx` command families).
//! No export table (upstream has none); `_start` waits for the AV task
//! then registers the device.
//!
//! Transliteration of `dvrav.c` (AFL 2.0, ps2dev). DVR hardware does not
//! exist in this environment: evidence is build + PCSX2 load (`modres`),
//! not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime (`module_start` returns `MODULE_REMOVABLE_END` as
//! upstream does before touching them); the `drvdrv_exec_cmd_ack`
//! exchange block is zero-initialised instead of left uninitialised on
//! the stack; input words copied from the caller are clamped to the 64
//! word command block (upstream overflows into following fields);
//! `DPRINTF` diagnostics are omitted. The 33-entry devctl table keeps
//! upstream's duplicate command numbers and order, so first match wins
//! exactly as upstream.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{add_ext_driver, IopDevice, IopDeviceOpsX, IopFile};
use prussia_iop_kernel::imports::{CreateSema, DeleteSema, DelDrv, DelayThread, SignalSema, WaitSema};
use prussia_iop_rt::imports::{
    DvrdrvExecCmdAck, DvrdrvExecCmdAckComp,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END};

irx_id!("DVRAV", 1, 1);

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

// ---- command table -----------------------------------------------------

/// `SP_COMP`: use `DvrdrvExecCmdAckComp` and also check `comp_status`.
const SP_COMP: u16 = 1;
/// `SP_ECHO_ARG`: copy `arg[0]` to `buf[0]` before the output words.
const SP_ECHO_ARG: u16 = 2;
/// `SP_GENERIC`: `avioctl2_cmd_ack`/`_comp` (`command = cmd | 0x3100`,
/// variable input length, 15 output words).
const SP_GENERIC: u16 = 4;

/// One devctl dispatch entry (`DevctlCmdTbl`).
#[derive(Clone, Copy)]
struct Spec {
    /// devctl command number.
    cmd: u16,
    /// fixed pvrdrv command (`0x31xx`); unused for generic entries.
    sub: u16,
    /// `SP_*` flags.
    flags: u16,
    /// number of `u16` input words taken from `arg`.
    n_in: u16,
    /// number of output words copied to `buf`.
    n_out: u16,
    /// command timeout.
    timeout: u32,
}

const fn spec(cmd: u16, sub: u16, flags: u16, n_in: u16, n_out: u16, timeout: u32) -> Spec {
    Spec { cmd, sub, flags, n_in, n_out, timeout }
}

/// `DevctlCmdTbl[33]`, in upstream order (duplicate command numbers kept:
/// the first match wins, so the `euro` entries after index 20 are
/// unreachable through devctl, exactly as upstream).
static DEVCTL_TBL: [Spec; 33] = [
    spec(0x5616, 0x310E, 0, 1, 0, 0), // avioctl2_select_position
    spec(0x5619, 0x3111, 0, 0, 1, 0), // avioctl2_get_position
    spec(0x5617, 0x310F, 0, 0, 1, 0), // avioctl2_position_up
    spec(0x5618, 0x3110, 0, 0, 1, 0), // avioctl2_position_down
    spec(0x5612, 0x3109, 0, 4, 0, 0), // avioctl2_set_d_audio_sel
    spec(0x560B, 0x3102, 0, 0, 2, 0), // avioctl2_get_tun_offset
    spec(0x560C, 0x3103, 0, 0, 5, 0), // avioctl2_tun_offset_up
    spec(0x560D, 0x3104, 0, 0, 5, 0), // avioctl2_tun_offset_down
    spec(0x560E, 0x3105, SP_COMP, 3, 6, 35_000_000), // avioctl2_tun_scan_ch
    spec(0x560F, 0x3106, 0, 0, 1, 0), // avioctl2_get_bs_gain
    spec(0x5610, 0x3107, 0, 2, 0, 0), // avioctl2_set_preset_info
    spec(0x5611, 0x3108, 0, 0, 1, 0), // avioctl2_change_sound
    spec(0x5613, 0x310A, 0, 1, 0, 0), // avioctl2_set_d_video_sel
    spec(0x5614, 0x310B, 0, 0, 2, 0), // avioctl2_get_av_src
    spec(0x5615, 0x310C, 0, 1, 1, 0), // avioctl2_get_preset_info
    spec(0x561A, 0x3112, 0, 5, 0, 0), // avioctl2_set_position_info
    spec(0x561B, 0x3113, SP_ECHO_ARG, 1, 4, 0), // avioctl2_get_position_info
    spec(0x561C, 0x3114, 0, 1, 0, 0), // avioctl2_tun_scan_mode
    spec(0x561D, 0x3115, 0, 1, 0, 0), // avioctl2_f_select_position
    spec(0x561E, 0x3116, SP_COMP, 1, 0, 10_000_000), // avioctl2_select_rec_src
    spec(0x561F, 0x3117, 0, 0, 1, 0), // avioctl2_get_rec_src
    spec(0x5618, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_tun_scan_mode_euro
    spec(0x5619, 0, SP_GENERIC | SP_COMP, 0, 0, 0x8000), // avioctl2_tun_scan_ch_euro
    spec(0x561A, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_get_curfreq_info
    spec(0x561B, 0, SP_GENERIC | SP_COMP, 0, 0, 0x8000), // avioctl2_get_teletext_ver_no
    spec(0x561C, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_set_tv_guide_page
    spec(0x561D, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_get_tv_guide_page
    spec(0x561E, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_change_mode_tv_to_dvd
    spec(0x561F, 0, SP_GENERIC | SP_COMP, 0, 0, 0x6B6C0), // avioctl2_get_vps_data
    spec(0x5620, 0, SP_GENERIC | SP_COMP, 0, 0, 0x2DC6C0), // avioctl2_get_pdc_data
    spec(0x5621, 0, SP_GENERIC | SP_COMP, 0, 0, 0x2DC6C0), // avioctl2_get_format1_data
    spec(0x5622, 0, SP_GENERIC | SP_COMP, 0, 0, 0x2DC6C0), // avioctl2_get_header_time_data
    spec(0x5623, 0, SP_GENERIC, 0, 0, 0x8000), // avioctl2_set_acs_position_euro
];

// ---- state -------------------------------------------------------------

static mut SEMA_ID: i32 = 0;

#[inline(never)]
fn sema_id() -> *mut i32 {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(SEMA_ID) })
}

// ---- command exchange --------------------------------------------------

/// Run one devctl command against the DVRP AV task.
unsafe fn run(s: &Spec, cmd: i32, arg: *mut c_void, arglen: u32, buf: *mut c_void) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let argw = arg as *const u16;
    let bufw = buf as *mut u16;
    let generic = (s.flags & SP_GENERIC) != 0;
    let comp = (s.flags & SP_COMP) != 0;
    if generic {
        cmdack.command = (cmd as u8 as u16) | 0x3100;
        let n_in = ((arglen >> 1) as usize).min(64);
        for i in 0..n_in {
            cmdack.input_word[i] = *argw.add(i);
        }
        cmdack.input_word_count = n_in as u32;
        cmdack.timeout = s.timeout;
    } else {
        cmdack.command = s.sub;
        let n_in = (s.n_in as usize).min(64);
        for i in 0..n_in {
            cmdack.input_word[i] = *argw.add(i);
        }
        cmdack.input_word_count = n_in as u32;
        cmdack.timeout = s.timeout;
    }
    let p = &mut cmdack as *mut DrvdrvExecCmdAck as *mut c_void;
    let r = if comp { DvrdrvExecCmdAckComp(p) } else { DvrdrvExecCmdAck(p) };
    if r != 0 {
        return -EIO;
    }
    if cmdack.ack_status_ack != 0 || (comp && cmdack.comp_status != 0) {
        return -EADV;
    }
    let src: &[u16; 64] = if comp { &cmdack.return_result_word } else { &cmdack.output_word };
    if generic {
        for i in 0..15 {
            *bufw.add(i) = src[i];
        }
    } else {
        let mut o = 0;
        if (s.flags & SP_ECHO_ARG) != 0 {
            *bufw = *argw;
            o = 1;
        }
        for i in 0..s.n_out as usize {
            *bufw.add(o + i) = src[i];
        }
    }
    0
}

// ---- device ops --------------------------------------------------------

extern "C" fn dvrav_df_init(_dev: *mut IopDevice) -> i32 {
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

extern "C" fn dvrav_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema(*sema_id()) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn dvrav_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

extern "C" fn dvrav_df_devctl(
    _f: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let mut ret = 0;
        WaitSema(*sema_id());
        let mut found = false;
        for s in DEVCTL_TBL.iter() {
            if s.cmd as i32 == cmd {
                ret = run(s, cmd, arg, arglen, buf);
                found = true;
                break;
            }
        }
        if !found {
            ret = -EINVAL;
        }
        SignalSema(*sema_id());
        ret
    }
}

extern "C" fn dvrav_df_ioctl2(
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
    init: dvrav_df_init,
    deinit: dvrav_df_exit,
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
    ioctl: dvrav_df_ioctl,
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
    devctl: dvrav_df_devctl,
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
    ioctl2: dvrav_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

static DVRAV: DevWrapper = DevWrapper(IopDevice {
    name: b"dvr_av\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0,
    desc: b"Digital Video Recorder AV task\0".as_ptr(),
    ops: &DVR_FUNC_TBL as *const IopDeviceOpsX as *const prussia_iop_kernel::ioman::IopDeviceOps,
});

#[inline(never)]
fn dvrav_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRAV.0) })
}

/// `module_start`: wait for the AV task, then register the device.
fn module_start() -> i32 {
    unsafe {
        let mut i = 0;
        while i < 30000 {
            if (core::ptr::read_volatile(0xB000_4230 as *const u32) & 8) != 0 {
                break;
            }
            DelayThread(1000);
            i += 1;
        }
        if i == 30000 {
            return MODULE_NO_RESIDENT_END;
        }
        if !add_ext_driver(dvrav_dev()).is_ok() {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_REMOVABLE_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if DelDrv((*dvrav_dev()).name) != 0 {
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
