//! `DVR` IOP module (ps2sdk `iop/dvrp/dvr` port, v1.1): the `dvr`
//! iomanX device of the Digital Video Recorder. Devctl commands
//! 0x5632-0x5663 are despatched to the DVRP DVR task through pvrdrv
//! command/ack exchanges (recording start/pause/stop, recording info and
//! times, IFO entries, resource files, EPG/timer events, HDD tests,
//! updates, encoder tests, menus, re-encoding, teletext/event buffers,
//! picture capture). No export table (upstream has none).
//!
//! Transliteration of `dvr.c` (AFL 2.0, ps2dev). DVR hardware does not
//! exist in this environment: evidence is build + PCSX2 load (`modres`),
//! not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime (the `mi->newflags` update after `MODULE_REMOVABLE_END`
//! is unreachable upstream anyway); the command block is
//! zero-initialised instead of left uninitialised on the stack;
//! `TEVENT_BUF`/`TELTEXT_BUF`/`dvrpAuth_tbl` are word-aligned and the
//! event pointer is kept as an offset; `memcpy` is `copy_nonoverlapping`
//! (`dvrpAuth_tbl` is an all-zero table upstream, "excluded" code);
//! `DPRINTF` diagnostics are omitted.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOpsX, IopFile};
use prussia_iop_kernel::imports::{CreateSema, DeleteSema, DelayThread, SignalSema, WaitSema};
use prussia_iop_rt::imports::{
    iomanX_AddDrv, iomanX_DelDrv, DvrdrvExecCmdAck, DvrdrvExecCmdAckComp,
    DvrdrvExecCmdAckDmaRecvComp, DvrdrvExecCmdAckDmaSendComp,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END};

irx_id!("DVR", 1, 1);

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
/// `EFAULT`.
const EFAULT: i32 = 14;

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

// ---- state -------------------------------------------------------------

static mut SEMA_ID: i32 = 0;
static mut TEVENT_BUF: [u32; 1536] = [0; 1536];
static mut TEVENT_P: usize = 0;
static mut TEVENT_DATA_SZ: i32 = 0;
static mut TELTEXT_BUF: [u32; 0x600] = [0; 0x600];
static mut TELTEXT_ACTLEN: u32 = 0;
static mut TELTEXT_BUFOFFSET: u32 = 0;
static mut DVRP_AUTH_TBL: [u8; 256] = [0; 256];

#[inline(never)]
fn sema_id() -> *mut i32 {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(SEMA_ID) })
}

#[inline(never)]
unsafe fn tevent_buf() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(TEVENT_BUF)) as *mut u8
}

#[inline(never)]
unsafe fn tevent_p() -> *mut usize {
    core::hint::black_box(core::ptr::addr_of_mut!(TEVENT_P))
}

#[inline(never)]
unsafe fn tevent_data_sz() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(TEVENT_DATA_SZ))
}

#[inline(never)]
unsafe fn teltext_buf() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(TELTEXT_BUF)) as *mut u8
}

#[inline(never)]
unsafe fn teltext_actlen() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(TELTEXT_ACTLEN))
}

#[inline(never)]
unsafe fn teltext_bufoffset() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(TELTEXT_BUFOFFSET))
}

#[inline(never)]
unsafe fn auth_tbl() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(DVRP_AUTH_TBL)) as *mut u8
}

// ---- exchange helpers --------------------------------------------------

/// Run one pvrdrv command; `check_comp` also rejects `comp_status`
/// (with `-EADV`, like the `err` pattern of this module).
#[inline(never)]
unsafe fn xchg(ca: &mut DrvdrvExecCmdAck, comp: bool, check_comp: bool) -> Result<(), i32> {
    let p = ca as *mut DrvdrvExecCmdAck as *mut c_void;
    let r = if comp {
        DvrdrvExecCmdAckComp(p)
    } else {
        DvrdrvExecCmdAck(p)
    };
    if r != 0 {
        return Err(-EIO);
    }
    if ca.ack_status_ack != 0 || (check_comp && ca.comp_status != 0) {
        return Err(-EADV);
    }
    Ok(())
}

/// Short handler: fixed command, optional timeout, pre/post blocks.
macro_rules! handler {
    ($name:ident, $cmd:expr, $comp:expr, $check:expr, $to:expr, |$ca:ident, $arg:ident, $buf:ident| $pre:block, $post:block) => {
        extern "C" fn $name(
            _f: *mut IopFile,
            _name: *const u8,
            _cmd: i32,
            $arg: *mut c_void,
            _al: u32,
            $buf: *mut c_void,
            _bl: u32,
        ) -> i32 {
            let mut $ca = DrvdrvExecCmdAck::zeroed();
            $ca.command = $cmd;
            if $to != 0 {
                $ca.timeout = $to;
            }
            unsafe {
                $pre
                if let Err(e) = xchg(&mut $ca, $comp, $check) {
                    return e;
                }
                $post
            }
            0
        }
    };
}

handler!(dvrioctl2_rec_start, 0x2101, true, true, 5_000_000, |ca, arg, buf| {
    let a = arg as *const u16;
    ca.input_word[0] = *a.add(1);
    ca.input_word[1] = *a;
    ca.input_word[2] = *a.add(3);
    ca.input_word[3] = *a.add(2);
    ca.input_word[4] = *a.add(4);
    ca.input_word[5] = *a.add(5);
    ca.input_word[6] = *a.add(6);
    ca.input_word_count = 7;
}, {});
handler!(dvrioctl2_rec_pause, 0x2102, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_rec_stop, 0x2103, true, true, 5_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_set_rec_end_time, 0x2104, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = (*(arg as *const u32) >> 16) as u16;
    ca.input_word[1] = *(arg as *const u16);
    ca.input_word_count = 2;
}, {});
handler!(dvrioctl2_get_rec_time, 0x2106, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u8;
    *(b as *mut u16) = 0;
    *((b as *mut u32).add(1)) = ((ca.output_word[0] as u32) << 16) + ca.output_word[1] as u32;
});
handler!(dvrioctl2_get_ifo_time_entry, 0x2107, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u16;
    *b = 0;
    *b.add(1) = ca.output_word[0];
    *b.add(2) = ca.output_word[1];
    *b.add(3) = ca.output_word[2];
    *(b as *mut u32).add(2) = ((ca.output_word[3] as u32) << 16) + ca.output_word[4] as u32;
});
handler!(dvrioctl2_get_ifo_vobu_entry, 0x2108, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u16;
    *b = 0;
    *b.add(1) = ca.output_word[0];
    *b.add(2) = ca.output_word[1];
    *b.add(3) = ca.output_word[2];
});
handler!(dvrioctl2_read_resfile, 0x2109, false, false, 0, |ca, arg, buf| {}, {});
handler!(dvrioctl2_clear_resfile_flag, 0x210A, false, false, 0, |ca, arg, buf| {}, {});
handler!(dvrioctl2_rec_prohibit, 0x210E, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_epg_test, 0x210F, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_epg_cancel, 0x2111, false, false, 0, |ca, arg, buf| {
    ca.input_word_count = 0;
    ca.input_word[0] = *(arg as *const u16);
}, {});
handler!(dvrioctl2_start_hdd_test, 0x2112, true, true, 0, |ca, arg, buf| {
    let a = arg as *const u16;
    ca.input_word[0] = *a;
    ca.input_word[1] = *a.add(3);
    ca.input_word[2] = *a.add(2);
    ca.input_word[3] = *a.add(5);
    ca.input_word[4] = *a.add(4);
    ca.input_word[5] = *a.add(6);
    ca.input_word[6] = *a.add(7);
    ca.input_word[7] = *a.add(8);
    ca.input_word_count = 8;
    ca.timeout = 1_000_000u32.wrapping_mul((*a.add(8) as u32).wrapping_add(30));
}, {});
handler!(dvrioctl2_stop_hdd_test, 0x2113, true, true, 30_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_enc_dec_test, 0x2118, true, true, 10_000_000, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_pre_update_b, 0x2116, true, true, 10_000_000, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});

/// `dvrioctl2_get_rec_info`.
extern "C" fn dvrioctl2_get_rec_info(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    if buflen < 0x15 {
        return -EINVAL;
    }
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2105;
        ca.input_word_count = 0;
        if let Err(e) = xchg(&mut ca, false, false) {
            return e;
        }
        let b = buf as *mut u8;
        *(b as *mut u16) = 0;
        let mut v10 = 0usize;
        let mut v9 = 0usize;
        loop {
            v9 += 1;
            let v11 = *ca.output_word.as_ptr().add(v9);
            *b.add(v10 + 3) = ((v11 & 0xFF00) >> 8) as u8;
            *b.add(v10 + 2) = (v11 & 0x00FF) as u8;
            v10 = 2 * v9;
            if v9 >= 10 {
                break;
            }
        }
        *b.add(22) = 0;
    }
    0
}

/// `dvrioctl2_send_timer_event`.
extern "C" fn dvrioctl2_send_timer_event(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2110;
        ca.input_word_count = 0;
        ca.input_buffer = arg;
        ca.timeout = 10_000_000;
        ca.input_buffer_length = arglen;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        if DvrdrvExecCmdAckDmaSendComp(p) != 0 {
            return -EIO;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
    }
    0
}

/// `dvrioctl2_get_status_register`.
extern "C" fn dvrioctl2_get_status_register(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let b = buf as *mut u16;
        *b = core::ptr::read_volatile(0xB000_4230 as *const u32) as u16;
        *b.add(1) = core::ptr::read_volatile(0xB000_4234 as *const u32) as u16;
        *b.add(2) = core::ptr::read_volatile(0xB000_4238 as *const u32) as u16;
        *b.add(3) = core::ptr::read_volatile(0xB000_423C as *const u32) as u16;
    }
    0
}

/// `dvrioctl2_tevent_buf_clr`.
extern "C" fn dvrioctl2_tevent_buf_clr(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let b = tevent_buf();
        for i in 0..6144 {
            *b.add(i) = 0;
        }
        *tevent_p() = 0;
        *tevent_data_sz() = 0;
    }
    0
}

/// `dvrioctl2_tevent_buf_send`.
extern "C" fn dvrioctl2_tevent_buf_send(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let sz = *tevent_data_sz();
        if ((sz as u32).wrapping_add(arglen) as i32) < 0x1801 {
            let base = tevent_buf();
            let mut p = *tevent_p();
            let a = arg as *const u8;
            let mut i = 0i32;
            while i < arglen as i32 {
                *base.add(p) = *a.add(i as usize);
                p += 1;
                i += 1;
            }
            *tevent_p() = p;
            *tevent_data_sz() = sz.wrapping_add(arglen as i32);
        }
    }
    0
}

/// `dvrioctl2_tevent_buf_trans_dvrp`.
extern "C" fn dvrioctl2_tevent_buf_trans_dvrp(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2110;
        ca.input_word_count = 0;
        ca.input_buffer = tevent_buf() as *mut c_void;
        ca.timeout = 10_000_000;
        ca.input_buffer_length = *tevent_data_sz() as u32;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        if DvrdrvExecCmdAckDmaSendComp(p) != 0 {
            return -EIO;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
    }
    0
}

/// `dvrioctl2_get_hdd_test_stat`.
extern "C" fn dvrioctl2_get_hdd_test_stat(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2114;
        ca.input_word_count = 0;
        if let Err(e) = xchg(&mut ca, false, false) {
            return e;
        }
        let b = buf as *mut u16;
        *b = ca.output_word[0];
        *(b as *mut u32).add(1) =
            ((ca.output_word[1] as u32) << 16) + ca.output_word[2] as u32;
        *(b as *mut u32).add(2) =
            ((ca.output_word[3] as u32) << 16) + ca.output_word[4] as u32;
        *b.add(6) = ca.output_word[5];
        *b.add(7) = ca.output_word[6];
        *b.add(8) = ca.output_word[7];
    }
    0
}

/// `dvrpAuthEnc`.
unsafe fn dvrp_auth_enc(in_word: u16) -> u16 {
    let t = auth_tbl();
    *t.add((in_word & 0xFF) as usize) as u16 | ((*t.add((in_word >> 8) as usize) as u16) << 8)
}

/// `dvrioctl2_pre_update_a`.
extern "C" fn dvrioctl2_pre_update_a(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        if arglen >= 256 {
            core::ptr::copy_nonoverlapping(arg as *const u8, auth_tbl(), 256);
        }
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2115;
        ca.input_word_count = 0;
        if let Err(e) = xchg(&mut ca, false, false) {
            return e;
        }
        *(buf as *mut u16) = dvrp_auth_enc(ca.output_word[0]);
    }
    0
}

/// `dvrioctl2_get_rec_vro_pckn`.
extern "C" fn dvrioctl2_get_rec_vro_pckn(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2117;
        ca.input_word_count = 0;
        if DvrdrvExecCmdAck(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0xFFFE && ca.ack_status_ack == 0 {
            *(buf as *mut u32) =
                ((ca.output_word[0] as u32) << 16) + ca.output_word[1] as u32;
            return 0;
        }
        -EADV
    }
}

/// `dvrioctl2_finish_auto_process`.
extern "C" fn dvrioctl2_finish_auto_process(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x211C;
        ca.input_word_count = 1;
        ca.timeout = 5_000_000;
        ca.input_word[0] = *(arg as *const u16);
        if DvrdrvExecCmdAck(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0xFFFE && ca.ack_status_ack == 0 {
            *(buf as *mut u32) =
                ((ca.output_word[0] as u32) << 16) + ca.output_word[1] as u32;
            return 0;
        }
        -EADV
    }
}

/// `dvrioctl2_make_menu`.
extern "C" fn dvrioctl2_make_menu(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let a = arg as *const u16;
        let a8 = arg as *const u8;
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x2119;
        ca.input_word[0] = *a.add(1);
        ca.input_word[1] = *a;
        ca.input_word[2] = *a.add(3);
        ca.input_word[3] = *a.add(2);
        ca.input_word[4] = *a.add(4);
        ca.input_word[5] = 0;
        let mut v7 = 6;
        let mut v8 = 1usize;
        let mut v9 = 0usize;
        let mut v11 = ca.input_word.as_mut_ptr().add(5);
        loop {
            let v12 = a8.add(v8);
            v8 += 2;
            let v13 = a8.add(v9);
            v9 += 2;
            v7 += 1;
            let lo = *v13.add(10) as i8 as i32;
            let hi = ((*v12.add(10) as u8) as i32) << 8;
            *v11.add(1) = (lo + hi) as u16;
            v11 = v11.add(1);
            if v7 >= 16 {
                break;
            }
        }
        ca.input_word_count = 16;
        ca.timeout = 30_000_000;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        let cmdackerr = DvrdrvExecCmdAckComp(p);
        *(buf as *mut u16) = ca.comp_status;
        if cmdackerr != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EADV;
        }
        let b = buf as *mut u8;
        let mut v16 = 1;
        let mut v17 = 1usize;
        let mut input_word = ca.return_result_word.as_ptr();
        let mut v19 = 0usize;
        loop {
            let v20 = b.add(v17);
            let v21 = b.add(v19);
            v17 += 2;
            v19 += 2;
            v16 += 1;
            *v21.add(2) = (*input_word & 0x00FF) as u8;
            *v20.add(2) = ((*input_word & 0xFF00) >> 8) as u8;
            input_word = input_word.add(1);
            if v16 >= 11 {
                break;
            }
        }
        *b.add(22) = 0;
    }
    0
}

/// `dvrioctl2_re_enc_start`.
extern "C" fn dvrioctl2_re_enc_start(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let a = arg as *const u16;
        let a8 = arg as *const u8;
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x211A;
        ca.input_word[0] = *a.add(1);
        ca.input_word[1] = *a;
        ca.input_word[2] = *a.add(3);
        ca.input_word[3] = *a.add(2);
        ca.input_word[4] = *a.add(4);
        ca.input_word[5] = *a.add(5);
        ca.input_word[6] = *a.add(6);
        let mut v7 = 7;
        let mut v8 = 1usize;
        let mut v9 = 0usize;
        let mut v10 = ca.input_word.as_mut_ptr().add(6);
        loop {
            let v11 = a8.add(v8);
            let v12 = a8.add(v9);
            let lo = *v12.add(14) as i8 as i32;
            let hi = ((*v11.add(14) as u8) as i32) << 8;
            *v10.add(1) = (lo + hi) as u16;
            v8 += 2;
            v9 += 2;
            v7 += 1;
            v10 = v10.add(1);
            if v7 >= 17 {
                break;
            }
        }
        ca.input_word[17] = 0;
        let mut v13 = 18;
        let mut v14 = 1usize;
        let mut v15 = 0usize;
        let mut v16 = ca.input_word.as_mut_ptr().add(17);
        loop {
            let v17 = a8.add(v14);
            let v18 = a8.add(v15);
            let lo = *v18.add(35) as i8 as i32;
            let hi = ((*v17.add(35) as u8) as i32) << 8;
            *v16.add(1) = (lo + hi) as u16;
            v14 += 2;
            v15 += 2;
            v13 += 1;
            v16 = v16.add(1);
            if v13 >= 28 {
                break;
            }
        }
        ca.input_word[26] = 0;
        ca.input_word[27] = 0;
        ca.input_word[28] = *a.add(28);
        ca.input_word[29] = *a.add(29);
        ca.input_word[30] = *a.add(30);
        ca.input_word[31] = *a.add(31);
        ca.input_word[32] = 0;
        ca.input_word_count = 33;
        ca.timeout = 30_000_000;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        let cmdackerr = DvrdrvExecCmdAckComp(p);
        *(buf as *mut u16) = ca.comp_status;
        if cmdackerr != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EADV;
        }
        let b = buf as *mut u8;
        let mut v24 = 2;
        let mut v25 = 1usize;
        let mut v26 = ca.return_result_word.as_ptr().add(2);
        let mut v27 = 0usize;
        loop {
            let v28 = b.add(v25);
            let v29 = b.add(v27);
            *v29.add(2) = (*v26 & 0x00FF) as u8;
            *v28.add(2) = ((*v26 & 0xFF00) >> 8) as u8;
            v25 += 2;
            v27 += 2;
            v24 += 1;
            v26 = v26.add(1);
            if v24 >= 12 {
                break;
            }
        }
        *b.add(22) = 0;
    }
    0
}

/// `dvrioctl2_rec_pictclip`.
extern "C" fn dvrioctl2_rec_pictclip(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    arg: *mut c_void,
    _al: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let a = arg as *const u16;
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x211D;
        ca.input_word[0] = *a.add(1);
        ca.input_word[1] = *a;
        ca.input_word[2] = *a.add(3);
        ca.input_word[3] = *a.add(2);
        ca.input_word[4] = *a.add(4);
        ca.input_word[5] = *a.add(5);
        ca.input_word[6] = *a.add(6);
        ca.input_word_count = 7;
        ca.timeout = 30_000_000;
        if let Err(e) = xchg(&mut ca, true, true) {
            return e;
        }
    }
    0
}

/// `dvr_recv_dma`.
unsafe fn dvr_recv_dma(buf: *mut u8, buflen: i32) -> i32 {
    if (buf as u32 & 3) != 0 {
        return -EFAULT;
    }
    let mut ca = DrvdrvExecCmdAck::zeroed();
    let mut buf_tmp = buf;
    let mut buflen_tmp = buflen;
    let mut err;
    loop {
        if buflen_tmp <= 0 {
            break;
        }
        ca.command = 0x211B;
        ca.input_word[0] = 0;
        ca.input_word[1] = 0;
        ca.input_word[2] = 0;
        ca.input_word[3] = 6144;
        ca.input_word_count = 4;
        ca.output_buffer = buf_tmp as *mut c_void;
        ca.timeout = 0x10000;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        if DvrdrvExecCmdAckDmaRecvComp(p) != 0 {
            err = -EIO;
            return err;
        }
        if ca.comp_status != 0 {
            err = -EIO;
            return err;
        }
        let ack2 = ca.ack_status_ack2;
        if ack2 <= 0 {
            break;
        }
        buflen_tmp -= ack2;
        if ack2 < 0x1801 {
            break;
        }
        buf_tmp = buf_tmp.add(ack2 as usize);
    }
    err = ca.ack_status_ack2;
    err
}

/// `dvrioctl2_tevent_buf_recv_first`.
extern "C" fn dvrioctl2_tevent_buf_recv_first(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        *teltext_bufoffset() = 0;
        *teltext_actlen() = 0;
        *teltext_actlen() = dvr_recv_dma(teltext_buf(), 0x1800) as u32;
        let actlen = *teltext_actlen();
        if (actlen & 0x8000_0000) != 0 {
            return 0;
        }
        if buflen != 1024 {
            return 0;
        }
        let off = *teltext_bufoffset();
        core::ptr::copy_nonoverlapping(teltext_buf().add(off as usize), buf as *mut u8, 1024);
        *teltext_bufoffset() = off + 1024;
        if actlen <= 0x400 {
            return 0;
        }
        0xFFE5
    }
}

/// `dvrioctl2_tevent_buf_recv_next`.
extern "C" fn dvrioctl2_tevent_buf_recv_next(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        if buflen == 1024 {
            let off = *teltext_bufoffset();
            if off + 1024 < 0x1800 {
                core::ptr::copy_nonoverlapping(
                    teltext_buf().add(off as usize),
                    buf as *mut u8,
                    1024,
                );
                *teltext_bufoffset() = off + 1024;
                if (off + 1024) < *teltext_actlen() {
                    return 65509;
                }
            }
        }
    }
    0
}

// ---- device ops --------------------------------------------------------

extern "C" fn dvr_df_init(_dev: *mut IopDevice) -> i32 {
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

extern "C" fn dvr_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema(*sema_id()) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn dvr_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

extern "C" fn dvr_df_devctl(
    f: *mut IopFile,
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        let ret = match cmd {
            0x5663 => dvrioctl2_get_status_register(f, name, cmd, arg, arglen, buf, buflen),
            0x5638 => dvrioctl2_get_ifo_time_entry(f, name, cmd, arg, arglen, buf, buflen),
            0x5639 => dvrioctl2_get_ifo_vobu_entry(f, name, cmd, arg, arglen, buf, buflen),
            0x5632 => dvrioctl2_rec_start(f, name, cmd, arg, arglen, buf, buflen),
            0x5633 => dvrioctl2_rec_pause(f, name, cmd, arg, arglen, buf, buflen),
            0x5634 => dvrioctl2_rec_stop(f, name, cmd, arg, arglen, buf, buflen),
            0x5635 => dvrioctl2_set_rec_end_time(f, name, cmd, arg, arglen, buf, buflen),
            0x5636 => dvrioctl2_get_rec_info(f, name, cmd, arg, arglen, buf, buflen),
            0x5637 => dvrioctl2_get_rec_time(f, name, cmd, arg, arglen, buf, buflen),
            0x563A => dvrioctl2_read_resfile(f, name, cmd, arg, arglen, buf, buflen),
            0x563B => dvrioctl2_clear_resfile_flag(f, name, cmd, arg, arglen, buf, buflen),
            0x563F => dvrioctl2_rec_prohibit(f, name, cmd, arg, arglen, buf, buflen),
            0x5640 => dvrioctl2_epg_test(f, name, cmd, arg, arglen, buf, buflen),
            0x5641 => dvrioctl2_send_timer_event(f, name, cmd, arg, arglen, buf, buflen),
            0x5642 => dvrioctl2_epg_cancel(f, name, cmd, arg, arglen, buf, buflen),
            0x565A => dvrioctl2_tevent_buf_clr(f, name, cmd, arg, arglen, buf, buflen),
            0x565B => dvrioctl2_tevent_buf_send(f, name, cmd, arg, arglen, buf, buflen),
            0x565C => dvrioctl2_tevent_buf_trans_dvrp(f, name, cmd, arg, arglen, buf, buflen),
            0x5643 => dvrioctl2_start_hdd_test(f, name, cmd, arg, arglen, buf, buflen),
            0x5644 => dvrioctl2_stop_hdd_test(f, name, cmd, arg, arglen, buf, buflen),
            0x5645 => dvrioctl2_get_hdd_test_stat(f, name, cmd, arg, arglen, buf, buflen),
            0x5646 => dvrioctl2_pre_update_a(f, name, cmd, arg, arglen, buf, buflen),
            0x5647 => dvrioctl2_pre_update_b(f, name, cmd, arg, arglen, buf, buflen),
            0x5648 => dvrioctl2_get_rec_vro_pckn(f, name, cmd, arg, arglen, buf, buflen),
            0x5649 => dvrioctl2_enc_dec_test(f, name, cmd, arg, arglen, buf, buflen),
            0x565D => dvrioctl2_tevent_buf_recv_first(f, name, cmd, arg, arglen, buf, buflen),
            0x565E => dvrioctl2_tevent_buf_recv_next(f, name, cmd, arg, arglen, buf, buflen),
            0x5651 => dvrioctl2_finish_auto_process(f, name, cmd, arg, arglen, buf, buflen),
            0x564A => dvrioctl2_make_menu(f, name, cmd, arg, arglen, buf, buflen),
            0x564B => dvrioctl2_re_enc_start(f, name, cmd, arg, arglen, buf, buflen),
            0x5650 => dvrioctl2_rec_pictclip(f, name, cmd, arg, arglen, buf, buflen),
            _ => -EINVAL,
        };
        SignalSema(*sema_id());
        ret
    }
}

extern "C" fn dvr_df_ioctl2(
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
    init: dvr_df_init,
    deinit: dvr_df_exit,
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
    ioctl: dvr_df_ioctl,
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
    devctl: dvr_df_devctl,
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
    ioctl2: dvr_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

static DVR: DevWrapper = DevWrapper(IopDevice {
    name: b"dvr\0".as_ptr(),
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
            if (core::ptr::read_volatile(0xB000_4230 as *const u32) & 0x10) != 0 {
                break;
            }
            DelayThread(1000);
            i += 1;
        }
        if i == 30000 {
            return MODULE_NO_RESIDENT_END;
        }
        if iomanX_AddDrv(dvr_dev() as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_REMOVABLE_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if iomanX_DelDrv((*dvr_dev()).name) != 0 {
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
