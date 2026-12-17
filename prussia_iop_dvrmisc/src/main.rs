//! `DVRMISC` IOP module (ps2sdk `iop/dvrp/dvrmisc` port, v1.1): the
//! `dvr_misc` iomanX device of the Digital Video Recorder. Devctl
//! commands 0x5664-0x5692 are despatched to the DVRP MISC task through
//! pvrdrv command/ack exchanges (version, LEDs, SIRCs, clock/timezone,
//! preset info, self tests, partition free space, buzzer, VBI error
//! rate, firmware update, flash status, device keys, DV node id,
//! diagnostics and CFW helpers). No export table (upstream has none).
//!
//! Transliteration of `dvrmisc.c` (AFL 2.0, ps2dev). DVR hardware does
//! not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime (the `mi->newflags` update after `MODULE_REMOVABLE_END`
//! is unreachable upstream anyway); the command block is
//! zero-initialised instead of left uninitialised on the stack;
//! `SBUF` is word-aligned; `memcmp` is a local helper instead of a
//! sysclib import; `DPRINTF` diagnostics are omitted.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOpsX, IopFile};
use prussia_iop_kernel::imports::{CreateSema, DeleteSema, DelayThread, SignalSema, WaitSema};
use prussia_iop_rt::imports::{
    iomanX_AddDrv, iomanX_close, iomanX_DelDrv, iomanX_devctl, iomanX_lseek, iomanX_open,
    iomanX_read, DvrdrvExecCmdAck, DvrdrvExecCmdAckComp, DvrdrvExecCmdAckDmaSendComp,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END};

irx_id!("DVRMISC", 1, 1);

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
/// `EPERM`.
const EPERM: i32 = 1;
/// `ENOENT`.
const ENOENT: i32 = 2;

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
/// `char SBUF[16384]` upstream; word-aligned here.
static mut SBUF: [u32; 4096] = [0; 4096];
/// `int test_count`.
static mut TEST_COUNT: i32 = 0;

#[inline(never)]
fn sema_id() -> *mut i32 {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(SEMA_ID) })
}

#[inline(never)]
unsafe fn sbufb() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(SBUF)) as *mut u8
}

#[inline(never)]
unsafe fn test_count_next() -> i32 {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(TEST_COUNT));
    let v = *p;
    *p = v + 1;
    v
}

#[inline(never)]
unsafe fn c_memcmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let x = *a.add(i);
        let y = *b.add(i);
        if x != y {
            return x as i32 - y as i32;
        }
        i += 1;
    }
    0
}

// ---- exchange helpers --------------------------------------------------

/// Run one pvrdrv command; `check_comp` also rejects `comp_status`.
#[inline(never)]
unsafe fn xchg(
    ca: &mut DrvdrvExecCmdAck,
    comp: bool,
    check_comp: bool,
) -> Result<(), i32> {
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
            _a: *mut IopFile,
            _c: i32,
            $arg: *mut c_void,
            _al: u32,
            $buf: *mut c_void,
            _bl: u32,
        ) -> i32 {
            let mut $ca = DrvdrvExecCmdAck::zeroed();
            $ca.command = $cmd;
            $ca.input_word_count = 0;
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

handler!(dvrioctl2_nop, 0x5101, false, false, 0, |ca, arg, buf| {}, {});
handler!(dvrioctl2_version, 0x5102, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u16;
    *b = ca.output_word[0];
    *b.add(1) = ca.output_word[1];
});
handler!(dvrioctl2_led_hdd_rec, 0x5104, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_led_dvd_rec, 0x5106, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {});
handler!(dvrioctl2_get_sircs, 0x5107, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u16;
    for i in 0..5 {
        *b.add(i) = ca.output_word[i];
    }
});
handler!(dvrioctl2_get_time, 0x5108, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u8;
    *b = ca.output_word[0] as u8;
    *b.add(1) = ca.output_word[1] as u8;
    *b.add(2) = ca.output_word[2] as u8;
    *b.add(3) = ca.output_word[3] as u8;
    *b.add(5) = ca.output_word[5] as u8;
    *b.add(6) = ca.output_word[6] as u8;
    *b.add(7) = ca.output_word[7] as u8;
});
handler!(dvrioctl2_set_timezone, 0x5109, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word[1] = *((arg as *const u16).add(1));
    ca.input_word_count = 2;
}, {});
handler!(dvrioctl2_save_preset_info, 0x510A, true, true, 15_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_load_preset_info, 0x510B, true, true, 15_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_test_dev_rst, 0x510C, true, true, 15_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_test_sdram_chk, 0x510D, true, true, 20_000_000, |ca, arg, buf| {}, {
    let b = buf as *mut u32;
    *b.add(1) = ((ca.return_result_word[2] as u32) << 16) + ca.return_result_word[3] as u32;
    *b.add(2) = ((ca.return_result_word[4] as u32) << 16) + ca.return_result_word[5] as u32;
});
handler!(dvrioctl2_test_mpe_chk, 0x510E, true, true, 15_000_000, |ca, arg, buf| {}, {
    *(buf as *mut u16) = ca.return_result_word[0];
});
handler!(dvrioctl2_test_mpd_chk, 0x510F, true, true, 15_000_000, |ca, arg, buf| {}, {
    *(buf as *mut u16) = ca.return_result_word[0];
});
handler!(dvrioctl2_test_vdec_chk, 0x5110, true, true, 15_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_buzzer, 0x5111, false, false, 0, |ca, arg, buf| {}, {});
handler!(dvrioctl2_clr_preset_info, 0x5112, true, false, 20_000_000, |ca, arg, buf| {}, {});
handler!(dvrioctl2_get_vbi_err_rate, 0x5113, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u32;
    *b = ((ca.output_word[0] as u32) << 16) + ca.output_word[1] as u32;
    *b.add(1) = ((ca.output_word[2] as u32) << 16) + ca.output_word[3] as u32;
});
handler!(dvrioctl2_flash_write_status, 0x5118, false, false, 0, |ca, arg, buf| {}, {
    let b = buf as *mut u16;
    *b = ca.output_word[0];
    *b.add(1) = ca.output_word[1];
});
handler!(dvrioctl2_cfw_ping, 0x5130, false, false, 0, |ca, arg, buf| {}, {});
handler!(dvrioctl2_cfw_get_max_lba48, 0x5131, false, false, 0, |ca, arg, buf| {
    ca.input_word[0] = *(arg as *const u16);
    ca.input_word_count = 1;
}, {
    let b = buf as *mut u16;
    for i in 0..4 {
        *b.add(i) = ca.output_word[i];
    }
});
handler!(dvrioctl2_cfw_mem_peek_poke, 0x5132, false, false, 0, |ca, arg, buf| {
    let a = arg as *const u16;
    for i in 0..7 {
        ca.input_word[i] = *a.add(i);
    }
    ca.input_word_count = 7;
}, {
    let b = buf as *mut u16;
    for i in 0..4 {
        *b.add(i) = ca.output_word[i];
    }
});

// ---- special handlers --------------------------------------------------

/// `dvrioctl2_partition_free`.
extern "C" fn dvrioctl2_partition_free(
    _a: *mut IopFile,
    _c: i32,
    arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let v7 = iomanX_devctl(
            arg as *const u8,
            0x5002,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
            0,
        );
        let v8 = v7;
        if v7 < 0 {
            return -EIO;
        }
        let v9 = iomanX_devctl(
            arg as *const u8,
            0x5001,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
            0,
        );
        let v10 = v8 as i64 * v9 as i64;
        if v9 < 0 {
            return -EIO;
        }
        *(buf as *mut u64) = v10 as u64;
        if *(buf as *const i64) <= 0x7FF_FFFF {
            *(buf as *mut u32) = 0;
            *(buf as *mut u32).add(1) = 0;
        } else {
            *(buf as *mut u32) = (v10 - 0x800_0000) as u32;
            let carry = ((v10 - 0x800_0000) as u32) < 0xF800_0000;
            *(buf as *mut u32).add(1) = ((v10 >> 32) - 1 + carry as i64) as u32;
        }
        0
    }
}

/// `dvrioctl2_update_dvrp_firmware`.
extern "C" fn dvrioctl2_update_dvrp_firmware(
    _a: *mut IopFile,
    _c: i32,
    arg: *mut c_void,
    _al: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut checksum: i32 = 0;
        let mut read_offset: i32 = 0;
        let update_fd = iomanX_open(arg as *const u8, 1, 0x49);
        let retval = 'finish: {
            if update_fd < 0 {
                break 'finish -ENOENT;
            }
            let update_size = iomanX_lseek(update_fd, 0, 2);
            if iomanX_lseek(update_fd, 0, 0) < 0 {
                break 'finish -EPERM;
            }
            let sb = sbufb();
            let mut ca = DrvdrvExecCmdAck::zeroed();
            ca.command = 0x5114;
            ca.input_word[0] = (update_size >> 16) as u16;
            ca.input_word[1] = update_size as u16;
            ca.input_word_count = 2;
            ca.timeout = 10_000_000;
            if let Err(_) = xchg(&mut ca, true, true) {
                break 'finish -EIO;
            }
            loop {
                for i in 0..0x4000 {
                    *sb.add(i) = 0;
                }
                let read_size = iomanX_read(update_fd, sb as *mut c_void, 0x4000);
                if read_size <= 0 {
                    break;
                }
                ca.command = 0x5115;
                ca.input_word[0] = (read_offset >> 16) as u16;
                ca.input_word[1] = read_offset as u16;
                ca.input_word_count = 2;
                ca.input_buffer = sb as *mut c_void;
                ca.input_buffer_length = read_size as u32;
                ca.timeout = 10_000_000;
                let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
                if DvrdrvExecCmdAckDmaSendComp(p) != 0 {
                    break 'finish -EIO;
                }
                read_offset += read_size;
                if ca.ack_status_ack != 0 || ca.comp_status != 0 {
                    break 'finish -EIO;
                }
                for j in 0..read_size as usize {
                    checksum += *sb.add(j) as i32;
                }
            }
            ca.command = 0x5116;
            ca.input_word[0] = (update_size >> 16) as u16;
            ca.input_word[2] = (checksum >> 16) as u16;
            ca.input_word[1] = update_size as u16;
            ca.input_word[3] = checksum as u16;
            ca.input_word[4] = 0;
            ca.input_word[5] = 0;
            ca.input_word_count = 6;
            ca.timeout = 10_000_000;
            if let Err(_) = xchg(&mut ca, true, true) {
                break 'finish -EIO;
            }
            ca.command = 0x5117;
            ca.input_word_count = 0;
            ca.timeout = 10_000_000;
            if let Err(_) = xchg(&mut ca, true, true) {
                break 'finish -EIO;
            }
            0
        };
        iomanX_close(update_fd);
        retval
    }
}

/// `dvrioctl2_set_device_key`.
extern "C" fn dvrioctl2_set_device_key(
    _a: *mut IopFile,
    _c: i32,
    arg: *mut c_void,
    _al: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x511B;
        ca.input_word[0] = 0;
        ca.input_word[1] = 456;
        ca.input_word_count = 2;
        ca.timeout = 10_000_000;
        if let Err(_) = xchg(&mut ca, true, true) {
            return -EIO;
        }
        ca.command = 0x511C;
        let sb = sbufb();
        *(sb as *mut u32) = 0x4453_4558; // "XESD"
        core::ptr::copy_nonoverlapping(arg as *const u8, sb.add(4), 452);
        ca.input_word_count = 2;
        ca.input_word[0] = 0;
        ca.input_word[1] = 0;
        ca.input_buffer = sb as *mut c_void;
        ca.input_buffer_length = 456;
        ca.timeout = 10_000_000;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        if DvrdrvExecCmdAckDmaSendComp(p) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 || ca.comp_status != 0 {
            return -EIO;
        }
        ca.command = 0x5119;
        ca.input_word_count = 0;
        ca.timeout = 10_000_000;
        let p = &mut ca as *mut DrvdrvExecCmdAck as *mut c_void;
        if DvrdrvExecCmdAckComp(p) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
        0
    }
}

/// `dvrioctl2_get_device_key`.
extern "C" fn dvrioctl2_get_device_key(
    _a: *mut IopFile,
    _c: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x511A;
        ca.input_word[0] = 0;
        ca.input_word[1] = 4;
        ca.input_word_count = 2;
        ca.timeout = 15_000_000;
        if DvrdrvExecCmdAckComp(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
        let mut v27 = [0u8; 8];
        let mut v6 = 0usize;
        let mut rrw = ca.return_result_word.as_ptr();
        loop {
            let v8 = v27.as_mut_ptr().add(v6);
            v6 += 2;
            *v8 = ((*rrw & 0xFF00) >> 8) as u8;
            *v8.add(1) = (*rrw & 0x00FF) as u8;
            rrw = rrw.add(1);
            if v6 >= 4 {
                break;
            }
        }
        if c_memcmp(v27.as_ptr(), b"XESD\0".as_ptr(), 4) == 0 {
            let bb = buf as *mut u8;
            let mut v13 = 0usize;
            let mut in_word_tmp = ca.return_result_word.as_ptr().add(2);
            loop {
                let v15 = bb.add(v13);
                v13 += 2;
                *v15 = ((*in_word_tmp & 0xFF00) >> 8) as u8;
                *v15.add(1) = (*in_word_tmp & 0x00FF) as u8;
                in_word_tmp = in_word_tmp.add(1);
                if v13 >= 4 {
                    break;
                }
            }
            let mut v17: u16 = 4;
            let mut v18: i32 = 224;
            let mut v19 = 0usize;
            let mut v20: u16 = 224;
            loop {
                let v21 = if v20 >= 0x11 { 16 } else { v18 };
                ca.command = 0x511A;
                ca.input_word[0] = v17;
                ca.input_word[1] = v21 as u16;
                ca.input_word_count = 2;
                ca.timeout = 30_000_000;
                if DvrdrvExecCmdAckComp(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
                    return -EIO;
                }
                if ca.ack_status_ack != 0 {
                    return -EADV;
                }
                let mut v22: i32 = 1;
                if ca.comp_status != 0 {
                    return -EIO;
                }
                if (v21 as u16) as i32 + 1 > 1 {
                    let mut in_word_tmp2 = ca.return_result_word.as_ptr();
                    loop {
                        let v24 = bb.add(v19);
                        v19 += 2;
                        v22 += 1;
                        *v24.add(4) = ((*in_word_tmp2 & 0xFF00) >> 8) as u8;
                        *v24.add(5) = (*in_word_tmp2 & 0x00FF) as u8;
                        in_word_tmp2 = in_word_tmp2.add(1);
                        if v22 >= (v21 as u16) as i32 + 1 {
                            break;
                        }
                    }
                }
                v18 -= v21;
                v20 = v18 as u16;
                v17 = v17.wrapping_add(v21 as u16);
                if v18 as u16 == 0 {
                    return 0;
                }
            }
        }
        -EADV
    }
}

/// `dvrioctl2_set_dv_nodeid`.
extern "C" fn dvrioctl2_set_dv_nodeid(
    _a: *mut IopFile,
    _c: i32,
    arg: *mut c_void,
    arglen: u32,
    _buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        let mut argwalked: u32 = 0;
        ca.command = 0x511D;
        if arglen != 0 {
            let inword = ca.input_word.as_mut_ptr() as *mut u8;
            let a = arg as *const u8;
            while argwalked < arglen {
                let src = a.add(argwalked as usize);
                *inword = *src.add(1);
                *inword.add(1) = *src;
                argwalked += 2;
            }
        }
        ca.input_word_count = 4;
        ca.timeout = 10_000_000;
        if DvrdrvExecCmdAckComp(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
        0
    }
}

/// `dvrioctl2_get_dv_nodeid`.
extern "C" fn dvrioctl2_get_dv_nodeid(
    _a: *mut IopFile,
    _c: i32,
    _arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        ca.command = 0x511E;
        ca.input_word_count = 0;
        ca.timeout = 15_000_000;
        if DvrdrvExecCmdAckComp(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EIO;
        }
        let mut bufwalked: u32 = 0;
        if buflen != 0 {
            let bb = buf as *mut u8;
            let mut rrw = ca.return_result_word.as_ptr();
            loop {
                let buftmp = bb.add(bufwalked as usize);
                bufwalked += 2;
                *buftmp = ((*rrw & 0xFF00) >> 8) as u8;
                *buftmp.add(1) = (*rrw & 0x00FF) as u8;
                rrw = rrw.add(1);
                if bufwalked >= buflen {
                    break;
                }
            }
        }
        0
    }
}

/// `dvrioctl2_diag_test`.
extern "C" fn dvrioctl2_diag_test(
    _a: *mut IopFile,
    _c: i32,
    arg: *mut c_void,
    _al: u32,
    buf: *mut c_void,
    _bl: u32,
) -> i32 {
    unsafe {
        let mut ca = DrvdrvExecCmdAck::zeroed();
        let a = arg as *const u16;
        ca.command = 0x511F;
        for i in 0..5 {
            ca.input_word[i] = *a.add(i);
        }
        ca.input_word_count = 5;
        ca.timeout = 120_000_000;
        if ca.input_word[2] != 0 {
            ca.timeout = (10_000_000i32.wrapping_mul(ca.input_word[2] as i32)) as u32;
        }
        let _testcnt = test_count_next();
        if DvrdrvExecCmdAckComp(&mut ca as *mut DrvdrvExecCmdAck as *mut c_void) != 0 {
            return -EIO;
        }
        if ca.ack_status_ack != 0 {
            return -EADV;
        }
        if ca.comp_status != 0 {
            return -EADV;
        }
        let mut b = buf as *mut u16;
        for i in 0..16 {
            *b = ca.return_result_word[i];
            b = b.add(1);
        }
        0
    }
}

// ---- device ops --------------------------------------------------------

extern "C" fn dvrmisc_df_init(_dev: *mut IopDevice) -> i32 {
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

extern "C" fn dvrmisc_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema(*sema_id()) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn dvrmisc_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

extern "C" fn dvrmisc_df_devctl(
    f: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        let ret = match cmd {
            0x5668 => dvrioctl2_get_sircs(f, cmd, arg, arglen, buf, buflen),
            0x5666 => dvrioctl2_led_hdd_rec(f, cmd, arg, arglen, buf, buflen),
            0x5667 => dvrioctl2_led_dvd_rec(f, cmd, arg, arglen, buf, buflen),
            0x5669 => dvrioctl2_get_time(f, cmd, arg, arglen, buf, buflen),
            0x566A => dvrioctl2_set_timezone(f, cmd, arg, arglen, buf, buflen),
            0x566B => dvrioctl2_save_preset_info(f, cmd, arg, arglen, buf, buflen),
            0x566C => dvrioctl2_load_preset_info(f, cmd, arg, arglen, buf, buflen),
            0x5664 => dvrioctl2_nop(f, cmd, arg, arglen, buf, buflen),
            0x5665 => dvrioctl2_version(f, cmd, arg, arglen, buf, buflen),
            0x566D => dvrioctl2_test_dev_rst(f, cmd, arg, arglen, buf, buflen),
            0x566E => dvrioctl2_test_sdram_chk(f, cmd, arg, arglen, buf, buflen),
            0x566F => dvrioctl2_test_mpe_chk(f, cmd, arg, arglen, buf, buflen),
            0x5670 => dvrioctl2_test_mpd_chk(f, cmd, arg, arglen, buf, buflen),
            0x5671 => dvrioctl2_test_vdec_chk(f, cmd, arg, arglen, buf, buflen),
            0x5672 => dvrioctl2_partition_free(f, cmd, arg, arglen, buf, buflen),
            0x5673 => dvrioctl2_buzzer(f, cmd, arg, arglen, buf, buflen),
            0x5674 => dvrioctl2_clr_preset_info(f, cmd, arg, arglen, buf, buflen),
            0x5675 => dvrioctl2_get_vbi_err_rate(f, cmd, arg, arglen, buf, buflen),
            0x5676 => dvrioctl2_update_dvrp_firmware(f, cmd, arg, arglen, buf, buflen),
            0x5677 => dvrioctl2_flash_write_status(f, cmd, arg, arglen, buf, buflen),
            0x5678 => dvrioctl2_set_device_key(f, cmd, arg, arglen, buf, buflen),
            0x5679 => dvrioctl2_get_device_key(f, cmd, arg, arglen, buf, buflen),
            0x567A => dvrioctl2_set_dv_nodeid(f, cmd, arg, arglen, buf, buflen),
            0x567B => dvrioctl2_get_dv_nodeid(f, cmd, arg, arglen, buf, buflen),
            0x5682 => dvrioctl2_diag_test(f, cmd, arg, arglen, buf, buflen),
            0x5690 => dvrioctl2_cfw_ping(f, cmd, arg, arglen, buf, buflen),
            0x5691 => dvrioctl2_cfw_get_max_lba48(f, cmd, arg, arglen, buf, buflen),
            0x5692 => dvrioctl2_cfw_mem_peek_poke(f, cmd, arg, arglen, buf, buflen),
            _ => -EINVAL,
        };
        SignalSema(*sema_id());
        ret
    }
}

extern "C" fn dvrmisc_df_ioctl2(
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
    init: dvrmisc_df_init,
    deinit: dvrmisc_df_exit,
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
    ioctl: dvrmisc_df_ioctl,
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
    devctl: dvrmisc_df_devctl,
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
    ioctl2: dvrmisc_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

static DVRMISC: DevWrapper = DevWrapper(IopDevice {
    name: b"dvr_misc\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0,
    desc: b"Digital Video Recorder MISC task\0".as_ptr(),
    ops: &DVR_FUNC_TBL as *const IopDeviceOpsX as *const prussia_iop_kernel::ioman::IopDeviceOps,
});

#[inline(never)]
fn dvrmisc_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRMISC.0) })
}

/// `module_start`: wait for the MISC task, then register the device.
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
        if iomanX_AddDrv(dvrmisc_dev() as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_REMOVABLE_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if iomanX_DelDrv((*dvrmisc_dev()).name) != 0 {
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
