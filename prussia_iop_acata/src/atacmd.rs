//! `atacmd.c`: ATA command path (`ata_ops_command`), its DMA hooks and
//! the `acAta*` API.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    iWakeupThread, ChangeThreadPriority, GetThreadId, SleepThread, WakeupThread, Kprintf,
};
use prussia_iop_rt::imports::{acDmaCancel, acDmaRequest, acDmaSetup, printf};

use crate::ata::ata_request;
use crate::{
    AcAtaCommandData, AcAtaData, AcAtaDone, AcAtaH, AcAtaOps, AcAtaT, AcDma, AcDmaOp, AcDmaOps,
    ATA_STAT_BUSY, ATA_STAT_DRQ, ATA_STAT_ERR, ATA_BASE, TH_SELF,
};

/// `struct ata_dma`.
#[repr(C)]
struct AtaDma {
    ad_dma: AcDma,
    ad_ata: AcAtaT,
    ad_thid: i32,
    ad_result: i32,
    ad_state: u32,
}

static mut OPS_8: AcDmaOps = AcDmaOps {
    do_xfer: Some(ata_dma_xfer),
    do_done: Some(ata_dma_done),
    do_error: Some(ata_dma_error),
};

static mut OPS_37: AcAtaOps = AcAtaOps {
    ao_command: Some(ata_ops_command),
    ao_done: Some(ata_ops_done),
    ao_error: None,
};

#[inline(never)]
fn ops_8() -> *mut AcDmaOps {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_8))
}

#[inline(never)]
fn ops_37() -> *mut AcAtaOps {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_37))
}

/// ATA data register (0xB6000000).
fn data_reg() -> *mut u16 {
    0xB600_0000 as *mut u16
}
/// ATA error/features register (0xB6010000).
fn error_reg() -> u16 {
    unsafe { core::ptr::read_volatile(0xB601_0000 as *const u16) }
}
/// ATA status/command register (0xB6070000).
fn status_reg() -> u16 {
    unsafe { core::ptr::read_volatile(0xB607_0000 as *const u16) }
}
/// ATA alternate status/control register (0xB6160000).
fn alt_status_reg() -> u16 {
    unsafe { core::ptr::read_volatile(0xB616_0000 as *const u16) }
}
/// Write the ATA register at `index` (`<< 16` slot).
fn reg_write(index: u32, value: u16) {
    crate::ata_reg_write(index, value);
}
/// Read the ATA register at `index`.
pub(crate) fn reg_read(index: u32) -> u16 {
    crate::ata_reg_read(index)
}

/// `ata_dma_xfer`.
extern "C" fn ata_dma_xfer(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32 {
    unsafe {
        let dmatmp = dma as *mut AtaDma;
        if (*dmatmp).ad_state == 31 {
            let ata = (*dmatmp).ad_ata;
            (*dmatmp).ad_result = (*ata).ac_h.a_size as i32;
            return op(
                dma,
                0xB600_0000 as *mut c_void,
                (*ata).ac_h.a_buf,
                (*ata).ac_h.a_size as i32,
            );
        }
        let thid = (*dmatmp).ad_thid;
        (*dmatmp).ad_state = 3;
        if intr != 0 {
            iWakeupThread(thid);
        } else {
            WakeupThread(thid);
        }
        0
    }
}

/// `ata_dma_done`.
extern "C" fn ata_dma_done(dma: *mut AcDma) {
    unsafe {
        let dmatmp = dma as *mut AtaDma;
        let thid = (*dmatmp).ad_thid;
        (*dmatmp).ad_state = 127;
        if thid != 0 {
            iWakeupThread(thid);
        }
    }
}

/// `ata_dma_error`.
extern "C" fn ata_dma_error(dma: *mut AcDma, intr: i32, state: i32, result: i32) {
    unsafe {
        let dmatmp = dma as *mut AtaDma;
        let thid = (*dmatmp).ad_thid;
        (*dmatmp).ad_state = 1023;
        (*dmatmp).ad_result = result;
        if thid != 0 {
            if intr != 0 {
                iWakeupThread(thid);
            } else {
                WakeupThread(thid);
            }
        }
        Kprintf(
            b"acata:A:dma_error: state=%d ret=%d\n\0".as_ptr(),
            state,
            result,
        );
    }
}

/// `ata_ops_command`: issue one ATA command and move its data.
extern "C" fn ata_ops_command(atah: *mut AcAtaH, cmdpri: i32, pri: i32) -> i32 {
    unsafe {
        let ata = atah as AcAtaT;
        let flag = (*atah).a_flag as i32;
        let mut ret = 0;
        if (*atah).a_state as u32 >= 0x1FF {
            return -116;
        }
        (*atah).a_state = 7;
        let mut dma_data: AtaDma = core::mem::zeroed();
        if (flag & 1) != 0 {
            let dma = acDmaSetup(
                &mut dma_data.ad_dma as *mut AcDma as *mut c_void,
                ops_8() as *mut c_void,
                4,
                8,
                flag & 4,
            );
            dma_data.ad_result = 0;
            dma_data.ad_thid = GetThreadId();
            dma_data.ad_ata = ata;
            dma_data.ad_state = 0;
            let ret_v3 = acDmaRequest(dma);
            if ret_v3 < 0 {
                printf(b"acata:A:dma_wait: error %d\n\0".as_ptr(), ret_v3);
                return ret_v3;
            }
            loop {
                let ret_v5 = dma_data.ad_state as i32;
                if ret_v5 != 0 {
                    if ret_v5 <= 0 {
                        printf(b"acata:A:dma_wait: TIMEDOUT %d\n\0".as_ptr(), ret_v5);
                        acDmaCancel(&mut dma_data.ad_dma as *mut AcDma as *mut c_void, -116);
                        ret = ret_v5;
                        if ret_v5 >= 0 {
                            ret = -116;
                        }
                        if ret < 0 {
                            return ret;
                        }
                    }
                    break;
                }
                if SleepThread() != 0 {
                    break;
                }
            }
        }
        ChangeThreadPriority(TH_SELF, cmdpri);
        let mut cmd = (*ata).ac_command.as_ptr();
        let mut count = 5;
        let flag_v8 = (*atah).a_flag as i32;
        reg_write(6 << 16, (flag_v8 & 0x10) as u16);
        reg_write(0x16 << 16, ((flag_v8 & 2) ^ 2) as u16);
        reg_write(1 << 16, 0);
        while count >= 0 {
            let data = *cmd as i32;
            cmd = cmd.add(1);
            let addr = (((2 * ((data >> 8) & 8) + ((data >> 8) & 7)) << 16) as u32) + ATA_BASE;
            core::ptr::write_volatile(addr as *mut u16, (data & 0xFF) as u16);
            count -= 1;
            if ((data >> 8) & 0xF) == 7 {
                break;
            }
        }
        ChangeThreadPriority(TH_SELF, pri);
        if (*atah).a_state as u32 >= 0x1FF {
            return -116;
        }
        (*atah).a_state = 31;
        if !(*atah).a_buf.is_null() {
            if (flag_v8 & 1) != 0 {
                dma_data.ad_state = 31;
                acDmaRequest(&mut dma_data.ad_dma as *mut AcDma as *mut c_void);
                printf(b"acata:dma start\n\0".as_ptr());
            } else if (flag_v8 & 4) != 0 {
                // PIO write.
                let mut a_buf = (*atah).a_buf as *mut u16;
                let mut a_size = (*atah).a_size as i32;
                while (status_reg() & ATA_STAT_BUSY) != 0 {}
                while a_size > 0 {
                    let mut xlen = 512;
                    if a_size < 513 {
                        xlen = a_size;
                    }
                    a_size -= xlen;
                    let xlen_v15 = (xlen as u32) >> 1;
                    let mut xlen_v16 = xlen_v15 as i32 - 1;
                    while (status_reg() & ATA_STAT_DRQ) != 0 {
                        let mut ret_v17: u16 = 0;
                        if xlen_v16 >= 0 {
                            ret_v17 = *a_buf;
                            a_buf = a_buf.add(1);
                        }
                        core::ptr::write_volatile(data_reg(), ret_v17);
                        xlen_v16 -= 1;
                    }
                    let mut ret_v20: i32;
                    if (flag_v8 & 2) != 0 {
                        let sr = alt_status_reg();
                        ret_v20 = (sr & 0xFF) as i32;
                        while (ret_v20 & 0x80) != 0 {
                            ret_v20 = -116;
                            if SleepThread() != 0 {
                                break;
                            }
                            ret_v20 = alt_status_reg() as i32;
                        }
                    } else {
                        ret_v20 = status_reg() as i32;
                        while (ret_v20 & ATA_STAT_BUSY as i32) != 0 {
                            let sr = status_reg();
                            ret_v20 = (sr & 0xFF) as i32;
                        }
                    }
                    if ret_v20 < 0 {
                        break;
                    }
                    if (ret_v20 & 8) == 0 {
                        break;
                    }
                }
            } else {
                // PIO read.
                let mut buf_v23 = (*atah).a_buf as *mut u16;
                let mut rest = (*atah).a_size as i32;
                while rest > 0 {
                    let mut sr_v25: i32;
                    if (flag_v8 & 2) != 0 {
                        sr_v25 = (alt_status_reg() & 0xFF) as i32;
                        while (sr_v25 & 0x80) != 0 {
                            sr_v25 = -116;
                            if SleepThread() != 0 {
                                break;
                            }
                            sr_v25 = alt_status_reg() as i32;
                        }
                    } else {
                        sr_v25 = status_reg() as i32;
                        while (sr_v25 & ATA_STAT_BUSY as i32) != 0 {
                            sr_v25 = status_reg() as i32;
                            sr_v25 &= 0xFF;
                        }
                    }
                    if sr_v25 < 0 {
                        break;
                    }
                    let mut xlen_v27 = 512;
                    if rest < 513 {
                        xlen_v27 = rest;
                    }
                    rest -= xlen_v27;
                    let mut xlen_v28 = (xlen_v27 as u32) >> 1;
                    if (sr_v25 & 1) != 0 {
                        xlen_v28 = 0;
                    }
                    let _ = status_reg() & ATA_STAT_BUSY;
                    let mut xlen_v30 = xlen_v28 as i32 - 1;
                    while (status_reg() & ATA_STAT_DRQ) != 0 {
                        if xlen_v30 >= 0 {
                            *buf_v23 = core::ptr::read_volatile(data_reg());
                            buf_v23 = buf_v23.add(1);
                        }
                        xlen_v30 -= 1;
                    }
                    let ret_v29 = status_reg() & ATA_STAT_BUSY;
                    if ret_v29 == 0 {
                        break;
                    }
                }
            }
        }
        let v16 = flag_v8 & 2;
        let ret_v22 = flag_v8 & 1;
        if ret_v22 != 0 {
            let mut state = 63i32;
            loop {
                let v38 = (alt_status_reg() as i32) & 1;
                if v38 != 0 || state >= 511 {
                    printf(
                        b"acata:A:dma_iowait: TIMEDOUT %04x:%02x:%02x\n\0".as_ptr(),
                        state,
                        alt_status_reg() as i32,
                        error_reg() as i32,
                    );
                    if state < 1023 {
                        acDmaCancel(&mut dma_data.ad_dma as *mut AcDma as *mut c_void, -116);
                    }
                    ret = 0;
                    if v38 == 0 {
                        ret = -116;
                    }
                    break;
                }
                state = dma_data.ad_state as i32;
                if (alt_status_reg() & 0x80) == 0 && dma_data.ad_state as i32 >= 64 {
                    ret = dma_data.ad_result;
                    break;
                }
                if SleepThread() != 0 {
                    state = 511;
                    if dma_data.ad_state == 31 {
                        state = 1023;
                    }
                }
            }
        } else {
            ret = 0;
            if v16 != 0 {
                while (alt_status_reg() & (ATA_STAT_BUSY | ATA_STAT_ERR))
                    == ATA_STAT_BUSY
                {
                    if SleepThread() != 0 {
                        ret = -116;
                        break;
                    }
                }
            } else {
                let mut tmout = 99999;
                while (status_reg() & (ATA_STAT_BUSY | ATA_STAT_ERR)) == ATA_STAT_BUSY {
                    if tmout < 0 {
                        ret = -116;
                        break;
                    }
                    tmout -= 1;
                }
            }
            if ret < 0 {
                printf(b"acata:C:io_done: TIMEDOUT\n\0".as_ptr());
            }
        }
        if ret < 0 {
            return ret;
        }
        let sr_v34 = status_reg();
        if (status_reg() & ATA_STAT_ERR) != 0 {
            return -(((sr_v34 as i32) << 8) + error_reg() as i32);
        }
        let ret_v35;
        if (*atah).a_state < 0x1FF {
            (*atah).a_state = 127;
            ret_v35 = 0;
        } else {
            ret_v35 = -116;
        }
        let mut cmd_v36 = (*ata).ac_command.as_mut_ptr();
        if ret_v35 < 0 {
            return -(((sr_v34 as i32) << 8) + error_reg() as i32);
        }
        let mut rest_v37 = 6;
        while rest_v37 > 0 {
            let val = *cmd_v36 as i32;
            if ((val >> 12) & 0xF) == 0 {
                break;
            }
            let idx = (((2 * ((val >> 12) & 8) + ((val >> 12) & 7)) << 16) as u32) + ATA_BASE;
            *cmd_v36 = ((((val >> 12) & 0xF) << 12)
                | (core::ptr::read_volatile(idx as *const u16) as i32 & 0xFF))
                as u16;
            cmd_v36 = cmd_v36.add(1);
            rest_v37 -= 1;
        }
        6 - rest_v37
    }
}

/// `ata_ops_done`.
extern "C" fn ata_ops_done(atah: *mut AcAtaH, result: i32) {
    unsafe {
        let ata = atah as AcAtaT;
        if let Some(ac_done) = (*ata).ac_done {
            ac_done(ata, (*atah).a_arg, result);
        }
    }
}

/// `acAtaSetup` (export 8).
#[no_mangle]
pub extern "C" fn acAtaSetup(
    ata: *mut AcAtaData,
    done: Option<AcAtaDone>,
    arg: *mut c_void,
    tmout: u32,
) -> AcAtaT {
    unsafe {
        if !ata.is_null() {
            (*ata).ac_h.a_ops = ops_37();
            (*ata).ac_h.a_arg = arg;
            (*ata).ac_h.a_tmout = tmout;
            (*ata).ac_h.a_state = 0;
            (*ata).ac_h.a_flag = 0;
            (*ata).ac_done = done;
        }
    }
    ata
}

/// `acAtaReply` (export 11).
#[no_mangle]
pub extern "C" fn acAtaReply(ata: AcAtaT) -> *mut AcAtaCommandData {
    unsafe {
        if ata.is_null() {
            return core::ptr::null_mut();
        }
        (*ata).ac_command.as_mut_ptr()
    }
}

unsafe fn ata_submit(
    ata: AcAtaT,
    flag: i32,
    cmd: *mut AcAtaCommandData,
    item: i32,
    buf: *mut c_void,
    size: i32,
    wakeup: unsafe extern "C" fn(i32) -> i32,
) -> i32 {
    let flag = (flag | 8) ^ 8;
    if ata.is_null() || cmd.is_null() {
        return -22;
    }
    if item as u32 >= 7 {
        return -34;
    }
    let mut v7 = item - 1;
    (*ata).ac_h.a_flag = flag as u16;
    let mut v8 = cmd.add(v7 as usize);
    let mut v9 = (ata as *mut u8).add(2 * v7 as usize);
    while v7 >= 0 {
        v7 -= 1;
        *((v9 as *mut u16).add(18)) = *v8;
        v8 = v8.sub(1);
        v9 = v9.sub(2);
    }
    (*ata).ac_h.a_buf = buf;
    (*ata).ac_h.a_size = size as u32;
    ata_request(&mut (*ata).ac_h, wakeup)
}

/// `acAtaRequest` (export 9).
#[no_mangle]
pub extern "C" fn acAtaRequest(
    ata: AcAtaT,
    flag: i32,
    cmd: *mut AcAtaCommandData,
    item: i32,
    buf: *mut c_void,
    size: i32,
) -> i32 {
    unsafe { ata_submit(ata, flag, cmd, item, buf, size, WakeupThread) }
}

/// `acAtaRequestI` (export 10).
#[no_mangle]
pub extern "C" fn acAtaRequestI(
    ata: AcAtaT,
    flag: i32,
    cmd: *mut AcAtaCommandData,
    item: i32,
    buf: *mut c_void,
    size: i32,
) -> i32 {
    unsafe { ata_submit(ata, flag, cmd, item, buf, size, iWakeupThread) }
}

/// `acAtaStatus` (export 12).
#[no_mangle]
pub extern "C" fn acAtaStatus(ata: AcAtaT) -> i32 {
    unsafe {
        if ata.is_null() {
            return -22;
        }
        let state = (*ata).ac_h.a_state as u32;
        if state.wrapping_sub(1) >= 0x7E {
            return 0;
        }
        if state != 1 {
            return 2;
        }
        1
    }
}
