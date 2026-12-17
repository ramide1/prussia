//! `atapicmd.c`: ATAPI command path, its DMA hooks, packet/PIO helpers
//! and the `acAtapi*` API.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{iWakeupThread, ChangeThreadPriority, GetThreadId, SleepThread, WakeupThread, Kprintf};
use prussia_iop_rt::imports::{acDmaCancel, acDmaRequest, acDmaSetup, printf};

use crate::ata::ata_request;
use crate::atacmd::reg_read;
use crate::{
    AcAtaH, AcAtaReg, AcAtapiData, AcAtapiDone, AcAtapiPacketData, AcAtapiT, AcDma, AcDmaOp,
    AcDmaOps, ATA_STAT_BUSY, ATA_STAT_DRQ, ATA_STAT_ERR, TH_SELF,
};

/// `struct atapi_dma`.
#[repr(C)]
struct AtapiDma {
    ad_dma: AcDma,
    ad_atapi: AcAtapiT,
    ad_thid: i32,
    ad_result: i32,
    ad_state: u32,
}

/// `struct atapi_sense`.
#[repr(C)]
struct AtapiSense {
    s_valid: u8,
    s_segnum: u8,
    s_key: u8,
    s_info: [u8; 4],
    s_aslen: u8,
    s_csi: [u8; 4],
    s_asc: u8,
    s_ascq: u8,
    s_fruc: u8,
    s_sks: [u8; 3],
}

static mut OPS_8_0: AcDmaOps = AcDmaOps {
    do_xfer: Some(atapi_dma_xfer),
    do_done: Some(atapi_dma_done),
    do_error: Some(atapi_dma_error),
};

static mut OPS_48: crate::AcAtaOps = crate::AcAtaOps {
    ao_command: Some(atapi_ops_command),
    ao_done: Some(atapi_ops_done),
    ao_error: Some(atapi_ops_error),
};

#[inline(never)]
fn ops_8() -> *mut AcDmaOps {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_8_0))
}

#[inline(never)]
fn ops_48() -> *mut crate::AcAtaOps {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_48))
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

/// `atapi_dma_xfer`.
extern "C" fn atapi_dma_xfer(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32 {
    unsafe {
        let dmatmp = dma as *mut AtapiDma;
        if (*dmatmp).ad_state == 31 {
            let atapi = (*dmatmp).ad_atapi;
            (*dmatmp).ad_result = (*atapi).ap_h.a_size as i32;
            return op(
                dma,
                0xB600_0000 as *mut c_void,
                (*atapi).ap_h.a_buf,
                (*atapi).ap_h.a_size as i32,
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

/// `atapi_dma_done`.
extern "C" fn atapi_dma_done(dma: *mut AcDma) {
    unsafe {
        let dmatmp = dma as *mut AtapiDma;
        let thid = (*dmatmp).ad_thid;
        (*dmatmp).ad_state = 127;
        if thid != 0 {
            iWakeupThread(thid);
        }
    }
}

/// `atapi_dma_error`.
extern "C" fn atapi_dma_error(dma: *mut AcDma, intr: i32, state: i32, result: i32) {
    unsafe {
        let dmatmp = dma as *mut AtapiDma;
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
            b"acata:P:dma_error: state=%d ret=%d\n\0".as_ptr(),
            state,
            result,
        );
    }
}

/// `atapi_packet_send`.
unsafe fn atapi_packet_send(_atareg: AcAtaReg, pkt: *mut AcAtapiPacketData, flag: i32) -> i32 {
    let mut count = 6;
    reg_write(5 << 16, 0);
    reg_write(4 << 16, 64);
    reg_write(6 << 16, (flag & 0x10) as u16);
    reg_write(0x16 << 16, ((flag & 2) ^ 2) as u16);
    reg_write(1 << 16, (flag & 1) as u16);
    reg_write(7 << 16, 160);
    let mut tmout = 999;
    let mut v6 = 1000;
    while (status_reg() & ATA_STAT_BUSY) != 0 {
        if tmout < 0 {
            printf(b"acata:P:wait: TIMEDOUT\n\0".as_ptr());
            v6 = -116;
            break;
        }
        tmout -= 1;
        v6 = tmout + 1;
    }
    if v6 < 0 {
        printf(b"acata:P:packet_send: TIMEDOUT\n\0".as_ptr());
        return -116;
    }
    let mut pkt = pkt;
    while (status_reg() & ATA_STAT_DRQ) != 0 {
        count -= 1;
        if count < 0 {
            break;
        }
        core::ptr::write_volatile(data_reg(), (*pkt).u_h[0]);
        pkt = (pkt as *mut u8).add(2) as *mut AcAtapiPacketData;
    }
    0
}

/// `atapi_pio_read`.
unsafe fn atapi_pio_read(_atareg: AcAtaReg, buf: *mut u16, count: i32, flag: i32) -> i32 {
    let v6 = flag;
    let mut rest = count;
    let mut sr = flag & 2;
    let mut buf = buf;
    loop {
        let mut sr_v5: i32;
        if sr == 0 {
            sr_v5 = status_reg() as i32;
            while (sr_v5 & ATA_STAT_BUSY as i32) != 0 {
                let xlen = status_reg();
                sr_v5 = (xlen & 0xFF) as i32;
            }
        } else {
            let xlen = alt_status_reg();
            sr_v5 = (xlen & 0xFF) as i32;
            while (sr_v5 & 0x80) != 0 {
                sr_v5 = -116;
                if SleepThread() != 0 {
                    break;
                }
                sr_v5 = alt_status_reg() as i32;
            }
        }
        if sr_v5 < 0 {
            return sr_v5;
        }
        if (sr_v5 & 8) == 0 {
            break;
        }
        let mut xlen_v6 = ((reg_read(5 << 16) as i32) << 8) + reg_read(4 << 16) as i32;
        let mut drop = xlen_v6 - rest;
        if rest >= xlen_v6 {
            drop = 0;
        } else {
            xlen_v6 = rest;
        }
        rest -= xlen_v6;
        let mut xlen_v8 = (xlen_v6 + 1) / 2 - 1;
        while xlen_v8 >= 0 {
            xlen_v8 -= 1;
            *buf = core::ptr::read_volatile(data_reg());
            buf = buf.add(1);
        }
        let sr_v9 = drop + 1;
        let mut drop_v10 = sr_v9 / 2 - 1;
        while drop_v10 >= 0 {
            drop_v10 -= 1;
        }
        sr = v6 & 2;
        if (status_reg() & ATA_STAT_BUSY) == 0 {
            break;
        }
    }
    count - rest
}

/// `atapi_ops_command`.
extern "C" fn atapi_ops_command(atah: *mut AcAtaH, cmdpri: i32, pri: i32) -> i32 {
    unsafe {
        let atapi = atah as AcAtapiT;
        let flag = (*atah).a_flag as i32;
        let mut dma_data: AtapiDma = core::mem::zeroed();
        let mut ret_v5;
        if (flag & 1) == 0 {
            ret_v5 = 0;
        } else {
            let dma = acDmaSetup(
                &mut dma_data.ad_dma as *mut AcDma as *mut c_void,
                ops_8() as *mut c_void,
                4,
                64,
                flag & 4,
            );
            dma_data.ad_result = 0;
            dma_data.ad_thid = GetThreadId();
            dma_data.ad_atapi = atapi;
            dma_data.ad_state = 0;
            let v8 = acDmaRequest(dma);
            let ret = v8;
            if v8 < 0 {
                printf(b"acata:P:dma_wait: error %d\n\0".as_ptr(), v8);
                ret_v5 = ret;
            } else {
                loop {
                    let mut flg = 0;
                    ret_v5 = dma_data.ad_state as i32;
                    if ret_v5 != 0 {
                        if ret_v5 > 0 {
                            ret_v5 = 0;
                            break;
                        }
                        flg = 1;
                    }
                    if flg == 0 && SleepThread() != 0 {
                        flg = 1;
                    }
                    if flg != 0 {
                        printf(b"acata:P:dma_wait: TIMEDOUT %d\n\0".as_ptr(), ret_v5);
                        acDmaCancel(&mut dma_data.ad_dma as *mut AcDma as *mut c_void, -116);
                        if ret_v5 >= 0 {
                            ret_v5 = -116;
                        }
                        break;
                    }
                }
            }
        }
        if ret_v5 < 0 {
            return ret_v5;
        }
        ChangeThreadPriority(TH_SELF, cmdpri);
        ret_v5 = atapi_packet_send(0xB600_0000 as AcAtaReg, &mut (*atapi).ap_packet, flag);
        if ret_v5 >= 0 {
            let v12;
            if (*atah).a_state < 0x1FF {
                (*atah).a_state = 31;
                v12 = 0;
            } else {
                v12 = -116;
            }
            ret_v5 = -116;
            if v12 >= 0 {
                let a_buf = (*atah).a_buf as *mut u16;
                if a_buf.is_null() {
                    ret_v5 = 0;
                } else if (flag & 1) != 0 {
                    dma_data.ad_state = 31;
                    ret_v5 = acDmaRequest(&mut dma_data.ad_dma as *mut AcDma as *mut c_void);
                } else if (flag & 4) == 0 {
                    ret_v5 = atapi_pio_read(
                        0xB600_0000 as AcAtaReg,
                        a_buf,
                        (*atah).a_size as i32,
                        flag,
                    );
                } else {
                    // PIO write with drops.
                    let size = (*atah).a_size as i32;
                    let mut a_size = size;
                    let mut v15 = (*atah).a_buf as *mut u16;
                    let mut sr = flag & 2;
                    loop {
                        let mut sr_v14: i32;
                        if sr != 0 {
                            sr_v14 = (alt_status_reg() & 0xFF) as i32;
                            while (sr_v14 & 0x80) != 0 {
                                sr_v14 = -116;
                                if SleepThread() != 0 {
                                    break;
                                }
                                sr_v14 = alt_status_reg() as i32;
                            }
                        } else {
                            sr_v14 = status_reg() as i32;
                            while (sr_v14 & ATA_STAT_BUSY as i32) != 0 {
                                sr_v14 = (status_reg() & 0xFF) as i32;
                            }
                        }
                        ret_v5 = sr_v14;
                        if sr_v14 < 0 {
                            break;
                        }
                        if (sr_v14 & 8) == 0 {
                            ret_v5 = size - a_size;
                            break;
                        }
                        let mut xlen_v15 =
                            ((reg_read(5 << 16) as i32) << 8) + reg_read(4 << 16) as i32;
                        let mut drop = xlen_v15 - a_size;
                        if a_size >= xlen_v15 {
                            drop = 0;
                        } else {
                            xlen_v15 = a_size;
                        }
                        a_size -= xlen_v15;
                        let mut xlen_v17 = (xlen_v15 + 1) / 2 - 1;
                        let mut sr_v18 = drop + 1;
                        while xlen_v17 >= 0 {
                            core::ptr::write_volatile(data_reg(), *v15);
                            v15 = v15.add(1);
                            xlen_v17 -= 1;
                            sr_v18 = drop + 1;
                        }
                        let mut drop_v20 = sr_v18 / 2 - 1;
                        while drop_v20 >= 0 {
                            core::ptr::write_volatile(data_reg(), 0);
                            drop_v20 -= 1;
                        }
                        sr = flag & 2;
                        if (status_reg() & ATA_STAT_BUSY) == 0 {
                            ret_v5 = size - a_size;
                            break;
                        }
                    }
                }
            }
        }
        ChangeThreadPriority(TH_SELF, pri);
        if ret_v5 < 0 {
            return ret_v5;
        }
        let v28;
        if (*atah).a_state < 0x1FF {
            (*atah).a_state = 63;
            v28 = 0;
        } else {
            v28 = -116;
        }
        if v28 < 0 {
            return -116;
        }
        if (flag & 1) == 0 {
            let mut v32 = 0;
            if (flag & 2) != 0 {
                while (alt_status_reg() & (ATA_STAT_BUSY | ATA_STAT_ERR)) == ATA_STAT_BUSY {
                    if SleepThread() != 0 {
                        v32 = -116;
                        break;
                    }
                }
            } else {
                let mut tmout = 99999;
                while (status_reg() & (ATA_STAT_BUSY | ATA_STAT_ERR)) == ATA_STAT_BUSY {
                    if tmout < 0 {
                        v32 = -116;
                        break;
                    }
                    tmout -= 1;
                }
            }
            if v32 < 0 {
                printf(b"acata:C:io_done: TIMEDOUT\n\0".as_ptr());
                ret_v5 = -116;
            }
        } else {
            let mut ret_v23 = 63i32;
            let ad_result;
            loop {
                let v30 = (alt_status_reg() as i32) & 1;
                if v30 != 0 || ret_v23 >= 511 {
                    printf(
                        b"acata:P:dma_iowait: TIMEDOUT %04x:%02x:%02x\n\0".as_ptr(),
                        ret_v23,
                        alt_status_reg() as i32,
                        error_reg() as i32,
                    );
                    if ret_v23 < 1023 {
                        acDmaCancel(&mut dma_data.ad_dma as *mut AcDma as *mut c_void, -116);
                    }
                    ad_result = if v30 == 0 { -116 } else { 0 };
                    break;
                }
                ret_v23 = dma_data.ad_state as i32;
                if (alt_status_reg() & 0x80) == 0 && dma_data.ad_state as i32 >= 64 {
                    ad_result = dma_data.ad_result;
                    break;
                }
                if SleepThread() != 0 {
                    ret_v23 = 511;
                    if dma_data.ad_state == 31 {
                        ret_v23 = 1023;
                    }
                }
            }
            ret_v5 = ad_result;
        }
        if ret_v5 < 0 {
            return ret_v5;
        }
        if (status_reg() & ATA_STAT_ERR) != 0 {
            return -(((status_reg() as i32) << 8) + error_reg() as i32);
        }
        if (*atah).a_state >= 0x1FF {
            return -116;
        }
        (*atah).a_state = 127;
        ret_v5
    }
}

/// `atapi_ops_done`.
extern "C" fn atapi_ops_done(atah: *mut AcAtaH, result: i32) {
    unsafe {
        let atapi = atah as AcAtapiT;
        if let Some(ap_done) = (*atapi).ap_done {
            ap_done(atapi, (*atah).a_arg, result);
        }
    }
}

/// `atapi_ops_error`: request sense and decode it.
extern "C" fn atapi_ops_error(atah: *mut AcAtaH, ret: i32) -> i32 {
    unsafe {
        if (status_reg() & ATA_STAT_ERR) == 0 {
            return ret;
        }
        let mut sense: AtapiSense = core::mem::zeroed();
        #[repr(C)]
        union U {
            s: UFields,
            pkt: AcAtapiPacketData,
        }
        #[repr(C)]
        #[derive(Clone, Copy)]
        struct UFields {
            opcode: u8,
            lun: u8,
            padding: [u8; 2],
            len: u8,
            padding2: [u8; 7],
        }
        let mut u: U = core::mem::zeroed();
        u.s.opcode = 0x03;
        u.s.len = 0x12;
        u.s.lun = (*(atah as AcAtapiT)).ap_packet.u_b[1];
        let flag = (*atah).a_flag as i32;
        reg_write(0x16 << 16, ((flag & 2) ^ 2) as u16);
        reg_write(1 << 16, 0);
        let v3 = atapi_packet_send(0xB600_0000 as AcAtaReg, &mut u.pkt, flag);
        let mut ret = ret;
        if v3 < 0 {
            ret = v3;
        } else {
            let v4 = atapi_pio_read(
                0xB600_0000 as AcAtaReg,
                &mut sense as *mut AtapiSense as *mut u16,
                core::mem::size_of::<AtapiSense>() as i32,
                flag,
            );
            let v5 = v4;
            if v4 > 0 {
                let mut v6 = 0;
                if (flag & 2) != 0 {
                    while (alt_status_reg() & 0x81) == ATA_STAT_BUSY {
                        if SleepThread() != 0 {
                            v6 = -116;
                            break;
                        }
                    }
                } else {
                    let mut tmout = 99999;
                    while (status_reg() & 0x81) == ATA_STAT_BUSY {
                        if tmout < 0 {
                            v6 = -116;
                            break;
                        }
                        tmout -= 1;
                    }
                }
                if v6 < 0 {
                    printf(b"acata:C:io_done: TIMEDOUT\n\0".as_ptr());
                    v6 = -116;
                }
                ret = v5;
                if v6 < 0 {
                    ret = -116;
                }
            } else {
                ret = v4;
                if v4 == 0 {
                    ret = -5;
                }
            }
        }
        if ret > 0 {
            return -(((sense.s_key as i32) << 16)
                | ((sense.s_asc as i32) << 8)
                | sense.s_ascq as i32);
        }
        if ret == 0 {
            return -5;
        }
        ret
    }
}

/// `acAtapiSetup` (export 13).
#[no_mangle]
pub extern "C" fn acAtapiSetup(
    atapi: *mut AcAtapiData,
    done: Option<AcAtapiDone>,
    arg: *mut c_void,
    tmout: u32,
) -> AcAtapiT {
    unsafe {
        if !atapi.is_null() {
            (*atapi).ap_h.a_ops = ops_48();
            (*atapi).ap_h.a_arg = arg;
            (*atapi).ap_h.a_tmout = tmout;
            (*atapi).ap_h.a_state = 0;
            (*atapi).ap_h.a_flag = 0;
            (*atapi).ap_done = done;
        }
    }
    atapi
}

unsafe fn atapi_submit(
    atapi: AcAtapiT,
    flag: i32,
    pkt: *mut AcAtapiPacketData,
    buf: *mut c_void,
    size: i32,
    wakeup: unsafe extern "C" fn(i32) -> i32,
) -> i32 {
    let flag = flag | 8;
    if atapi.is_null() || pkt.is_null() {
        return -22;
    }
    (*atapi).ap_h.a_flag = flag as u16;
    (*atapi).ap_packet.u_w[0] = (*pkt).u_w[0];
    (*atapi).ap_packet.u_w[1] = (*pkt).u_w[1];
    (*atapi).ap_packet.u_w[2] = (*pkt).u_w[2];
    (*atapi).ap_h.a_buf = buf;
    (*atapi).ap_h.a_size = size as u32;
    ata_request(&mut (*atapi).ap_h, wakeup)
}

/// `acAtapiRequest` (export 14).
#[no_mangle]
pub extern "C" fn acAtapiRequest(
    atapi: AcAtapiT,
    flag: i32,
    pkt: *mut AcAtapiPacketData,
    buf: *mut c_void,
    size: i32,
) -> i32 {
    unsafe { atapi_submit(atapi, flag, pkt, buf, size, WakeupThread) }
}

/// `acAtapiRequestI` (export 15).
#[no_mangle]
pub extern "C" fn acAtapiRequestI(
    atapi: AcAtapiT,
    flag: i32,
    pkt: *mut AcAtapiPacketData,
    buf: *mut c_void,
    size: i32,
) -> i32 {
    unsafe { atapi_submit(atapi, flag, pkt, buf, size, iWakeupThread) }
}

/// `acAtapiStatus` (export 16).
#[no_mangle]
pub extern "C" fn acAtapiStatus(atapi: AcAtapiT) -> i32 {
    unsafe {
        if atapi.is_null() {
            return -22;
        }
        let state = (*atapi).ap_h.a_state as u32;
        if state.wrapping_sub(1) >= 0x7E {
            return 0;
        }
        if state != 1 {
            return 2;
        }
        1
    }
}
