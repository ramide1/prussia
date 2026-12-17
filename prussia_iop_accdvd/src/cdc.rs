//! `cdc.c`: the CD/DVD control core - request serialization, read and
//! stream pipelines, and the module lifecycle over acata/acd/cdfs.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, ClearEventFlag, CreateEventFlag, CreateSema, CpuResumeIntr, CpuSuspendIntr,
    DelayThread, DeleteEventFlag, DeleteSema, FreeSysMemory, GetThreadId, SetEventFlag,
    SignalSema, SleepThread, WaitEventFlag, WaitSema,
};
use prussia_iop_rt::imports::{acAtaModuleStart, acAtaModuleStatus, acAtaModuleStop, CdRMode, CdlFile};

use crate::acd::{
    acd_delay, acd_getdma, acd_getmedium, acd_getretry, acd_getspeed, acd_getstatus,
    acd_gettray, acd_ioctl, acd_read, acd_readcapacity, acd_readtoc, acd_ready, acd_seek,
    acd_setretry, acd_setspeed, acd_setup,
};
use crate::cddrv::{cddrv_module_start, cddrv_module_status, cddrv_module_stop};
use crate::cdfs::{
    cdfs_lookup, cdfs_module_start, cdfs_module_status, cdfs_module_stop, cdfs_recover,
    cdfs_umount,
};
use crate::types::*;

/// `Cdcc`: the CD/DVD control softc.
static mut CDCC: CdcSoftc = CdcSoftc::zeroed();

#[inline(never)]
pub fn cdcc() -> *mut CdcSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(CDCC))
}

/// `memset`.
unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

/// `memcpy` (C order, overlap-unsafe).
unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

/// `strlen`.
unsafe fn strlen(s: *const u8) -> usize {
    let mut n = 0;
    while *s.add(n) != 0 {
        n += 1;
    }
    n
}

/// `cdc_errno_set`: map a driver return to an errno.
unsafe fn cdc_errno_set(cdcc: *mut CdcSoftc, mut ret: i32) -> i32 {
    if ret != 0 {
        if ret >= 256 {
            if ret >> 16 == 6 {
                cdfs_umount();
                ret = 49;
            } else {
                let asc = ret & 0xFFFF;
                ret = 48;
                if asc == 8448 {
                    ret = 50;
                }
            }
        } else {
            ret = match ret {
                14 => 32,
                16 => 19,
                22 => 33,
                34 => 50,
                _ => 48,
            };
        }
    }
    (*cdcc).error = ret;
    ret
}

/// `cdc_eve_alloc`.
unsafe fn cdc_eve_alloc() -> i32 {
    let mut param = prussia_iop_kernel::eventflag::IopEvent {
        attr: 2,
        option: 0,
        bits: 0,
    };
    let ret = CreateEventFlag(&mut param as *mut _ as *mut c_void);
    if ret <= 0 {
        kprintf!(b"accdvd:cdc:eve_alloc: error %d\n\0", ret);
    }
    ret
}

/// `cdc_sem_alloc`.
unsafe fn cdc_sem_alloc() -> i32 {
    let mut param = prussia_iop_kernel::sema::IopSema {
        attr: 0,
        option: 0,
        initial: 1,
        max: 1,
    };
    let ret = CreateSema(&mut param as *mut _ as *const c_void);
    if ret <= 0 {
        kprintf!(b"accdvd:cdc:sem_alloc: error %d\n\0", ret);
    }
    ret
}

/// `cdc_unlock`: publish the result of one request and release the lock.
unsafe fn cdc_unlock(cdcc: *mut CdcSoftc, ret: i32, fno: AcCdvdsifId) -> i32 {
    let lockid = (*cdcc).lockid;
    if fno != 0 {
        let mut v6 = 0;
        if ret < 0 {
            v6 = -ret;
        }
        cdc_errno_set(cdcc, v6);
        let eveid = (*cdcc).syncid;
        (*cdcc).stat = 0;
        (*cdcc).fno = AC_CDVDSIF_ID_NOP;
        if eveid > 0 {
            SetEventFlag(eveid, 3);
        }
    }
    if lockid > 0 {
        SignalSema(lockid);
    }
    ((!ret) as u32 >> 31) as i32
}

/// `cdc_getfno`.
#[no_mangle]
pub extern "C" fn cdc_getfno() -> i32 {
    unsafe { (*cdcc()).fno }
}

/// `cdc_geterrno`.
#[no_mangle]
pub extern "C" fn cdc_geterrno() -> i32 {
    unsafe { (*cdcc()).error }
}

/// `cdc_seterrno`.
#[no_mangle]
pub extern "C" fn cdc_seterrno(ret: i32) -> i32 {
    unsafe {
        (*cdcc()).error = ret;
    }
    0
}

/// `cdc_done`: acd completion for a command.
extern "C" fn cdc_done(_acd: *mut Acd, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut CdcSoftc;
        let mut v3 = 0;
        if ret < 0 {
            v3 = -ret;
        }
        cdc_errno_set(arg, v3);
        let done = (*arg).done;
        (*arg).done = None;
        if let Some(done) = done {
            let type_ = match (*arg).fno {
                AC_CDVDSIF_ID_PAUSE => 7,
                AC_CDVDSIF_ID_READ => 1,
                AC_CDVDSIF_ID_SEEK => 4,
                AC_CDVDSIF_ID_STANDBY => 5,
                AC_CDVDSIF_ID_STOP => 6,
                _ => 0,
            };
            done(type_);
        }
        let eveid = (*arg).syncid;
        (*arg).stat = 0;
        (*arg).fno = AC_CDVDSIF_ID_NOP;
        if eveid > 0 {
            SetEventFlag(eveid, 3);
        }
    }
}

/// `cdc_sync`.
#[no_mangle]
pub extern "C" fn cdc_sync(nonblocking: i32) -> i32 {
    unsafe {
        let cdcc = cdcc();
        if (*cdcc).fno == 0 {
            return 0;
        }
        if nonblocking > 0 {
            return 1;
        }
        let mut bits: u32 = 1;
        if nonblocking < 0 {
            bits = 3;
        }
        if (*cdcc).syncid > 0 {
            WaitEventFlag((*cdcc).syncid, bits, 1, &mut bits);
        }
        (((bits & 0xFF) ^ 1) & 1) as i32
    }
}

/// `cdc_ready`: wait for a disc and read its size.
#[no_mangle]
pub extern "C" fn cdc_ready(nonblocking: i32) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut acd_data = Acd::zeroed();
        let acd = acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
        (*cdcc).error = 0;
        let mut ret = -1;
        while ret < 0 {
            ret = acd_ready(acd);
            let mut delay = -1;
            if ret >= 0 {
                let mut v4 = acd_readcapacity();
                if v4 < 0 {
                    v4 = 0;
                }
                (*cdcc).cdsize = v4 as u32;
                ret = 2;
            } else if ret < -255 {
                let asc = (-(ret & 0xFFFF)) as u16 as i32;
                if (-ret) >> 16 != 6 {
                    if asc != 0x401 {
                        if asc == 0x3A00 {
                            (*cdcc).cdsize = 0;
                            ret = 2;
                        }
                    } else {
                        delay = 1_000_000;
                    }
                } else {
                    delay = 0;
                    if asc == 10496 {
                        delay = acd_delay();
                    }
                }
            } else if ret == -116 {
                delay = 1_000_000;
            } else {
                ret = 6;
            }
            if nonblocking != 0 {
                break;
            }
            if delay > 0 {
                DelayThread(delay as u32);
            }
        }
        if ret == 2 {
            let mut acd_data_v8 = Acd::zeroed();
            acd_getmedium(acd_setup(&mut acd_data_v8, None, core::ptr::null_mut(), 5_000_000));
            (*cdcc).tray = acd_gettray() as u16;
        }
        ret
    }
}

/// `cdc_medium`.
#[no_mangle]
pub extern "C" fn cdc_medium() -> i32 {
    unsafe {
        let mut acd_data = Acd::zeroed();
        let v0 = acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
        let v1 = acd_getmedium(v0);
        let ret = v1;
        let mut v3 = 0;
        if v1 < 0 {
            v3 = -v1;
        }
        cdc_errno_set(cdcc(), v3);
        match ret {
            1 | 5 | 33 | 37 => 18,
            2 | 6 | 34 | 38 => 253,
            3 | 7 | 35 | 39 => 19,
            65 | 69 => 20,
            112 | 113 => 0,
            _ => 255,
        }
    }
}

/// `cdc_error`.
#[no_mangle]
pub extern "C" fn cdc_error() -> i32 {
    unsafe { (*cdcc()).error }
}

/// `cdc_stat`.
#[no_mangle]
pub extern "C" fn cdc_stat() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut ret = acd_getmedium(core::ptr::null_mut());
        let mut acd_data = Acd::zeroed();
        acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
        if ret == -61 {
            ret = acd_getmedium(&mut acd_data);
        }
        if ret == 113 {
            return 1;
        }
        if (*cdcc).stat != 0 {
            return (*cdcc).stat as i32;
        }
        let v2 = acd_getstatus();
        if v2 < 0 {
            return 32;
        }
        if v2 != 0 {
            2
        } else {
            0
        }
    }
}

/// `cdc_readtoc`.
#[no_mangle]
pub extern "C" fn cdc_readtoc(toc: *mut u8, xfer: Option<CdcXfer>) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let ret;
        if (*cdcc).lockid != 0 {
            ret = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        } else {
            ret = 17;
        }
        if ret != 0 {
            (*cdcc).error = ret;
            return 0;
        }
        let mut v7 = -16;
        if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
            v7 = 6;
            (*cdcc).fno = AC_CDVDSIF_ID_READTOC;
            (*cdcc).stat = 6;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
            }
        }
        let mut ret_v3 = v7;
        if v7 > 0 {
            let mut acd_data = Acd::zeroed();
            ret_v3 = acd_readtoc(
                acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000),
                (*cdcc).buf as *mut c_void,
                1024,
            );
            if ret_v3 > 0 {
                if ret_v3 < 1024 {
                    memset((*cdcc).buf.add(ret_v3 as usize), 0, 1024 - ret_v3 as usize);
                }
                if let Some(xfer) = xfer {
                    ret_v3 = xfer(toc as *mut c_void, (*cdcc).buf as *mut c_void, 1024, CDC_XFER_OUT);
                }
            }
        }
        cdc_unlock(cdcc, ret_v3, AC_CDVDSIF_ID_READTOC)
    }
}

/// `cdc_lookup`: search `name` on the disc and fill `fp`.
#[no_mangle]
pub extern "C" fn cdc_lookup(
    fp: *mut CdlFile,
    name: *const u8,
    namlen: i32,
    xfer: Option<CdcXfer>,
) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let ret;
        if (*cdcc).lockid != 0 {
            ret = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        } else {
            ret = 17;
        }
        if ret != 0 {
            (*cdcc).error = ret;
            return 0;
        }
        let mut ret_v2 = -16;
        let mut ret_v3;
        if (*cdcc).fno != 0 {
            ret_v3 = ret_v2;
        } else {
            ret_v2 = 12;
            ret_v3 = 12;
            (*cdcc).fno = AC_CDVDSIF_ID_LOOKUP;
            (*cdcc).stat = 0;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
                ret_v3 = ret_v2;
            }
        }
        let mut name = name;
        if ret_v3 > 0 {
            ret_v3 = 0;
            if let Some(xfer) = xfer {
                ret_v3 = xfer(
                    (*cdcc).buf as *mut c_void,
                    (name as usize - (name as usize & 0xF)) as *mut c_void,
                    (((name as usize & 0xF) + namlen as usize + 0xF) & 0xFFFF_FFF0) as i32,
                    CDC_XFER_IN,
                );
                name = (*cdcc).buf.add(name as usize & 0xF);
            }
            while ret_v3 > 0 {
                let mut dirent = CdfsDirent::zeroed();
                let ret_v4 = cdfs_lookup(&mut dirent, name, namlen);
                if ret_v4 >= 0 {
                    let d_namlen = dirent.d_namlen as usize;
                    core::ptr::copy_nonoverlapping(
                        &dirent.d_time as *const CdfsTime as *const u8,
                        (*fp).date.as_mut_ptr(),
                        4,
                    );
                    core::ptr::copy_nonoverlapping(
                        &dirent.d_time.t_day as *const u8,
                        (*fp).date.as_mut_ptr().add(4),
                        4,
                    );
                    (*fp).lsn = dirent.d_lsn;
                    (*fp).size = dirent.d_size;
                    *(*fp).name.as_mut_ptr().add(d_namlen) = 59;
                    *(*fp).name.as_mut_ptr().add(d_namlen + 1) = ((dirent.d_vol & 0xFF) + 48) as u8;
                    *(*fp).name.as_mut_ptr().add(d_namlen + 2) = 0;
                    memcpy((*fp).name.as_mut_ptr(), dirent.d_name.as_ptr(), d_namlen);
                    ret_v3 = 0;
                } else {
                    ret_v3 = cdfs_recover(ret_v4);
                }
            }
        }
        cdc_unlock(cdcc, ret_v3, AC_CDVDSIF_ID_LOOKUP)
    }
}

/// `cdc_seek`.
#[no_mangle]
pub extern "C" fn cdc_seek(lsn: u32, done: Option<CdcDone>) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut fno = AC_CDVDSIF_ID_SEEK;
        let v5;
        if (*cdcc).lockid != 0 {
            v5 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        } else {
            v5 = 17;
        }
        if v5 != 0 {
            (*cdcc).error = v5;
            return 0;
        }
        let mut v8 = -16;
        if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
            v8 = 13;
            (*cdcc).fno = AC_CDVDSIF_ID_SEEK;
            (*cdcc).stat = 18;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
            }
        }
        let mut ret_v4 = v8;
        if v8 <= 0 {
            fno = AC_CDVDSIF_ID_NOP;
        } else if lsn < (*cdcc).cdsize {
            (*cdcc).done = done;
            ret_v4 = acd_seek(
                acd_setup(&mut (*cdcc).acd, Some(cdc_done), cdcc as *mut c_void, -5_000_000),
                lsn,
            );
            if ret_v4 >= 0 {
                fno = AC_CDVDSIF_ID_NOP;
            }
        } else {
            ret_v4 = 0;
        }
        cdc_unlock(cdcc, ret_v4, fno)
    }
}

/// `cdc_ioctl`: start/stop/pause/standby requests.
unsafe fn cdc_ioctl(fno: AcCdvdsifId, state: i32, tmout: i32, done: Option<CdcDone>) -> i32 {
    let cdcc = cdcc();
    let ret;
    if (*cdcc).lockid != 0 {
        ret = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
    } else {
        ret = 17;
    }
    if ret != 0 {
        (*cdcc).error = ret;
        return 0;
    }
    let ret_v2;
    if state == 4 {
        ret_v2 = 0;
    } else if state >= 5 {
        if state == 6 {
            ret_v2 = 1;
        } else {
            ret_v2 = if state == 16 { 18 } else { 10 };
        }
    } else {
        ret_v2 = if state == 1 { 2 } else { 10 };
    }
    let mut fno = fno;
    let mut v12;
    if fno != 0 {
        v12 = -16;
        if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
            v12 = fno;
            (*cdcc).fno = fno;
            (*cdcc).stat = ret_v2 as u16;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
            }
        }
    } else {
        (*cdcc).stat = 0;
        (*cdcc).fno = AC_CDVDSIF_ID_NOP;
        if (*cdcc).syncid > 0 {
            SetEventFlag((*cdcc).syncid, 3);
        }
        v12 = AC_CDVDSIF_ID_NOP;
    }
    let mut ret_v4 = v12;
    if v12 < AC_CDVDSIF_ID_NOP {
        fno = AC_CDVDSIF_ID_NOP;
    } else {
        (*cdcc).done = done;
        ret_v4 = acd_ioctl(
            acd_setup(&mut (*cdcc).acd, Some(cdc_done), cdcc as *mut c_void, tmout),
            state,
        );
        if ret_v4 >= 0 {
            fno = AC_CDVDSIF_ID_NOP;
        }
    }
    cdc_unlock(cdcc, ret_v4, fno)
}

/// `cdc_pause`.
#[no_mangle]
pub extern "C" fn cdc_pause(done: Option<CdcDone>) -> i32 {
    unsafe { cdc_ioctl(AC_CDVDSIF_ID_PAUSE, 1, -5_000_000, done) }
}

/// `cdc_standby`.
#[no_mangle]
pub extern "C" fn cdc_standby(done: Option<CdcDone>) -> i32 {
    unsafe { cdc_ioctl(AC_CDVDSIF_ID_STANDBY, 17, -5_000_000, done) }
}

/// `cdc_stop`.
#[no_mangle]
pub extern "C" fn cdc_stop(done: Option<CdcDone>) -> i32 {
    unsafe { cdc_ioctl(AC_CDVDSIF_ID_STOP, 4, -5_000_000, done) }
}

/// `cdc_tray`.
#[no_mangle]
pub extern "C" fn cdc_tray(mode: i32, traycnt: *mut u32) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let tray = (*cdcc).tray;
        let v5;
        if mode == 2 {
            let mut v10 = Acd::zeroed();
            acd_getmedium(acd_setup(&mut v10, None, core::ptr::null_mut(), 5_000_000));
            v5 = 1;
        } else {
            let ret = if mode != 0 { 131 } else { 134 };
            v5 = cdc_ioctl(AC_CDVDSIF_ID_TRAY, ret, 5_000_000, None);
        }
        let v8 = acd_gettray();
        (*cdcc).tray = v8 as u16;
        *traycnt = (tray != v8 as u16) as u32;
        v5
    }
}

/// `cdc_getpos`.
#[no_mangle]
pub extern "C" fn cdc_getpos() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v0 = 17;
        if (*cdcc).lockid != 0 {
            v0 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v0 != 0 {
            (*cdcc).error = v0;
            return 0;
        }
        let ret;
        if (*cdcc).fno != 0 {
            if (*cdcc).fno == AC_CDVDSIF_ID_READ {
                ret = (*cdcc).rd.pos << 11;
            } else {
                (*cdcc).error = 19;
                ret = 0;
            }
        } else {
            ret = 0;
        }
        if (*cdcc).lockid > 0 {
            SignalSema((*cdcc).lockid);
        }
        ret
    }
}

/// `cdc_rmode`: apply the EE read mode (speed and retry count).
unsafe fn cdc_rmode(cdcc: *mut CdcSoftc, mode: *const CdRMode) -> i32 {
    let spindlctrl = (*mode).spindlctrl as i32;
    let mut acd_data = Acd::zeroed();
    let v5 = acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
    let mut speed = (*cdcc).rd.maxspeed as i32;
    let acd = v5;
    let mut v8 = 0;
    if (*cdcc).rd.maxspeed == 0 {
        v8 = acd_getspeed(v5, 1);
        speed = v8;
    }
    if v8 >= 0 {
        (*cdcc).rd.maxspeed = v8 as u16;
        if spindlctrl == 1 {
            let v9 = 3 * (speed - 1);
            speed = v9 >> 2;
            if v9 < 0 {
                speed = (v9 + 3) >> 2;
            }
        }
        if acd_setspeed(acd, speed) >= 0 {
            (*cdcc).rd.spindle = spindlctrl as i16;
        }
    }
    let mut trycount = (*mode).trycount as i32 - 1;
    let mut acd_data_v7 = Acd::zeroed();
    let acd_v7 = acd_setup(&mut acd_data_v7, None, core::ptr::null_mut(), 5_000_000);
    if trycount < 0 {
        trycount = 254;
    }
    while acd_setretry(acd_v7, trycount) == -61 && acd_getretry(acd_v7) >= 0 {}
    0
}

/// `cdc_read_done`: completion of a disc read.
extern "C" fn cdc_read_done(acd: *mut Acd, arg: *mut c_void, mut ret: i32) {
    unsafe {
        let arg = arg as *mut CdcSoftc;
        let mut npos = 0;
        let mut buf_v9: *mut u8 = core::ptr::null_mut();
        let mut rlen = 0;
        if ret >= 0 {
            let cpos = (*arg).rd.pos;
            let size = (*arg).rd.size;
            let xfer = (*arg).rd.xfer;
            npos = cpos + ret;
            let mut xlen = size - cpos;
            let mut buf = (*arg).rd.buf.add(2048 * cpos as usize);
            let bsize = (*arg).rd.bsize;
            rlen = size - (cpos + ret);
            if size < cpos + ret {
                npos = (*arg).rd.size;
            }
            if bsize < rlen {
                rlen = bsize;
            }
            if bsize < xlen {
                xlen = bsize;
            }
            (*arg).rd.pos = npos;
            if let Some(xfer) = xfer {
                let size_v10 = buf;
                let cpos_v11 = bsize << 11;
                let mut src = (*arg).buf;
                let bsize_v13 = (*arg).rd.bank;
                buf_v9 = src.add(cpos_v11 as usize);
                if bsize_v13 != 0 {
                    src = src.add(cpos_v11 as usize);
                    buf_v9 = (*arg).buf;
                }
                (*arg).rd.bank = bsize_v13 ^ 1;
                ret = xfer(size_v10 as *mut c_void, src as *mut c_void, xlen << 11, CDC_XFER_OUT);
            } else {
                buf_v9 = buf.add(2048 * ret as usize);
            }
        }
        if ret >= 0 {
            ret = npos;
            if rlen != 0 {
                let size_v14 = (*arg).syncid;
                if size_v14 > 0 {
                    SetEventFlag(size_v14, 2);
                }
                ret = acd_read(acd, (*arg).rd.lsn.wrapping_add(npos as u32), buf_v9 as *mut c_void, rlen);
            }
        }
        if ret >= 0 {
            if rlen != 0 {
                let size_v15 = (*arg).syncid;
                if size_v15 > 0 {
                    ClearEventFlag(size_v15, 0xFFFF_FFFD);
                }
                return;
            }
        }
        cdc_done(acd, arg as *mut c_void, ret);
    }
}

/// `cdc_read`.
#[no_mangle]
pub extern "C" fn cdc_read(
    lsn: u32,
    buf: *mut c_void,
    sectors: i32,
    mode: *const CdRMode,
    xfer: Option<CdcXfer>,
    done: Option<CdcDone>,
) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut sectors = sectors;
        let mut buf = buf;
        let mut fno = AC_CDVDSIF_ID_READ;
        let v11;
        if (*cdcc).lockid != 0 {
            v11 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        } else {
            v11 = 17;
        }
        if v11 != 0 {
            (*cdcc).error = v11;
            return 0;
        }
        let mut v14 = -16;
        if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
            v14 = 9;
            (*cdcc).fno = AC_CDVDSIF_ID_READ;
            (*cdcc).stat = 6;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
            }
        }
        let mut ret_v4 = v14;
        if v14 <= 0 {
            fno = AC_CDVDSIF_ID_NOP;
            return cdc_unlock(cdcc, ret_v4, fno);
        }
        let mut n = 16u32;
        if lsn >= (*cdcc).cdsize {
            ret_v4 = -34;
        } else {
            if lsn.wrapping_add(sectors as u32) >= (*cdcc).cdsize {
                sectors = (*cdcc).cdsize.wrapping_sub(lsn) as i32;
            }
            (*cdcc).rd.buf = buf as *mut u8;
            (*cdcc).done = done;
            (*cdcc).rd.size = sectors;
            (*cdcc).rd.bsize = 16;
            (*cdcc).rd.lsn = lsn;
            (*cdcc).rd.xfer = xfer;
            (*cdcc).rd.pos = 0;
            (*cdcc).rd.bank = 0;
            if xfer.is_some() {
                buf = (*cdcc).buf as *mut c_void;
            }
            if (sectors as u32) < 0x10 {
                n = sectors as u32;
            }
            ret_v4 = cdc_rmode(cdcc, mode);
            if ret_v4 < 0 {
                return cdc_unlock(cdcc, ret_v4, fno);
            }
            ret_v4 = acd_read(
                acd_setup(&mut (*cdcc).acd, Some(cdc_read_done), cdcc as *mut c_void, -5_000_000),
                lsn,
                buf,
                n as i32,
            );
            if ret_v4 >= 0 {
                fno = AC_CDVDSIF_ID_NOP;
            }
        }
        cdc_unlock(cdcc, ret_v4, fno)
    }
}

/// `cdc_xfer`.
#[no_mangle]
pub extern "C" fn cdc_xfer(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32 {
    if dir != 0 {
        unsafe {
            memcpy(dst as *mut u8, src as *const u8, len as usize);
        }
    }
    len
}

/// `cdc_unlocks`: release the lock for stream requests.
unsafe fn cdc_unlocks(cdcc: *mut CdcSoftc, ret: i32, fno: AcCdvdsifId) -> i32 {
    let lockid = (*cdcc).lockid;
    if ret < 0 {
        cdc_errno_set(cdcc, -ret);
    }
    if (*cdcc).fno == fno {
        let eveid = (*cdcc).syncid;
        (*cdcc).fno = AC_CDVDSIF_ID_NOP;
        if eveid > 0 {
            SetEventFlag(eveid, 3);
        }
    }
    if lockid > 0 {
        SignalSema(lockid);
    }
    (ret >= 0) as i32
}

/// `cdc_stream_done`: completion of one stream read.
extern "C" fn cdc_stream_done(acd: *mut Acd, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut CdcSoftc;
        let mut flg = 0;
        let mut v4 = ret;
        let mut v21 = 0;
        if ret <= 0 {
            (*arg).st.flag = 0;
            (*arg).fno = AC_CDVDSIF_ID_NOP;
            v21 = 0;
            flg = 1;
        } else {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let mut flag = (*arg).st.flag;
            let mut tail = (*arg).st.tail;
            let size = (*arg).st.size;
            let bsize = (*arg).st.bsize;
            let cdsize = (*arg).cdsize;
            let mut head = (*arg).st.head + v4;
            if head >= size {
                head = 0;
            }
            let mut lsn = (*arg).st.lsn.wrapping_add(v4 as u32);
            if (flag & 0x10) != 0 {
                head = 0;
                tail = 0;
                lsn = (*arg).st.reqlsn;
                flag = (flag | 0x14) ^ 0x14;
                (*arg).st.tail = 0;
            } else if head == tail {
                flag = (flag | 6) ^ 2;
            }
            let mut xlen = tail - head;
            if head >= tail {
                xlen = size - head;
            }
            let mut v15 = lsn.wrapping_add(xlen as u32);
            if bsize < xlen {
                xlen = bsize;
                v15 = lsn.wrapping_add(bsize as u32);
            }
            if v15 >= cdsize {
                xlen = cdsize.wrapping_sub(lsn) as i32;
            }
            let buf = (*arg).st.buf.add(2048 * head as usize);
            let size_v12 = flag & 0x28;
            if size_v12 == 32 {
                (*arg).st.flag = flag & !2;
            } else if if (flag & 0x28) >= 0x21 {
                size_v12 != 40
            } else {
                size_v12 != 8
            } {
                (*arg).st.flag = flag;
            } else {
                (*arg).st.flag = flag & 4;
            }
            (*arg).st.head = head;
            (*arg).st.lsn = lsn;
            CpuResumeIntr(state);
            if (flag & 8) != 0 {
                (*arg).fno = AC_CDVDSIF_ID_NOP;
                v4 = 0;
                v21 = 0;
                flg = 1;
            } else {
                v4 = 0;
                if (flag & 0x20) != 0 {
                    v21 = 0;
                    flg = 1;
                } else {
                    v4 = -34;
                    if xlen == 0 {
                        v21 = 0;
                        flg = 1;
                    } else {
                        let eveid = (*arg).syncid;
                        if eveid > 0 {
                            SetEventFlag((*arg).syncid, 3);
                        }
                        if (flag & 4) == 0 {
                            if eveid > 0 {
                                ClearEventFlag(eveid, 0);
                            }
                            v4 = acd_read(acd, lsn, buf as *mut c_void, xlen);
                            if v4 < 0 {
                                v21 = 0;
                                flg = 1;
                            }
                        }
                    }
                }
            }
        }
        if flg != 0 {
            if v4 < 0 {
                v21 = -v4;
            }
            cdc_errno_set(arg, v21);
            let eveid_v17 = (*arg).syncid;
            if eveid_v17 > 0 {
                SetEventFlag(eveid_v17, 3);
            }
        }
    }
}

/// `cdc_stream`: refill the stream ring from the disc.
unsafe fn cdc_stream(cdcc: *mut CdcSoftc) -> i32 {
    if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
        return -16;
    }
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let head = (*cdcc).st.head;
    let tail = (*cdcc).st.tail;
    let mut xlen = tail - head;
    if head >= tail {
        xlen = (*cdcc).st.size - head;
    }
    let mut flag = (*cdcc).st.flag;
    if (*cdcc).st.bsize < xlen {
        xlen = (*cdcc).st.bsize;
    }
    let buf = (*cdcc).st.buf.add(2048 * head as usize);
    if (flag & 6) != 0 || (flag & 0x28) != 0 || (flag & 1) == 0 {
        xlen = 0;
    }
    let mut lsn = 0;
    if xlen != 0 {
        flag |= 2;
        let head_v7 = (*cdcc).cdsize;
        if (flag & 0x10) != 0 {
            lsn = (*cdcc).st.reqlsn;
            flag ^= 0x10;
            (*cdcc).st.tail = 0;
            (*cdcc).st.head = 0;
            (*cdcc).st.lsn = lsn;
        } else {
            lsn = (*cdcc).st.lsn;
        }
        if lsn.wrapping_add(xlen as u32) >= head_v7 {
            xlen = head_v7.wrapping_sub(lsn) as i32;
            if head_v7 == lsn {
                flag ^= 2;
            }
        }
    }
    (*cdcc).st.flag = flag;
    CpuResumeIntr(state);
    if xlen == 0 {
        return 0;
    }
    let tail_v9 = (*cdcc).syncid;
    if tail_v9 > 0 {
        ClearEventFlag(tail_v9, 0);
    }
    let ret_v10 = acd_setup(
        &mut (*cdcc).acd,
        Some(cdc_stream_done),
        cdcc as *mut c_void,
        -5_000_000,
    );
    let ret = acd_read(ret_v10, lsn, buf as *mut c_void, xlen);
    if ret < 0 {
        (*cdcc).st.flag = 0;
    }
    ret
}

/// `cdc_reads`: stream read into an EE buffer.
#[no_mangle]
pub extern "C" fn cdc_reads(
    buf: *mut c_void,
    sectors: i32,
    mode: i32,
    errp: *mut i32,
    xfer: Option<CdcXfer>,
) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v5 = sectors;
        let mut dst = buf as *mut u8;
        while v5 > 0 {
            let mut v6 = 17;
            if (*cdcc).lockid != 0 {
                let v7 = WaitSema((*cdcc).lockid);
                v6 = 0;
                if v7 != 0 {
                    v6 = 19;
                }
            }
            if v6 != 0 {
                (*cdcc).error = v6;
                break;
            }
            let mut ret = 27;
            if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
                ret = -16;
                if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                    ret = 19;
                    (*cdcc).fno = AC_CDVDSIF_ID_READS;
                    if (*cdcc).syncid > 0 {
                        ClearEventFlag((*cdcc).syncid, 0);
                    }
                }
            }
            let mut len = v5;
            let mut rlen_v23;
            if ret <= 0 {
                rlen_v23 = 0;
                kprintf!(b"accdvd:cdc:reads: ACTIVE\n\0");
            } else {
                let v11 = dst;
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                let mut rlen = (*cdcc).st.tail;
                let ret_v8 = (*cdcc).st.flag;
                let head = (*cdcc).st.head;
                let rlen_v10 = (*cdcc).st.lsn >= (*cdcc).cdsize;
                CpuResumeIntr(state);
                if (ret_v8 & 0x10) != 0 {
                    ret = 0;
                }
                if (ret_v8 & 4) == 0 && head == rlen {
                    let mut v17 = 0;
                    if rlen_v10 {
                        v17 = -34;
                    }
                    ret = v17;
                } else {
                    let mut flg = 1;
                    let mut rlen_v13 = 0;
                    if rlen >= head {
                        let mut xlen = (*cdcc).st.size - rlen;
                        let tmp = v11;
                        if v5 < (*cdcc).st.size - rlen {
                            xlen = v5;
                        }
                        len = v5 - xlen;
                        dst = v11.add(2048 * xlen as usize);
                        rlen_v13 = xlen;
                        let mut v21 = xlen;
                        if xlen != 0 {
                            v21 = xfer.unwrap()(
                                tmp as *mut c_void,
                                (*cdcc).st.buf.add(2048 * rlen as usize) as *mut c_void,
                                xlen * 2048,
                                CDC_XFER_OUT,
                            );
                            if v21 >= 0 {
                                let mut state_2: i32 = 0;
                                CpuSuspendIntr(&mut state_2);
                                let mut ret_v17 = rlen + rlen_v13;
                                if rlen + rlen_v13 >= (*cdcc).st.size {
                                    ret_v17 = 0;
                                }
                                (*cdcc).st.tail = ret_v17;
                                (*cdcc).st.flag &= !4;
                                CpuResumeIntr(state_2);
                                v21 = ret_v17;
                            }
                        }
                        rlen = v21;
                        if rlen < 0 {
                            ret = rlen;
                            flg = 0;
                        }
                    }
                    if rlen < head {
                        let mut xlen_v20 = head - rlen;
                        ret = head - rlen;
                        if len < head - rlen {
                            xlen_v20 = len;
                            ret = len;
                        }
                        rlen_v13 += xlen_v20;
                        let mut rlen_v22 = 0;
                        if ret != 0 {
                            let ret_v21 = xfer.unwrap()(
                                dst as *mut c_void,
                                (*cdcc).st.buf.add(2048 * rlen as usize) as *mut c_void,
                                ret << 11,
                                CDC_XFER_OUT,
                            );
                            if ret_v21 >= 0 {
                                let mut state_3: i32 = 0;
                                CpuSuspendIntr(&mut state_3);
                                ret += rlen;
                                if ret >= (*cdcc).st.size {
                                    ret = 0;
                                }
                                (*cdcc).st.tail = ret;
                                (*cdcc).st.flag &= !4;
                                CpuResumeIntr(state_3);
                                rlen_v22 = ret;
                            }
                            ret = ret_v21;
                        } else {
                            rlen_v22 = ret;
                        }
                        if rlen_v22 < 0 {
                            flg = 0;
                        }
                    }
                    if flg != 0 {
                        ret = rlen_v13;
                        if rlen_v13 > 0 && xfer.is_some() {
                            xfer.unwrap()(
                                core::ptr::null_mut(),
                                core::ptr::null_mut(),
                                0,
                                CDC_XFER_SYNC,
                            );
                        }
                    }
                }
                rlen_v23 = ret;
                if ret < 0 {
                    rlen_v23 = 0;
                    kprintf!(b"accdvd:cdc:reads: READ\n\0");
                } else {
                    v5 -= ret;
                    dst = dst.add(2048 * ret as usize);
                    ret = cdc_stream(cdcc);
                }
            }
            cdc_unlocks(cdcc, ret, AC_CDVDSIF_ID_READS);
            if ret < 0 {
                break;
            }
            if rlen_v23 <= 0 {
                if mode == 0 {
                    break;
                }
                let mut v33: u32 = 1;
                if (*cdcc).syncid > 0 {
                    WaitEventFlag((*cdcc).syncid, 1, 1, &mut v33);
                }
            }
        }
        *errp = (*cdcc).error;
        sectors - v5
    }
}

/// `cdc_starts`: start streaming.
#[no_mangle]
pub extern "C" fn cdc_starts(lsn: u32, mode: *const CdRMode) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v4 = 17;
        if (*cdcc).lockid != 0 {
            v4 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v4 != 0 {
            (*cdcc).error = v4;
            return 0;
        }
        let mut v7 = 27;
        if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
            v7 = -16;
            if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                v7 = 21;
                (*cdcc).fno = AC_CDVDSIF_ID_STARTS;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                }
            }
        }
        let mut ret = v7;
        if v7 > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let mut flag = (*cdcc).st.flag;
            if ((*cdcc).st.flag & 2) != 0 {
                (*cdcc).st.reqlsn = lsn;
                (*cdcc).st.flag |= 0x10;
            } else {
                flag = 0;
                (*cdcc).st.flag = 1;
                (*cdcc).st.lsn = lsn;
            }
            CpuResumeIntr(state);
            if flag == 0 {
                let flag_v5 = (*cdcc).fno;
                (*cdcc).fno = AC_CDVDSIF_ID_STREAM;
                ret = cdc_rmode(cdcc, mode);
                if ret < 0 {
                    (*cdcc).fno = flag_v5;
                } else {
                    ret = cdc_stream(cdcc);
                    if ret < 0 {
                        (*cdcc).fno = flag_v5;
                    }
                }
            }
        }
        cdc_unlocks(cdcc, ret, AC_CDVDSIF_ID_STARTS)
    }
}

/// `cdc_stops`: stop streaming.
#[no_mangle]
pub extern "C" fn cdc_stops() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v0 = 17;
        if (*cdcc).lockid != 0 {
            v0 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v0 != 0 {
            (*cdcc).error = v0;
            return 0;
        }
        let mut sync = 27;
        if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
            sync = -16;
            if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                sync = 23;
                (*cdcc).fno = AC_CDVDSIF_ID_STOPS;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                }
            }
        }
        let ret = sync;
        let mut sync_v5 = 0;
        if sync > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            sync_v5 = (*cdcc).st.flag | 8;
            if ((*cdcc).st.flag & 2) == 0 {
                (*cdcc).fno = AC_CDVDSIF_ID_STOPS;
                sync_v5 = 0;
            }
            (*cdcc).st.flag = sync_v5;
            CpuResumeIntr(state);
        }
        let ret_v6 = cdc_unlocks(cdcc, ret, AC_CDVDSIF_ID_STOPS);
        if sync_v5 != 0 {
            let mut pattern: u32 = 1;
            if (*cdcc).syncid > 0 {
                WaitEventFlag((*cdcc).syncid, 1, 1, &mut pattern);
            }
        }
        ret_v6
    }
}

/// `cdc_pauses`: pause streaming.
#[no_mangle]
pub extern "C" fn cdc_pauses() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v0 = 17;
        if (*cdcc).lockid != 0 {
            v0 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v0 != 0 {
            (*cdcc).error = v0;
            return 0;
        }
        let mut sync = 27;
        if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
            sync = -16;
            if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                sync = 24;
                (*cdcc).fno = AC_CDVDSIF_ID_PAUSES;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                }
            }
        }
        let ret = sync;
        let mut sync_v5 = 0;
        if sync > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let mut sync_v6 = (*cdcc).st.flag;
            if ((*cdcc).st.flag & 2) != 0 {
                sync_v6 = (*cdcc).st.flag | 0x20;
                (*cdcc).st.flag |= 0x20;
            }
            sync_v5 = sync_v6 & 2;
            CpuResumeIntr(state);
        }
        let ret_v7 = cdc_unlocks(cdcc, ret, AC_CDVDSIF_ID_PAUSES);
        if sync_v5 != 0 {
            let mut pattern: u32 = 1;
            if (*cdcc).syncid > 0 {
                WaitEventFlag((*cdcc).syncid, 1, 1, &mut pattern);
            }
        }
        ret_v7
    }
}

/// `cdc_resumes`: resume streaming.
#[no_mangle]
pub extern "C" fn cdc_resumes() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v0 = 17;
        if (*cdcc).lockid != 0 {
            v0 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v0 != 0 {
            (*cdcc).error = v0;
            return 0;
        }
        let mut ret_v2 = 27;
        let mut ret_v3;
        if (*cdcc).fno == AC_CDVDSIF_ID_STREAM {
            ret_v3 = ret_v2;
        } else {
            ret_v2 = -16;
            if (*cdcc).fno != 0 {
                ret_v3 = ret_v2;
            } else {
                ret_v2 = 25;
                ret_v3 = 25;
                (*cdcc).fno = AC_CDVDSIF_ID_RESUMES;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                    ret_v3 = ret_v2;
                }
            }
        }
        if ret_v3 > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let flag = (*cdcc).st.flag;
            if ((*cdcc).st.flag & 2) == 0 && ((*cdcc).st.flag & 0x20) != 0 {
                (*cdcc).st.flag ^= 0x20;
            }
            CpuResumeIntr(state);
            ret_v3 = 0;
            if (flag & 0x20) != 0 {
                ret_v3 = cdc_stream(cdcc);
            }
        }
        cdc_unlocks(cdcc, ret_v3, AC_CDVDSIF_ID_RESUMES)
    }
}

/// `cdc_inits`: set up the stream ring.
#[no_mangle]
pub extern "C" fn cdc_inits(buf: *mut c_void, size: u32, bsize: u32) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let v9;
        if (*cdcc).lockid != 0 {
            v9 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        } else {
            v9 = 17;
        }
        if v9 != 0 {
            (*cdcc).error = v9;
            return 0;
        }
        let mut v9 = -16;
        if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
            v9 = 18;
            (*cdcc).fno = AC_CDVDSIF_ID_INITS;
            (*cdcc).stat = 0;
            if (*cdcc).syncid > 0 {
                ClearEventFlag((*cdcc).syncid, 0);
            }
        }
        let mut ret_v3 = v9;
        if v9 > 0 {
            ret_v3 = 1;
            (*cdcc).st.buf = buf as *mut u8;
            (*cdcc).st.size = size as i32;
            (*cdcc).st.bsize = bsize as i32;
            (*cdcc).st.head = 0;
            (*cdcc).st.tail = 0;
            (*cdcc).st.lsn = 0;
            (*cdcc).st.reqlsn = 0;
            (*cdcc).st.flag = 0;
        }
        cdc_unlock(cdcc, ret_v3, AC_CDVDSIF_ID_INITS)
    }
}

/// `cdc_seeks`: reposition the stream.
#[no_mangle]
pub extern "C" fn cdc_seeks(lsn: u32) -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v2 = 17;
        if (*cdcc).lockid != 0 {
            v2 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v2 != 0 {
            (*cdcc).error = v2;
            return 0;
        }
        let mut v5 = 27;
        if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
            v5 = -16;
            if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                v5 = 20;
                (*cdcc).fno = AC_CDVDSIF_ID_SEEKS;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                }
            }
        }
        let mut ret = v5;
        if v5 > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*cdcc).st.reqlsn = lsn;
            (*cdcc).st.flag |= 0x10;
            CpuResumeIntr(state);
            ret = 1;
        }
        cdc_unlocks(cdcc, ret, AC_CDVDSIF_ID_SEEKS)
    }
}

/// `cdc_stats`: bytes available in the stream ring.
#[no_mangle]
pub extern "C" fn cdc_stats() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut v0 = 17;
        if (*cdcc).lockid != 0 {
            v0 = if WaitSema((*cdcc).lockid) != 0 { 19 } else { 0 };
        }
        if v0 != 0 {
            (*cdcc).error = v0;
            return 0;
        }
        let mut ret = 27;
        if (*cdcc).fno != AC_CDVDSIF_ID_STREAM {
            ret = -16;
            if (*cdcc).fno == AC_CDVDSIF_ID_NOP {
                ret = 22;
                (*cdcc).fno = AC_CDVDSIF_ID_STATS;
                if (*cdcc).syncid > 0 {
                    ClearEventFlag((*cdcc).syncid, 0);
                }
            }
        }
        if ret > 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            ret = (*cdcc).st.size;
            if (*cdcc).st.head == (*cdcc).st.tail {
                if ((*cdcc).st.flag & 4) == 0 {
                    ret = 0;
                }
            } else if (*cdcc).st.head < (*cdcc).st.tail {
                ret = (*cdcc).st.size + (*cdcc).st.head - (*cdcc).st.tail;
            } else {
                ret = (*cdcc).st.head - (*cdcc).st.tail;
            }
            CpuResumeIntr(state);
        }
        if (*cdcc).fno == AC_CDVDSIF_ID_STATS {
            (*cdcc).fno = AC_CDVDSIF_ID_NOP;
            if (*cdcc).syncid > 0 {
                SetEventFlag((*cdcc).syncid, 3);
            }
        }
        if (*cdcc).lockid > 0 {
            SignalSema((*cdcc).lockid);
        }
        if ret < 0 {
            return 0;
        }
        ret
    }
}

/// `cdc_module_status`.
#[no_mangle]
pub extern "C" fn cdc_module_status() -> i32 {
    unsafe {
        let cdcc = cdcc();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ret;
        if (*cdcc).fno != 0 {
            ret = 2;
        } else {
            ret = ((*cdcc).lockid > 0) as i32;
        }
        CpuResumeIntr(state);
        ret
    }
}

/// Status of the `mods_120` table entry.
fn mod_status(i: usize) -> i32 {
    match i {
        0 => unsafe { acAtaModuleStatus() },
        1 => crate::acd::acd_module_status(),
        2 => cdfs_module_status(),
        _ => 0,
    }
}

/// Start of the `mods_120` table entry.
fn mod_start(i: usize, argc: i32, argv: *mut *mut u8) -> i32 {
    match i {
        0 => unsafe { acAtaModuleStart(argc, argv) },
        1 => crate::acd::acd_module_start(argc, argv),
        2 => cdfs_module_start(argc, argv),
        _ => 0,
    }
}

/// Stop of the `mods_120` table entry.
fn mod_stop(i: usize) -> i32 {
    match i {
        0 => unsafe { acAtaModuleStop() },
        1 => crate::acd::acd_module_stop(),
        2 => cdfs_module_stop(),
        _ => 0,
    }
}

/// `cdc_module_start`.
#[no_mangle]
pub extern "C" fn cdc_module_start(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let ret = cdc_module_status();
        if ret != 0 {
            return ret;
        }
        let mut index = 0;
        let mut ret_v4 = 0;
        while index < 3 {
            let ret_v3 = mod_status(index);
            ret_v4 = ret_v3;
            if ret_v3 <= 0 {
                if ret_v3 == 0 {
                    ret_v4 = mod_start(index, argc, argv);
                }
            } else {
                ret_v4 = 0;
            }
            if ret_v4 < 0 {
                kprintf!(b"cdc:init_modules:S:%d: error %d\n\0",
                    index as i32,
                    ret_v4,
                );
                break;
            }
            index += 1;
        }
        let ret_v5 = ret_v4;
        if ret_v5 <= 0 {
            return ret_v5;
        }
        let lockid = cdc_sem_alloc();
        let syncid = cdc_eve_alloc();
        let buf_v7 = AllocSysMemory(0, 0x10000, core::ptr::null_mut()) as *mut u8;
        let buf = buf_v7;
        if lockid > 0 {
            if !buf_v7.is_null() {
                let cdcc = cdcc();
                memset(
                    cdcc as *mut u8,
                    0,
                    core::mem::size_of::<CdcSoftc>(),
                );
                (*cdcc).syncid = syncid;
                (*cdcc).lockid = lockid;
                (*cdcc).buf = buf;
                (*cdcc).cdsize = 0;
                (*cdcc).rd.spindle = -1;
                (*cdcc).rd.maxspeed = 0;
                if syncid > 0 {
                    SetEventFlag(syncid, 3);
                }
                return ret_v5;
            }
            DeleteSema(lockid);
        }
        if syncid > 0 {
            DeleteEventFlag(syncid);
        }
        if !buf.is_null() {
            FreeSysMemory(buf as *mut c_void);
        }
        -6
    }
}

/// `cdc_module_stop`.
#[no_mangle]
pub extern "C" fn cdc_module_stop() -> i32 {
    unsafe {
        let ret = cdc_module_status();
        if ret == 0 {
            return 0;
        }
        let cdcc = cdcc();
        let lockid = (*cdcc).lockid;
        if (*cdcc).lockid <= 0 {
            return 0;
        }
        cdc_stops();
        WaitSema(lockid);
        let mut pattern: u32 = 1;
        if (*cdcc).syncid > 0 {
            WaitEventFlag((*cdcc).syncid, 1, 1, &mut pattern);
        }
        if (*cdcc).syncid > 0 {
            DeleteEventFlag((*cdcc).syncid);
        }
        if !(*cdcc).buf.is_null() {
            FreeSysMemory((*cdcc).buf as *mut c_void);
        }
        memset(cdcc as *mut u8, 0, core::mem::size_of::<CdcSoftc>());
        SignalSema(lockid);
        DeleteSema(lockid);
        // Upstream's `for (i = 2;; --i)` relies on the array ending; stop
        // at 0 (documented deviation).
        let mut i = 2i32;
        let mut lockid_v6 = 0;
        while i >= 0 {
            let ret_v5 = mod_status(i as usize);
            lockid_v6 = ret_v5;
            if ret_v5 < 0 {
                lockid_v6 = 0;
            }
            if ret_v5 > 0 {
                lockid_v6 = mod_stop(i as usize);
                if lockid_v6 < 0 {
                    kprintf!(b"cdc:init_modules:E:%d: error %d\n\0",
                        i,
                        lockid_v6,
                    );
                    return lockid_v6;
                }
            }
            i -= 1;
        }
        lockid_v6
    }
}

/// `cdc_module_restart`.
#[no_mangle]
pub extern "C" fn cdc_module_restart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}
