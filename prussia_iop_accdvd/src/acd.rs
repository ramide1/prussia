//! `acd.c`: the ATA/ATAPI command layer (`acd_*`) over acata, with the
//! drive/mode-sense bookkeeping in `Acdc`.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, DelayThread, GetSystemTime, GetThreadId,
    SleepThread, SysClock2USec, WakeupThread,
};
use prussia_iop_rt::imports::{
    acAtaReply, acAtaRequest, acAtaSetup, acAtapiRequest, acAtapiSetup, acAtapiStatus,
};

use crate::types::*;

/// `Acdc`: the drive/mode-sense softc.
static mut ACDC: AcdSoftc = AcdSoftc::zeroed();

#[inline(never)]
pub fn acdc() -> *mut AcdSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(ACDC))
}

/// `ATA_C_CHECK_POWER_MODE`.
const ATA_C_CHECK_POWER_MODE: u16 = 0xE5;
/// `ATA_C_IDENTIFY_PACKET_DEVICE`.
const ATA_C_IDENTIFY_PACKET_DEVICE: u16 = 0xA1;

/// `memset` over `count` bytes.
unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

/// `acd_done`: common completion for acd requests.
unsafe fn acd_done(acd: *mut Acd, arg: *mut AcdSoftc, ret: i32) {
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut tmout = (*arg).active;
    (*arg).sense = ret;
    tmout -= 1;
    (*arg).active = tmout;
    if tmout < 0 {
        (*arg).active = 0;
    }
    CpuResumeIntr(state);
    let thid = (*acd).c_thid;
    let tmout_v2 = (*acd).c_tmout;
    let done = (*acd).c_done;
    (*acd).c_thid = ret;
    if tmout_v2 == 0 {
        (*acd).c_tmout = 1;
    }
    if let Some(done) = done {
        done(acd, (*acd).c_arg, ret);
    }
    if thid != 0 {
        WakeupThread(thid);
    }
}

/// `acd_atapi_done`.
extern "C" fn acd_atapi_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        acd_done(atapi as *mut Acd, arg as *mut AcdSoftc, ret);
    }
}

/// `acd_request_in`: submit one ATAPI packet and optionally wait.
unsafe fn acd_request_in(
    acd: *mut Acd,
    flag: i32,
    packet: *mut AcAtapiPacketData,
    buffer: *mut c_void,
    size: i32,
    done: Option<AcAtapiDone>,
    _name: *const u8,
) -> i32 {
    let acdc = acdc();
    if ((*acdc).status & 1) == 0 {
        return -6;
    }
    let mut ret = (*acd).c_tmout;
    if ret <= 0 {
        (*acd).c_thid = 0;
        ret = -ret;
    } else {
        (*acd).c_thid = GetThreadId();
    }
    acAtapiSetup(
        &mut (*acd).c_atapi as *mut AcAtapiData as *mut c_void,
        match done {
            Some(d) => d as *mut c_void,
            None => acd_atapi_done as *mut c_void,
        },
        acdc as *mut c_void,
        ret as u32,
    );
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let ret_v10 = (*acdc).drive as i32;
    (*acdc).active += 1;
    CpuResumeIntr(state);
    let status = ret_v10;
    if status < 0 {
        return status;
    }
    let tmout = (*acd).c_tmout;
    let v16 = flag | ret_v10;
    if tmout > 0 {
        (*acd).c_tmout = 0;
    }
    let status = acAtapiRequest(
        &mut (*acd).c_atapi as *mut AcAtapiData as *mut c_void,
        v16,
        packet as *mut c_void,
        buffer,
        size,
    );
    let ret_v13 = status;
    if status < 0 {
        let mut state_2: i32 = 0;
        CpuSuspendIntr(&mut state_2);
        (*acdc).active -= 1;
        if (*acdc).active < 0 {
            (*acdc).active = 0;
        }
        CpuResumeIntr(state_2);
        return ret_v13;
    }
    if tmout <= 0 {
        return status;
    }
    let ret_v15;
    loop {
        let status_v14 = SleepThread();
        if status_v14 == -418 {
            ret_v15 = -116;
            break;
        }
        if status_v14 != 0 {
            ret_v15 = -5;
            break;
        }
        if (*acd).c_tmout != 0 {
            ret_v15 = (*acd).c_thid;
            (*acd).c_tmout = tmout;
            return ret_v15;
        }
    }
    (*acd).c_tmout = tmout;
    ret_v15
}

/// `acd_read_done`.
extern "C" fn acd_read_done(atapi: *mut AcAtapiData, arg: *mut c_void, mut ret: i32) {
    unsafe {
        if ret >= 0 {
            ret >>= 11;
        }
        acd_done(atapi as *mut Acd, arg as *mut AcdSoftc, ret);
    }
}

/// Address of `acd_read_done`, materialized in one place so every
/// `acd_read` call site keeps a single HI16/LO16 pair (srxfixup IRX1).
#[inline(never)]
pub fn read_done_cb() -> AcAtapiDone {
    core::hint::black_box(acd_read_done)
}

/// `acd_read` (internal).
pub unsafe fn acd_read(acd: *mut Acd, lsn: AcdLsn, buf: *mut c_void, sectors: i32) -> i32 {
    if acd.is_null() || buf.is_null() {
        return -22;
    }
    if sectors == 0 {
        return 0;
    }
    let mut u = AcAtapiPacketData::zeroed();
    let ub = &mut u.u_b;
    let acdc = acdc();
    let mut flag = 2;
    if (*acdc).dma != 0 {
        flag = 3;
    }
    ub[0] = 40;
    ub[1] = 0;
    ub[2] = ((lsn & 0xFF00_0000) >> 24) as u8;
    ub[3] = ((lsn & 0xFF_0000) >> 16) as u8;
    ub[4] = ((lsn & 0xFF00) >> 8) as u8;
    ub[5] = lsn as u8;
    ub[7] = ((sectors & 0xFF00) >> 8) as u8;
    ub[8] = (sectors & 0xFF) as u8;
    acd_request_in(
        acd,
        flag,
        &mut u,
        buf,
        sectors << 11,
        Some(read_done_cb()),
        b"read\0".as_ptr(),
    )
}

/// `acd_readtoc` (internal).
pub unsafe fn acd_readtoc(acd: *mut Acd, buf: *mut c_void, size: i32) -> i32 {
    if acd.is_null() || buf.is_null() {
        return -22;
    }
    if size == 0 {
        return 0;
    }
    let mut v4 = AcAtapiPacketData::zeroed();
    v4.u_h[2] = 0;
    v4.u_w[0] = 579;
    v4.u_b[7] = ((size & 0xFF00) >> 8) as u8;
    v4.u_b[6] = 0;
    v4.u_w[2] = (size & 0xFF) as u32;
    acd_request_in(acd, 2, &mut v4, buf, size, None, b"readtoc\0".as_ptr())
}

/// `acd_seek` (internal).
pub unsafe fn acd_seek(acd: *mut Acd, lsn: AcdLsn) -> i32 {
    if acd.is_null() {
        return -22;
    }
    let mut v3 = AcAtapiPacketData::zeroed();
    v3.u_h[0] = 40;
    v3.u_b[2] = ((lsn & 0xFF00_0000) >> 24) as u8;
    v3.u_b[3] = ((lsn & 0xFF_0000) >> 16) as u8;
    v3.u_w[1] = (lsn & 0xFF00) >> 8;
    v3.u_w[2] = 0;
    v3.u_b[5] = lsn as u8;
    acd_request_in(
        acd,
        2,
        &mut v3,
        core::ptr::null_mut(),
        0,
        None,
        b"seek\0".as_ptr(),
    )
}

/// `acd_opentray_done`.
extern "C" fn acd_opentray_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*arg).status = ((*arg).status | 6) ^ 4;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, ret);
    }
}

/// `acd_closetray_done`.
extern "C" fn acd_closetray_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*arg).status = ((*arg).status | 6) ^ 2;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, ret);
    }
}

/// `acd_ioctl` (internal).
pub unsafe fn acd_ioctl(acd: *mut Acd, cmd: i32) -> i32 {
    if acd.is_null() {
        return -22;
    }
    let mut u = AcAtapiPacketData::zeroed();
    let ub = &mut u.u_b;
    let mut done: Option<AcAtapiDone> = None;
    let name: *const u8;
    if cmd == 17 {
        ub[0] = 40;
        name = b"ioctl:seek+start\0".as_ptr();
    } else if (cmd & 5) != 0 {
        ub[0] = 27;
        ub[1] = ((cmd & 0x80) != 0) as u8;
        ub[4] = (cmd & 3) as u8;
        if (cmd & 2) != 0 {
            done = Some(acd_opentray_done);
            if (cmd & 1) != 0 {
                done = Some(acd_closetray_done);
            }
        }
        name = b"ioctl:startstop\0".as_ptr();
    } else {
        return -22;
    }
    acd_request_in(acd, 2, &mut u, core::ptr::null_mut(), 0, done, name)
}

/// `acd_mode_sense`.
unsafe fn acd_mode_sense(
    acd: *mut Acd,
    pgcode: i32,
    buffer: *mut c_void,
    size: i32,
    done: Option<AcAtapiDone>,
    name: *const u8,
) -> i32 {
    let mut v7 = AcAtapiPacketData::zeroed();
    v7.u_b[0] = 0x5A;
    v7.u_b[2] = pgcode as u8;
    v7.u_b[7] = ((size & 0xFF00) >> 8) as u8;
    v7.u_w[2] = (size & 0xFF) as u32;
    acd_request_in(acd, 2, &mut v7, buffer, size, done, name)
}

/// `acd_mode_select`.
unsafe fn acd_mode_select(
    acd: *mut Acd,
    buffer: *mut c_void,
    size: i32,
    done: Option<AcAtapiDone>,
    name: *const u8,
) -> i32 {
    let mut v6 = AcAtapiPacketData::zeroed();
    v6.u_b[0] = 0x55;
    v6.u_b[1] = 0x10;
    v6.u_b[7] = ((size & 0xFF00) >> 8) as u8;
    v6.u_w[2] = (size & 0xFF) as u32;
    acd_request_in(acd, 6, &mut v6, buffer, size, done, name)
}

/// `acd_getmedium_done`.
extern "C" fn acd_getmedium_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        let mut h_mtype = ret;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            h_mtype = (*arg).retry.me_h.h_mtype as i32;
            let status = (*arg).status | 6;
            (*arg).medium = h_mtype;
            let v7 = if h_mtype == 113 { status ^ 4 } else { status ^ 2 };
            (*arg).status = v7 | 0xA00;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, h_mtype);
    }
}

/// `acd_getmedium` (internal): with no argument, returns the cached
/// medium; with one, refreshes it.
pub unsafe fn acd_getmedium(acd: *mut Acd) -> i32 {
    if !acd.is_null() {
        return acd_mode_sense(
            acd,
            1,
            &mut (*acdc()).retry as *mut AtapiModeError as *mut c_void,
            20,
            Some(acd_getmedium_done),
            b"getmedium\0".as_ptr(),
        );
    }
    let acdc = acdc();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut ret = -61;
    if ((*acdc).status & 0x800) != 0 {
        ret = (*acdc).medium;
    }
    CpuResumeIntr(state);
    ret
}

/// `acd_retry_done`.
extern "C" fn acd_retry_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        let mut me_rretry = ret;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let h_mtype = (*arg).retry.me_h.h_mtype as i32;
            let status = (*arg).status | 6;
            (*arg).medium = h_mtype;
            let v8 = if h_mtype == 113 { status ^ 4 } else { status ^ 2 };
            (*arg).status = v8 | 0xA00;
            me_rretry = (*arg).retry.me_rretry as i32;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, me_rretry);
    }
}

/// `acd_getretry` (internal).
pub unsafe fn acd_getretry(acd: *mut Acd) -> i32 {
    if acd.is_null() {
        return -22;
    }
    acd_mode_sense(
        acd,
        1,
        &mut (*acdc()).retry as *mut AtapiModeError as *mut c_void,
        20,
        Some(acd_retry_done),
        b"getretry\0".as_ptr(),
    )
}

/// `acd_setretry` (internal).
pub unsafe fn acd_setretry(acd: *mut Acd, rretry: i32) -> i32 {
    let acdc = acdc();
    if acd.is_null() {
        return -22;
    }
    if ((*acdc).status & 0x200) == 0 {
        return -61;
    }
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut size = 0;
    if rretry != (*acdc).retry.me_rretry as i32 {
        (*acdc).retry.me_rretry = rretry as u8;
        size = ((*acdc).retry.me_h.h_len[0] as i32) << 8
            | (*acdc).retry.me_h.h_len[1] as i32;
        size += 2;
    }
    CpuResumeIntr(state);
    if size == 0 {
        return rretry;
    }
    acd_mode_select(
        acd,
        &mut (*acdc).retry as *mut AtapiModeError as *mut c_void,
        size,
        Some(acd_retry_done),
        b"setretry\0".as_ptr(),
    )
}

/// `acd_getspeed_done`.
extern "C" fn acd_getspeed_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        let mut v4 = ret;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let speed = (*arg).speed.mc_h.h_mtype as i32;
            v4 = (((*arg).speed.mc_speed[0] as i32) << 8) + (*arg).speed.mc_speed[1] as i32;
            let status = (*arg).status | 6;
            (*arg).medium = speed;
            let v8 = if speed == 113 { status ^ 4 } else { status ^ 2 };
            (*arg).status = v8 | 0xC00;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, v4);
    }
}

/// `acd_getmaxspeed_done`.
extern "C" fn acd_getmaxspeed_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        let mut v4 = ret;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let speed = (*arg).speed.mc_h.h_mtype as i32;
            v4 = (((*arg).speed.mc_maxspeed[0] as i32) << 8) + (*arg).speed.mc_maxspeed[1] as i32;
            let status = (*arg).status | 6;
            (*arg).medium = speed;
            let v8 = if speed == 113 { status ^ 4 } else { status ^ 2 };
            (*arg).status = v8 | 0xC00;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, v4);
    }
}

/// `acd_getspeed` (internal).
pub unsafe fn acd_getspeed(acd: *mut Acd, maxspeed: i32) -> i32 {
    if acd.is_null() {
        return -22;
    }
    let done = if maxspeed != 0 {
        acd_getmaxspeed_done
    } else {
        acd_getspeed_done
    };
    acd_mode_sense(
        acd,
        42,
        &mut (*acdc()).speed as *mut AtapiModeCapmach as *mut c_void,
        28,
        Some(done),
        b"getspeed\0".as_ptr(),
    )
}

/// `acd_setspeed` (internal).
pub unsafe fn acd_setspeed(acd: *mut Acd, speed: i32) -> i32 {
    if speed < 0 {
        return -22;
    }
    let acdc = acdc();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let ospeed = if ((*acdc).status & 0x400) != 0 {
        (((*acdc).speed.mc_speed[0] as i32) << 8) + (*acdc).speed.mc_speed[1] as i32
    } else {
        -1
    };
    CpuResumeIntr(state);
    let mut v3 = speed;
    if v3 > 0xFFFF {
        v3 = 0xFFFF;
    }
    if v3 == ospeed {
        return 0;
    }
    let mut u = AcAtapiPacketData::zeroed();
    u.u_b[0] = 0xBB;
    u.u_b[1] = 0;
    u.u_b[2] = ((v3 & 0xFF00) >> 8) as u8;
    u.u_b[3] = (v3 & 0xFF) as u8;
    acd_request_in(
        acd,
        2,
        &mut u,
        core::ptr::null_mut(),
        0,
        None,
        b"setspeed\0".as_ptr(),
    )
}

/// `acd_timer_done`.
extern "C" fn acd_timer_done(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut AcdSoftc;
        let mut v4 = ret;
        if ret >= 0 {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let h_mtype = (*arg).timer.md_h.h_mtype as i32;
            let status = (*arg).status | 6;
            (*arg).medium = h_mtype;
            let status_v3 = if h_mtype == 113 { status ^ 4 } else { status ^ 2 };
            (*arg).status = status_v3 | 0x900;
            v4 = ((*arg).timer.md_timer & 0xF) as i32;
            CpuResumeIntr(state);
        }
        acd_done(atapi as *mut Acd, arg, v4);
    }
}

/// `acd_gettimer` (internal).
pub unsafe fn acd_gettimer(acd: *mut Acd) -> i32 {
    if acd.is_null() {
        return -22;
    }
    acd_mode_sense(
        acd,
        13,
        &mut (*acdc()).timer as *mut AtapiModeDrive as *mut c_void,
        16,
        Some(acd_timer_done),
        b"gettimer\0".as_ptr(),
    )
}

/// `acd_settimer` (internal).
pub unsafe fn acd_settimer(acd: *mut Acd, time: i32) -> i32 {
    if acd.is_null() {
        return -22;
    }
    let acdc = acdc();
    if ((*acdc).status & 0x100) == 0 {
        return -61;
    }
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    (*acdc).timer.md_timer = (time & 0xF) as u8;
    let acdc_size = (((*acdc).timer.md_h.h_len[0] as i32) << 8
        | (*acdc).timer.md_h.h_len[1] as i32)
        + 2;
    CpuResumeIntr(state);
    acd_mode_select(
        acd,
        &mut (*acdc).timer as *mut AtapiModeDrive as *mut c_void,
        acdc_size,
        Some(acd_timer_done),
        b"settimer\0".as_ptr(),
    )
}

/// `acd_ready` (internal).
pub unsafe fn acd_ready(acd: *mut Acd) -> i32 {
    if acd.is_null() {
        return -22;
    }
    let mut v2 = AcAtapiPacketData::zeroed();
    acd_request_in(
        acd,
        2,
        &mut v2,
        core::ptr::null_mut(),
        0,
        None,
        b"ready\0".as_ptr(),
    )
}

/// `acd_readcapacity` (internal).
pub unsafe fn acd_readcapacity() -> i32 {
    let mut acd_data = Acd::zeroed();
    acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
    let mut capacity = AtapiReadCapacity::zeroed();
    let mut u = AcAtapiPacketData::zeroed();
    u.u_b[0] = 0x25;
    u.u_b[1] = 0;
    let ret = acd_request_in(
        &mut acd_data,
        2,
        &mut u,
        &mut capacity as *mut AtapiReadCapacity as *mut c_void,
        8,
        None,
        b"readcapacity\0".as_ptr(),
    );
    if ret >= 0 {
        let val = core::ptr::read_unaligned(capacity.lba.as_ptr() as *const u32);
        return ((val << 24) + ((val & 0xFF00) << 8) + ((val >> 8) & 0xFF00) + ((val >> 24) & 0xFF))
            as i32;
    }
    ret
}

/// `acd_delay` (internal).
pub unsafe fn acd_delay() -> i32 {
    let mut t = prussia_iop_kernel::imports::SysClock::default();
    GetSystemTime(&mut t);
    let mut s: u32 = 0;
    let mut us: u32 = 0;
    SysClock2USec(&t, &mut s, &mut us);
    if s >= 0xD {
        return 0;
    }
    1_000_000 * (13 - s as i32) - us as i32
}

/// `acd_getsense`.
pub unsafe fn acd_getsense() -> i32 {
    (*acdc()).sense
}

/// `acd_gettray`.
pub unsafe fn acd_gettray() -> AcCdvdsifId {
    let acdc = acdc();
    if ((*acdc).status & 8) != 0 {
        return 3;
    }
    if ((*acdc).status & 2) != 0 {
        return 1;
    }
    ((*acdc).status >> 1) as i32 & 2
}

/// `acd_setup`.
pub fn acd_setup(
    acd: *mut Acd,
    done: Option<AcdDone>,
    arg: *mut c_void,
    tmout: i32,
) -> *mut Acd {
    if !acd.is_null() {
        unsafe {
            (*acd).c_done = done;
            (*acd).c_arg = arg;
            (*acd).c_thid = 0;
            (*acd).c_tmout = tmout;
            if tmout == 0 {
                (*acd).c_tmout = 5_000_000;
            }
        }
    }
    acd
}

/// `acd_sync`.
pub unsafe fn acd_sync(acd: *mut Acd, nblocking: i32, resultp: *mut i32) -> i32 {
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut ret = -11;
    if (*acd).c_thid == 0 {
        let v7 = acAtapiStatus(&mut (*acd).c_atapi as *mut AcAtapiData as *mut c_void);
        ret = v7;
        if v7 > 0 {
            ret = 0;
            (*acd).c_thid = GetThreadId();
        } else if v7 == 0 {
            ret = 1;
        }
    }
    CpuResumeIntr(state);
    if (ret | nblocking) == 0 {
        ret = 1;
        SleepThread();
    }
    if ret > 0 && !resultp.is_null() {
        *resultp = (*acd).c_thid;
    }
    ret
}

/// `acd_ata_done`.
extern "C" fn acd_ata_done(ata: *mut AcAtaData, _arg: *mut c_void, ret: i32) {
    unsafe {
        let acdata = ata as *mut AcdAta;
        let thid = (*acdata).a_thid;
        (*acdata).a_result = ret;
        if thid != 0 {
            WakeupThread(thid);
        }
    }
}

/// `acd_ata_request`.
pub unsafe fn acd_ata_request(
    flag: i32,
    cmd: *mut AcAtaCommandData,
    items: i32,
    done: Option<AcAtaDone>,
    _name: *const u8,
) -> i32 {
    let mut acdata = AcdAta::zeroed();
    acAtaSetup(
        &mut acdata.a_ata as *mut AcAtaData as *mut c_void,
        match done {
            Some(d) => d as *mut c_void,
            None => acd_ata_done as *mut c_void,
        },
        core::ptr::null_mut(),
        0x4C4B40,
    );
    acdata.a_thid = GetThreadId();
    acdata.a_result = 0;
    let ret = acAtaRequest(
        &mut acdata.a_ata as *mut AcAtaData as *mut c_void,
        flag,
        cmd,
        items,
        core::ptr::null_mut(),
        0,
    );
    if ret < 0 {
        return ret;
    }
    SleepThread();
    acdata.a_result
}

/// `acd_getstatus_done`.
extern "C" fn acd_getstatus_done(ata: *mut AcAtaData, _arg: *mut c_void, ret: i32) {
    unsafe {
        let acdata = ata as *mut AcdAta;
        let mut ret = ret;
        if ret >= 0 {
            ret = *(acAtaReply(&mut (*acdata).a_ata as *mut AcAtaData as *mut c_void) as *mut u8)
                as i32;
        }
        let thid = (*acdata).a_thid;
        (*acdata).a_result = ret;
        if thid != 0 {
            WakeupThread(thid);
        }
    }
}

/// `acd_getstatus`.
pub unsafe fn acd_getstatus() -> i32 {
    let acdc = acdc();
    let mut v1 = [0u16; 4];
    v1[1] = ATA_C_CHECK_POWER_MODE | 0x700;
    v1[0] = ((*acdc).drive as u16 & 0xFF) | 0x2600;
    acd_ata_request(
        (*acdc).drive as i32 | 2,
        v1.as_mut_ptr(),
        2,
        Some(acd_getstatus_done),
        b"getstatus\0".as_ptr(),
    )
}

/// `acd_setfeatures`.
unsafe fn acd_setfeatures(feature: i32, value: i32) -> i32 {
    let acdc = acdc();
    let mut v3 = [0u16; 4];
    v3[2] = ((value & 0xFF) as u16) | 0x200;
    v3[1] = ((feature & 0xFF) as u16) | 0x100;
    v3[3] = 2031;
    v3[0] = ((*acdc).drive as u16 & 0xFF) | 0x600;
    acd_ata_request(
        (*acdc).drive as i32 | 2,
        v3.as_mut_ptr(),
        4,
        None,
        b"setfeatures\0".as_ptr(),
    )
}

/// `acd_setdma`.
pub unsafe fn acd_setdma(dma: AcCdvdsifId) -> AcCdvdsifId {
    let acdc = acdc();
    let mut v1 = dma;
    let mut mode = dma;
    if dma == 0 {
        (*acdc).dma = AC_CDVDSIF_ID_NOP;
        return 0;
    }
    if dma == 32 {
        mode = 18;
        let mut ret_v3: i32 = 0x40000;
        while mode >= 0 {
            if ((*acdc).dmamap as i32 & ret_v3) != 0 {
                break;
            }
            mode -= 1;
            ret_v3 = 1 << mode;
        }
        v1 = mode;
        if mode < 0 {
            return -134;
        }
    }
    if ((*acdc).dmamap & (1 << v1)) == 0 {
        return -134;
    }
    if (v1 as u32) < AC_CDVDSIF_ID_PAUSES as u32 {
        if (v1 as u32) < AC_CDVDSIF_ID_STOP as u32 {
            if (v1 as u32) >= AC_CDVDSIF_ID_PAUSE as u32 {
                mode = v1 + 8;
            }
        } else {
            mode = v1 + 16;
        }
    } else {
        mode = v1 + 40;
    }
    let ret = acd_setfeatures(3, mode);
    if ret < 0 {
        return ret;
    }
    let ret = acd_setfeatures(102, 0);
    if ret < 0 {
        return ret;
    }
    (*acdc).dma = v1;
    v1
}

/// `acd_getdma`.
pub unsafe fn acd_getdma() -> AcCdvdsifId {
    (*acdc()).dma
}

/// `acd_identify`.
unsafe fn acd_identify(drive: i32) -> i32 {
    let flag = 16 * ((drive != 0) as u16);
    let mut ident = [0u16; 256];
    let mut acdata = AcdAta::zeroed();
    let mut cmd = [0u16; 2];
    cmd[0] = flag | 0x600;
    cmd[1] = ATA_C_IDENTIFY_PACKET_DEVICE | 0x700;
    acAtaSetup(
        &mut acdata.a_ata as *mut AcAtaData as *mut c_void,
        acd_ata_done as *mut c_void,
        core::ptr::null_mut(),
        0x4C4B40,
    );
    acdata.a_thid = GetThreadId();
    acdata.a_result = 0;
    let mut ret = acAtaRequest(
        &mut acdata.a_ata as *mut AcAtaData as *mut c_void,
        flag as i32 | 2,
        cmd.as_mut_ptr(),
        2,
        ident.as_mut_ptr() as *mut c_void,
        512,
    );
    if ret >= 0 {
        SleepThread();
        ret = acdata.a_result;
    }
    if ret < 0 {
        return ret;
    }
    if (ident[0] & 0xFF00) != 0x8500 {
        return -6;
    }
    (((ident[62] & 0xFF) as i32) << 8)
        | (((ident[63] & 0xFF) as i32) << 16)
        | (((ident[88] & 0xFF) as i32) << 24)
}

/// `acd_softreset`.
unsafe fn acd_softreset(_drive: i32) -> i32 {
    0
}

/// `acd_module_status`.
pub extern "C" fn acd_module_status() -> i32 {
    unsafe {
        let acdc = acdc();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut ret = 0;
        if ((*acdc).status & 1) != 0 {
            ret = 1;
            if (*acdc).active > 0 {
                ret = 2;
            }
        }
        CpuResumeIntr(state);
        ret
    }
}

/// `acd_module_start`.
pub extern "C" fn acd_module_start(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        let ret = acd_module_status();
        let mut drive = 0;
        if ret != 0 {
            return ret;
        }
        let mut ret_v2;
        loop {
            acd_softreset(drive);
            ret_v2 = acd_identify(drive);
            if ret_v2 >= 0 {
                break;
            }
            drive += 1;
            if drive >= 2 {
                return -6;
            }
        }
        let acdc = acdc();
        if drive != 0 {
            (*acdc).drive = 16;
        } else {
            (*acdc).drive = 0;
        }
        (*acdc).status = 1;
        (*acdc).medium = -1;
        (*acdc).dmamap = ret_v2 as u32;
        acd_setdma(32);
        0
    }
}

/// `acd_module_stop`.
pub extern "C" fn acd_module_stop() -> i32 {
    let ret = acd_module_status();
    if ret != 0 {
        return ret;
    }
    unsafe {
        (*acdc()).status = 0;
    }
    0
}

/// `acd_module_restart`.
pub extern "C" fn acd_module_restart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}
