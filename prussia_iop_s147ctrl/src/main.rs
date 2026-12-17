//! `S147CTRL` IOP module (ps2sdk `iop/arcade/s147ctrl` port, v2.8):
//! System 147 control/SRAM driver. Registers the `ctrl` and `sram`
//! devices, drives the watchdog alarm and the RTC bit-bang protocol over
//! a hardware timer, and serves the `0x1470000`-`0x1470003` /
//! `0x1470200`-`0x1470201` SIF RPCs. The module has no export table
//! (upstream has none); `_start` sets everything up.
//!
//! Transliteration of `s147ctrl.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: MMIO goes through volatile byte accesses at the offsets
//! documented in `s147_mmio_hwport.h`; libc string/memory helpers are
//! local implementations.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IOP_DT_FS};
use prussia_iop_kernel::imports::{
    AllocHardTimer, AllocSysMemory, CancelAlarm, CreateSema, CreateThread, DelDrv, AddDrv,
    CpuResumeIntr, CpuSuspendIntr, FreeHardTimer, FreeSysMemory, GetThreadId, GetTimerCounter,
    SetAlarm, StartThread, USec2SysClock, WaitSema, SignalSema, Kprintf, SysClock,
};
use prussia_iop_rt::imports::{
    sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue, SetAcIoDelayReg,
    SetAcMemDelayReg, SifRpcDataQueue, SifRpcServerData, SifRpcFunc,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("S147CTRL", 2, 8);

/// `SA_THPRI`.
const SA_THPRI: u32 = 1;
/// `TH_C`.
const TH_C: u32 = 0x0200_0000;
/// `ALLOC_FIRST`.
const ALLOC_FIRST: i32 = 0;
/// `SEEK_SET`.
const SEEK_SET: i32 = 0;
/// `SEEK_CUR`.
const SEEK_CUR: i32 = 1;
/// `SEEK_END`.
const SEEK_END: i32 = 2;
/// `EINVAL`.
const EINVAL: i32 = 22;

// ---- System 147 MMIO ---------------------------------------------------

/// `s147_dev9_mem_mmio` base.
const S147_MEM_MMIO: u32 = 0xB000_0000;
/// `s147link_dev9_mem_mmio` base.
const S147LINK_MEM_MMIO: u32 = 0xB080_0000;
/// SRAM window base.
const SRAM_BASE: u32 = 0xB0C0_0000;

// s147_dev9_mem_mmio_t offsets.
const MEM_UNK00: u32 = 0;
const MEM_LED: u32 = 1;
const MEM_SECURITY_UNLOCK_UNLOCK: u32 = 2;
const MEM_UNK03: u32 = 3;
const MEM_RTC_FLAG: u32 = 4;
const MEM_WATCHDOG_FLAG2: u32 = 5;
const MEM_UNK06: u32 = 6;
const MEM_SRAM_WRITE_FLAG: u32 = 7;
const MEM_SECURITY_UNLOCK_SET1: u32 = 12;
const MEM_SECURITY_UNLOCK_SET2: u32 = 13;
/// `s147link_dev9_mem_mmio_t::m_watchdog_flag_unk34`.
const LINK_WATCHDOG_FLAG_UNK34: u32 = 0x34;

#[inline]
fn mem_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((S147_MEM_MMIO + offs) as *const u8) }
}

#[inline]
fn mem_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((S147_MEM_MMIO + offs) as *mut u8, value) }
}

#[inline]
fn link_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((S147LINK_MEM_MMIO + offs) as *const u8) }
}

#[inline]
fn link_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((S147LINK_MEM_MMIO + offs) as *mut u8, value) }
}

// ---- types and state --------------------------------------------------

/// `watchdog_info_t`.
#[repr(C)]
struct WatchdogInfo {
    g_watchdog_started: i32,
    g_watchdog_clock: SysClock,
}

/// `sram_drv_privdata_t`.
#[repr(C)]
struct SramPrivdata {
    m_curpos: u32,
    m_maxpos: u32,
}

struct State {
    g_rpc_started: i32,
    g_watchdog_count_1: i32,
    g_watchdog_flag_1: i8,
    g_max_timer_counter: u32,
    g_rtc_flag: i32,
    g_timer_id: i32,
    g_ctrl_sema_id: i32,
    g_watchdog_info: WatchdogInfo,
}

static mut STATE: State = State {
    g_rpc_started: 0,
    g_watchdog_count_1: 0,
    g_watchdog_flag_1: 0,
    g_max_timer_counter: 0,
    g_rtc_flag: 0,
    g_timer_id: 0,
    g_ctrl_sema_id: 0,
    g_watchdog_info: WatchdogInfo {
        g_watchdog_started: 0,
        g_watchdog_clock: SysClock { lo: 0, hi: 0 },
    },
};

#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

unsafe fn strcmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0;
    loop {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return ca as i32 - cb as i32;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
}

// ---- ioman device ops --------------------------------------------------

extern "C" fn ret0(_f: *mut IopFile) -> i32 {
    0
}

extern "C" fn ret0_dev(_d: *mut IopDevice) -> i32 {
    0
}

extern "C" fn ret0_2a(_f: *mut IopFile, _name: *const u8) -> i32 {
    0
}

extern "C" fn ret0_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    0
}

extern "C" fn ret0_lseek(_f: *mut IopFile, _offset: i32, _mode: i32) -> i32 {
    0
}

extern "C" fn ret0_dread(
    _f: *mut IopFile,
    _buf: *mut prussia_iop_kernel::ioman::IoDirent,
) -> i32 {
    0
}

extern "C" fn ret0_getstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
) -> i32 {
    0
}

extern "C" fn ret0_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
    _mask: u32,
) -> i32 {
    0
}

static G_OPS_CTRL_IOMAN: IopDeviceOps = IopDeviceOps {
    init: ret0_dev,
    deinit: ret0_dev,
    format: ret0,
    open: ctrl_drv_op_open,
    close: ctrl_drv_op_close,
    read: ctrl_drv_op_read,
    write: ctrl_drv_op_write,
    lseek: ret0_lseek,
    ioctl: ret0_ioctl,
    remove: ret0_2a,
    mkdir: ret0_2a,
    rmdir: ret0_2a,
    dopen: ret0_2a,
    dclose: ret0,
    dread: ret0_dread,
    getstat: ret0_getstat,
    chstat: ret0_chstat,
};

static G_OPS_SRAM_IOMAN: IopDeviceOps = IopDeviceOps {
    init: ret0_dev,
    deinit: ret0_dev,
    format: ret0,
    open: sram_drv_op_open,
    close: sram_drv_op_close,
    read: sram_drv_op_read,
    write: sram_drv_op_write,
    lseek: sram_drv_op_lseek,
    ioctl: ret0_ioctl,
    remove: ret0_2a,
    mkdir: ret0_2a,
    rmdir: ret0_2a,
    dopen: ret0_2a,
    dclose: ret0,
    dread: ret0_dread,
    getstat: ret0_getstat,
    chstat: ret0_chstat,
};

struct DevWrapper(IopDevice);

unsafe impl Sync for DevWrapper {}

static mut G_DRV_CTRL_IOMAN: DevWrapper = DevWrapper(IopDevice {
    name: core::ptr::null(),
    device_type: 0,
    version: 0,
    desc: core::ptr::null(),
    ops: core::ptr::null(),
});

static mut G_DRV_SRAM_IOMAN: DevWrapper = DevWrapper(IopDevice {
    name: core::ptr::null(),
    device_type: 0,
    version: 0,
    desc: core::ptr::null(),
    ops: core::ptr::null(),
});

/// Address of the ctrl device, materialized in one place (srxfixup
/// IRX1 HI16/LO16 pairing).
#[inline(never)]
fn ctrl_dev() -> *mut IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(G_DRV_CTRL_IOMAN.0) })
}

/// Address of the sram device.
#[inline(never)]
fn sram_dev() -> *mut IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(G_DRV_SRAM_IOMAN.0) })
}

/// `g_rpc1_buf`.
static mut G_RPC1_BUF: [i32; 8] = [0; 8];
/// `g_rpc2_buf`.
static mut G_RPC2_BUF: [i32; 260] = [0; 260];

// ---- entry and setup --------------------------------------------------

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    unsafe {
        Kprintf(b"\n\0".as_ptr());
        Kprintf(
            b"s147ctrl.irx: System147 Control/SRAM Driver v%d.%d\n\0".as_ptr(),
            2,
            8,
        );
        setup_ac_delay_regs();
        if setup_ctrl_ioman_drv(b"ctrl\0".as_ptr(), b"Ctrl\0".as_ptr()) < 0 {
            Kprintf(b"s147ctrl.irx: Ctrl initialize failed\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        if setup_sram_ioman_drv(b"sram\0".as_ptr(), b"SRAM\0".as_ptr()) < 0 {
            Kprintf(b"s147ctrl.irx: Sram initialize failed\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

/// `setup_ac_delay_regs`.
fn setup_ac_delay_regs() {
    unsafe {
        SetAcMemDelayReg(0x261A_2122);
        SetAcIoDelayReg(0xA61A_0166);
    }
}

/// `setup_ctrl_ioman_drv`.
fn setup_ctrl_ioman_drv(devpfx: *const u8, devname: *const u8) -> i32 {
    unsafe {
        let s = st();
        (*s).g_watchdog_info.g_watchdog_started = 1;
        USec2SysClock(0x4E20, &mut (*s).g_watchdog_info.g_watchdog_clock);
        SetAlarm(
            &(*s).g_watchdog_info.g_watchdog_clock,
            watchdog_alarm_cb,
            &mut (*s).g_watchdog_info as *mut WatchdogInfo as *mut c_void,
        );
        if create_ctrl_sema() < 0 {
            return -1;
        }
        let dev = ctrl_dev();
        (*dev).name = devpfx;
        (*dev).device_type = IOP_DT_FS;
        (*dev).version = 0;
        (*dev).desc = devname;
        (*dev).ops = &G_OPS_CTRL_IOMAN;
        DelDrv(devpfx);
        AddDrv(dev as *const IopDevice as *const c_void);
        0
    }
}

/// `watchdog_alarm_cb`.
extern "C" fn watchdog_alarm_cb(userdata: *mut c_void) -> u32 {
    unsafe {
        let mut state: i32 = 0;
        let wdi = userdata as *mut WatchdogInfo;
        if (*wdi).g_watchdog_started != 1 {
            mem_wr(MEM_LED, 3);
            return 0;
        }
        CpuSuspendIntr(&mut state);
        link_wr(LINK_WATCHDOG_FLAG_UNK34, 0);
        let unk34_tmp = link_rd(LINK_WATCHDOG_FLAG_UNK34);
        CpuResumeIntr(state);
        if unk34_tmp == 0x3E {
            let s = st();
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            mem_wr(MEM_LED, ((*s).g_watchdog_flag_1 as u8).wrapping_add(1));
            (*s).g_watchdog_flag_1 = if (((*s).g_watchdog_count_1 as u32 >> 3) & 1) != 0 {
                1
            } else {
                0
            };
            (*s).g_watchdog_count_1 += 1;
        }
        (*wdi).g_watchdog_clock.lo
    }
}

/// `ctrl_drv_op_open`.
extern "C" fn ctrl_drv_op_open(f: *mut IopFile, name: *const u8, _flags: i32) -> i32 {
    unsafe {
        let mut state: i32 = 0;
        if (*f).unit != 99 {
            return 0;
        }
        let s = st();
        if strcmp(name, b"watchdog-start\0".as_ptr()) == 0 {
            Kprintf(b"s147ctrl.irx: wdt-start\n\0".as_ptr());
            CpuSuspendIntr(&mut state);
            (*s).g_watchdog_info.g_watchdog_started = 1;
            CpuResumeIntr(state);
        } else if strcmp(name, b"watchdog-stop\0".as_ptr()) == 0 {
            Kprintf(b"s147ctrl.irx: wdt-stop\n\0".as_ptr());
            CpuSuspendIntr(&mut state);
            (*s).g_watchdog_info.g_watchdog_started = 0;
            CpuResumeIntr(state);
        } else if strcmp(name, b"rpcserv-start\0".as_ptr()) == 0 {
            Kprintf(b"s147ctrl.irx: rpcserv-start\n\0".as_ptr());
            if (*s).g_rpc_started == 0 {
                do_rpc_start1();
                do_rpc_start2();
                CpuSuspendIntr(&mut state);
                (*s).g_rpc_started = 1;
                CpuResumeIntr(state);
            }
        }
        0
    }
}

/// `ctrl_drv_op_close`.
extern "C" fn ctrl_drv_op_close(_f: *mut IopFile) -> i32 {
    0
}

/// `ctrl_drv_op_read`.
extern "C" fn ctrl_drv_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        match unit {
            4 => {
                if size != 0x1C {
                    return -EINVAL;
                }
                let retres = ctrl_do_rtc_read(ptr as *mut u32);
                if retres < 0 {
                    Kprintf(
                        b"s147ctrl.irx: RTC Read failed (%d)\n\0".as_ptr(),
                        retres,
                    );
                }
                retres
            }
            12 => {
                if size != 2 {
                    return -EINVAL;
                }
                *ptr = mem_rd(MEM_SECURITY_UNLOCK_SET1);
                *ptr.add(1) = mem_rd(MEM_SECURITY_UNLOCK_SET2);
                2
            }
            _ => {
                if size != 1 {
                    return -EINVAL;
                }
                *ptr = mem_rd(unit as u32);
                1
            }
        }
    }
}

/// `ctrl_drv_op_write`.
extern "C" fn ctrl_drv_op_write(f: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    unsafe {
        let unit = (*f).unit;
        match unit {
            4 => {
                if size != 0x1C {
                    return -EINVAL;
                }
                let retres = ctrl_do_rtc_write(ptr as *const u32);
                if retres < 0 {
                    Kprintf(
                        b"s147ctrl.irx: RTC Write failed (%d)\n\0".as_ptr(),
                        retres,
                    );
                }
                retres
            }
            12 => {
                if size != 2 {
                    return -EINVAL;
                }
                mem_wr(MEM_SECURITY_UNLOCK_SET1, *ptr);
                mem_wr(MEM_SECURITY_UNLOCK_SET2, *ptr.add(1));
                2
            }
            _ => {
                if size != 1 {
                    return -EINVAL;
                }
                mem_wr(unit as u32, *ptr);
                1
            }
        }
    }
}

/// `create_ctrl_sema`.
fn create_ctrl_sema() -> i32 {
    unsafe {
        let s = st();
        let mut param = prussia_iop_kernel::sema::IopSema {
            attr: SA_THPRI,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*s).g_ctrl_sema_id = CreateSema(&mut param as *mut _ as *const c_void);
        if (*s).g_ctrl_sema_id < 0 {
            Kprintf(
                b"s147ctrl.irx: CreateSema error (%d)\n\0".as_ptr(),
                (*s).g_ctrl_sema_id,
            );
            return -1;
        }
        0
    }
}

/// Spin until the hardware timer reaches the next 0x40 tick.
unsafe fn wait_timer_tick() {
    let s = st();
    while GetTimerCounter((*s).g_timer_id) < (*s).g_max_timer_counter {}
    (*s).g_max_timer_counter += 0x40;
}

/// `ctrl_do_rtc_read`.
fn ctrl_do_rtc_read(rtcbuf: *mut u32) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_ctrl_sema_id);
        (*s).g_timer_id = AllocHardTimer(1, 0x20, 1);
        if (*s).g_timer_id < 0 {
            return (*s).g_timer_id;
        }
        (*s).g_max_timer_counter = 0x40;
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 1);
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 9);
        wait_timer_tick();
        *rtcbuf.add(6) = ctrl_do_rtc_read_inner(8, 0x7F) as u32;
        *rtcbuf.add(5) = ctrl_do_rtc_read_inner(8, 0x7F) as u32;
        *rtcbuf.add(4) = ctrl_do_rtc_read_inner(8, 0x3F) as u32;
        *rtcbuf.add(3) = ctrl_do_rtc_read_inner(4, 7) as u32;
        *rtcbuf.add(2) = ctrl_do_rtc_read_inner(8, 0x3F) as u32;
        *rtcbuf.add(1) = ctrl_do_rtc_read_inner(8, 0x1F) as u32;
        *rtcbuf = ctrl_do_rtc_read_inner(8, 0xFF) as u32;
        mem_wr(MEM_RTC_FLAG, 1);
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 1);
        wait_timer_tick();
        FreeHardTimer((*s).g_timer_id);
        (*s).g_max_timer_counter = 0;
        SignalSema((*s).g_ctrl_sema_id);
        0x1C
    }
}

/// `ctrl_do_rtc_read_inner`.
fn ctrl_do_rtc_read_inner(flgcnt: i32, flgmsk: i32) -> i32 {
    unsafe {
        let s = st();
        (*s).g_rtc_flag = 0;
        let mut i = 0;
        while i < flgcnt {
            mem_wr(MEM_RTC_FLAG, 0xB);
            wait_timer_tick();
            (*s).g_rtc_flag |= ((mem_rd(MEM_RTC_FLAG) & 1) as i32) << i;
            mem_wr(MEM_RTC_FLAG, 9);
            wait_timer_tick();
            i += 1;
        }
        (*s).g_rtc_flag & flgmsk
    }
}

/// `ctrl_do_rtc_write`.
fn ctrl_do_rtc_write(rtcbuf: *const u32) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_ctrl_sema_id);
        (*s).g_timer_id = AllocHardTimer(1, 0x20, 1);
        if (*s).g_timer_id < 0 {
            return (*s).g_timer_id;
        }
        (*s).g_max_timer_counter = 0x40;
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 5);
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 0xD);
        wait_timer_tick();
        ctrl_do_rtc_write_inner(*rtcbuf.add(6) as i32, 8, 0x7F);
        ctrl_do_rtc_write_inner(*rtcbuf.add(5) as i32, 8, 0x7F);
        ctrl_do_rtc_write_inner(*rtcbuf.add(4) as i32, 8, 0x3F);
        ctrl_do_rtc_write_inner(*rtcbuf.add(3) as i32, 4, 7);
        ctrl_do_rtc_write_inner(*rtcbuf.add(2) as i32, 8, 0x3F);
        ctrl_do_rtc_write_inner(*rtcbuf.add(1) as i32, 8, 0x1F);
        ctrl_do_rtc_write_inner(*rtcbuf as i32, 8, 0xFF);
        mem_wr(MEM_RTC_FLAG, 5);
        wait_timer_tick();
        mem_wr(MEM_RTC_FLAG, 1);
        wait_timer_tick();
        FreeHardTimer((*s).g_timer_id);
        (*s).g_max_timer_counter = 0;
        SignalSema((*s).g_ctrl_sema_id);
        0x1C
    }
}

/// `ctrl_do_rtc_write_inner`.
fn ctrl_do_rtc_write_inner(inflg: i32, flgcnt: i32, flgmsk: i32) {
    unsafe {
        let mut xval = (inflg & flgmsk) as u32;
        let mut i = 0;
        while i < flgcnt {
            mem_wr(MEM_RTC_FLAG, ((xval & 1) | 0xC) as u8);
            wait_timer_tick();
            mem_wr(MEM_RTC_FLAG, ((xval & 1) | 0xE) as u8);
            wait_timer_tick();
            xval >>= 1;
            i += 1;
        }
        mem_wr(MEM_RTC_FLAG, ((xval & 1) | 0xC) as u8);
        wait_timer_tick();
    }
}

/// `setup_sram_ioman_drv`.
fn setup_sram_ioman_drv(devpfx: *const u8, devname: *const u8) -> i32 {
    unsafe {
        let dev = sram_dev();
        (*dev).name = devpfx;
        (*dev).device_type = IOP_DT_FS;
        (*dev).version = 0;
        (*dev).desc = devname;
        (*dev).ops = &G_OPS_SRAM_IOMAN;
        DelDrv(devpfx);
        AddDrv(dev as *const IopDevice as *const c_void);
        0
    }
}

/// `sram_drv_op_open`.
extern "C" fn sram_drv_op_open(f: *mut IopFile, _name: *const u8, _flags: i32) -> i32 {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*f).privdata = AllocSysMemory(
            ALLOC_FIRST,
            core::mem::size_of::<SramPrivdata>() as i32,
            core::ptr::null_mut(),
        );
        CpuResumeIntr(state);
        let privdata = (*f).privdata as *mut SramPrivdata;
        (*privdata).m_curpos = 0;
        (*privdata).m_maxpos = 0x8000;
    }
    0
}

/// `sram_drv_op_close`.
extern "C" fn sram_drv_op_close(f: *mut IopFile) -> i32 {
    unsafe {
        if (*f).privdata.is_null() {
            return 0;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        FreeSysMemory((*f).privdata);
        CpuResumeIntr(state);
        (*f).privdata = core::ptr::null_mut();
    }
    0
}

/// `sram_drv_op_read`.
extern "C" fn sram_drv_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SramPrivdata;
        if (*privdata).m_curpos as i32 >= (*privdata).m_maxpos as i32 {
            return 0;
        }
        let sizeb = if ((*privdata).m_maxpos as i32) < (*privdata).m_curpos.wrapping_add(size as u32) as i32
        {
            (*privdata).m_maxpos.wrapping_sub((*privdata).m_curpos) as i32
        } else {
            size
        };
        memcpy(
            ptr,
            (SRAM_BASE + (*privdata).m_curpos) as *const u8,
            sizeb as usize,
        );
        (*privdata).m_curpos = (*privdata).m_curpos.wrapping_add(sizeb as u32);
        sizeb
    }
}

/// `sram_drv_op_write`.
extern "C" fn sram_drv_op_write(f: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SramPrivdata;
        if (*privdata).m_curpos as i32 >= (*privdata).m_maxpos as i32 {
            return 0;
        }
        let sizeb = if ((*privdata).m_maxpos as i32) < (*privdata).m_curpos.wrapping_add(size as u32) as i32
        {
            (*privdata).m_maxpos.wrapping_sub((*privdata).m_curpos) as i32
        } else {
            size
        };
        mem_wr(MEM_SRAM_WRITE_FLAG, 1);
        memcpy(
            (SRAM_BASE + (*privdata).m_curpos) as *mut u8,
            ptr,
            sizeb as usize,
        );
        mem_wr(MEM_SRAM_WRITE_FLAG, 0);
        (*privdata).m_curpos = (*privdata).m_curpos.wrapping_add(sizeb as u32);
        sizeb
    }
}

/// `sram_drv_op_lseek`.
extern "C" fn sram_drv_op_lseek(f: *mut IopFile, offset: i32, mode: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut SramPrivdata;
        match mode {
            SEEK_SET => (*privdata).m_curpos = offset as u32,
            SEEK_CUR => (*privdata).m_curpos = (*privdata).m_curpos.wrapping_add(offset as u32),
            SEEK_END => (*privdata).m_curpos = (*privdata).m_maxpos.wrapping_add(offset as u32),
            _ => return -EINVAL,
        }
        if ((*privdata).m_maxpos as i32) < (*privdata).m_curpos as i32 {
            (*privdata).m_curpos = (*privdata).m_maxpos;
            return -EINVAL;
        }
        (*privdata).m_curpos as i32
    }
}

// ---- RPC servers -------------------------------------------------------

/// `iop_thread_t` layout.
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `do_rpc_start1`.
fn do_rpc_start1() -> i32 {
    let mut thparam = IopThread {
        attr: TH_C,
        option: 0,
        thread: rpc_thread1 as *const c_void,
        stacksize: 0x800,
        priority: 10,
    };
    let thid = unsafe { CreateThread(&mut thparam as *mut IopThread as *mut c_void) };
    if thid <= 0 {
        return 1;
    }
    unsafe {
        StartThread(thid, core::ptr::null_mut());
    }
    0
}

/// `rpc_thread1`.
extern "C" fn rpc_thread1(_userdata: *mut c_void) {
    unsafe {
        let mut qd = SifRpcDataQueue::new();
        let mut sd = [
            SifRpcServerData::new(),
            SifRpcServerData::new(),
            SifRpcServerData::new(),
            SifRpcServerData::new(),
        ];
        sceSifInitRpc(0);
        sceSifSetRpcQueue(&mut qd, GetThreadId());
        sceSifRegisterRpc(&mut sd[0], 0x1470000, rpc_1470000_handler, G_RPC1_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRegisterRpc(&mut sd[1], 0x1470001, rpc_1470001_handler, G_RPC1_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRegisterRpc(&mut sd[2], 0x1470002, rpc_1470002_handler, G_RPC1_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRegisterRpc(&mut sd[3], 0x1470003, rpc_1470003_handler, G_RPC1_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRpcLoop(&mut qd);
    }
}

/// `rpc_1470000_handler`.
extern "C" fn rpc_1470000_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let b = buffer as *mut u8;
        match fno {
            1 => {
                mem_wr(MEM_LED, *b);
                *(buffer as *mut u32) = 0;
            }
            2 => {
                mem_wr(MEM_SECURITY_UNLOCK_UNLOCK, *b);
                *(buffer as *mut u32) = 0;
            }
            3 => {
                mem_wr(MEM_UNK03, *b);
                *(buffer as *mut u32) = 0;
            }
            4 => {
                mem_wr(MEM_RTC_FLAG, *b);
                *(buffer as *mut u32) = 0;
            }
            5 => {
                mem_wr(MEM_WATCHDOG_FLAG2, *b);
                *(buffer as *mut u32) = 0;
            }
            12 => {
                mem_wr(MEM_SECURITY_UNLOCK_SET1, *b);
                *(buffer as *mut u32) = 0;
            }
            13 => {
                mem_wr(MEM_SECURITY_UNLOCK_SET2, *b);
                *(buffer as *mut u32) = 0;
            }
            _ => *(buffer as *mut u32) = (-EINVAL) as u32,
        }
        buffer
    }
}

/// `rpc_1470001_handler`.
extern "C" fn rpc_1470001_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let b = buffer as *mut u8;
        let w = buffer as *mut u32;
        let val: u8 = match fno {
            0 => mem_rd(MEM_UNK00),
            1 => mem_rd(MEM_LED),
            2 => mem_rd(MEM_SECURITY_UNLOCK_UNLOCK),
            3 => mem_rd(MEM_UNK03),
            4 => mem_rd(MEM_RTC_FLAG),
            5 => mem_rd(MEM_WATCHDOG_FLAG2),
            6 => mem_rd(MEM_UNK06),
            12 => mem_rd(MEM_SECURITY_UNLOCK_SET1),
            13 => mem_rd(MEM_SECURITY_UNLOCK_SET2),
            _ => {
                *b = 0;
                *w.add(1) = (-EINVAL) as u32;
                return buffer;
            }
        };
        *b = val;
        *w.add(1) = 0;
        buffer
    }
}

/// `rpc_1470002_handler`.
extern "C" fn rpc_1470002_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        *(buffer as *mut u32) = if fno == 4 {
            ctrl_do_rtc_write(buffer as *const u32) as u32
        } else {
            (-EINVAL) as u32
        };
        buffer
    }
}

/// `rpc_1470003_handler`.
extern "C" fn rpc_1470003_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let w = buffer as *mut u32;
        if fno != 4 {
            let mut i = 0;
            while i < 7 {
                *w.add(i) = 0;
                i += 1;
            }
            *w.add(7) = (-EINVAL) as u32;
            return buffer;
        }
        *w.add(7) = ctrl_do_rtc_read(buffer as *mut u32) as u32;
        buffer
    }
}

/// `do_rpc_start2`.
fn do_rpc_start2() -> i32 {
    let mut thparam = IopThread {
        attr: TH_C,
        option: 0,
        thread: rpc_thread2 as *const c_void,
        stacksize: 0x800,
        priority: 10,
    };
    let thid = unsafe { CreateThread(&mut thparam as *mut IopThread as *mut c_void) };
    if thid <= 0 {
        return 1;
    }
    unsafe {
        StartThread(thid, core::ptr::null_mut());
    }
    0
}

/// `rpc_thread2`.
extern "C" fn rpc_thread2(_userdata: *mut c_void) {
    unsafe {
        let mut qd = SifRpcDataQueue::new();
        let mut sd = [SifRpcServerData::new(), SifRpcServerData::new()];
        sceSifInitRpc(0);
        sceSifSetRpcQueue(&mut qd, GetThreadId());
        sceSifRegisterRpc(&mut sd[0], 0x1470200, rpc_1470200_handler, G_RPC2_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRegisterRpc(&mut sd[1], 0x1470201, rpc_1470201_handler, G_RPC2_BUF.as_mut_ptr() as *mut c_void, None, core::ptr::null_mut(), &mut qd);
        sceSifRpcLoop(&mut qd);
    }
}

/// `rpc_1470200_handler`.
extern "C" fn rpc_1470200_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let w = buffer as *mut u32;
        if fno as u32 >= 3 {
            *w = u32::MAX;
            return buffer;
        }
        mem_wr(MEM_SRAM_WRITE_FLAG, 1);
        memcpy(
            (SRAM_BASE + *w.add(256)) as *mut u8,
            buffer as *const u8,
            *w.add(257) as usize,
        );
        mem_wr(MEM_SRAM_WRITE_FLAG, 0);
        *w = 0;
        buffer
    }
}

/// `rpc_1470201_handler`.
extern "C" fn rpc_1470201_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let w = buffer as *mut u32;
        if fno as u32 >= 3 {
            memset(buffer as *mut u8, 0, *w.add(1) as usize);
            *w.add(256) = u32::MAX;
            return buffer;
        }
        memcpy(
            buffer as *mut u8,
            (SRAM_BASE + *w) as *const u8,
            *w.add(1) as usize,
        );
        *w.add(256) = 0;
        buffer
    }
}
