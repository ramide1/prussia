//! `ata.c`: request thread, interrupt handler, probe and module
//! lifecycle for the arcade ATA driver.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    iReleaseWaitThread, iWakeupThread, CancelWakeupThread, ChangeThreadPriority, CpuResumeIntr,
    CpuSuspendIntr, CreateThread, DelayThread, DeleteThread, ExitThread, GetThreadId, Kprintf,
    SleepThread, StartThread, WakeupThread,
};
use prussia_iop_rt::imports::{
    acIntrDisable, acIntrEnable, acIntrRegister, acIntrRelease, acTimerAdd, acTimerRemove, printf,
};

use crate::{
    AcAtaH, AcAtaOps, AcQueue, AcTimerData, ATA_STAT_BUSY, ATA_BASE, TH_SELF,
};

/// `AC_INTR_NUM_ATA`.
const AC_INTR_NUM_ATA: i32 = 0;

/// `struct ata_softc`.
#[repr(C)]
pub struct AtaSoftc {
    requestq: AcQueue,
    active: u32,
    thid: i32,
    atah: *mut AcAtaH,
    cprio: u16,
    prio: u16,
    timer: AcTimerData,
}

static mut ATAC: AtaSoftc = AtaSoftc {
    requestq: AcQueue {
        q_prev: core::ptr::null_mut(),
        q_next: core::ptr::null_mut(),
    },
    active: 0,
    thid: 0,
    atah: core::ptr::null_mut(),
    cprio: 0,
    prio: 0,
    timer: AcTimerData {
        t_chain: AcQueue {
            q_prev: core::ptr::null_mut(),
            q_next: core::ptr::null_mut(),
        },
        t_deadline: 0,
        t_done: None,
        t_arg: core::ptr::null_mut(),
    },
};

#[inline(never)]
pub fn atac() -> *mut AtaSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(ATAC))
}

/// `ata_timer_done`: timeout callback for the command timer.
extern "C" fn ata_timer_done(_timer: *mut AcTimerData, arg: *mut c_void) {
    unsafe {
        let argp = arg as *mut AtaSoftc;
        let atah = (*argp).atah;
        let thid = (*argp).thid;
        Kprintf(b"acata:timer_done\n\0".as_ptr());
        (*atah).a_state = 511;
        if thid != 0 {
            iReleaseWaitThread(thid);
        }
    }
}

/// `ata_thread`: worker draining the ATA request queue.
extern "C" fn ata_thread(arg: *mut c_void) {
    unsafe {
        let argt = arg as *mut AtaSoftc;
        let thid = GetThreadId();
        (*argt).thid = thid;
        loop {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let q_next = (*argt).requestq.q_next;
            let mut atah: *mut AcAtaH = core::ptr::null_mut();
            if !q_next.is_null() {
                atah = q_next as *mut AcAtaH;
                if core::ptr::eq(argt, q_next as *mut AtaSoftc) {
                    atah = core::ptr::null_mut();
                    (*argt).requestq.q_prev = core::ptr::null_mut();
                    (*argt).requestq.q_next = core::ptr::null_mut();
                } else {
                    let next_ = (*q_next).q_next as *mut AcAtaH;
                    (*next_).a_chain.q_prev = (*q_next).q_prev;
                    (*argt).requestq.q_next = &mut (*next_).a_chain;
                }
            }
            (*argt).atah = atah;
            CpuResumeIntr(state);
            if !atah.is_null() {
                let mut tmout = (*atah).a_tmout;
                let a_ops = (*atah).a_ops as *const AcAtaOps;
                if tmout == 0 {
                    tmout = 5_000_000;
                }
                (*atah).a_state = 3;
                acTimerAdd(
                    &mut (*argt).timer as *mut AcTimerData as *mut c_void,
                    ata_timer_done as *mut c_void,
                    argt as *mut c_void,
                    tmout,
                );
                let mut v10 = ((*a_ops).ao_command.unwrap())(atah, 32, 78);
                acTimerRemove(&mut (*argt).timer as *mut AcTimerData as *mut c_void);
                if v10 < 0 {
                    if let Some(ao_error) = (*a_ops).ao_error {
                        acTimerAdd(
                            &mut (*argt).timer as *mut AcTimerData as *mut c_void,
                            ata_timer_done as *mut c_void,
                            argt as *mut c_void,
                            0xF_4240,
                        );
                        v10 = ao_error(atah, v10);
                        acTimerRemove(&mut (*argt).timer as *mut AcTimerData as *mut c_void);
                    }
                }
                (*argt).atah = core::ptr::null_mut();
                ((*a_ops).ao_done.unwrap())(atah, v10);
                CancelWakeupThread(TH_SELF);
            } else {
                SleepThread();
            }
            if thid != (*argt).thid {
                ExitThread();
            }
        }
    }
}

/// `ata_intr`: accore interrupt handler.
extern "C" fn ata_intr(arg: *mut c_void) -> i32 {
    unsafe {
        if !arg.is_null() {
            let argt = arg as *const AtaSoftc;
            let thid = (*argt).thid;
            core::ptr::write_volatile(0xB300_0000 as *mut u16, 0);
            if thid != 0 {
                iWakeupThread(thid);
            }
        }
    }
    1
}

/// `ata_request`: enqueue one request on the worker queue.
pub fn ata_request(atah: *mut AcAtaH, wakeup: unsafe extern "C" fn(i32) -> i32) -> i32 {
    unsafe {
        let at = atac();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut unit = 1u32;
        if ((*atah).a_flag & 0x10) != 0 {
            unit = 2;
        }
        let mut thid = (*at).thid;
        let mut wakeup: Option<unsafe extern "C" fn(i32) -> i32> = Some(wakeup);
        if ((*at).active & unit) == 0 {
            thid = 0;
        } else if (*at).thid == 0 {
            wakeup = None;
        } else {
            if !(*at).requestq.q_next.is_null() {
                wakeup = None;
            } else {
                (*at).requestq.q_prev = at as *mut AcQueue;
                (*at).requestq.q_next = at as *mut AcQueue;
            }
            let q_prev = (*at).requestq.q_prev;
            (*atah).a_chain.q_next = at as *mut AcQueue;
            (*atah).a_chain.q_prev = q_prev;
            (*q_prev).q_next = &mut (*atah).a_chain;
            (*at).requestq.q_prev = &mut (*atah).a_chain;
            if wakeup.is_some() {
                (*atah).a_state = 3;
            } else {
                (*atah).a_state = 1;
            }
        }
        CpuResumeIntr(state);
        if thid == 0 {
            return -6;
        }
        match wakeup {
            Some(w) => {
                w(thid);
                1
            }
            None => 0,
        }
    }
}

/// `iop_thread_t` layout used by `ata_thread_init` (thbase.h).
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `ata_thread_init`.
fn ata_thread_init(atacp: *mut AtaSoftc, priority: i32) -> i32 {
    let mut param = IopThread {
        attr: 0x200_0000,
        option: 0,
        thread: ata_thread as *const c_void,
        stacksize: 0x800,
        priority: priority as u32,
    };
    let th = unsafe { CreateThread(&mut param as *mut IopThread as *mut c_void) };
    if th > 0 {
        unsafe {
            StartThread(th, atacp as *mut c_void);
        }
    }
    th
}

/// `ata_probe`: detect the units present on the ATA bus.
#[no_mangle]
pub extern "C" fn ata_probe(_atareg: *mut u16) -> i32 {
    unsafe {
        while (atah_stat() & ATA_STAT_BUSY) != 0 {}
        core::ptr::write_volatile(0xB602_0000 as *mut u16, 4660);
        if core::ptr::read_volatile(0xB602_0000 as *const u16) != 52 {
            return 0;
        }
        core::ptr::write_volatile(0xB603_0000 as *mut u16, 18);
        if core::ptr::read_volatile(0xB603_0000 as *const u16) != 18 {
            return 0;
        }
        let mut active = 0;
        let mut unit = 0;
        core::ptr::write_volatile(0xB616_0000 as *mut u16, 2);
        core::ptr::write_volatile(0xB601_0000 as *mut u16, 0);
        let mut count = 0;
        while unit < 2 {
            core::ptr::write_volatile(0xB606_0000 as *mut u16, 16 * (unit != 0) as u16);
            core::ptr::write_volatile(0xB607_0000 as *mut u16, 0);
            core::ptr::write_volatile(0xB607_0000 as *mut u16, 0);
            while count <= 1_999_999 {
                if (atah_stat() & ATA_STAT_BUSY) == 0 {
                    break;
                }
                count += 1;
            }
            if count != 0 {
                active |= 1 << unit;
            }
            unit += 1;
            count = 0;
        }
        active
    }
}

/// ATA status register read (0xB6070000).
#[inline]
fn atah_stat() -> u16 {
    unsafe { core::ptr::read_volatile(0xB607_0000 as *const u16) }
}

/// `ata_module_optarg`.
fn ata_module_optarg(str_: *const u8, default_value: i32) -> i32 {
    let mut next: *mut u8 = core::ptr::null_mut();
    let result = crate::strtol(str_, &mut next);
    if next == str_ as *mut u8 {
        return default_value;
    }
    result
}

/// `acAtaModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acAtaModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        if acAtaModuleStatus() != 0 {
            return -16;
        }
        let at = atac();
        let mut cmdprio = (*at).cprio as i32;
        let mut prio = (*at).prio as i32;
        let mut delay = 2_000_000;
        if (*at).cprio == 0 {
            cmdprio = 32;
        }
        let mut index = 1;
        if (*at).prio == 0 {
            delay = 1_000_000;
            prio = 78;
        }
        let mut v11 = argv.add(1);
        while index < argc {
            let opt = *v11;
            if *opt == b'-' {
                let v13 = *opt.add(1) as i32;
                if v13 == 100 {
                    delay = ata_module_optarg(opt.add(2), delay);
                } else if v13 >= 101 {
                    if v13 == 112 {
                        prio = ata_module_optarg(opt.add(2), prio);
                    }
                } else if v13 == 99 {
                    cmdprio = ata_module_optarg(opt.add(2), cmdprio);
                }
            }
            v11 = v11.add(1);
            index += 1;
        }
        if prio < cmdprio {
            cmdprio = prio;
        }
        (*at).thid = 0;
        (*at).active = 0;
        (*at).cprio = cmdprio as u16;
        (*at).prio = prio as u16;
        (*at).requestq.q_prev = core::ptr::null_mut();
        (*at).requestq.q_next = core::ptr::null_mut();
        DelayThread(delay as u32);
        ChangeThreadPriority(TH_SELF, 123);
        let mut index_v12 = ata_probe(0xB600_0000 as *mut u16);
        (*at).active = index_v12 as u32;
        let msg: *const u8;
        if index_v12 == 0 {
            msg = b"probe device\0".as_ptr();
            (*at).active = 0;
        } else {
            index_v12 = acIntrRegister(AC_INTR_NUM_ATA, ata_intr as *mut c_void, at as *mut c_void);
            if index_v12 < 0 && index_v12 != -11 {
                msg = b"register intr\0".as_ptr();
                (*at).active = 0;
            } else {
                let v18 = ata_thread_init(at, prio);
                index_v12 = v18;
                if v18 <= 0 {
                    acIntrRelease(AC_INTR_NUM_ATA);
                    msg = b"init thread\0".as_ptr();
                    (*at).active = 0;
                } else {
                    (*at).thid = v18;
                    if acIntrEnable(AC_INTR_NUM_ATA) < 0 {
                        let thid = (*at).thid;
                        if thid > 0 {
                            (*at).thid = 0;
                            WakeupThread(thid);
                            let mut i = 1000;
                            loop {
                                DelayThread(i as u32);
                                let ret = DeleteThread(thid);
                                if ret == 0 {
                                    break;
                                }
                                printf(b"acata:term_thread: DELETE ret=%d\n\0".as_ptr(), ret);
                                i = 1_000_000;
                            }
                        }
                        acIntrRelease(AC_INTR_NUM_ATA);
                        msg = b"enable intr\0".as_ptr();
                        (*at).active = 0;
                    } else {
                        return 0;
                    }
                }
            }
        }
        printf(b"acata: %s: error %d\n\0".as_ptr(), msg, index_v12);
        -6
    }
}

/// `acAtaModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acAtaModuleStop() -> i32 {
    unsafe {
        if acAtaModuleStatus() == 0 {
            return 0;
        }
        let at = atac();
        let thid = (*at).thid;
        if (*at).thid > 0 {
            (*at).thid = 0;
            WakeupThread(thid);
            let mut i = 1000;
            loop {
                DelayThread(i as u32);
                let ret = DeleteThread(thid);
                if ret == 0 {
                    break;
                }
                printf(b"acata:term_thread: DELETE ret=%d\n\0".as_ptr(), ret);
                i = 1_000_000;
            }
        }
        acIntrDisable(AC_INTR_NUM_ATA);
        acIntrRelease(AC_INTR_NUM_ATA);
        (*at).active = 0;
        0
    }
}

/// `acAtaModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acAtaModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acAtaModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acAtaModuleStatus() -> i32 {
    unsafe {
        let at = atac();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut ret = 0;
        if (*at).thid != 0 {
            ret = 2;
            if (*at).requestq.q_next.is_null() {
                ret = 1;
            }
        }
        CpuResumeIntr(state);
        ret
    }
}

// Silence unused-import warnings for items used only by some paths.
const _: u32 = ATA_BASE;
