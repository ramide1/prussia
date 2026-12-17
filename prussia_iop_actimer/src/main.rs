//! `Arcade_Timer` IOP module (ps2sdk `iop/arcade/actimer` port, v1.1):
//! arcade timer service. Implements a timer queue on top of a thbase
//! alarm: `acTimerAdd`/`acTimerRemove` manage deadline-ordered timers,
//! the alarm callback fires expired `done(timer, arg)` callbacks, and
//! the module lifecycle starts/stops the alarm. Exports (`actimer`
//! v1.1): `_start` (0), `acTimerModuleStart` (4), `acTimerModuleRestart`
//! (5), `acTimerModuleStop` (6), `acTimerModuleStatus` (7),
//! `acTimerAdd` (8), `acTimerRemove` (9).
//!
//! Transliteration of `timer.c` and `actimer-entry.c` (AFL 2.0,
//! ps2dev). The 64-bit system clock is compared as one `u64`, exactly
//! like upstream's `acTime`. Arcade hardware does not exist in this
//! environment: evidence is build + PCSX2 load.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CancelAlarm, CpuResumeIntr, CpuSuspendIntr, GetSystemTime, RegisterLibraryEntries, SetAlarm,
    SysClock, USec2SysClock,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Timer", 1, 1);

/// `acTime` (64-bit system clock).
type AcTime = u64;

/// `struct ac_queue`.
#[repr(C)]
pub struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `acTimerDone`.
type AcTimerDone = extern "C" fn(timer: AcTimerT, t_arg: *mut c_void);

/// `struct ac_timer`.
#[repr(C)]
pub struct AcTimer {
    t_chain: AcQueue,
    t_deadline: AcTime,
    t_done: Option<AcTimerDone>,
    t_arg: *mut c_void,
}

/// `acTimerT`.
pub type AcTimerT = *mut AcTimer;

/// `struct timer_softc`.
#[repr(C)]
struct TimerSoftc {
    waitq: AcQueue,
    tick: AcTime,
}

static mut TIMERC: TimerSoftc = TimerSoftc {
    waitq: AcQueue {
        q_prev: core::ptr::null_mut(),
        q_next: core::ptr::null_mut(),
    },
    tick: 0,
};

/// `black_box` accessor for the timer state.
#[inline(never)]
fn timerc() -> *mut TimerSoftc {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(TIMERC)) }
}

/// System clock to `acTime`.
fn clock_to_time(c: &SysClock) -> AcTime {
    c.lo as u64 | ((c.hi as u64) << 32)
}

/// `acTimerAdd` (export 8).
#[no_mangle]
pub extern "C" fn acTimerAdd(timer: AcTimerT, done: Option<AcTimerDone>, arg: *mut c_void, us: u32) -> i32 {
    unsafe {
        let tc = timerc();
        if (*tc).tick == 0 {
            return -6;
        }
        if timer.is_null() {
            return -22;
        }
        if done.is_none() {
            return -22;
        }
        (*timer).t_done = done;
        (*timer).t_arg = arg;
        let mut t = SysClock { lo: 0, hi: 0 };
        USec2SysClock(us, &mut t);
        (*timer).t_deadline = clock_to_time(&t);
        GetSystemTime(&mut t);
        (*timer).t_deadline += clock_to_time(&t);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let q_prev = (*tc).waitq.q_prev;
        (*timer).t_chain.q_next = core::ptr::addr_of_mut!((*tc).waitq);
        (*timer).t_chain.q_prev = q_prev;
        (*q_prev).q_next = core::ptr::addr_of_mut!((*timer).t_chain);
        (*tc).waitq.q_prev = core::ptr::addr_of_mut!((*timer).t_chain);
        CpuResumeIntr(state);
    }
    0
}

/// `acTimerRemove` (export 9).
#[no_mangle]
pub extern "C" fn acTimerRemove(timer: AcTimerT) -> i32 {
    unsafe {
        let tc = timerc();
        if (*tc).tick == 0 {
            return -6;
        }
        if timer.is_null() {
            return -22;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        if (*timer).t_deadline != 0 {
            let next = (*timer).t_chain.q_next;
            let prev = (*timer).t_chain.q_prev;
            (*prev).q_next = next;
            (*next).q_prev = prev;
        }
        CpuResumeIntr(state);
    }
    0
}

/// `timer_handler`: thbase alarm callback.
extern "C" fn timer_handler(arg: *mut c_void) -> u32 {
    unsafe {
        let argt = arg as *mut TimerSoftc;
        let mut v9 = SysClock { lo: 0, hi: 0 };
        GetSystemTime(&mut v9);
        let current = clock_to_time(&v9);
        if (*argt).tick == 0 {
            return 0;
        }
        let mut timer = (*argt).waitq.q_next as AcTimerT;
        while argt as *mut c_void != timer as *mut c_void {
            let q_next = (*timer).t_chain.q_next as AcTimerT;
            if current >= (*timer).t_deadline {
                let q_prev = (*timer).t_chain.q_prev;
                (*q_prev).q_next = core::ptr::addr_of_mut!((*q_next).t_chain);
                (*q_next).t_chain.q_prev = q_prev;
                let t_done = (*timer).t_done;
                let t_arg = (*timer).t_arg;
                (*timer).t_deadline = 0;
                if let Some(f) = t_done {
                    f(timer, t_arg);
                }
            }
            timer = q_next;
        }
        (*argt).tick as u32
    }
}

/// Function-pointer accessor for `timer_handler`: materializing the
/// address inside a non-inlined function keeps its HI16/LO16 pair
/// adjacent (the call-site pair otherwise straddles the `jal`).
#[inline(never)]
fn timer_handler_ptr() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(timer_handler)
}

/// `strtol(s, &next, 10)` returning `(value, end)`.
unsafe fn strtol_end(s: *const u8) -> (i32, *const u8) {
    let mut p = s;
    while *p == b' ' || *p == b'\t' || *p == b'\n' || *p == b'\r' {
        p = p.add(1);
    }
    let mut neg = false;
    if *p == b'-' {
        neg = true;
        p = p.add(1);
    } else if *p == b'+' {
        p = p.add(1);
    }
    let mut v: i32 = 0;
    while p.read().is_ascii_digit() {
        v = v.wrapping_mul(10).wrapping_add((*p - b'0') as i32);
        p = p.add(1);
    }
    (if neg { -v } else { v }, p)
}

/// `acTimerModuleStart` (export 4).
#[no_mangle]
pub extern "C" fn acTimerModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let tc = timerc();
        let mut tick: i32 = 1_000_000;
        if (*tc).tick != 0 {
            return -16;
        }
        if argc >= 2 {
            let s = *argv.add(1);
            let (v, next) = strtol_end(s);
            tick = v;
            if next == s {
                tick = 1_000_000;
            } else if tick < 1000 {
                tick = 1000;
            }
        }
        (*tc).tick = 0;
        (*tc).waitq.q_prev = core::ptr::addr_of_mut!((*tc).waitq);
        (*tc).waitq.q_next = core::ptr::addr_of_mut!((*tc).waitq);
        let mut t = SysClock { lo: 0, hi: 0 };
        USec2SysClock(tick as u32, &mut t);
        let v5 = SetAlarm(&t, timer_handler_ptr(), tc as *mut c_void);
        if v5 == -400 {
            return -12;
        }
        let mut v6 = 0;
        if v5 == -104 {
            CancelAlarm(timer_handler_ptr(), tc as *mut c_void);
            SetAlarm(&t, timer_handler_ptr(), tc as *mut c_void);
            v6 = 0;
        }
        (*tc).tick = clock_to_time(&t);
        v6
    }
}

/// `acTimerModuleStop` (export 6).
#[no_mangle]
pub extern "C" fn acTimerModuleStop() -> i32 {
    unsafe {
        let tc = timerc();
        if (*tc).tick != 0 {
            CancelAlarm(timer_handler_ptr(), tc as *mut c_void);
            (*tc).tick = 0;
        }
    }
    0
}

/// `acTimerModuleRestart` (export 5).
#[no_mangle]
pub extern "C" fn acTimerModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acTimerModuleStatus` (export 7).
#[no_mangle]
pub extern "C" fn acTimerModuleStatus() -> i32 {
    unsafe {
        let tc = timerc();
        if (*tc).tick != 0 {
            1
        } else {
            0
        }
    }
}

extern "C" {
    /// `actimer` v1.1 export table (defined in asm below).
    static _exp_actimer: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_actimer))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acTimerEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acTimerModuleStart(argc, argv);
    if ret < 0 {
        return ret;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    MODULE_RESIDENT_END
}

// actimer v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_actimer\n",
    "_exp_actimer:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"actimer\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acTimerModuleStart\n",
    ".word acTimerModuleRestart\n",
    ".word acTimerModuleStop\n",
    ".word acTimerModuleStatus\n",
    ".word acTimerAdd\n",
    ".word acTimerRemove\n",
    ".word 0\n",
);