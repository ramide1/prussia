//! Tick source setup (`ssstart.c`): `SsStart`, `SsStart2` and the
//! interrupt trampoline `_SsTrapIntrProcIOP`.

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    CpuDisableIntr, CpuEnableIntr, EnableIntr, SetAlarm, SysClock, USec2SysClock,
};
use prussia_iop_kernel::vblank::{register_handler, VblankHandler};

use crate::state::st;
use crate::types::*;

/// `_SsTrapIntrProcIOP` (`ssstart.c`): tick trampoline, returning the
/// current tick interval for the kernel's next alarm.
pub extern "C" fn _SsTrapIntrProcIOP(userdata: *mut c_void) -> i32 {
    unsafe {
        if let Some(f) = st()._snd_seq_tick_env.m_tick_callback {
            f();
        }
        *(userdata as *const u32) as i32
    }
}

/// [`_SsTrapIntrProcIOP`] materialised in a single block so srxfixup keeps
/// its HI16/LO16 relocations paired.
#[inline(never)]
pub(crate) fn trap_intr_handler() -> VblankHandler {
    core::hint::black_box(_SsTrapIntrProcIOP)
}

/// Alarm-shaped trampoline (the C code casts `_SsTrapIntrProcIOP` to the
/// alarm callback type).
pub(crate) extern "C" fn alarm_cb(userdata: *mut c_void) -> u32 {
    _SsTrapIntrProcIOP(userdata) as u32
}

/// [`alarm_cb`] materialised in a single block for srxfixup's HI16/LO16
/// pairing.
#[inline(never)]
fn alarm_handler() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(alarm_cb)
}

/// `_SsStart` (`ssstart.c`, static).
unsafe fn _SsStart(start_param: i32) {
    let mut wait_tmp: i32 = 0;

    while wait_tmp < 999 {
        wait_tmp = core::hint::black_box(wait_tmp);
        wait_tmp += 1;
    }
    let mut rcount_target: u32 = 0x1046;
    let mut iop_clock: SysClock = core::mem::zeroed();

    st()._snd_seq_tick_env.m_alarm_tick = 6;
    st()._snd_seq_tick_env.m_vsync_tick = 0;
    st()._snd_seq_tick_env.m_unk11 = 0;
    st()._snd_seq_tick_env.m_vsync_callback = None;
    match st()._snd_seq_tick_env.m_tick_mode {
        SS_NOTICK0 => {
            st()._snd_seq_tick_env.m_alarm_tick = 127;
            return;
        }
        SS_TICK240 => {}
        SS_TICK120 => {
            rcount_target = 0x208C;
        }
        SS_TICKVSYNC => {
            st()._snd_seq_tick_env.m_alarm_tick = 0;
            if start_param == 0 {
                st()._snd_seq_tick_env.m_vsync_tick = 1;
            } else {
                rcount_target = 1;
            }
        }
        _ => {
            if st()._snd_seq_tick_env.m_manual_tick != 0 {
                return;
            }
            if st()._snd_seq_tick_env.m_tick_mode == 0 {
                // Upstream __builtin_trap().
                return;
            }
            rcount_target = -1000000i32 as u32;
        }
    }
    CpuDisableIntr();
    let interval_arg = core::ptr::addr_of_mut!(st()._snd_seq_interval) as *mut c_void;

    if st()._snd_seq_tick_env.m_vsync_tick != 0 {
        let _ = register_handler(0, 64, trap_intr_handler(), interval_arg);
        EnableIntr(0);
    } else if st()._snd_seq_tick_env.m_alarm_tick != 0 {
        USec2SysClock(rcount_target, &mut iop_clock);
        st()._snd_seq_interval = iop_clock.lo as i32;
        SetAlarm(&iop_clock, alarm_handler(), interval_arg);
    } else {
        EnableIntr(0);
        let _ = register_handler(0, 64, trap_intr_handler(), interval_arg);
    }
    CpuEnableIntr();
}

/// `SsStart` (`ssstart.c`).
pub unsafe fn SsStart() {
    _SsStart(1);
}

/// `SsStart2` (`ssstart.c`).
pub unsafe fn SsStart2() {
    _SsStart(0);
}

// The two helpers below are only built upstream with LIB_1300; they are
// kept for source parity.

static mut N_4: i32 = 0;

/// `_SsTrapIntrVSync` (`ssstart.c`, `LIB_1300` only).
pub extern "C" fn _SsTrapIntrVSync() {
    if let Some(f) = st()._snd_seq_tick_env.m_vsync_callback {
        f();
    }
    if let Some(f) = st()._snd_seq_tick_env.m_tick_callback {
        f();
    }
}

/// `_SsSeqCalledTbyT_1per2` (`ssstart.c`, `LIB_1300` only).
pub extern "C" fn _SsSeqCalledTbyT_1per2() {
    unsafe {
        if N_4 != 0 {
            N_4 = 0;
            if let Some(f) = st()._snd_seq_tick_env.m_tick_callback {
                f();
            }
        } else {
            N_4 = 1;
        }
    }
}
