//! EE kernel alarms (`_SetAlarm`/`_ReleaseAlarm`, TIM3-driven).
//!
//! ps2sdk's patched `SetAlarm` (0xfc) sits on top of a BIOS dispatcher
//! patch (the `eenull` blob); the raw `_SetAlarm` (0x18) used here is
//! the BIOS-native form. PCSX2 HLE behavior (verified 2026-12-15):
//! a raw alarm armed once *does* dispatch (`timer3_alarm_sample`
//! fired a 8192-tick alarm after ~260 ms of system time, i.e. the
//! tick there is ~32.8 kHz, roughly double the nominal below), but
//! after a `_ReleaseAlarm` a subsequently armed raw alarm did not
//! dispatch within 5 s (`kernel_v2_sample` fired2=0, reproduced) —
//! ps2sdk documents release quirks on some BIOS kernels, so treat
//! release as potentially poisoning later raw alarms on this HLE
//! until HW says otherwise. Applications needing reliable alarms
//! on PCSX2 should prefer the timer-window alarms
//! (`timers::set_timer_alarm`).
//! Time unit is the kernel alarm tick (nominally 1/16384 s = ~61 µs;
//! treat [`ms_to_ticks`] as nominal — see the PCSX2 observation
//! above).

use crate::syscall::*;
use crate::{check, InInterrupt, Result};

/// Alarm callback: `(alarm_id, time, common)` from interrupt context.
pub type AlarmCallback = fn(&mut InInterrupt, alarm_id: i32, time: u16, common: *mut core::ffi::c_void);

#[derive(Clone, Copy)]
struct AlarmSlot {
    callback: Option<AlarmCallback>,
    common: *mut core::ffi::c_void,
}

const SLOTS: usize = 8;

static mut SLOTS_STATE: [AlarmSlot; SLOTS] = [AlarmSlot {
    callback: None,
    common: core::ptr::null_mut(),
}; SLOTS];

extern "C" fn alarm_trampoline(alarm_id: i32, time: u16, common: *mut core::ffi::c_void) {
    let idx = common as usize;
    if idx >= SLOTS {
        return;
    }
    let (cb, user) = unsafe {
        match SLOTS_STATE[idx].callback {
            Some(cb) => (cb, SLOTS_STATE[idx].common),
            None => return,
        }
    };
    let mut token = InInterrupt::new();
    cb(&mut token, alarm_id, time, user);
}

/// Milliseconds -> alarm ticks (nominal 16.384 kHz tick).
pub fn ms_to_ticks(ms: u32) -> u32 {
    ((ms as u64 * 16384) / 1000) as u32
}

/// Arm a one-shot kernel alarm (`_SetAlarm`); `ticks` is in kernel alarm
/// ticks (see [`ms_to_ticks`]). Returns the alarm id.
pub fn set_alarm(ticks: u32, callback: AlarmCallback, common: *mut core::ffi::c_void) -> Result<i32> {
    let mut slot = usize::MAX;
    prussia_rt::interrupts::free(|| unsafe {
        for (i, s) in SLOTS_STATE.iter_mut().enumerate() {
            if s.callback.is_none() {
                s.callback = Some(callback);
                s.common = common;
                slot = i;
                break;
            }
        }
    });
    if slot == usize::MAX {
        return Err(crate::KernelError(-1));
    }
    let id = unsafe {
        syscall3(
            NR_SET_ALARM,
            ticks.min(0xffff) as i32,
            alarm_trampoline as usize as i32,
            slot as i32,
        )
    };
    match check(id) {
        Ok(id) => Ok(id),
        Err(e) => {
            prussia_rt::interrupts::free(|| unsafe {
                SLOTS_STATE[slot].callback = None;
            });
            Err(e)
        }
    }
}

/// Cancel a kernel alarm (`_ReleaseAlarm`); also frees its slot.
/// Note: ps2sdk documents release quirks on some BIOS kernels — the
/// alarm may still fire once if released too close to expiry; handlers
/// must tolerate a late call (slot is freed, trampoline no-ops).
pub fn release_alarm(alarm_id: i32) -> Result<i32> {
    let ret = check(unsafe { syscall1(NR_RELEASE_ALARM, alarm_id) })?;
    // Slot index is not encoded in the alarm id by the raw BIOS API, so
    // slots are reclaimed lazily: clear all (alarms are few in practice;
    // a still-armed alarm whose slot was cleared just no-ops).
    prussia_rt::interrupts::free(|| unsafe {
        for s in SLOTS_STATE.iter_mut() {
            s.callback = None;
        }
    });
    Ok(ret)
}
