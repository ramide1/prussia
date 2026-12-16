//! IOP kernel timers (`thbase` timer functions: `GetSystemTime`,
//! `SetAlarm`/`CancelAlarm`, `USec2SysClock`/`SysClock2USec`).

use crate::imports as imp;
use crate::imports::SysClock;
use crate::{check, InInterrupt, Result};

/// Alarm callback: `(arg)` in interrupt context; return value is
/// reserved (0 in ps2sdk). C ABI, like the kernel's own callback.
pub type AlarmHandler = extern "C" fn(*mut core::ffi::c_void) -> u32;

/// Current kernel system clock (`GetSystemTime`, thbase ordinal 34).
pub fn get_system_time() -> SysClock {
    let mut clock = SysClock::default();
    unsafe {
        let _ = imp::GetSystemTime(&mut clock);
    }
    clock
}

/// Convert microseconds to a kernel clock duration
/// (`USec2SysClock`, ordinal 39).
pub fn usec_to_sysclock(usec: u32) -> SysClock {
    let mut clock = SysClock::default();
    unsafe {
        imp::USec2SysClock(usec, &mut clock);
    }
    clock
}

/// Convert a kernel clock duration to `(sec, usec)`
/// (`SysClock2USec`, ordinal 40).
pub fn sysclock_to_usec(clock: &SysClock) -> (u32, u32) {
    let (mut sec, mut usec) = (0u32, 0u32);
    unsafe {
        imp::SysClock2USec(clock, &mut sec, &mut usec);
    }
    (sec, usec)
}

/// Arm a one-shot kernel alarm at `when` (`SetAlarm`, ordinal 35):
/// `handler(arg)` runs in interrupt context at that system-clock time.
pub fn set_alarm(when: &SysClock, handler: AlarmHandler, arg: *mut core::ffi::c_void) -> Result<()> {
    check(unsafe { imp::SetAlarm(when, handler, arg) }).map(|_| ())
}

/// `iSetAlarm` (ordinal 36), from interrupt context.
pub fn i_set_alarm(
    _token: &InInterrupt,
    when: &SysClock,
    handler: AlarmHandler,
    arg: *mut core::ffi::c_void,
) -> Result<()> {
    check(unsafe { imp::iSetAlarm(when, handler, arg) }).map(|_| ())
}

/// Cancel a pending alarm (`CancelAlarm`, ordinal 37).
pub fn cancel_alarm(handler: AlarmHandler, arg: *mut core::ffi::c_void) -> Result<()> {
    check(unsafe { imp::CancelAlarm(handler, arg) }).map(|_| ())
}

/// `iCancelAlarm` (ordinal 38), from interrupt context.
pub fn i_cancel_alarm(
    _token: &InInterrupt,
    handler: AlarmHandler,
    arg: *mut core::ffi::c_void,
) -> Result<()> {
    check(unsafe { imp::iCancelAlarm(handler, arg) }).map(|_| ())
}

/// Hard-timer handler (`unsigned int (*)(void *userdata)`,
/// xtimrman): runs in interrupt context on compare/overflow.
pub type HardTimerHandler = extern "C" fn(*mut core::ffi::c_void) -> u32;

/// Timer source `TC_SYSCLOCK` (36.864 MHz).
pub const TC_SYSCLOCK: i32 = 1;
/// Timer source `TC_PIXEL` (13.5 MHz).
pub const TC_PIXEL: i32 = 2;
/// Timer source `TC_HLINE`.
pub const TC_HLINE: i32 = 4;

/// Timers table pointer (`GetTimersTable`, timrman ordinal 3).
pub fn timers_table() -> *mut core::ffi::c_void {
    unsafe { imp::GetTimersTable() }
}

/// Allocate a hard timer (`AllocHardTimer`, timrman ordinal 4):
/// returns the timer id (or the negative kernel error).
pub fn alloc_hard_timer(source: i32, size: i32, prescale: i32) -> Result<i32> {
    check(unsafe { imp::AllocHardTimer(source, size, prescale) })
}

/// Find an allocated-compatible timer (`ReferHardTimer`, 5):
/// returns a timer id matching source/size/mode mask, or -1.
pub fn refer_hard_timer(source: i32, size: i32, mode: i32, modemask: i32) -> i32 {
    unsafe { imp::ReferHardTimer(source, size, mode, modemask) }
}

/// Free a hard timer (`FreeHardTimer`, ordinal 6).
pub fn free_hard_timer(timid: i32) -> Result<()> {
    check(unsafe { imp::FreeHardTimer(timid) }).map(|_| ())
}

/// Set timer mode bits (`SetTimerMode`, ordinal 7; void upstream).
pub fn set_timer_mode(timid: i32, mode: i32) {
    unsafe { imp::SetTimerMode(timid, mode) }
}

/// Timer status bits (`GetTimerStatus`, ordinal 8).
pub fn get_timer_status(timid: i32) -> u32 {
    unsafe { imp::GetTimerStatus(timid) }
}

/// Set the counter (`SetTimerCounter`, ordinal 9; void upstream).
pub fn set_timer_counter(timid: i32, count: u32) {
    unsafe { imp::SetTimerCounter(timid, count) }
}

/// Current counter (`GetTimerCounter`, ordinal 10).
pub fn get_timer_counter(timid: i32) -> u32 {
    unsafe { imp::GetTimerCounter(timid) }
}

/// Set the compare value (`SetTimerCompare`, ordinal 11).
pub fn set_timer_compare(timid: i32, compare: u32) {
    unsafe { imp::SetTimerCompare(timid, compare) }
}

/// Current compare value (`GetTimerCompare`, ordinal 12).
pub fn get_timer_compare(timid: i32) -> u32 {
    unsafe { imp::GetTimerCompare(timid) }
}

/// Set a hold/register-gate mode (`SetHoldMode`, ordinal 13).
pub fn set_hold_mode(holdnum: i32, mode: i32) {
    unsafe { imp::SetHoldMode(holdnum, mode) }
}

/// Current hold mode (`GetHoldMode`, ordinal 14).
pub fn get_hold_mode(holdnum: i32) -> u32 {
    unsafe { imp::GetHoldMode(holdnum) }
}

/// Hold register (`GetHoldReg`, ordinal 15).
pub fn get_hold_reg(holdnum: i32) -> u32 {
    unsafe { imp::GetHoldReg(holdnum) }
}

/// Interrupt code for a timer (`GetHardTimerIntrCode`, ordinal 16).
pub fn hard_timer_intr_code(timid: i32) -> i32 {
    unsafe { imp::GetHardTimerIntrCode(timid) }
}

/// Current timer mode (xtimrman ordinal 17).
pub fn get_timer_mode(timid: i32) -> u32 {
    unsafe { imp::GetTimerMode(timid) }
}

/// Counter read function pointer (xtimrman ordinal 18):
/// returns the timer's read routine address (opaque; call it
/// only with the upstream ABI for that timer).
pub fn timer_read_func(timid: i32) -> *const core::ffi::c_void {
    unsafe { imp::GetTimerReadFunc(timid) }
}

/// Register the compare handler (xtimrman ordinal 20).
pub fn set_timer_handler(
    timid: i32,
    comparevalue: u32,
    handler: HardTimerHandler,
    common: *mut core::ffi::c_void,
) -> Result<()> {
    check(unsafe { imp::SetTimerHandler(timid, comparevalue, handler, common) }).map(|_| ())
}

/// Register the overflow handler (xtimrman ordinal 21).
pub fn set_overflow_handler(timid: i32, handler: HardTimerHandler, common: *mut core::ffi::c_void) -> Result<()> {
    check(unsafe { imp::SetOverflowHandler(timid, handler, common) }).map(|_| ())
}

/// One-shot timer setup combining alloc+mode (xtimrman ordinal 22;
/// upstream replaces the older multi-call setup sequence).
pub fn setup_hard_timer(timid: i32, source: i32, mode: i32, prescale: i32) -> Result<()> {
    check(unsafe { imp::SetupHardTimer(timid, source, mode, prescale) }).map(|_| ())
}

/// Start counting (`StartHardTimer`, xtimrman ordinal 23).
pub fn start_hard_timer(timid: i32) -> Result<()> {
    check(unsafe { imp::StartHardTimer(timid) }).map(|_| ())
}

/// Stop counting (`StopHardTimer`, xtimrman ordinal 24).
pub fn stop_hard_timer(timid: i32) -> Result<()> {
    check(unsafe { imp::StopHardTimer(timid) }).map(|_| ())
}

/// System status eventflag id (`GetSystemStatusFlag`, ordinal 41):
/// bits 0x100 (`sceSifInitCmd`) and 0x800 (`sceSifInitRpc`) are set by
/// the SIFCMD INIT_CMD handler.
pub fn system_status_flag() -> i32 {
    unsafe { imp::GetSystemStatusFlag() }
}
