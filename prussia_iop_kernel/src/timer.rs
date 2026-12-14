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

/// System status eventflag id (`GetSystemStatusFlag`, ordinal 41):
/// bits 0x100 (`sceSifInitCmd`) and 0x800 (`sceSifInitRpc`) are set by
/// the SIFCMD INIT_CMD handler.
pub fn system_status_flag() -> i32 {
    unsafe { imp::GetSystemStatusFlag() }
}
