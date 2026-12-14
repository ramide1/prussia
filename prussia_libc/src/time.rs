//! Time functions (`clock`, `time`, `gettimeofday`, `usleep`,
//! `nanosleep`) over the EE kernel system timer. `time()` returns
//! seconds since kernel-timer start — document deviation: no RTC
//! epoch is read, so values are monotonic but not wall-clock.

use core::sync::atomic::{AtomicBool, Ordering};
use prussia_kernel::timers;

static TIMER_INITED: AtomicBool = AtomicBool::new(false);

pub(crate) fn ensure_timer() {
    if !TIMER_INITED.load(Ordering::SeqCst) {
        let _ = timers::init_system_time();
        TIMER_INITED.store(true, Ordering::SeqCst);
    }
}

/// Microseconds since kernel-timer start.
pub fn now_micros() -> u64 {
    ensure_timer();
    let (sec, usec) = timers::busclock_to_usec(timers::get_system_time());
    sec as u64 * 1_000_000 + usec as u64
}

/// `CLOCKS_PER_SEC` for `clock()` (microsecond units).
pub const CLOCKS_PER_SEC: i64 = 1_000_000;

/// Processor time since boot in microseconds (`clock`).
#[no_mangle]
pub extern "C" fn clock() -> i64 {
    now_micros() as i64
}

/// Seconds since kernel-timer start (`time`); writes through `timer`
/// when non-null.
#[no_mangle]
pub extern "C" fn time(timer: *mut i64) -> i64 {
    let sec = (now_micros() / 1_000_000) as i64;
    if !timer.is_null() {
        unsafe {
            *timer = sec;
        }
    }
    sec
}

/// `struct timeval` for `gettimeofday`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Timeval {
    /// Seconds part.
    pub tv_sec: i64,
    /// Microseconds part.
    pub tv_usec: i64,
}

/// Fill `tv` from the kernel timer (`gettimeofday`, tz ignored).
#[no_mangle]
pub extern "C" fn gettimeofday(tv: *mut Timeval, _tz: *mut core::ffi::c_void) -> i32 {
    if tv.is_null() {
        return -1;
    }
    let us = now_micros();
    unsafe {
        (*tv).tv_sec = (us / 1_000_000) as i64;
        (*tv).tv_usec = (us % 1_000_000) as i64;
    }
    0
}

/// Sleep `usec` microseconds (`usleep`): busy-wait via the kernel
/// timer (`delay_thread`), as documented for the EE target.
#[no_mangle]
pub extern "C" fn usleep(usec: u32) -> i32 {
    ensure_timer();
    let _ = timers::delay_thread(usec as i32);
    0
}

/// `struct timespec` for `nanosleep`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Timespec {
    /// Seconds part.
    pub tv_sec: i64,
    /// Nanoseconds part.
    pub tv_nsec: i64,
}

/// Sleep for `req` (`nanosleep`); `rem` is left untouched (sleep is
/// busy-waited to completion, never interrupted).
#[no_mangle]
pub extern "C" fn nanosleep(req: *const Timespec, _rem: *mut Timespec) -> i32 {
    if req.is_null() {
        crate::errno::set(22); // EINVAL
        return -1;
    }
    let (sec, nsec) = unsafe { ((*req).tv_sec, (*req).tv_nsec) };
    if sec < 0 || !(0..1_000_000_000).contains(&nsec) {
        crate::errno::set(22);
        return -1;
    }
    let usec = sec as u64 * 1_000_000 + (nsec as u64) / 1_000;
    // delay_thread takes i32 microseconds; chunk long sleeps.
    let mut left = usec;
    while left > 0 {
        let chunk = core::cmp::min(left, i32::MAX as u64) as i32;
        let _ = timers::delay_thread(chunk);
        left -= chunk as u64;
    }
    0
}
