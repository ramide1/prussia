//! Time functions (`clock`, `time`, `gettimeofday`, `usleep`,
//! `nanosleep`, `gmtime`, `mktime`, ...).
//!
//! Wall clock: `time()`/`gettimeofday()` return a real Unix epoch
//! anchored to the Mechacon RTC (read once via `sceCdReadClock` jump
//! through the CDVD SCMD server, like ps2sdk's `ps2time`; the RTC
//! wall time is interpreted as JST/UTC+9, matching upstream). The
//! RTC has one-second resolution, so the sub-second part comes from
//! the monotonic kernel timer. If the RTC cannot be read (e.g.
//! PCSX2 `-elf`, where late-loaded IOP modules do not execute), the
//! offset stays 0 and values fall back to seconds since kernel-timer
//! start — monotonic, but not wall-clock (documented deviation).
//! Call [`refresh_rtc`] after loading the CDVD modules to re-anchor.
//!
//! Calendar conversions (`gmtime`/`mktime`/`localtime`) are UTC-based
//! (this glue has no TZ database; the only zone assumption is the
//! JST interpretation of the raw RTC above).

use core::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use prussia_kernel::timers;

static TIMER_INITED: AtomicBool = AtomicBool::new(false);
static RTC_TRIED: AtomicBool = AtomicBool::new(false);
/// RTC offset in seconds (fits i32 until 2038; this target has no
/// 64-bit atomics).
static RTC_OFFSET_SEC: AtomicI32 = AtomicI32::new(0);
static RTC_LOCK: AtomicBool = AtomicBool::new(false);

pub(crate) fn ensure_timer() {
    if !TIMER_INITED.load(Ordering::SeqCst) {
        let _ = timers::init_system_time();
        TIMER_INITED.store(true, Ordering::SeqCst);
    }
}

/// Microseconds since kernel-timer start (monotonic).
pub fn now_micros() -> u64 {
    ensure_timer();
    let (sec, usec) = timers::busclock_to_usec(timers::get_system_time());
    sec as u64 * 1_000_000 + usec as u64
}

static RTC_WORKER_RESULT: AtomicI32 = AtomicI32::new(0);
static RTC_WORKER_DONE: AtomicBool = AtomicBool::new(false);

extern "C" fn rtc_worker(_arg: *mut core::ffi::c_void) -> ! {
    let mut epoch: Option<i64> = None;
    if let Ok(mut cdvd) = prussia_devices::cdvd::Cdvd::init() {
        if let Ok(clock) = cdvd.read_clock() {
            if (1..=12).contains(&clock.month)
                && (1..=31).contains(&clock.day)
                && clock.hour <= 23
                && clock.minute <= 59
                && clock.second <= 59
            {
                epoch = Some(
                    epoch_from_civil(
                        2000 + clock.year as i64,
                        clock.month as i64,
                        clock.day as i64,
                        clock.hour as i64,
                        clock.minute as i64,
                        clock.second as i64,
                    ) - 9 * 3600, // RTC wall time is JST, as in ps2time
                );
            }
        }
    }
    if let Some(e) = epoch {
        RTC_WORKER_RESULT.store(e as i32, Ordering::SeqCst);
    }
    RTC_WORKER_DONE.store(true, Ordering::SeqCst);
    prussia_kernel::thread::exit_thread();
}

/// Re-read the Mechacon RTC and re-anchor the wall clock.
/// Returns true when a plausible RTC reading was applied.
/// Safe to call after the CDVD IOP modules are loaded; failures
/// keep the previous (or zero) offset.
///
/// The read runs on a watchdog thread with a short budget: a
/// synchronous SIF RPC to an absent/silent CDVD server (e.g. on
/// PCSX2 `-elf`, where the BIOS CDVD stack may never answer) must
/// never hang `time()` callers. On timeout the worker is simply
/// abandoned, blocked in its RPC forever (its stack/packets leak
/// once, by design; terminating a thread wedged in a kernel
/// syscall proved unreliable on PCSX2's HLE kernel).
pub fn refresh_rtc() -> bool {
    // Spin lock: refresh does SIF RPCs and must not race itself.
    // Test-and-set under interrupts::free (no LL/SC CAS: PCSX2's
    // R5900 recompiler rejects LL/SC sequences).
    loop {
        let acquired = prussia_rt::interrupts::free(|| {
            if RTC_LOCK.load(Ordering::SeqCst) {
                false
            } else {
                RTC_LOCK.store(true, Ordering::SeqCst);
                true
            }
        });
        if acquired {
            break;
        }
        core::hint::spin_loop();
    }
    let mono_before = now_micros();
    let mut ok = false;
    RTC_WORKER_RESULT.store(0, Ordering::SeqCst);
    RTC_WORKER_DONE.store(false, Ordering::SeqCst);
    let stack: &'static mut [u8] =
        alloc::boxed::Box::leak(alloc::vec![0u8; 32 * 1024].into_boxed_slice());
    match prussia_kernel::thread::Thread::create(rtc_worker, stack, 32) {
        Ok(thread) => {
            if thread.start(core::ptr::null_mut()).is_ok() {
                let deadline = mono_before + 1_500_000;
                while !RTC_WORKER_DONE.load(Ordering::SeqCst) && now_micros() < deadline {
                    let _ = timers::delay_thread(5000);
                }
                if RTC_WORKER_DONE.load(Ordering::SeqCst) {
                    let epoch = RTC_WORKER_RESULT.load(Ordering::SeqCst) as i64;
                    if epoch != 0 {
                        let offset = epoch - (mono_before / 1_000_000) as i64;
                        RTC_OFFSET_SEC.store(offset as i32, Ordering::SeqCst);
                        ok = true;
                    }
                    // Worker exited by itself; dropping deletes it.
                    drop(thread);
                } else {
                    // Abandon the wedged worker (see doc comment).
                    core::mem::forget(thread);
                }
            } else {
                drop(thread);
            }
        }
        Err(_) => {}
    }
    RTC_TRIED.store(true, Ordering::SeqCst);
    RTC_LOCK.store(false, Ordering::SeqCst);
    ok
}

fn ensure_rtc() {
    if !RTC_TRIED.load(Ordering::SeqCst) {
        let _ = refresh_rtc();
    }
}

/// Wall-clock microseconds since the Unix epoch (RTC-anchored;
/// falls back to monotonic time when the RTC is unreadable).
pub fn wall_now_us() -> i64 {
    ensure_rtc();
    now_micros() as i64 + RTC_OFFSET_SEC.load(Ordering::SeqCst) as i64 * 1_000_000
}

/// True when the wall clock is anchored to the RTC (vs monotonic fallback).
pub fn rtc_anchored() -> bool {
    ensure_rtc();
    RTC_OFFSET_SEC.load(Ordering::SeqCst) != 0
}

/// `CLOCKS_PER_SEC` for `clock()` (microsecond units).
pub const CLOCKS_PER_SEC: i64 = 1_000_000;

/// Processor time since boot in microseconds (`clock`, monotonic).
#[no_mangle]
pub extern "C" fn clock() -> i64 {
    now_micros() as i64
}

/// Wall-clock seconds since the Unix epoch (`time`); writes through
/// `timer` when non-null.
#[no_mangle]
pub extern "C" fn time(timer: *mut i64) -> i64 {
    let sec = wall_now_us().div_euclid(1_000_000);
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

/// Fill `tv` from the wall clock (`gettimeofday`, tz ignored).
#[no_mangle]
pub extern "C" fn gettimeofday(tv: *mut Timeval, _tz: *mut core::ffi::c_void) -> i32 {
    if tv.is_null() {
        return -1;
    }
    let us = wall_now_us();
    unsafe {
        (*tv).tv_sec = us.div_euclid(1_000_000);
        (*tv).tv_usec = us.rem_euclid(1_000_000);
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

// --- Calendar conversions (UTC) -------------------------------------------

/// C `struct tm` (9 ints, newlib layout without gmtoff/zone fields
/// on this target).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Tm {
    /// Seconds [0,60].
    pub tm_sec: i32,
    /// Minutes [0,59].
    pub tm_min: i32,
    /// Hour [0,23].
    pub tm_hour: i32,
    /// Day of month [1,31].
    pub tm_mday: i32,
    /// Month [0,11].
    pub tm_mon: i32,
    /// Years since 1900.
    pub tm_year: i32,
    /// Day of week [0,6] (Sunday = 0).
    pub tm_wday: i32,
    /// Day of year [0,365].
    pub tm_yday: i32,
    /// DST flag (always 0 here).
    pub tm_isdst: i32,
}

/// Days from civil date (Hinnant's algorithm); 1970-01-01 = 0.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y_adj = if m <= 2 { y - 1 } else { y };
    let era = y_adj.div_euclid(400);
    let yoe = y_adj - era * 400; // [0,399]
    let mp = (m + 9).rem_euclid(12); // [0,11] Mar=0
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Inverse of [`days_from_civil`]: (year, month 1..12, day).
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097; // [0,146096]
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// Epoch seconds for a civil date-time (fields may be normalized by
/// the caller; this helper does not normalize).
pub fn epoch_from_civil(year: i64, month: i64, day: i64, hour: i64, min: i64, sec: i64) -> i64 {
    days_from_civil(year, month, day) * 86_400 + hour * 3600 + min * 60 + sec
}

fn tm_from_epoch(t: i64) -> Tm {
    let days = t.div_euclid(86_400);
    let secs = t.rem_euclid(86_400);
    let (y, m, d) = civil_from_days(days);
    let jan1 = days_from_civil(y, 1, 1);
    Tm {
        tm_sec: (secs % 60) as i32,
        tm_min: ((secs / 60) % 60) as i32,
        tm_hour: (secs / 3600) as i32,
        tm_mday: d as i32,
        tm_mon: (m - 1) as i32,
        tm_year: (y - 1900) as i32,
        tm_wday: (days + 4).rem_euclid(7) as i32, // 1970-01-01 = Thursday
        tm_yday: (days - jan1) as i32,
        tm_isdst: 0,
    }
}

static mut GMTIME_BUF: Tm = Tm {
    tm_sec: 0,
    tm_min: 0,
    tm_hour: 0,
    tm_mday: 0,
    tm_mon: 0,
    tm_year: 0,
    tm_wday: 0,
    tm_yday: 0,
    tm_isdst: 0,
};
static mut LOCALTIME_BUF: Tm = Tm {
    tm_sec: 0,
    tm_min: 0,
    tm_hour: 0,
    tm_mday: 0,
    tm_mon: 0,
    tm_year: 0,
    tm_wday: 0,
    tm_yday: 0,
    tm_isdst: 0,
};

/// `gmtime_r`: break down `t` (UTC) into `out`.
#[no_mangle]
pub extern "C" fn gmtime_r(t: *const i64, out: *mut Tm) -> *mut Tm {
    if t.is_null() || out.is_null() {
        return core::ptr::null_mut();
    }
    unsafe {
        *out = tm_from_epoch(*t);
    }
    out
}

/// `gmtime`: break down `t` (UTC) into a static buffer.
#[no_mangle]
pub extern "C" fn gmtime(t: *const i64) -> *mut Tm {
    if t.is_null() {
        return core::ptr::null_mut();
    }
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(GMTIME_BUF) };
    *buf = tm_from_epoch(unsafe { *t });
    buf as *mut Tm
}

/// `localtime_r`: same as `gmtime_r` (no TZ database in this glue).
#[no_mangle]
pub extern "C" fn localtime_r(t: *const i64, out: *mut Tm) -> *mut Tm {
    gmtime_r(t, out)
}

/// `localtime`: same as `gmtime` (no TZ database in this glue).
#[no_mangle]
pub extern "C" fn localtime(t: *const i64) -> *mut Tm {
    if t.is_null() {
        return core::ptr::null_mut();
    }
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(LOCALTIME_BUF) };
    *buf = tm_from_epoch(unsafe { *t });
    buf as *mut Tm
}

/// `mktime`: interpret `tm` as UTC, normalize out-of-range fields,
/// fill `tm_wday`/`tm_yday`, and return epoch seconds.
///
///
#[no_mangle]
pub extern "C" fn mktime(tm: *mut Tm) -> i64 {
    if tm.is_null() {
        return -1;
    }
    let t = unsafe { &mut *tm };
    // Normalize month into [0,11] carrying into the year.
    let total_months = (t.tm_year as i64 + 1900) * 12 + t.tm_mon as i64;
    let year = total_months.div_euclid(12);
    let mon = total_months.rem_euclid(12); // 0..11
    let days = days_from_civil(year, mon + 1, 1) + (t.tm_mday as i64 - 1);
    let secs = days * 86_400
        + t.tm_hour as i64 * 3600
        + t.tm_min as i64 * 60
        + t.tm_sec as i64;
    let norm = tm_from_epoch(secs);
    *t = norm;
    secs
}

/// `difftime` (epoch difference in seconds, as double).
#[no_mangle]
pub extern "C" fn difftime(a: i64, b: i64) -> f64 {
    (a - b) as f64
}

const WEEKDAYS: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
const MONTHS: [&str; 12] = [
    "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
];

fn fmt_pad_num(out: &mut [u8], pos: &mut usize, mut v: i64, width: usize, zero: bool) {
    let mut tmp = [0u8; 24];
    let mut n = 0usize;
    if v == 0 {
        tmp[n] = b'0';
        n += 1;
    }
    let neg = v < 0;
    if neg {
        v = -v;
    }
    while v > 0 {
        tmp[n] = b'0' + (v % 10) as u8;
        v /= 10;
        n += 1;
    }
    let total = n + if neg { 1 } else { 0 };
    let pad = width.saturating_sub(total);
    if zero && neg && *pos < out.len() {
        out[*pos] = b'-';
        *pos += 1;
    }
    let mut p = 0usize;
    while p < pad {
        if *pos < out.len() {
            out[*pos] = if zero { b'0' } else { b' ' };
            *pos += 1;
        }
        p += 1;
    }
    if !zero && neg && *pos < out.len() {
        out[*pos] = b'-';
        *pos += 1;
    }
    let mut i = n;
    while i > 0 {
        i -= 1;
        if *pos < out.len() {
            out[*pos] = tmp[i];
            *pos += 1;
        }
    }
}

fn fmt_str(out: &mut [u8], pos: &mut usize, s: &str) {
    for &b in s.as_bytes() {
        if *pos < out.len() {
            out[*pos] = b;
            *pos += 1;
        }
    }
}

/// `strftime` with the common verbs (%Y %m %d %H %M %S %y %j %a %A %b
/// %B %e %F %T %R %p %I %w %%); unknown verbs pass through literally.
/// Returns bytes written (excluding NUL), 0 if the buffer is too small.
#[no_mangle]
pub extern "C" fn strftime(
    s: *mut u8,
    max: usize,
    fmt: *const u8,
    tm: *const Tm,
) -> usize {
    if s.is_null() || fmt.is_null() || tm.is_null() || max == 0 {
        return 0;
    }
    let t = unsafe { &*tm };
    let fmt_bytes = {
        let mut n = 0usize;
        while unsafe { *fmt.add(n) } != 0 {
            n += 1;
        }
        unsafe { core::slice::from_raw_parts(fmt, n) }
    };
    let out = unsafe { core::slice::from_raw_parts_mut(s, max) };
    let mut pos = 0usize;
    let mut i = 0usize;
    let year = t.tm_year as i64 + 1900;
    while i < fmt_bytes.len() {
        let b = fmt_bytes[i];
        i += 1;
        if b != b'%' {
            if pos < max - 1 {
                out[pos] = b;
                pos += 1;
            }
            continue;
        }
        if i >= fmt_bytes.len() {
            break;
        }
        let v = fmt_bytes[i];
        i += 1;
        match v {
            b'Y' => fmt_pad_num(out, &mut pos, year, 4, true),
            b'y' => fmt_pad_num(out, &mut pos, year.rem_euclid(100), 2, true),
            b'm' => fmt_pad_num(out, &mut pos, t.tm_mon as i64 + 1, 2, true),
            b'd' => fmt_pad_num(out, &mut pos, t.tm_mday as i64, 2, true),
            b'e' => fmt_pad_num(out, &mut pos, t.tm_mday as i64, 2, false),
            b'H' => fmt_pad_num(out, &mut pos, t.tm_hour as i64, 2, true),
            b'I' => {
                let h12 = (t.tm_hour % 12 + 12) % 12;
                fmt_pad_num(out, &mut pos, if h12 == 0 { 12 } else { h12 } as i64, 2, true)
            }
            b'M' => fmt_pad_num(out, &mut pos, t.tm_min as i64, 2, true),
            b'S' => fmt_pad_num(out, &mut pos, t.tm_sec as i64, 2, true),
            b'j' => fmt_pad_num(out, &mut pos, t.tm_yday as i64 + 1, 3, true),
            b'w' => fmt_pad_num(out, &mut pos, t.tm_wday as i64, 1, true),
            b'a' => fmt_str(out, &mut pos, WEEKDAYS[(t.tm_wday.rem_euclid(7)) as usize]),
            b'A' => fmt_str(
                out,
                &mut pos,
                ["Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"]
                    [(t.tm_wday.rem_euclid(7)) as usize],
            ),
            b'b' | b'h' => fmt_str(out, &mut pos, MONTHS[(t.tm_mon.rem_euclid(12)) as usize]),
            b'B' => fmt_str(
                out,
                &mut pos,
                [
                    "January", "February", "March", "April", "May", "June", "July", "August",
                    "September", "October", "November", "December",
                ][(t.tm_mon.rem_euclid(12)) as usize],
            ),
            b'p' => fmt_str(out, &mut pos, if t.tm_hour < 12 { "AM" } else { "PM" }),
            b'F' => {
                fmt_pad_num(out, &mut pos, year, 4, true);
                fmt_str(out, &mut pos, "-");
                fmt_pad_num(out, &mut pos, t.tm_mon as i64 + 1, 2, true);
                fmt_str(out, &mut pos, "-");
                fmt_pad_num(out, &mut pos, t.tm_mday as i64, 2, true);
            }
            b'T' => {
                fmt_pad_num(out, &mut pos, t.tm_hour as i64, 2, true);
                fmt_str(out, &mut pos, ":");
                fmt_pad_num(out, &mut pos, t.tm_min as i64, 2, true);
                fmt_str(out, &mut pos, ":");
                fmt_pad_num(out, &mut pos, t.tm_sec as i64, 2, true);
            }
            b'R' => {
                fmt_pad_num(out, &mut pos, t.tm_hour as i64, 2, true);
                fmt_str(out, &mut pos, ":");
                fmt_pad_num(out, &mut pos, t.tm_min as i64, 2, true);
            }
            b'%' => {
                if pos < max - 1 {
                    out[pos] = b'%';
                    pos += 1;
                }
            }
            other => {
                if pos + 1 < max {
                    out[pos] = b'%';
                    out[pos + 1] = other;
                    pos += 2;
                }
            }
        }
    }
    out[pos] = 0;
    pos
}

static mut ASCTIME_BUF: [u8; 32] = [0; 32];

/// `asctime_r` (POSIX layout: "Www Mmm dd hh:mm:ss yyyy\n").
#[no_mangle]
pub extern "C" fn asctime_r(tm: *const Tm, buf: *mut u8) -> *mut u8 {
    if tm.is_null() || buf.is_null() {
        return core::ptr::null_mut();
    }
    let t = unsafe { &*tm };
    let n = strftime(
        buf,
        32,
        b"%a %b %e %T %Y\n\0".as_ptr(),
        tm,
    );
    let _ = n;
    let _ = t;
    buf
}

/// `asctime` into a static buffer.
#[no_mangle]
pub extern "C" fn asctime(tm: *const Tm) -> *mut u8 {
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(ASCTIME_BUF) };
    if asctime_r(tm, buf.as_mut_ptr()).is_null() {
        return core::ptr::null_mut();
    }
    buf.as_mut_ptr()
}

/// `ctime`: `asctime(gmtime(t))`.
#[no_mangle]
pub extern "C" fn ctime(t: *const i64) -> *mut u8 {
    let tm = gmtime(t);
    if tm.is_null() {
        return core::ptr::null_mut();
    }
    asctime(tm)
}
