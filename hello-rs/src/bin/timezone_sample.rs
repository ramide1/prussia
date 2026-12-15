//! Port of ps2sdk `ee/libcglue/samples/timezone`, adapted
//! to Prussia's documented no-TZ glue: upstream reads the
//! `TZ` environment variable and prints `localtime` every
//! second forever. Prussia has no TZ database and no
//! environment store, so `localtime` is UTC by design
//! (documented deviation in `prussia_libc`). This sample
//! verifies that contract: `localtime(t) == gmtime(t)` for
//! the current anchored time, prints the current hour once
//! (upstream refreshes every second in an infinite loop),
//! and exits.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[timezone] Starting Timezone test...");

    let raw = prussia_libc::time::time(core::ptr::null_mut());
    let mut lt = prussia_libc::time::Tm::default();
    let mut gt = prussia_libc::time::Tm::default();
    let ok_lt = !prussia_libc::time::localtime_r(&raw, &mut lt).is_null();
    let ok_gt = !prussia_libc::time::gmtime_r(&raw, &mut gt).is_null();
    let same = ok_lt && ok_gt
        && lt.tm_hour == gt.tm_hour
        && lt.tm_min == gt.tm_min
        && lt.tm_sec == gt.tm_sec
        && lt.tm_mday == gt.tm_mday
        && lt.tm_mon == gt.tm_mon
        && lt.tm_year == gt.tm_year;
    let _ = writeln!(
        out,
        "[timezone] Current hour: {:02}:{:02}:{:02}",
        lt.tm_hour, lt.tm_min, lt.tm_sec
    );
    let _ = writeln!(
        out,
        "[timezone] {} (localtime == gmtime UTC, no TZ database; raw={})",
        if same { "OK" } else { "FAIL" },
        raw
    );
    prussia_kernel::exit(if same { 0 } else { 1 });
}
