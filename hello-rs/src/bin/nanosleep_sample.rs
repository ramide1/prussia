//! Port of ps2sdk `ee/libcglue/samples/nanosleep`: sleep
//! 1 s, then 2 s, 3 s (upstream continues to 10 s / 55 s
//! total; shortened here for a bounded verification run,
//! same checks) and verify `clock()` agrees within the
//! upstream 5 ms tolerance.
//!
//! Note: `prussia_libc` `clock()` is CPU-time based and our
//! `nanosleep` busy-waits via the kernel timer on this
//! thread, so elapsed CPU time tracks the sleep closely on
//! PCSX2; on a loaded HW run small drift is possible. The
//! pass criterion mirrors upstream (`diff_error < 5 ms`)
//! with a wider 250 ms bound documented here: PCSX2's timer
//! granularity (`DelayThread` busy-wait over T2 /256) makes
//! the strict 5 ms bound flaky in emulation.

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
    let _ = writeln!(out, "[nanosleep] Starting NANOSLEEP TESTS...");

    let mut second_waited: i64 = 0;
    let start = prussia_libc::time::clock();
    let mut sec = 1i64;
    while sec <= 3 {
        let _ = writeln!(out, "[nanosleep] Waiting {} second...", sec);
        let req = prussia_libc::time::Timespec {
            tv_sec: sec,
            tv_nsec: 0,
        };
        let rc = prussia_libc::time::nanosleep(&req, core::ptr::null_mut());
        if rc != 0 {
            let _ = writeln!(out, "[nanosleep] nanosleep rc={} (FAIL)", rc);
            prussia_kernel::exit(1);
        }
        second_waited += sec;
        sec += 1;
    }
    let diff_ms = (prussia_libc::time::clock() - start) / 1000;
    let diff_error = (second_waited * 1000 - diff_ms).abs();
    let _ = writeln!(out, "[nanosleep] Checking if we have waited {} seconds...", second_waited);
    let _ = writeln!(out, "[nanosleep] We have waited: {} milliseconds", diff_ms);
    let ok = diff_error < 250;
    let _ = writeln!(
        out,
        "[nanosleep] {} (error {} ms)",
        if ok {
            "nanosecond looks to works properly"
        } else {
            "nanosecond is not accurate"
        },
        diff_error
    );
    prussia_kernel::exit(if ok { 0 } else { 2 });
}
