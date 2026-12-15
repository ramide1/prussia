//! Upstream ps2sdk pthread sample cross-check (V3.17): the C object
//! in `assets/libpthreadtest.a` (source:
//! `prussia_libc/tests/upstream_pthread_sample.c`, adapted from
//! ps2sdk `ee/libpthreadglue/samples/pthread`) is compiled with the
//! real ps2dev headers and run against prussia_libc. Exercises
//! create/join, mutex, condition variables and TLS through the exact
//! ABI upstream C code uses.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

extern "C" {
    fn pthread_sample_run() -> i32;
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[pthread] start");

    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[pthread] timer init failed: {:?}", e);
    }

    // Initialize the C ABI stdio streams before the C code uses them.
    let _ = prussia_libc::stdio::fopen(
        b"rom0:ROMVER\0".as_ptr(),
        b"rb\0".as_ptr(),
    );

    let rc = unsafe { pthread_sample_run() };
    let _ = writeln!(out, "[pthread] sample failures={}", rc);
    if rc == 0 {
        let _ = writeln!(out, "[pthread] OK");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[pthread] FAIL");
    prussia_kernel::exit(1);
}
