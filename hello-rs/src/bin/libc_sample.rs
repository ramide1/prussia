//! Mixed C/Rust libc smoke test: the C object in `assets/libctest.a`
//! (source: `prussia_libc/tests/libc_mixed.c`) exercises prussia_libc
//! stdio (fopen/fread/fprintf/snprintf, buffered ftell/fseek on
//! rom0:ROMVER), the pthread subset (mutex, condvar signal/
//! broadcast/timedwait, TLS, attr stack sizes), and wall-clock time
//! (time/gmtime/mktime/strftime) through the C ABI.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

extern "C" {
    fn libc_mixed_run() -> i32;
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[libc] start");

    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[libc] timer init failed: {:?}", e);
    }

    // Ensure the C ABI stdio streams (stdout FILE*) are initialized
    // before the C object dereferences `stdout`.
    let _ = prussia_libc::stdio::fopen(
        b"rom0:ROMVER\0".as_ptr(),
        b"rb\0".as_ptr(),
    );

    let rc = unsafe { libc_mixed_run() };
    let _ = writeln!(out, "[libc] mixed rc={}", rc);
    if rc == 0 {
        let _ = writeln!(out, "[libc] OK");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[libc] FAIL");
    prussia_kernel::exit(1);
}
