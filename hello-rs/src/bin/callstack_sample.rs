//! Port of ps2sdk `ee/debug/samples/callstacktest`: a
//! three-deep call chain prints its stack trace via
//! `ps2GetStackTrace` (here `prussia_debug::callstack`),
//! then spins forever like upstream `main`.
//!
//! Output text mirrors upstream exactly (`adress %d
//! 0x%08x`, upstream typo included); transport is EEOut
//! instead of C `printf`/SIO. Addresses naturally differ
//! (different binary), the chain shape is the behaviour:
//! test3 <- test2 <- test1 <- main. Frame info is
//! recomputed per level (no upstream-style PC cache) and
//! unwinding stops at the first undecodable frame instead
//! of at the `jal main` site (documented in the crate).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[inline(never)]
fn test_function3() -> i32 {
    let mut stack_trace: [*mut u32; 256] = [core::ptr::null_mut(); 256];
    prussia_debug::callstack::get_stack_trace(&mut stack_trace);
    let mut out = prussia_debug::EEOut;
    for (i, entry) in stack_trace.iter().enumerate() {
        if entry.is_null() {
            break;
        }
        let _ = writeln!(out, "adress {} 0x{:08x}", i, *entry as u32);
    }
    0
}

#[inline(never)]
fn test_function2() -> i32 {
    let r = test_function3();
    core::hint::black_box(r);
    r
}

#[inline(never)]
fn test_function1() -> i32 {
    let r = test_function2();
    core::hint::black_box(r);
    r
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = test_function1();
    loop {}
}
