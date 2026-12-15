//! Port of ps2sdk `ee/libcglue/samples/exit_lifecycle`
//! (atexit part): register two handlers, `exit(0)`, verify
//! both run in LIFO order before termination.
//!
//! Deviations: upstream also exercises
//! `__attribute__((constructor/destructor))` via
//! crtbegin/crtend and traces to a `host:` file — Prussia's
//! `prussia_rt` has no crtbegin support and PCSX2 `-elf`
//! has no writable host fs, so both parts are dropped
//! (documented in `prussia_libc::stdlib`). Termination goes
//! through the C `exit` so handlers actually run.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

static mut ORDER: [u8; 2] = [0, 0];
static mut COUNT: usize = 0;

extern "C" fn record_a() {
    unsafe {
        ORDER[COUNT] = b'a';
        COUNT += 1;
    }
}

extern "C" fn record_b() {
    unsafe {
        ORDER[COUNT] = b'b';
        COUNT += 1;
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[exit_lifecycle] start");

    // Reporter registered FIRST so it runs LAST (LIFO) and
    // can validate the order recorded by a/b.
    extern "C" fn report() {
        let mut out = prussia_debug::EEOut;
        let (order, count) = unsafe { (ORDER, COUNT) };
        let ok = count == 2 && order[0] == b'b' && order[1] == b'a';
        let _ = writeln!(
            out,
            "[exit_lifecycle] handlers ran: {}{} -> {}",
            order[0] as char,
            order[1] as char,
            if ok { "OK (LIFO)" } else { "FAIL" }
        );
    }
    let r3 = prussia_libc::stdlib::atexit(report);
    let r1 = prussia_libc::stdlib::atexit(record_a);
    let r2 = prussia_libc::stdlib::atexit(record_b);
    let _ = writeln!(
        out,
        "[exit_lifecycle] atexit registered report={} a={} b={}",
        r3, r1, r2
    );
    let _ = writeln!(out, "[exit_lifecycle] calling exit(0)");

    prussia_libc::stdlib::exit(0)
}
