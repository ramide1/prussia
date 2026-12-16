//! Port of ps2sdk `ee/kernel/samples/nanoHelloWorld`: an
//! infinite printf loop in a binary with all ps2sdk patched
//! functions, the timer system-time extras, and pthread
//! autostart disabled (`DISABLE_PATCHED_FUNCTIONS` etc.).
//!
//! Deviations: finite (100 lines) instead of infinite, for
//! verifiability (same pattern as other samples); prints go
//! to EEOut (upstream `printf` goes to SIO). The Prussia
//! runtime never applies ps2sdk's patched kernel functions
//! or autostarts a pthread glue thread by construction, so
//! the "nano" property holds without opt-out macros.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    for _ in 0..100 {
        let _ = writeln!(out, "Hello World from a nano binary!");
    }
    let _ = writeln!(out, "[nano] OK");
    prussia_kernel::exit(0);
}
