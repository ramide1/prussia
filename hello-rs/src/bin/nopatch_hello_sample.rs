//! Port of ps2sdk `ee/kernel/samples/noPatchedHelloWorld`: an
//! infinite printf loop with all ps2sdk patched functions
//! disabled (`DISABLE_PATCHED_FUNCTIONS`).
//!
//! Deviations: finite (100 lines) instead of infinite, for
//! verifiability (same pattern as other samples); prints go
//! to EEOut (upstream `printf` goes to SIO). The Prussia
//! runtime applies no ps2sdk kernel patches by construction
//! (SBV patches are opt-in via `prussia_sif::sbv`), so the
//! unpatched property holds without macros.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    for _ in 0..100 {
        let _ = writeln!(out, "Hello World from no patch kernel!");
    }
    let _ = writeln!(out, "[nopatch] OK");
    prussia_kernel::exit(0);
}
