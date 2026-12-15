//! Port of ps2sdk `ee/kernel/samples/systemTime`
//! (`test_systemTime.c`): print the bus-clock delta between
//! successive `GetTimerSystemTime()` calls, forever.
//!
//! Deviations: output goes through `EEOut` (the EE debug
//! port) instead of C `printf`/SIO — same text, different
//! transport (visible in the PCSX2 EEConsole log). The loop
//! is infinite exactly like upstream; stop with timeout/
//! reset. `init_system_time` mirrors ps2sdk's startup timer
//! init (`InitTimer(2)` + system-time on).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_kernel::timers;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    if timers::init_system_time().is_err() {
        let _ = writeln!(out, "[systemTime] init failed");
        prussia_kernel::exit(1);
    }
    let _ = writeln!(out, "\nStarting GetTimerSystemTime example!");
    let mut previous = timers::get_system_time();
    loop {
        let current = timers::get_system_time();
        let _ = writeln!(out, "Diff: {} clocks", current.wrapping_sub(previous));
        previous = current;
    }
}
