#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_kernel::timers;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    if let Err(e) = timers::init_system_time() {
        let _ = writeln!(out, "[timer_system] init failed: {:?}", e);
        prussia_kernel::exit(1);
    }
    let before = timers::get_system_time();
    let ticks_before = timers::cpu_ticks();
    if let Err(e) = timers::delay_thread(100_000) {
        let _ = writeln!(out, "[timer_system] DelayThread failed: {:?}", e);
        prussia_kernel::exit(2);
    }
    let delta = timers::get_system_time() - before;
    let (sec, usec) = timers::busclock_to_usec(delta);
    let _ = writeln!(
        out,
        "[timer_system] delay100ms cycles={} sec={} usec={} cp0_delta={}",
        delta,
        sec,
        usec,
        timers::cpu_ticks().wrapping_sub(ticks_before)
    );
    prussia_kernel::exit(0);
}
