#![no_std]
#![no_main]

use core::ffi::c_void;
use core::fmt::Write;

extern crate panic_halt;

use prussia_kernel::timers;

static mut FLAG2S: i32 = 0;
static mut FLAG1414MS: i32 = 0;

extern "C" fn on_alarm(_id: i32, _s: u64, _a: u64, arg: *mut c_void, _pc: *mut c_void) -> u64 {
    unsafe { *(arg as *mut i32) = 1 };
    0
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    if let Err(e) = timers::init_system_time() {
        let _ = writeln!(out, "[timer_alarm] init failed: {:?}", e);
        prussia_kernel::exit(1);
    }
    let _ = writeln!(out, "[timer_alarm] system time now={}", timers::get_system_time());
    let flag2s = unsafe { core::ptr::addr_of_mut!(FLAG2S) };
    let flag1414 = unsafe { core::ptr::addr_of_mut!(FLAG1414MS) };
    if let Err(e) = timers::set_timer_alarm(timers::sec_to_busclock(2), on_alarm, flag2s as *mut c_void) {
        let _ = writeln!(out, "[timer_alarm] SetTimerAlarm(2s) failed: {:?}", e);
        prussia_kernel::exit(2);
    }
    if let Err(e) = timers::set_timer_alarm(timers::msec_to_busclock(1414), on_alarm, flag1414 as *mut c_void) {
        let _ = writeln!(out, "[timer_alarm] SetTimerAlarm(1414ms) failed: {:?}", e);
        prussia_kernel::exit(3);
    }
    // Bounded version of ps2sdk's timer_alarm sample loop: exit when both fired.
    let start = timers::get_system_time();
    loop {
        let (f1, f2) = unsafe { (FLAG2S, FLAG1414MS) };
        if f1 != 0 && f2 != 0 {
            break;
        }
        if timers::get_system_time() - start > timers::sec_to_busclock(6) {
            let _ = writeln!(out, "[timer_alarm] TIMEOUT f2s={} f1414={}", f1, f2);
            prussia_kernel::exit(9);
        }
    }
    let _ = writeln!(out, "[timer_alarm] both fired: OK (elapsed cycles={})", timers::get_system_time() - start);
    prussia_kernel::exit(0);
}
