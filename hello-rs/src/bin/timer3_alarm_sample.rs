//! TIM3 raw `_SetAlarm` probe (V3 `iop-kernel-complete`
//! task 3): arms a 500 ms kernel alarm via
//! `prussia_kernel::alarm::set_alarm` and waits boundedly for
//! the callback. Verified on PCSX2 (2026-12-15): a once-armed
//! raw alarm DOES dispatch there (fired after ~260 ms of
//! system time for 8192 ticks); the timeout branch remains as
//! the no-fire/regression path. Note the post-`_ReleaseAlarm`
//! non-dispatch quirk in `kernel_v2_sample` (see `alarm.rs`)
//! and that the timer-window alternative is covered by
//! `timer_alarm`.

#![no_std]
#![no_main]

use core::ffi::c_void;
use core::fmt::Write;

extern crate panic_halt;

use prussia_kernel::alarm;
use prussia_kernel::timers;
use prussia_kernel::InInterrupt;

static mut FIRED: i32 = 0;

fn on_alarm(_token: &mut InInterrupt, _id: i32, _time: u16, common: *mut c_void) {
    unsafe { *(common as *mut i32) = 1 };
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    if let Err(e) = timers::init_system_time() {
        let _ = writeln!(out, "[timer3_alarm] init failed: {:?}", e);
        prussia_kernel::exit(1);
    }
    let flag = unsafe { core::ptr::addr_of_mut!(FIRED) };
    match alarm::set_alarm(alarm::ms_to_ticks(500), on_alarm, flag as *mut c_void) {
        Ok(id) => {
            let _ = writeln!(out, "[timer3_alarm] armed id={}", id);
        }
        Err(e) => {
            let _ = writeln!(out, "[timer3_alarm] set_alarm failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    }
    let start = timers::get_system_time();
    loop {
        if unsafe { FIRED } != 0 {
            break;
        }
        if timers::get_system_time() - start > timers::sec_to_busclock(3) {
            let _ = writeln!(out, "[timer3_alarm] TIMEOUT (raw _SetAlarm did not dispatch within 3 s)");
            prussia_kernel::exit(9);
        }
    }
    let _ = writeln!(out, "[timer3_alarm] fired: OK elapsed={}", timers::get_system_time() - start);
    prussia_kernel::exit(0);
}
