//! Runtime services the PS2 PAL of Rust `std` cannot provide on its own.
//!
//! `std` cannot depend on the Prussia crates, so its PAL declares a few
//! `extern "C"` hooks and an application links this crate to implement
//! them over `prussia_kernel`. Same pattern as `prussia_rt`'s
//! `prussia_std_args`.

#![no_std]

use prussia_kernel::timers;

static mut INITED: bool = false;

/// Initialise the kernel timer system on first use (T2, bus clock /256).
fn ensure_timer() {
    unsafe {
        if !INITED {
            let _ = timers::init_system_time();
            INITED = true;
        }
    }
}

/// Monotonic time in microseconds since boot.
#[no_mangle]
pub extern "C" fn prussia_std_time_usec() -> u64 {
    ensure_timer();
    let (secs, usecs) = timers::busclock_to_usec(timers::get_system_time());
    secs as u64 * 1_000_000 + usecs as u64
}

/// Sleep for at most `usec` microseconds.
#[no_mangle]
pub extern "C" fn prussia_std_sleep_usec(usec: u32) {
    ensure_timer();
    let _ = timers::delay_thread(usec as i32);
}
