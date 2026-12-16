//! Port of ps2sdk `ee/rpc/poweroff/samples/poweroff`: load
//! the poweroff IOP module, init the EE poweroff library,
//! register a callback that prints and shuts down when the
//! power button is pressed, then sleep.
//!
//! Deviations: finite sleep loop instead of `SleepThread()`
//! forever (samples must terminate to be verifiable); the
//! callback only fires on a real power-button press. On
//! PCSX2 `-elf` the module entry never executes, so init
//! fails with a typed error (printed) and the sample exits.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::poweroff::Poweroff;

static mut POWER_OFF: Option<Poweroff> = None;

fn poweroff_callback(_arg: *mut core::ffi::c_void) {
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "'hi' from Poweroff callback!");
    let _ = writeln!(out, "Shutdown!");
    // Mirrors upstream `poweroffShutdown()` in the callback.
    if let Some(p) = unsafe { &mut *core::ptr::addr_of_mut!(POWER_OFF) } {
        let _ = p.shutdown();
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[poweroff] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/poweroff-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[poweroff] poweroff.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[poweroff] poweroff.irx load err {:?}", e);
        }
    }

    match Poweroff::init() {
        Ok(mut p) => {
            let _ = writeln!(out, "[poweroff] Welcome to the poweroff sample!");
            p.set_callback(Some(poweroff_callback), core::ptr::null_mut());
            unsafe { *core::ptr::addr_of_mut!(POWER_OFF) = Some(p) };
            let _ = writeln!(out, "[poweroff] callback registered, sleeping");
            // Upstream sleeps forever awaiting the button; the
            // callback thread runs concurrently if it fires.
            for _ in 0..120 {
                let _ = prussia_kernel::thread::sleep_current();
            }
            let _ = writeln!(out, "[poweroff] OK (no button press observed)");
        }
        Err(e) => {
            let _ = writeln!(out, "[poweroff] init failed: {:?}", e);
        }
    }
    prussia_kernel::exit(0);
}
