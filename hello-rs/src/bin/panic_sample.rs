#![no_std]
#![no_main]

use core::fmt::Write;
use core::panic::PanicInfo;

// Force-linking prussia_rt provides `_start` and the user linker script.
extern crate prussia_rt as rt;

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    prussia_debug::panic_handler(info)
}

#[no_mangle]
fn main() -> ! {
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[panic_sample] about to panic");
    panic!("deliberate panic sample");
}
