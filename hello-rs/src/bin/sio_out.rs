#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_debug::sio;

#[no_mangle]
fn main() -> ! {
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[sio_out] EEOut before init");
    sio::init(115200, 0, 0, 0, 1);
    let mut sout = sio::SioOut;
    let _ = writeln!(sout, "[sio_out] via SioOut after init");
    sio::puts("[sio_out] via sio::puts");
    // Non-blocking RX probe: nothing typed in PCSX2 => None expected.
    match sio::getc() {
        Some(b) => {
            let _ = writeln!(out, "[sio_out] rx byte={}", b);
        }
        None => {
            let _ = writeln!(out, "[sio_out] rx empty: OK");
        }
    }
    prussia_kernel::exit(0);
}
