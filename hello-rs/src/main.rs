#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;
extern crate prussia_bios as bios;
extern crate prussia_dma as dma;
extern crate prussia_rt as rt;

#[no_mangle]
fn main() -> ! {
    // Minimal args sample: print what the loader handed us (see
    // `prussia_rt::args`), then exit as before.
    let mut out = prussia_debug::EEOut;
    let args = rt::args::args();
    let _ = writeln!(out, "[hello-rs] argc={}", args.count());
    for (i, arg) in args.iter().enumerate() {
        let _ = writeln!(out, "[hello-rs] argv[{}]={}", i, arg);
    }
    bios::exit(0);
}
