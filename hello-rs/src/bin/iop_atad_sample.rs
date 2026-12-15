//! Rust atad IOP sample: load `dev9-rs.irx` then `atad-rs.irx`
//! (ATA driver over the DEV9 SPD interface). On PCSX2 `-elf`
//! there is no DEV9/ATA hardware and entries never run; loads
//! (including dev9 import resolution) must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_atad] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("atad", include_bytes!("../../assets/atad-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_atad] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_atad] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_atad] OK");
    prussia_kernel::exit(0);
}
