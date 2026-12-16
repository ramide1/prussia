//! Rust acdev IOP sample: load `romdrv-rs.irx`, then `acdev-rs.irx`
//! (arcade device service). `acdev` imports the `ssbusc` delay-register
//! library, which only the arcade IOP environment provides; on a
//! domestic console/PCSX2 the load is expected to fail import
//! resolution with a typed error. Arcade hardware is not available
//! here, so this is load-level evidence only.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_acdev] start");

    for (tag, bytes) in [
        ("romdrv", include_bytes!("../../assets/romdrv-rs.irx").as_slice()),
        ("acdev", include_bytes!("../../assets/acdev-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_acdev] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_acdev] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_acdev] OK");
    prussia_kernel::exit(0);
}
