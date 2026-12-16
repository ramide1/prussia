//! Rust SBUS IOP sample: load `sbus-rs.irx` (SBUS/SIF2 driver and
//! command library), `iopdebug-rs.irx` and `sbusdbg-rs.irx` (SBUS
//! debug console over SIF2) and report the loader result. On PCSX2 `-elf` module
//! entries never execute, so registration of the interrupt handler
//! and the export table is not exercised there; the load (`modres`)
//! is what gets verified.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sbus] start");

    for (tag, bytes) in [
        ("sbus", include_bytes!("../../assets/sbus-rs.irx").as_slice()),
        ("iopdebug", include_bytes!("../../assets/iopdebug-rs.irx").as_slice()),
        ("sbusdbg", include_bytes!("../../assets/sbusdbg-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_sbus] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_sbus] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_sbus] OK");
    prussia_kernel::exit(0);
}
