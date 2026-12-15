//! Rust poffsim IOP sample: load `cdvdman-rs.irx`, then
//! `poffsim-rs.irx` (power-off callback simulation). On
//! PCSX2 `-elf` module entries never execute, so this only
//! verifies the load chain; the alarm-driven simulation is
//! delivered on a full boot / hardware.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_poffsim] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("poffsim", include_bytes!("../../assets/poffsim-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_poffsim] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_poffsim] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_poffsim] OK");
    prussia_kernel::exit(0);
}
