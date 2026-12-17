//! Rust iLink IOP sample: load `cdvdman-rs.irx` (CD/DVD manager,
//! needed for the console ID/model-name imports), `bdm-rs.irx` (block
//! device manager), `ilinkman-rs.irx` (IEEE 1394 / i.Link hardware
//! manager) and `ieee1394_bd-rs.irx` (SBP-2 mass storage over i.Link)
//! and report the loader result. On PCSX2 `-elf` module entries never
//! execute, so only the load (`modres`) is proven; i.Link hardware is
//! not available here.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_ilinkman] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("ilinkman", include_bytes!("../../assets/ilinkman-rs.irx").as_slice()),
        ("ieee1394_bd", include_bytes!("../../assets/ieee1394_bd-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_ilinkman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_ilinkman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_ilinkman] OK");
    prussia_kernel::exit(0);
}
