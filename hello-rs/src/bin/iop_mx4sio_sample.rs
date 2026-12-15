//! Rust mx4sio_bd IOP sample: load `sio2man-rs.irx`,
//! `bdm-rs.irx`, then `mx4sio_bd-rs.irx` (SD-over-SIO2 BDM
//! driver; its entry hooks sio2man's transfer export and
//! starts the card-detection thread). On PCSX2 `-elf`
//! module entries never execute, so only the load chain
//! is verified here; SD access needs MX4SIO hardware.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mx4sio] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("mx4sio_bd", include_bytes!("../../assets/mx4sio_bd-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_mx4sio] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_mx4sio] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_mx4sio] OK");
    prussia_kernel::exit(0);
}
