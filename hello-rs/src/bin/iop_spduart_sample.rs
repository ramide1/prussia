//! Rust spduart IOP sample: load `dev9-rs.irx`, `smap-rs.irx`,
//! `ps2ips-rs.irx`, then `spduart-rs.irx` (SPEED UART modem driver
//! registering through the modem library provided by dev9). On
//! PCSX2 `-elf` module entries never execute and this slim has no
//! modem; the load chain is what gets verified. Dial-up modem
//! operation is HW evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_spduart] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-rs.irx").as_slice()),
        ("ps2ips", include_bytes!("../../assets/ps2ips-rs.irx").as_slice()),
        ("spduart", include_bytes!("../../assets/spduart-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_spduart] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_spduart] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_spduart] OK");
    prussia_kernel::exit(0);
}
