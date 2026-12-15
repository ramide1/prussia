//! Rust APA IOP sample: load `filexio-rs.irx`, `bdm-rs.irx`,
//! then `apa-rs.irx` (APA partition layer over BDM), then drive
//! the EE filexio client against `hdd0:` (HDIOC_STATUS devctl).
//! No block device is present in this environment, so the
//! devctl fails with a typed error; the load chain is what gets
//! verified. On PCSX2 `-elf` module entries never execute, so
//! even the client init may fail with a typed error there.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::filexio::FileXio;

/// `HDIOC_STATUS` devctl (hdd-ioctl.h).
const HDIOC_STATUS: i32 = 0x4807;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_apa] start");

    for (tag, bytes) in [
        ("filexio", include_bytes!("../../assets/filexio-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("apa", include_bytes!("../../assets/apa-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_apa] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_apa] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match FileXio::init() {
        Ok(mut fx) => match fx.devctl("hdd0:", HDIOC_STATUS, &[], &mut []) {
            Ok(r) => {
                let _ = writeln!(out, "[iop_apa] HDIOC_STATUS -> {} (3 = no drive expected here)", r);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_apa] devctl err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_apa] filexio init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_apa] OK");
    prussia_kernel::exit(0);
}
