//! Rust bdmfs_fatfs IOP sample: load `filexio-rs.irx`, then
//! `bdm-rs.irx`, then `bdmfs_fatfs-rs.irx` (FAT filesystem for
//! the Block Device Manager), then drive the EE filexio client
//! against `mass:` (devctl STOP_UNIT/STOP_ALL/unknown + rename).
//! No block device is attached in this environment, so the
//! extended ops fail with typed errors here; the load chain and
//! the EE->filexio->iomanX dispatch are what gets verified.
//! On PCSX2 `-elf` module entries never execute, so even the
//! client init may fail with a typed error there.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::filexio::FileXio;

/// `USBMASS_DEVCTL_STOP_UNIT` (upstream bug-compatible swap:
/// stops *all* block devices).
const STOP_UNIT: i32 = 0;
/// `USBMASS_DEVCTL_STOP_ALL` (stops only the resolved volume).
const STOP_ALL: i32 = 1;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_bdmfs] start");

    for (tag, bytes) in [
        ("filexio", include_bytes!("../../assets/filexio-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("bdmfs_fatfs", include_bytes!("../../assets/bdmfs_fatfs-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_bdmfs] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_bdmfs] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match FileXio::init() {
        Ok(mut fx) => {
            for cmd in [STOP_UNIT, STOP_ALL, 99] {
                match fx.devctl("mass:", cmd, &[], &mut []) {
                    Ok(r) => {
                        let _ = writeln!(out, "[iop_bdmfs] devctl cmd={} -> {}", cmd, r);
                    }
                    Err(e) => {
                        let _ = writeln!(out, "[iop_bdmfs] devctl cmd={} err {:?}", cmd, e);
                    }
                }
            }
            match fx.rename("mass:/NOPE.TXT", "mass:/NOPE2.TXT") {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_bdmfs] rename -> {} (unmounted: negative expected)", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_bdmfs] rename err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_bdmfs] filexio init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_bdmfs] OK");
    prussia_kernel::exit(0);
}
