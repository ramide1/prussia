//! Rust PFS IOP sample: load `filexio-rs.irx`, `cdvdman-rs.irx`
//! (the clock source for APA/PFS timestamps), `bdm-rs.irx`, `apa-rs.irx`,
//! then `pfs-rs.irx` (PFS filesystem over APA
//! partitions), then drive the EE filexio client against
//! `pfs0:` (PDIOC_ZONEFREE devctl). No mounted partition is
//! present in this environment, so the devctl fails with a
//! typed error; the load chain is what gets verified. On
//! PCSX2 `-elf` module entries never execute, so even the
//! client init may fail with a typed error there.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::filexio::FileXio;

/// `PDIOC_ZONEFREE` devctl (hdd-ioctl.h).
const PDIOC_ZONEFREE: i32 = 0x5002;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_pfs] start");

    for (tag, bytes) in [
        ("filexio", include_bytes!("../../assets/filexio-rs.irx").as_slice()),
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("apa", include_bytes!("../../assets/apa-rs.irx").as_slice()),
        ("pfs", include_bytes!("../../assets/pfs-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_pfs] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_pfs] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match FileXio::init() {
        Ok(mut fx) => match fx.devctl("pfs0:", PDIOC_ZONEFREE, &[], &mut []) {
            Ok(r) => {
                let _ = writeln!(out, "[iop_pfs] PDIOC_ZONEFREE -> {} (unmounted: negative expected)", r);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_pfs] devctl err {:?}", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_pfs] filexio init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_pfs] OK");
    prussia_kernel::exit(0);
}
