//! Rust cdvdfsv IOP sample: load `cdvdman-rs.irx` then
//! `cdvdfsv-rs.irx` (EE CDVD RPC servers), then drive the EE
//! `prussia_devices::cdvd` client (init, disk type, search).
//! On PCSX2 `-elf` module entries never execute, so the client
//! binds to the resident stack and reports typed values; module
//! loads themselves must succeed so the RPC registration chain
//! links against our cdvdman exports.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_cdvdfsv] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("cdvdfsv", include_bytes!("../../assets/cdvdfsv-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_cdvdfsv] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_cdvdfsv] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::cdvd::Cdvd::init() {
        Ok(mut cd) => {
            let _ = writeln!(out, "[iop_cdvdfsv] init ok fsvver={} manver={}", cd.cdvdfsv_version(), cd.cdvdman_version());
            let _ = writeln!(out, "[iop_cdvdfsv] disk_ready={:?}", cd.disk_ready(1));
            let _ = writeln!(out, "[iop_cdvdfsv] disk_type={:?}", cd.get_disk_type());
            match cd.search_file("\\SYSTEM.CNF;1") {
                Ok(Some(f)) => {
                    let _ = writeln!(out, "[iop_cdvdfsv] search found lsn={} size={} name={}", f.lsn, f.size, f.name_str());
                }
                Ok(None) => {
                    let _ = writeln!(out, "[iop_cdvdfsv] search not found (expected on PCSX2 -elf)");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_cdvdfsv] search err {:?} (expected on PCSX2 -elf)", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_cdvdfsv] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_cdvdfsv] OK");
    prussia_kernel::exit(0);
}
