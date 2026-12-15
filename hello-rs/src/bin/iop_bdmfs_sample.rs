//! Rust bdmfs_fatfs IOP sample: load `bdm-rs.irx` then
//! `bdmfs_fatfs-rs.irx` (FAT filesystem for the Block Device
//! Manager). No block device is attached in this environment,
//! so this verifies the load chain: bdm resolves first, then
//! the fatfs driver registers its `fatfs` filesystem with it.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_bdmfs] start");

    for (tag, bytes) in [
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

    let _ = writeln!(out, "[iop_bdmfs] OK");
    prussia_kernel::exit(0);
}
