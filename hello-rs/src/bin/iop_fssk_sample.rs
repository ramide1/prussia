//! Rust IOP fssk sample: load `filexio-rs.irx`, `bdm-rs.irx`,
//! `apa-rs.irx` (the `hdd:` provider fssk's block device
//! talks to), then `fssk-rs.irx` (PFS space-reclaim driver
//! over the libpfs rlib: open a PFS partition path to mount
//! it, ioctl2 SIM estimates reclaimable space and START
//! runs the shrink thread). On PCSX2 `-elf` module entries
//! never execute, so loads must succeed and the typed result
//! is the evidence; a real shrink needs an APA HDD with a
//! multi-sub PFS partition and is HW-pending (see
//! prussia_iop_fssk crate docs). WARNING: never send
//! FSSK_IOCTL2_START from this sample on hardware with a
//! disk you care about until the HW campaign validates
//! inode moves on a sacrificial HDD.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_fssk] start");

    for (tag, bytes) in [
        ("filexio", include_bytes!("../../assets/filexio-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("apa", include_bytes!("../../assets/apa-rs.irx").as_slice()),
        ("fssk", include_bytes!("../../assets/fssk-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_fssk] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_fssk] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_fssk] OK");
    prussia_kernel::exit(0);
}
