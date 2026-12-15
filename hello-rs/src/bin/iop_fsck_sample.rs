//! Rust IOP fsck sample: load `filexio-rs.irx`, `bdm-rs.irx`,
//! `apa-rs.irx` (the `hdd:` provider fsck's block device
//! talks to), then `fsck-rs.irx` (PFS checker driver over
//! the libpfs rlib: open a PFS partition path to validate
//! superblock/bitmaps, ioctl2 START runs the check thread).
//! On PCSX2 `-elf` module entries never execute, so loads
//! must succeed and the typed result is the evidence; a real
//! check needs an APA HDD with a PFS partition and its
//! runtime path is HW-pending (see prussia_iop_fsck docs).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_fsck] start");

    for (tag, bytes) in [
        ("filexio", include_bytes!("../../assets/filexio-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        ("apa", include_bytes!("../../assets/apa-rs.irx").as_slice()),
        ("fsck", include_bytes!("../../assets/fsck-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_fsck] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_fsck] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_fsck] OK");
    prussia_kernel::exit(0);
}
