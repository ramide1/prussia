//! Rust IOP hdsk sample: load `dev9-rs.irx`, `atad-rs.irx`,
//! `cdvdman-rs.irx` (hdsk's entry reads the Mechacon RTC via
//! cdvdman `sceCdReadClock` and probes disks through atad
//! `sceAtaInit`), then `hdsk-rs.irx` (APA defragmenter driver
//! registering the iomanX device `hdsk`, devctl-only: free
//! accounting, defrag simulation estimate and the START/
//! WAIT/POLL defrag thread). On PCSX2 `-elf` module entries
//! never execute, so loads must succeed and the typed result
//! is the evidence; the real defrag needs a real APA HDD and
//! its runtime path is HW-pending (see prussia_iop_hdsk
//! crate docs). WARNING: never send HDSK_DEVCTL_START here on
//! hardware with a disk you care about until the HW campaign
//! has validated partition moves on a sacrificial HDD.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_hdsk] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("atad", include_bytes!("../../assets/atad-rs.irx").as_slice()),
        (
            "cdvdman",
            include_bytes!("../../assets/cdvdman-rs.irx").as_slice(),
        ),
        ("hdsk", include_bytes!("../../assets/hdsk-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_hdsk] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_hdsk] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_hdsk] OK");
    prussia_kernel::exit(0);
}
