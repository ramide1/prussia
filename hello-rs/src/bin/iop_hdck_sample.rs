//! Rust IOP hdck sample: load `dev9-rs.irx`, `atad-rs.irx`,
//! `cdvdman-rs.irx` (hdck's entry reads the Mechacon RTC via
//! cdvdman `sceCdReadClock` and probes disks through atad
//! `sceAtaInit`), then `hdck-rs.irx` (APA partition-table
//! checker/repair driver registering the iomanX device `hdck`,
//! devctl-only). On PCSX2 `-elf` module entries never execute,
//! so loads must succeed and the typed result is the evidence;
//! the repair scan itself needs a real APA HDD and its runtime
//! path is HW-pending (see prussia_iop_hdck crate docs).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_hdck] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("atad", include_bytes!("../../assets/atad-rs.irx").as_slice()),
        (
            "cdvdman",
            include_bytes!("../../assets/cdvdman-rs.irx").as_slice(),
        ),
        ("hdck", include_bytes!("../../assets/hdck-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_hdck] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_hdck] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_hdck] OK");
    prussia_kernel::exit(0);
}
