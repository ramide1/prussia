//! Rust usbhdfsd IOP sample: load `usbd-rs.irx`, `bdm-rs.irx`,
//! `bdmfs_fatfs-rs.irx`, then `usbhdfsd-rs.irx` (USB mass
//! storage class driver registering a BDM block device named
//! `usb`). Import resolution across the chain (usbd LDD API +
//! bdm connect) must succeed; entries never run on PCSX2
//! `-elf` so no device is actually attached.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_usbhdfsd] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("bdm", include_bytes!("../../assets/bdm-rs.irx").as_slice()),
        (
            "bdmfs_fatfs",
            include_bytes!("../../assets/bdmfs_fatfs-rs.irx").as_slice(),
        ),
        (
            "usbhdfsd",
            include_bytes!("../../assets/usbhdfsd-rs.irx").as_slice(),
        ),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_usbhdfsd] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_usbhdfsd] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_usbhdfsd] OK");
    prussia_kernel::exit(0);
}
