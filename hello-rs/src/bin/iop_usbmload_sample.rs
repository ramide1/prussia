//! Rust usbmload IOP sample: load `usbd-rs.irx`, then
//! `usbmload-rs.irx` (USB module autoloader LDD). On PCSX2
//! `-elf` module entries never execute, so only the load
//! chain is verified here; autoloading needs USB devices
//! plus a `usbmload.cnf` on a mounted filesystem (HW).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_usbmload] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("usbmload", include_bytes!("../../assets/usbmload-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_usbmload] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_usbmload] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_usbmload] OK");
    prussia_kernel::exit(0);
}
