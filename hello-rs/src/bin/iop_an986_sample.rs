//! Rust IOP an986 sample: load `usbd-rs.irx`, then
//! `netman-rs.irx` (registers the netdev sceInet* provider
//! table an986 registers its device with), then
//! `an986-rs.irx` (ADMtek Pegasus USB-Ethernet LDD: probe/
//! attach on usbd, worker thread programs the chip and
//! registers a sceInetDevOps device). On PCSX2 `-elf`
//! module entries never execute and no USB-Ethernet adapter
//! is present, so loads must succeed and the typed result
//! is the evidence; runtime needs the real adapter (and an
//! lwIP-family stack above netdev) and is HW-pending (see
//! prussia_iop_an986 crate docs).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_an986] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("netman", include_bytes!("../../assets/netman-rs.irx").as_slice()),
        ("an986", include_bytes!("../../assets/an986-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_an986] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_an986] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_an986] OK");
    prussia_kernel::exit(0);
}
