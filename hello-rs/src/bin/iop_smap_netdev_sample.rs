//! Rust smap IOP sample: load `dev9-rs.irx` then `smap-netdev-rs.irx`
//! (SMAP Ethernet chip driver, netdev flavor). No network
//! adapter exists on PCSX2 `-elf` and entries never run; loads
//! (including dev9 import resolution) must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_smap_netdev] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-netdev-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_smap_netdev] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_smap_netdev] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_smap_netdev] OK");
    prussia_kernel::exit(0);
}
