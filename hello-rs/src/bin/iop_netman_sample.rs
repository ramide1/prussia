//! Rust netman IOP sample: load `dev9-rs.irx`, `smap-rs.irx`,
//! then `netman-rs.irx` (Network Manager RPC server wired to
//! the modular SMAP driver), then bind/init through the EE
//! `prussia_net::netman` client. On PCSX2 `-elf` entries never
//! run, so the bind fails with a typed error there.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_netman] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-rs.irx").as_slice()),
        ("netman", include_bytes!("../../assets/netman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_netman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_netman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_net::netman::init() {
        Ok(()) => {
            let _ = writeln!(out, "[iop_netman] netman init ok");
            match prussia_net::netman::link_status() {
                Ok(st) => {
                    let _ = writeln!(out, "[iop_netman] link_status={}", st);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_netman] link_status err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_netman] netman init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_netman] OK");
    prussia_kernel::exit(0);
}
