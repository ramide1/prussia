//! Rust PS2_TcpFileDriver IOP sample: load `dev9-rs.irx`,
//! `smap-rs.irx`, `ps2ips-rs.irx`, then `netfs-rs.irx` (TCP file
//! server on port 0x4713 executing fio commands from a PC client
//! against local ioman/iomanX devices). On PCSX2 `-elf` module
//! entries never execute and there is no LAN; the load chain is
//! what gets verified. Serving a PC client is HW+LAN evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_netfs] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-rs.irx").as_slice()),
        ("ps2ips", include_bytes!("../../assets/ps2ips-rs.irx").as_slice()),
        ("netfs", include_bytes!("../../assets/netfs-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_netfs] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_netfs] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_netfs] OK");
    prussia_kernel::exit(0);
}
