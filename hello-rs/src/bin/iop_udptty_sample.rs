//! Rust udptty IOP sample: load `dev9-rs.irx`, `smap-rs.irx`,
//! `ps2ips-rs.irx`, then `udptty-rs.irx` (TTY-over-UDP
//! device; its `_start` opens the UDP socket through the
//! ps2ip IOP exports and redirects fds 0/1/2). On PCSX2
//! `-elf` module entries never execute, so only the load
//! chain is verified here; UDP broadcast is HW+LAN evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_udptty] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-rs.irx").as_slice()),
        ("ps2ips", include_bytes!("../../assets/ps2ips-rs.irx").as_slice()),
        ("udptty", include_bytes!("../../assets/udptty-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_udptty] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_udptty] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_udptty] OK");
    prussia_kernel::exit(0);
}
