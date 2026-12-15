//! Rust ps2ips IOP sample: load `dev9-rs.irx`, `smap-rs.irx`,
//! then `ps2ips-rs.irx` (TCP/IP stack RPC server), then drive
//! the EE `prussia_net` client (init, get_config, socket/bind/
//! close). On PCSX2 `-elf` there is no network adapter and
//! entries never run, so EE binds fail with typed errors.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_ps2ips] start");

    for (tag, bytes) in [
        ("dev9", include_bytes!("../../assets/dev9-rs.irx").as_slice()),
        ("smap", include_bytes!("../../assets/smap-rs.irx").as_slice()),
        ("ps2ips", include_bytes!("../../assets/ps2ips-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_ps2ips] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_ps2ips] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_net::init() {
        Ok(()) => {
            let _ = writeln!(out, "[iop_ps2ips] net init ok");
            match prussia_net::get_config("sm0") {
                Ok(info) => {
                    let _ = writeln!(out, "[iop_ps2ips] config ip={:?} gw={:?}", info.ip, info.gateway);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_ps2ips] get_config err {:?}", e);
                }
            }
            match prussia_net::socket(prussia_net::AF_INET, prussia_net::SOCK_DGRAM, 0) {
                Ok(fd) => {
                    let _ = writeln!(out, "[iop_ps2ips] socket fd={}", fd);
                    let _ = prussia_net::close(fd);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_ps2ips] socket err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_ps2ips] net init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_ps2ips] OK");
    prussia_kernel::exit(0);
}
