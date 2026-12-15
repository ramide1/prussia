//! Rust mc-extras flavors sample: load `sio2man-rs.irx`,
//! then the `dongleman-rs.irx` mcman flavor and the
//! `xfromserv-rs.irx` mcserv flavor, then probe with the
//! EE `mc_rpc` client (binds the standard mcserv SID
//! `0x80000400`, so against xfromserv's `0x80000480` it
//! fails typed even on HW — load evidence is the point).
//! On PCSX2 `-elf` module entries never execute; loads
//! must succeed and the probe must not hang.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::mc_rpc::McCard;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mc_extras] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("dongleman", include_bytes!("../../assets/dongleman-rs.irx").as_slice()),
        ("xfromserv", include_bytes!("../../assets/xfromserv-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_mc_extras] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_mc_extras] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match McCard::init() {
        Ok(mut mc) => {
            let _ = writeln!(
                out,
                "[iop_mc_extras] mc proto={:?} serv=0x{:x} man=0x{:x}",
                mc.proto(),
                mc.mcserv_version(),
                mc.mcman_version()
            );
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mc_extras] mc init err {} (expected: no 0x80000400 server on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[iop_mc_extras] OK");
    prussia_kernel::exit(0);
}
