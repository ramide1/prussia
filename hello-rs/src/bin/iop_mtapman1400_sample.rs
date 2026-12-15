//! Rust mtapman-1400 IOP sample: load `sio2man-rs.irx`,
//! then `mtapman1400-rs.irx` (the 1400 flavor: identical
//! code, sio2 imports through the xsio2man v1.2 table),
//! then probe with the EE `multitap` client. On PCSX2
//! `-elf` module entries never execute; loads must
//! succeed and init must fail typed without hanging.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mtapman1400] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("mtapman1400", include_bytes!("../../assets/mtapman1400-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_mtapman1400] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_mtapman1400] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::multitap::Multitap::init() {
        Ok(mut mtap) => {
            let _ = writeln!(out, "[iop_mtapman1400] init ok");
            match mtap.port_open(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_mtapman1400] port_open(0)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mtapman1400] port_open err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mtapman1400] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_mtapman1400] OK");
    prussia_kernel::exit(0);
}
