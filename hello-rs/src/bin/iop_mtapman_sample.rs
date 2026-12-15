//! Rust mtapman IOP sample: load `sio2man-rs.irx`, then
//! `mtapman-rs.irx` (multitap manager registering the
//! sio2man multitap callbacks), then drive the EE
//! `prussia_devices::multitap` client (init + port probes
//! on port 0). On PCSX2 `-elf` module entries never
//! execute, so neither the sio2man library nor the
//! mtapman RPC servers register there; init fails with a
//! typed error; loads must succeed. Runtime proof needs
//! HW (multitap detection runs real SIO2 transfers).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mtapman] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("mtapman", include_bytes!("../../assets/mtapman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_mtapman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_mtapman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::multitap::Multitap::init() {
        Ok(mut mtap) => {
            let _ = writeln!(out, "[iop_mtapman] init ok");
            match mtap.port_open(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_mtapman] port_open(0)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mtapman] port_open err {:?}", e);
                }
            }
            match mtap.get_connection(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_mtapman] get_connection(0)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mtapman] get_connection err {:?}", e);
                }
            }
            match mtap.get_slot_number(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_mtapman] get_slot_number(0)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mtapman] get_slot_number err {:?}", e);
                }
            }
            match mtap.port_close(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_mtapman] port_close(0)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mtapman] port_close err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mtapman] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_mtapman] OK");
    prussia_kernel::exit(0);
}
