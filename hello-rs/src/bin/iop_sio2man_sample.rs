//! Rust sio2man sample: load the Rust `sio2man-rs.irx`, then the
//! ps2sdk C `padman.irx` on top of it. padman imports the
//! `rsio2man` library (sio2_stat70_get, sio2_pad_transfer_init2,
//! sio2_transfer2, ...), so a clean padman load proves the Rust
//! export tables resolve. On PCSX2 `-elf` module entries never
//! execute (see capability map): loads report through loadcore,
//! but `Pad::init` still fails with a typed error there.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sio2man] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/sio2man-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_sio2man] sio2man-rs loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sio2man] sio2man-rs load err {:?}", e);
        }
    }
    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/padman.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_sio2man] C padman loaded result={} modres={} (rsio2man resolved)", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sio2man] C padman load err {:?}", e);
        }
    }

    match prussia_pad::Pad::init() {
        Ok(mut pad) => match pad.port_max() {
            Ok(v) => {
                let _ = writeln!(out, "[iop_sio2man] pad port_max={}", v);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_sio2man] pad port_max err {}", e.0);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_sio2man] pad init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[iop_sio2man] OK");
    prussia_kernel::exit(0);
}
