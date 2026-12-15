//! Rust PS2Cam IOP sample: load `usbd-rs.irx`, then
//! `camera-rs.irx` (ps2cam LDD + RPC `0x00FD002`), then
//! drive the EE `prussia_devices::camera` client
//! (init + version/count probes). On PCSX2 `-elf` module
//! entries never execute, so neither the usbd LDD
//! registry nor the camera RPC server registers there;
//! init fails with a typed error; loads must succeed.
//! Runtime proof needs HW with a USB camera attached.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_camera] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("camera", include_bytes!("../../assets/camera-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_camera] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_camera] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::camera::Ps2Cam::init(0) {
        Ok(mut cam) => {
            let _ = writeln!(out, "[iop_camera] init ok");
            match cam.get_irx_version() {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_camera] version=0x{:08x}", v as u32);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_camera] version err {:?}", e);
                }
            }
            match cam.get_device_count() {
                Ok(n) => {
                    let _ = writeln!(out, "[iop_camera] device count={}", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_camera] count err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_camera] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_camera] OK");
    prussia_kernel::exit(0);
}
