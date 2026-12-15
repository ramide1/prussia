//! Rust USB mouse IOP sample: load `usbd-rs.irx`, then
//! `mouse-rs.irx` (PS2Mouse LDD), then drive the EE
//! `prussia_devices::mouse` client (bounded init + version/
//! enum/read probes). On PCSX2 `-elf` module entries never
//! execute, so neither the usbd LDD registry nor the mouse
//! RPC server registers there; init fails with a typed
//! bind error; loads must succeed. Runtime proof needs HW
//! with a USB mouse attached.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_usbmouse] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("mouse", include_bytes!("../../assets/mouse-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_usbmouse] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_usbmouse] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_usbmouse] mouse init...");
    match prussia_devices::mouse::Mouse::init() {
        Ok(mut mouse) => {
            let _ = writeln!(out, "[iop_usbmouse] init ok bound={}", mouse.bound());
            match mouse.get_version() {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_usbmouse] version=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_usbmouse] get_version err {:?}", e);
                }
            }
            match mouse.enum_devices() {
                Ok(n) => {
                    let _ = writeln!(out, "[iop_usbmouse] enum={}", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_usbmouse] enum err {:?}", e);
                }
            }
            match mouse.read() {
                Ok(d) => {
                    let _ = writeln!(
                        out,
                        "[iop_usbmouse] read x={} y={} wheel={} buttons=0x{:x}",
                        d.x, d.y, d.wheel, d.buttons
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_usbmouse] read err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_usbmouse] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_usbmouse] OK");
    prussia_kernel::exit(0);
}
