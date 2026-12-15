//! Rust USB keyboard IOP sample: load `usbd-rs.irx`, then
//! `keyboard-rs.irx` (PS2Kbd LDD + `usbkbd:` device), then
//! drive the EE `prussia_devices::keyboard` client (init +
//! read/LED/flush probes). On PCSX2 `-elf` module entries
//! never execute, so neither the usbd LDD registry nor the
//! `usbkbd:` device registers there; init fails with a typed
//! error; loads must succeed. Runtime proof needs HW with a
//! USB keyboard attached.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_keyboard] start");

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("keyboard", include_bytes!("../../assets/keyboard-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_keyboard] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_keyboard] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::keyboard::Keyboard::init() {
        Ok(mut kbd) => {
            let _ = writeln!(out, "[iop_keyboard] init ok mode={}", kbd.read_mode());
            match kbd.read_key() {
                Ok(Some(c)) => {
                    let _ = writeln!(out, "[iop_keyboard] key={} (0x{:02x})", c as char, c);
                }
                Ok(None) => {
                    let _ = writeln!(out, "[iop_keyboard] no key buffered");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_keyboard] read err {:?}", e);
                }
            }
            match kbd.set_leds(prussia_devices::keyboard::LED_CAPSLOCK) {
                Ok(()) => {
                    let _ = writeln!(out, "[iop_keyboard] set_leds ok");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_keyboard] set_leds err {:?}", e);
                }
            }
            match kbd.flush_buffer() {
                Ok(()) => {
                    let _ = writeln!(out, "[iop_keyboard] flush ok");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_keyboard] flush err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_keyboard] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_keyboard] OK");
    prussia_kernel::exit(0);
}
