//! Rust padman IOP sample: load the Rust `padman.irx` (freepad
//! RPC layer), then drive it with the EE `prussia_pad` client.
//! On PCSX2 `-elf` the module entry never executes (see
//! capability map), so `Pad::init` fails with a typed bind error
//! there; on hardware the NEW servers register and port 0 opens
//! as a disconnected pad (no sio2 transfer backend yet).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_pad::{ButtonStatus, Pad};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_padman] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/padman-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_padman] padman.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_padman] padman.irx load err {:?}", e);
        }
    }

    match Pad::init() {
        Ok(mut pad) => {
            match pad.port_max() {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_padman] port_max={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_padman] port_max err {}", e.0);
                }
            }
            match pad.open(0, 0) {
                Ok(port) => {
                    let _ = writeln!(
                        out,
                        "[iop_padman] open0 state={:?} req={:?}",
                        port.state(),
                        port.req_state()
                    );
                    let mut buttons = ButtonStatus::default();
                    let n = port.read(&mut buttons);
                    let _ = writeln!(out, "[iop_padman] read n={} pressed=0x{:x}", n, buttons.pressed());
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_padman] open0 err {} (disconnected backend)", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_padman] pad init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[iop_padman] OK");
    prussia_kernel::exit(0);
}
