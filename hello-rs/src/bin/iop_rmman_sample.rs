//! Rust rmman IOP sample: load `sio2man-rs.irx`, then
//! `rmman-rs.irx` (remote-control manager over rsio2man),
//! then drive the EE `prussia_devices::remote` client
//! (init + version probe). On PCSX2 `-elf` module entries
//! never execute, so neither the sio2man library nor the
//! rmman RPC server registers there; init fails with a
//! typed error; loads must succeed. Runtime proof needs
//! HW with an IR receiver + remote.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_rmman] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("rmman", include_bytes!("../../assets/rmman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_rmman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_rmman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::remote::Remote::init() {
        Ok(mut rm) => {
            let _ = writeln!(out, "[iop_rmman] init ok");
            match rm.version() {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_rmman] version=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_rmman] version err {:?}", e);
                }
            }
            let mut buffer = prussia_devices::remote::RemoteBuffer::new();
            match rm.open(0, 0, &mut buffer) {
                Ok(()) => {
                    let _ = writeln!(out, "[iop_rmman] open ok");
                    let data = rm.read(&buffer);
                    let (connected, state) = rm.link_state(&buffer);
                    let _ = writeln!(
                        out,
                        "[iop_rmman] status=0x{:08x} button=0x{:08x} connected={} state={}",
                        data.status, data.button, connected, state
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_rmman] open err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_rmman] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_rmman] OK");
    prussia_kernel::exit(0);
}
