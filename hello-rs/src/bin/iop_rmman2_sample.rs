//! Rust rmman2 IOP sample: load `cdvdman-rs.irx`, then
//! `rmman2-rs.irx` (CDVD-SCMD remote manager flavor),
//! then drive the EE `prussia_devices::remote2` client
//! (init + version + remote_2_6 probes). On PCSX2 `-elf`
//! module entries never execute, so neither the cdvdman
//! SCMD path nor the rmman2 RPC server registers there;
//! init fails typed; loads must succeed. Runtime proof
//! needs HW with a disc/remote (SCMD 0x1E/0x20).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_rmman2] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("rmman2", include_bytes!("../../assets/rmman2-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_rmman2] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_rmman2] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::remote2::Remote2::init() {
        Ok(mut rm) => {
            let _ = writeln!(out, "[iop_rmman2] init ok");
            match rm.version() {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_rmman2] version=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_rmman2] version err {:?}", e);
                }
            }
            match rm.remote_2_6() {
                Ok((r, b)) => {
                    let _ = writeln!(out, "[iop_rmman2] remote_2_6 result={} byte=0x{:02x}", r, b);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_rmman2] remote_2_6 err {:?}", e);
                }
            }
            let mut buffer = prussia_devices::remote2::Remote2Buffer::new();
            match rm.open(&mut buffer) {
                Ok(()) => {
                    let data = rm.read(&buffer);
                    let (connected, state) = rm.link_state(&buffer);
                    let _ = writeln!(
                        out,
                        "[iop_rmman2] open ok status=0x{:08x} button=0x{:08x} connected={} state={}",
                        data.status, data.button, connected, state
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_rmman2] open err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_rmman2] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_rmman2] OK");
    prussia_kernel::exit(0);
}
