//! Rust DEV9-extras IOP sample: load `cdvdman-rs.irx`, then
//! `poweroff-rs.irx` (Poweroff_Handler — its entry chains the
//! CDVD interrupt handler, so cdvdman must be in first) and
//! `extflash-rs.irx` (fls), then attempt one EE bind to the
//! `PWROFF_IRX` server (0x9090900). On PCSX2 `-elf` module
//! entries never execute, so neither the poweroff RPC server
//! nor the fls exports register there; the bind fails with a
//! typed error; loads must succeed. WARNING: do NOT send
//! `PWROFF_SHUTDOWN` from this sample on hardware — it powers
//! the console off.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_dev9extras] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("poweroff", include_bytes!("../../assets/poweroff-rs.irx").as_slice()),
        ("extflash", include_bytes!("../../assets/extflash-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_dev9extras] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_dev9extras] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_sif::rpc::init() {
        Ok(()) => match prussia_sif::rpc::Client::bind(0x9090900) {
            Ok(c) => {
                let _ = writeln!(out, "[iop_dev9extras] PWROFF bind ok server_bound={}", c.server_bound());
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_dev9extras] PWROFF bind err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_dev9extras] rpc init err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_dev9extras] OK");
    prussia_kernel::exit(0);
}
