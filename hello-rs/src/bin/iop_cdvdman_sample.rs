//! Rust cdvdman IOP sample: load the Rust `cdvdman.irx` (CDVD
//! hardware driver + `cdrom:` device + `sceCd*` exports), then
//! drive the EE CDVD client. The EE RPC servers live in cdvdfsv
//! (not yet ported), and on PCSX2 `-elf` module entries never
//! execute, so the client init fails with a typed bind error
//! there. On hardware the load replaces the boot cdvdman.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_cdvdman] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/cdvdman-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_cdvdman] cdvdman.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_cdvdman] cdvdman.irx load err {:?}", e);
        }
    }

    match prussia_devices::cdvd::Cdvd::init() {
        Ok(mut cd) => {
            let _ = writeln!(out, "[iop_cdvdman] cdvd init ok, disk type={:?}", cd.get_disk_type());
            let _ = writeln!(out, "[iop_cdvdman] disk_ready={:?}", cd.disk_ready(1));
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_cdvdman] cdvd init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_cdvdman] OK");
    prussia_kernel::exit(0);
}
