//! Rust bdm IOP sample: load `bdm-rs.irx` (Block Device Manager
//! with MBR/GPT partition drivers and the sector cache). There
//! is no EE client for bdm directly — block devices arrive from
//! ata/usbhdfsd drivers — so this verifies the load chain only.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_bdm] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/bdm-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_bdm] bdm.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_bdm] bdm.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_bdm] OK");
    prussia_kernel::exit(0);
}
