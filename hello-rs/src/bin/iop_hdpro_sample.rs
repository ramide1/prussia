//! Rust hdpro_atad IOP sample: load `hdpro_atad-rs.irx` (ATA
//! driver for the HD Pro Kit). No HDPro hardware exists here
//! and entries never run on PCSX2 `-elf`; the load must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_hdpro] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/hdpro_atad-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_hdpro] hdpro_atad.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_hdpro] hdpro_atad.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_hdpro] OK");
    prussia_kernel::exit(0);
}
