//! Rust sdhd IOP sample (LOAD ONLY): loads `sdhd-rs.irx`, the
//! Sound_Data_HD sound-bank parser library. On PCSX2 `-elf` module
//! entries never execute, so only the load (`modres`) is proven here.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sdhd] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/sdhd-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_sdhd] sdhd.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sdhd] sdhd.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_sdhd] OK");
    prussia_kernel::exit(0);
}
