//! Rust rspu2drv IOP sample (LOAD ONLY): loads `rspu2drv-rs.irx`, the
//! SPU2 RPC driver that also exposes the libsnd2 sequencer API to the
//! EE. On PCSX2 `-elf` module entries never execute, so only the load
//! (`modres`) is proven here.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_rspu2drv] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/rspu2drv-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_rspu2drv] rspu2drv.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_rspu2drv] rspu2drv.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_rspu2drv] OK");
    prussia_kernel::exit(0);
}
