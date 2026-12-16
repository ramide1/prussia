//! Rust sdsq IOP sample: load `sdsq-rs.irx` (SQ sequencer data
//! parser) and report the loader result. On PCSX2 `-elf` module
//! entries never execute, so only the load (`modres`) is proven;
//! the parser surface needs a consumer module with real SQ data.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sdsq] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/sdsq-rs.irx").as_slice(),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_sdsq] sdsq.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sdsq] sdsq.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_sdsq] OK");
    prussia_kernel::exit(0);
}
