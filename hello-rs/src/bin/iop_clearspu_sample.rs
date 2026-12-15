//! Rust clearspu IOP sample (LOAD ONLY): loads
//! `clearspu-rs.irx`, the one-shot SPU2 reset module.
//! On PCSX2 `-elf` module entries never execute, so the
//! SPU2 reset does not run there and the load is safe to
//! observe. On real hardware the entry *would* run and
//! silence/reset the SPU2 — that is the module's job;
//! do not load it casually on HW.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_clearspu] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/clearspu-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_clearspu] clearspu.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_clearspu] clearspu.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_clearspu] OK");
    prussia_kernel::exit(0);
}
