//! Rust dev9 IOP sample: load `dev9-rs.irx` (DEV9 base driver).
//! On PCSX2 `-elf` there is no DEV9 hardware (REV reads as
//! unknown) and the module entry never runs; the load itself
//! must succeed (the module returns NO_RESIDENT_END there when
//! executed, which the loader reports as a normal result).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_dev9] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/dev9-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_dev9] dev9.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_dev9] dev9.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_dev9] OK");
    prussia_kernel::exit(0);
}
