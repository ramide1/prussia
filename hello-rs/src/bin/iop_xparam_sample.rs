//! Rust xparam IOP sample: load `xparam-rs.irx` (Deckard/TOOL
//! XPARAM setter). On MIPS IOPs the module body is a no-op by
//! design (PowerPC-only path) and always returns
//! NO_RESIDENT_END; on PCSX2 `-elf` entries never execute, so
//! this proves packaging/loading only (`modres` per the
//! no-resident return), like the other IOP load samples.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_xparam] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/xparam-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_xparam] xparam.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_xparam] xparam.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_xparam] OK");
    prussia_kernel::exit(0);
}
