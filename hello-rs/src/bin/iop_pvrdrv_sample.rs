//! Rust pvrdrv IOP sample: load `pvrdrv-rs.irx` (DESR DVR
//! basic driver over DEV9). On PCSX2 `-elf` module entries
//! never execute, so this proves packaging/loading only
//! (`modres=0`), like the other IOP load samples.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_pvrdrv] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/pvrdrv-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_pvrdrv] pvrdrv.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_pvrdrv] pvrdrv.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_pvrdrv] OK");
    prussia_kernel::exit(0);
}
