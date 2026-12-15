//! Rust sdrdrv IOP sample: load `libsd-rs.irx` then
//! `sdrdrv-rs.irx` (EE sound RPC server over the SPU2 engine),
//! then bind/init through the EE `prussia_sdr` client. On
//! PCSX2 `-elf` module entries never execute, so the bind fails
//! with a typed error there; loads (and libsd import
//! resolution) must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sdrdrv] start");

    for (tag, bytes) in [
        ("libsd", include_bytes!("../../assets/libsd-rs.irx").as_slice()),
        ("sdrdrv", include_bytes!("../../assets/sdrdrv-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_sdrdrv] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_sdrdrv] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_sdr::Sdr::init() {
        Ok(mut sdr) => {
            let r = sdr.remote(prussia_sdr::CMD_INIT, [0, 0, 0, 0, 0, 0]);
            let _ = writeln!(out, "[iop_sdrdrv] sdr init ok, remote init ret={}", r);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sdrdrv] sdr init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_sdrdrv] OK");
    prussia_kernel::exit(0);
}
