//! Rust AHX IOP sample: load `libsd-rs.irx`, then
//! `ahx-rs.irx`, then drive the EE `prussia_devices::ahx`
//! client (init only — no song file in this environment).
//! On PCSX2 `-elf` module entries never execute, so the
//! EE init fails typed; audible playback needs HW + a
//! song file on disc/USB.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_ahx] start");

    for (tag, bytes) in [
        ("libsd", include_bytes!("../../assets/libsd-rs.irx").as_slice()),
        ("ahx", include_bytes!("../../assets/ahx-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_ahx] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_ahx] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::ahx::Ahx::init() {
        Ok(mut ahx) => {
            let _ = writeln!(out, "[iop_ahx] init ok songbuffer=0x{:x}", ahx.songbuffer_addr());
            let _ = ahx.quit();
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_ahx] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_ahx] OK");
    prussia_kernel::exit(0);
}
