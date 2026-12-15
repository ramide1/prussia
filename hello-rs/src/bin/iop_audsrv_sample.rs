//! Rust audsrv IOP sample: load `libsd-rs.irx`, then
//! `audsrv-rs.irx` (PCM/CDDA/ADPCM streaming server),
//! then drive the EE `prussia_audsrv` client (init +
//! format/volume probes). On PCSX2 `-elf` module entries
//! never execute, so neither the libsd library nor the
//! audsrv RPC server registers there; init fails with a
//! typed error; loads must succeed. Audible runtime
//! proof needs HW (or a PCSX2 setup that runs IOP entry
//! points, which `-elf` does not).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_audsrv] start");

    for (tag, bytes) in [
        ("libsd", include_bytes!("../../assets/libsd-rs.irx").as_slice()),
        ("audsrv", include_bytes!("../../assets/audsrv-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_audsrv] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_audsrv] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_audsrv::Audsrv::init() {
        Ok(mut srv) => {
            let _ = writeln!(out, "[iop_audsrv] init ok");
            let fmt = prussia_audsrv::Fmt {
                freq: 48000,
                bits: 16,
                channels: 2,
            };
            match srv.set_format(&fmt) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_audsrv] set_format(48000/16/2)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_audsrv] set_format err {:?}", e);
                }
            }
            match srv.set_volume(prussia_audsrv::MAX_VOLUME) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_audsrv] set_volume(max)={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_audsrv] set_volume err {:?}", e);
                }
            }
            match srv.available() {
                Ok(n) => {
                    let _ = writeln!(out, "[iop_audsrv] available={}", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_audsrv] available err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_audsrv] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_audsrv] OK");
    prussia_kernel::exit(0);
}
