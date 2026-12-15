//! Rust ps2snd IOP sample: load `libsd-rs.irx`, then
//! `ps2snd-rs.irx` (libsd RPC proxy + ADPCM streaming),
//! then drive the EE `prussia_ps2snd` client (init +
//! param/mem probes). On PCSX2 `-elf` module entries
//! never execute, so neither the libsd library nor the
//! ps2snd RPC server registers there; init fails with a
//! typed error; loads must succeed. Runtime proof needs
//! HW (streaming reads real files over ioman).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_ps2snd] start");

    for (tag, bytes) in [
        ("libsd", include_bytes!("../../assets/libsd-rs.irx").as_slice()),
        ("ps2snd", include_bytes!("../../assets/ps2snd-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_ps2snd] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_ps2snd] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_ps2snd::Ps2Snd::init(0) {
        Ok(mut snd) => {
            let _ = writeln!(out, "[iop_ps2snd] init ok");
            match snd.get_param(0x0900) {
                Ok(v) => {
                    let _ = writeln!(out, "[iop_ps2snd] get_param(MVOLL)={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_ps2snd] get_param err {:?}", e);
                }
            }
            match snd.query_max_free_mem_size() {
                Ok(n) => {
                    let _ = writeln!(out, "[iop_ps2snd] query_max_free_mem={}", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_ps2snd] query err {:?}", e);
                }
            }
            match snd.stream_close() {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_ps2snd] stream_close={} (no stream open)", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_ps2snd] stream_close err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_ps2snd] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_ps2snd] OK");
    prussia_kernel::exit(0);
}
