//! Rust accore IOP sample: load `acdev-rs.irx`, then `accore-rs.irx`
//! (arcade core: DMA and interrupt services). Arcade hardware is not
//! available here; on PCSX2 `-elf` late-loaded module entries never
//! execute, so this is load-level evidence (the `modres` values).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_accore] start");

    for (tag, bytes) in [
        ("acdev", include_bytes!("../../assets/acdev-rs.irx").as_slice()),
        ("accore", include_bytes!("../../assets/accore-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_accore] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_accore] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_accore] OK");
    prussia_kernel::exit(0);
}
