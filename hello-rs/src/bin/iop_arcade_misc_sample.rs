//! Rust arcade misc IOP sample: load `acsram-rs.irx` (arcade SRAM
//! service), `cdvdman-rs.irx`, `acrtc-rs.irx` (RTC/ID test RPC
//! server), `acjv-rs.irx` (JV service) and `acdev9-rs.irx` (arcade DEV9
//! stub driver), `acmem-rs.irx` (memory access) and `actimer-rs.irx`
//! (timer service) and `acfpgald-rs.irx` (FPGA loader). Arcade hardware is not available here and PCSX2 `-elf`
//! never executes late-loaded module entries, so this is load-level
//! evidence only.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_arcade_misc] start");

    for (tag, bytes) in [
        ("acsram", include_bytes!("../../assets/acsram-rs.irx").as_slice()),
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("acrtc", include_bytes!("../../assets/acrtc-rs.irx").as_slice()),
        ("acjv", include_bytes!("../../assets/acjv-rs.irx").as_slice()),
        ("acdev9", include_bytes!("../../assets/acdev9-rs.irx").as_slice()),
        ("acmem", include_bytes!("../../assets/acmem-rs.irx").as_slice()),
        ("accore", include_bytes!("../../assets/accore-rs.irx").as_slice()),
        ("actimer", include_bytes!("../../assets/actimer-rs.irx").as_slice()),
        ("acfpgald", include_bytes!("../../assets/acfpgald-rs.irx").as_slice()),
        ("s147mdev", include_bytes!("../../assets/s147mdev-rs.irx").as_slice()),
        ("s147nand", include_bytes!("../../assets/s147nand-rs.irx").as_slice()),
        ("romwrite", include_bytes!("../../assets/romwrite-rs.irx").as_slice()),
        ("s147ctrl", include_bytes!("../../assets/s147ctrl-rs.irx").as_slice()),
        ("s147link", include_bytes!("../../assets/s147link-rs.irx").as_slice()),
        ("s147netb", include_bytes!("../../assets/s147netb-rs.irx").as_slice()),
        ("acjvld", include_bytes!("../../assets/acjvld-rs.irx").as_slice()),
        ("acram", include_bytes!("../../assets/acram-rs.irx").as_slice()),
        ("acata", include_bytes!("../../assets/acata-rs.irx").as_slice()),
        ("acatad", include_bytes!("../../assets/acatad-rs.irx").as_slice()),
        ("acflash", include_bytes!("../../assets/acflash-rs.irx").as_slice()),
        ("accdvd", include_bytes!("../../assets/accdvd-rs.irx").as_slice()),
        ("accdvde", include_bytes!("../../assets/accdvde-rs.irx").as_slice()),
        ("xesdrv", include_bytes!("../../assets/xesdrv-rs.irx").as_slice()),
        ("dvrdv", include_bytes!("../../assets/dvrdv-rs.irx").as_slice()),
        ("dvripl", include_bytes!("../../assets/dvripl-rs.irx").as_slice()),
        ("dvrav", include_bytes!("../../assets/dvrav-rs.irx").as_slice()),
        ("dvrfile", include_bytes!("../../assets/dvrfile-rs.irx").as_slice()),
        ("sdsq", include_bytes!("../../assets/sdsq-rs.irx").as_slice()),
        ("dvrmisc", include_bytes!("../../assets/dvrmisc-rs.irx").as_slice()),
        ("dvr", include_bytes!("../../assets/dvr-rs.irx").as_slice()),
        ("acmeme", include_bytes!("../../assets/acmeme-rs.irx").as_slice()),
        ("acuart", include_bytes!("../../assets/acuart-rs.irx").as_slice()),
        ("acuart_tty", include_bytes!("../../assets/acuart_tty-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_arcade_misc] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_arcade_misc] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_arcade_misc] OK");
    prussia_kernel::exit(0);
}
