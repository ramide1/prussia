//! Rust cdfs IOP sample: load `cdvdman-rs.irx` then `cdfs-rs.irx`
//! (`cdfs:` ISO9660 device), then query via the EE fileio client.
//! On PCSX2 `-elf` module entries never execute (no disc either),
//! so the query returns a typed error there; loads must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::FileIo;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_cdfs] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("cdfs", include_bytes!("../../assets/cdfs-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_cdfs] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_cdfs] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match FileIo::init() {
        Ok(fio) => match fio.getstat("cdfs:/SYSTEM.CNF") {
            Ok(st) => {
                let _ = writeln!(out, "[iop_cdfs] getstat mode=0x{:x} size={}", st.mode, st.size);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_cdfs] getstat err {:?} (expected: no disc / PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_cdfs] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_cdfs] OK");
    prussia_kernel::exit(0);
}
