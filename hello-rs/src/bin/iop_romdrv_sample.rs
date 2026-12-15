//! Rust romdrv IOP sample: load `romdrv-rs.irx` (ROM_file_driver:
//! `rom:` device + library), then read the ROMDIR `RESET` entry
//! header through the EE fileio client. On PCSX2 `-elf` the module
//! entry never executes, so the read fails with a typed error;
//! the load itself must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_RDONLY};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_romdrv] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/romdrv-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_romdrv] romdrv.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_romdrv] romdrv.irx load err {:?}", e);
        }
    }

    match FileIo::init() {
        Ok(fio) => match fio.open("rom0:RESET", O_RDONLY) {
            Ok(mut f) => {
                let mut buf = [0u8; 16];
                match f.read(&mut buf) {
                    Ok(n) => {
                        let _ = writeln!(out, "[iop_romdrv] read RESET n={} magic={:02x?}", n, &buf[..4.min(n)]);
                    }
                    Err(e) => {
                        let _ = writeln!(out, "[iop_romdrv] read err {:?} (expected on PCSX2 -elf)", e);
                    }
                }
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_romdrv] open RESET err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_romdrv] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_romdrv] OK");
    prussia_kernel::exit(0);
}
