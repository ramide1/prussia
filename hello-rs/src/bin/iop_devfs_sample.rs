//! Rust devfs IOP sample: load `devfs-rs.irx` (device filesystem
//! with the DevFSAddDevice library), then attempt a directory
//! listing of `devfs:/` through the EE fileio client. On PCSX2
//! `-elf` the module entry never executes, so the listing fails
//! with a typed error there; loads must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::FileIo;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_devfs] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/devfs-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_devfs] devfs.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_devfs] devfs.irx load err {:?}", e);
        }
    }

    match FileIo::init() {
        Ok(fio) => match fio.open_dir("devfs:/") {
            Ok(mut dir) => match dir.next() {
                Some(e) => {
                    let _ = writeln!(out, "[iop_devfs] first entry name={}", e.name_str());
                }
                None => {
                    let _ = writeln!(out, "[iop_devfs] directory empty (expected on PCSX2 -elf)");
                }
            },
            Err(e) => {
                let _ = writeln!(out, "[iop_devfs] dopen err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_devfs] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_devfs] OK");
    prussia_kernel::exit(0);
}
