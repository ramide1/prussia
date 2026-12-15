//! Rust fileio IOP sample: load the Rust `fileio.irx`
//! (FILEIO_service + iopheap RPC servers), then drive it with the
//! EE `prussia_fileio` client. On PCSX2 `-elf` the module entry
//! never executes, so the client bind fails with a typed error
//! there (the resident C fileio is not disturbed); on hardware
//! the servers replace the boot fileio and route to the IOP
//! device drivers.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::FileIo;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_fileio] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/fileio-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_fileio] fileio.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_fileio] fileio.irx load err {:?}", e);
        }
    }

    match FileIo::init() {
        Ok(fio) => match fio.getstat("mc0:/BOOT/ICON.SYS") {
            Ok(st) => {
                let _ = writeln!(out, "[iop_fileio] getstat mode=0x{:x} size={}", st.mode, st.size);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_fileio] getstat err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_fileio] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_fileio] OK");
    prussia_kernel::exit(0);
}
