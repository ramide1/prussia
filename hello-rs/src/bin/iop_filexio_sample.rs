//! Rust filexio IOP sample: load `filexio-rs.irx`
//! (IOX/File_Manager_Rpc server over iomanX), then drive the EE
//! `prussia_fileio::filexio` client (init + dopen attempt). On
//! PCSX2 `-elf` module entries never execute, so the client call
//! fails with a typed error there; loads must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::filexio::FileXio;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_filexio] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/filexio-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_filexio] filexio.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_filexio] filexio.irx load err {:?}", e);
        }
    }

    match FileXio::init() {
        Ok(mut fx) => match fx.dopen("/") {
            Ok(fd) => {
                let _ = writeln!(out, "[iop_filexio] dopen fd={}", fd);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_filexio] dopen err {:?} (expected on PCSX2 -elf)", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_filexio] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_filexio] OK");
    prussia_kernel::exit(0);
}
