//! Rust mcman sample: load `sio2man-rs.irx` + `mcman-rs.irx`,
//! then the ps2sdk C `mcserv.irx` on top. The C mcserv imports
//! the `mcman` v2.3 library (McDetectCard..McCheckBlock), so a
//! clean load proves our Rust export table resolves ordinal for
//! ordinal. On PCSX2 `-elf` module entries never execute (see
//! capability map), so the EE `McCard::init` still fails typed
//! there; the loadcore-level resolution is what is verified here.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mcman] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/sio2man-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_mcman] sio2man-rs loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mcman] sio2man-rs load err {:?}", e);
        }
    }
    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/mcman-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_mcman] mcman-rs loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mcman] mcman-rs load err {:?}", e);
        }
    }
    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/mcserv.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_mcman] C mcserv loaded result={} modres={} (mcman exports resolved)", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mcman] C mcserv load err {:?}", e);
        }
    }

    match prussia_devices::mc_rpc::McCard::init() {
        Ok(mut mc) => match mc.get_info(0, 0) {
            Ok(info) => {
                let _ = writeln!(
                    out,
                    "[iop_mcman] mc0 type={} free={} formatted={} result={}",
                    info.card_type, info.free_blocks, info.formatted, info.result
                );
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_mcman] mc get_info err {}", e.0);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[iop_mcman] mc init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[iop_mcman] OK");
    prussia_kernel::exit(0);
}
