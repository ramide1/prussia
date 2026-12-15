//! Rust secrman/secrsif/IOP security sample: load the
//! chain `sio2man-rs`, `cdvdman-rs`, `mcman-rs` (registers
//! the card handlers), `secrman-rs` (KELF crypto core),
//! `secrsif-rs` (7 RPC servers) and `sec_checker-rs`
//! (periodic detect loop), then probe with the EE
//! `prussia_devices::secr` client (binds all 7 SIDs) and
//! a basic GetICVPS2 command (Mechacon SCMD 0x98 — on
//! PCSX2 `-elf` module entries never execute, so no
//! servers register and init fails typed; loads must
//! succeed). Real KELF operations need HW + a card/disc.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_secr] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("mcman", include_bytes!("../../assets/mcman-rs.irx").as_slice()),
        ("secrman", include_bytes!("../../assets/secrman-rs.irx").as_slice()),
        ("secrsif", include_bytes!("../../assets/secrsif-rs.irx").as_slice()),
        ("sec_checker", include_bytes!("../../assets/sec_checker-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_secr] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_secr] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match prussia_devices::secr::Secr::init() {
        Ok(mut secr) => {
            let _ = writeln!(out, "[iop_secr] init ok (7 servers bound)");
            let mut icvps2 = [0u8; 8];
            match secr.download_get_icvps2(&mut icvps2) {
                Ok(r) => {
                    let _ = writeln!(out, "[iop_secr] get_icvps2 result={} icv={:02x?}", r, icvps2);
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_secr] get_icvps2 err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_secr] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_secr] OK");
    prussia_kernel::exit(0);
}
