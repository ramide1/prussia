//! Rust IOP xfromman sample: load `extflash-rs.irx` (fls
//! provider for the flash page ops), `sio2man-rs.irx` +
//! `secrman-rs.irx` (providers the shared mcman code still
//! references), then `xfromman-rs.irx` (BUILDING_XFROMMAN
//! flavor of prussia_iop_mcman: DEV9 flash page backing,
//! plain `xfrom` device, xfromman v2.3 exports). On PCSX2
//! `-elf` module entries never execute, so a clean load is
//! the evidence; runtime needs real X-Flash hardware (absent
//! on the SCPH-70012 test console) and is HW-gated.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_xfromman] start");

    for (tag, bytes) in [
        ("extflash", include_bytes!("../../assets/extflash-rs.irx").as_slice()),
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("secrman", include_bytes!("../../assets/secrman-rs.irx").as_slice()),
        ("xfromman", include_bytes!("../../assets/xfromman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_xfromman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_xfromman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_xfromman] OK");
    prussia_kernel::exit(0);
}
