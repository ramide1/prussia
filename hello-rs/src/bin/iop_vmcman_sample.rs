//! Rust IOP vmcman sample: load `sio2man-rs.irx` +
//! `secrman-rs.irx` (import providers the shared mcman code
//! still references), then `vmcman-rs.irx` (the BUILDING_VMCMAN
//! flavor of prussia_iop_mcman: iomanX file backing, `vmc`
//! FSEXT device, no export table). On PCSX2 `-elf` module
//! entries never execute, so a clean load is the evidence;
//! mounting a backing image needs a mass:/hdd: file and is
//! HW-pending (see prussia_iop_mcman crate docs).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_vmcman] start");

    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("secrman", include_bytes!("../../assets/secrman-rs.irx").as_slice()),
        ("vmcman", include_bytes!("../../assets/vmcman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_vmcman] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_vmcman] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_vmcman] OK");
    prussia_kernel::exit(0);
}
