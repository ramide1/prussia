//! Rust sior IOP sample: start the EE SIOR RPC server
//! (`prussia_devices::sior`), load `sior-rs.irx`, and
//! report the load result. On PCSX2 `-elf` the module
//! entry never executes (no bind/register there); the
//! bind loop + export registration over the EE server is
//! HW evidence. Runtime serial I/O needs a serial link.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

static mut SIOR_STACK: [u8; 4096] = [0; 4096];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_sior] start");

    let stack: &'static mut [u8] = unsafe { &mut *core::ptr::addr_of_mut!(SIOR_STACK) };
    match prussia_devices::sior::init(0x40, stack) {
        Ok(tid) => {
            let _ = writeln!(out, "[iop_sior] EE sior server thread={}", tid);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sior] EE sior server err {:?}", e);
        }
    }

    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/sior-rs.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_sior] sior.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_sior] sior.irx load err {:?}", e);
        }
    }

    let _ = writeln!(out, "[iop_sior] OK");
    prussia_kernel::exit(0);
}
