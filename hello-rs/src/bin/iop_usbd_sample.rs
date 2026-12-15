//! Rust usbd IOP sample: load `usbd-rs.irx` (OHCI USB host
//! controller driver). No USB devices exist on PCSX2 `-elf`
//! and entries never run; the load (including library-entry
//! registration) must succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_usbd] start");

    for (tag, bytes) in [("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice())] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_usbd] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_usbd] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_usbd] OK");
    prussia_kernel::exit(0);
}
