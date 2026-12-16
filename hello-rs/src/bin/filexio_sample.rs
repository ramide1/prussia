//! Port of ps2sdk `ee/rpc/filexio/samples/main`: reset the
//! IOP, load IOMANX + FILEXIO, init the fileXio library, then
//! print "Hello using fileXio" forever.
//!
//! Deviations: the IOP reset (`SifIopReset` + SBV patches) is
//! skipped — it hangs PCSX2's HLE IOP permanently (it never
//! reboots), and upstream itself skips it for PCSX2 builds
//! (`BUILD_FOR_PCSX2`); modules load normally instead. The
//! print loop is finite (100 lines) for verifiability. On
//! PCSX2 `-elf` the loaded module entry never executes, so
//! init reports a typed bind error.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[filexio] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/filexio-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[filexio] filexio.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio] filexio.irx load err {:?}", e);
        }
    }

    match prussia_fileio::filexio::FileXio::init() {
        Ok(_x) => {
            for _ in 0..100 {
                let _ = writeln!(out, "Hello using fileXio");
            }
            let _ = writeln!(out, "[filexio] OK");
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio] fileXioInit failed: {:?}", e);
        }
    }
    prussia_kernel::exit(0);
}
