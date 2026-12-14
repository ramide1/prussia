//! Loads the Rust-built IOP "blink" module (`prussia_iop_rt/blink`)
//! via `exec_module_buffer` and checks the marker word it DMAs to EE
//! RAM at `0x1800000`.
//!
//! NOTE: on PCSX2 `-elf` boot, late-loaded IOP module entry points do
//! not execute (same limitation as `server_sample` with the C
//! testmod), so the marker check may fail there while load/unload
//! succeed.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

const BLINK_IRX: &[u8] = include_bytes!("../../assets/blink.irx");
const MARKER_ADDR_UNCACHED: *const u32 = 0x2018_0000 as *const u32;
const EXPECTED_MARKER: u32 = 0xB1B1_B1B1;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[blink] start, irx {} bytes", BLINK_IRX.len());

    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[blink] timer init failed: {:?}", e);
    }

    let result = prussia_sif::bootstrap::exec_module_buffer(BLINK_IRX, b"");
    match &result {
        Ok((r, m)) => {
            let _ = writeln!(out, "[blink] exec result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[blink] exec failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    }

    // Give the module a moment to run its DMA, then check EE RAM.
    for _ in 0..100 {
        let _ = prussia_kernel::timers::delay_thread(10_000);
    }
    let marker = unsafe { core::ptr::read_volatile(MARKER_ADDR_UNCACHED) };
    let _ = writeln!(out, "[blink] marker=0x{:08x} expected=0x{:08x}", marker, EXPECTED_MARKER);

    let (module_id, _) = result.unwrap_or((0, 0));
    if module_id != 0 {
        match prussia_sif::bootstrap::stop_module(module_id, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[blink] stop result={} modres={}", r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[blink] stop err: {:?}", e);
            }
        }
        match prussia_sif::bootstrap::unload_module(module_id) {
            Ok(r) => {
                let _ = writeln!(out, "[blink] unload result={}", r);
            }
            Err(e) => {
                let _ = writeln!(out, "[blink] unload err: {:?}", e);
            }
        }
    }

    if marker == EXPECTED_MARKER {
        let _ = writeln!(out, "[blink] OK");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[blink] FAIL (marker mismatch; see PCSX2 note)");
    prussia_kernel::exit(2);
}
