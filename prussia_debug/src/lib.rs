//! Routines for BIOS debug output.
#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

use core::arch::asm;
use core::panic::PanicInfo;
use core::{fmt, ptr};

pub mod sio;

/// A zero-sized type for printing to the EE debug console.
pub struct EEOut;

static mut EE_DEBUG_OUT: *mut u8 = 0x1000_f180 as *mut u8;

impl fmt::Write for EEOut {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for c in s.bytes() {
            unsafe {
                ptr::write_volatile(EE_DEBUG_OUT, c);
            }
        }
        Ok(())
    }
}

/// Shared panic handler: print `[EE] <info>` to [`EEOut`], then break
/// (stops PCSX2) and loop. Adopt via
/// `#[panic_handler] fn panic(info: &PanicInfo) -> ! { prussia_debug::panic_handler(info) }`
/// (do not also link `panic-halt` in the same binary).
pub fn panic_handler(info: &PanicInfo) -> ! {
    use fmt::Write as _;
    let mut out = EEOut;
    let _ = writeln!(out, "[EE] {}", info);
    unsafe { asm!("break") }
    loop {}
}
