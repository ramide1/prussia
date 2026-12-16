//! GS dx/dy offset sample: exercise the `_GetGsDxDyOffset`
//! kernel syscall (0x80) for a few output modes and print
//! the `dx`/`dy`/`dw`/`dh` the kernel reports. On PCSX2 the
//! HLE/BIOS kernel may leave the outputs untouched (zeros
//! here); the call path itself (5-arg syscall with the fifth
//! argument on the stack) is what is verified.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[gs-dxdy] start");

    for mode in [0x02i32, 0x03, 0x50, 0x51, 0x1a, 0x2b] {
        let (mut dx, mut dy, mut dw, mut dh) = (0i32, 0i32, 0i32, 0i32);
        prussia_kernel::get_gs_dxdy_offset(
            mode,
            &mut dx as *mut i32,
            &mut dy as *mut i32,
            &mut dw as *mut i32,
            &mut dh as *mut i32,
        );
        let _ = writeln!(out, "[gs-dxdy] mode=0x{:02x} dx={} dy={} dw={} dh={}", mode, dx, dy, dw, dh);
    }

    let _ = writeln!(out, "[gs-dxdy] OK");
    prussia_kernel::exit(0);
}
