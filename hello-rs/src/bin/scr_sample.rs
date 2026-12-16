//! EE debug console smoke (`prussia_libc::scr`): `init_scr`
//! programs the GS directly (upstream behaviour), prints via
//! the Rust formatter and the C `scr_printf`, exercises cursor
//! movement/colors, takes a TGA screenshot of the 640x224
//! framebuffer (typed failure expected on PCSX2 without a
//! writable `mc0:`), and dumps a stack trace. Note: init_scr
//! resets the DMAC like upstream — this sample does nothing
//! DMA-based afterwards except the screenshot's own transfers.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[scr] start");

    prussia_libc::scr::init_scr();
    let _ = writeln!(out, "[scr] init_scr ok");

    prussia_libc::scr::scr_print(format_args!("hello from scr_print {} {}\n", 42, "world"));
    prussia_libc::scr::scr_print(format_args!("tab:\there\nnext line\n"));
    prussia_libc::scr::scr_print(format_args!("cursor at {} , {}\n", prussia_libc::scr::scr_getX(), prussia_libc::scr::scr_getY()));

    prussia_libc::scr::scr_setXY(10, 10);
    prussia_libc::scr::scr_print(format_args!("at 10,10\n"));
    prussia_libc::scr::scr_clearline(5);
    prussia_libc::scr::scr_setfontcolor(0x00ff_8040);
    prussia_libc::scr::scr_print(format_args!("orange-ish line\n"));

    // C ABI variadic path.
    unsafe {
        prussia_libc::scr::scr_printf(b"via C scr_printf %d %s\n\0".as_ptr() as *const u8, 7, b"c-abi\0".as_ptr() as *const u8);
    }
    let _ = writeln!(out, "[scr] prints ok");
    prussia_libc::scr::scr_clear();
    prussia_libc::scr::scr_print(format_args!("after clear\n"));

    // Stack trace (return addresses).
    let mut trace = [0u32; 8];
    prussia_libc::scr::ps2GetStackTrace(trace.as_mut_ptr(), 8);
    let _ = writeln!(out, "[scr] trace[0]=0x{:08x} trace[1]=0x{:08x}", trace[0], trace[1]);

    // Screenshot of the scr framebuffer (640x224 CT32 at VRAM 0).
    let r = prussia_libc::scr::ps2_screenshot_file(b"mc0:/scr.tga\0".as_ptr(), 0, 640, 224, 0);
    let _ = writeln!(out, "[scr] screenshot_file -> {} (0 expected without mc0)", r);

    let _ = writeln!(out, "[scr] OK");
    prussia_kernel::exit(0);
}
