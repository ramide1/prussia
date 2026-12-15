//! `Additional_ROM_Driver_2` IOP module (ps2sdk
//! `iop/fs/addrom2` port, based on the module from ROM
//! 1.8.0cd, Academic Free License 2.0 upstream): with
//! interrupts suspended, saves the SSBUSC device-1 base/delay,
//! remaps dev1 to `0xBE000000` with delay `0x183444`, and
//! registers the `0xBE400000` window as ROM device unit 2
//! through `romAddDevice`. On failure it prints "ROM directory
//! not found" and restores the saved delay/base (still under
//! the same suspend section, as upstream). Always returns
//! `MODULE_NO_RESIDENT_END` (the unit stays registered with
//! romdrv).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! addrom2.irx target/iop/release/prussia_iop_addrom2`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CpuResumeIntr, CpuSuspendIntr, Kprintf};
use prussia_iop_rt::imports::{
    GetBaseAddress, GetDelay, SetBaseAddress, SetDelay, romAddDevice,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END};

irx_id!("Additional_ROM_Driver_2", 1, 1);

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let base_address = GetBaseAddress(1);
        let delay = GetDelay(1);
        SetBaseAddress(1, 0xBE00_0000);
        SetDelay(1, 0x183444);
        if romAddDevice(2, 0xBE40_0000usize as *const c_void) != 0 {
            Kprintf(b"ROM directory not found\n\0".as_ptr());
            SetDelay(1, delay as u32);
            SetBaseAddress(1, base_address as u32);
        }
        CpuResumeIntr(state);
    }
    MODULE_NO_RESIDENT_END
}
