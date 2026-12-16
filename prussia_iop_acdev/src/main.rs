//! `arcade_device_service` IOP module (ps2sdk `iop/arcade/acdev` port,
//! v1.1): arcade device service. Registers the `acdev` library
//! (`SetAcMemDelayReg`/`GetAcMemDelayReg`/`SetAcIoDelayReg`/
//! `GetAcIoDelayReg` over SSBUSC `SetDelay`/`GetDelay`), programs the
//! arcade memory delay register and registers the arcade ROM device at
//! 0xB0000000.
//!
//! Transliteration of `acdev.c` (AFL 2.0, ps2dev). Arcade hardware
//! (CoinOp) does not exist in this environment: the evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, Kprintf, RegisterLibraryEntries,
};
use prussia_iop_rt::imports::{romAddDevice, GetDelay, IrxExportTable, SetDelay};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("arcade_device_service", 1, 1);

/// `SetAcMemDelayReg` (acdev ordinal 4): SSBUSC device 10.
#[no_mangle]
pub extern "C" fn SetAcMemDelayReg(value: u32) -> i32 {
    unsafe { SetDelay(10, value) }
}

/// `GetAcMemDelayReg` (5).
#[no_mangle]
pub extern "C" fn GetAcMemDelayReg() -> i32 {
    unsafe { GetDelay(10) }
}

/// `SetAcIoDelayReg` (6): SSBUSC device 11.
#[no_mangle]
pub extern "C" fn SetAcIoDelayReg(value: u32) -> i32 {
    unsafe { SetDelay(11, value) }
}

/// `GetAcIoDelayReg` (7).
#[no_mangle]
pub extern "C" fn GetAcIoDelayReg() -> i32 {
    unsafe { GetDelay(11) }
}

extern "C" {
    /// `acdev` v1.1 export table (defined in asm below).
    static _exp_acdev: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acdev))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    let mut state: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state);
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            CpuResumeIntr(state);
            return 1;
        }
        SetAcMemDelayReg(0x1A30FF);
        if romAddDevice(1, 0xB000_0000 as *const c_void) != 0 {
            Kprintf(b"Arcade ROM directory not found\n\0".as_ptr());
        }
        CpuResumeIntr(state);
    }
    MODULE_RESIDENT_END
}

// acdev v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acdev\n",
    "_exp_acdev:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acdev\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word SetAcMemDelayReg\n",
    ".word GetAcMemDelayReg\n",
    ".word SetAcIoDelayReg\n",
    ".word GetAcIoDelayReg\n",
    ".word 0\n",
);