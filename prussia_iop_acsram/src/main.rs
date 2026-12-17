//! `Arcade_SRAM` IOP module (ps2sdk `iop/arcade/acsram` port, v1.1):
//! arcade SRAM service. Reads/writes the SRAM window at 0xB2500000
//! (16-bit cells, 8-bit accesses) and exposes the module lifecycle
//! functions. Exports (`acsram` v1.1): `_start` (0),
//! `acSramModuleRestart` (4), `acSramModuleStart` (5),
//! `acSramModuleStatus` (6), `acSramModuleStop` (7), `acSramRead` (8),
//! `acSramWrite` (9).
//!
//! Transliteration of `acsram-entry.c` and `sram.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: none behavioural. The SRAM address arithmetic
//! (`2 * (addr & 0x7FFF) + 0xB2500000`) and the odd-size read/write
//! return values are preserved exactly.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_SRAM", 1, 1);

/// `acSramAddr` (`acUint32`).
pub type AcSramAddr = u32;
/// SRAM window base.
const SRAM_BASE: u32 = 0xB250_0000;

/// `acSramRead` (export 8).
#[no_mangle]
pub extern "C" fn acSramRead(addr: AcSramAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut src = (2 * (addr & 0x7FFF) + SRAM_BASE) as *mut u16;
        let mut dst = buf as *mut u8;
        let mut i = size;
        while i > 0 {
            i -= 1;
            *dst = core::ptr::read_volatile(src as *const u8);
            src = src.add(1);
            dst = dst.add(1);
        }
        size - i
    }
}

/// `acSramWrite` (export 9).
#[no_mangle]
pub extern "C" fn acSramWrite(addr: AcSramAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dst = (2 * (addr & 0x7FFF) + SRAM_BASE) as *mut u16;
        let mut src = buf as *const u8;
        let mut i = size;
        while i > 0 {
            i -= 1;
            core::ptr::write_volatile(dst, *src as u16);
            dst = dst.add(1);
            src = src.add(1);
        }
        size - i
    }
}

/// `acSramModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acSramModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    0
}

/// `acSramModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acSramModuleStop() -> i32 {
    0
}

/// `acSramModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acSramModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    0
}

/// `acSramModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acSramModuleStatus() -> i32 {
    1
}

extern "C" {
    /// `acsram` v1.1 export table (defined in asm below).
    static _exp_acsram: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acsram))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acSramEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acSramModuleStart(argc, argv);
    // cppcheck-suppress knownConditionTrueFalse
    if ret < 0 {
        return ret;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    MODULE_RESIDENT_END
}

// acsram v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acsram\n",
    "_exp_acsram:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acsram\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acSramModuleRestart\n",
    ".word acSramModuleStart\n",
    ".word acSramModuleStatus\n",
    ".word acSramModuleStop\n",
    ".word acSramRead\n",
    ".word acSramWrite\n",
    ".word 0\n",
);