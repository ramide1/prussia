//! `Arcade_JV` IOP module (ps2sdk `iop/arcade/acjv` port, v1.1):
//! arcade JV service. Byte/word access to the JV window at 0xB2400000
//! (16-bit cells, 14-bit address) plus the module lifecycle functions.
//! Exports (`acjv` v1.1): `_start` (0), `acJvModuleRestart` (4),
//! `acJvModuleStart` (5), `acJvModuleStatus` (6), `acJvModuleStop` (7),
//! `acJvRead` (8), `acJvWrite` (9), `acJvGet` (10), `acJvPut` (11).
//!
//! Transliteration of `acjv-entry.c` and `jv.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: none behavioural. The `acJvModuleStatus`/`Restart`
//! `-88` returns and the odd-size read/write return values are
//! preserved exactly.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_JV", 1, 1);

/// `acJvAddr` (`acUint32`).
pub type AcJvAddr = u32;
/// `acJvReg`: volatile 16-bit cell in the JV window.
type AcJvReg = *mut u16;
/// JV window base.
const JV_BASE: u32 = 0xB240_0000;

fn jv_ptr(addr: AcJvAddr) -> AcJvReg {
    (2 * (addr & 0x3FFF) + JV_BASE) as AcJvReg
}

/// `acJvRead` (export 8).
#[no_mangle]
pub extern "C" fn acJvRead(addr: AcJvAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut src = jv_ptr(addr);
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

/// `acJvWrite` (export 9).
#[no_mangle]
pub extern "C" fn acJvWrite(addr: AcJvAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dst = jv_ptr(addr);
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

/// `acJvGet` (export 10).
#[no_mangle]
pub extern "C" fn acJvGet(addr: AcJvAddr) -> i32 {
    unsafe {
        let p = jv_ptr(addr);
        (((core::ptr::read_volatile(p.add(1)) << 8) & 0xFF) | (core::ptr::read_volatile(p) & 0xFF)) as i32
    }
}

/// `acJvPut` (export 11).
#[no_mangle]
pub extern "C" fn acJvPut(addr: AcJvAddr, value: i32) -> i32 {
    unsafe {
        let p = jv_ptr(addr);
        core::ptr::write_volatile(p, value as u16);
        core::ptr::write_volatile(p.add(1), (value >> 8) as u16);
    }
    value
}

/// `acJvModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acJvModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        core::ptr::write_volatile(0xB241_6002 as *mut u16, 0);
    }
    0
}

/// `acJvModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acJvModuleStop() -> i32 {
    unsafe {
        core::ptr::write_volatile(0xB241_6000 as *mut u16, 0);
    }
    0
}

/// `acJvModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acJvModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acJvModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acJvModuleStatus() -> i32 {
    -88
}

extern "C" {
    /// `acjv` v1.1 export table (defined in asm below).
    static _exp_acjv: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acjv))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acJvEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acJvModuleStart(argc, argv);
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

// acjv v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acjv\n",
    "_exp_acjv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acjv\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acJvModuleRestart\n",
    ".word acJvModuleStart\n",
    ".word acJvModuleStatus\n",
    ".word acJvModuleStop\n",
    ".word acJvRead\n",
    ".word acJvWrite\n",
    ".word acJvGet\n",
    ".word acJvPut\n",
    ".word 0\n",
);