//! `ARCADE_DEV9_driver` IOP module (ps2sdk `iop/arcade/acdev9` port,
//! v1.80): arcade DEV9 driver stub. Registers the `dev9` v1.1 export
//! table where every hardware-facing entry is a stub that prints its
//! name and hangs forever (`while (1);`), exactly as upstream; only the
//! power-off registration returns 0. Exports (`dev9` v1.1): `_start`
//! (0), `sceDev9Terminate` (2), `SpdRegisterIntrHandler` (4),
//! `SpdDmaTransfer` (5), `Dev9CardStop` (6), `SpdIntrEnable` (7),
//! `SpdIntrDisable` (8), `SpdGetEthernetID` (9), `SpdSetLED` (10),
//! `Dev9RegisterPowerOffHandler` (11).
//!
//! Transliteration of `acdev9.c` (AFL 2.0, ps2dev). This is a different
//! module from `prussia_iop_dev9` (the real DEV9 driver) and is not
//! loaded together with it; it exists for arcade titles. Hardware is
//! not available: evidence is build + PCSX2 load.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("ARCADE_DEV9_driver", 1, 80);

/// Format for [`print_msg`], through a function so the merged string
/// constant yields one adjacent HI16/LO16 pair.
#[inline(never)]
fn fmt_ss() -> *const u8 {
    core::hint::black_box(b"%s%s\0".as_ptr())
}

/// `printf` on a constant message (two `%s` avoid the `puts` lowering).
fn print_msg(msg: *const u8) {
    unsafe {
        let end = msg.add(strlen(msg));
        prussia_iop_rt::imports::printf(fmt_ss(), msg, end);
    }
}

fn strlen(s: *const u8) -> usize {
    let mut n = 0;
    unsafe {
        while *s.add(n) != 0 {
            n += 1;
        }
    }
    n
}

/// `SpdRegisterIntrHandler` (export 4): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdRegisterIntrHandler(_intr: i32, _cb: *mut c_void) {
    print_msg(b"SpdRegisterIntrHandler\n\0".as_ptr());
    loop {}
}

/// `SpdDmaTransfer` (export 5): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdDmaTransfer(_ctrl: i32, _buf: *mut c_void, _bcr: i32, _dir: i32) -> i32 {
    print_msg(b"SpdDmaTransfer\n\0".as_ptr());
    loop {}
}

/// `Dev9CardStop` (export 6): stub that hangs.
#[no_mangle]
pub extern "C" fn Dev9CardStop() {
    print_msg(b"Dev9CardStop\n\0".as_ptr());
    loop {}
}

/// `SpdIntrEnable` (export 7): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdIntrEnable(_mask: i32) {
    print_msg(b"SpdIntrEnable\n\0".as_ptr());
    loop {}
}

/// `SpdIntrDisable` (export 8): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdIntrDisable(_mask: i32) {
    print_msg(b"SpdIntrDisable\n\0".as_ptr());
    loop {}
}

/// `SpdGetEthernetID` (export 9): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdGetEthernetID(_buf: *mut u16) -> i32 {
    print_msg(b"SpdGetEthernetID\n\0".as_ptr());
    loop {}
}

/// `SpdSetLED` (export 10): stub that hangs.
#[no_mangle]
pub extern "C" fn SpdSetLED(_ctl: i32) {
    print_msg(b"SpdSetLED\n\0".as_ptr());
    loop {}
}

/// `Dev9RegisterPowerOffHandler` (export 11): returns 0 without support.
#[no_mangle]
pub extern "C" fn Dev9RegisterPowerOffHandler(_idx: i32, _cb: *mut c_void) -> i32 {
    print_msg(b"Dev9RegisterPowerOffHandler no Support\n\0".as_ptr());
    0
}

/// `sceDev9Terminate` (export 2).
#[no_mangle]
pub extern "C" fn sceDev9Terminate() -> i32 {
    print_msg(b" sceDev9Terminate\n\0".as_ptr());
    0
}

extern "C" {
    /// `dev9` v1.1 export table (defined in asm below).
    static _exp_dev9: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_dev9))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int sceDev9Entry()` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            print_msg(b"atad: module already loaded\n\0".as_ptr());
        }
    }
    print_msg(b"sceDev9Entry\n\0".as_ptr());
    MODULE_RESIDENT_END
}

// dev9 v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_dev9\n",
    "_exp_dev9:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"dev9\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word sceDev9Terminate\n",
    ".word _retonly\n",
    ".word SpdRegisterIntrHandler\n",
    ".word SpdDmaTransfer\n",
    ".word Dev9CardStop\n",
    ".word SpdIntrEnable\n",
    ".word SpdIntrDisable\n",
    ".word SpdGetEthernetID\n",
    ".word SpdSetLED\n",
    ".word Dev9RegisterPowerOffHandler\n",
    ".word 0\n",
);