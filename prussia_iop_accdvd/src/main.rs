//! `CD/DVD_Compatible` IOP module (ps2sdk `iop/arcade/accdvd` port,
//! v1.1): the arcade CD/DVD driver stack. Bundles the ATA/ATAPI command
//! layer (`acd`), the control core (`cdc`), the ISO9660 filesystem
//! (`cdfs`), the `cdrom` ioman device (`cddrv`) and the public `sceCd*`
//! API (`cdi`). Exports (`accdvd` v1.1): 71 entries, including the SCE
//! CDVD API, the `cdc_*` interface used by accdvde, and the module
//! start/stop/status/restart functions.
//!
//! Transliteration of `accdvdi-entry.c`, `acd.c`, `cdc.c`, `cddrv.c`,
//! `cdfs.c` and `cdi.c` (AFL 2.0, ps2dev). Arcade hardware does not
//! exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: `strtol`/libc string helpers are local; the
//! `Cdvd_modules` function-pointer table is a `match` dispatch with the
//! same order; `cdc_module_stop`'s upstream endless `for (i = 2;; --i)`
//! stop loop ends at index 0 (documented in `cdc`).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

/// `Kprintf` with a literal format.
///
/// The format pointer is materialized inside a fresh non-inlined
/// function per call site so a reused literal keeps one HI16/LO16 pair
/// per site (srxfixup IRX1).
macro_rules! kprintf {
    ($fmt:literal) => {{
        #[inline(never)]
        fn f() -> *const u8 {
            core::hint::black_box($fmt.as_ptr())
        }
        unsafe { prussia_iop_kernel::imports::Kprintf(f()) }
    }};
    ($fmt:literal, $($arg:expr),+ $(,)?) => {{
        #[inline(never)]
        fn f() -> *const u8 {
            core::hint::black_box($fmt.as_ptr())
        }
        unsafe { prussia_iop_kernel::imports::Kprintf(f(), $($arg),+) }
    }};
}

pub mod acd;
pub mod cdc;
pub mod cddrv;
pub mod cdfs;
pub mod cdi;
pub mod types;

use prussia_iop_kernel::imports::{DelayThread, RegisterLibraryEntries};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("CD/DVD_Compatible", 1, 1);

/// `acCdvdModuleRestart`.
#[no_mangle]
pub extern "C" fn acCdvdModuleRestart(argc: i32, argv: *mut *mut u8) -> i32 {
    let mut index = 0;
    while index < 4 {
        let ret = module_restart(index, argc, argv);
        if ret < 0 {
            err_restart(index, ret);
            return ret;
        }
        index += 1;
    }
    0
}

/// `acCdvdModuleStart`.
#[no_mangle]
pub extern "C" fn acCdvdModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    let mut index = 0;
    while index < 4 {
        let ret = module_start(index, argc, argv);
        if ret < 0 {
            err_start(index, ret);
            return ret;
        }
        index += 1;
    }
    0
}

/// `acCdvdModuleStatus`.
#[no_mangle]
pub extern "C" fn acCdvdModuleStatus() -> i32 {
    let mut status = 0;
    let mut index = 0;
    while index < 4 {
        let ret = module_status(index);
        if ret < 0 {
            err_status(index, ret);
            return ret;
        }
        if status < ret {
            status = ret;
        }
        index += 1;
    }
    status
}

/// `acCdvdModuleStop`.
#[no_mangle]
pub extern "C" fn acCdvdModuleStop() -> i32 {
    let mut index = 3;
    while index >= 0 {
        let ret = module_stop(index);
        if ret < 0 {
            err_stop(index, ret);
            return ret;
        }
        index -= 1;
    }
    0
}

/// Error prints, kept out of line so each format string has a single
/// HI16/LO16 pair (srxfixup IRX1).
#[inline(never)]
fn err_restart(index: i32, ret: i32) {
    unsafe {
        prussia_iop_rt::imports::printf(b"accdvd:init_restart:%d: error %d\n\0".as_ptr(), index, ret);
    }
}

#[inline(never)]
fn err_start(index: i32, ret: i32) {
    unsafe {
        prussia_iop_rt::imports::printf(b"accdvd:init_start:%d: error %d\n\0".as_ptr(), index, ret);
    }
}

#[inline(never)]
fn err_status(index: i32, ret: i32) {
    unsafe {
        prussia_iop_rt::imports::printf(b"accdvd:init_status:%d: error %d\n\0".as_ptr(), index, ret);
    }
}

#[inline(never)]
fn err_stop(index: i32, ret: i32) {
    unsafe {
        prussia_iop_rt::imports::printf(b"accdvd:init_stop:%d: error %d\n\0".as_ptr(), index, ret);
    }
}

/// `Cdvd_modules[index].cm_restart` (upstream order: acd, cdfs, cddrv,
/// cdc).
fn module_restart(index: i32, argc: i32, argv: *mut *mut u8) -> i32 {
    match index {
        0 => acd::acd_module_restart(argc, argv),
        1 => cdfs::cdfs_module_restart(argc, argv),
        2 => cddrv::cddrv_module_restart(argc, argv),
        _ => cdc::cdc_module_restart(argc, argv),
    }
}

/// `Cdvd_modules[index].cm_start`.
fn module_start(index: i32, argc: i32, argv: *mut *mut u8) -> i32 {
    match index {
        0 => acd::acd_module_start(argc, argv),
        1 => cdfs::cdfs_module_start(argc, argv),
        2 => cddrv::cddrv_module_start(argc, argv),
        _ => cdc::cdc_module_start(argc, argv),
    }
}

/// `Cdvd_modules[index].cm_status`.
fn module_status(index: i32) -> i32 {
    match index {
        0 => acd::acd_module_status(),
        1 => cdfs::cdfs_module_status(),
        2 => cddrv::cddrv_module_status(),
        _ => cdc::cdc_module_status(),
    }
}

/// `Cdvd_modules[index].cm_stop`.
fn module_stop(index: i32) -> i32 {
    match index {
        0 => acd::acd_module_stop(),
        1 => cdfs::cdfs_module_stop(),
        2 => cddrv::cddrv_module_stop(),
        _ => cdc::cdc_module_stop(),
    }
}

extern "C" {
    /// `accdvd` v1.1 export table (defined in asm below).
    static _exp_accdvd: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_accdvd))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acCdvdEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acCdvdModuleStart(argc, argv);
    unsafe {
        DelayThread(1000);
    }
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

// accdvd v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_accdvd\n",
    "_exp_accdvd:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"accdvd\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acCdvdModuleRestart\n",
    ".word acCdvdModuleStart\n",
    ".word acCdvdModuleStatus\n",
    ".word acCdvdModuleStop\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceCdSearchFile\n",
    ".word sceCdRead\n",
    ".word _retonly\n",
    ".word sceCdCallback\n",
    ".word sceCdTrayReq\n",
    ".word sceCdGetReadPos\n",
    ".word sceCdSync\n",
    ".word sceCdInit\n",
    ".word _retonly\n",
    ".word sceCdDiskReady\n",
    ".word sceCdGetError\n",
    ".word sceCdGetDiskType\n",
    ".word sceCdStatus\n",
    ".word _retonly\n",
    ".word sceCdGetToc\n",
    ".word sceCdSeek\n",
    ".word sceCdStandby\n",
    ".word sceCdStop\n",
    ".word sceCdPause\n",
    ".word sceCdStInit\n",
    ".word sceCdStStart\n",
    ".word sceCdStSeek\n",
    ".word sceCdStStop\n",
    ".word sceCdStRead\n",
    ".word sceCdStStat\n",
    ".word sceCdStPause\n",
    ".word sceCdStResume\n",
    ".word sceCdMmode\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word cdc_module_restart\n",
    ".word cdc_module_start\n",
    ".word cdc_module_status\n",
    ".word cdc_module_stop\n",
    ".word cdc_geterrno\n",
    ".word cdc_getfno\n",
    ".word cdc_seterrno\n",
    ".word cdc_xfer\n",
    ".word cdc_error\n",
    ".word cdc_lookup\n",
    ".word cdc_medium\n",
    ".word cdc_readtoc\n",
    ".word cdc_ready\n",
    ".word cdc_sync\n",
    ".word cdc_pause\n",
    ".word cdc_standby\n",
    ".word cdc_stat\n",
    ".word cdc_stop\n",
    ".word cdc_tray\n",
    ".word cdc_seek\n",
    ".word cdc_read\n",
    ".word cdc_getpos\n",
    ".word cdc_inits\n",
    ".word cdc_seeks\n",
    ".word cdc_reads\n",
    ".word cdc_starts\n",
    ".word cdc_stats\n",
    ".word cdc_stops\n",
    ".word cdc_pauses\n",
    ".word cdc_resumes\n",
    ".word 0\n",
);
