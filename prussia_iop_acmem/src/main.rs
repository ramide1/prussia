//! `Arcade_Memory_Access` IOP module (ps2sdk `iop/arcade/acmem` port,
//! v1.1): arcade memory access. Thin SIF helpers: queue a DMA send
//! (`acMemSend`), wait for its completion id (`acMemWait`), receive
//! data from the EE (`acMemReceive`), plus the module lifecycle.
//! Exports (`acmem` v1.1): `_start` (0), `acMemModuleRestart` (4),
//! `acMemModuleStart` (5), `acMemModuleStatus` (6), `acMemModuleStop`
//! (7), `acMemSetup` (8), `acMemSend` (9), `acMemReceive` (10),
//! `acMemWait` (11).
//!
//! Transliteration of `memi.c` and `acmem-entry.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load, not runtime behaviour.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CpuResumeIntr, CpuSuspendIntr, DelayThread, RegisterLibraryEntries};
use prussia_iop_rt::imports::{
    sceSifDmaStat, sceSifGetOtherData, sceSifSetDma, IrxExportTable, SifDmaTransfer,
    SifRpcReceiveData,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Memory_Access", 1, 1);

/// `acMemData`.
#[repr(C)]
pub struct AcMemData {
    /// Transfer buffer.
    pub m_buf: *mut c_void,
    /// Buffer size.
    pub m_size: u32,
    /// Last queued DMA id.
    pub m_id: u32,
    /// Attributes.
    pub m_attr: u32,
}

/// `acMemT`.
pub type AcMemT = *mut AcMemData;
/// `acMemEEaddr`.
pub type AcMemEeAddr = u32;

/// `acMemSetup` (export 8).
#[no_mangle]
pub extern "C" fn acMemSetup(mem: AcMemT, buf: *mut c_void, size: i32) -> AcMemT {
    unsafe {
        if !mem.is_null() {
            (*mem).m_buf = buf;
            (*mem).m_size = size as u32;
            (*mem).m_id = 0;
            (*mem).m_attr = 0;
        }
    }
    mem
}

/// `acMemSend` (export 9).
#[no_mangle]
pub extern "C" fn acMemSend(mem: AcMemT, addr: AcMemEeAddr, size: i32, retry: i32) -> i32 {
    unsafe {
        if mem.is_null() {
            return -22;
        }
        if (*mem).m_buf.is_null() {
            return -14;
        }
        let mut m_size = size;
        if (*mem).m_size < size as u32 {
            m_size = (*mem).m_size as i32;
        }
        if m_size > 0 {
            let dma_data = SifDmaTransfer {
                src: (*mem).m_buf as *mut u8,
                dest: addr as *mut u8,
                size: m_size,
                attr: 0,
            };
            let mut retry = retry;
            loop {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                let id = sceSifSetDma(&dma_data, 1);
                CpuResumeIntr(state);
                if id != 0 {
                    (*mem).m_id = id as u32;
                    return m_size;
                }
                DelayThread(100);
                retry -= 1;
                if retry < 0 {
                    return -116;
                }
            }
        }
        0
    }
}

/// `acMemWait` (export 11).
#[no_mangle]
pub extern "C" fn acMemWait(mem: AcMemT, threshold: i32, retry: i32) -> i32 {
    unsafe {
        if mem.is_null() {
            return -22;
        }
        let id = (*mem).m_id;
        let v7 = retry + 1;
        if id == 0 {
            return 0;
        }
        let mut count = 0;
        if v7 <= 0 {
            return -116;
        }
        let v9 = v7;
        let mut threshold = threshold;
        while sceSifDmaStat(id as i32) >= 0 {
            if threshold <= 0 {
                DelayThread(100);
            } else {
                threshold -= 1;
            }
            count += 1;
            if count >= v9 {
                return -116;
            }
        }
        (*mem).m_id = 0;
        count
    }
}

/// `acMemReceive` (export 10).
#[no_mangle]
pub extern "C" fn acMemReceive(mem: AcMemT, addr: AcMemEeAddr, size: i32) -> i32 {
    unsafe {
        if mem.is_null() {
            return -22;
        }
        let m_buf = (*mem).m_buf;
        if m_buf.is_null() {
            return -14;
        }
        let mut size = size;
        if (*mem).m_size < size as u32 {
            size = (*mem).m_size as i32;
        }
        if size > 0 {
            (*mem).m_id = 0;
            let mut recv_data: SifRpcReceiveData = core::mem::zeroed();
            if sceSifGetOtherData(
                &mut recv_data,
                addr as *mut c_void,
                m_buf,
                size,
                0,
            ) < 0
            {
                return -5;
            }
            return size;
        }
        0
    }
}

/// `acMemModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acMemModuleStatus() -> i32 {
    0
}

/// `acMemModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acMemModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    0
}

/// `acMemModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acMemModuleStop() -> i32 {
    0
}

/// `acMemModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acMemModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

extern "C" {
    /// `acmem` v1.1 export table (defined in asm below).
    static _exp_acmem: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acmem))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acMemEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acMemModuleStart(argc, argv);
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

// acmem v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acmem\n",
    "_exp_acmem:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acmem\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acMemModuleRestart\n",
    ".word acMemModuleStart\n",
    ".word acMemModuleStatus\n",
    ".word acMemModuleStop\n",
    ".word acMemSetup\n",
    ".word acMemSend\n",
    ".word acMemReceive\n",
    ".word acMemWait\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);