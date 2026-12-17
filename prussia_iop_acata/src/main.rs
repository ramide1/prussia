//! `ATA/ATAPI_driver` IOP module (ps2sdk `iop/arcade/acata` port, v1.1):
//! arcade ATA/ATAPI driver over the accore DMA queue, actimer timeout
//! service and the ATA register window at 0xB6000000. Exports (`acata`
//! v1.1): `_start` (0), `_retonly` (1-3), `acAtaModuleRestart` (4),
//! `acAtaModuleStart` (5), `acAtaModuleStatus` (6), `acAtaModuleStop`
//! (7), `acAtaSetup` (8), `acAtaRequest` (9), `acAtaRequestI` (10),
//! `acAtaReply` (11), `acAtaStatus` (12), `acAtapiSetup` (13),
//! `acAtapiRequest` (14), `acAtapiRequestI` (15), `acAtapiStatus` (16),
//! `ata_probe` (17).
//!
//! Transliteration of `acata-entry.c`, `ata.c`, `atacmd.c` and
//! `atapicmd.c` (AFL 2.0, ps2dev). Arcade hardware does not exist in
//! this environment: evidence is build + PCSX2 load (`modres`), not
//! runtime behaviour.
//!
//! Deviations: MMIO goes through `read_volatile`/`write_volatile`;
//! `strtol` is the local base-0 helper shared with the other arcade
//! ports. Register values, timeouts, return codes and the upstream
//! busy-wait loops are preserved.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

pub mod ata;
pub mod atacmd;
pub mod atapicmd;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("ATA/ATAPI_driver", 1, 1);

// ---- acata.h / accore.h shared types ------------------------------------

/// `struct ac_queue` (`acQueueHeadData`/`acQueueChainData`).
#[repr(C)]
pub struct AcQueue {
    pub q_prev: *mut AcQueue,
    pub q_next: *mut AcQueue,
}

/// `acDmaT`.
pub type AcDmaT = *mut AcDma;

/// `acDmaOp`.
pub type AcDmaOp =
    extern "C" fn(dma: *mut AcDma, ioptr: *mut c_void, buf: *mut c_void, count: i32) -> i32;

/// `struct ac_dma_ops` (`acDmaOpsData`).
#[repr(C)]
pub struct AcDmaOps {
    pub do_xfer: Option<extern "C" fn(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32>,
    pub do_done: Option<extern "C" fn(dma: *mut AcDma)>,
    pub do_error: Option<extern "C" fn(dma: *mut AcDma, intr: i32, state: i32, result: i32)>,
}

/// `struct ac_dma` (`acDmaData`).
#[repr(C)]
pub struct AcDma {
    pub d_chain: AcQueue,
    pub d_ops: *mut AcDmaOps,
    pub d_slice: u16,
    pub d_attr: u8,
    pub d_state: u8,
}

/// `struct ac_ata_h`: common ATA/ATAPI request header.
#[repr(C)]
pub struct AcAtaH {
    pub a_chain: AcQueue,
    pub a_ops: *mut AcAtaOps,
    pub a_arg: *mut c_void,
    pub a_buf: *mut c_void,
    pub a_size: u32,
    pub a_tmout: u32,
    pub a_state: u16,
    pub a_flag: u16,
}

/// `struct ac_ata_ops`.
#[repr(C)]
pub struct AcAtaOps {
    pub ao_command: Option<extern "C" fn(atah: *mut AcAtaH, cmdpri: i32, pri: i32) -> i32>,
    pub ao_done: Option<extern "C" fn(atah: *mut AcAtaH, result: i32)>,
    pub ao_error: Option<extern "C" fn(atah: *mut AcAtaH, ret: i32) -> i32>,
}

/// `acAtaCommandData`.
pub type AcAtaCommandData = u16;

/// `acAtaDone`.
pub type AcAtaDone = extern "C" fn(ata: *mut AcAtaData, arg: *mut c_void, ret: i32);

/// `struct ac_ata` (`acAtaData`).
#[repr(C)]
pub struct AcAtaData {
    pub ac_h: AcAtaH,
    pub ac_done: Option<AcAtaDone>,
    pub ac_command: [AcAtaCommandData; 6],
}

/// `acAtaT`.
pub type AcAtaT = *mut AcAtaData;

/// `acAtapiDone`.
pub type AcAtapiDone = extern "C" fn(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32);

/// `union ac_atapi_pkt` (`acAtapiPacketData`).
#[repr(C)]
#[derive(Clone, Copy)]
pub union AcAtapiPacketData {
    pub u_b: [u8; 12],
    pub u_h: [u16; 6],
    pub u_w: [u32; 3],
}

/// `struct ac_atapi` (`acAtapiData`).
#[repr(C)]
pub struct AcAtapiData {
    pub ap_h: AcAtaH,
    pub ap_done: Option<AcAtapiDone>,
    pub ap_packet: AcAtapiPacketData,
}

/// `acAtapiT`.
pub type AcAtapiT = *mut AcAtapiData;

/// `struct ac_timer` (`acTimerData`, actimer.h).
#[repr(C)]
pub struct AcTimerData {
    pub t_chain: AcQueue,
    pub t_deadline: u64,
    pub t_done: Option<extern "C" fn(timer: *mut AcTimerData, t_arg: *mut c_void)>,
    pub t_arg: *mut c_void,
}

/// `acAtaReg`.
pub type AcAtaReg = *mut u16;

/// `TH_SELF`.
pub const TH_SELF: i32 = 0;

// ---- ATA hardware window (atahw.h) --------------------------------------

/// ATA register window base.
pub const ATA_BASE: u32 = 0xB600_0000;
/// `ATA_STAT_ERR`.
pub const ATA_STAT_ERR: u16 = 0x01;
/// `ATA_STAT_DRQ`.
pub const ATA_STAT_DRQ: u16 = 0x08;
/// `ATA_STAT_READY`.
pub const ATA_STAT_READY: u16 = 0x40;
/// `ATA_STAT_BUSY`.
pub const ATA_STAT_BUSY: u16 = 0x80;
/// `ATA_C_IDENTIFY_DEVICE`.
pub const ATA_C_IDENTIFY_DEVICE: u16 = 0xEC;
/// `ATA_C_SET_FEATURES`.
pub const ATA_C_SET_FEATURES: u16 = 0xEF;
/// `ATA_C_READ_DMA_WITHOUT_RETRIES`.
pub const ATA_C_READ_DMA_WITHOUT_RETRIES: u16 = 0xC9;
/// `ATA_C_WRITE_DMA`.
pub const ATA_C_WRITE_DMA: u16 = 0xCA;

/// Read one ATA register (`index` is the `<< 16` slot of the window).
#[inline]
pub fn ata_reg_read(index: u32) -> u16 {
    unsafe { core::ptr::read_volatile((ATA_BASE + index) as *const u16) }
}

/// Write one ATA register.
#[inline]
pub fn ata_reg_write(index: u32, value: u16) {
    unsafe { core::ptr::write_volatile((ATA_BASE + index) as *mut u16, value) }
}

/// Minimal base-0 `strtol`: optional whitespace/sign, `0x` hex, leading
/// `0` octal, else decimal. Returns the value and the first unconsumed
/// byte through `end`.
pub fn strtol(mut s: *const u8, end: *mut *mut u8) -> i32 {
    unsafe {
        while *s == b' ' || (*s >= 9 && *s <= 13) {
            s = s.add(1);
        }
        let mut neg = false;
        if *s == b'-' || *s == b'+' {
            neg = *s == b'-';
            s = s.add(1);
        }
        let mut base = 10u32;
        if *s == b'0' {
            s = s.add(1);
            if *s == b'x' || *s == b'X' {
                base = 16;
                s = s.add(1);
            } else {
                base = 8;
            }
        }
        let mut value: u32 = 0;
        loop {
            let c = *s;
            let digit = match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a' + 10) as u32,
                b'A'..=b'F' => (c - b'A' + 10) as u32,
                _ => break,
            };
            if digit >= base {
                break;
            }
            value = value.wrapping_mul(base).wrapping_add(digit);
            s = s.add(1);
        }
        if !end.is_null() {
            *end = s as *mut u8;
        }
        if neg {
            (value as i32).wrapping_neg()
        } else {
            value as i32
        }
    }
}

// ---- export table and entry point --------------------------------------

extern "C" {
    /// `acata` v1.1 export table (defined in asm below).
    static _exp_acata: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acata))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acAtaEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = ata::acAtaModuleStart(argc, argv);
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

// acata v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acata\n",
    "_exp_acata:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acata\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acAtaModuleRestart\n",
    ".word acAtaModuleStart\n",
    ".word acAtaModuleStatus\n",
    ".word acAtaModuleStop\n",
    ".word acAtaSetup\n",
    ".word acAtaRequest\n",
    ".word acAtaRequestI\n",
    ".word acAtaReply\n",
    ".word acAtaStatus\n",
    ".word acAtapiSetup\n",
    ".word acAtapiRequest\n",
    ".word acAtapiRequestI\n",
    ".word acAtapiStatus\n",
    ".word ata_probe\n",
    ".word 0\n",
);
