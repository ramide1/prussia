//! `Arcade_Flash_Memory` IOP module (ps2sdk `iop/arcade/acflash` port,
//! v1.1): arcade flash memory service. Probes the Intel 28F640J5 and
//! Fujitsu 29F033C chips behind the flash window at 0xB0000000 and
//! exposes erase/program/read/verify/status/info. Exports (`acflash`
//! v1.1): `_start` (0), `_retonly` (1-3), `acFlashModuleRestart` (4),
//! `acFlashModuleStart` (5), `acFlashModuleStatus` (6),
//! `acFlashModuleStop` (7), `acFlashStart` (8), `acFlashStatus` (9),
//! `acFlashStop` (10), `acFlashInfo` (11), `acFlashErase` (12),
//! `acFlashProgram` (13), `acFlashRead` (14), `acFlashVerify` (15).
//!
//! Transliteration of `acflash-entry.c`, `flash.c`, `i28f640j5.c` and
//! `mbm29f033c.c` (AFL 2.0, ps2dev). Arcade hardware does not exist in
//! this environment: evidence is build + PCSX2 load (`modres`), not
//! runtime behaviour.
//!
//! Deviations: all chip accesses are volatile; the upstream
//! `*(probes_22[index])` "is the function there" dereference is a null
//! check (the table entries are always non-null); `acFlashInfo` copies
//! `fo_bsize` directly instead of round-tripping it through a pointer
//! cast (same value on the 32-bit IOP).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{DelayThread, RegisterLibraryEntries};
use prussia_iop_rt::imports::{printf, IrxExportTable};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Flash_Memory", 1, 1);

/// `FLASH_BASE`: window base of the flash chips.
const FLASH_BASE: u32 = 0xB000_0000;

/// `flash_ptr_t`.
type FlashPtr = *mut u16;

/// `struct flash_ops`.
#[repr(C)]
pub struct FlashOps {
    fo_name: *const u8,
    fo_bsize: u32,
    fo_blocks: u32,
    fo_padding: i32,
    fo_erase: Option<extern "C" fn(addr: u32) -> i32>,
    fo_program: Option<extern "C" fn(addr: u32, buf: *const u16, size: i32) -> i32>,
    fo_reset: Option<extern "C" fn(addr: u32) -> i32>,
    fo_status: Option<extern "C" fn(addr: u32) -> i32>,
}

/// `flash_ops_t`.
type FlashOpsT = *mut FlashOps;

/// `struct flash_softc`.
#[repr(C)]
struct FlashSoftc {
    status: i32,
    size: i32,
    ops: FlashOpsT,
    padding: u32,
}

/// `flash_probe_t`.
type FlashProbe = extern "C" fn(addr: u32) -> FlashOpsT;

static mut FLASHC: FlashSoftc = FlashSoftc {
    status: 0,
    size: 0,
    ops: core::ptr::null_mut(),
    padding: 0,
};

#[inline(never)]
fn flashc() -> *mut FlashSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(FLASHC))
}

/// Read a 16-bit flash word.
#[inline]
fn rd16(addr: u32) -> u16 {
    unsafe { core::ptr::read_volatile(addr as *const u16) }
}

/// Write a 16-bit flash word.
#[inline]
fn wr16(addr: u32, value: u16) {
    unsafe { core::ptr::write_volatile(addr as *mut u16, value) }
}

// ---- flash.c -----------------------------------------------------------

static probes_22: [FlashProbe; 2] = [flash_probe_i28f640f5, flash_probe_mbm29f033c];

/// `acFlashStart` (export 8).
#[no_mangle]
pub extern "C" fn acFlashStart() -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 2 {
            return -11;
        }
        if (*fc).status != 1 {
            return -6;
        }
        wr16(0xB241_6006, 0);
        (*fc).status = 2;
        0
    }
}

/// `acFlashStop` (export 10).
#[no_mangle]
pub extern "C" fn acFlashStop() -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 1 {
            return 0;
        }
        if (*fc).status != 2 {
            return -6;
        }
        let ops = (*fc).ops;
        let bsize = (*ops).fo_bsize as i32;
        let mut blocks = (*ops).fo_blocks as i32 - 1;
        let mut addr: u32 = FLASH_BASE;
        let mut v5: u32 = FLASH_BASE;
        while blocks >= 0 {
            addr = addr.wrapping_add(bsize as u32);
            blocks -= 1;
            ((*ops).fo_reset.unwrap())(v5);
            v5 = addr;
        }
        (*fc).status = 1;
        wr16(0xB241_6004, 0);
        0
    }
}

/// `acFlashErase` (export 12).
#[no_mangle]
pub extern "C" fn acFlashErase(addr: u32) -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 1 {
            return -13;
        }
        if (*fc).status != 2 {
            return -6;
        }
        if addr >= (*fc).size as u32 {
            return -34;
        }
        ((*(*fc).ops).fo_erase.unwrap())(addr.wrapping_add(FLASH_BASE))
    }
}

/// `acFlashProgram` (export 13).
#[no_mangle]
pub extern "C" fn acFlashProgram(addr: u32, buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 1 {
            return -13;
        }
        if (*fc).status != 2 {
            return -6;
        }
        if (addr & 1) != 0 {
            return -14;
        }
        if addr >= (*fc).size as u32 {
            return -34;
        }
        ((*(*fc).ops).fo_program.unwrap())(
            addr.wrapping_add(FLASH_BASE),
            buf as *const u16,
            count,
        )
    }
}

/// `acFlashRead` (export 14).
#[no_mangle]
pub extern "C" fn acFlashRead(addr: u32, buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 0 {
            return -6;
        }
        if (addr & 1) != 0 {
            return -14;
        }
        if addr.wrapping_add(count as u32) >= (*fc).size as u32 {
            return -34;
        }
        let mut v6 = addr.wrapping_add(FLASH_BASE);
        if (*fc).status >= 2 {
            ((*(*fc).ops).fo_reset.unwrap())(v6);
        }
        let size = count;
        let mut v8 = (count as u32 >> 1) as i32;
        let mut dst = buf as *mut u16;
        while v8 > 0 {
            *dst = rd16(v6);
            v6 = v6.wrapping_add(2);
            dst = dst.add(1);
            v8 -= 1;
        }
        size - 2 * v8
    }
}

/// `acFlashVerify` (export 15).
#[no_mangle]
pub extern "C" fn acFlashVerify(addr: u32, buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 0 {
            return -6;
        }
        if (addr & 1) != 0 {
            return -14;
        }
        if addr.wrapping_add(count as u32) >= (*fc).size as u32 {
            return -34;
        }
        let mut v6 = addr.wrapping_add(FLASH_BASE);
        if (*fc).status >= 2 {
            ((*(*fc).ops).fo_reset.unwrap())(v6);
        }
        let size = count;
        let mut v8 = (count as u32 >> 1) as i32;
        let mut src = buf as *mut u16;
        while v8 > 0 {
            let status_low = rd16(v6) as i32;
            v6 = v6.wrapping_add(2);
            let v11 = *src as i32;
            src = src.add(1);
            if v11 != status_low {
                break;
            }
            v8 -= 1;
        }
        size - 2 * v8
    }
}

/// `acFlashStatus` (export 9).
#[no_mangle]
pub extern "C" fn acFlashStatus(addr: u32) -> i32 {
    unsafe {
        let fc = flashc();
        if (*fc).status == 1 {
            return 1;
        }
        if (*fc).status == 2 {
            if addr >= (*fc).size as u32 {
                return -34;
            }
            return ((*(*fc).ops).fo_status.unwrap())(addr.wrapping_add(FLASH_BASE));
        }
        -6
    }
}

/// `acFlashInfo` (export 11).
#[no_mangle]
pub extern "C" fn acFlashInfo(info: *mut AcFlashInfoData) -> i32 {
    unsafe {
        let fc = flashc();
        if info.is_null() {
            return -22;
        }
        if (*fc).status == 0 {
            return -6;
        }
        let ops = (*fc).ops;
        (*info).fi_blocks = (*ops).fo_blocks;
        (*info).fi_bsize = (*ops).fo_bsize;
        0
    }
}

/// `acFlashModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acFlashModuleStatus() -> i32 {
    unsafe { (*flashc()).status }
}

/// `acFlashModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acFlashModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        if acFlashModuleStatus() != 0 {
            return -16;
        }
        wr16(0xB241_6006, 0);
        DelayThread(100_000);
        let fc = flashc();
        let mut index = 0usize;
        let mut v5 = -6;
        while index < 2 {
            let probe = probes_22[index];
            if (probe as usize) != 0 {
                let v9 = probe(FLASH_BASE);
                if !v9.is_null() {
                    (*fc).status = 1;
                    let v4 = (*v9).fo_bsize.wrapping_mul((*v9).fo_blocks);
                    (*fc).ops = v9;
                    v5 = 0;
                    (*fc).size = v4 as i32;
                    break;
                }
            }
            index += 1;
        }
        if index >= 2 {
            printf(b"acflash: no flash\n\0".as_ptr());
            v5 = -6;
        }
        wr16(0xB241_6004, 0);
        v5
    }
}

/// `acFlashModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acFlashModuleStop() -> i32 {
    if acFlashModuleStatus() != 0 {
        acFlashStop();
    }
    0
}

/// `acFlashModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acFlashModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acFlashInfoData` (acflash.h).
#[repr(C)]
pub struct AcFlashInfoData {
    /// Number of blocks.
    pub fi_blocks: u32,
    /// Block size in bytes.
    pub fi_bsize: u32,
}

// ---- i28f640j5.c -------------------------------------------------------

static mut OPS_30: FlashOps = FlashOps {
    fo_name: b"Intel 28F640J5\0".as_ptr(),
    fo_bsize: 131072,
    fo_blocks: 64,
    fo_padding: 0,
    fo_erase: Some(flash_erase),
    fo_program: Some(flash_program),
    fo_reset: Some(flash_reset),
    fo_status: Some(flash_status),
};

#[inline(never)]
fn ops_30() -> FlashOpsT {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_30))
}

/// `flash_wait` (Intel 28F640J5).
fn flash_wait(ptr: FlashPtr, tick: i32, count: i32) -> i32 {
    unsafe {
        let mut threshold = tick - 1;
        while threshold >= 0 {
            core::ptr::write_volatile(ptr, 0x70);
            let mut sr = core::ptr::read_volatile(ptr) as i32;
            if (sr & 0x80) == 0 {
                sr = -116;
            }
            if sr >= 0 {
                return sr;
            }
            threshold -= 1;
        }
        let mut count = count;
        loop {
            DelayThread(tick as u32);
            core::ptr::write_volatile(ptr, 0x70);
            let mut sr_v3 = core::ptr::read_volatile(ptr) as i32;
            if (sr_v3 & 0x80) == 0 {
                sr_v3 = -116;
            }
            if sr_v3 >= 0 {
                return sr_v3;
            }
            count -= 1;
            if count < 0 {
                break;
            }
        }
        -116
    }
}

/// `flash_erase` (Intel 28F640J5).
extern "C" fn flash_erase(addr: u32) -> i32 {
    wr16(addr, 0x20);
    wr16(addr, 0xD0);
    let w = flash_wait(addr as FlashPtr, 400, 2);
    (((!w) as u32) >> 31) as i32 & 0x20000
}

/// `flash_program` (Intel 28F640J5).
extern "C" fn flash_program(addr: u32, buf: *const u16, size: i32) -> i32 {
    unsafe {
    let mut addr = addr;
    let mut buf = buf;
    let mut rest = size;
    loop {
        if rest <= 0 {
            return size - rest;
        }
        let mut blen = 0x20000 - (addr & 0x1FFFF) as i32;
        if rest < blen {
            blen = rest;
        }
        rest -= blen;
        while blen > 0 {
            let v8 = addr & 0xF;
            let mut xlen = 16 - v8 as i32;
            let mut count = 2;
            if blen < (16 - v8) as i32 {
                xlen = blen;
            }
            let mut threshold = 399;
            let mut v12: i32;
            loop {
                wr16(addr, 0xE8);
                v12 = rd16(addr) as i32;
                if (v12 & 0x80) != 0 {
                    break;
                }
                threshold -= 1;
                if threshold < 0 {
                    while count >= 0 {
                        DelayThread(400);
                        wr16(addr, 0xE8);
                        v12 = rd16(addr) as i32;
                        if (v12 & 0x80) != 0 {
                            break;
                        }
                        count -= 1;
                        v12 = -116;
                    }
                    break;
                }
            }
            let v14 = (xlen + 1) as u32;
            if v12 < 0 {
                break;
            }
            blen -= xlen;
            wr16(addr, (v14 >> 1) as u16);
            let mut xlen_v9 = (v14 >> 1) as i32 - 1;
            wr16(addr, *buf);
            while xlen_v9 >= 0 {
                xlen_v9 -= 1;
                wr16(addr, *buf);
                buf = buf.add(1);
                addr = addr.wrapping_add(2);
            }
            wr16(addr.wrapping_sub(2), 0xD0);
        }
        if flash_wait(addr.wrapping_sub(2) as FlashPtr, 400, 2) < 0 || blen > 0 {
            return rest + blen - size;
        }
    }
    }
}

/// `flash_reset` (Intel 28F640J5).
extern "C" fn flash_reset(addr: u32) -> i32 {
    wr16(addr, 0xFF);
    0x800000
}

/// `flash_probe_i28f640f5`.
#[no_mangle]
pub extern "C" fn flash_probe_i28f640f5(addr: u32) -> FlashOpsT {
    wr16(addr, 0xFF);
    wr16(addr, 0x90);
    let vendor = rd16(addr);
    wr16(addr, 0x90);
    let device = rd16(addr.wrapping_add(2));
    wr16(addr, 0xFF);
    if vendor != 0x89 || device != 0x15 {
        return core::ptr::null_mut();
    }
    ops_30()
}

/// `flash_status` (Intel 28F640J5).
extern "C" fn flash_status(addr: u32) -> i32 {
    wr16(addr, 0x70);
    if (rd16(addr) & 0x80) != 0 {
        return 1;
    }
    2
}

// ---- mbm29f033c.c ------------------------------------------------------

static mut OPS_22: FlashOps = FlashOps {
    fo_name: b"Fujitsu 29F033C\0".as_ptr(),
    fo_bsize: 131072,
    fo_blocks: 64,
    fo_padding: 0,
    fo_erase: Some(flash_erase_0),
    fo_program: Some(flash_program_0),
    fo_reset: Some(flash_reset_0),
    fo_status: Some(flash_status_0),
};

#[inline(never)]
fn ops_22() -> FlashOpsT {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_22))
}

/// `flash_delay` (Fujitsu 29F033C): a calibrated busy loop.
fn flash_delay(x: i32) {
    let mut v1 = x - 1;
    loop {
        let old = v1;
        v1 -= 1;
        if old < 0 {
            break;
        }
        core::hint::black_box(v1);
    }
}

/// `flash_erase_0` (Fujitsu 29F033C).
extern "C" fn flash_erase_0(addr: u32) -> i32 {
    unsafe {
    let mut count = 0i32;
    let mut pass = 0i32;
    let mut i = 1i32;
    wr16(addr, 0xAAAA);
    wr16(addr, 0x5555);
    wr16(addr, 0x8080);
    wr16(addr, 0xAAAA);
    wr16(addr, 0x5555);
    wr16(addr, 0x3030);
    while i >= 0 {
        let mut threshold = 200;
        let shift = 8 * i;
        let mut tmp_var = rd16(addr) >> (8 * i);
        loop {
            let v8 = tmp_var ^ (rd16(addr) >> (shift & 0xFF));
            tmp_var = rd16(addr) >> (shift & 0xFF);
            if ((v8 >> 6) & 1) == 0 {
                break;
            }
            if threshold <= 0 {
                DelayThread(200);
            } else {
                threshold -= 1;
            }
            count += 1;
            if ((tmp_var as u32) & 0x20) != 0 {
                break;
            }
        }
        if ((tmp_var ^ ((rd16(addr) >> (shift & 0xFF)) & 0xFF)) & 0x40) == 0 {
            pass += 1;
        }
        i -= 1;
    }
    let mut v9 = -116;
    if pass == 2 {
        v9 = count;
    }
    if v9 < 0 {
        return -116;
    }
    0x20000
    }
}

/// `flash_program_0` (Fujitsu 29F033C).
extern "C" fn flash_program_0(addr: u32, buf: *const u16, size: i32) -> i32 {
    unsafe {
    let v4 = size;
    let mut rest = size;
    let mut buf = buf;
    loop {
        if rest <= 0 {
            return v4 - rest;
        }
        let mut count = 0i32;
        let mut pass = 0i32;
        let mut i = 1i32;
        let data = *buf;
        wr16(addr, 0xAAAA);
        wr16(addr, 0x5555);
        wr16(addr, 0xA0A0);
        let v11 = data as i32;
        wr16(addr, data);
        let mut shift = 8i32;
        while i >= 0 {
            let d = ((v11 >> (shift & 0xFF)) & 0xFF) as u8;
            let mut threshold = 200;
            let v15 = (v11 >> (shift & 0xFF)) & 0xFF;
            let mut x: u8;
            loop {
                x = ((rd16(addr) as i32 >> (shift & 0xFF)) & 0xFF) as u8;
                if v15 == x as i32 {
                    break;
                }
                if threshold <= 0 {
                    DelayThread(200);
                } else {
                    threshold -= 1;
                }
                count += 1;
                if (x & 0x20) != 0 {
                    break;
                }
            }
            if d == (((rd16(addr) as i32 >> (shift & 0xFF)) & 0xFF) as u8) {
                pass += 1;
            }
            i -= 1;
            shift = 8 * i;
        }
        let mut tmp_v12 = -116;
        if pass == 2 {
            tmp_v12 = count;
        }
        if tmp_v12 < 0 {
            return rest - v4;
        }
        buf = buf.add(1);
        rest -= 2;
    }
    }
}

/// `flash_reset_0` (Fujitsu 29F033C).
extern "C" fn flash_reset_0(addr: u32) -> i32 {
    wr16(addr, 0xF0F0);
    flash_delay(100);
    0x800000
}

/// `flash_status_0` (Fujitsu 29F033C).
extern "C" fn flash_status_0(_addr: u32) -> i32 {
    let mut pass = 0;
    let mut i = 1i32;
    while i >= 0 {
        pass += 1;
        i -= 1;
    }
    if pass == 2 {
        return 1;
    }
    2
}

/// `flash_probe_mbm29f033c`.
#[no_mangle]
pub extern "C" fn flash_probe_mbm29f033c(addr: u32) -> FlashOpsT {
    unsafe {
    flash_reset_0(addr);
    wr16(addr, 0xAAAA);
    wr16(addr, 0x5555);
    wr16(addr, 0x9090);
    DelayThread(500);
    let vendor = rd16(addr) as i32;
    let device = rd16(addr.wrapping_add(2)) as i32;
    flash_reset_0(addr);
    if vendor != 0x404 || device != 0xD4D4 {
        return core::ptr::null_mut();
    }
    ops_22()
    }
}

// ---- entry ------------------------------------------------------------

extern "C" {
    /// `acflash` v1.1 export table (defined in asm below).
    static _exp_acflash: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acflash))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acFlashEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acFlashModuleStart(argc, argv);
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

// acflash v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acflash\n",
    "_exp_acflash:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acflash\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acFlashModuleRestart\n",
    ".word acFlashModuleStart\n",
    ".word acFlashModuleStatus\n",
    ".word acFlashModuleStop\n",
    ".word acFlashStart\n",
    ".word acFlashStatus\n",
    ".word acFlashStop\n",
    ".word acFlashInfo\n",
    ".word acFlashErase\n",
    ".word acFlashProgram\n",
    ".word acFlashRead\n",
    ".word acFlashVerify\n",
    ".word 0\n",
);
