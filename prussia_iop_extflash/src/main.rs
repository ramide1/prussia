//! `flash` IOP module (ps2sdk `iop/dev9/extflash` port,
//! Academic Free License 2.0 upstream): expansion-bay NAND
//! flash driver (`fls` library v1.1) talking to the SmartMedia
//! command set through the DEV9/SPD registers (SPD base
//! `0xB0000000` on IOP; Dev9C revision at `0xBF80146E`).
//! Entry probes for a CXD9611 + flash-capable SPD revision
//! and only then registers the library exports
//! (`flash_detect` 4, `flash_device_reset` 5, `flash_get_info`
//! 6, `flash_page_erase` 7, `flash_page_read` 8,
//! `flash_page_write` 9); on an absent device it refuses
//! residency. IRX identity is upstream's (`flash`, 0.0) and
//! the export table reproduces upstream's layout verbatim
//! (ordinal 0 is `_retonly`, `_start` sits at ordinal 14).
//!
//! Upstream quirks preserved: the ready-wait timeout alarm is
//! armed with the never-initialized static zero sysclock (so
//! the timeout flag fires immediately and readiness races it
//! exactly as upstream); readiness/status error messages keep
//! upstream's copy-paste ("Device erase" inside the page
//! erase path is actually "Page erase" there — see sources);
//! `flash_page_read` returns `-3` mid-transfer on timeout
//! without clearing the SPD control register.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! extflash.irx target/iop/release/prussia_iop_extflash`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CancelAlarm, Kprintf, RegisterLibraryEntries, SetAlarm, SysClock};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("flash", 0, 0);

/// `flash_info_t` (fls.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FlashInfo {
    /// Device ID byte.
    pub id: u32,
    /// Capacity in Mbit.
    pub mbits: u32,
    /// Bytes per page.
    pub page_bytes: u32,
    /// Pages per block.
    pub block_pages: u32,
    /// Total blocks.
    pub blocks: u32,
}

/// Supported devices (upstream table).
const DEVICES: [FlashInfo; 5] = [
    FlashInfo { id: 0xE6, mbits: 64, page_bytes: 528, block_pages: 16, blocks: 1024 },
    FlashInfo { id: 0x73, mbits: 128, page_bytes: 528, block_pages: 32, blocks: 1024 },
    FlashInfo { id: 0x75, mbits: 256, page_bytes: 528, block_pages: 32, blocks: 2048 },
    FlashInfo { id: 0x76, mbits: 512, page_bytes: 528, block_pages: 32, blocks: 4096 },
    FlashInfo { id: 0x79, mbits: 1024, page_bytes: 528, block_pages: 32, blocks: 8192 },
];

/// SPD register base on IOP (`SPD_REGBASE`).
const SPD_BASE: u32 = 0xB000_0000;
/// DEV9C revision register (`DEV9_REGBASE` + `DEV9_R_REV` slot).
const DEV9_REV_REG: u32 = 0xBF80_146E;
/// `DEV9_DEV9C_9611` required revision nibble.
const DEV9C_9611: u16 = 0x30;
/// `SPD_R_REV_3` offset.
const SPD_REV3: u32 = 0x04;
/// `SPD_CAPS_FLASH` cap bit.
const SPD_CAPS_FLASH: u16 = 1 << 5;

// SmartMedia commands (upstream).
const SM_CMD_READ1: u16 = 0x00;
const SM_CMD_READ3: u16 = 0x50;
const SM_CMD_RESET: u16 = 0xFF;
const SM_CMD_WRITEDATA: u16 = 0x80;
const SM_CMD_PROGRAMPAGE: u16 = 0x10;
const SM_CMD_ERASEBLOCK: u16 = 0x60;
const SM_CMD_ERASECONFIRM: u16 = 0xD0;
const SM_CMD_GETSTATUS: u16 = 0x70;
const SM_CMD_READID: u16 = 0x90;

/// Alarm timeout word (upstream static, never initialized).
static mut TIMEOUT: SysClock = SysClock { lo: 0, hi: 0 };

#[inline(never)]
fn devices_ptr() -> *const FlashInfo {
    core::hint::black_box(DEVICES.as_ptr())
}

#[inline(never)]
fn timeout_ptr() -> *const SysClock {
    core::hint::black_box(core::ptr::addr_of!(TIMEOUT))
}

#[inline(never)]
fn spd16(offset: u32) -> u16 {
    unsafe { ((SPD_BASE + offset) as *const u16).read_volatile() }
}
#[inline(never)]
fn spd32(offset: u32) -> u32 {
    unsafe { ((SPD_BASE + offset) as *const u32).read_volatile() }
}
#[inline(never)]
fn set_spd16(offset: u32, value: u16) {
    unsafe { ((SPD_BASE + offset) as *mut u16).write_volatile(value) };
}

/// Alarm callback (upstream `timeout_cb`): flag the timeout.
extern "C" fn timeout_cb(arg: *mut c_void) -> u32 {
    unsafe {
        *(arg as *mut u32) = 1;
    }
    0
}

/// Upstream ready poll: spin until the status bit sets or the
/// timeout flag fires (re-checking the bit on timeout exactly
/// as upstream). Returns 0 when ready, -3 on timeout.
#[inline(never)]
fn wait_ready(has_timedout: *const u32, timeout_msg: *const u8) -> i32 {
    loop {
        if spd16(0x480C) & 0x01 != 0 {
            return 0;
        }
        unsafe {
            if *has_timedout != 0 {
                if spd16(0x480C) & 0x01 != 0 {
                    return 0;
                }
                Kprintf(timeout_msg);
                return -3;
            }
        }
    }
}

/// Upstream status finish: GETSTATUS error check, then clear
/// the control register. Returns 0 or -6.
#[inline(never)]
fn finish_op(status_msg: *const u8) -> i32 {
    set_spd16(0x4804, SM_CMD_GETSTATUS);
    if spd16(0x4814) & 0x01 != 0 {
        unsafe {
            Kprintf(status_msg);
        }
        return -6;
    }
    set_spd16(0x480C, 0);
    0
}

/// `flash_detect` (fls ordinal 4).
#[no_mangle]
pub extern "C" fn flash_detect() -> i32 {
    unsafe {
        let rev_dev9 = (DEV9_REV_REG as *const u16).read_volatile();
        if rev_dev9 & 0xF0 != DEV9C_9611 {
            Kprintf(b"flash: CXD9611 required for flash interface.\n\0".as_ptr());
            return -1;
        }
        let rev = spd16(SPD_REV3);
        if rev & SPD_CAPS_FLASH != 0 {
            Kprintf(b"flash: Detected flash (rev3 0x%02x).\n\0".as_ptr(), rev as i32);
            return 0;
        }
        Kprintf(b"flash: No flash detected (rev3 0x%02x).\n\0".as_ptr(), rev as i32);
    }
    -1
}

/// `flash_device_reset` (fls ordinal 5).
#[no_mangle]
pub extern "C" fn flash_device_reset() -> i32 {
    set_spd16(0x480C, 0x100);
    set_spd16(0x4804, SM_CMD_RESET);
    let _ = spd16(0x480C);
    let _ = spd16(0x480C);
    let mut has_timedout: u32 = 0;
    unsafe {
        SetAlarm(
            timeout_ptr(),
            timeout_cb,
            &mut has_timedout as *mut u32 as *mut c_void,
        );
    }
    let r = wait_ready(
        &has_timedout as *const u32,
        b"flash: Device erase: timed out.\n\0".as_ptr(),
    );
    if r != 0 {
        return r;
    }
    unsafe {
        CancelAlarm(timeout_cb, &mut has_timedout as *mut u32 as *mut c_void);
    }
    finish_op(b"flash: Device erase: status error.\n\0".as_ptr())
}

/// `flash_get_info` (fls ordinal 6).
#[no_mangle]
pub extern "C" fn flash_get_info(info: *mut FlashInfo) -> i32 {
    set_spd16(0x480C, 0x100);
    set_spd16(0x4804, SM_CMD_READID);
    set_spd16(0x4808, 0);
    let _ = spd16(0x480C);
    let _ = spd16(0x4814);
    let id = spd16(0x4814) as u32;
    set_spd16(0x480C, 0);
    unsafe {
        core::ptr::write_bytes(info, 0, 1);
    }
    let mut i = 0usize;
    while i < DEVICES.len() {
        let dev = unsafe { *devices_ptr().add(i) };
        if id == dev.id {
            unsafe {
                *info = dev;
            }
            unsafe {
                Kprintf(
                    b"flash: Device: ID 0x%02x, %ld Mbit, %ld bytes/page, %ld pages/block, %ld blocks total.\n\0"
                        .as_ptr(),
                    id as i32,
                    dev.mbits as i32,
                    dev.page_bytes as i32,
                    dev.block_pages as i32,
                    dev.blocks as i32,
                );
            }
            return 0;
        }
        i += 1;
    }
    -5
}

/// `flash_set_page` (upstream): page offset register sequence
/// per device ID.
#[inline(never)]
fn flash_set_page(id: u32, pageofs: u32) {
    match id {
        0xE6 => {
            set_spd16(0x4808, (((pageofs >> 9) & 0xFF) | 0x100) as u16);
            set_spd16(0x4808, ((pageofs >> 17) & 0x3F) as u16);
        }
        0x73 => {
            set_spd16(0x4808, (((pageofs >> 9) & 0xFF) | 0x100) as u16);
            set_spd16(0x4808, ((pageofs >> 17) & 0x7F) as u16);
        }
        0x75 => {
            set_spd16(0x4808, (((pageofs >> 9) & 0xFF) | 0x100) as u16);
            set_spd16(0x4808, ((pageofs >> 17) & 0xFF) as u16);
        }
        0x76 => {
            set_spd16(0x4808, (((pageofs >> 17) & 0xFF) | 0x100) as u16);
            set_spd16(0x4808, ((pageofs >> 25) & 0x01) as u16);
        }
        0x79 => {
            set_spd16(0x4808, (((pageofs >> 17) & 0xFF) | 0x100) as u16);
            set_spd16(0x4808, ((pageofs >> 25) & 0x02) as u16);
        }
        _ => {}
    }
}

/// `flash_page_erase` (fls ordinal 7).
#[no_mangle]
pub extern "C" fn flash_page_erase(info: *const FlashInfo, page: u32) -> i32 {
    let pageofs = page.wrapping_mul(512);
    set_spd16(0x480C, 0x180);
    set_spd16(0x4804, SM_CMD_ERASEBLOCK);
    unsafe {
        flash_set_page((*info).id, pageofs);
    }
    set_spd16(0x4804, SM_CMD_ERASECONFIRM);
    let _ = spd16(0x480C);
    let _ = spd16(0x480C);
    let mut has_timedout: u32 = 0;
    unsafe {
        SetAlarm(
            timeout_ptr(),
            timeout_cb,
            &mut has_timedout as *mut u32 as *mut c_void,
        );
    }
    let r = wait_ready(
        &has_timedout as *const u32,
        b"flash: Page erase: timed out.\n\0".as_ptr(),
    );
    if r != 0 {
        return r;
    }
    unsafe {
        CancelAlarm(timeout_cb, &mut has_timedout as *mut u32 as *mut c_void);
    }
    finish_op(b"flash: Page erase: status error.\n\0".as_ptr())
}

/// `flash_page_read` (fls ordinal 8).
#[no_mangle]
pub extern "C" fn flash_page_read(
    info: *const FlashInfo,
    page: u32,
    count: u32,
    buf: *mut c_void,
) -> i32 {
    unsafe {
        let page_bytes = (*info).page_bytes;
        let pageofs = page.wrapping_mul(512);
        let mut func: u16 = 0x100;
        if page_bytes == 512 {
            func = 0x1100;
        }
        set_spd16(0x480C, func);
        let mut byteofs: u32;
        if page_bytes == 16 {
            set_spd16(0x4804, SM_CMD_READ3);
            byteofs = pageofs & 0x0F;
        } else {
            set_spd16(0x4804, SM_CMD_READ1);
            byteofs = pageofs & 0x1FF;
        }
        set_spd16(0x4808, ((byteofs & 0xFF) | 0x100) as u16);
        flash_set_page((*info).id, pageofs);

        let mut buf_w = buf as *mut u32;
        let mut buf_h = buf as *mut u16;
        let mut i: u32 = 0;
        while i < count {
            let _ = spd16(0x480C);
            let _ = spd16(0x480C);
            let mut has_timedout: u32 = 0;
            SetAlarm(
                timeout_ptr(),
                timeout_cb,
                &mut has_timedout as *mut u32 as *mut c_void,
            );
            let r = wait_ready(
                &has_timedout as *const u32,
                b"flash: Page read: timed out.\n\0".as_ptr(),
            );
            if r != 0 {
                return r;
            }
            CancelAlarm(timeout_cb, &mut has_timedout as *mut u32 as *mut c_void);
            set_spd16(0x480C, func | 0x800);
            if byteofs == 0 {
                let mut j: u32 = 0;
                while j < page_bytes / 4 {
                    *buf_w = spd32(0x4800);
                    buf_w = buf_w.add(1);
                    j += 1;
                }
            } else {
                let mut j = (byteofs.wrapping_add(byteofs >> 31)) / 2;
                while j < page_bytes / 2 {
                    *buf_h = spd16(0x4800);
                    buf_h = buf_h.add(1);
                    j += 1;
                }
            }
            byteofs = 0;
            set_spd16(0x480C, func);
            i += 1;
        }
        set_spd16(0x480C, 0);
    }
    0
}

/// `flash_page_write` (fls ordinal 9).
#[no_mangle]
pub extern "C" fn flash_page_write(info: *const FlashInfo, page: u32, buf: *const c_void) -> i32 {
    let pageofs = page.wrapping_mul(512);
    set_spd16(0x480C, 0x180);
    set_spd16(0x4804, SM_CMD_WRITEDATA);
    set_spd16(0x4808, 0x100);
    unsafe {
        flash_set_page((*info).id, pageofs);
    }
    let mut buf_h = buf as *const u16;
    let mut i: u32 = 0;
    let half = unsafe { (*info).page_bytes / 2 };
    while i < half {
        set_spd16(0x4800, unsafe { *buf_h });
        buf_h = unsafe { buf_h.add(1) };
        i += 1;
    }
    set_spd16(0x4804, SM_CMD_PROGRAMPAGE);
    let _ = spd16(0x480C);
    let _ = spd16(0x480C);
    let mut has_timedout: u32 = 0;
    unsafe {
        SetAlarm(
            timeout_ptr(),
            timeout_cb,
            &mut has_timedout as *mut u32 as *mut c_void,
        );
    }
    let r = wait_ready(
        &has_timedout as *const u32,
        b"flash: Page write: timed out.\n\0".as_ptr(),
    );
    if r != 0 {
        return r;
    }
    unsafe {
        CancelAlarm(timeout_cb, &mut has_timedout as *mut u32 as *mut c_void);
    }
    finish_op(b"flash: Page write: status error.\n\0".as_ptr())
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `fls` v1.1 export table (defined in asm below).
    static _exp_fls: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_fls))
}

/// Module entry (upstream `_start`): probe, then register.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if flash_detect() < 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if unsafe { RegisterLibraryEntries(exp_ptr()) } != 0 {
        MODULE_NO_RESIDENT_END
    } else {
        MODULE_RESIDENT_END
    }
}

// fls v1.1 export table (upstream exports.tab, verbatim layout).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_fls\n",
    "_exp_fls:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"fls\\0\\0\\0\\0\\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word flash_detect\n",
    ".word flash_device_reset\n",
    ".word flash_get_info\n",
    ".word flash_page_erase\n",
    ".word flash_page_read\n",
    ".word flash_page_write\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _start\n",
    ".word 0\n",
);
