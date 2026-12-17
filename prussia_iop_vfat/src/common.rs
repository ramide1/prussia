//! Shared definitions of the vfat stack (`usbhd_common.h`).

/// `BLOCK_SIZE`: cache block size (4096 in every upstream flavour except
/// `IEEE1394_disk`).
pub const BLOCK_SIZE: u32 = 4 * 1024;

/// `BLOCK_SIZE` when building `IEEE1394_disk`.
pub const BLOCK_SIZE_IEEE1394_DISK: u32 = 16384;

/// `getUI32`: little-endian 32-bit read from a byte buffer.
///
/// # Safety
///
/// `buf` must point to at least 4 readable bytes.
#[inline(always)]
pub unsafe fn get_ui32(buf: *const u8) -> u32 {
    (*buf as u32)
        .wrapping_add((*buf.add(1) as u32) << 8)
        .wrapping_add((*buf.add(2) as u32) << 16)
        .wrapping_add((*buf.add(3) as u32) << 24)
}

/// `getUI32_2`: little-endian 32-bit read split over two buffers.
///
/// # Safety
///
/// `buf1`/`buf2` must each point to at least 2 readable bytes.
#[inline(always)]
pub unsafe fn get_ui32_2(buf1: *const u8, buf2: *const u8) -> u32 {
    (*buf1 as u32)
        .wrapping_add((*buf1.add(1) as u32) << 8)
        .wrapping_add((*buf2 as u32) << 16)
        .wrapping_add((*buf2.add(1) as u32) << 24)
}

/// `getUI16`: little-endian 16-bit read from a byte buffer.
///
/// # Safety
///
/// `buf` must point to at least 2 readable bytes.
#[inline(always)]
pub unsafe fn get_ui16(buf: *const u8) -> u32 {
    (*buf as u32).wrapping_add((*buf.add(1) as u32) << 8)
}

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, FreeSysMemory};

/// `malloc` (the modules' sysmem wrapper: interrupts suspended).
pub(crate) fn kmalloc(size: u32) -> *mut c_void {
    unsafe {
        let mut old_state: i32 = 0;
        CpuSuspendIntr(&mut old_state);
        let p = AllocSysMemory(0, size as i32, core::ptr::null_mut());
        CpuResumeIntr(old_state);
        p
    }
}

/// `free` (the modules' sysmem wrapper).
pub(crate) fn kfree(p: *mut c_void) {
    unsafe {
        let mut old_state: i32 = 0;
        CpuSuspendIntr(&mut old_state);
        FreeSysMemory(p);
        CpuResumeIntr(old_state);
    }
}

/// Non-zero divisor guard: keeps LLVM from emitting division-by-zero
/// panic paths (which also break srxfixup's HI16/LO16 pairing). A zero
/// divisor cannot happen with a valid cache/BPB; upstream would fault.
#[inline(always)]
pub fn nz(v: u32) -> u32 {
    if v != 0 {
        v
    } else {
        1
    }
}
