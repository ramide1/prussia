//! SPU2 register access helpers.
//!
//! The SPU2 register window is memory-mapped at `0xBF900000` on the
//! IOP. Upstream casts absolute addresses (`*(vu16 *)0xBF9007C6 = ...`);
//! here the same addresses go through volatile helpers.

/// Byte address of the SPU2 register window.
pub const SPU2_BASE: u32 = 0xBF90_0000;

/// Volatile 16-bit register write.
#[inline(always)]
pub unsafe fn w16(addr: u32, value: u16) {
    core::ptr::write_volatile(addr as *mut u16, value);
}

/// Volatile 16-bit register read.
#[inline(always)]
pub unsafe fn r16(addr: u32) -> u16 {
    core::ptr::read_volatile(addr as *const u16)
}

/// Volatile 32-bit register write.
#[inline(always)]
pub unsafe fn w32(addr: u32, value: u32) {
    core::ptr::write_volatile(addr as *mut u32, value);
}

/// Volatile 32-bit register read.
#[inline(always)]
pub unsafe fn r32(addr: u32) -> u32 {
    core::ptr::read_volatile(addr as *const u32)
}

/// Volatile read-modify-write of a 16-bit register (`reg |= bits`).
#[inline(always)]
pub unsafe fn or16(addr: u32, bits: u16) {
    w16(addr, r16(addr) | bits);
}

/// Volatile read-modify-write of a 16-bit register (`reg &= bits`).
#[inline(always)]
pub unsafe fn and16(addr: u32, bits: u16) {
    w16(addr, r16(addr) & bits);
}

/// Volatile read-modify-write of a 32-bit register (`reg |= bits`).
#[inline(always)]
pub unsafe fn or32(addr: u32, bits: u32) {
    w32(addr, r32(addr) | bits);
}
