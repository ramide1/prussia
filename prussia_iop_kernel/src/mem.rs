//! IOP system memory (`sysmem`: `AllocSysMemory`/`FreeSysMemory`/
//! size queries) and caches (`loadcore`: `FlushDcache`/`FlushIcache`).

use crate::imports as imp;
use crate::Result;
use core::ffi::c_void;

/// Allocation mode (`ALLOC_FIRST`): first free block.
pub const ALLOC_FIRST: i32 = 0;
/// Allocation mode (`ALLOC_LAST`): last free block.
pub const ALLOC_LAST: i32 = 1;
/// Allocation mode (`ALLOC_ADDRESS`): block at the given address.
pub const ALLOC_ADDRESS: i32 = 2;

/// Allocate `size` bytes of system memory (mode `ALLOC_FIRST`);
/// returns null on failure (`AllocSysMemory`, sysmem ordinal 4).
pub fn alloc(size: usize) -> *mut u8 {
    let p = unsafe { imp::AllocSysMemory(ALLOC_FIRST, size as i32, core::ptr::null_mut()) };
    p as *mut u8
}

/// Allocate with an explicit mode/address (`AllocSysMemory`).
///
/// # Safety
/// `ptr` semantics follow the C API (`ALLOC_ADDRESS` needs a valid
/// free-block address; other modes ignore it).
pub unsafe fn alloc_mode(mode: i32, size: usize, ptr: *mut u8) -> *mut u8 {
    imp::AllocSysMemory(mode, size as i32, ptr as *mut c_void) as *mut u8
}

/// Free a block from [`alloc`] (`FreeSysMemory`, sysmem ordinal 5).
///
/// # Safety
/// `ptr` must come from [`alloc`]/[`alloc_mode`] and be freed once.
pub unsafe fn free(ptr: *mut u8) -> Result<()> {
    check_free(imp::FreeSysMemory(ptr as *mut c_void))
}

fn check_free(code: i32) -> Result<()> {
    if code < 0 {
        Err(crate::IopError(code))
    } else {
        Ok(())
    }
}

/// Total IOP physical RAM (`QueryMemSize`, sysmem ordinal 6).
pub fn mem_size() -> u32 {
    unsafe { imp::QueryMemSize() }
}

/// Largest free block (`QueryMaxFreeMemSize`, ordinal 7).
pub fn max_free_mem_size() -> u32 {
    unsafe { imp::QueryMaxFreeMemSize() }
}

/// Total free memory (`QueryTotalFreeMemSize`, ordinal 8).
pub fn total_free_mem_size() -> u32 {
    unsafe { imp::QueryTotalFreeMemSize() }
}

/// Flush the IOP data cache (`FlushDcache`, loadcore ordinal 5).
pub fn flush_dcache() {
    unsafe {
        let _ = imp::FlushDcache();
    }
}

/// Flush the IOP instruction cache (`FlushIcache`, loadcore ordinal 4).
pub fn flush_icache() {
    unsafe {
        let _ = imp::FlushIcache();
    }
}
