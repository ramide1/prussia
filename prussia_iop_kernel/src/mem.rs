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

/// Top address of the allocation block containing `address`
/// (`QueryBlockTopAddress`, sysmem ordinal 9); null when the
/// address is not inside a tracked block.
pub fn query_block_top_address(address: *mut u8) -> *mut u8 {
    unsafe { imp::QueryBlockTopAddress(address as *mut c_void) as *mut u8 }
}

/// Size of the allocation block containing `address`
/// (`QueryBlockSize`, sysmem ordinal 10); 0 when untracked.
pub fn query_block_size(address: *mut u8) -> i32 {
    unsafe { imp::QueryBlockSize(address as *mut c_void) }
}

/// `sysmem_blockinfo_t` (xsysmem.h): block query result (flag 0
/// form of [`get_sys_memory_info`]).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SysmemBlockInfo {
    /// Block top address.
    pub block_address: *mut c_void,
    /// Flags in low 8 bits (1 = empty list, 2 = allocated),
    /// size in the remaining bits.
    pub flags_memsize: u32,
    /// Unused.
    pub unused08: i32,
    /// Owning alloc-table pointer (opaque).
    pub table_info: *mut c_void,
}

/// `sysmem_meminfo_t` (xsysmem.h): global memory info (nonzero
/// flag form of [`get_sys_memory_info`]).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SysmemMemInfo {
    /// Live allocation count.
    pub allocation_count: i32,
    /// Total memory size.
    pub memsize: i32,
    /// Last alloc-table node (opaque).
    pub memlist_last: *mut c_void,
    /// First alloc-table node (opaque).
    pub memlist_first: *mut c_void,
}

/// `sysmem_info_t` union filled by [`get_sys_memory_info`].
#[repr(C)]
#[derive(Clone, Copy)]
pub union SysMemoryInfo {
    /// Block form (flag == 0).
    pub block: SysmemBlockInfo,
    /// Global form (flag != 0).
    pub mem: SysmemMemInfo,
}

/// `GetSysMemoryInfo(flag, info)` (sysmem ordinal 11, xsysmem):
/// flag 0 fills the block form, nonzero the global form.
///
/// # Safety
/// `info` must point to a valid `SysMemoryInfo` union.
pub unsafe fn get_sys_memory_info(flag: i32, info: *mut SysMemoryInfo) {
    imp::GetSysMemoryInfo(flag, info as *mut c_void);
}

/// `sysmem_internals_t` (sysmem.h): kernel memory-manager
/// internal state (opaque tail fields kept as raw pointers).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SysmemInternals {
    /// Total memory size.
    pub memsize: i32,
    /// Allocation block list head (opaque node pointer).
    pub alloclist: *mut c_void,
    /// Interrupt-suspend table (opaque).
    pub intr_suspend_tbl: *mut c_void,
    /// Live allocation count.
    pub allocation_count: i32,
    /// Current block-update cursor (opaque).
    pub smemupdate_cur: *mut c_void,
}

/// Sysmem internal data (`GetSysmemInternalData`, sysmem
/// ordinal 3): kernel-owned, do not free or mutate through it
/// except as upstream allows.
pub fn sysmem_internal_data() -> *mut SysmemInternals {
    unsafe { imp::GetSysmemInternalData() as *mut SysmemInternals }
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
