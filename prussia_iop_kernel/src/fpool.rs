//! IOP fixed-size memory pools (`thfpool`: `CreateFpl` family).
//! Layouts mirror `thfpool.h` in ps2sdk.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// Pool attribute (`FA_THFIFO`): FIFO wakeup order.
pub const FA_THFIFO: u32 = 0x000;
/// Pool attribute (`FA_THPRI`): priority wakeup order.
pub const FA_THPRI: u32 = 0x001;
/// Pool attribute (`FA_MEMBTM`): allocate from the bottom of memory.
pub const FA_MEMBTM: u32 = 0x200;

/// `iop_fpl_param` — creation parameters handed to `CreateFpl`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopFplParam {
    /// Attributes (`FA_*`).
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
    /// Block size in bytes.
    pub block_size: i32,
    /// Number of blocks.
    pub blocks: i32,
}

const _: () = assert!(core::mem::size_of::<IopFplParam>() == 16);

/// `iop_fpl_info_t` — `ReferFplStatus` result.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IopFplInfo {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Block size.
    pub block_size: i32,
    /// Total blocks.
    pub num_blocks: i32,
    /// Currently free blocks.
    pub free_blocks: i32,
    /// Threads currently waiting.
    pub num_wait_threads: i32,
    /// Reserved.
    pub reserved: [i32; 4],
}

const _: () = assert!(core::mem::size_of::<IopFplInfo>() == 40);

/// An IOP fixed-size memory pool. Dropping deletes it.
pub struct Fpl {
    id: i32,
}

impl Fpl {
    /// Create a pool (`CreateFpl`, thfpool ordinal 4).
    pub fn create(param: &IopFplParam) -> Result<Self> {
        let id = unsafe { imp::CreateFpl(param as *const IopFplParam as *const c_void) };
        check(id).map(|id| Self { id })
    }

    /// Raw kernel pool id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Allocate one block, blocking while the pool is empty
    /// (`AllocateFpl`, ordinal 6). Null only on kernel error.
    pub fn allocate(&self) -> *mut c_void {
        unsafe { imp::AllocateFpl(self.id) }
    }

    /// Non-blocking allocate (`pAllocateFpl`, ordinal 7): null
    /// when no block is free.
    pub fn try_allocate(&self) -> *mut c_void {
        unsafe { imp::pAllocateFpl(self.id) }
    }

    /// `ipAllocateFpl` (ordinal 8), from interrupt context.
    pub fn ip_allocate(&self, _token: &InInterrupt) -> *mut c_void {
        unsafe { imp::ipAllocateFpl(self.id) }
    }

    /// Return a block (`FreeFpl`, ordinal 9).
    ///
    /// # Safety
    /// `memory` must be a block from this pool, freed once.
    pub unsafe fn free(&self, memory: *mut c_void) -> Result<()> {
        check(imp::FreeFpl(self.id, memory)).map(|_| ())
    }

    /// Pool status (`ReferFplStatus`, ordinal 11).
    pub fn refer_status(&self) -> Result<IopFplInfo> {
        let mut info = IopFplInfo::default();
        check(unsafe { imp::ReferFplStatus(self.id, &mut info as *mut IopFplInfo as *mut c_void) })?;
        Ok(info)
    }

    /// `iReferFplStatus` (ordinal 12), from interrupt context.
    pub fn i_refer_status(&self, _token: &InInterrupt) -> Result<IopFplInfo> {
        let mut info = IopFplInfo::default();
        check(unsafe { imp::iReferFplStatus(self.id, &mut info as *mut IopFplInfo as *mut c_void) })?;
        Ok(info)
    }

    /// Delete the pool now (`DeleteFpl`, ordinal 5); also called
    /// on Drop.
    pub fn delete(self) -> Result<()> {
        let id = self.id;
        core::mem::forget(self);
        check(unsafe { imp::DeleteFpl(id) }).map(|_| ())
    }
}

impl Drop for Fpl {
    fn drop(&mut self) {
        unsafe {
            let _ = imp::DeleteFpl(self.id);
        }
    }
}
