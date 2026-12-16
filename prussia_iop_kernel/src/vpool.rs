//! IOP variable-size memory pools (`thvpool`: `CreateVpl`
//! family). Layouts mirror `thvpool.h` in ps2sdk.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// Pool attribute (`VA_THFIFO`): FIFO wakeup order.
pub const VA_THFIFO: u32 = 0x000;
/// Pool attribute (`VA_THPRI`): priority wakeup order.
pub const VA_THPRI: u32 = 0x001;
/// Pool attribute (`VA_MEMBTM`): allocate from the bottom of memory.
pub const VA_MEMBTM: u32 = 0x200;

/// `iop_vpl_param` — creation parameters handed to `CreateVpl`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopVplParam {
    /// Attributes (`VA_*`).
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
    /// Pool size in bytes.
    pub size: i32,
}

const _: () = assert!(core::mem::size_of::<IopVplParam>() == 12);

/// `iop_vpl_info_t` — `ReferVplStatus` result.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IopVplInfo {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Pool size.
    pub size: i32,
    /// Free bytes.
    pub free_size: i32,
    /// Threads currently waiting.
    pub num_wait_threads: i32,
    /// Reserved.
    pub reserved: [i32; 3],
}

const _: () = assert!(core::mem::size_of::<IopVplInfo>() == 32);

/// An IOP variable-size memory pool. Dropping deletes it.
pub struct Vpl {
    id: i32,
}

impl Vpl {
    /// Create a pool (`CreateVpl`, thvpool ordinal 4).
    pub fn create(param: &IopVplParam) -> Result<Self> {
        let id = unsafe { imp::CreateVpl(param as *const IopVplParam as *const c_void) };
        check(id).map(|id| Self { id })
    }

    /// Raw kernel pool id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Allocate `size` bytes, blocking while space is short
    /// (`AllocateVpl`, ordinal 6).
    pub fn allocate(&self, size: i32) -> *mut c_void {
        unsafe { imp::AllocateVpl(self.id, size) }
    }

    /// Non-blocking allocate (`pAllocateVpl`, ordinal 7): null
    /// when no contiguous block of `size` is free.
    pub fn try_allocate(&self, size: i32) -> *mut c_void {
        unsafe { imp::pAllocateVpl(self.id, size) }
    }

    /// `ipAllocateVpl` (ordinal 8), from interrupt context.
    pub fn ip_allocate(&self, _token: &InInterrupt, size: i32) -> *mut c_void {
        unsafe { imp::ipAllocateVpl(self.id, size) }
    }

    /// Return a block (`FreeVpl`, ordinal 9).
    ///
    /// # Safety
    /// `memory` must be a block from this pool, freed once.
    pub unsafe fn free(&self, memory: *mut c_void) -> Result<()> {
        check(imp::FreeVpl(self.id, memory)).map(|_| ())
    }

    /// Pool status (`ReferVplStatus`, ordinal 11).
    pub fn refer_status(&self) -> Result<IopVplInfo> {
        let mut info = IopVplInfo::default();
        check(unsafe { imp::ReferVplStatus(self.id, &mut info as *mut IopVplInfo as *mut c_void) })?;
        Ok(info)
    }

    /// `iReferVplStatus` (ordinal 12), from interrupt context.
    pub fn i_refer_status(&self, _token: &InInterrupt) -> Result<IopVplInfo> {
        let mut info = IopVplInfo::default();
        check(unsafe { imp::iReferVplStatus(self.id, &mut info as *mut IopVplInfo as *mut c_void) })?;
        Ok(info)
    }

    /// Delete the pool now (`DeleteVpl`, ordinal 5); also called
    /// on Drop.
    pub fn delete(self) -> Result<()> {
        let id = self.id;
        core::mem::forget(self);
        check(unsafe { imp::DeleteVpl(id) }).map(|_| ())
    }
}

impl Drop for Vpl {
    fn drop(&mut self) {
        unsafe {
            let _ = imp::DeleteVpl(self.id);
        }
    }
}
