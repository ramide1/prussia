//! DMA interrupt hook installation (`s_dcb.c`).

use core::ffi::c_void;

use prussia_iop_kernel::imports::{RegisterIntrHandler, ReleaseIntrHandler};

use crate::state::SpuDataCallback;

/// `IOP_IRQ_DMA_SPU` (intrman).
pub const IOP_IRQ_DMA_SPU: i32 = 0x24;
/// `IOP_IRQ_DMA_SPU2` (intrman).
pub const IOP_IRQ_DMA_SPU2: i32 = 0x28;
/// `IOP_IRQ_SPU` (intrman).
pub const IOP_IRQ_SPU: i32 = 9;

/// `_SpuDataCallback` (`s_dcb.c`): install the SPU2 DMA handler.
pub unsafe fn _SpuDataCallback(callback: Option<SpuDataCallback>) {
    let mut dummyarg = [0u8; 8];

    let _ = ReleaseIntrHandler(IOP_IRQ_DMA_SPU2, core::ptr::null(), core::ptr::null_mut());
    let _ = RegisterIntrHandler(
        IOP_IRQ_DMA_SPU2,
        1,
        callback.map_or(core::ptr::null(), |f| f as *const c_void),
        dummyarg.as_mut_ptr() as *mut c_void,
    );
}

/// `_SpuAutoDMACallback` (`s_dcb.c`): install the SPU DMA handler.
pub unsafe fn _SpuAutoDMACallback(callback: Option<SpuDataCallback>) {
    let mut dummyarg = [0u8; 8];

    let _ = ReleaseIntrHandler(IOP_IRQ_DMA_SPU, core::ptr::null(), core::ptr::null_mut());
    let _ = RegisterIntrHandler(
        IOP_IRQ_DMA_SPU,
        1,
        callback.map_or(core::ptr::null(), |f| f as *const c_void),
        dummyarg.as_mut_ptr() as *mut c_void,
    );
}
