//! SPU initialization (`s_ini.c`): `_SpuInit`, the default IRQ
//! callback and `SpuStart`.

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    CpuDisableIntr, CpuEnableIntr, EnableIntr, RegisterIntrHandler, ReleaseIntrHandler,
};

use crate::s_dcb::{_SpuAutoDMACallback, _SpuDataCallback, IOP_IRQ_DMA_SPU, IOP_IRQ_DMA_SPU2, IOP_IRQ_SPU};
use crate::s_i::SpuGetReverbEndAddr;
use crate::spu::{_spu_FiAutoDMA, _spu_FiDMA, _spu_FsetRXX, _spu_init};
use crate::state::st;

/// `_SpuInit` (`s_ini.c`).
pub unsafe fn _SpuInit(mode: i32) {
    _spu_init(mode);
    if mode == 0 {
        let mut v2 = 0;
        while v2 < 2 {
            let mut v4 = 0;
            while v4 < 24 {
                st()._spu_voice_centerNote[v2][v4] = -16384;
                v4 += 1;
            }
            v2 += 1;
        }
    }
    SpuStart();
    if mode == 0 {
        st()._spu_rev_flag = 0;
        st()._spu_rev_reserve_wa = 0;
        st()._spu_rev_attr.mode = 0;
        st()._spu_rev_attr.depth.left = 0;
        st()._spu_rev_attr.depth.right = 0;
        st()._spu_rev_attr.delay = 0;
        st()._spu_rev_attr.feedback = 0;
        let wa = st()._spu_rev_workareasize[0];
        st()._spu_rev_offsetaddr = SpuGetReverbEndAddr().wrapping_sub((8 * wa - 2) as u32);
        let off = st()._spu_rev_offsetaddr;
        _spu_FsetRXX(368, off, 1);
    }
    st()._spu_keystat[0] = 0;
    st()._spu_keystat[1] = 0;
    st()._spu_AllocBlockNum = 0;
    st()._spu_AllocLastNum = 0;
    st()._spu_memList = core::ptr::null_mut();
    st()._spu_trans_mode = 0;
    st()._spu_transMode = 0;
    st()._spu_RQmask = 0;
    st()._spu_RQvoice = 0;
    st()._spu_env = 0;
}

/// `_SpuDefaultCallback` (`s_ini.c`).
pub extern "C" fn _SpuDefaultCallback(userdata: *mut c_void) -> i32 {
    let _ = userdata;

    if let Some(cb) = st()._spu_irq_callback {
        cb();
    }
    0
}

/// `SpuStart` (`s_ini.c`).
pub unsafe fn SpuStart() {
    let mut v0: i32 = 0;

    st()._spu_isCalled = 1;
    let _ = CpuDisableIntr();
    _SpuDataCallback(Some(core::hint::black_box(_spu_FiDMA)));
    _SpuAutoDMACallback(Some(core::hint::black_box(_spu_FiAutoDMA)));
    st().gDMADeliverEvent = 0;
    let _ = CpuEnableIntr();
    let _ = EnableIntr(IOP_IRQ_DMA_SPU);
    let _ = EnableIntr(IOP_IRQ_DMA_SPU2);
    let _ = ReleaseIntrHandler(IOP_IRQ_SPU, core::ptr::null(), core::ptr::null_mut());
    let _ = RegisterIntrHandler(
        IOP_IRQ_SPU,
        1,
        core::hint::black_box(_SpuDefaultCallback) as *const c_void,
        &mut v0 as *mut i32 as *mut c_void,
    );
}
