//! Transfer and auto-DMA callback accessors (`s_stc.c`).

use crate::state::{st, SpuTransferCallbackProc};

/// `SpuSetTransferCallback` (`s_stc.c`).
pub fn SpuSetTransferCallback(
    func: Option<SpuTransferCallbackProc>,
) -> Option<SpuTransferCallbackProc> {
    let result = st()._spu_transferCallback;

    if func != st()._spu_transferCallback {
        st()._spu_transferCallback = func;
    }
    result
}

/// `SpuAutoDMASetCallback` (`s_stc.c`).
pub fn SpuAutoDMASetCallback(
    func: Option<SpuTransferCallbackProc>,
) -> Option<SpuTransferCallbackProc> {
    let result = st()._spu_AutoDMACallback;

    if func != st()._spu_AutoDMACallback {
        st()._spu_AutoDMACallback = func;
    }
    result
}
