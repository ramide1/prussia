//! `SpuSetIRQCallback` (`s_sic.c`).

use crate::s_cb::_SpuCallback;
use crate::state::{st, SpuIRQCallbackProc};

/// `SpuSetIRQCallback` (`s_sic.c`): install the IRQ callback,
/// returning the previous one.
pub fn SpuSetIRQCallback(func: Option<SpuIRQCallbackProc>) -> Option<SpuIRQCallbackProc> {
    let v1 = st()._spu_IRQCallback;

    if func != st()._spu_IRQCallback {
        st()._spu_IRQCallback = func;
        _SpuCallback(func);
    }
    v1
}
