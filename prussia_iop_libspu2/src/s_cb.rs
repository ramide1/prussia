//! IRQ callback plumbing (`s_cb.c`).

use crate::state::{st, SpuIRQCallbackProc};

/// `_SpuCallback` (`s_cb.c`).
pub fn _SpuCallback(cb: Option<SpuIRQCallbackProc>) {
    st()._spu_irq_callback = cb;
}
