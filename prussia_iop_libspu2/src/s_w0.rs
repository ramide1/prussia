//! `SpuWrite0` (`s_w0.c`): transfer silence to the SPU2.

use prussia_iop_kernel::imports::FlushDcache;

use crate::spu::_spu_t;
use crate::state::{st, SpuTransferCallbackProc};

/// `SpuWrite0` (`s_w0.c`): write `size` bytes of zeros, returning the
/// number of bytes actually written.
pub unsafe fn SpuWrite0(size: u32) -> u32 {
    let old_tmode = st()._spu_transMode;
    let mut bk: Option<SpuTransferCallbackProc> = None;
    let mut ck_1 = 0;
    if st()._spu_transMode == 1 {
        st()._spu_transMode = 0;
        ck_1 = 1;
    }
    let mut ck_2 = 1;
    let mut tsa = st()._spu_tsa[1];
    let mut written: u32 = 0;
    if st()._spu_transferCallback.is_some() {
        bk = st()._spu_transferCallback;
        st()._spu_transferCallback = None;
    }
    let mut size = size;
    while ck_2 != 0 {
        let bsize_1 = size >> 6;
        let mut bsize_2: i32;
        if size < 0x401 {
            bsize_2 = (bsize_1 << 6) as i32;
            ck_2 = 0;
            if (bsize_2 as u32) < size {
                bsize_2 += 64;
            }
        } else {
            bsize_2 = 1024;
        }
        _spu_t(2, tsa, 0);
        _spu_t(1, 0, 0);
        let _ = FlushDcache();
        _spu_t(3, st()._spu_zerobuf.as_ptr() as u32, bsize_2 as u32);
        while st().gDMADeliverEvent == 0 {}
        st().gDMADeliverEvent = 0;
        size = size.wrapping_sub(1024);
        tsa = tsa.wrapping_add(512);
        written = written.wrapping_add(bsize_2 as u32);
    }
    if ck_1 != 0 {
        st()._spu_transMode = old_tmode;
    }
    if bk.is_some() {
        st()._spu_transferCallback = bk;
    }
    written
}
