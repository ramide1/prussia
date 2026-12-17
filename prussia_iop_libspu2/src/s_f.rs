//! `SpuFlush` (`s_f.c`): flush queued register writes.

use crate::regs::w_rxx;
use crate::state::st;

/// `SPU_EVENT_KEY`.
pub const SPU_EVENT_KEY: u32 = 1 << 0;
/// `SPU_EVENT_PITCHLFO`.
pub const SPU_EVENT_PITCHLFO: u32 = 1 << 1;
/// `SPU_EVENT_NOISE`.
pub const SPU_EVENT_NOISE: u32 = 1 << 2;
/// `SPU_EVENT_REVERB`.
pub const SPU_EVENT_REVERB: u32 = 1 << 3;

/// `SpuFlush` (`s_f.c`): write the queued SPU2 register values,
/// returning the events flushed.
pub unsafe fn SpuFlush(ev: u32) -> u32 {
    // Unofficial: fixed _spu_RQ and _spu_RQmask access offsets.
    let mut retval: u32 = 0;
    let mut ev_tmp = ev;
    if ev_tmp == 0 {
        ev_tmp = 0xFFFF_FFFF;
    }
    let base = 512 * st()._spu_core;
    if ((ev_tmp & SPU_EVENT_PITCHLFO) != 0) && (st()._spu_RQmask & 2) != 0 {
        st()._spu_RQmask &= !2;
        w_rxx(base + 192, st()._spu_RQ[4]);
        retval |= SPU_EVENT_PITCHLFO;
        w_rxx(base + 193, st()._spu_RQ[5]);
    }
    if ((ev_tmp & SPU_EVENT_NOISE) != 0) && (st()._spu_RQmask & 4) != 0 {
        st()._spu_RQmask &= !4;
        w_rxx(base + 194, st()._spu_RQ[6]);
        retval |= SPU_EVENT_NOISE;
        w_rxx(base + 195, st()._spu_RQ[7]);
    }
    if ((ev_tmp & SPU_EVENT_REVERB) != 0) && (st()._spu_RQmask & 8) != 0 {
        st()._spu_RQmask &= !8;
        w_rxx(base + 198, st()._spu_RQ[10]);
        w_rxx(base + 202, st()._spu_RQ[14]);
        w_rxx(base + 199, st()._spu_RQ[11]);
        retval |= SPU_EVENT_REVERB;
        w_rxx(base + 203, st()._spu_RQ[15]);
    }
    if ((ev_tmp & SPU_EVENT_KEY) != 0) && (st()._spu_RQmask & 1) != 0 {
        st()._spu_RQmask &= !1;
        w_rxx(base + 208, st()._spu_RQ[0]);
        w_rxx(base + 209, st()._spu_RQ[1]);
        w_rxx(base + 210, st()._spu_RQ[2]);
        w_rxx(base + 211, st()._spu_RQ[3]);
        let mut i1 = 0;
        while i1 < 4 {
            st()._spu_RQ[i1] = 0;
            i1 += 1;
        }
        retval |= SPU_EVENT_KEY;
        if (st()._spu_env & 1) != 0 {
            let core = st()._spu_core as usize;
            st()._spu_keystat[core] = st()._spu_RQvoice;
        }
    }
    retval
}
