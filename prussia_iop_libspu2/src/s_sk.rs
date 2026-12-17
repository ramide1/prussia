//! `SpuSetKey` (`s_sk.c`): key on/off voices, honouring the queued
//! register-write mode.

use crate::regs::w_rxx;
use crate::state::st;

/// `SPU_OFF`.
pub const SPU_OFF: i32 = 0;
/// `SPU_ON`.
pub const SPU_ON: i32 = 1;

/// `SpuSetKey` (`s_sk.c`).
pub unsafe fn SpuSetKey(on_off: i32, voice_bit: u32) {
    let voice_bit_tmp = voice_bit & 0xFFFFFF;

    match on_off {
        SPU_OFF => {
            if (st()._spu_env & 1) != 0 {
                st()._spu_RQ[2] = (voice_bit_tmp & 0xFFFF) as u16;
                st()._spu_RQ[3] = ((voice_bit_tmp >> 16) & 0xFFFF) as u16;
                st()._spu_RQmask |= 1;
                st()._spu_RQvoice &= !voice_bit_tmp;
                if (st()._spu_RQ[0] as u32 & (voice_bit_tmp & 0xFFFF)) != 0 {
                    st()._spu_RQ[0] &= !(voice_bit_tmp as u16);
                }
                if (st()._spu_RQ[1] as u32 & ((voice_bit_tmp >> 16) & 0xFFFF)) != 0 {
                    st()._spu_RQ[1] &= !(((voice_bit_tmp >> 16) & 0xFFFF) as u16);
                }
            } else {
                let core = st()._spu_core;
                w_rxx(512 * core + 210, (voice_bit_tmp & 0xFFFF) as u16);
                w_rxx(512 * core + 211, ((voice_bit_tmp >> 16) & 0xFFFF) as u16);
                st()._spu_keystat[core as usize] &= !voice_bit_tmp;
            }
        }
        SPU_ON => {
            if (st()._spu_env & 1) != 0 {
                st()._spu_RQ[0] = (voice_bit_tmp & 0xFFFF) as u16;
                st()._spu_RQ[1] = ((voice_bit_tmp >> 16) & 0xFFFF) as u16;
                st()._spu_RQmask |= 1;
                st()._spu_RQvoice |= voice_bit_tmp;
                if (st()._spu_RQ[2] as u32 & (voice_bit_tmp & 0xFFFF)) != 0 {
                    st()._spu_RQ[2] &= !(voice_bit_tmp as u16);
                }
                if (st()._spu_RQ[3] as u32 & ((voice_bit_tmp >> 16) & 0xFFFF)) != 0 {
                    st()._spu_RQ[3] &= !(((voice_bit_tmp >> 16) & 0xFFFF) as u16);
                }
            } else {
                let core = st()._spu_core;
                w_rxx(512 * core + 208, (voice_bit_tmp & 0xFFFF) as u16);
                w_rxx(512 * core + 209, ((voice_bit_tmp >> 16) & 0xFFFF) as u16);
                st()._spu_keystat[core as usize] |= voice_bit_tmp;
            }
        }
        _ => {}
    }
}
