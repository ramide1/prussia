//! `_SpuSetAnyVoice` (`s_sav.c`): shared register write for the
//! noise/PitchLFO/reverb voice bits.

use crate::consts::*;
use crate::regs::{r_rxx, w_rxx};
use crate::state::st;

/// `_SpuSetAnyVoice` (`s_sav.c`).
///
/// Unofficial upstream fix preserved: `_spu_RQ` and `_spu_RQmask` are
/// accessed with the corrected offsets.
pub unsafe fn _SpuSetAnyVoice(
    on_off_flags: i32,
    voice_bits: u32,
    word_idx1: i32,
    word_idx2: i32,
) -> u32 {
    let queued = (st()._spu_env & 1) != 0;
    let p_register_1: i32;
    let p_register_2: i32;

    if queued {
        p_register_1 = st()._spu_RQ[(word_idx1 - 188) as usize] as i32;
        p_register_2 = st()._spu_RQ[(word_idx2 - 188) as usize] as u8 as i32;
    } else {
        let core = st()._spu_core;
        p_register_1 = r_rxx(512 * core + word_idx1) as i32;
        p_register_2 = r_rxx(512 * core + word_idx2) as u8 as i32;
    }
    let mut ret_bits: u32 = (p_register_1 as u32) | ((p_register_2 as u32) << 16);
    match on_off_flags {
        SPU_OFF => {
            if queued {
                st()._spu_RQ[(word_idx1 - 188) as usize] &= !(voice_bits as u16);
                st()._spu_RQ[(word_idx2 - 188) as usize] &= !(((voice_bits >> 16) & 0xFF) as u16);
                st()._spu_RQmask |= 1 << ((word_idx1 - 190) >> 1);
                if (1 << ((word_idx1 - 190) >> 1)) == 16 {
                    st()._spu_RQmask |= 8;
                }
            } else {
                let core = st()._spu_core;
                let a = 512 * core + word_idx1;
                w_rxx(a, r_rxx(a) & !(voice_bits as u16));
                let b = 512 * core + word_idx2;
                w_rxx(b, r_rxx(b) & !(((voice_bits >> 16) & 0xFF) as u16));
            }
            ret_bits &= !(voice_bits & 0xFFFFFF);
        }
        SPU_ON => {
            if queued {
                st()._spu_RQ[(word_idx1 - 188) as usize] |= voice_bits as u16;
                st()._spu_RQ[(word_idx2 - 188) as usize] |= ((voice_bits >> 16) & 0xFF) as u16;
                st()._spu_RQmask |= 1 << ((word_idx1 - 190) >> 1);
                if (1 << ((word_idx1 - 190) >> 1)) == 16 {
                    st()._spu_RQmask |= 8;
                }
            } else {
                let core = st()._spu_core;
                let a = 512 * core + word_idx1;
                w_rxx(a, r_rxx(a) | voice_bits as u16);
                let b = 512 * core + word_idx2;
                w_rxx(b, r_rxx(b) | (((voice_bits >> 16) & 0xFF) as u16));
            }
            ret_bits |= voice_bits & 0xFFFFFF;
        }
        SPU_BIT => {
            if queued {
                st()._spu_RQ[(word_idx1 - 188) as usize] = voice_bits as u16;
                st()._spu_RQ[(word_idx2 - 188) as usize] = ((voice_bits >> 16) & 0xFF) as u16;
                st()._spu_RQmask |= 1 << ((word_idx1 - 190) >> 1);
                if (1 << ((word_idx1 - 190) >> 1)) == 16 {
                    st()._spu_RQmask |= 8;
                }
            } else {
                let core = st()._spu_core;
                w_rxx(512 * core + word_idx1, voice_bits as u16);
                w_rxx(512 * core + word_idx2, ((voice_bits >> 16) & 0xFF) as u16);
            }
            ret_bits = voice_bits & 0xFFFFFF;
        }
        _ => {}
    }
    ret_bits & 0xFFFFFF
}
