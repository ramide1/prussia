//! Noise voices (`vm_no1.c`, `vm_no2.c`, `vm_noise.c`): `vmNoiseOn`,
//! `vmNoiseOn2`, `_SsVmNoiseOnWithAdsr`, `_SsVmNoiseOff`, `_SsVmNoiseOn`.

use prussia_iop_libspu2::consts::SPU_ON;
use prussia_iop_libspu2::voice_set::{SpuSetNoiseClock, SpuSetNoiseVoice};

use crate::state::{score, st};
use crate::vm::_SsVmAlloc;
use crate::vm_api::vmNoiseOff;

/// `vmNoiseOn` (`vm_no1.c`): key on the noise voice `vc`.
pub unsafe fn vmNoiseOn(vc: u8) {
    // Signed product until the final `/ 0x3F01u`, exactly as in C.
    let right_vol_calc = ((st()._svm_cur.m_voll as i32)
        .wrapping_mul(0x3FFF)
        .wrapping_mul((*st()._svm_vh).mvol as i32)
        .wrapping_div(0x3F01)
        .wrapping_mul(st()._svm_cur.m_mvol as i32)
        .wrapping_mul(st()._svm_cur.m_vol as i32) as u32)
        / 0x3F01;
    let mut left_vol_calc = right_vol_calc;
    let mut right_vol_calc = right_vol_calc;
    let score_struct = if st()._svm_cur.m_seq_sep_no != 33 {
        let s = score(
            (st()._svm_cur.m_seq_sep_no & 0xFF) as i16,
            ((st()._svm_cur.m_seq_sep_no as i32 & 0xFF00) >> 8) as i16,
        );
        Some(s)
    } else {
        None
    };

    if let Some(s) = score_struct {
        left_vol_calc = right_vol_calc.wrapping_mul((*s).m_voll as u16 as u32) / 0x7F;
        right_vol_calc = right_vol_calc.wrapping_mul((*s).m_volr as u16 as u32) / 0x7F;
    }
    let pan = st()._svm_cur.m_pan as i32;
    let mut left_vol_final;
    let mut right_vol_final;
    if pan as u32 >= 0x40 {
        right_vol_final = right_vol_calc;
        left_vol_final = left_vol_calc.wrapping_mul((127 - pan) as u32) / 0x3F;
    } else {
        left_vol_final = left_vol_calc;
        right_vol_final = right_vol_calc.wrapping_mul(pan as u32) / 0x3F;
    }
    let mpan = st()._svm_cur.m_mpan as i32;
    if mpan as u32 >= 0x40 {
        left_vol_final = left_vol_final.wrapping_mul((127 - mpan) as u32) / 0x3F;
    } else {
        right_vol_final = right_vol_final.wrapping_mul(mpan as u32) / 0x3F;
    }
    let unk05 = st()._svm_cur.m_unk05 as i32;
    if unk05 as u32 >= 0x40 {
        left_vol_final = left_vol_final.wrapping_mul((127 - unk05) as u32) / 0x3F;
    } else {
        right_vol_final = (unk05 as u32).wrapping_mul(right_vol_final) / 0x3F;
    }
    if st()._svm_stereo_mono == 1 {
        if left_vol_final >= right_vol_final {
            right_vol_final = left_vol_final;
        } else {
            left_vol_final = right_vol_final;
        }
    }
    if score_struct.is_some() {
        left_vol_final = left_vol_final.wrapping_mul(left_vol_final) / 0x3FFF;
        right_vol_final = right_vol_final.wrapping_mul(right_vol_final) / 0x3FFF;
    }
    SpuSetNoiseClock(
        ((st()._svm_cur.m_note as i32 - st()._svm_cur.m_centre as i32) & 0x3F) as i32,
    );
    let idx = vc as usize;

    st()._svm_sreg_buf[idx].m_vol_left = left_vol_final as i16;
    st()._svm_sreg_buf[idx].m_vol_right = right_vol_final as i16;
    st()._svm_sreg_dirty[idx] |= 3;
    let (v8, v9) = if vc >= 0x10 {
        (0i32, 1i32 << (vc - 16))
    } else {
        (1i32 << vc, 0i32)
    };

    st()._svm_voice[idx].m_pitch = 10;
    let mut v11: i32 = 0;
    while (v11 as i16) < st()._SsVmMaxVoice as i16 {
        if (st()._snd_vmask as i32 & (1i32 << v11)) == 0 {
            st()._svm_voice[v11 as usize].m_unk1d &= 1;
        }
        v11 += 1;
    }
    st()._svm_voice[idx].m_unk1d = 2;
    st()._svm_okon1 |= v8 as u16;
    st()._svm_okon2 |= v9 as u16;
    st()._svm_okof1 &= !st()._svm_okon1;
    st()._svm_okof2 &= !st()._svm_okon2;
    if (st()._svm_cur.m_mode & 4) != 0 {
        st()._svm_orev1 |= v8 as u16;
        st()._svm_orev2 |= v9 as u16;
    } else {
        st()._svm_orev1 &= !(v8 as u16);
        st()._svm_orev2 &= !(v9 as u16);
    }
    st()._svm_onos1 = v8 as u16;
    st()._svm_onos2 = v9 as u16;
}

/// `vmNoiseOn2` (`vm_no2.c`): key on the noise voice `vc` with explicit
/// volumes and ADSR bytes.
pub unsafe fn vmNoiseOn2(vc: u8, voll: u16, volr: u16, arg3: u16, arg4: u16) {
    let _ = arg3;
    let _ = arg4;
    let idx = vc as usize;

    st()._svm_sreg_buf[idx].m_vol_left = voll as i16;
    st()._svm_sreg_buf[idx].m_vol_right = volr as i16;
    st()._svm_sreg_dirty[idx] |= 3;
    let (vc_mask_tmp1, vc_mask_tmp2) = if vc >= 0x10 {
        (0i32, 1i32 << (vc - 16))
    } else {
        (1i32 << vc, 0i32)
    };
    let voice_struct = &mut st()._svm_voice[idx];

    voice_struct.m_pitch = 10;
    voice_struct.m_unk1d = 2;
    let okon1_tmp = st()._svm_okon1;
    let okon2_tmp = st()._svm_okon2;

    voice_struct.m_unk02 = 0;
    st()._svm_okon1 = okon1_tmp | vc_mask_tmp1 as u16;
    st()._svm_okon2 = okon2_tmp | vc_mask_tmp2 as u16;
    st()._svm_okof1 &= !(okon1_tmp | vc_mask_tmp1 as u16);
    st()._svm_okof2 &= !(okon2_tmp | vc_mask_tmp2 as u16);
    SpuSetNoiseVoice(
        SPU_ON,
        ((vc_mask_tmp2 as u8 as u32) << 16) | vc_mask_tmp1 as u16 as u32,
    );
}

/// `_SsVmNoiseOnWithAdsr` (`vm_noise.c`).
pub unsafe fn _SsVmNoiseOnWithAdsr(voll: i32, volr: i32, arg2: i32, arg3: i32) {
    st()._svm_cur.m_prior = 127;
    let voice_idx_tmp = _SsVmAlloc() as u8;

    st()._svm_cur.m_voice_idx = voice_idx_tmp as i16;
    if (voice_idx_tmp as i16) < st()._SsVmMaxVoice as i16 {
        vmNoiseOn2(
            st()._svm_cur.m_voice_idx as u8,
            voll as u16,
            volr as u16,
            arg2 as u16,
            arg3 as u16,
        );
    }
}

/// `_SsVmNoiseOff` (`vm_noise.c`): stop every active noise voice.
pub unsafe fn _SsVmNoiseOff() {
    let mut v0: i32 = 0;

    while (v0 as i16) < st()._SsVmMaxVoice as i16 {
        if (st()._snd_vmask as i32 & (1i32 << v0)) == 0 {
            if st()._svm_voice[v0 as usize].m_unk1d == 2 {
                vmNoiseOff(v0 as u8);
            }
        }
        v0 += 1;
    }
}

/// `_SsVmNoiseOn` (`vm_noise.c`): key on a noise voice with the fixed
/// ADSR bytes used by upstream.
pub unsafe fn _SsVmNoiseOn(voll: u16, volr: u16) {
    _SsVmNoiseOnWithAdsr(voll as i32, volr as i32, 0x80FF, 0x5FC8);
}
