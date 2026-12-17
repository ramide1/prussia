//! Key-on scheduling (`vm_nowon.c`): `_SsVmKeyOnNow`.

use crate::state::{score, st};

/// `_SsVmKeyOnNow` (`vm_nowon.c`): commit a keyed-on voice, computing its
/// volume/pan registers and updating the key masks.
pub unsafe fn _SsVmKeyOnNow(vag_count: i16, pitch: i16) {
    let _ = vag_count;
    let m_voice_idx = st()._svm_cur.m_voice_idx as u16;
    let left = ((st()._svm_cur.m_voll as i32)
        .wrapping_mul(0x3FFF)
        .wrapping_mul((*st()._svm_vh).mvol as i32)
        .wrapping_div(0x3F01)
        .wrapping_mul(st()._svm_cur.m_mvol as i32)
        .wrapping_mul(st()._svm_cur.m_vol as i32) as u32)
        / 0x3F01;
    let mut left_tmp2 = left;
    let mut left = left;
    let score_struct = if st()._svm_cur.m_seq_sep_no != 33 {
        Some(score(
            (st()._svm_cur.m_seq_sep_no & 0xFF) as i16,
            ((st()._svm_cur.m_seq_sep_no as i32 & 0xFF00) >> 8) as i16,
        ))
    } else {
        None
    };

    if let Some(s) = score_struct {
        left_tmp2 = left.wrapping_mul((*s).m_voll as u16 as u32) / 0x7F;
        left = left.wrapping_mul((*s).m_volr as u16 as u32) / 0x7F;
    }
    let pan = st()._svm_cur.m_pan as u8;
    let mut left_tmp;
    let mut right_tmp;
    if pan >= 0x40 {
        left_tmp = left;
        right_tmp = left_tmp2.wrapping_mul((127 - pan) as u32) / 0x3F;
    } else {
        right_tmp = left_tmp2;
        left_tmp = left.wrapping_mul(pan as u32) / 0x3F;
    }
    let mpan = st()._svm_cur.m_mpan as u8;
    if mpan >= 0x40 {
        right_tmp = right_tmp.wrapping_mul((127 - mpan) as u32) / 0x3F;
    } else {
        left_tmp = left_tmp.wrapping_mul(mpan as u32) / 0x3F;
    }
    let unk05 = st()._svm_cur.m_unk05 as u8;
    if unk05 >= 0x40 {
        right_tmp = right_tmp.wrapping_mul((127 - unk05) as u32) / 0x3F;
    } else {
        left_tmp = left_tmp.wrapping_mul(unk05 as u32) / 0x3F;
    }
    if st()._svm_stereo_mono == 1 {
        if right_tmp >= left_tmp {
            left_tmp = right_tmp;
        } else {
            right_tmp = left_tmp;
        }
    }
    if score_struct.is_some() {
        right_tmp = right_tmp.wrapping_mul(right_tmp) / 0x3FFF;
        left_tmp = left_tmp.wrapping_mul(left_tmp) / 0x3FFF;
    }
    st()._svm_sreg_buf[m_voice_idx as usize].m_pitch = pitch;
    st()._svm_sreg_buf[m_voice_idx as usize].m_vol_left = right_tmp as i16;
    st()._svm_sreg_buf[m_voice_idx as usize].m_vol_right = left_tmp as i16;
    st()._svm_sreg_dirty[st()._svm_cur.m_voice_idx as usize] |= 7;
    let voice_idx = st()._svm_cur.m_voice_idx;
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(voice_idx as usize);

    voice_struct.m_pitch = pitch;
    let (bits_lower, bits_upper) = if voice_idx >= 16 {
        (0i32, 1i32 << ((voice_idx & 0xFF) - 16))
    } else {
        (1i32 << (voice_idx & 0xFF), 0i32)
    };

    if (st()._svm_cur.m_mode & 4) != 0 {
        st()._svm_orev1 |= bits_lower as u16;
        st()._svm_orev2 |= bits_upper as u16;
    } else {
        st()._svm_orev1 &= !(bits_lower as u16);
        st()._svm_orev2 &= !(bits_upper as u16);
    }
    st()._svm_onos1 &= !(bits_lower as u16);
    st()._svm_okon2 |= bits_upper as u16;
    st()._svm_onos2 &= !(bits_upper as u16);
    st()._svm_okon1 |= bits_lower as u16;
    st()._svm_okof1 &= !st()._svm_okon1;
    st()._svm_okof2 &= !st()._svm_okon2;
}
