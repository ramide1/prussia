//! Sequence volume access (`vm_seq.c`): `_SsVmSetSeqVol`, `_SsVmGetSeqVol`,
//! `_SsVmGetSeqLVol`, `_SsVmGetSeqRVol`.

use crate::state::{score, st};
use crate::vm_api::_SsVmVSetUp;

/// `_SsVmSetSeqVol` (`vm_seq.c`): apply the sequence master volumes to
/// every voice of the sequence.
pub unsafe fn _SsVmSetSeqVol(seq_sep_num: i16, voll: i16, volr: i16) {
    let score_struct = score(
        seq_sep_num as u8 as i16,
        ((seq_sep_num as i32 & 0xFF00) >> 8) as i16,
    );

    (*score_struct).m_voll = voll;
    (*score_struct).m_volr = volr;
    if voll as u16 >= 0x7F {
        (*score_struct).m_voll = 127;
    }
    if (*score_struct).m_volr as u16 >= 0x7F {
        (*score_struct).m_volr = 127;
    }
    let mut v5: i32 = 0;
    while (v5 as i16) < st()._SsVmMaxVoice as i16 {
        if (st()._snd_vmask as i32 & (1i32 << v5)) == 0 {
            let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v5 as usize);

            if voice_struct.m_seq_sep_no == seq_sep_num {
                let m_vab_id = voice_struct.m_vab_id;
                if m_vab_id == (*score_struct).m_vab_id as i8 as i16 {
                    _SsVmVSetUp(m_vab_id, voice_struct.m_fake_program);
                    let vag_attr_ptr = &*st()._svm_tn.add(
                        (16 * voice_struct.m_fake_program + voice_struct.m_tone) as usize,
                    );
                    let vol_factor = ((*st()._svm_vh).mvol as i32)
                        .wrapping_mul(0x3FFF)
                        .wrapping_mul(
                            (voice_struct.m_voll1 as i32)
                                .wrapping_mul(
                                    (*score_struct).m_vol[voice_struct.m_channel_idx as usize]
                                        as i32,
                                )
                                .wrapping_div(127),
                        )
                        .wrapping_div(0x3F01)
                        .wrapping_mul((*st()._svm_pg.add(voice_struct.m_prog as usize)).mvol as i32)
                        .wrapping_mul(vag_attr_ptr.vol as i32) as u32;
                    let mut voll_val = vol_factor / 0x3F01
                        * (*score_struct).m_voll as u16 as u32
                        / 0x7F;
                    let pan = vag_attr_ptr.pan as u32;
                    let mut volr_val = vol_factor / 0x3F01
                        * (*score_struct).m_volr as u16 as u32
                        / 0x7F;

                    if pan >= 0x40 {
                        voll_val = voll_val.wrapping_mul(127 - pan) / 0x3F;
                    } else {
                        volr_val = volr_val.wrapping_mul(pan) / 0x3F;
                    }
                    let mpan = (*st()._svm_pg.add(voice_struct.m_prog as usize)).mpan as u32;

                    if mpan >= 0x40 {
                        voll_val = ((voll_val as u16 as i32).wrapping_mul(127 - mpan as i32))
                            .wrapping_div(63) as u32;
                    } else {
                        let x = (volr_val as u16 as i32).wrapping_mul(mpan as i32);
                        // Magic-number signed division by 63, as emitted
                        // by gcc for the C expression.
                        volr_val = ((0x82082083u64.wrapping_mul(x as i64 as u64) >> 32)
                            as u32)
                            >> 5;
                    }
                    let m_pan = voice_struct.m_pan as u8 as u32;

                    if m_pan >= 0x40 {
                        voll_val = ((voll_val as u16 as i32).wrapping_mul(127 - m_pan as i32))
                            .wrapping_div(63) as u32;
                    } else {
                        let x = (volr_val as u16 as i32).wrapping_mul(m_pan as i32);
                        volr_val = ((0x82082083u64.wrapping_mul(x as i64 as u64) >> 32)
                            as u32)
                            >> 5;
                    }
                    if st()._svm_stereo_mono == 1 {
                        if (voll_val as u16) >= (volr_val as u16) {
                            volr_val = voll_val & 0xFFFF;
                        } else {
                            voll_val = volr_val & 0xFFFF;
                        }
                    }
                    let idx = v5 as usize;

                    st()._svm_sreg_dirty[idx] |= 3;
                    st()._svm_sreg_buf[idx].m_vol_left =
                        ((voll_val as u16 as u32).wrapping_mul(voll_val as u16 as u32) / 0x3FFF)
                            as i16;
                    st()._svm_sreg_buf[idx].m_vol_right =
                        (volr_val.wrapping_mul(volr_val) as i16 as i32 / 0x3FFF) as i16;
                }
            }
        }
        v5 += 1;
    }
}

/// `_SsVmGetSeqVol` (`vm_seq.c`).
pub unsafe fn _SsVmGetSeqVol(seq_sep_no: i16, voll_ptr: *mut i16, volr_ptr: *mut i16) {
    st()._svm_cur.m_seq_sep_no = seq_sep_no;
    let score_struct = score(
        seq_sep_no as u8 as i16,
        ((seq_sep_no as i32 & 0xFF00) >> 8) as i16,
    );

    *voll_ptr = (*score_struct).m_voll;
    *volr_ptr = (*score_struct).m_volr;
}

/// `_SsVmGetSeqLVol` (`vm_seq.c`).
pub unsafe fn _SsVmGetSeqLVol(seq_sep_no: i16) -> i32 {
    let score_struct = score(
        seq_sep_no as u8 as i16,
        ((seq_sep_no as i32 & 0xFF00) >> 8) as i16,
    );

    st()._svm_cur.m_seq_sep_no = seq_sep_no;
    (*score_struct).m_voll as i32
}

/// `_SsVmGetSeqRVol` (`vm_seq.c`).
pub unsafe fn _SsVmGetSeqRVol(seq_sep_no: i16) -> i32 {
    let score_struct = score(
        seq_sep_no as u8 as i16,
        ((seq_sep_no as i32 & 0xFF00) >> 8) as i16,
    );

    st()._svm_cur.m_seq_sep_no = seq_sep_no;
    (*score_struct).m_volr as i32
}

/// `_SsVmSetVol` (`vm_vol.c`): re-apply sequence/voice volumes after a
/// sequence volume change.
pub unsafe fn _SsVmSetVol(seq_sep_no: i16, vab_id: i16, prog: i16, mut voll: i16, volr: i16) -> i32 {
    let mut v7: i32 = 0;
    let mut volr_tmp = volr as u8;
    let score_struct = score(
        seq_sep_no as u8 as i16,
        ((seq_sep_no as i32 & 0xFF00) >> 8) as i16,
    );

    _SsVmVSetUp(vab_id, prog);
    st()._svm_cur.m_seq_sep_no = seq_sep_no;
    if volr == 0 {
        volr_tmp = 1;
    }
    if voll == 0 {
        voll = 1;
    }
    let mut v13: i32 = 0;
    while (v13 as i16) < st()._SsVmMaxVoice as i16 {
        if (st()._snd_vmask as i32 & (1i32 << v13)) == 0 {
            let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v13 as usize);

            if voice_struct.m_seq_sep_no == seq_sep_no
                && voice_struct.m_prog == prog
                && voice_struct.m_vab_id == vab_id
            {
                let ch = (*score_struct).m_channel_idx as usize;
                let v20 = (*score_struct).m_vol[ch] as i32;

                // Upstream condition kept as-is (it is always true for
                // voll != 0, which is guaranteed above).
                if (v20 != 0) || (v20 != (voll as u16 as i32)) {
                    let vag_attr_ptr = &*st()._svm_tn.add(
                        (16 * voice_struct.m_fake_program + voice_struct.m_tone) as usize,
                    );
                    let volcalc = (voice_struct.m_voll1 as i32)
                        .wrapping_mul(voll as u16 as i32)
                        .wrapping_div(127)
                        .wrapping_mul(0x3FFF)
                        .wrapping_mul((*st()._svm_vh).mvol as i32)
                        .wrapping_div(0x3F01)
                        .wrapping_mul((*st()._svm_pg.add(prog as usize)).mvol as i32)
                        .wrapping_mul(vag_attr_ptr.vol as i32) as u32;
                    let mut left_vol =
                        volcalc / 0x3F01 * (*score_struct).m_voll as u16 as u32 / 0x7F;
                    let pan = vag_attr_ptr.pan as u32;
                    let mut right_vol =
                        volcalc / 0x3F01 * (*score_struct).m_volr as u16 as u32 / 0x7F;

                    if pan >= 0x40 {
                        left_vol = left_vol.wrapping_mul(127 - pan) / 0x3F;
                    } else {
                        right_vol = right_vol.wrapping_mul(pan) / 0x3F;
                    }
                    let mpan = (*st()._svm_pg.add(voice_struct.m_prog as usize)).mpan as u32;

                    if mpan >= 0x40 {
                        left_vol = left_vol.wrapping_mul(127 - mpan) / 0x3F;
                    } else {
                        right_vol = right_vol
                            .wrapping_mul((*st()._svm_pg.add(voice_struct.m_prog as usize)).mpan as u32)
                            / 0x3F;
                    }
                    if volr_tmp >= 0x40 {
                        left_vol = left_vol.wrapping_mul(127 - volr_tmp as u32) / 0x3F;
                    } else {
                        right_vol = right_vol.wrapping_mul(volr_tmp as u32) / 0x3F;
                    }
                    let mut vol_selfmul = left_vol.wrapping_mul(left_vol);

                    if st()._svm_stereo_mono == 1 {
                        if left_vol >= right_vol {
                            right_vol = left_vol;
                        } else {
                            left_vol = right_vol;
                        }
                        vol_selfmul = left_vol.wrapping_mul(left_vol);
                    }
                    v7 += 1;
                    st()._svm_sreg_dirty[v13 as usize] |= 3;
                    st()._svm_sreg_buf[v13 as usize].m_vol_left =
                        (vol_selfmul / 0x3FFF) as i16;
                    st()._svm_sreg_buf[v13 as usize].m_vol_right =
                        (right_vol.wrapping_mul(right_vol) / 0x3FFF) as i16;
                }
                if v20 != 0 {
                    (*score_struct).m_vol[ch] = 1;
                }
            }
        }
        v13 += 1;
    }
    v7
}
