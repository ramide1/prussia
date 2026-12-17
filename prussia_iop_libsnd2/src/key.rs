//! Key on/off entry points (`vm_key.c`): `_SsVmKeyOn`, `_SsVmKeyOff`,
//! `_SsVmSeKeyOn`, `_SsVmSeKeyOff`, `KeyOnCheck`.

use crate::noise::vmNoiseOn;
use crate::nowon::_SsVmKeyOnNow;
use crate::pitch::note2pitch;
use crate::stav::_SsVmSelectToneAndVag;
use crate::state::{score, st};
use crate::vm::{_SsVmAlloc, _SsVmDoAllocate, _SsVmKeyOffNow};
use crate::vm_api::{_SsVmVSetUp, vmNoiseOff};

/// `_SsVmKeyOn` (`vm_key.c`): key on a note, returning the voice mask.
pub unsafe fn _SsVmKeyOn(
    seq_sep_no: i32,
    vab_id: i16,
    prog: i16,
    note: i16,
    voll: i16,
    unknown27: i16,
) -> i32 {
    let score_struct = if seq_sep_no != 33 {
        Some(score(
            seq_sep_no as u8 as i16,
            ((seq_sep_no & 0xFF00) >> 8) as i16,
        ))
    } else {
        None
    };
    let mut on_keys_mask_1: i32 = 0;

    if _SsVmVSetUp(vab_id, prog) != 0 {
        return -1;
    }
    st()._svm_cur.m_seq_sep_no = seq_sep_no as i16;
    st()._svm_cur.m_note = note as i8;
    st()._svm_cur.m_fine = 0;
    if let Some(s) = score_struct {
        let ch = (*s).m_channel_idx as usize;
        st()._svm_cur.m_voll =
            ((voll as u16 as i32).wrapping_mul((*s).m_vol[ch] as i32) / 127) as i8;
    } else {
        st()._svm_cur.m_voll = voll as i8;
    }
    st()._svm_cur.m_unk05 = unknown27 as i8;
    let prog_attr_ptr = st()._svm_pg.add(prog as usize);

    st()._svm_cur.m_mvol = (*prog_attr_ptr).mvol as i8;
    st()._svm_cur.m_mpan = (*prog_attr_ptr).mpan as i8;
    st()._svm_cur.m_sep_sep_no_tonecount = (*prog_attr_ptr).tones as i8;
    if st()._svm_cur.m_fake_program as i32 >= (*st()._svm_vh).ps as i32 {
        return -1;
    }
    if voll == 0 {
        return _SsVmKeyOff(seq_sep_no, vab_id, prog, note);
    }
    let mut vag_nums = [0u8; 128];
    let mut vag_index_nums = [0u8; 128];
    let selected_vag_count = _SsVmSelectToneAndVag(
        vag_index_nums.as_mut_ptr(),
        vag_nums.as_mut_ptr(),
    ) as u8;

    let mut v16: i32 = 0;
    while (v16 as u8) < selected_vag_count {
        st()._svm_cur.m_vag_idx2 = vag_nums[v16 as usize] as i16;
        st()._svm_cur.m_tone = vag_index_nums[v16 as usize] as i8;
        let vag_attr_ptr = &*st()._svm_tn.add(
            (st()._svm_cur.m_tone as i32 + 16 * st()._svm_cur.m_fake_program as i32) as u16
                as usize,
        );

        st()._svm_cur.m_prior = vag_attr_ptr.prior as i8;
        st()._svm_cur.m_vol = vag_attr_ptr.vol as i8;
        st()._svm_cur.m_pan = vag_attr_ptr.pan as i8;
        st()._svm_cur.m_centre = vag_attr_ptr.center as i8;
        st()._svm_cur.m_shift = vag_attr_ptr.shift;
        st()._svm_cur.m_mode = vag_attr_ptr.mode as i8;
        st()._svm_cur.m_voice_idx = _SsVmAlloc() as u8 as i16;
        if st()._svm_cur.m_voice_idx >= st()._SsVmMaxVoice as i16 {
            on_keys_mask_1 = -1;
        } else {
            let voice_idx = st()._svm_cur.m_voice_idx as usize;
            let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(voice_idx);

            voice_struct.m_unk1d = 1;
            voice_struct.m_unk02 = 0;
            voice_struct.m_seq_sep_no = seq_sep_no as i16;
            voice_struct.m_vab_id = st()._svm_cur.m_vab_id as i16;
            voice_struct.m_fake_program = st()._svm_cur.m_fake_program as i16;
            voice_struct.m_prog = prog;
            if let Some(s) = score_struct {
                voice_struct.m_voll1 = voll;
                voice_struct.m_channel_idx = (*s).m_channel_idx as i16;
            }
            voice_struct.m_pan = unknown27 as i8;
            voice_struct.m_voll2 = st()._svm_cur.m_voll as i16;
            voice_struct.m_tone = st()._svm_cur.m_tone as i16;
            voice_struct.m_note = note;
            voice_struct.m_priority = st()._svm_cur.m_prior as i16;
            voice_struct.m_vag_idx = st()._svm_cur.m_vag_idx2;
            _SsVmDoAllocate();
            if st()._svm_cur.m_vag_idx2 == 255 {
                vmNoiseOn(st()._svm_cur.m_voice_idx as u8);
            } else {
                _SsVmKeyOnNow(selected_vag_count as i16, note2pitch());
            }
            on_keys_mask_1 |= 1 << (st()._svm_cur.m_voice_idx & 0xFF);
        }
        v16 += 1;
    }
    on_keys_mask_1
}

/// `_SsVmKeyOff` (`vm_key.c`): key off every voice matching a
/// sequence/VAB/program/note tuple, returning how many matched.
pub unsafe fn _SsVmKeyOff(seq_sep_no: i32, vab_id: i16, prog: i16, note: i16) -> i32 {
    let mut v5: i32 = 0;
    let mut v4: i32 = 0;

    while (v4 as u8) < st()._SsVmMaxVoice {
        let voice_struct = st()._svm_voice[v4 as usize];

        if !((st()._snd_vmask as i32 & (1i32 << v4)) != 0
            || voice_struct.m_note != note
            || voice_struct.m_prog != prog
            || voice_struct.m_seq_sep_no != seq_sep_no as i16
            || voice_struct.m_vab_id != vab_id)
        {
            v5 += 1;
            if voice_struct.m_vag_idx == 255 {
                vmNoiseOff(v4 as u8);
            } else {
                st()._svm_cur.m_voice_idx = v4 as i16;
                _SsVmKeyOffNow();
            }
        }
        v4 += 1;
    }
    v5
}

/// `_SsVmSeKeyOn` (`vm_key.c`).
pub unsafe fn _SsVmSeKeyOn(
    vab_id: i16,
    prog: i16,
    note: u16,
    pitch: i32,
    voll: u16,
    volr: u16,
) -> i32 {
    let _ = pitch;
    let unknown27: i16;
    let voll_;

    if voll == volr {
        unknown27 = 64;
        voll_ = voll;
    } else if volr >= voll {
        voll_ = volr;
        unknown27 = (127 - ((voll as i32) << 6) / volr as i32) as i16;
    } else {
        voll_ = voll;
        unknown27 = (((volr as i32) << 6) / voll as i32) as i16;
    }
    _SsVmKeyOn(33, vab_id, prog, note as i16, voll_ as i16, unknown27)
}

/// `_SsVmSeKeyOff` (`vm_key.c`).
pub unsafe fn _SsVmSeKeyOff(vab_id: i16, prog: i16, note: i16) -> i32 {
    _SsVmKeyOff(33, vab_id, prog, note)
}

/// `KeyOnCheck` (`vm_key.c`): upstream no-op.
pub fn KeyOnCheck() {}
