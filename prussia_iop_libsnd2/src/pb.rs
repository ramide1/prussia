//! Pitch bend (`vm_pb.c`): `_SsVmPBVoice` and `_SsVmPitchBend`.

use crate::pitch::note2pitch2;
use crate::state::st;
use crate::vm_api::_SsVmVSetUp;

/// `_SsVmPBVoice` (`vm_pb.c`): apply a bend to one voice, returning 1 when
/// the voice matched the sequence/VAB/program.
pub unsafe fn _SsVmPBVoice(
    vc: i16,
    seq_sep_num: i16,
    vab_id: i16,
    prog: i16,
    pitch: i16,
) -> i32 {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    if voice_struct.m_seq_sep_no != seq_sep_num
        || voice_struct.m_vab_id != vab_id
        || voice_struct.m_prog != prog
    {
        return 0;
    }
    let pitch_converted = pitch.wrapping_sub(64);
    let mut bend_min = voice_struct.m_note as u16 as i32;
    let bend_max: i32;
    let tn_idx =
        (voice_struct.m_tone as i32 + 16 * st()._svm_cur.m_fake_program as i32) as u16 as usize;

    if pitch_converted <= 0 {
        if pitch_converted >= 0 {
            bend_max = 0;
        } else {
            let pbmin_tmp = pitch_converted as i32 * (*st()._svm_tn.add(tn_idx)).pbmin as i32;

            bend_min = bend_min + pbmin_tmp / 64 - 1;
            bend_max = 2 * (pbmin_tmp % 64) + 127;
        }
    } else {
        let pbmax_tmp = pitch_converted as i32 * (*st()._svm_tn.add(tn_idx)).pbmax as i32;

        bend_min += pbmax_tmp / 63;
        bend_max = 2 * (pbmax_tmp % 63);
    }
    st()._svm_cur.m_voice_idx = vc;
    st()._svm_cur.m_tone = voice_struct.m_tone as i8;
    let idx = vc as usize;

    st()._svm_sreg_buf[idx].m_pitch = note2pitch2(bend_min as i16, bend_max as i16);
    st()._svm_sreg_dirty[idx] |= 4;
    1
}

/// `_SsVmPitchBend` (`vm_pb.c`): apply a bend to every voice of a
/// sequence, returning how many voices matched.
pub unsafe fn _SsVmPitchBend(seq_sep_no: i16, vab_id: i32, prog: i32, pitch: i16) -> i32 {
    _SsVmVSetUp(vab_id as i16, prog as i16);
    st()._svm_cur.m_seq_sep_no = seq_sep_no;
    let mut voice_offs_tmp: i32 = 0;
    let mut voice_i_tmp: i32 = 0;

    while (voice_i_tmp as i16) < st()._SsVmMaxVoice as i16 {
        voice_offs_tmp += _SsVmPBVoice(
            voice_i_tmp as i16,
            seq_sep_no,
            vab_id as i16,
            prog as i16,
            pitch,
        ) as i16 as i32;
        voice_i_tmp += 1;
    }
    voice_offs_tmp
}
