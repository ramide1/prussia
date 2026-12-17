//! Sequencer pitch bend (`vm_spb.c`): `SePitchBend`.

use crate::pitch::note2pitch2;
use crate::state::st;

/// `SePitchBend` (`vm_spb.c`): bend one voice by `arg1` (-127..127).
pub unsafe fn SePitchBend(vc: u8, arg1: i16) {
    if vc >= 0x18 {
        return;
    }
    let voice_struct = &*st()._svm_voice.as_ptr().add(vc as usize);

    st()._svm_cur.m_fake_program = voice_struct.m_fake_program as i8;
    let v8 = voice_struct.m_tone as i8;

    st()._svm_cur.m_voice_idx = vc as i16;
    st()._svm_cur.m_tone = v8;
    let tone = v8 as i32 + (st()._svm_cur.m_fake_program as u8 as i32) * 16;
    let note: i32;
    let pbend: i32;
    if arg1 < 0 {
        let v13 = arg1 as i32 * (*st()._svm_tn.add(tone as usize)).pbmin as i32;

        pbend = v13 / 127 + 127;
        note = voice_struct.m_note as i32 + v13 / 127 - 1;
    } else {
        let v10 = arg1 as i32 * (*st()._svm_tn.add(tone as usize)).pbmax as i32;

        note = voice_struct.m_note as i32 + v10 / 127;
        pbend = v10 % 127;
    }
    st()._svm_sreg_buf[vc as usize].m_pitch = note2pitch2(note as i16, pbend as i16);
    st()._svm_sreg_dirty[vc as usize] |= 4;
}
