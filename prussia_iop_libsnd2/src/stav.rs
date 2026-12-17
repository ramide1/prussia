//! Tone/VAG selection (`vm_stav.c`): `_SsVmSelectToneAndVag`.

use crate::state::st;

/// `_SsVmSelectToneAndVag` (`vm_stav.c`): collect the tones of the
/// current program whose key range contains the current note.
pub unsafe fn _SsVmSelectToneAndVag(vag_attr_idx_ptr: *mut u8, vag_nums_ptr: *mut u8) -> i16 {
    let mut idx: u8 = 0;
    let mut v4: i32 = 0;

    while (v4 as i8) < st()._svm_cur.m_sep_sep_no_tonecount {
        let v6 = &*st()
            ._svm_tn
            .add((16 * st()._svm_cur.m_fake_program as i32 + v4) as usize);
        if (st()._svm_cur.m_note as i32) >= v6.min as i32 {
            if v6.max as i32 >= st()._svm_cur.m_note as i32 {
                *vag_nums_ptr.add(idx as usize) = v6.vag as u8;
                *vag_attr_idx_ptr.add(idx as usize) = v4 as u8;
                idx = idx.wrapping_add(1);
            }
        }
        v4 += 1;
    }
    idx as i16
}
