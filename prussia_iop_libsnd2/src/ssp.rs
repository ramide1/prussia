//! Sequencer skipping (`ssp.c`): `SsSeqSkip`.

use crate::dmy::dmy_nothing1;
use crate::midi::_SsGetSeqData;
use crate::state::{score, st};
use crate::types::{
    SSSKIP_BAR, SSSKIP_NOTE4, SSSKIP_NOTE8, SSSKIP_TICK,
};

/// `SsSeqSkip` (`ssp.c`): fast-forward a sequence by ticks/notes/bars.
pub unsafe fn SsSeqSkip(sep_no: i16, seq_no: i16, unit: i8, count: i16) -> i32 {
    let mut m_unk54: i32 = 0;
    let mut v5: i32 = 0;
    let score_struct = score(sep_no, seq_no);

    if count < 0 {
        return -1;
    }
    if count == 0 {
        return 0;
    }
    let noteon = st().SsFCALL.noteon;
    let m_unk04 = (*score_struct).m_unk04;

    st()._snd_ev_flag = 1;
    (*score_struct).m_seq_ptr = m_unk04;
    st().SsFCALL.noteon = Some(dmy_nothing1);
    match unit as i32 {
        SSSKIP_TICK => m_unk54 = (*score_struct).m_unk54 as i32 * count as i32,
        SSSKIP_NOTE4 => {
            m_unk54 = count as i32 * 10 * (*score_struct).m_resolution_of_quarter_note as i32
        }
        SSSKIP_NOTE8 => {
            m_unk54 = count as i32 * 5 * (*score_struct).m_resolution_of_quarter_note as i32
        }
        SSSKIP_BAR => {
            let m_rhythm_d = (*score_struct).m_rhythm_d as i32;

            if m_rhythm_d == 2 {
                m_unk54 = (*score_struct).m_rhythm_n as i32
                    * count as i32
                    * 10
                    * (*score_struct).m_resolution_of_quarter_note as i32;
            } else {
                let v15 = count as i32 * 10 * (*score_struct).m_resolution_of_quarter_note as i32;
                // MIPS `sllv` only looks at the low 5 bits of the shift
                // amount, which `wrapping_shl` reproduces; the divisor is
                // never zero.
                let divisor = 1i32.wrapping_shl(m_rhythm_d as u32);

                m_unk54 = v15
                    .wrapping_div(divisor)
                    .wrapping_mul((*score_struct).m_rhythm_n as i32);
            }
        }
        _ => {}
    }
    loop {
        loop {
            if _SsGetSeqData(sep_no, seq_no) == 1 {
                m_unk54 = (*score_struct).m_unk54 as i32;
                let m_unk84 = (*score_struct).m_unk84;
                let v19 = (*score_struct).m_unk04;

                v5 = -1;
                (*score_struct).m_unk10 = core::ptr::null_mut();
                (*score_struct).m_delta_value = m_unk84;
                (*score_struct).m_seq_ptr = v19;
                (*score_struct).m_unk0C = v19;
                break;
            }
            if (*score_struct).m_delta_value != 0 {
                break;
            }
        }
        m_unk54 = m_unk54.wrapping_sub((*score_struct).m_delta_value);
        if !(((*score_struct).m_unk54 as i32) < m_unk54) {
            break;
        }
    }
    st().SsFCALL.noteon = noteon;
    st()._snd_ev_flag = 0;
    v5
}
