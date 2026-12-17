//! MIDI stream processing: `_SsSeqPlay`, `_SsSeqGetEof` and
//! `_SsGetSeqData` (`midiread.c`), `_SsSndNextSep` (`next.c`).

use crate::seq::_SsReadDeltaValue;
use crate::state::{score, st};
use crate::types::{SSPLAY_INFINITY, SSPLAY_PAUSE};
use crate::vm::_SsVmSeqKeyOff;

/// `_SsSeqPlay` (`midiread.c`): advance the sequence by one tick.
pub unsafe fn _SsSeqPlay(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);
    let m_unk54 = (*score_struct).m_unk54 as i32;
    let m_delta_value = (*score_struct).m_delta_value;
    let diff1 = m_delta_value.wrapping_sub(m_unk54);

    if diff1 <= 0 {
        let mut v11 = (*score_struct).m_delta_value;
        if m_unk54 < m_delta_value {
            return;
        }
        let mut v10;
        loop {
            let mut v14;
            loop {
                _SsGetSeqData(sep_no, seq_no);
                v14 = (*score_struct).m_delta_value;
                if v14 != 0 {
                    break;
                }
            }
            let v15 = (*score_struct).m_unk54 as i32;
            v11 = v11.wrapping_add(v14);
            v10 = v11.wrapping_sub(v15);
            if v11 >= v15 {
                break;
            }
        }
        (*score_struct).m_delta_value = v10;
    } else {
        if (*score_struct).m_unk52 > 0 {
            (*score_struct).m_unk52 -= 1;
            return;
        }
        if (*score_struct).m_unk52 != 0 {
            (*score_struct).m_delta_value = diff1;
            return;
        }
        (*score_struct).m_unk52 = (*score_struct).m_unk54;
        (*score_struct).m_delta_value -= 1;
    }
}

/// `_SsSeqGetEof` (`midiread.c`): end-of-sequence handling.
pub unsafe fn _SsSeqGetEof(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);
    let m_l_count = (*score_struct).m_l_count as i32;

    (*score_struct).m_unk21 += 1;
    if m_l_count != SSPLAY_INFINITY {
        if (*score_struct).m_unk21 as i32 >= m_l_count {
            (*score_struct).m_flags &= !1;
            (*score_struct).m_flags &= !8;
            (*score_struct).m_flags &= !2;
            (*score_struct).m_flags |= 0x200;
            (*score_struct).m_flags |= 4;
            (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
            if ((*score_struct).m_flags & 0x400) != 0 {
                (*score_struct).m_unk08 = (*score_struct).m_unk0C;
            } else {
                (*score_struct).m_unk08 = (*score_struct).m_unk04;
            }
            if (*score_struct).m_next_sep != -1 {
                (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
                _SsSndNextSep(
                    (*score_struct).m_next_sep as i16,
                    (*score_struct).m_next_seq as i16,
                );
                _SsVmSeqKeyOff(sep_no | (seq_no << 8));
            }
            _SsVmSeqKeyOff(sep_no | (seq_no << 8));
            (*score_struct).m_delta_value = (*score_struct).m_unk54 as i32;
        } else {
            (*score_struct).m_unk88 = 0;
            (*score_struct).m_unk1C = 0;
            (*score_struct).m_delta_value = 0;
            let m_unk04 = if ((*score_struct).m_flags & 0x400) != 0 {
                (*score_struct).m_unk0C
            } else {
                (*score_struct).m_unk04
            };
            (*score_struct).m_seq_ptr = m_unk04;
            (*score_struct).m_unk08 = m_unk04;
        }
    } else {
        (*score_struct).m_unk88 = 0;
        (*score_struct).m_unk1C = 0;
        (*score_struct).m_delta_value = 0;
        if ((*score_struct).m_flags & 0x400) != 0 {
            (*score_struct).m_seq_ptr = (*score_struct).m_unk0C;
        } else {
            (*score_struct).m_seq_ptr = (*score_struct).m_unk04;
        }
    }
}

/// `_SsGetSeqData` (`midiread.c`): decode and dispatch one MIDI event.
pub unsafe fn _SsGetSeqData(sep_no: i16, seq_no: i16) -> i32 {
    let score_struct = score(sep_no, seq_no);

    let midi_byte = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    if ((*score_struct).m_flags & 0x401) == 0x401
        && (*score_struct).m_seq_ptr == (*score_struct).m_unk10.add(1)
    {
        _SsSeqGetEof(sep_no, seq_no);
        return -1;
    }
    if (midi_byte & 0x80) != 0 {
        (*score_struct).m_channel_idx = midi_byte & 0xF;
        match midi_byte & 0xF0 {
            0x90 => {
                (*score_struct).m_running_status = 0x90;
                let midi_byte_next_1 = *(*score_struct).m_seq_ptr;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                let midi_byte_1 = *(*score_struct).m_seq_ptr;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
                if let Some(f) = st().SsFCALL.noteon {
                    f(sep_no, seq_no, midi_byte_next_1, midi_byte_1);
                }
            }
            0xB0 => {
                (*score_struct).m_running_status = 0xB0;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                if let Some(f) = st().SsFCALL.control[0] {
                    // CC_NUMBER
                    f(sep_no, seq_no, midi_byte);
                }
            }
            0xC0 => {
                (*score_struct).m_running_status = 0xC0;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                if let Some(f) = st().SsFCALL.programchange {
                    f(sep_no, seq_no, midi_byte);
                }
            }
            0xE0 => {
                (*score_struct).m_running_status = 0xE0;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                if let Some(f) = st().SsFCALL.pitchbend {
                    f(sep_no, seq_no);
                }
            }
            0xF0 => {
                (*score_struct).m_running_status = 0xFF;
                let midi_byte_2 = *(*score_struct).m_seq_ptr;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                if midi_byte_2 == 0x2F {
                    _SsSeqGetEof(sep_no, seq_no);
                    return 1;
                }
                if let Some(f) = st().SsFCALL.metaevent {
                    f(sep_no, seq_no, midi_byte);
                }
            }
            _ => {}
        }
    } else {
        match (*score_struct).m_running_status {
            0x90 => {
                let midi_byte_3 = *(*score_struct).m_seq_ptr;
                (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
                (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
                if let Some(f) = st().SsFCALL.noteon {
                    f(sep_no, seq_no, midi_byte, midi_byte_3);
                }
            }
            0xB0 => {
                if let Some(f) = st().SsFCALL.control[0] {
                    f(sep_no, seq_no, midi_byte);
                }
            }
            0xC0 => {
                if let Some(f) = st().SsFCALL.programchange {
                    f(sep_no, seq_no, midi_byte);
                }
            }
            0xE0 => {
                if let Some(f) = st().SsFCALL.pitchbend {
                    f(sep_no, seq_no);
                }
            }
            0xFF => {
                if midi_byte == 0x2F {
                    _SsSeqGetEof(sep_no, seq_no);
                    return 1;
                }
                if let Some(f) = st().SsFCALL.metaevent {
                    f(sep_no, seq_no, midi_byte);
                }
            }
            _ => {}
        }
    }
    0
}

/// `_SsSndNextSep` (`next.c`): rewind a sequence to its start.
pub unsafe fn _SsSndNextSep(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_l_count = 1;
    (*score_struct).m_unk21 = 0;
    (*score_struct).m_flags &= !0x100;
    (*score_struct).m_flags &= !8;
    (*score_struct).m_flags &= !2;
    (*score_struct).m_flags &= !4;
    (*score_struct).m_flags &= !0x200;
    (*score_struct).m_play_mode = crate::types::SSPLAY_PLAY as i8;
    (*score_struct).m_seq_ptr = (*score_struct).m_unk04;
    (*score_struct).m_flags |= 1;
}
