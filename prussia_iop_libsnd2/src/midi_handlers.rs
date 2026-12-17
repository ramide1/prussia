//! MIDI event handlers (`midibend.c`, `midicc.c`, `midimeta.c`,
//! `midinote.c`, `midiprog.c`).

use crate::key::{_SsVmKeyOff, _SsVmKeyOn};
use crate::pb::_SsVmPitchBend;
use crate::seq::_SsReadDeltaValue;
use crate::state::{score, st};
use crate::types::{
    CC_DATAENTRY, CC_DAMPER, CC_EXPRESSION, CC_EXTERNAL, CC_MAINVOL, CC_NRPN1, CC_NRPN2,
    CC_PANPOT, CC_RESETALL, CC_RPN1, CC_RPN2,
};

/// `_SsSetPitchBend` (`midibend.c`).
pub unsafe extern "C" fn _SsSetPitchBend(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);
    let midi_byte = *(*score_struct).m_seq_ptr;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    _SsVmPitchBend(
        (sep_no as i32 | ((seq_no << 8) as u16 as i32)) as i16,
        (*score_struct).m_vab_id as i8 as i32,
        (*score_struct).m_programs[(*score_struct).m_channel_idx as usize] as u8 as i32,
        midi_byte as i16,
    );
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsNoteOn` (`midinote.c`).
pub unsafe extern "C" fn _SsNoteOn(sep_no: i16, seq_no: i16, note: u8, vollr: u8) {
    let score_struct = score(sep_no, seq_no);
    let m_channel_idx = (*score_struct).m_channel_idx as usize;
    let seq_sep = sep_no as i32 | ((seq_no << 8) as u16 as i32);

    if vollr == 0 {
        _SsVmKeyOff(
            seq_sep,
            (*score_struct).m_vab_id as i8 as i16,
            (*score_struct).m_programs[m_channel_idx] as u8 as i16,
            note as i16,
        );
    } else if (((*score_struct).m_channel_mute as i32 >> m_channel_idx) & 1) == 0 {
        _SsVmKeyOn(
            seq_sep,
            (*score_struct).m_vab_id as i8 as i16,
            (*score_struct).m_programs[m_channel_idx] as u8 as i16,
            note as i16,
            vollr as i16,
            (*score_struct).m_panpot[m_channel_idx] as u8 as i16,
        );
    }
}

/// `_SsSetProgramChange` (`midiprog.c`).
pub unsafe extern "C" fn _SsSetProgramChange(sep_no: i16, seq_no: i16, prog: u8) {
    let score_struct = score(sep_no, seq_no);
    let ch = (*score_struct).m_channel_idx as usize;

    (*score_struct).m_programs[ch] = prog as i8;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsGetMetaEvent` (`midimeta.c`): tempo meta event.
pub unsafe extern "C" fn _SsGetMetaEvent(sep_no: i16, seq_no: i16, meta_event: u8) {
    let _ = meta_event;
    let score_struct = score(sep_no, seq_no);
    let v4 = *(*score_struct).m_seq_ptr;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let v6 = *(*score_struct).m_seq_ptr;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let tempo_raw = ((v4 as i32) << 16) | ((v6 as i32) << 8) | *(*score_struct).m_seq_ptr as i32;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    // Upstream divides directly and would trap on a zero tempo.
    let v7 = if tempo_raw != 0 {
        60_000_000 / tempo_raw
    } else {
        0
    };
    let v8 = ((*score_struct).m_resolution_of_quarter_note as i32)
        .wrapping_mul(v7) as u32;
    let v9 = st().VBLANK_MINUS;
    let v10 = 16i32.wrapping_mul(v9);

    (*score_struct).m_unk94 = v7;
    let v11 = (4i32.wrapping_mul(v10.wrapping_sub(v9))) as u32;

    if 10u32.wrapping_mul(v8) < v11 {
        // Upstream traps when v8 is zero.
        if v8 != 0 {
            let v13 = (600u32.wrapping_mul(v9 as u32)) / v8;

            (*score_struct).m_unk52 = v13 as i16;
            (*score_struct).m_unk54 = v13 as i16;
        }
    } else {
        // Upstream traps when v11 is zero.
        if v11 != 0 {
            let num = 10u32
                .wrapping_mul((*score_struct).m_resolution_of_quarter_note as u32)
                .wrapping_mul((*score_struct).m_unk94 as u32);
            let v15 = num / v11;
            let v16 = num % v11;

            (*score_struct).m_unk52 = -1;
            (*score_struct).m_unk54 = v15 as i16;
            if (2i32.wrapping_mul(v10.wrapping_sub(v9)) as u32) < v16 {
                (*score_struct).m_unk54 = (v15 + 1) as i16;
            }
        }
    }
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsSetControlChange` (`midicc.c`).
pub unsafe extern "C" fn _SsSetControlChange(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let control_value_tmp = *(*score_struct).m_seq_ptr;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let mut dispatched = true;
    match control_value {
        0 => {
            (*score_struct).m_vab_id = control_value_tmp;
            dispatched = false;
        }
        6 => call_control(CC_DATAENTRY, sep_no, seq_no, control_value_tmp),
        7 => call_control(CC_MAINVOL, sep_no, seq_no, control_value_tmp),
        10 => call_control(CC_PANPOT, sep_no, seq_no, control_value_tmp),
        11 => call_control(CC_EXPRESSION, sep_no, seq_no, control_value_tmp),
        64 => call_control(CC_DAMPER, sep_no, seq_no, control_value_tmp),
        91 => call_control(CC_EXTERNAL, sep_no, seq_no, control_value_tmp),
        98 => call_control(CC_NRPN1, sep_no, seq_no, control_value_tmp),
        99 => call_control(CC_NRPN2, sep_no, seq_no, control_value_tmp),
        100 => call_control(CC_RPN1, sep_no, seq_no, control_value_tmp),
        101 => call_control(CC_RPN2, sep_no, seq_no, control_value_tmp),
        121 => call_control(CC_RESETALL, sep_no, seq_no, control_value_tmp),
        _ => dispatched = false,
    }
    if dispatched {
        return;
    }
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// Call one slot of the MIDI control-change dispatch table.
unsafe fn call_control(idx: usize, sep_no: i16, seq_no: i16, value: u8) {
    if let Some(f) = st().SsFCALL.control[idx] {
        f(sep_no, seq_no, value);
    }
}
