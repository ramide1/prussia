//! Sequence initialisation: `_SsInitSoundSeq` (`seqinit.c`) and
//! `_SsReadDeltaValue` (`miditime.c`).

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;

use crate::state::{score, st};

/// `_SsInitSoundSeq` (`seqinit.c`): parse SEQ headers and initialise the
/// sequence slot. Returns 0 on success, -1 for a non-SEQ file.
pub unsafe fn _SsInitSoundSeq(seq_no: i16, vab_id: i16, addr: *mut u8) -> i16 {
    let score_struct = score(seq_no, 0);

    (*score_struct).m_vab_id = vab_id as u8;
    (*score_struct).m_resolution_of_quarter_note = 0;
    (*score_struct).m_unk18 = 0;
    (*score_struct).m_unk19 = 0;
    (*score_struct).m_unk1E = 0;
    (*score_struct).m_fn_idx = 0;
    (*score_struct).m_unk1B = 0;
    (*score_struct).m_unk1F = 0;
    (*score_struct).m_channel_idx = 0;
    (*score_struct).m_unk84 = 0;
    (*score_struct).m_unk88 = 0;
    (*score_struct).m_tempo = 0;
    (*score_struct).m_unk56 = 0;
    (*score_struct).m_l_count = 1;
    (*score_struct).m_unk21 = 0;
    (*score_struct).m_play_mode = crate::types::SSPLAY_PAUSE as i8;
    (*score_struct).m_delta_value = 0;
    (*score_struct).m_unk1C = 0;
    (*score_struct).m_unk1D = 0;
    (*score_struct).m_unk15 = 0;
    (*score_struct).m_running_status = 0;
    (*score_struct).m_channel_mute = 0;
    (*score_struct).m_rhythm_n = 0;
    (*score_struct).m_rhythm_d = 0;
    let mut v4 = 0;
    while v4 < 16 {
        (*score_struct).m_programs[v4 as usize] = v4 as i8;
        (*score_struct).m_panpot[v4 as usize] = 64;
        (*score_struct).m_vol[v4 as usize] = 127;
        v4 += 1;
    }
    (*score_struct).m_unk52 = 1;
    (*score_struct).m_seq_ptr = addr;
    let v8 = *addr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(7);
    if v8 != 83 && v8 != 112 {
        let mut c = IopConsole::new();
        let _ = c.write_str("This is an old SEQ Data Format.\n");
        return 0;
    }
    let v9 = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    if v9 != 1 {
        let mut c = IopConsole::new();
        let _ = c.write_str("This is not SEQ Data.\n");
        return -1;
    }
    let v11 = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let v12 = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    (*score_struct).m_resolution_of_quarter_note = (v12 as i16) | ((v11 as i16) << 8);
    let v13 = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let v14 = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let divisor = ((v13 as u32) << 16) | ((v14 as u32) << 8) | *(*score_struct).m_seq_ptr as u32;
    // Upstream divides by this byte triplet directly (a zero would fault).
    let tempo = if divisor != 0 {
        60000000 / divisor
    } else {
        0
    };
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    (*score_struct).m_tempo = tempo as i32;
    (*score_struct).m_unk94 = (*score_struct).m_tempo;
    (*score_struct).m_rhythm_n = *(*score_struct).m_seq_ptr as i8;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    (*score_struct).m_rhythm_d = *(*score_struct).m_seq_ptr as i8;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    let delta_value = _SsReadDeltaValue(seq_no, 0);
    let v20: u32 = ((*score_struct).m_resolution_of_quarter_note as u32)
        .wrapping_mul((*score_struct).m_tempo as u32);
    (*score_struct).m_unk84 = delta_value;
    (*score_struct).m_delta_value = delta_value;
    (*score_struct).m_unk10 = core::ptr::null_mut();
    (*score_struct).m_unk08 = (*score_struct).m_seq_ptr;
    (*score_struct).m_unk04 = (*score_struct).m_seq_ptr;
    (*score_struct).m_unk0C = (*score_struct).m_seq_ptr;
    let tmp1 = st().VBLANK_MINUS;
    let tmp2 = 60u32.wrapping_mul(tmp1 as u32);
    if 10u32.wrapping_mul(v20) < tmp2 {
        let v25 = if v20 != 0 {
            600u32.wrapping_mul(tmp1 as u32) / v20
        } else {
            // Upstream __builtin_trap()s on a zero resolution.
            0
        };
        (*score_struct).m_unk52 = v25 as i16;
        (*score_struct).m_unk54 = v25 as i16;
    } else {
        let num = 10u32
            .wrapping_mul((*score_struct).m_resolution_of_quarter_note as u32)
            .wrapping_mul((*score_struct).m_tempo as u32);
        // tmp2 is 60 * VBLANK_MINUS; a zero would fault upstream.
        let (v27, v28) = if tmp2 != 0 {
            (num / tmp2, num % tmp2)
        } else {
            (0, 0)
        };
        (*score_struct).m_unk52 = -1;
        (*score_struct).m_unk54 = v27 as i16;
        if 30u32.wrapping_mul(tmp1 as u32) < v28 {
            (*score_struct).m_unk54 = (v27 + 1) as i16;
        }
    }
    (*score_struct).m_unk56 = (*score_struct).m_unk54;
    0
}

/// `_SsReadDeltaValue` (`miditime.c`): decode a MIDI variable-length delta
/// value and accumulate it in the sequence's running total.
pub unsafe fn _SsReadDeltaValue(sep_no: i16, seq_no: i16) -> i32 {
    let score_struct = score(sep_no, seq_no);

    let mut delta_value = *(*score_struct).m_seq_ptr as i32;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    if delta_value == 0 {
        return 0;
    }
    if (delta_value & 0x80) != 0 {
        delta_value &= !0x80;
        loop {
            let next_byte = *(*score_struct).m_seq_ptr as i8;
            (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
            delta_value = (delta_value << 7) + (next_byte as i32 & 0x7F);
            if (next_byte as i32 & 0x80) == 0 {
                break;
            }
        }
    }
    let dv_mul4 = 4i32.wrapping_mul(delta_value);
    let result = 2i32.wrapping_mul(dv_mul4.wrapping_add(delta_value));
    (*score_struct).m_unk88 = (*score_struct).m_unk88.wrapping_add(result);
    result
}
