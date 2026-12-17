//! Separator (SEP) sequence initialisation (`sepinit.c`):
//! `_SsInitSoundSep`.

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;

use crate::seq::_SsReadDeltaValue;
use crate::state::{score, st};
use crate::types::SSPLAY_PAUSE;

/// `_SsInitSoundSep` (`sepinit.c`): parse one SEP sequence and return its
/// byte size (or -1 on error).
pub unsafe fn _SsInitSoundSep(sep_no: i16, seq_no: i32, vab_id: u8, addr: *mut u8) -> i32 {
    let mut v5: i32 = 0;
    let score_struct = score(sep_no, seq_no as i16);

    (*score_struct).m_l_count = 1;
    (*score_struct).m_unk15 = 0;
    (*score_struct).m_running_status = 0;
    (*score_struct).m_channel_idx = 0;
    (*score_struct).m_unk18 = 0;
    (*score_struct).m_unk19 = 0;
    (*score_struct).m_fn_idx = 0;
    (*score_struct).m_unk1B = 0;
    (*score_struct).m_unk1C = 0;
    (*score_struct).m_unk1D = 0;
    (*score_struct).m_unk1E = 0;
    (*score_struct).m_unk1F = 0;
    (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
    (*score_struct).m_unk21 = 0;
    (*score_struct).m_unk52 = 1;
    (*score_struct).m_resolution_of_quarter_note = 0;
    (*score_struct).m_vab_id = vab_id;
    (*score_struct).m_unk56 = 0;
    (*score_struct).m_unk84 = 0;
    (*score_struct).m_unk88 = 0;
    (*score_struct).m_tempo = 0;
    (*score_struct).m_delta_value = 0;
    (*score_struct).m_channel_mute = 0;
    (*score_struct).m_rhythm_n = 0;
    (*score_struct).m_rhythm_d = 0;
    let mut v6: i32 = 0;
    while v6 < 16 {
        (*score_struct).m_panpot[v6 as usize] = 64;
        (*score_struct).m_programs[v6 as usize] = v6 as i8;
        (*score_struct).m_vol[v6 as usize] = 127;
        v6 += 1;
    }
    (*score_struct).m_seq_ptr = addr;
    if (seq_no & 0xFFFF) != 0 {
        (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(2);
        v5 = 2;
    } else {
        let v10 = *addr;

        if v10 == 0x53 || v10 == 0x70 {
            (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(5);
            let v11 = *(*score_struct).m_seq_ptr;

            (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
            if v11 != 0 {
                let mut c = IopConsole::new();

                let _ = write!(c, "This is not SEP Data.\n");
                return -1;
            }
            (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(2);
            v5 = 8;
        }
    }
    let p = (*score_struct).m_seq_ptr;

    let v13 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let p = (*score_struct).m_seq_ptr;

    let v15 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    (*score_struct).m_resolution_of_quarter_note = v15 as i16 | ((v13 as i16) << 8);
    let p = (*score_struct).m_seq_ptr;

    let v16 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let p = (*score_struct).m_seq_ptr;

    let v17 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let tempo_raw =
        ((v16 as i32) << 16) | ((v17 as i32) << 8) | *(*score_struct).m_seq_ptr as i32;

    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    // Upstream divides directly and would trap on a zero tempo.
    let tempo = if tempo_raw != 0 {
        60_000_000 / tempo_raw
    } else {
        0
    };

    (*score_struct).m_tempo = tempo;
    (*score_struct).m_unk94 = (*score_struct).m_tempo;
    let p = (*score_struct).m_seq_ptr;

    let v20 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    (*score_struct).m_rhythm_n = v20 as i8;
    let p = (*score_struct).m_seq_ptr;

    let v21 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    (*score_struct).m_rhythm_d = v21 as i8;
    let p = (*score_struct).m_seq_ptr;

    let v22 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let p = (*score_struct).m_seq_ptr;

    let v23 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let p = (*score_struct).m_seq_ptr;

    let v24 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let p = (*score_struct).m_seq_ptr;

    let v25 = *p;
    (*score_struct).m_seq_ptr = p.add(1);
    let v27 = ((v22 as i32) << 24)
        .wrapping_add((v23 as i32) << 16)
        .wrapping_add((v24 as i32) << 8)
        .wrapping_add(v25 as i32);
    let delta_value = _SsReadDeltaValue(sep_no, seq_no as i16);
    let v28 = ((*score_struct).m_resolution_of_quarter_note as i32)
        .wrapping_mul((*score_struct).m_tempo) as u32;

    (*score_struct).m_unk84 = delta_value;
    (*score_struct).m_delta_value = delta_value;
    (*score_struct).m_unk10 = core::ptr::null_mut();
    (*score_struct).m_unk08 = (*score_struct).m_seq_ptr;
    (*score_struct).m_unk04 = (*score_struct).m_seq_ptr;
    (*score_struct).m_unk0C = (*score_struct).m_seq_ptr;
    let tmp1 = st().VBLANK_MINUS;
    let tmp2 = 60i32.wrapping_mul(tmp1);
    let v33 = v5 + 11;

    if 10u32.wrapping_mul(v28) < tmp2 as u32 {
        // Upstream traps when v28 is zero.
        if v28 != 0 {
            let v34 = (600u32.wrapping_mul(tmp1 as u32)) / v28;

            (*score_struct).m_unk52 = v34 as i16;
            (*score_struct).m_unk54 = v34 as i16;
        }
    } else {
        // Upstream traps when tmp2 is zero.
        if tmp2 != 0 {
            let num = 10u32
                .wrapping_mul((*score_struct).m_resolution_of_quarter_note as u32)
                .wrapping_mul((*score_struct).m_tempo as u32);
            let v36 = num / tmp2 as u32;
            let v37 = num % tmp2 as u32;

            (*score_struct).m_unk52 = -1;
            (*score_struct).m_unk54 = v36 as i16;
            if (30i32.wrapping_mul(tmp1) as u32) < v37 {
                (*score_struct).m_unk54 = (v36 + 1) as i16;
            }
        }
    }
    (*score_struct).m_unk56 = (*score_struct).m_unk54;
    v33.wrapping_add(v27)
}
