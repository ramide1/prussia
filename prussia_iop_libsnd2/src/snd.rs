//! Small sequencer helpers: `_SsSndSetVolData` (`vol.c`),
//! `SsSetTickMode` (`sstick.c`), `SsSetMarkCallback` (`ssmark.c`),
//! `_SsSndTempo` (`tempo.c`) and `SsSetTempo` (`sstempo.c`).

use crate::state::{score, st};
use crate::types::SsMarkCallbackProc;

/// `_SsSndSetVolData` (`vol.c`): queue a volume ramp.
pub unsafe fn _SsSndSetVolData(sep_no: i16, seq_no: i16, vol: i16, v_time: i32) {
    let score_struct = score(sep_no, seq_no);
    let m_flags = (*score_struct).m_flags;

    if (m_flags & 4) == 0 && (m_flags & 0x100) == 0 && vol != 0 {
        (*score_struct).m_unk48 = vol;
        (*score_struct).m_unk9C = v_time;
        (*score_struct).m_unkA0 = 0;
        (*score_struct).m_unk4A = 0;
    }
}

/// `SsSetTickMode` (`sstick.c`): select the tick source.
pub fn SsSetTickMode(tick_mode: i32) {
    let env = &mut st()._snd_seq_tick_env;

    if (tick_mode & crate::types::SS_NOTICK) != 0 {
        env.m_manual_tick = 1;
        env.m_tick_mode = tick_mode & 0xFFF;
    } else {
        env.m_manual_tick = 0;
        env.m_tick_mode = tick_mode;
    }
    match env.m_tick_mode {
        crate::types::SS_NOTICK0 | crate::types::SS_TICKVSYNC => st().VBLANK_MINUS = 60,
        crate::types::SS_TICK60 => {
            st().VBLANK_MINUS = 60;
            st()._snd_seq_tick_env.m_tick_mode = 5;
        }
        crate::types::SS_TICK240 => st().VBLANK_MINUS = 240,
        crate::types::SS_TICK120 => st().VBLANK_MINUS = 120,
        crate::types::SS_TICK50 => {
            st().VBLANK_MINUS = 50;
            st()._snd_seq_tick_env.m_tick_mode = 50;
        }
        _ => st().VBLANK_MINUS = st()._snd_seq_tick_env.m_tick_mode,
    }
}

/// `SsSetMarkCallback` (`ssmark.c`): install a sequence marker callback.
pub fn SsSetMarkCallback(sep_no: i16, seq_no: i16, proc_: Option<SsMarkCallbackProc>) {
    unsafe {
        let m = &mut *st()._SsMarkCallback.as_mut_ptr().add(sep_no as u16 as usize);
        *m.m_entries.as_mut_ptr().add(seq_no as u16 as usize) = proc_;
    }
}

/// `_SsSndTempo` (`tempo.c`): step a tempo ramp.
pub unsafe fn _SsSndTempo(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);
    let unk_a8_dec = (*score_struct).m_unkA8 - 1;

    (*score_struct).m_unkA8 = unk_a8_dec;
    if unk_a8_dec < 0 {
        (*score_struct).m_flags &= !0x40;
        (*score_struct).m_flags &= !0x80;
        return;
    }
    let m_unk4E = (*score_struct).m_unk4E as i32;
    if m_unk4E < 0 {
        let m_unk94 = (*score_struct).m_unk94 as u32;
        let mut m_unkAC = (*score_struct).m_unkAC as u32;
        let v14 = m_unk94.wrapping_add(m_unk4E as u32);

        if m_unkAC >= m_unk94 {
            if m_unk94 < m_unkAC {
                let v16 = m_unk94.wrapping_sub(m_unk4E as u32);
                m_unkAC = (*score_struct).m_unkAC as u32;
                (*score_struct).m_unk94 = v16 as i32;
                if m_unkAC < v16 {
                    (*score_struct).m_unk94 = m_unkAC as i32;
                }
            }
        } else {
            (*score_struct).m_unk94 = v14 as i32;
            if v14 < m_unkAC {
                (*score_struct).m_unk94 = m_unkAC as i32;
            }
        }
    } else if m_unk4E > 0 {
        if unk_a8_dec % m_unk4E != 0 {
            return;
        }
        let v9 = (*score_struct).m_unk94 as u32;
        let v10 = (*score_struct).m_unkAC as u32;

        if v10 < v9 {
            (*score_struct).m_unk94 = v9.wrapping_sub(1) as i32;
        } else if v9 < v10 {
            (*score_struct).m_unk94 = v9.wrapping_add(1) as i32;
        }
    } else {
        // Upstream __builtin_trap(); m_unk4E is set by the ramp start.
        return;
    }
    let denom = 60i32.wrapping_mul(st().VBLANK_MINUS) as u32;
    let calc = if denom != 0 {
        10u32
            .wrapping_mul((*score_struct).m_resolution_of_quarter_note as u32)
            .wrapping_mul((*score_struct).m_unk94 as u32)
            / denom
    } else {
        // Upstream divides first and traps afterwards.
        0
    };
    (*score_struct).m_unk54 = calc as i16;
    if (calc as i32) <= 0 {
        (*score_struct).m_unk54 = 1;
    }
    if (*score_struct).m_unkA8 == 0 || (*score_struct).m_unk94 == (*score_struct).m_unkAC {
        (*score_struct).m_flags &= !0x40;
        (*score_struct).m_flags &= !0x80;
    }
}

/// `SsSetTempo` (`sstempo.c`): set the tempo of one sequence.
pub unsafe fn SsSetTempo(sep_no: i16, seq_no: i16, tempo: i16) {
    let score_struct = score(sep_no, seq_no);
    let v4 = (*score_struct).m_resolution_of_quarter_note as u32 * tempo as u32;
    let v5 = st().VBLANK_MINUS;
    let v6 = 15i32.wrapping_mul(v5);
    let v7 = 4u32.wrapping_mul(v6 as u32);

    (*score_struct).m_unk94 = tempo as i32;
    if 10u32.wrapping_mul(v4) < 4u32.wrapping_mul(v6 as u32) {
        let v9 = if v4 != 0 {
            600u32.wrapping_mul(v5 as u32) / v4
        } else {
            // Upstream __builtin_trap()s on a zero resolution.
            0
        };
        (*score_struct).m_unk52 = v9 as i16;
        (*score_struct).m_unk54 = v9 as i16;
    } else {
        let num = 10u32
            .wrapping_mul((*score_struct).m_resolution_of_quarter_note as u32)
            .wrapping_mul((*score_struct).m_unk94 as u32);
        let (v11, v12) = if v7 != 0 {
            (num / v7, num % v7)
        } else {
            (0, 0)
        };
        (*score_struct).m_unk52 = -1;
        (*score_struct).m_unk54 = v11 as i16;
        if 2u32.wrapping_mul(v6 as u32) < v12 {
            (*score_struct).m_unk54 = (v11 + 1) as i16;
        }
    }
    (*score_struct).m_unk56 = (*score_struct).m_unk54;
}
