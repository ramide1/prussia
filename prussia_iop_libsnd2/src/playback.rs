//! Sequence playback state machine: `SsSeqCalledTbyT` (`sscall.c`),
//! `_SsSndPlay` (`play.c`), crescendo/decrescendo/tempo ramps (`cres.c`,
//! `sscres.c`, `ssdecres.c`, `ssaccele.c`, `ssrit.c`), pause/replay/stop
//! (`sspause.c`, `ssreplay.c`, `ssstop.c`, `replay.c`, `pause.c`,
//! `npause.c`) and `Snd_SetPlayMode` (`playmode.c`).

use crate::snd::{_SsSndTempo, _SsSndSetVolData};
use crate::state::{score, st};
use crate::types::{SSPLAY_PAUSE, SSPLAY_PLAY};
use crate::vm::_SsVmSeqKeyOff;
use crate::seq_vol::{_SsVmGetSeqVol, _SsVmSetSeqVol};
use crate::vm_api::_SsVmDamperOff;

/// `SsSeqCalledTbyT` (`sscall.c`): one sequencer tick.
pub extern "C" fn SsSeqCalledTbyT() {
    unsafe { SsSeqCalledTbyT_inner() }
}

/// Body of [`SsSeqCalledTbyT`].
unsafe fn SsSeqCalledTbyT_inner() {
    if st()._snd_ev_flag != 1 {
        st()._snd_ev_flag = 1;
        crate::vm::_SsVmFlush();
        let mut sep_no: i32 = 0;

        while sep_no < st()._snd_seq_s_max as i32 {
            if (st()._snd_openflag & (1u32 << sep_no)) != 0 {
                let mut seq_no: i32 = 0;

                while seq_no < st()._snd_seq_t_max as i32 {
                    let score_struct = score(sep_no as i16, seq_no as i16);

                    if ((*score_struct).m_flags & 1) != 0 {
                        _SsSndPlay(sep_no as i16, seq_no as i16);
                        if ((*score_struct).m_flags & 0x10) != 0 {
                            _SsSndCrescendo(sep_no as i16, seq_no as i16);
                        }
                        if ((*score_struct).m_flags & 0x20) != 0 {
                            _SsSndCrescendo(sep_no as i16, seq_no as i16);
                        }
                        if ((*score_struct).m_flags & 0x40) != 0 {
                            _SsSndTempo(sep_no as i16, seq_no as i16);
                        }
                        if ((*score_struct).m_flags & 0x80) != 0 {
                            _SsSndTempo(sep_no as i16, seq_no as i16);
                        }
                    }
                    if ((*score_struct).m_flags & 2) != 0 {
                        _SsSndPause(sep_no as i16, seq_no as i16);
                    }
                    if ((*score_struct).m_flags & 8) != 0 {
                        _SsSndReplay(sep_no as i16, seq_no as i16);
                    }
                    if ((*score_struct).m_flags & 4) != 0 {
                        _SsSndStop(sep_no as i16, seq_no as i16);
                        (*score_struct).m_flags = 0;
                    }
                    seq_no += 1;
                }
            }
            sep_no += 1;
        }
        st()._snd_ev_flag = 0;
    }
}

/// `_SsSndPlay` (`play.c`).
pub unsafe fn _SsSndPlay(sep_no: i16, seq_no: i16) {
    crate::midi::_SsSeqPlay(sep_no, seq_no);
}

/// `_SsSndCrescendo` (`cres.c`): step a volume ramp.
pub unsafe fn _SsSndCrescendo(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_unkA0 += 1;
    if (*score_struct).m_unk9C >= (*score_struct).m_unkA0 {
        let mulfield_tmp = (*score_struct).m_unk48 as i32 * (*score_struct).m_unkA0;
        // Upstream divides directly; the divisor is >= 1 on this path.
        let new_field_4a = mulfield_tmp
            .checked_div((*score_struct).m_unk9C)
            .unwrap_or(0);

        let vol_inc_by = new_field_4a - (*score_struct).m_unk4A as i32;

        if new_field_4a != (*score_struct).m_unk4A as i32 {
            (*score_struct).m_unk4A = new_field_4a as i16;
            let mut seq_left_vol: i16 = 0;
            let mut seq_right_vol: i16 = 0;

            _SsVmGetSeqVol(
                sep_no | (seq_no << 8),
                &mut seq_left_vol,
                &mut seq_right_vol,
            );
            let mut voll_clamped = seq_left_vol as u16 as i32 + vol_inc_by;

            if voll_clamped >= 128 {
                voll_clamped = 127;
            }
            if voll_clamped < 0 {
                voll_clamped = 0;
            }
            let mut volr_clamped = seq_right_vol as u16 as i32 + vol_inc_by;

            if volr_clamped >= 128 {
                volr_clamped = 127;
            }
            if volr_clamped < 0 {
                volr_clamped = 0;
            }
            _SsVmSetSeqVol(
                sep_no | (seq_no << 8),
                voll_clamped as i16,
                volr_clamped as i16,
            );
            if (voll_clamped == 127 && volr_clamped == 127)
                || (voll_clamped == 0 && volr_clamped == 0)
            {
                (*score_struct).m_flags &= !0x10;
            }
        }
    } else {
        (*score_struct).m_flags &= !0x10;
    }
    _SsVmGetSeqVol(
        sep_no | (seq_no << 8),
        &mut (*score_struct).m_unk5C,
        &mut (*score_struct).m_unk5E,
    );
}

/// `_SsSndSetCres` (`sscres.c`).
pub unsafe fn _SsSndSetCres(sep_no: i16, seq_no: i16, vol: i16, v_time: i32) {
    let score_struct = score(sep_no, seq_no);

    _SsSndSetVolData(sep_no, seq_no, vol, v_time);
    (*score_struct).m_flags |= 0x10;
    (*score_struct).m_flags &= !0x20;
}

/// `SsSeqSetCrescendo` (`sscres.c`).
pub unsafe fn SsSeqSetCrescendo(sep_no: i16, vol: i16, v_time: i32) {
    _SsSndSetCres(sep_no, 0, vol, v_time);
}

/// `SsSepSetCrescendo` (`sscres.c`).
pub unsafe fn SsSepSetCrescendo(sep_no: i16, seq_no: i16, vol: i16, v_time: i32) {
    _SsSndSetCres(sep_no, seq_no, vol, v_time);
}

/// `_SsSndSetDecres` (`ssdecres.c`).
pub unsafe fn _SsSndSetDecres(sep_no: i16, seq_no: i16, vol: i16, v_time: i32) {
    let score_struct = score(sep_no, seq_no);

    _SsSndSetVolData(sep_no, seq_no, vol.wrapping_neg(), v_time);
    (*score_struct).m_flags |= 0x20;
    (*score_struct).m_flags &= !0x10;
}

/// `SsSeqSetDecrescendo` (`ssdecres.c`).
pub unsafe fn SsSeqSetDecrescendo(sep_no: i16, vol: i16, v_time: i32) {
    _SsSndSetDecres(sep_no, 0, vol, v_time);
}

/// `SsSepSetDecrescendo` (`ssdecres.c`).
pub unsafe fn SsSepSetDecrescendo(sep_no: i16, seq_no: i16, vol: i16, v_time: i32) {
    _SsSndSetDecres(sep_no, seq_no, vol, v_time);
}

/// `_SsSndSetAccele` (`ssaccele.c`).
pub unsafe fn _SsSndSetAccele(sep_no: i16, seq_no: i16, tempo: i32, v_time: i32) {
    let score_struct = score(sep_no, seq_no);
    let m_flags = (*score_struct).m_flags;

    if (m_flags & 1) != 0 && (m_flags & 2) == 0 {
        let m_unk94 = (*score_struct).m_unk94 as i32;

        if tempo != m_unk94 {
            (*score_struct).m_unkA8 = v_time;
            (*score_struct).m_unkA4 = v_time;
            (*score_struct).m_unkAC = tempo;
            if ((tempo - m_unk94 >= 0) && (tempo - m_unk94 < v_time))
                || ((tempo - m_unk94 < 0) && (m_unk94 - tempo < v_time))
            {
                let v9 = (*score_struct).m_unk94 as i32;
                let m_unkA8 = (*score_struct).m_unkA8;
                let v11 = tempo - v9;
                let v13 = v9 - tempo;

                if v11 < 0 {
                    // Upstream traps on INT_MIN / -1 only.
                    (*score_struct).m_unk4E = (m_unkA8 / v13) as i16;
                } else if v11 > 0 {
                    (*score_struct).m_unk4E = (m_unkA8 / v11) as i16;
                } else {
                    // Upstream __builtin_trap().
                    (*score_struct).m_unk4E = 0;
                }
            } else {
                let v14 = (*score_struct).m_unk94 as i32;
                let v15 = (*score_struct).m_unkA8;
                let mut v16 = tempo - v14;

                if tempo - v14 < 0 {
                    v16 = v14 - tempo;
                }
                // Upstream divides by v15 and traps when it is zero.
                if v15 != 0 {
                    (*score_struct).m_unk4E = (!((v16 / v15) as u16)) as i16;
                }
            }
            (*score_struct).m_flags |= 0x40;
            (*score_struct).m_flags &= !0x80;
        }
    }
}

/// `SsSeqSetAccelerando` (`ssaccele.c`).
pub unsafe fn SsSeqSetAccelerando(seq_no: i16, tempo: i32, v_time: i32) {
    _SsSndSetAccele(seq_no, 0, tempo, v_time);
}

/// `SsSepSetAccelerando` (`ssaccele.c`).
pub unsafe fn SsSepSetAccelerando(seq_no: i16, sep_no: i16, tempo: i32, v_time: i32) {
    _SsSndSetAccele(seq_no, sep_no, tempo, v_time);
}

/// `_SsSndSetRit` (`ssrit.c`).
pub unsafe fn _SsSndSetRit(sep_no: i16, seq_no: i16, tempo: i32, v_time: i32) {
    let score_struct = score(sep_no, seq_no);
    let m_flags = (*score_struct).m_flags;

    if (m_flags & 1) != 0 && (m_flags & 2) == 0 {
        let m_unk94 = (*score_struct).m_unk94 as i32;

        if tempo != m_unk94 {
            (*score_struct).m_unkA4 = v_time;
            (*score_struct).m_unkAC = tempo;
            (*score_struct).m_unkA8 = v_time;
            if ((tempo - m_unk94 >= 0) && (tempo - m_unk94 < v_time))
                || ((tempo - m_unk94 < 0) && (m_unk94 - tempo < v_time))
            {
                let v9 = (*score_struct).m_unk94 as i32;
                let m_unkA8 = (*score_struct).m_unkA8;
                let v11 = tempo - v9;
                let v13 = v9 - tempo;

                if v11 < 0 {
                    // Upstream traps on INT_MIN / -1 only.
                    (*score_struct).m_unk4E = (m_unkA8 / v13) as i16;
                } else if v11 > 0 {
                    (*score_struct).m_unk4E = (m_unkA8 / v11) as i16;
                } else {
                    // Upstream __builtin_trap().
                    (*score_struct).m_unk4E = 0;
                }
            } else {
                let v14 = (*score_struct).m_unk94 as i32;
                let v15 = (*score_struct).m_unkA8;
                let mut v16 = tempo - v14;

                if tempo - v14 < 0 {
                    v16 = v14 - tempo;
                }
                // Upstream divides by v15 and traps when it is zero.
                if v15 != 0 {
                    (*score_struct).m_unk4E = (!((v16 / v15) as u16)) as i16;
                }
            }
            (*score_struct).m_flags |= 0x80;
            (*score_struct).m_flags &= !0x40;
        }
    }
}

/// `SsSeqSetRitardando` (`ssrit.c`).
pub unsafe fn SsSeqSetRitardando(sep_no: i16, tempo: i32, v_time: i32) {
    _SsSndSetRit(sep_no, 0, tempo, v_time);
}

/// `SsSepSetRitardando` (`ssrit.c`).
pub unsafe fn SsSepSetRitardando(sep_no: i16, seq_no: i16, tempo: i32, v_time: i32) {
    _SsSndSetRit(sep_no, seq_no, tempo, v_time);
}

/// `_SsSndSetPauseMode` (`sspause.c`).
pub unsafe fn _SsSndSetPauseMode(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    _SsVmGetSeqVol(
        sep_no | (seq_no << 8),
        &mut (*score_struct).m_unk5C,
        &mut (*score_struct).m_unk5E,
    );
    (*score_struct).m_flags &= !1;
    (*score_struct).m_flags &= !8;
    (*score_struct).m_flags |= 2;
}

/// `SsSeqPause` (`sspause.c`).
pub unsafe fn SsSeqPause(sep_no: i16) {
    _SsSndSetPauseMode(sep_no, 0);
}

/// `SsSepPause` (`sspause.c`).
pub unsafe fn SsSepPause(sep_no: i16, seq_no: i16) {
    _SsSndSetPauseMode(sep_no, seq_no);
}

/// `_SsSndSetReplayMode` (`ssreplay.c`).
pub unsafe fn _SsSndSetReplayMode(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);
    let m_flags = (*score_struct).m_flags;

    if (m_flags & 0x204) == 0 && (m_flags & 0x100) == 0 {
        (*score_struct).m_flags = m_flags & !2;
        (*score_struct).m_flags |= 8;
        (*score_struct).m_flags |= 1;
    }
}

/// `SsSeqReplay` (`ssreplay.c`).
pub unsafe fn SsSeqReplay(sep_no: i16) {
    _SsSndSetReplayMode(sep_no, 0);
}

/// `SsSepReplay` (`ssreplay.c`).
pub unsafe fn SsSepReplay(sep_no: i16, seq_no: i16) {
    _SsSndSetReplayMode(sep_no, seq_no);
}

/// `_SsSndStop` (`ssstop.c`): rewind a sequence.
pub unsafe fn _SsSndStop(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_flags &= !1;
    (*score_struct).m_flags &= !2;
    (*score_struct).m_flags &= !8;
    (*score_struct).m_flags &= !0x400;
    (*score_struct).m_flags |= 4;
    _SsVmSeqKeyOff(sep_no | (seq_no << 8));
    _SsVmDamperOff();
    let m_unk04 = (*score_struct).m_unk04;

    (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
    (*score_struct).m_unk88 = 0;
    (*score_struct).m_unk1C = 0;
    (*score_struct).m_unk18 = 0;
    (*score_struct).m_unk19 = 0;
    (*score_struct).m_unk1E = 0;
    (*score_struct).m_fn_idx = 0;
    (*score_struct).m_unk1B = 0;
    (*score_struct).m_unk1F = 0;
    (*score_struct).m_channel_idx = 0;
    (*score_struct).m_unk21 = 0;
    (*score_struct).m_unk1C = 0;
    (*score_struct).m_unk1D = 0;
    (*score_struct).m_unk15 = 0;
    (*score_struct).m_running_status = 0;
    (*score_struct).m_delta_value = (*score_struct).m_unk84;
    (*score_struct).m_unk94 = (*score_struct).m_tempo;
    (*score_struct).m_unk54 = (*score_struct).m_unk56;
    (*score_struct).m_seq_ptr = m_unk04;
    (*score_struct).m_unk08 = m_unk04;
    let mut i_tmp: i32 = 0;
    while i_tmp < 16 {
        (*score_struct).m_programs[i_tmp as usize] = i_tmp as i8;
        (*score_struct).m_panpot[i_tmp as usize] = 64;
        (*score_struct).m_vol[i_tmp as usize] = 127;
        i_tmp += 1;
    }
    (*score_struct).m_unk5C = 127;
    (*score_struct).m_unk5E = 127;
}

/// `SsSeqStop` (`ssstop.c`).
pub unsafe fn SsSeqStop(sep_no: i16) {
    _SsSndStop(sep_no, 0);
}

/// `SsSepStop` (`ssstop.c`).
pub unsafe fn SsSepStop(sep_no: i16, seq_no: i16) {
    _SsSndStop(sep_no, seq_no);
}

/// `Snd_SetPlayMode` (`playmode.c`).
pub unsafe fn Snd_SetPlayMode(sep_no: i16, seq_no: i16, play_mode: i8, l_count: i8) {
    let score_struct = score(sep_no, seq_no);
    let m_unk04 = (*score_struct).m_unk04;

    (*score_struct).m_seq_ptr = m_unk04;
    (*score_struct).m_unk08 = m_unk04;
    (*score_struct).m_unk0C = m_unk04;
    (*score_struct).m_flags &= !0x200;
    (*score_struct).m_flags &= !4;
    (*score_struct).m_l_count = l_count;
    match play_mode as i32 {
        x if x == SSPLAY_PAUSE => {
            (*score_struct).m_flags |= 2;
        }
        x if x == SSPLAY_PLAY => {
            (*score_struct).m_flags |= 1;
            (*score_struct).m_play_mode = SSPLAY_PLAY as i8;
            (*score_struct).m_unk21 = 0;
            _SsVmSetSeqVol(
                sep_no | (seq_no << 8),
                (*score_struct).m_voll,
                (*score_struct).m_volr,
            );
        }
        _ => {}
    }
}

/// `_SsSndReplay` (`replay.c`).
pub unsafe fn _SsSndReplay(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_play_mode = SSPLAY_PLAY as i8;
    (*score_struct).m_flags &= !8;
}

/// `_SsSndPause` (`pause.c`).
pub unsafe fn _SsSndPause(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    _SsVmSeqKeyOff(sep_no | (seq_no << 8));
    (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
    (*score_struct).m_flags &= !2;
}

/// `_SsSndNextPause` (`npause.c`).
pub unsafe fn _SsSndNextPause(sep_no: i16, seq_no: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_play_mode = SSPLAY_PAUSE as i8;
    (*score_struct).m_flags &= !0x100;
}
