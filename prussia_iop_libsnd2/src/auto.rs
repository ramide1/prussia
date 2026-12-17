//! Automatic volume and pan ramps for the voice manager (`vm_autov.c`,
//! `vm_autop.c`): `SeAutoVol`/`SetAutoVol` and `SeAutoPan`/`SetAutoPan`.
//!
//! The C code traps (`__builtin_trap()`) on a few degenerate inputs
//! (zero time with a non-zero delta, `INT_MIN / -1`). Those cases are
//! unreachable for the `s16` callers, so the port performs the same
//! arithmetic without the trap checks and documents the guarded division
//! where the compiler would otherwise panic.

use crate::state::st;

/// `SeAutoVol` (`vm_autov.c`): start a volume ramp on one voice.
pub unsafe fn SeAutoVol(vc: i16, start_vol: i16, end_vol: i16, delta_time: i16) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    if start_vol == end_vol {
        return;
    }
    voice_struct.m_b_auto_vol = 1;
    voice_struct.m_auto_vol_start = start_vol;
    voice_struct.m_auto_vol_end = end_vol;
    let diff = start_vol as i32 - end_vol as i32;
    let dt = delta_time as i32;
    if (diff >= 0 && diff < dt) || (diff < 0 && (end_vol as i32 - start_vol as i32) < dt) {
        // dt > 0 here and diff != 0, so the divisions below are exact.
        let v8 = if end_vol >= start_vol {
            voice_struct.m_auto_vol_amount = 1;
            -(dt / diff)
        } else {
            voice_struct.m_auto_vol_amount = -1;
            dt / diff
        };

        voice_struct.m_auto_vol_dt1 = v8 as i16;
        voice_struct.m_auto_vol_dt2 = v8 as i16;
    } else {
        let v14 = diff;

        // Upstream traps when `delta_time == 0`; keep the voice state
        // untouched instead of aborting the IOP.
        if dt == 0 {
            return;
        }
        voice_struct.m_auto_vol_dt1 = 0;
        voice_struct.m_auto_vol_dt2 = 0;
        voice_struct.m_auto_vol_amount = (-((v14 / dt) as i16 as i32)) as i16;
    }
}

/// `SetAutoVol` (`vm_autov.c`): advance a volume ramp and update the
/// voice volume registers.
pub unsafe fn SetAutoVol(vc: i32) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);
    let m_auto_vol_dt2 = voice_struct.m_auto_vol_dt2 as u16 as i32;

    voice_struct.m_auto_vol_dt2 = (m_auto_vol_dt2 - 1) as i16;
    if m_auto_vol_dt2 > 0 {
        return;
    }
    let v5 = voice_struct
        .m_auto_vol_start
        .wrapping_add(voice_struct.m_auto_vol_amount);
    voice_struct.m_auto_vol_start = v5;
    let m_auto_vol_amount = voice_struct.m_auto_vol_amount;
    if m_auto_vol_amount > 0 {
        if voice_struct.m_auto_vol_end <= v5 {
            voice_struct.m_auto_vol_start = voice_struct.m_auto_vol_end;
            voice_struct.m_b_auto_vol = 0;
        }
    }
    if m_auto_vol_amount < 0 {
        if voice_struct.m_auto_vol_end >= v5 {
            voice_struct.m_auto_vol_start = voice_struct.m_auto_vol_end;
            voice_struct.m_b_auto_vol = 0;
        }
    }
    let m_auto_vol_start = voice_struct.m_auto_vol_start;

    st()._svm_cur.m_voll = m_auto_vol_start as i8;
    // The C expression is signed until the final `/ 0x3F01u`, which
    // converts the whole product to unsigned.
    let scaled = (m_auto_vol_start as i32)
        .wrapping_mul(0x3FFF)
        .wrapping_mul((*st()._svm_vh).mvol as i32)
        .wrapping_div(0x3F01)
        .wrapping_mul(st()._svm_cur.m_mvol as i32)
        .wrapping_mul(st()._svm_cur.m_vol as i32);
    let v9 = (scaled as u32) / 0x3F01;
    let pan = st()._svm_cur.m_pan as u8 as i32;
    let mut v10;
    let mut v11;
    if pan >= 0x40 {
        v11 = v9;
        v10 = v9.wrapping_mul((127 - pan) as u32) >> 6;
    } else {
        v10 = v9;
        v11 = v9.wrapping_mul(pan as u32) >> 6;
    }
    let mpan = st()._svm_cur.m_mpan as u8 as i32;
    if mpan >= 0x40 {
        let v13 = (v10 as u16 as i32).wrapping_mul(127 - mpan);

        v10 = (v13 as u32) >> 6;
        if v13 < 0 {
            v10 = ((v13 + 63) as u32) >> 6;
        }
    } else {
        let v12 = (v11 as u16 as i32).wrapping_mul(mpan);

        v11 = (v12 as u32) >> 6;
        if v12 < 0 {
            v11 = ((v12 + 63) as u32) >> 6;
        }
    }
    let unk05 = st()._svm_cur.m_unk05 as u8 as i32;
    if unk05 >= 0x40 {
        let v15 = (v10 as u16 as i32).wrapping_mul(127 - unk05);

        v10 = (v15 as u32) >> 6;
        if v15 < 0 {
            v10 = ((v15 + 63) as u32) >> 6;
        }
    } else {
        let v14 = (v11 as u16 as i32).wrapping_mul(unk05);

        v11 = (v14 as u32) >> 6;
        if v14 < 0 {
            v11 = ((v14 + 63) as u32) >> 6;
        }
    }
    if st()._svm_stereo_mono == 1 {
        if (v10 as u16) >= (v11 as u16) {
            v11 = v10;
        } else {
            v10 = v11;
        }
    }
    voice_struct.m_auto_vol_dt2 = voice_struct.m_auto_vol_dt1;
    let idx = vc as usize;

    st()._svm_sreg_buf[idx].m_vol_left = v10 as i16;
    st()._svm_sreg_buf[idx].m_vol_right = v11 as i16;
    st()._svm_sreg_dirty[idx] |= 3;
}

/// `SeAutoPan` (`vm_autop.c`): start a pan ramp on one voice.
pub unsafe fn SeAutoPan(vc: i16, start_pan: i16, end_pan: i16, delta_time: i16) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    if start_pan == end_pan {
        return;
    }
    voice_struct.m_b_auto_pan = 1;
    voice_struct.m_auto_pan_start = start_pan;
    voice_struct.m_auto_pan_end = end_pan;
    let diff = start_pan as i32 - end_pan as i32;
    let dt = delta_time as i32;
    if (diff >= 0 && diff < dt) || (diff < 0 && (end_pan as i32 - start_pan as i32) < dt) {
        // dt > 0 and diff != 0, so the divisions are exact.
        let v8 = if end_pan >= start_pan {
            voice_struct.m_auto_pan_amount = 1;
            -(dt / diff)
        } else {
            let v9 = diff;

            voice_struct.m_auto_pan_amount = -1;
            dt / v9
        };

        voice_struct.m_auto_pan_dt1 = v8 as i16;
        voice_struct.m_auto_pan_dt2 = v8 as i16;
    } else {
        let v14 = diff;

        // Upstream traps when `delta_time == 0`.
        if dt == 0 {
            return;
        }
        voice_struct.m_auto_pan_dt1 = 0;
        voice_struct.m_auto_pan_dt2 = 0;
        voice_struct.m_auto_pan_amount = (-((v14 / dt) as i16 as i32)) as i16;
    }
}

/// `SetAutoPan` (`vm_autop.c`): advance a pan ramp and update the voice
/// volume registers.
pub unsafe fn SetAutoPan(vc: i32) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);
    let m_auto_pan_dt2 = voice_struct.m_auto_pan_dt2 as u16 as i32;

    voice_struct.m_auto_pan_dt2 = (m_auto_pan_dt2 - 1) as i16;
    if m_auto_pan_dt2 > 0 {
        return;
    }
    let v5 = voice_struct.m_auto_pan_start as u16 as i32 + voice_struct.m_auto_pan_amount as u16 as i32;

    voice_struct.m_auto_pan_start = v5 as i16;
    let m_auto_pan_amount = voice_struct.m_auto_pan_amount;
    if m_auto_pan_amount <= 0 {
        if m_auto_pan_amount < 0 && (v5 as i16) <= voice_struct.m_auto_pan_end {
            voice_struct.m_auto_pan_start = voice_struct.m_auto_pan_end;
            voice_struct.m_b_auto_pan = 0;
        }
    } else if (v5 as i16) >= voice_struct.m_auto_pan_end {
        voice_struct.m_auto_pan_start = voice_struct.m_auto_pan_end;
        voice_struct.m_b_auto_pan = 0;
    }
    // Upstream declares this `char`, so the s16 field is truncated.
    let m_auto_pan_start = voice_struct.m_auto_pan_start as i8;

    if st()._svm_cur.m_voice_idx == vc as i16 {
        st()._svm_cur.m_unk05 = voice_struct.m_auto_pan_start as i8;
    }
    let p_vag =
        &*st()._svm_tn.add((voice_struct.m_tone as u16 as i32 + voice_struct.m_fake_program as i32 * 16) as usize);
    let pan = p_vag.pan as i8 as i32;
    let prog = voice_struct.m_prog as usize;
    let v15 = (voice_struct.m_voll2 as i32)
        .wrapping_mul(0x3FFF)
        .wrapping_mul((*st()._svm_vh).mvol as i32)
        .wrapping_div(0x3F01)
        .wrapping_mul((*st()._svm_pg.add(prog)).mvol as i32)
        .wrapping_mul(p_vag.vol as i32) as u32;
    let v16 = v15 / 0x3F01;
    let mut v18;
    let mut v19;
    if pan >= 64 {
        v19 = v15 / 0x3F01;
        v18 = v16.wrapping_mul((127 - pan) as u32) >> 6;
    } else {
        let v17 = v16.wrapping_mul(pan as u32);

        v18 = v15 / 0x3F01;
        v19 = v17 >> 6;
    }
    let mpan = (*st()._svm_pg.add(prog)).mpan as i8 as i32;

    if mpan >= 64 {
        let v22 = (v18 as u16 as i32).wrapping_mul(127 - mpan);

        v18 = (v22 as u32) >> 6;
        if v22 < 0 {
            v18 = ((v22 + 63) as u32) >> 6;
        }
    } else {
        let v21 = (v19 as u16 as i32).wrapping_mul(mpan);

        v19 = (v21 as u32) >> 6;
        if v21 < 0 {
            v19 = ((v21 + 63) as u32) >> 6;
        }
    }
    if m_auto_pan_start >= 64 {
        let v24 = (v18 as u16 as i32).wrapping_mul(127 - m_auto_pan_start as i32);

        v18 = (v24 as u32) >> 6;
        if v24 < 0 {
            v18 = ((v24 + 63) as u32) >> 6;
        }
    } else {
        let v23 = (v19 as u16 as i32).wrapping_mul(m_auto_pan_start as i32);

        v19 = (v23 as u32) >> 6;
        if v23 < 0 {
            v19 = ((v23 + 63) as u32) >> 6;
        }
    }
    if st()._svm_stereo_mono == 1 {
        if (v18 as u16) >= (v19 as u16) {
            v19 = v18;
        } else {
            v18 = v19;
        }
    }
    voice_struct.m_auto_pan_dt2 = voice_struct.m_auto_pan_dt1;
    let idx = vc as usize;

    st()._svm_sreg_buf[idx].m_vol_left = v18 as i16;
    st()._svm_sreg_buf[idx].m_vol_right = v19 as i16;
    st()._svm_sreg_dirty[idx] |= 3;
}
