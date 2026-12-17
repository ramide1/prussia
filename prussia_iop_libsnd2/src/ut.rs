//! Remaining `ut_*` voice-manager entry points: `SsUtAllKeyOff`
//! (`ut_ako.c`), `SsUtAutoPan`/`SsUtAutoVol` (`ut_autop.c`, `ut_autov.c`),
//! `SsUtChangePitch` (`ut_cp.c`), `SsUtGetVagAtr`/`SsUtSetVagAtr`
//! (`ut_gva.c`, `ut_sva.c`), key on/off (`ut_key.c`, `ut_keyv.c`),
//! `SsUtPitchBend` (`ut_pb.c`), reverb type (`ut_rev.c`) and the direct
//! voice volumes (`ut_vvol.c`).

use core::ptr::addr_of_mut;

use prussia_iop_libspu2::attr_set::SpuSetVoiceAttr;
use prussia_iop_libspu2::consts::*;
use prussia_iop_libspu2::reverb::{
    SpuSetReverbModeParam, SPU_REV_MODE, SPU_REV_MODE_CLEAR_WA,
};
use prussia_iop_libspu2::state::SpuVoiceAttr;
use prussia_iop_libspu2::voice_get::SpuGetVoiceVolume;
use prussia_iop_libspu2::voice_set::SpuSetReverb;

use crate::auto::{SetAutoPan, SetAutoVol};
use crate::noise::vmNoiseOn;
use crate::nowon::_SsVmKeyOnNow;
use crate::pb::_SsVmPBVoice;
use crate::pitch::note2pitch2;
use crate::state::st;
use crate::types::{VagAtr, SS_REV_TYPE_MAX};
use crate::vm::{_SsVmAlloc, _SsVmDoAllocate, _SsVmKeyOffNow};
use crate::vm_api::{_SsVmVSetUp, vmNoiseOff};

extern "C" fn set_auto_vol_cb(vc: u32) {
    unsafe { SetAutoVol(vc as i32) };
}

extern "C" fn set_auto_pan_cb(vc: u32) {
    unsafe { SetAutoPan(vc as i32) };
}

/// `SsUtAutoPan` (`ut_autop.c`).
pub unsafe fn SsUtAutoPan(vc: i16, start_pan: i16, end_pan: i16, delta_time: i16) -> i16 {
    st()._autopan = Some(set_auto_pan_cb);
    if vc as u16 >= 0x18 {
        return -1;
    }
    crate::auto::SeAutoPan(vc, start_pan, end_pan, delta_time);
    0
}

/// `SsUtAutoVol` (`ut_autov.c`).
pub unsafe fn SsUtAutoVol(vc: i16, start_vol: i16, end_vol: i16, delta_time: i16) -> i16 {
    st()._autovol = Some(set_auto_vol_cb);
    if vc as u16 >= 0x18 {
        return -1;
    }
    crate::auto::SeAutoVol(vc, start_vol, end_vol, delta_time);
    0
}

/// `SsUtAllKeyOff` (`ut_ako.c`): silence every non-reserved voice.
pub unsafe fn SsUtAllKeyOff(mode: i16) {
    let _ = mode;
    let mut voice_attr: SpuVoiceAttr = core::mem::zeroed();

    voice_attr.mask = SPU_VOICE_VOLL
        | SPU_VOICE_VOLR
        | SPU_VOICE_PITCH
        | SPU_VOICE_WDSA
        | SPU_VOICE_ADSR_ADSR1
        | SPU_VOICE_ADSR_ADSR2;
    voice_attr.pitch = 0x1000;
    voice_attr.addr = 0x5000;
    voice_attr.adsr1 = 0x80FF;
    voice_attr.volume.left = 0;
    voice_attr.volume.right = 0;
    voice_attr.adsr2 = 0x4000;
    let mut vc_index: i32 = 0;
    while vc_index < st()._SsVmMaxVoice as i32 {
        if (st()._snd_vmask as i32 & (1i32 << vc_index)) == 0 {
            let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc_index as usize);

            voice_struct.m_unk02 = 24;
            voice_struct.m_key_stat = 0;
            voice_struct.m_seq_sep_no = 255;
            voice_struct.m_fake_program = 0;
            voice_struct.m_prog = 0;
            voice_struct.m_tone = 255;
            voice_struct.m_voll2 = 0;
            voice_attr.voice = 1u32 << vc_index;
            SpuSetVoiceAttr(&mut voice_attr);
            st()._svm_cur.m_voice_idx = vc_index as i16;
            _SsVmKeyOffNow();
        }
        vc_index += 1;
    }
}

/// `SsUtChangePitch` (`ut_cp.c`).
pub unsafe fn SsUtChangePitch(
    vc: i16,
    vab_id: i16,
    prog: i16,
    old_note: i16,
    old_fine: i16,
    new_note: i16,
    new_fine: i16,
) -> i16 {
    let _ = old_fine;
    if vc as u16 >= 0x18 {
        return -1;
    }
    let voice_struct = &*st()._svm_voice.as_ptr().add(vc as usize);
    let m_vab_id = voice_struct.m_vab_id;

    if m_vab_id != vab_id {
        return -1;
    }
    let m_prog = voice_struct.m_prog;

    if m_prog != prog {
        return -1;
    }
    if voice_struct.m_note != old_note {
        return -1;
    }
    _SsVmVSetUp(m_vab_id, m_prog);
    st()._svm_cur.m_seq_sep_no = 33;
    st()._svm_cur.m_voice_idx = vc;
    st()._svm_cur.m_tone = voice_struct.m_tone as i8;
    st()._svm_sreg_buf[vc as usize].m_pitch = note2pitch2(new_note, new_fine);
    st()._svm_sreg_dirty[vc as usize] |= 4;
    0
}

/// `SsUtGetVagAtr` (`ut_gva.c`).
pub unsafe fn SsUtGetVagAtr(vab_id: i16, prog: i16, tone: i16, vag_attr_ptr: *mut VagAtr) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    _SsVmVSetUp(vab_id, prog);
    let p_vag = &*st()._svm_tn.add(
        (16 * st()._svm_cur.m_fake_program as i32 + tone as i32) as usize,
    );

    (*vag_attr_ptr).prior = p_vag.prior;
    (*vag_attr_ptr).mode = p_vag.mode;
    (*vag_attr_ptr).vol = p_vag.vol;
    (*vag_attr_ptr).pan = p_vag.pan;
    (*vag_attr_ptr).center = p_vag.center;
    (*vag_attr_ptr).shift = p_vag.shift;
    (*vag_attr_ptr).max = p_vag.max;
    (*vag_attr_ptr).min = p_vag.min;
    (*vag_attr_ptr).vibW = p_vag.vibW;
    (*vag_attr_ptr).vibT = p_vag.vibT;
    (*vag_attr_ptr).porW = p_vag.porW;
    (*vag_attr_ptr).porT = p_vag.porT;
    (*vag_attr_ptr).pbmin = p_vag.pbmin;
    (*vag_attr_ptr).pbmax = p_vag.pbmax;
    (*vag_attr_ptr).adsr1 = p_vag.adsr1;
    (*vag_attr_ptr).adsr2 = p_vag.adsr2;
    (*vag_attr_ptr).prog = p_vag.prog;
    (*vag_attr_ptr).vag = p_vag.vag;
    0
}

/// `SsUtSetVagAtr` (`ut_sva.c`).
pub unsafe fn SsUtSetVagAtr(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr_ptr: *const VagAtr,
) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    _SsVmVSetUp(vab_id, prog);
    let p_vag = st()._svm_tn.add(
        (16 * st()._svm_cur.m_fake_program as i32 + tone as i32) as usize,
    );

    (*p_vag).prior = (*vag_attr_ptr).prior;
    (*p_vag).mode = (*vag_attr_ptr).mode;
    (*p_vag).vol = (*vag_attr_ptr).vol;
    (*p_vag).pan = (*vag_attr_ptr).pan;
    (*p_vag).center = (*vag_attr_ptr).center;
    (*p_vag).shift = (*vag_attr_ptr).shift;
    (*p_vag).max = (*vag_attr_ptr).max;
    (*p_vag).min = (*vag_attr_ptr).min;
    (*p_vag).vibW = (*vag_attr_ptr).vibW;
    (*p_vag).vibT = (*vag_attr_ptr).vibT;
    (*p_vag).porW = (*vag_attr_ptr).porW;
    (*p_vag).porT = (*vag_attr_ptr).porT;
    (*p_vag).pbmin = (*vag_attr_ptr).pbmin;
    (*p_vag).pbmax = (*vag_attr_ptr).pbmax;
    (*p_vag).adsr1 = (*vag_attr_ptr).adsr1;
    (*p_vag).adsr2 = (*vag_attr_ptr).adsr2;
    (*p_vag).prog = (*vag_attr_ptr).prog;
    (*p_vag).vag = (*vag_attr_ptr).vag;
    0
}

/// `SsUtKeyOn` (`ut_key.c`).
pub unsafe fn SsUtKeyOn(
    vab_id: i16,
    prog: i16,
    tone: i16,
    note: i16,
    fine: i16,
    voll: i16,
    volr: i16,
) -> i16 {
    if st()._snd_ev_flag == 1 {
        return -1;
    }
    st()._snd_ev_flag = 1;
    if _SsVmVSetUp(vab_id, prog) != 0 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    st()._svm_cur.m_seq_sep_no = 33;
    st()._svm_cur.m_note = note as i8;
    st()._svm_cur.m_fine = fine as i8;
    st()._svm_cur.m_tone = tone as i8;
    if voll == volr {
        st()._svm_cur.m_unk05 = 64;
        st()._svm_cur.m_voll = voll as i8;
    } else {
        let volr_lshift_6 = (volr as i32) << 6;

        if volr >= voll {
            let voll_lshift_6 = (voll as i32) << 6;

            // Upstream traps on a zero divisor / INT_MIN / -1.
            if volr == 0 {
                st()._snd_ev_flag = 0;
                return -1;
            }
            st()._svm_cur.m_voll = volr as i8;
            st()._svm_cur.m_unk05 = (127 - voll_lshift_6 / volr as i32) as i8;
        } else {
            if voll == 0 {
                st()._snd_ev_flag = 0;
                return -1;
            }
            st()._svm_cur.m_unk05 = (volr_lshift_6 / voll as i32) as i8;
            st()._svm_cur.m_voll = voll as i8;
        }
    }
    let p_prog = st()._svm_pg.add(prog as usize);

    st()._svm_cur.m_mvol = (*p_prog).mvol as i8;
    st()._svm_cur.m_mpan = (*p_prog).mpan as i8;
    st()._svm_cur.m_sep_sep_no_tonecount = (*p_prog).tones as i8;
    let p_vag = &*st()._svm_tn.add(
        (16 * st()._svm_cur.m_fake_program as i32 + st()._svm_cur.m_tone as i32) as usize,
    );

    st()._svm_cur.m_prior = p_vag.prior as i8;
    st()._svm_cur.m_vag_idx2 = p_vag.vag;
    st()._svm_cur.m_vol = p_vag.vol as i8;
    st()._svm_cur.m_pan = p_vag.pan as i8;
    st()._svm_cur.m_centre = p_vag.center as i8;
    st()._svm_cur.m_shift = p_vag.shift;
    st()._svm_cur.m_mode = p_vag.mode as i8;
    if st()._svm_cur.m_vag_idx2 == 0 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    // Upstream allocates once inside the condition and again right after.
    let voice0 = _SsVmAlloc() as u8;
    if voice0 == st()._SsVmMaxVoice {
        st()._snd_ev_flag = 0;
        return -1;
    }
    let voice = _SsVmAlloc() as u8;
    if voice == st()._SsVmMaxVoice {
        st()._snd_ev_flag = 0;
        return -1;
    }
    st()._svm_cur.m_voice_idx = voice as i16;
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(voice as usize);

    voice_struct.m_seq_sep_no = 33;
    voice_struct.m_vab_id = vab_id;
    voice_struct.m_prog = prog;
    voice_struct.m_fake_program = st()._svm_cur.m_fake_program as i16;
    voice_struct.m_vag_idx = st()._svm_cur.m_vag_idx2;
    voice_struct.m_note = note;
    voice_struct.m_tone = st()._svm_cur.m_tone as i16;
    voice_struct.m_unk1d = 1;
    voice_struct.m_unk02 = 0;
    voice_struct.m_voll2 = st()._svm_cur.m_voll as i16;
    _SsVmDoAllocate();
    if st()._svm_cur.m_vag_idx2 == 255 {
        vmNoiseOn(voice);
    } else {
        _SsVmKeyOnNow(1, note2pitch2(note, fine));
    }
    st()._snd_ev_flag = 0;
    voice as i16
}

/// `SsUtKeyOff` (`ut_key.c`).
pub unsafe fn SsUtKeyOff(vc: i16, vab_id: i16, prog: i16, tone: i16, note: i16) -> i16 {
    if st()._snd_ev_flag == 1 {
        return -1;
    }
    st()._snd_ev_flag = 1;
    if vc as u16 >= 0x18 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    if voice_struct.m_vab_id == vab_id
        && voice_struct.m_prog == prog
        && voice_struct.m_tone == tone
        && voice_struct.m_note == note
        && voice_struct.m_vag_idx == 255
    {
        vmNoiseOff(vc as u8);
    } else {
        st()._svm_cur.m_voice_idx = vc;
        _SsVmKeyOffNow();
    }
    voice_struct.m_b_auto_pan = 0;
    voice_struct.m_b_auto_vol = 0;
    st()._snd_ev_flag = 0;
    0
}

/// `SsUtKeyOnV` (`ut_keyv.c`).
pub unsafe fn SsUtKeyOnV(
    vc: i16,
    vab_id: i16,
    prog: i16,
    tone: i16,
    note: i16,
    fine: i16,
    voll: i16,
    volr: i16,
) -> i16 {
    if st()._snd_ev_flag == 1 {
        return -1;
    }
    st()._snd_ev_flag = 1;
    if vc as u16 >= 0x18 || _SsVmVSetUp(vab_id, prog) != 0 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    st()._svm_cur.m_seq_sep_no = 33;
    st()._svm_cur.m_note = note as i8;
    st()._svm_cur.m_fine = fine as i8;
    st()._svm_cur.m_tone = tone as i8;
    if voll == volr {
        st()._svm_cur.m_unk05 = 64;
        st()._svm_cur.m_voll = voll as i8;
    } else {
        let volr_lshift_6 = (volr as i32) << 6;

        if volr >= voll {
            let voll_lshift_6 = (voll as i32) << 6;

            // Upstream traps on a zero divisor / INT_MIN / -1.
            if volr == 0 {
                st()._snd_ev_flag = 0;
                return -1;
            }
            st()._svm_cur.m_voll = volr as i8;
            st()._svm_cur.m_unk05 = (127 - voll_lshift_6 / volr as i32) as i8;
        } else {
            if voll == 0 {
                st()._snd_ev_flag = 0;
                return -1;
            }
            st()._svm_cur.m_voll = voll as i8;
            st()._svm_cur.m_unk05 = (volr_lshift_6 / voll as i32) as i8;
        }
    }
    let p_prog = st()._svm_pg.add(prog as usize);

    st()._svm_cur.m_mvol = (*p_prog).mvol as i8;
    st()._svm_cur.m_mpan = (*p_prog).mpan as i8;
    st()._svm_cur.m_sep_sep_no_tonecount = (*p_prog).tones as i8;
    let p_vag = &*st()._svm_tn.add(
        (16 * st()._svm_cur.m_fake_program as i32 + tone as i32) as usize,
    );

    st()._svm_cur.m_prior = p_vag.prior as i8;
    st()._svm_cur.m_vag_idx2 = p_vag.vag;
    st()._svm_cur.m_vol = p_vag.vol as i8;
    st()._svm_cur.m_pan = p_vag.pan as i8;
    st()._svm_cur.m_centre = p_vag.center as i8;
    st()._svm_cur.m_shift = p_vag.shift;
    st()._svm_cur.m_mode = p_vag.mode as i8;
    if st()._svm_cur.m_vag_idx2 == 0 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    st()._svm_cur.m_voice_idx = vc;
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    voice_struct.m_seq_sep_no = 33;
    voice_struct.m_vab_id = vab_id;
    voice_struct.m_prog = prog;
    voice_struct.m_fake_program = st()._svm_cur.m_fake_program as i16;
    voice_struct.m_vag_idx = st()._svm_cur.m_vag_idx2;
    voice_struct.m_note = note;
    voice_struct.m_unk1d = 1;
    voice_struct.m_unk02 = 0;
    voice_struct.m_tone = st()._svm_cur.m_tone as i16;
    voice_struct.m_voll2 = st()._svm_cur.m_voll as i16;
    _SsVmDoAllocate();
    if st()._svm_cur.m_vag_idx2 == 255 {
        vmNoiseOn(vc as u8);
    } else {
        _SsVmKeyOnNow(1, note2pitch2(note, fine));
    }
    st()._snd_ev_flag = 0;
    vc
}

/// `SsUtKeyOffV` (`ut_keyv.c`).
pub unsafe fn SsUtKeyOffV(vc: i16) -> i16 {
    if st()._snd_ev_flag == 1 {
        return -1;
    }
    st()._snd_ev_flag = 1;
    if vc as u16 >= 0x18 {
        st()._snd_ev_flag = 0;
        return -1;
    }
    st()._svm_cur.m_voice_idx = vc;
    _SsVmKeyOffNow();
    0
}

/// `SsUtPitchBend` (`ut_pb.c`).
pub unsafe fn SsUtPitchBend(vc: i16, vab_id: i16, prog: i16, note: i16, pbend: i16) -> i16 {
    let _ = note;
    _SsVmVSetUp(vab_id, prog);
    st()._svm_cur.m_seq_sep_no = 33;
    if _SsVmPBVoice(vc, 33, vab_id, prog, pbend) == 0 {
        return -1;
    }
    0
}

/// `SsUtSetReverbType` (`ut_rev.c`).
pub unsafe fn SsUtSetReverbType(type_: i16) -> i16 {
    let mut flag_tmp = 0;
    let mut type_tmp1 = type_ as i32;

    if (type_ as i32 & 0x8000) != 0 {
        flag_tmp = 1;
        type_tmp1 = -type_tmp1;
    }
    if type_tmp1 as u16 >= SS_REV_TYPE_MAX as u16 {
        return -1;
    }
    st()._svm_rattr.mask = SPU_REV_MODE;
    let type_mode_flag_tmp = if flag_tmp != 0 {
        type_tmp1 | SPU_REV_MODE_CLEAR_WA
    } else {
        type_tmp1
    };

    st()._svm_rattr.mode = type_mode_flag_tmp;
    let type_tmp2 = type_tmp1 as i16;

    if type_tmp1 as u16 == 0 {
        SpuSetReverb(SPU_OFF);
    }
    SpuSetReverbModeParam(addr_of_mut!(st()._svm_rattr));
    type_tmp2
}

/// `SsUtGetReverbType` (`ut_rev.c`).
pub fn SsUtGetReverbType() -> i16 {
    st()._svm_rattr.mode as i16
}

/// `SsUtGetDetVVol` (`ut_vvol.c`).
pub unsafe fn SsUtGetDetVVol(vc: i16, detvoll: *mut i16, detvolr: *mut i16) -> i16 {
    if vc as u16 >= 0x18 {
        return -1;
    }
    SpuGetVoiceVolume(vc as i32, detvoll, detvolr);
    0
}

/// `SsUtSetDetVVol` (`ut_vvol.c`).
pub unsafe fn SsUtSetDetVVol(vc: i16, detvoll: i16, detvolr: i16) -> i16 {
    if vc as u16 >= 0x18 {
        return -1;
    }
    st()._svm_sreg_buf[vc as usize].m_vol_left = detvoll;
    st()._svm_sreg_buf[vc as usize].m_vol_right = detvolr;
    st()._svm_sreg_dirty[vc as usize] |= 3;
    0
}

/// `SsUtGetVVol` (`ut_vvol.c`).
pub unsafe fn SsUtGetVVol(vc: i16, voll: *mut i16, volr: *mut i16) -> i16 {
    if vc as u16 >= 0x18 {
        return -1;
    }
    let mut voll_tmp: i16 = 0;
    let mut volr_tmp: i16 = 0;

    SpuGetVoiceVolume(vc as i32, &mut voll_tmp, &mut volr_tmp);
    *voll = voll_tmp / 129;
    *volr = volr_tmp / 129;
    0
}

/// `SsUtSetVVol` (`ut_vvol.c`).
pub unsafe fn SsUtSetVVol(vc: i16, voll: i16, volr: i16) -> i16 {
    if vc as u16 >= 0x18 {
        return -1;
    }
    st()._svm_sreg_buf[vc as usize].m_vol_left = (129i32.wrapping_mul(voll as i32)) as i16;
    st()._svm_sreg_buf[vc as usize].m_vol_right = (129i32.wrapping_mul(volr as i32)) as i16;
    st()._svm_sreg_dirty[vc as usize] |= 3;
    0
}
