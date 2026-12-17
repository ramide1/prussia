//! Voice/common register getters (`s_g*.c` of libspu2).

use crate::consts::*;
use crate::regs::r_rxx;
use crate::spu::_spu_MGFgetRXX2;
use crate::state::{st, SpuReverbAttr};

/// `SpuGetCommonCDMix` (`s_gccm.c`).
pub unsafe fn SpuGetCommonCDMix(cd_mix: *mut i32) {
    *cd_mix = SPU_OFF;
    if (r_rxx(512 * st()._spu_core + 205) & 1) != 0 {
        *cd_mix = SPU_ON;
    }
}

/// `SpuGetCommonCDReverb` (`s_gccr.c`).
pub unsafe fn SpuGetCommonCDReverb(cd_reverb: *mut i32) {
    *cd_reverb = SPU_OFF;
    if (r_rxx(512 * st()._spu_core + 205) & 4) != 0 {
        *cd_reverb = SPU_ON;
    }
}

/// `SpuGetCommonCDVolume` (`s_gccv.c`).
pub unsafe fn SpuGetCommonCDVolume(cd_left: *mut i16, cd_right: *mut i16) {
    let core = st()._spu_core;

    *cd_left = r_rxx(20 * core + 968) as i16;
    *cd_right = r_rxx(20 * core + 969) as i16;
}

/// `SpuGetCommonMasterVolumeX` (`s_gcmvx.c`).
pub unsafe fn SpuGetCommonMasterVolumeX(mvolx_left: *mut i16, mvolx_right: *mut i16) {
    let core = st()._spu_core;

    *mvolx_left = r_rxx(20 * core + 972) as i16;
    *mvolx_right = r_rxx(20 * core + 973) as i16;
}

/// `SpuGetIRQ` (`s_gi.c`).
pub unsafe fn SpuGetIRQ() -> i32 {
    if (r_rxx(512 * st()._spu_core + 205) & 0x40) != 0 {
        SPU_ON
    } else {
        SPU_OFF
    }
}

/// `SpuGetMute` (`s_gm.c`).
pub unsafe fn SpuGetMute() -> i32 {
    if (r_rxx(512 * st()._spu_core + 205) & 0x4000) == 0 {
        SPU_ON
    } else {
        SPU_OFF
    }
}

/// `SpuGetNoiseClock` (`s_gnc.c`).
pub unsafe fn SpuGetNoiseClock() -> i32 {
    (((r_rxx(512 * st()._spu_core + 205) & 0x3F00) >> 8) & 0xFFFF) as i32
}

/// `SpuGetNoiseVoice` (`s_gnv.c`).
pub unsafe fn SpuGetNoiseVoice() -> u32 {
    _SpuGetAnyVoice(194, 195)
}

/// `SpuGetPitchLFOVoice` (`s_gplv.c`).
pub unsafe fn SpuGetPitchLFOVoice() -> u32 {
    _SpuGetAnyVoice(192, 193)
}

/// `SpuGetReverb` (`s_gr.c`).
pub unsafe fn SpuGetReverb() -> i32 {
    if (r_rxx(512 * st()._spu_core + 205) & 0x80) != 0 {
        SPU_ON
    } else {
        SPU_OFF
    }
}

/// `SpuGetReverbModeDepth` (`s_grmd.c`).
pub fn SpuGetReverbModeDepth(depth_left: *mut i16, depth_right: *mut i16) {
    unsafe {
        *depth_left = st()._spu_rev_attr.depth.left;
        *depth_right = st()._spu_rev_attr.depth.right;
    }
}

/// `SpuGetReverbModeDelayTime` (`s_grmdt.c`).
pub fn SpuGetReverbModeDelayTime(delay: *mut i32) {
    unsafe {
        *delay = st()._spu_rev_attr.delay;
    }
}

/// `SpuGetReverbModeFeedback` (`s_grmfb.c`).
pub fn SpuGetReverbModeFeedback(feedback: *mut i32) {
    unsafe {
        *feedback = st()._spu_rev_attr.feedback;
    }
}

/// `SpuGetReverbModeParam` (`s_grmp.c`).
pub fn SpuGetReverbModeParam(attr: *mut SpuReverbAttr) {
    unsafe {
        (*attr).mode = st()._spu_rev_attr.mode;
        (*attr).delay = st()._spu_rev_attr.delay;
        (*attr).feedback = st()._spu_rev_attr.feedback;
        (*attr).depth = st()._spu_rev_attr.depth;
    }
}

/// `SpuGetReverbModeType` (`s_grmt.c`).
pub fn SpuGetReverbModeType(mode: *mut i32) {
    unsafe {
        *mode = st()._spu_rev_attr.mode;
    }
}

/// `SpuGetReverbVoice` (`s_grv.c`): unused upstream, always 0.
pub fn SpuGetReverbVoice() -> u32 {
    0
}

/// `SpuGetTransferMode` (`s_gtm.c`).
pub fn SpuGetTransferMode() -> i32 {
    let mode = if st()._spu_transMode == SPU_TRANSFER_BY_IO {
        SPU_TRANSFER_BY_IO
    } else {
        SPU_TRANSFER_BY_DMA
    };

    st()._spu_trans_mode = mode;
    mode as i32
}

/// `SpuGetTransferStartAddr` (`s_gtsa.c`).
pub fn SpuGetTransferStartAddr() -> u32 {
    2u32.wrapping_mul(st()._spu_tsa[1])
}

/// `SpuGetVoiceADSR` (`s_gvad.c`).
pub unsafe fn SpuGetVoiceADSR(v_num: i32, ar: *mut u16, dr: *mut u16, sr: *mut u16, rr: *mut u16, sl: *mut u16) {
    let base = 512 * st()._spu_core + 8 * (v_num & 0x1F);
    let v7 = r_rxx(base + 3);
    let v8 = r_rxx(base + 4) as u32;

    *ar = ((v7 >> 8) & 0x3F) as u16;
    *dr = (((v7 & 0xF0) as u8) >> 4) as u16;
    *sr = ((v8 >> 6) & 0x7F) as u16;
    *rr = (v8 & 0x1F) as u16;
    *sl = (v7 & 0xF) as u16;
}

/// `SpuGetVoiceARAttr` (`s_gvara.c`).
pub unsafe fn SpuGetVoiceARAttr(v_num: i32, ar: *mut u16, ar_mode: *mut i32) {
    let v3 = r_rxx(512 * st()._spu_core + 3 + 8 * (v_num & 0x1F));

    *ar = ((v3 >> 8) & 0x3F) as u16;
    *ar_mode = SPU_VOICE_LINEARIncN;
    if (v3 & 0x8000) != 0 {
        *ar_mode = SPU_VOICE_EXPIncN;
    }
}

/// `SpuGetVoiceAR` (`s_gvar.c`).
pub unsafe fn SpuGetVoiceAR(v_num: i32, ar: *mut u16) {
    *ar = ((r_rxx(512 * st()._spu_core + 3 + 8 * (v_num & 0x1F)) >> 8) & 0x3F) as u16;
}

/// `SpuGetVoiceDR` (`s_gvdr.c`).
pub unsafe fn SpuGetVoiceDR(v_num: i32, dr: *mut u16) {
    *dr = ((r_rxx(512 * st()._spu_core + 3 + 8 * (v_num & 0x1F)) & 0xF0) >> 4) as u16;
}

/// `SpuGetVoiceEnvelope` (`s_gvex.c`).
pub unsafe fn SpuGetVoiceEnvelope(v_num: i32, envx: *mut i16) {
    *envx = r_rxx(512 * st()._spu_core + 5 + 8 * (v_num & 0x1F)) as i16;
}

/// `SpuGetVoiceLoopStartAddr` (`s_gvlsa.c`).
pub unsafe fn SpuGetVoiceLoopStartAddr(v_num: i32, loop_start_addr: *mut u32) {
    *loop_start_addr = _spu_MGFgetRXX2(6 * (v_num & 0x1F) + 226) as u32;
}

/// `SpuGetVoiceRR` (`s_gvrr.c`).
pub unsafe fn SpuGetVoiceRR(v_num: i32, rr: *mut u16) {
    *rr = (r_rxx(512 * st()._spu_core + 4 + 8 * (v_num & 0x1F)) & 0x1F) as u16;
}

/// `SpuGetVoiceStartAddr` (`s_gvsa.c`).
pub unsafe fn SpuGetVoiceStartAddr(v_num: i32, start_addr: *mut u32) {
    *start_addr = _spu_MGFgetRXX2(6 * (v_num & 0x1F) + 224) as u32;
}

/// `SpuGetVoiceSL` (`s_gvsl.c`).
pub unsafe fn SpuGetVoiceSL(v_num: i32, sl: *mut u16) {
    *sl = (r_rxx(512 * st()._spu_core + 3 + 8 * (v_num & 0x1F)) & 0xF) as u16;
}

/// `SpuGetVoiceSampleNote` (`s_gvsn.c`).
pub unsafe fn SpuGetVoiceSampleNote(v_num: i32, sample_note: *mut u16) {
    let core = st()._spu_core as usize;

    *sample_note = *st()._spu_voice_centerNote[core].as_ptr().add(v_num as usize) as u16;
}

/// `SpuGetVoiceSR` (`s_gvsr.c`).
pub unsafe fn SpuGetVoiceSR(v_num: i32, sr: *mut u16) {
    *sr = ((r_rxx(512 * st()._spu_core + 4 + 8 * (v_num & 0x1F)) >> 6) & 0x7F) as u16;
}

/// `SpuGetVoiceVolumeX` (`s_gvvx.c`).
pub unsafe fn SpuGetVoiceVolumeX(v_num: i32, voll_x: *mut i16, volr_x: *mut i16) {
    let v3 = 8 * v_num;

    *voll_x = r_rxx(512 * st()._spu_core + 6 + v3) as i16;
    *volr_x = r_rxx(512 * st()._spu_core + 7 + v3) as i16;
}

/// `SpuGetVoicePitch` (`s_gvp.c`).
pub unsafe fn SpuGetVoicePitch(v_num: i32, pitch: *mut u16) {
    *pitch = r_rxx(512 * st()._spu_core + 2 + 8 * (v_num & 0x1F));
}

/// `SpuGetVoiceVolume` (`s_gvv.c`).
pub unsafe fn SpuGetVoiceVolume(v_num: i32, voll: *mut i16, volr: *mut i16) {
    let base = 512 * st()._spu_core + 8 * (v_num & 0x1F);
    let v4 = r_rxx(base + 1);
    let v5 = r_rxx(base);

    if v5 < 0x4000 {
        *voll = v5 as i16;
    } else {
        *voll = (v5 as i32 + 0x8000) as i16;
    }
    if v4 < 0x4000 {
        *volr = v4 as i16;
    } else {
        *volr = (v4 as i32 + 0x8000) as i16;
    }
}

/// `SpuGetCommonMasterVolume` (`s_gcmv.c`).
pub unsafe fn SpuGetCommonMasterVolume(mvol_left: *mut i16, mvol_right: *mut i16) {
    let core = st()._spu_core;
    let mut v3 = r_rxx(20 * core + 944);
    let mut v4 = r_rxx(20 * core + 945);

    if (v3 & 0x8000) != 0 {
        v3 &= !0xF000;
    }
    if (r_rxx(20 * core + 945) & 0x8000) != 0 {
        v4 &= !0xF000;
    }
    if v3 < 0x4000 {
        *mvol_left = v3 as i16;
    } else {
        *mvol_left = (v3 as i32 + 0x8000) as i16;
    }
    if v4 < 0x4000 {
        *mvol_right = v4 as i16;
    } else {
        *mvol_right = (v4 as i32 + 0x8000) as i16;
    }
}

/// `SpuGetVoiceEnvelopeAttr` (`s_gvea.c`).
pub unsafe fn SpuGetVoiceEnvelopeAttr(v_num: i32, key_stat: *mut i32, envx: *mut i16) {
    let v3 = r_rxx(512 * st()._spu_core + 5 + 8 * v_num) as i32;

    *envx = v3 as i16;
    let core = st()._spu_core;
    if (st()._spu_keystat[core as usize] & (1 << v_num)) != 0 {
        if v3 != 0 {
            *key_stat = SPU_ON;
        } else {
            *key_stat = SPU_ON_ENV_OFF;
        }
    } else if v3 != 0 {
        *key_stat = SPU_OFF_ENV_ON;
    } else {
        *key_stat = SPU_OFF;
    }
}

/// `SpuGetVoiceSRAttr` (`s_gvsra.c`).
pub unsafe fn SpuGetVoiceSRAttr(v_num: i32, sr: *mut u16, sr_mode: *mut i32) {
    let v3 = r_rxx(512 * st()._spu_core + 4 + 8 * (v_num & 0x1F));

    *sr = (v3 >> 6) & 0x7F;
    match v3 & 0xE000 {
        0xC000 => *sr_mode = SPU_VOICE_EXPDec,
        0x8000 => *sr_mode = SPU_VOICE_EXPIncN,
        0x4000 => *sr_mode = SPU_VOICE_LINEARDecN,
        _ => *sr_mode = SPU_VOICE_LINEARIncN,
    }
}

/// `SpuGetVoiceKeyStatus` (`s_gks.c`).
pub unsafe fn SpuGetKeyStatus(voice_bit: u32) -> i32 {
    let mut v1: i32 = -1;
    let mut v2 = 0;
    while v2 < 24 {
        if (voice_bit & (1 << v2)) != 0 {
            v1 = v2;
            break;
        }
        v2 += 1;
    }
    if v1 == -1 {
        return -1;
    }
    let core = st()._spu_core;
    let env = r_rxx(512 * core + 5 + 8 * v1);
    if (st()._spu_keystat[core as usize] & (1 << v1)) != 0 {
        if env != 0 {
            SPU_ON
        } else {
            SPU_ON_ENV_OFF
        }
    } else if env != 0 {
        SPU_OFF_ENV_ON
    } else {
        SPU_OFF
    }
}

/// `SpuGetIRQAddr`/`SpuGetNextAddr` (`s_gia.c`).
pub unsafe fn SpuGetIRQAddr() -> u32 {
    _spu_MGFgetRXX2(206) as u32
}

/// `SpuGetNextAddr` (`s_gia.c`).
pub unsafe fn SpuGetNextAddr(v_num: i32) -> u32 {
    _spu_MGFgetRXX2(6 * v_num + 228) as u32
}

/// `_SpuGetAnyVoice` (`s_gav.c`).
pub unsafe fn _SpuGetAnyVoice(word_idx1: i32, word_idx2: i32) -> u32 {
    let core = st()._spu_core;

    (r_rxx(512 * core + word_idx1) as u32) | (((r_rxx(512 * core + word_idx2) as u8) as u32) << 16)
}

/// `SpuGetVoiceNote` (`s_gvn.c`).
pub unsafe fn SpuGetVoiceNote(v_num: i32, note: *mut u16) {
    let core = st()._spu_core as usize;
    let v3 = *st()._spu_voice_centerNote[core].as_ptr().add(v_num as usize) as u16;
    let v4 = crate::note::_spu_pitch2note(
        (v3 as i32 >> 8) as i16,
        v3 as u8 as i16,
        r_rxx(512 * core as i32 + 2 + 8 * (v_num & 0x1F)),
    );
    if v4 < 0 {
        *note = 0;
    } else {
        *note = v4 as u16;
    }
}

/// `SpuGetVoiceRRAttr` (`s_gvrra.c`).
pub unsafe fn SpuGetVoiceRRAttr(v_num: i32, rr: *mut u16, rr_mode: *mut i32) {
    let v3 = r_rxx(512 * st()._spu_core + 4 + 8 * (v_num & 0x1F));

    *rr = v3 & 0x1F;
    *rr_mode = SPU_VOICE_LINEARDecN;
    if (v3 & 0x20) != 0 {
        *rr_mode = SPU_VOICE_EXPDec;
    }
}

/// `SPU_SUCCESS`.
pub const SPU_SUCCESS: i32 = 0;
/// `SPU_INVALID_ARGS`.
pub const SPU_INVALID_ARGS: i32 = -3;

/// `SpuRGetAllKeysStatus` (`sr_gaks.c`).
pub unsafe fn SpuRGetAllKeysStatus(mut min_: i32, mut max_: i32, status: *mut u8) -> i32 {
    if min_ < 0 {
        min_ = 0;
    }
    if min_ < 0 || min_ >= 24 {
        return SPU_INVALID_ARGS;
    }
    if max_ >= 24 {
        max_ = 23;
    }
    if max_ < 0 {
        return SPU_INVALID_ARGS;
    }
    if max_ < min_ {
        return SPU_INVALID_ARGS;
    }
    let mut voice = min_;
    while voice < max_ + 1 {
        let core = st()._spu_core;
        let env = r_rxx(512 * core + 8 * voice + 5);
        let on = (st()._spu_keystat[core as usize] & (1 << voice)) != 0;
        let v = if on {
            if env != 0 {
                SPU_ON
            } else {
                SPU_ON_ENV_OFF
            }
        } else if env != 0 {
            SPU_OFF_ENV_ON
        } else {
            SPU_OFF
        };
        *status.add(voice as usize) = v as u8;
        voice += 1;
    }
    SPU_SUCCESS
}

/// `SpuGetAllKeysStatus` (`sr_gaks.c`).
pub unsafe fn SpuGetAllKeysStatus(status: *mut u8) {
    SpuRGetAllKeysStatus(0, 23, status);
}
