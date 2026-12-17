//! Voice/common register setters (`s_s*.c` of libspu2).

use crate::consts::*;
use crate::regs::{r_rxx, w_rxx};
use crate::spu::{_spu_FsetRXX, _spu_wait};
use crate::state::st;

/// `SpuSetCommonCDMix` (`s_sccm.c`).
pub unsafe fn SpuSetCommonCDMix(cd_mix: i32) {
    let base = 512 * st()._spu_core;
    let v2 = if cd_mix != 0 {
        r_rxx(base + 205) | 1
    } else {
        r_rxx(base + 205) & !1
    };

    w_rxx(base + 205, v2);
}

/// `SpuSetCommonCDReverb` (`s_sccr.c`).
pub unsafe fn SpuSetCommonCDReverb(cd_reverb: i32) {
    let base = 512 * st()._spu_core;
    let v2 = if cd_reverb != 0 {
        r_rxx(base + 205) | 4
    } else {
        r_rxx(base + 205) & !4
    };

    w_rxx(base + 205, v2);
}

/// `SpuSetCommonCDVolume` (`s_sccv.c`).
pub unsafe fn SpuSetCommonCDVolume(cd_left: i16, cd_right: i16) {
    let base = 20 * st()._spu_core;

    w_rxx(base + 968, cd_left as u16);
    w_rxx(base + 969, cd_right as u16);
}

/// `SpuSetCommonMasterVolume` (`s_scmv.c`).
pub unsafe fn SpuSetCommonMasterVolume(mvol_left: i16, mvol_right: i16) {
    let base = 20 * st()._spu_core;

    w_rxx(base + 944, (mvol_left as u16) & !0x8000);
    w_rxx(base + 945, (mvol_right as u16) & !0x8000);
}

/// `SpuSetESA` (`s_sesa.c`).
///
/// Upstream passes `0xBF801DA2` as the register index, which is far
/// outside the SPU2 window; the wrap-around is preserved.
pub unsafe fn SpuSetESA(rev_addr: i32) {
    _spu_FsetRXX(0xBF801DA2u32 as i32, (rev_addr as u32) >> 3, 0);
}

/// `SpuSetNoiseClock` (`s_snc.c`).
pub unsafe fn SpuSetNoiseClock(n_clock: i32) -> i32 {
    let mut n_clock_fixed = 0;

    if n_clock >= 0 {
        n_clock_fixed = n_clock;
        if n_clock >= 64 {
            n_clock_fixed = 63;
        }
    }
    let base = 512 * st()._spu_core;
    w_rxx(
        base + 205,
        (r_rxx(base + 205) & !0x3F00) | (((n_clock_fixed & 0x3F) as u16) << 8),
    );
    n_clock_fixed
}

/// `SpuSetNoiseVoice` (`s_snv.c`).
pub unsafe fn SpuSetNoiseVoice(on_off: i32, voice_bit: u32) -> u32 {
    crate::voice_set_any::_SpuSetAnyVoice(on_off, voice_bit, 194, 195)
}

/// `SpuSetPitchLFOVoice` (`s_splv.c`).
pub unsafe fn SpuSetPitchLFOVoice(on_off: i32, voice_bit: u32) -> u32 {
    crate::voice_set_any::_SpuSetAnyVoice(on_off, voice_bit, 192, 193)
}

/// `SpuSetReverb` (`s_sr.c`).
pub unsafe fn SpuSetReverb(on_off: i32) -> i32 {
    match on_off {
        SPU_OFF => {
            let base = 512 * st()._spu_core;
            st()._spu_rev_flag = SPU_OFF as u32;
            w_rxx(base + 205, r_rxx(base + 205) & !0x80);
        }
        SPU_ON => {
            let base = 512 * st()._spu_core;
            st()._spu_rev_flag = SPU_ON as u32;
            w_rxx(base + 205, r_rxx(base + 205) | 0x80);
        }
        _ => {}
    }
    st()._spu_rev_flag as i32
}

/// `SpuSetReverbModeDepth` (`s_srmd.c`).
pub unsafe fn SpuSetReverbModeDepth(depth_left: i16, depth_right: i16) {
    let base = 20 * st()._spu_core;

    w_rxx(base + 946, depth_left as u16);
    w_rxx(base + 947, depth_right as u16);
    st()._spu_rev_attr.depth.left = depth_left;
    st()._spu_rev_attr.depth.right = depth_right;
}

/// `SpuSetReverbVoice` (`s_srv.c`).
pub unsafe fn SpuSetReverbVoice(on_off: i32, voice_bit: u32) -> u32 {
    crate::voice_set_any::_SpuSetAnyVoice(on_off, voice_bit, 198, 199);
    crate::voice_set_any::_SpuSetAnyVoice(on_off, voice_bit, 202, 203)
}

/// `SpuSetTransferMode` (`s_stm.c`).
pub fn SpuSetTransferMode(mode: i32) -> i32 {
    let result = if mode == SPU_TRANSFER_BY_DMA as i32 {
        SPU_TRANSFER_BY_DMA as i32
    } else if mode == SPU_TRANSFER_BY_IO as i32 {
        SPU_TRANSFER_BY_IO as i32
    } else {
        SPU_TRANSFER_BY_DMA as i32
    };

    st()._spu_trans_mode = mode as u32;
    st()._spu_transMode = result as u32;
    result
}

/// `SpuSetTransferStartAddr` (`s_stsa.c`).
pub fn SpuSetTransferStartAddr(addr: u32) -> u32 {
    if addr.wrapping_sub(0x5010) > 0x1FAFE8 {
        return 0;
    }
    st()._spu_tsa[1] = addr >> 1;
    2u32.wrapping_mul(addr >> 1)
}

/// `SpuSetVoiceADSR` (`s_svad.c`).
pub unsafe fn SpuSetVoiceADSR(v_num: i32, ar: u16, dr: u16, sr: u16, rr: u16, sl: u16) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(
        base + 3,
        ((ar & 0x7F) << 8) | (16 * (dr & 0xF)) | (sl & 0xF),
    );
    w_rxx(base + 4, ((sr & 0x7F) << 6) | (rr & 0x1F) | 0x4000);
    _spu_wait();
}

/// `SpuSetVoiceARAttr` (`s_svara.c`).
pub unsafe fn SpuSetVoiceARAttr(v_num: i32, ar: u16, ar_mode: i32) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(
        base + 3,
        (r_rxx(base + 3) as u8 as u16)
            | (((ar as i32 | ((ar_mode == SPU_VOICE_EXPIncN) as i32) << 7) << 8) as u16),
    );
    _spu_wait();
}

/// `SpuSetVoiceAR` (`s_svar.c`).
pub unsafe fn SpuSetVoiceAR(v_num: i32, ar: u16) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(base + 3, (r_rxx(base + 3) as u8 as u16) | (ar << 8));
    _spu_wait();
}

/// `SpuSetVoiceDR` (`s_svdr.c`).
pub unsafe fn SpuSetVoiceDR(v_num: i32, dr: u16) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(base + 3, (r_rxx(base + 3) & !0xF0) | (16 * dr));
    _spu_wait();
}

/// `SpuSetVoiceLoopStartAddr` (`s_svlsa.c`).
pub unsafe fn SpuSetVoiceLoopStartAddr(v_num: i32, lsa: u32) {
    _spu_FsetRXX(6 * v_num + 226, (lsa >> 4) << 4, 1);
    _spu_wait();
}

/// `SpuSetVoiceNote` (`s_svn.c`).
pub unsafe fn SpuSetVoiceNote(v_num: i32, note: u16) {
    let core = st()._spu_core as usize;
    let v4 = *st()._spu_voice_centerNote[core].as_ptr().add(v_num as usize) as u16;

    w_rxx(
        512 * st()._spu_core + 2 + 8 * v_num,
        crate::note::_spu_note2pitch(v4 >> 8, v4 as u8 as u16, (note & 0xFF00) >> 8, note as u8 as u16),
    );
    _spu_wait();
}

/// `SpuSetVoicePitch` (`s_svp.c`).
pub unsafe fn SpuSetVoicePitch(v_num: i32, pitch: u16) {
    w_rxx(512 * st()._spu_core + 2 + 8 * v_num, pitch);
    _spu_wait();
}

/// `SpuSetVoiceRRAttr` (`s_svrra.c`).
pub unsafe fn SpuSetVoiceRRAttr(v_num: i32, rr: u16, rr_mode: i32) {
    let v4 = 8 * v_num;
    let v3: i16 = if rr_mode != SPU_VOICE_LINEARDecN {
        32 * (rr_mode == SPU_VOICE_EXPDec) as i16
    } else {
        0
    };
    let base = 512 * st()._spu_core + 4 + v4;

    w_rxx(base, (r_rxx(base) & !0x3F) | rr | v3 as u16);
    _spu_wait();
}

/// `SpuSetVoiceStartAddr` (`s_svsa.c`).
pub unsafe fn SpuSetVoiceStartAddr(v_num: i32, start_addr: u32) {
    _spu_FsetRXX(6 * v_num + 224, (start_addr >> 4) << 4, 1);
    _spu_wait();
}

/// `SpuSetVoiceSL` (`s_svsl.c`).
pub unsafe fn SpuSetVoiceSL(v_num: i32, sl: u16) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(base + 3, (r_rxx(base + 3) & !0xF) | sl);
    _spu_wait();
}

/// `SpuSetVoiceSampleNote` (`s_svsn.c`).
pub unsafe fn SpuSetVoiceSampleNote(v_num: i32, sample_note: u16) {
    let core = st()._spu_core as usize;

    *st()._spu_voice_centerNote[core].as_mut_ptr().add(v_num as usize) = sample_note as i16;
    _spu_wait();
}

/// `SpuSetVoiceVolume` (`s_svv.c`).
pub unsafe fn SpuSetVoiceVolume(v_num: i32, voll: i16, volr: i16) {
    let base = 512 * st()._spu_core + 8 * v_num;

    w_rxx(base, (voll as u16) & !0x8000);
    w_rxx(base + 1, (volr as u16) & !0x8000);
    _spu_wait();
}
