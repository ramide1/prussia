//! Remaining public `Ss*` API: master/serial/reverb volumes and mutes
//! (`ssmv.c`, `ssgmv.c`, `ssgrv.c`, `sssrv.c`, `ssgm.c`, `sssm.c`,
//! `ssgnc.c`, `sssnc.c`, `ssgcp.c`, `sssp.c`, `ssvm.c`, `sscmute.c`),
//! table/tick setup (`sstable.c`, `sstickcb.c`), playback control
//! (`ssplay.c`, `ssplayb.c`, `sspptp.c`, `ssloop.c`, `ssnext.c`),
//! key on/off (`ssvkon.c`, `ssvkoff.c`, `ssnon.c`, `ssnoff.c`),
//! sequence volume (`ssvol.c`) and shutdown (`ssend.c`, `ssquit.c`).

use prussia_iop_kernel::imports::{CancelAlarm, CpuDisableIntr, CpuEnableIntr};
use prussia_iop_kernel::vblank::release_handler;
use prussia_iop_libspu2::attr_get::SpuGetCommonAttr;
use prussia_iop_libspu2::common_set::{
    SpuSetCommonAttr, SPU_COMMON_CDMIX, SPU_COMMON_CDREV, SPU_COMMON_CDVOLL, SPU_COMMON_CDVOLR,
    SPU_COMMON_EXTMIX, SPU_COMMON_EXTREV, SPU_COMMON_EXTVOLL, SPU_COMMON_EXTVOLR,
    SPU_COMMON_MVOLL, SPU_COMMON_MVOLR,
};
use prussia_iop_libspu2::consts::{SPU_OFF, SPU_ON};
use prussia_iop_libspu2::misc::{SpuQuit, SpuSetMute};
use prussia_iop_libspu2::reverb::{SpuSetReverbDepth, SPU_REV_DEPTHL, SPU_REV_DEPTHR};
use prussia_iop_libspu2::state::{SpuCommonAttr, SpuReverbAttr};
use prussia_iop_libspu2::voice_get::{
    SpuGetMute as spu_get_mute, SpuGetNoiseClock, SpuGetReverbModeParam,
};
use prussia_iop_libspu2::voice_set::SpuSetNoiseClock;

use crate::key::{_SsVmSeKeyOff, _SsVmSeKeyOn};
use crate::noise::{_SsVmNoiseOff, _SsVmNoiseOn};
use crate::playback::Snd_SetPlayMode;
use crate::seq_vol::{_SsVmGetSeqVol, _SsVmSetSeqVol};
use crate::ssstart::{alarm_cb, trap_intr_handler};
use crate::state::{score, st};
use crate::types::{
    SndVolume, SSPLAY_PAUSE, SSPLAY_PLAY, SS_MIX, SS_MUTE_OFF, SS_MUTE_ON, SS_REV, SS_SERIAL_A,
    SS_SERIAL_B,
};

/// `SsChannelMute` (`sscmute.c`).
pub unsafe fn SsChannelMute(sep_no: i16, seq_no: i16, channels: i32) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_channel_mute = channels as i16;
}

/// `SsGetChannelMute` (`sscmute.c`).
pub unsafe fn SsGetChannelMute(sep_no: i16, seq_no: i16) -> i32 {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_channel_mute as i32
}

/// `SsEnd` (`ssend.c`): stop the sequencer tick source.
pub unsafe fn SsEnd() {
    if st()._snd_seq_tick_env.m_manual_tick == 0 {
        st()._snd_seq_tick_env.m_unk11 = 0;
        if st()._snd_seq_tick_env.m_alarm_tick != 127 {
            CpuDisableIntr();
            let interval_arg =
                core::ptr::addr_of_mut!(st()._snd_seq_interval) as *mut core::ffi::c_void;

            if st()._snd_seq_tick_env.m_vsync_tick != 0 {
                let _ = release_handler(0, trap_intr_handler());
                st()._snd_seq_tick_env.m_vsync_tick = 0;
            } else if st()._snd_seq_tick_env.m_alarm_tick != 0 {
                CancelAlarm(alarm_cb, interval_arg);
            } else {
                let _ = release_handler(0, trap_intr_handler());
                st()._snd_seq_tick_env.m_vsync_callback = None;
            }
            CpuEnableIntr();
            st()._snd_seq_tick_env.m_alarm_tick = 127;
        }
    }
}

/// `SsGetCurrentPoint` (`ssgcp.c`).
pub unsafe fn SsGetCurrentPoint(sep_no: i16, seq_no: i16) -> *mut u8 {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_seq_ptr
}

/// `SsGetMute` (`ssgm.c`).
pub unsafe fn SsGetMute() -> i8 {
    (spu_get_mute() != SPU_OFF) as i8
}

/// `SsGetMVol` (`ssgmv.c`).
pub unsafe fn SsGetMVol(m_vol: *mut SndVolume) {
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    SpuGetCommonAttr(&mut spu_attr);
    (*m_vol).left = (spu_attr.mvol.left / 129) as u16;
    (*m_vol).right = (spu_attr.mvol.right / 129) as u16;
}

/// `SsGetNck` (`ssgnc.c`).
pub unsafe fn SsGetNck() -> i16 {
    SpuGetNoiseClock() as i16
}

/// `SsGetRVol` (`ssgrv.c`).
pub unsafe fn SsGetRVol(r_vol: *mut SndVolume) {
    let mut reverb_attr: SpuReverbAttr = core::mem::zeroed();

    SpuGetReverbModeParam(&mut reverb_attr);
    (*r_vol).left =
        ((((127i32.wrapping_mul(reverb_attr.depth.left as i32)) as i16 as i32) / 0x7FFF) as i16)
            as u16;
    (*r_vol).right =
        ((127i32.wrapping_mul(reverb_attr.depth.right as i32) / 0x7FFF) as i16) as u16;
}

/// `SsGetSerialAttr` (`ssgsattr.c`).
pub unsafe fn SsGetSerialAttr(s_num: i8, attr: i8) -> i8 {
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    SpuGetCommonAttr(&mut spu_attr);
    match s_num as i32 {
        x if x == SS_SERIAL_A => match attr as i32 {
            y if y == SS_MIX => return spu_attr.cd.mix as i8,
            y if y == SS_REV => return spu_attr.cd.reverb as i8,
            _ => {}
        },
        x if x == SS_SERIAL_B => match attr as i32 {
            y if y == SS_MIX => return spu_attr.ext.mix as i8,
            y if y == SS_REV => return spu_attr.ext.reverb as i8,
            _ => {}
        },
        _ => {}
    }
    -1
}

/// `SsGetSerialVol` (`ssgsv.c`).
pub unsafe fn SsGetSerialVol(s_num: i8, s_vol: *mut SndVolume) {
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    SpuGetCommonAttr(&mut spu_attr);
    match s_num as i32 {
        x if x == SS_SERIAL_A => {
            (*s_vol).left = (spu_attr.cd.volume.left as i32 / 258) as u16;
            (*s_vol).right = (spu_attr.cd.volume.right as u16 as i32 / 258) as u16;
        }
        x if x == SS_SERIAL_B => {
            (*s_vol).left = (spu_attr.ext.volume.left as i32 / 258) as u16;
            (*s_vol).right = (spu_attr.ext.volume.right as u16 as i32 / 258) as u16;
        }
        _ => {}
    }
}

/// `SsSetLoop` (`ssloop.c`).
pub unsafe fn SsSetLoop(sep_no: i16, seq_no: i16, l_count: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_l_count = l_count as i8;
    (*score_struct).m_unk21 = 0;
}

/// `SsIsEos` (`ssloop.c`).
pub unsafe fn SsIsEos(sep_no: i16, seq_no: i16) -> i16 {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_play_mode as u8 as i16
}

/// `SsSetNext` (`ssnext.c`).
pub unsafe fn SsSetNext(sep_no1: i16, seq_no1: i16, sep_no2: i16, seq_no2: i16) {
    let score_struct_1 = score(sep_no1, seq_no1);

    (*score_struct_1).m_next_seq = seq_no2 as i8;
    (*score_struct_1).m_next_sep = sep_no2 as i8;
    let score_struct_2 = score(sep_no2, seq_no2);

    (*score_struct_2).m_flags |= 0x100;
    (*score_struct_2).m_play_mode = SSPLAY_PAUSE as i8;
}

/// `SsSeqSetNext` (`ssnext.c`).
pub unsafe fn SsSeqSetNext(sep_no1: i16, sep_no2: i16) {
    let score_struct_1 = score(sep_no1, 0);

    (*score_struct_1).m_next_sep = sep_no2 as i8;
    (*score_struct_1).m_next_seq = 0;
    let score_struct_2 = score(sep_no2, 0);

    (*score_struct_2).m_flags |= 0x100;
    (*score_struct_2).m_play_mode = SSPLAY_PAUSE as i8;
}

/// `SsSetNoiseOff` (`ssnoff.c`).
pub unsafe fn SsSetNoiseOff() {
    _SsVmNoiseOff();
}

/// `SsSetNoiseOn` (`ssnon.c`).
pub unsafe fn SsSetNoiseOn(voll: i16, volr: i16) {
    _SsVmNoiseOn(voll as u16, volr as u16);
}

/// `SsSeqPlay` (`ssplay.c`).
pub unsafe fn SsSeqPlay(sep_no: i16, play_mode: i8, l_count: i16) {
    Snd_SetPlayMode(sep_no, 0, play_mode, l_count as i8);
}

/// `SsSepPlay` (`ssplay.c`).
pub unsafe fn SsSepPlay(sep_no: i16, seq_no: i16, play_mode: i8, l_count: i16) {
    Snd_SetPlayMode(sep_no, seq_no, play_mode, l_count as i8);
}

/// `SsPlayBack` (`ssplayb.c`).
pub unsafe fn SsPlayBack(sep_no: i16, seq_no: i16, l_count: i16) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_flags &= !0x200;
    (*score_struct).m_flags &= !4;
    (*score_struct).m_flags |= 1;
    (*score_struct).m_l_count = l_count as i8;
    (*score_struct).m_unk21 = 0;
    (*score_struct).m_seq_ptr = (*score_struct).m_unk04;
    _SsVmSetSeqVol(
        sep_no | (seq_no << 8),
        (*score_struct).m_voll,
        (*score_struct).m_volr,
    );
}

/// `SsSeqPlayPtoP` (`sspptp.c`).
pub unsafe fn SsSeqPlayPtoP(
    sep_no: i16,
    seq_no: i16,
    start_point: *mut u8,
    end_point: *mut u8,
    play_mode: i8,
    l_count: i16,
) {
    let score_struct = score(sep_no, seq_no);

    if start_point == end_point || end_point < start_point {
        let mut c = prussia_iop_kernel::console::IopConsole::new();
        use core::fmt::Write;

        let _ = write!(c, "bad address setting!!\n");
        return;
    }
    (*score_struct).m_seq_ptr = start_point;
    (*score_struct).m_unk08 = start_point;
    (*score_struct).m_unk0C = start_point;
    (*score_struct).m_unk10 = end_point;
    (*score_struct).m_flags &= !0x200;
    (*score_struct).m_flags &= !4;
    (*score_struct).m_l_count = l_count as i8;
    match play_mode as i32 {
        x if x == SSPLAY_PAUSE => {
            (*score_struct).m_flags |= 2;
        }
        x if x == SSPLAY_PLAY => {
            (*score_struct).m_flags |= 1;
            (*score_struct).m_flags |= 0x400;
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

/// `SsQuit` (`ssquit.c`).
pub unsafe fn SsQuit() {
    SpuQuit();
}

/// `SsSetSerialAttr` (`sssattr.c`).
pub unsafe fn SsSetSerialAttr(s_num: i8, attr: i8, mode: i8) {
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    match s_num as i32 {
        x if x == SS_SERIAL_A => match attr as i32 {
            y if y == SS_MIX => {
                spu_attr.mask = SPU_COMMON_CDMIX;
                spu_attr.cd.mix = mode as i32;
            }
            y if y == SS_REV => {
                spu_attr.mask = SPU_COMMON_CDREV;
                spu_attr.cd.reverb = mode as i32;
            }
            _ => {}
        },
        x if x == SS_SERIAL_B => match attr as i32 {
            y if y == SS_MIX => {
                spu_attr.mask = SPU_COMMON_EXTMIX;
                spu_attr.ext.mix = mode as i32;
            }
            y if y == SS_REV => {
                spu_attr.mask = SPU_COMMON_EXTREV;
                spu_attr.ext.reverb = mode as i32;
            }
            _ => {}
        },
        _ => {}
    }
    SpuSetCommonAttr(&mut spu_attr);
}

/// `SsSetMute` (`sssm.c`).
pub unsafe fn SsSetMute(mode: i8) {
    let mute_val = match mode as i32 {
        x if x == SS_MUTE_OFF => SPU_OFF,
        x if x == SS_MUTE_ON => SPU_ON,
        _ => return,
    };

    SpuSetMute(mute_val);
}

/// `SsSetMVol` (`sssmv.c`).
pub unsafe fn SsSetMVol(voll: i16, volr: i16) {
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    spu_attr.mask = SPU_COMMON_MVOLL | SPU_COMMON_MVOLR;
    spu_attr.mvol.left = 129i16.wrapping_mul(voll);
    spu_attr.mvol.right = 129i16.wrapping_mul(volr);
    SpuSetCommonAttr(&mut spu_attr);
}

/// `SsSetNck` (`sssnc.c`).
pub unsafe fn SsSetNck(n_clock: i16) {
    SpuSetNoiseClock(n_clock as i32);
}

/// `SsSetCurrentPoint` (`sssp.c`).
pub unsafe fn SsSetCurrentPoint(sep_no: i16, seq_no: i16, point: *mut u8) -> i32 {
    let score_struct = score(sep_no, seq_no);

    if point.is_null() {
        return -1;
    }
    (*score_struct).m_seq_ptr = point;
    0
}

/// `SsSetRVol` (`sssrv.c`).
pub unsafe fn SsSetRVol(voll: i16, volr: i16) {
    let mut reverb_attr: SpuReverbAttr = core::mem::zeroed();

    reverb_attr.mask = SPU_REV_DEPTHL | SPU_REV_DEPTHR;
    reverb_attr.depth.left = (((0x7FFFi32.wrapping_mul(voll as i32)) as i16 as i32) / 127) as i16;
    reverb_attr.depth.right =
        (((0x7FFFi32).wrapping_mul(volr as i32) as i16 as i32) / 127) as i16;
    SpuSetReverbDepth(&mut reverb_attr);
}

/// `SsSetSerialVol` (`sssv.c`).
pub unsafe fn SsSetSerialVol(s_num: i8, voll: i16, volr: i16) {
    let mut voll_tmp = voll;
    let mut volr_tmp = volr;

    if voll_tmp >= 128 {
        voll_tmp = 127;
    }
    if volr_tmp >= 128 {
        volr_tmp = 127;
    }
    let mut spu_attr: SpuCommonAttr = core::mem::zeroed();

    match s_num as i32 {
        x if x == SS_SERIAL_A => {
            spu_attr.mask = SPU_COMMON_CDVOLL | SPU_COMMON_CDVOLR;
            spu_attr.cd.volume.left = 258i16.wrapping_mul(voll_tmp);
            spu_attr.cd.volume.right = 258i16.wrapping_mul(volr_tmp);
        }
        x if x == SS_SERIAL_B => {
            spu_attr.mask = SPU_COMMON_EXTVOLL | SPU_COMMON_EXTVOLR;
            spu_attr.ext.volume.left = 258i16.wrapping_mul(voll_tmp);
            spu_attr.ext.volume.right = 258i16.wrapping_mul(volr_tmp);
        }
        _ => {}
    }
    SpuSetCommonAttr(&mut spu_attr);
}

/// `SsSetTableSize` (`sstable.c`): point the sequence table at a caller
/// buffer.
pub unsafe fn SsSetTableSize(table: *mut i8, s_max: i16, t_max: i16) {
    st()._snd_seq_s_max = s_max;
    st()._snd_seq_t_max = t_max;
    let mut typed_table_i: i32 = 0;
    while typed_table_i < s_max as i32 {
        st()._ss_score[typed_table_i as usize] = table
            .add(core::mem::size_of::<crate::state::SequenceStruct>() * (t_max as i32 * typed_table_i) as usize)
            as *mut crate::state::SequenceStruct;
        typed_table_i += 1;
    }
    let mut openflag_i: u32 = s_max as i32 as u32;
    while openflag_i < 32 {
        st()._snd_openflag |= 1u32 << openflag_i;
        openflag_i += 1;
    }
    let mut i: i32 = 0;
    while i < st()._snd_seq_s_max as i32 {
        let mut j: i32 = 0;

        while j < st()._snd_seq_t_max as i32 {
            let score_struct = score(i as i16, j as i16);

            (*score_struct).m_flags = 0;
            (*score_struct).m_next_sep = -1;
            (*score_struct).m_next_seq = 0;
            (*score_struct).m_unk48 = 0;
            (*score_struct).m_unk4A = 0;
            (*score_struct).m_unk9C = 0;
            (*score_struct).m_unkA0 = 0;
            (*score_struct).m_unk4C = 0;
            (*score_struct).m_unkAC = 0;
            (*score_struct).m_unkA8 = 0;
            (*score_struct).m_unkA4 = 0;
            (*score_struct).m_unk4E = 0;
            (*score_struct).m_voll = 127;
            (*score_struct).m_volr = 127;
            (*score_struct).m_unk5C = 127;
            (*score_struct).m_unk5E = 127;
            j += 1;
        }
        i += 1;
    }
}

/// `SsSetTickCallback` (`sstickcb.c`): install the tick callback and
/// return the previous one as a raw pointer (upstream's `void *`).
pub fn SsSetTickCallback(cb: Option<extern "C" fn()>) -> *mut core::ffi::c_void {
    let result = st()._snd_seq_tick_env.m_tick_callback;

    // Compare addresses, as the C pointer comparison does.
    if cb.map(|f| f as usize) != st()._snd_seq_tick_env.m_tick_callback.map(|f| f as usize) {
        st()._snd_seq_tick_env.m_tick_callback = cb;
    }
    result.map_or(core::ptr::null_mut(), |f| f as usize as *mut core::ffi::c_void)
}

/// `SsVoKeyOff` (`ssvkoff.c`).
pub unsafe fn SsVoKeyOff(vab_pro: i32, pitch: i32) -> i32 {
    _SsVmSeKeyOff(
        (vab_pro >> 8) as i16,
        vab_pro as u8 as i16,
        (pitch as u32 >> 8) as i16,
    )
}

/// `SsVoKeyOn` (`ssvkon.c`).
pub unsafe fn SsVoKeyOn(vab_pro: i32, pitch: i32, voll: u16, volr: u16) -> i32 {
    _SsVmSeKeyOn(
        (vab_pro >> 8) as i16,
        vab_pro as u8 as i16,
        (pitch as u32 >> 8) as u16,
        pitch as u8 as i32,
        voll,
        volr,
    )
}

/// `SsSetVoiceMask` (`ssvm.c`).
pub fn SsSetVoiceMask(s_voice: u32) {
    st()._snd_vmask = s_voice;
}

/// `SsGetVoiceMask` (`ssvm.c`).
pub fn SsGetVoiceMask() -> u32 {
    st()._snd_vmask
}

/// `_SsSndSetVol` (`ssvol.c`).
pub unsafe fn _SsSndSetVol(sep_no: i16, seq_no: i16, voll: u16, volr: u16) {
    let score_struct = score(sep_no, seq_no);

    if (*score_struct).m_flags == 1 {
        _SsVmSetSeqVol(sep_no | (seq_no << 8), voll as i16, volr as i16);
    } else {
        (*score_struct).m_voll = voll as i16;
        (*score_struct).m_volr = volr as i16;
    }
}

/// `SsSeqSetVol` (`ssvol.c`).
pub unsafe fn SsSeqSetVol(sep_no: i16, voll: i16, volr: i16) {
    _SsSndSetVol(sep_no, 0, voll as u16, volr as u16);
}

/// `SsSepSetVol` (`ssvol.c`).
pub unsafe fn SsSepSetVol(sep_no: i16, seq_no: i16, voll: i16, volr: i16) {
    _SsSndSetVol(sep_no, seq_no, voll as u16, volr as u16);
}

/// `SsSeqGetVol` (`ssvol.c`).
pub unsafe fn SsSeqGetVol(sep_no: i16, seq_no: i16, voll: *mut i16, volr: *mut i16) {
    _SsVmGetSeqVol(sep_no | (seq_no << 8), voll, volr);
}
