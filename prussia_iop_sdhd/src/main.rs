//! `SDHD` IOP module (ps2sdk `iop/sound/sdhd` port, `Sound_Data_HD` 2.2):
//! the Sound Data HD library, a parser for the SCE HardSynth sound-bank
//! files. It exports the `sceSdHd*` accessor API (`sdhd` library,
//! version 1.2) and registers it at module start.
//!
//! Transliteration of `sdhd.c` (AFL 2.0, ps2dev; based on the SCE SDK
//! 3.1.0 module). There is no SD HD hardware in this environment:
//! evidence is build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime, so `iop_main` always returns `MODULE_RESIDENT_END`;
//! divisions that upstream lets trap are guarded (they return 0 instead
//! of aborting the IOP).

#![no_std]
#![no_main]
#![allow(non_snake_case)]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

mod types;

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, RegisterLibraryEntries, ReleaseLibraryEntries,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};
use types::*;

irx_id!("Sound_Data_HD", 2, 2);

// ---- error codes (SCE library error space) ----------------------------

const E_HD_VERSION: u32 = 0x8103_000E;
const E_HD_DATA: u32 = 0x8103_002F;
const E_HD_NO_PROG: u32 = 0x8103_9005;
const E_HD_NO_SSET: u32 = 0x8103_9006;
const E_HD_NO_SMPL: u32 = 0x8103_9007;
const E_HD_NO_VAGI: u32 = 0x8103_9008;
const E_HD_NO_SPLIT: u32 = 0x8103_9009;
const E_HD_PROG_RANGE: u32 = 0x8103_9010;
const E_HD_PROG_ENTRY: u32 = 0x8103_9011;
const E_HD_SSET_RANGE: u32 = 0x8103_9012;
const E_HD_SMPL_RANGE: u32 = 0x8103_9014;
const E_HD_SMPL_ENTRY: u32 = 0x8103_9015;
const E_HD_VAGI_RANGE: u32 = 0x8103_9016;
const E_HD_VAGI_ENTRY: u32 = 0x8103_9017;
const E_HD_SPLIT_RANGE: u32 = 0x8103_9018;
const E_HD_NO_SMPL_INDEX: u32 = 0x8103_9019;
const E_HD_NO_SPLIT_NUMBER: u32 = 0x8103_9020;

/// Guarded signed division: upstream lets degenerate divisors trap; the
/// IOP build must not abort, so those cases yield 0.
fn c_div(n: i32, d: i32) -> i32 {
    if d == 0 {
        0
    } else {
        n.wrapping_div(d)
    }
}

// ---- chunk parsing -----------------------------------------------------

/// `do_get_vers_head_chunk` (`sdhd.c`).
unsafe fn do_get_vers_head_chunk(
    indata: *mut sceHardSynthVersionChunk,
    dinfo: &mut sdhd_info,
) -> u32 {
    dinfo.m_vers = core::ptr::null_mut();
    dinfo.m_head = core::ptr::null_mut();
    dinfo.m_prog = core::ptr::null_mut();
    dinfo.m_sset = core::ptr::null_mut();
    dinfo.m_smpl = core::ptr::null_mut();
    dinfo.m_vagi = core::ptr::null_mut();
    dinfo.m_vers = indata;
    if (*indata).Creator != 0x5343_4549 || (*indata).Type != 0x5665_7273 {
        dinfo.m_vers = core::ptr::null_mut();
        return E_HD_VERSION;
    }
    if ((*indata).chunkSize & 0x8000_0000) != 0 {
        dinfo.m_vers = core::ptr::null_mut();
        return E_HD_DATA;
    }
    dinfo.m_head = (indata as *mut u8).add((*indata).chunkSize as usize)
        as *mut sceHardSynthHeaderChunk;
    if (*dinfo.m_head).Creator != 0x5343_4549 || (*dinfo.m_head).Type != 0x4865_6164 {
        dinfo.m_vers = core::ptr::null_mut();
        dinfo.m_head = core::ptr::null_mut();
        return E_HD_DATA;
    }
    0
}

/// `do_get_prog_chunk` (`sdhd.c`).
unsafe fn do_get_prog_chunk(indata: *mut c_void, dinfo: &mut sdhd_info) -> u32 {
    if (*dinfo.m_head).programChunkAddr == 0xFFFF_FFFF {
        return E_HD_NO_PROG;
    }
    if ((*dinfo.m_head).programChunkAddr & 0x8000_0000) != 0 {
        return E_HD_DATA;
    }
    dinfo.m_prog = (indata as *mut u8).add((*dinfo.m_head).programChunkAddr as usize)
        as *mut sceHardSynthProgramChunk;
    if (*dinfo.m_prog).Creator != 0x5343_4549 || (*dinfo.m_prog).Type != 0x5072_6F67 {
        dinfo.m_prog = core::ptr::null_mut();
        return E_HD_DATA;
    }
    0
}

/// `do_get_sset_chunk` (`sdhd.c`).
unsafe fn do_get_sset_chunk(indata: *mut c_void, dinfo: &mut sdhd_info) -> u32 {
    if (*dinfo.m_head).sampleSetChunkAddr == 0xFFFF_FFFF {
        return E_HD_NO_SSET;
    }
    if ((*dinfo.m_head).sampleSetChunkAddr & 0x8000_0000) != 0 {
        return E_HD_DATA;
    }
    dinfo.m_sset = (indata as *mut u8).add((*dinfo.m_head).sampleSetChunkAddr as usize)
        as *mut sceHardSynthSampleSetChunk;
    if (*dinfo.m_sset).Creator != 0x5343_4549 || (*dinfo.m_sset).Type != 0x5373_6574 {
        dinfo.m_sset = core::ptr::null_mut();
        return E_HD_DATA;
    }
    0
}

/// `do_get_smpl_chunk` (`sdhd.c`).
unsafe fn do_get_smpl_chunk(indata: *mut c_void, dinfo: &mut sdhd_info) -> u32 {
    if (*dinfo.m_head).sampleChunkAddr == 0xFFFF_FFFF {
        return E_HD_NO_SMPL;
    }
    if ((*dinfo.m_head).sampleChunkAddr & 0x8000_0000) != 0 {
        return E_HD_DATA;
    }
    dinfo.m_smpl = (indata as *mut u8).add((*dinfo.m_head).sampleChunkAddr as usize)
        as *mut sceHardSynthSampleChunk;
    if (*dinfo.m_smpl).Creator != 0x5343_4549 || (*dinfo.m_smpl).Type != 0x536D_706C {
        dinfo.m_smpl = core::ptr::null_mut();
        return E_HD_DATA;
    }
    0
}

/// `do_get_vagi_chunk` (`sdhd.c`).
unsafe fn do_get_vagi_chunk(indata: *mut c_void, dinfo: &mut sdhd_info) -> u32 {
    if (*dinfo.m_head).vagInfoChunkAddr == 0xFFFF_FFFF {
        return E_HD_NO_VAGI;
    }
    if ((*dinfo.m_head).vagInfoChunkAddr & 0x8000_0000) != 0 {
        return E_HD_DATA;
    }
    dinfo.m_vagi = (indata as *mut u8).add((*dinfo.m_head).vagInfoChunkAddr as usize)
        as *mut sceHardSynthVagInfoChunk;
    if (*dinfo.m_vagi).Creator != 0x5343_4549 || (*dinfo.m_vagi).Type != 0x5661_6769 {
        dinfo.m_vagi = core::ptr::null_mut();
        return E_HD_DATA;
    }
    0
}

// ---- raw-to-public conversion -----------------------------------------

/// `do_copy_to_sdhd_program_param` (`sdhd.c`).
unsafe fn do_copy_to_sdhd_program_param(
    dst: *mut SceSdHdProgramParam,
    src: *const sceHardSynthProgramParam,
) {
    (*dst).nSplit = (*src).nSplit as u32;
    (*dst).progAttr = (*src).progAttr as u32;
    (*dst).common.volume = (*src).progVolume as u32;
    (*dst).common.panpot = (*src).progPanpot as i32;
    (*dst).common.transpose = (*src).progTranspose as i32;
    (*dst).common.detune = (*src).progDetune as i32;
    (*dst).keyFollow.pan = (*src).keyFollowPan as i32;
    (*dst).keyFollow.panCenter = (*src).keyFollowPanCenter as u32;
    (*dst).LFO.wavePitch = (*src).progLfoWave as u32;
    (*dst).LFO.waveAmp = (*src).progLfoWave2 as u32;
    (*dst).LFO.startPhasePitch = (*src).progLfoStartPhase as u32;
    (*dst).LFO.startPhaseAmp = (*src).progLfoStartPhase2 as u32;
    (*dst).LFO.phaseRandomPitch = (*src).progLfoPhaseRandom as u32;
    (*dst).LFO.phaseRandomAmp = (*src).progLfoPhaseRandom2 as u32;
    (*dst).LFO.cyclePitch = (*src).progLfoFreq as u32;
    (*dst).LFO.cycleAmp = (*src).progLfoFreq2 as u32;
    (*dst).LFO.pitchDepthUp = (*src).progLfoPitchDepth as i32;
    (*dst).LFO.pitchDepthDown = (*src).progLfoPitchDepth2 as i32;
    (*dst).LFO.midiPitchDepthUp = (*src).progLfoMidiPitchDepth as i32;
    (*dst).LFO.midiPitchDepthDown = (*src).progLfoMidiPitchDepth2 as i32;
    (*dst).LFO.ampDepthUp = (*src).progLfoAmpDepth as i32;
    (*dst).LFO.ampDepthDown = (*src).progLfoAmpDepth2 as i32;
    (*dst).LFO.midiAmpDepthUp = (*src).progLfoMidiAmpDepth as i32;
    (*dst).LFO.midiAmpDepthDown = (*src).progLfoMidiAmpDepth2 as i32;
}

/// `do_copy_to_sdhd_split_block` (`sdhd.c`).
unsafe fn do_copy_to_sdhd_split_block(
    dst: *mut SceSdHdSplitBlock,
    src: *const sceHardSynthSplitBlock,
) {
    (*dst).sampleSetIndex = (*src).sampleSetIndex as u32;
    (*dst).splitNumber = (*src).splitNumber as u32;
    (*dst).range.low = (*src).splitRangeLow as u32;
    (*dst).range.crossFade = (*src).splitCrossFade as u32;
    (*dst).range.high = (*src).splitRangeHigh as u32;
    (*dst).bendRange.low = (*src).splitBendRangeLow as u32;
    (*dst).bendRange.high = (*src).splitBendRangeHigh as u32;
    (*dst).keyFollow.pitch = (*src).keyFollowPitch as i32;
    (*dst).keyFollow.pitchCenter = (*src).keyFollowPitchCenter as u32;
    (*dst).keyFollow.amp = (*src).keyFollowAmp as i32;
    (*dst).keyFollow.ampCenter = (*src).keyFollowAmpCenter as u32;
    (*dst).keyFollow.pan = (*src).keyFollowPan as i32;
    (*dst).keyFollow.panCenter = (*src).keyFollowPanCenter as u32;
    (*dst).common.volume = (*src).splitVolume as u32;
    (*dst).common.panpot = (*src).splitPanpot as i32;
    (*dst).common.transpose = (*src).splitTranspose as i32;
    (*dst).common.detune = (*src).splitDetune as i32;
}

/// `do_copy_to_sdhd_set_param` (`sdhd.c`).
unsafe fn do_copy_to_sdhd_set_param(
    dst: *mut SceSdHdSampleSetParam,
    src: *const sceHardSynthSampleSetParam,
) {
    (*dst).velCurve = (*src).velCurve as u32;
    (*dst).velLimitLow = (*src).velLimitLow as u32;
    (*dst).velLimitHigh = (*src).velLimitHigh as u32;
    (*dst).nSample = (*src).nSample as u32;
}

/// `do_copy_to_sdhd_sample_param` (`sdhd.c`).
unsafe fn do_copy_to_sdhd_sample_param(
    dst: *mut SceSdHdSampleParam,
    src: *const sceHardSynthSampleParam,
) {
    (*dst).vagIndex = (*src).VagIndex as i32;
    (*dst).spuAttr = (*src).sampleSpuAttr as u32;
    (*dst).lfoAttr = (*src).sampleLfoAttr as u32;
    (*dst).velRange.low = (*src).velRangeLow as u32;
    (*dst).velRange.crossFade = (*src).velCrossFade as u32;
    (*dst).velRange.high = (*src).velRangeHigh as u32;
    (*dst).velFollow.pitch = (*src).velFollowPitch as i32;
    (*dst).velFollow.pitchCenter = (*src).velFollowPitchCenter as u32;
    (*dst).velFollow.pitchVelCurve = (*src).velFollowPitchVelCurve as u32;
    (*dst).velFollow.amp = (*src).velFollowAmp as i32;
    (*dst).velFollow.ampCenter = (*src).velFollowAmpCenter as u32;
    (*dst).velFollow.ampVelCurve = (*src).velFollowAmpVelCurve as u32;
    (*dst).common.baseNote = (*src).sampleBaseNote as u32;
    (*dst).common.detune = (*src).sampleDetune as i32;
    (*dst).common.panpot = (*src).samplePanpot as i32;
    (*dst).common.group = (*src).sampleGroup as u32;
    (*dst).common.priority = (*src).samplePriority as u32;
    (*dst).common.volume = (*src).sampleVolume as u32;
    (*dst).ADSR.ADSR1 = (*src).sampleAdsr1 as u32;
    (*dst).ADSR.ADSR2 = (*src).sampleAdsr2 as u32;
    (*dst).keyFollow.ar = (*src).keyFollowAr as i32;
    (*dst).keyFollow.arCenter = (*src).keyFollowArCenter as u32;
    (*dst).keyFollow.dr = (*src).keyFollowDr as i32;
    (*dst).keyFollow.drCenter = (*src).keyFollowDrCenter as u32;
    (*dst).keyFollow.sr = (*src).keyFollowSr as i32;
    (*dst).keyFollow.srCenter = (*src).keyFollowSrCenter as u32;
    (*dst).keyFollow.rr = (*src).keyFollowRr as i32;
    (*dst).keyFollow.rrCenter = (*src).keyFollowRrCenter as u32;
    (*dst).keyFollow.sl = (*src).keyFollowSl as i32;
    (*dst).keyFollow.slCenter = (*src).keyFollowSlCenter as u32;
    (*dst).LFO.pitchLFODelay = (*src).samplePitchLfoDelay as u32;
    (*dst).LFO.pitchLFOFade = (*src).samplePitchLfoFade as u32;
    (*dst).LFO.ampLFODelay = (*src).sampleAmpLfoDelay as u32;
    (*dst).LFO.ampLFOFade = (*src).sampleAmpLfoFade as u32;
}

/// `do_copy_to_sdhd_vag_info_param` (`sdhd.c`).
unsafe fn do_copy_to_sdhd_vag_info_param(
    dst: *mut SceSdHdVAGInfoParam,
    sz: u32,
    src: *const sceHardSynthVagParam,
) {
    (*dst).vagOffsetAddr = (*src).vagOffsetAddr;
    (*dst).vagSampleRate = (*src).vagSampleRate as u32;
    (*dst).vagSize = sz;
    (*dst).vagAttribute = (*src).vagAttribute as u32;
}

/// `do_get_vag_size` (`sdhd.c`).
unsafe fn do_get_vag_size(
    indata: *mut sceHardSynthVersionChunk,
    vagoffsaddr: *const u32,
) -> u32 {
    let mut dinfo = sdhd_info::new();

    if do_get_vers_head_chunk(indata, &mut dinfo) != 0
        || do_get_vagi_chunk(indata as *mut c_void, &mut dinfo) != 0
    {
        return 0;
    }
    let mut bodySize = (*dinfo.m_head).bodySize;

    let mut i: u32 = 0;
    while (*dinfo.m_vagi).maxVagInfoNumber >= i {
        let off = *(*dinfo.m_vagi).vagInfoOffsetAddr.as_ptr().add(i as usize);

        if off != 0xFFFF_FFFF {
            let vagparam = (dinfo.m_vagi as *mut u8).add(off as usize)
                as *mut sceHardSynthVagParam;

            if *vagoffsaddr < (*vagparam).vagOffsetAddr && (*vagparam).vagOffsetAddr < bodySize {
                bodySize = (*vagparam).vagOffsetAddr;
            }
        }
        i += 1;
    }
    bodySize.wrapping_sub(*vagoffsaddr)
}

/// `do_check_chunk_in_bounds` (`sdhd.c`).
unsafe fn do_check_chunk_in_bounds(
    indata: *mut c_void,
    dinfo: &sdhd_info,
    hdrmagic: u32,
    idx: u32,
) -> u32 {
    let _ = indata;
    match hdrmagic {
        0x536D_706C => {
            if dinfo.m_smpl.is_null() {
                return E_HD_DATA;
            }
            if (*dinfo.m_smpl).maxSampleNumber < idx {
                return E_HD_SMPL_RANGE;
            }
            if *(*dinfo.m_smpl).sampleOffsetAddr.as_ptr().add(idx as usize) == 0xFFFF_FFFF {
                return E_HD_SMPL_ENTRY;
            }
        }
        0x5373_6574 => {
            if dinfo.m_sset.is_null() {
                return E_HD_DATA;
            }
            if (*dinfo.m_sset).maxSampleSetNumber < idx {
                return E_HD_SSET_RANGE;
            }
            if *(*dinfo.m_sset).sampleSetOffsetAddr.as_ptr().add(idx as usize) == 0xFFFF_FFFF {
                return E_HD_SSET_RANGE;
            }
        }
        0x5661_6769 => {
            if dinfo.m_vagi.is_null() {
                return E_HD_DATA;
            }
            if (*dinfo.m_vagi).maxVagInfoNumber < idx {
                return E_HD_VAGI_RANGE;
            }
            if *(*dinfo.m_vagi).vagInfoOffsetAddr.as_ptr().add(idx as usize) == 0xFFFF_FFFF {
                return E_HD_VAGI_ENTRY;
            }
        }
        0x5072_6F67 => {
            if dinfo.m_prog.is_null() {
                return E_HD_DATA;
            }
            if (*dinfo.m_prog).maxProgramNumber < idx {
                return E_HD_PROG_RANGE;
            }
            if *(*dinfo.m_prog).programOffsetAddr.as_ptr().add(idx as usize) == 0xFFFF_FFFF {
                return E_HD_PROG_ENTRY;
            }
        }
        _ => {}
    }
    0
}

// ---- shared block walkers ---------------------------------------------

/// Body shared by the sample-set/sample/VAG cases of the two walkers:
/// walk `p_samplesetparam` and dispatch on `swcase` (6..=11).
unsafe fn walk_samples(
    buffer: *mut c_void,
    p_samplesetparam: *mut sceHardSynthSampleSetParam,
    swcase: u32,
    mode: u32,
    check_vel_limit: bool,
    velocity: u32,
    mut param: *mut *mut c_void,
) -> i32 {
    let mut idx1: i32 = 0;
    let mut p_sampleparam: *mut sceHardSynthSampleParam = core::ptr::null_mut();
    let mut p_vagparam: *mut sceHardSynthVagParam = core::ptr::null_mut();
    let mut j: i32 = 0;

    if check_vel_limit
        && (velocity < (*p_samplesetparam).velLimitLow as u32
            || velocity > (*p_samplesetparam).velLimitHigh as u32)
    {
        return 0;
    }
    let _ = mode;
    while j < (*p_samplesetparam).nSample as i32 {
        let sample_idx = *(*p_samplesetparam).sampleIndex.as_ptr().add(j as usize);

        if sample_idx != 0xFFFF
            && sceSdHdGetSampleParamAddr(buffer, sample_idx as u32, &mut p_sampleparam) == 0
            && velocity >= ((*p_sampleparam).velRangeLow & 0x7F) as u32
            && ((*p_sampleparam).velRangeHigh & 0x7F) as u32 >= velocity
        {
            match swcase {
                6 => idx1 += 1,
                7 => {
                    idx1 += 1;
                    *param = p_sampleparam as *mut c_void;
                    param = (param as *mut u8).add(core::mem::size_of::<*mut c_void>())
                        as *mut *mut c_void;
                }
                8 => {
                    idx1 += 1;
                    do_copy_to_sdhd_sample_param(
                        param as *mut SceSdHdSampleParam,
                        p_sampleparam,
                    );
                    param = (param as *mut u8).add(core::mem::size_of::<SceSdHdSampleParam>())
                        as *mut *mut c_void;
                }
                _ => {
                    if (*p_sampleparam).VagIndex != 0xFFFF
                        && sceSdHdGetVAGInfoParamAddr(
                            buffer,
                            (*p_sampleparam).VagIndex as u32,
                            &mut p_vagparam,
                        ) == 0
                    {
                        match swcase {
                            9 => idx1 += 1,
                            10 => {
                                idx1 += 1;
                                *param = p_vagparam as *mut c_void;
                                param = (param as *mut u8)
                                    .add(core::mem::size_of::<*mut c_void>())
                                    as *mut *mut c_void;
                            }
                            11 => {
                                idx1 += 1;
                                do_copy_to_sdhd_vag_info_param(
                                    param as *mut SceSdHdVAGInfoParam,
                                    do_get_vag_size(
                                        buffer as *mut sceHardSynthVersionChunk,
                                        &(*p_vagparam).vagOffsetAddr,
                                    ),
                                    p_vagparam,
                                );
                                param = (param as *mut u8)
                                    .add(core::mem::size_of::<SceSdHdVAGInfoParam>())
                                    as *mut *mut c_void;
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
        j += 1;
    }
    idx1
}

/// `do_get_common_block_ptr_note` (`sdhd.c`).
unsafe fn do_get_common_block_ptr_note(
    buffer: *mut c_void,
    programNumber: u32,
    swcase: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
    ptr: *mut *mut c_void,
) -> i32 {
    let mut idx1: i32 = 0;
    let mut i: i32 = 0;
    let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();
    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam = core::ptr::null_mut();
    let mut ptr = ptr;

    if sceSdHdGetProgramParamAddr(buffer, programNumber, &mut p_programparam) != 0
        || (*p_programparam).splitBlockAddr == 0xFFFF_FFFF
    {
        return 0;
    }
    while i < (*p_programparam).nSplit as i32 {
        let p_splitblock = ((p_programparam as *mut u8)
            .add((*p_programparam).splitBlockAddr as usize))
            .add((*p_programparam).sizeSplitBlock as usize * i as usize)
            as *mut sceHardSynthSplitBlock;
        if noteNumber < ((*p_splitblock).splitRangeLow & 0x7F) as u32
            || noteNumber > ((*p_splitblock).splitRangeHigh & 0x7F) as u32
        {
            i += 1;
            continue;
        }
        match swcase {
            0 => idx1 += 1,
            1 => {
                idx1 += 1;
                *ptr = p_splitblock as *mut c_void;
                ptr = (ptr as *mut u8).add(core::mem::size_of::<*mut c_void>())
                    as *mut *mut c_void;
            }
            2 => {
                idx1 += 1;
                do_copy_to_sdhd_split_block(ptr as *mut SceSdHdSplitBlock, p_splitblock);
                ptr = (ptr as *mut u8).add(core::mem::size_of::<SceSdHdSplitBlock>())
                    as *mut *mut c_void;
            }
            _ => {
                if (*p_splitblock).sampleSetIndex != 0xFFFF
                    && sceSdHdGetSampleSetParamAddr(
                        buffer,
                        (*p_splitblock).sampleSetIndex as u32,
                        &mut p_samplesetparam,
                    ) == 0
                {
                    match swcase {
                        3 => idx1 += 1,
                        4 => {
                            idx1 += 1;
                            *ptr = p_samplesetparam as *mut c_void;
                            ptr = (ptr as *mut u8)
                                .add(core::mem::size_of::<*mut c_void>())
                                as *mut *mut c_void;
                        }
                        5 => {
                            idx1 += 1;
                            do_copy_to_sdhd_set_param(
                                ptr as *mut SceSdHdSampleSetParam,
                                p_samplesetparam,
                            );
                            ptr = (ptr as *mut u8)
                                .add(core::mem::size_of::<SceSdHdSampleSetParam>())
                                as *mut *mut c_void;
                        }
                        _ => match mode {
                            0 => {
                                idx1 += walk_samples(
                                    buffer,
                                    p_samplesetparam,
                                    swcase,
                                    mode,
                                    true,
                                    velocity,
                                    ptr,
                                );
                            }
                            1 => {
                                idx1 += walk_samples(
                                    buffer,
                                    p_samplesetparam,
                                    swcase,
                                    mode,
                                    false,
                                    velocity,
                                    ptr,
                                );
                            }
                            _ => {}
                        },
                    }
                }
            }
        }
        i += 1;
    }
    idx1
}

/// `do_get_common_block_ptr` (`sdhd.c`).
unsafe fn do_get_common_block_ptr(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    swcase: u32,
    velocity: u32,
    mode: u32,
    param: *mut *mut c_void,
) -> i32 {
    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam = core::ptr::null_mut();

    if sceSdHdGetSampleSetParamAddr(buffer, sampleSetNumber, &mut p_samplesetparam) != 0 {
        return 0;
    }
    match mode {
        0 | 1 => walk_samples(
            buffer,
            p_samplesetparam,
            swcase,
            mode,
            mode == 0,
            velocity,
            param,
        ),
        _ => 0,
    }
}

// ---- exported API ------------------------------------------------------

/// `sceSdHdGetMaxProgramNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxProgramNumber(buffer: *mut c_void) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_prog_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    (*dinfo.m_prog).maxProgramNumber as i32
}

/// `sceSdHdGetMaxSampleSetNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxSampleSetNumber(buffer: *mut c_void) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_sset_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    (*dinfo.m_sset).maxSampleSetNumber as i32
}

/// `sceSdHdGetMaxSampleNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxSampleNumber(buffer: *mut c_void) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_smpl_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    (*dinfo.m_smpl).maxSampleNumber as i32
}

/// `sceSdHdGetMaxVAGInfoNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxVAGInfoNumber(buffer: *mut c_void) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_vagi_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    (*dinfo.m_vagi).maxVagInfoNumber as i32
}

/// `sceSdHdGetProgramParamAddr`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetProgramParamAddr(
    buffer: *mut c_void,
    programNumber: u32,
    ptr: *mut *mut sceHardSynthProgramParam,
) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_prog_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    result = do_check_chunk_in_bounds(buffer, &dinfo, 0x5072_6F67, programNumber);
    if result != 0 {
        return result as i32;
    }
    *ptr = (dinfo.m_prog as *mut u8)
        .add(*(*dinfo.m_prog).programOffsetAddr.as_ptr().add(programNumber as usize) as usize)
        as *mut sceHardSynthProgramParam;
    0
}

/// `sceSdHdGetProgramParam`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetProgramParam(
    buffer: *mut c_void,
    programNumber: u32,
    param: *mut SceSdHdProgramParam,
) -> i32 {
    let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();
    let result = sceSdHdGetProgramParamAddr(buffer, programNumber, &mut p_programparam);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_program_param(param, p_programparam);
    0
}

/// `sceSdHdGetSplitBlockAddr`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockAddr(
    buffer: *mut c_void,
    programNumber: u32,
    splitBlockNumber: u32,
    theParamPtr: *mut *mut sceHardSynthSplitBlock,
) -> i32 {
    let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();
    let result = sceSdHdGetProgramParamAddr(buffer, programNumber, &mut p_programparam);

    if result != 0 {
        return result;
    }
    if (*p_programparam).splitBlockAddr == 0xFFFF_FFFF {
        return E_HD_NO_SPLIT as i32;
    }
    if ((*p_programparam).nSplit as u32).wrapping_sub(1) < splitBlockNumber {
        return E_HD_SPLIT_RANGE as i32;
    }
    *theParamPtr = (p_programparam as *mut u8)
        .add((*p_programparam).splitBlockAddr as usize)
        .add((*p_programparam).sizeSplitBlock as usize * splitBlockNumber as usize)
        as *mut sceHardSynthSplitBlock;
    0
}

/// `sceSdHdGetSplitBlock`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlock(
    buffer: *mut c_void,
    programNumber: u32,
    splitBlockNumber: u32,
    param: *mut SceSdHdSplitBlock,
) -> i32 {
    let mut p_splitblock: *mut sceHardSynthSplitBlock = core::ptr::null_mut();
    let result = sceSdHdGetSplitBlockAddr(buffer, programNumber, splitBlockNumber, &mut p_splitblock);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_split_block(param, p_splitblock);
    0
}

/// `sceSdHdGetSampleSetParamAddr`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleSetParamAddr(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    ptr: *mut *mut sceHardSynthSampleSetParam,
) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_sset_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    result = do_check_chunk_in_bounds(buffer, &dinfo, 0x5373_6574, sampleSetNumber);
    if result != 0 {
        return result as i32;
    }
    *ptr = (dinfo.m_sset as *mut u8)
        .add(*(*dinfo.m_sset).sampleSetOffsetAddr.as_ptr().add(sampleSetNumber as usize) as usize)
        as *mut sceHardSynthSampleSetParam;
    0
}

/// `sceSdHdGetSampleSetParam`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleSetParam(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    param: *mut SceSdHdSampleSetParam,
) -> i32 {
    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam = core::ptr::null_mut();
    let result = sceSdHdGetSampleSetParamAddr(buffer, sampleSetNumber, &mut p_samplesetparam);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_set_param(param, p_samplesetparam);
    0
}

/// `sceSdHdGetSampleParamAddr`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamAddr(
    buffer: *mut c_void,
    sampleNumber: u32,
    ptr: *mut *mut sceHardSynthSampleParam,
) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_smpl_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    result = do_check_chunk_in_bounds(buffer, &dinfo, 0x536D_706C, sampleNumber);
    if result != 0 {
        return result as i32;
    }
    *ptr = (dinfo.m_smpl as *mut u8)
        .add(*(*dinfo.m_smpl).sampleOffsetAddr.as_ptr().add(sampleNumber as usize) as usize)
        as *mut sceHardSynthSampleParam;
    0
}

/// `sceSdHdGetSampleParam`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParam(
    buffer: *mut c_void,
    sampleNumber: u32,
    param: *mut SceSdHdSampleParam,
) -> i32 {
    let mut p_sampleparam: *mut sceHardSynthSampleParam = core::ptr::null_mut();
    let result = sceSdHdGetSampleParamAddr(buffer, sampleNumber, &mut p_sampleparam);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_sample_param(param, p_sampleparam);
    0
}

/// `sceSdHdGetVAGInfoParamAddr`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamAddr(
    buffer: *mut c_void,
    vagInfoNumber: u32,
    ptr: *mut *mut sceHardSynthVagParam,
) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_vagi_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    result = do_check_chunk_in_bounds(buffer, &dinfo, 0x5661_6769, vagInfoNumber);
    if result != 0 {
        return result as i32;
    }
    *ptr = (dinfo.m_vagi as *mut u8)
        .add(*(*dinfo.m_vagi).vagInfoOffsetAddr.as_ptr().add(vagInfoNumber as usize) as usize)
        as *mut sceHardSynthVagParam;
    0
}

/// `sceSdHdGetVAGInfoParam`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParam(
    buffer: *mut c_void,
    vagInfoNumber: u32,
    param: *mut SceSdHdVAGInfoParam,
) -> i32 {
    let mut p_vagparam: *mut sceHardSynthVagParam = core::ptr::null_mut();
    let result = sceSdHdGetVAGInfoParamAddr(buffer, vagInfoNumber, &mut p_vagparam);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_vag_info_param(
        param,
        do_get_vag_size(
            buffer as *mut sceHardSynthVersionChunk,
            &(*p_vagparam).vagOffsetAddr,
        ),
        p_vagparam,
    );
    0
}

/// `sceSdHdCheckProgramNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdCheckProgramNumber(
    buffer: *mut c_void,
    programNumber: u32,
) -> i32 {
    let mut dinfo = sdhd_info::new();
    let mut result =
        do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    result = do_get_prog_chunk(buffer, &mut dinfo);
    if result != 0 {
        return result as i32;
    }
    do_check_chunk_in_bounds(buffer, &dinfo, 0x5072_6F67, programNumber) as i32
}

/// `sceSdHdGetSplitBlockCountByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockCountByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        0,
        noteNumber,
        0,
        0,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetSplitBlockAddrByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockAddrByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    ptr: *mut *mut sceHardSynthSplitBlock,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        1,
        noteNumber,
        0,
        0,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetSplitBlockByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    param: *mut SceSdHdSplitBlock,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        2,
        noteNumber,
        0,
        0,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleSetParamCountByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleSetParamCountByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        3,
        noteNumber,
        0,
        0,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetSampleSetParamAddrByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleSetParamAddrByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    ptr: *mut *mut sceHardSynthSampleSetParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        4,
        noteNumber,
        0,
        0,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleSetParamByNote`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleSetParamByNote(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    param: *mut SceSdHdSampleSetParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        5,
        noteNumber,
        0,
        0,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleParamCountByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamCountByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        6,
        noteNumber,
        velocity,
        mode,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetSampleParamAddrByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamAddrByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
    ptr: *mut *mut sceHardSynthSampleParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        7,
        noteNumber,
        velocity,
        mode,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleParamByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
    param: *mut SceSdHdSampleParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        8,
        noteNumber,
        velocity,
        mode,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetVAGInfoParamCountByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamCountByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        9,
        noteNumber,
        velocity,
        mode,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetVAGInfoParamAddrByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamAddrByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
    ptr: *mut *mut sceHardSynthVagParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        0xA,
        noteNumber,
        velocity,
        mode,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetVAGInfoParamByNoteVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamByNoteVelocity(
    buffer: *mut c_void,
    programNumber: u32,
    noteNumber: u32,
    velocity: u32,
    mode: u32,
    param: *mut SceSdHdVAGInfoParam,
) -> i32 {
    do_get_common_block_ptr_note(
        buffer,
        programNumber,
        0xB,
        noteNumber,
        velocity,
        mode,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleParamCountByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamCountByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        6,
        velocity,
        mode,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetSampleParamAddrByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamAddrByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
    ptr: *mut *mut sceHardSynthSampleParam,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        7,
        velocity,
        mode,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetSampleParamByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleParamByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
    param: *mut SceSdHdSampleParam,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        8,
        velocity,
        mode,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetVAGInfoParamCountByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamCountByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        9,
        velocity,
        mode,
        core::ptr::null_mut(),
    )
}

/// `sceSdHdGetVAGInfoParamAddrByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamAddrByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
    ptr: *mut *mut sceHardSynthVagParam,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        0xA,
        velocity,
        mode,
        ptr as *mut *mut c_void,
    )
}

/// `sceSdHdGetVAGInfoParamByVelocity`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamByVelocity(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    velocity: u32,
    mode: u32,
    param: *mut SceSdHdVAGInfoParam,
) -> i32 {
    do_get_common_block_ptr(
        buffer,
        sampleSetNumber,
        0xB,
        velocity,
        mode,
        param as *mut *mut c_void,
    )
}

/// `sceSdHdGetVAGInfoParamAddrBySampleNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamAddrBySampleNumber(
    buffer: *mut c_void,
    sampleNumber: u32,
    ptr: *mut *mut sceHardSynthVagParam,
) -> i32 {
    let mut p_sampleparam: *mut sceHardSynthSampleParam = core::ptr::null_mut();
    let result = sceSdHdGetSampleParamAddr(buffer, sampleNumber, &mut p_sampleparam);

    if result != 0 {
        return result;
    }
    if (*p_sampleparam).VagIndex == 0xFFFF {
        return E_HD_NO_SMPL_INDEX as i32;
    }
    sceSdHdGetVAGInfoParamAddr(buffer, (*p_sampleparam).VagIndex as u32, ptr)
}

/// `sceSdHdGetVAGInfoParamBySampleNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGInfoParamBySampleNumber(
    buffer: *mut c_void,
    sampleNumber: u32,
    param: *mut SceSdHdVAGInfoParam,
) -> i32 {
    let mut p_vagparam: *mut sceHardSynthVagParam = core::ptr::null_mut();
    let result = sceSdHdGetVAGInfoParamAddrBySampleNumber(buffer, sampleNumber, &mut p_vagparam);

    if result != 0 {
        return result;
    }
    do_copy_to_sdhd_vag_info_param(
        param,
        do_get_vag_size(
            buffer as *mut sceHardSynthVersionChunk,
            &(*p_vagparam).vagOffsetAddr,
        ),
        p_vagparam,
    );
    0
}

/// `sceSdHdGetSplitBlockNumberBySplitNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockNumberBySplitNumber(
    buffer: *mut c_void,
    programNumber: u32,
    splitNumber: u32,
) -> i32 {
    let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();
    let result = sceSdHdGetProgramParamAddr(buffer, programNumber, &mut p_programparam);

    if result != 0 {
        return result;
    }
    if (*p_programparam).splitBlockAddr == 0xFFFF_FFFF {
        return E_HD_NO_SPLIT as i32;
    }
    let mut splitblock = (p_programparam as *mut u8)
        .add((*p_programparam).splitBlockAddr as usize) as *mut sceHardSynthSplitBlock;
    let mut i: i32 = 0;
    while i < (*p_programparam).nSplit as i32 {
        if splitNumber == (*splitblock).splitNumber as u32 {
            return i;
        }
        splitblock = (splitblock as *mut u8)
            .add((*p_programparam).sizeSplitBlock as usize)
            as *mut sceHardSynthSplitBlock;
        i += 1;
    }
    E_HD_NO_SPLIT_NUMBER as i32
}

/// `sceSdHdGetVAGSize`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetVAGSize(buffer: *mut c_void, vagInfoNumber: u32) -> i32 {
    let mut p_vagparam: *mut sceHardSynthVagParam = core::ptr::null_mut();
    let result = sceSdHdGetVAGInfoParamAddr(buffer, vagInfoNumber, &mut p_vagparam);

    if result != 0 {
        return result;
    }
    do_get_vag_size(
        buffer as *mut sceHardSynthVersionChunk,
        &(*p_vagparam).vagOffsetAddr,
    ) as i32
}

/// `sceSdHdGetSplitBlockCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSplitBlockCount(
    buffer: *mut c_void,
    programNumber: u32,
) -> i32 {
    let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();
    let result = sceSdHdGetProgramParamAddr(buffer, programNumber, &mut p_programparam);

    if result != 0 {
        return result;
    }
    (*p_programparam).nSplit as i32
}

/// `sceSdHdGetMaxSplitBlockCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxSplitBlockCount(buffer: *mut c_void) -> i32 {
    let mut curminval: i32 = 0;
    let retres = sceSdHdGetMaxProgramNumber(buffer) as u32;

    if (retres & 0x8000_0000) != 0 {
        return 0;
    }
    let mut i: u32 = 0;
    while i < retres {
        let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();

        if sceSdHdGetProgramParamAddr(buffer, i, &mut p_programparam) == 0 {
            let mut j: u32 = 0;
            while j < (*p_programparam).nSplit as u32 {
                let mut p_splitblock: *mut sceHardSynthSplitBlock = core::ptr::null_mut();

                if sceSdHdGetSplitBlockAddr(buffer, i, j, &mut p_splitblock) == 0 {
                    let curval1 = sceSdHdGetSplitBlockCountByNote(
                        buffer,
                        i,
                        ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                    );

                    curminval = if curminval < curval1 { curval1 } else { curminval };
                    let curval2 = sceSdHdGetSplitBlockCountByNote(
                        buffer,
                        i,
                        ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                    );

                    curminval = if curminval < curval2 { curval2 } else { curminval };
                }
                j += 1;
            }
        }
        i += 1;
    }
    curminval
}

/// `sceSdHdGetMaxSampleSetParamCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxSampleSetParamCount(buffer: *mut c_void) -> i32 {
    let mut curminval: i32 = 0;
    let retres = sceSdHdGetMaxProgramNumber(buffer) as u32;

    if (retres & 0x8000_0000) != 0 {
        return 0;
    }
    let mut i: u32 = 0;
    while i < retres {
        let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();

        if sceSdHdGetProgramParamAddr(buffer, i, &mut p_programparam) == 0 {
            let mut j: u32 = 0;
            while j < (*p_programparam).nSplit as u32 {
                let mut p_splitblock: *mut sceHardSynthSplitBlock = core::ptr::null_mut();

                if sceSdHdGetSplitBlockAddr(buffer, i, j, &mut p_splitblock) == 0 {
                    let curval1 = sceSdHdGetSampleSetParamCountByNote(
                        buffer,
                        i,
                        ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                    );

                    curminval = if curminval < curval1 { curval1 } else { curminval };
                    let curval2 = sceSdHdGetSampleSetParamCountByNote(
                        buffer,
                        i,
                        ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                    );

                    curminval = if curminval < curval2 { curval2 } else { curminval };
                }
                j += 1;
            }
        }
        i += 1;
    }
    curminval
}

/// `sceSdHdGetMaxSampleParamCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxSampleParamCount(buffer: *mut c_void) -> i32 {
    let mut curminval: i32 = 0;
    let retres = sceSdHdGetMaxProgramNumber(buffer) as u32;

    if (retres & 0x8000_0000) != 0 {
        return 0;
    }
    let mut i: u32 = 0;
    while i < retres {
        let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();

        if sceSdHdGetProgramParamAddr(buffer, i, &mut p_programparam) == 0 {
            let mut j: u32 = 0;
            while j < (*p_programparam).nSplit as u32 {
                let mut p_splitblock: *mut sceHardSynthSplitBlock = core::ptr::null_mut();

                if sceSdHdGetSplitBlockAddr(buffer, i, j, &mut p_splitblock) == 0 {
                    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam =
                        core::ptr::null_mut();

                    if sceSdHdGetSampleSetParamAddr(
                        buffer,
                        (*p_splitblock).sampleSetIndex as u32,
                        &mut p_samplesetparam,
                    ) == 0
                    {
                        let mut k: u32 = 0;
                        while k < (*p_samplesetparam).nSample as u32 {
                            let mut p_sampleparam: *mut sceHardSynthSampleParam =
                                core::ptr::null_mut();
                            let sample_num = sceSdHdGetSampleNumberBySampleIndex(
                                buffer,
                                (*p_splitblock).sampleSetIndex as u32,
                                k,
                            ) as u32;

                            if sceSdHdGetSampleParamAddr(buffer, sample_num, &mut p_sampleparam)
                                == 0
                            {
                                let curval1 = sceSdHdGetSampleParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeLow & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval1 { curval1 } else { curminval };
                                let curval2 = sceSdHdGetSampleParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeHigh & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval2 { curval2 } else { curminval };
                                let curval3 = sceSdHdGetSampleParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeLow & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval3 { curval3 } else { curminval };
                                let curval4 = sceSdHdGetSampleParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeHigh & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval4 { curval4 } else { curminval };
                            }
                            k += 1;
                        }
                    }
                }
                j += 1;
            }
        }
        i += 1;
    }
    curminval
}

/// `sceSdHdGetMaxVAGInfoParamCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetMaxVAGInfoParamCount(buffer: *mut c_void) -> i32 {
    let mut curminval: i32 = 0;
    let retres = sceSdHdGetMaxProgramNumber(buffer) as u32;

    if (retres & 0x8000_0000) != 0 {
        return 0;
    }
    let mut i: u32 = 0;
    while i < retres {
        let mut p_programparam: *mut sceHardSynthProgramParam = core::ptr::null_mut();

        if sceSdHdGetProgramParamAddr(buffer, i, &mut p_programparam) == 0 {
            let mut j: u32 = 0;
            while j < (*p_programparam).nSplit as u32 {
                let mut p_splitblock: *mut sceHardSynthSplitBlock = core::ptr::null_mut();

                if sceSdHdGetSplitBlockAddr(buffer, i, j, &mut p_splitblock) == 0 {
                    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam =
                        core::ptr::null_mut();

                    if sceSdHdGetSampleSetParamAddr(
                        buffer,
                        (*p_splitblock).sampleSetIndex as u32,
                        &mut p_samplesetparam,
                    ) == 0
                    {
                        let mut k: u32 = 0;
                        while k < (*p_samplesetparam).nSample as u32 {
                            let mut p_sampleparam: *mut sceHardSynthSampleParam =
                                core::ptr::null_mut();
                            let sample_num = sceSdHdGetSampleNumberBySampleIndex(
                                buffer,
                                (*p_splitblock).sampleSetIndex as u32,
                                k,
                            ) as u32;

                            if sceSdHdGetSampleParamAddr(buffer, sample_num, &mut p_sampleparam)
                                == 0
                            {
                                let curval1 = sceSdHdGetVAGInfoParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeLow & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval1 { curval1 } else { curminval };
                                let curval2 = sceSdHdGetVAGInfoParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeLow & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeHigh & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval2 { curval2 } else { curminval };
                                let curval3 = sceSdHdGetVAGInfoParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeLow & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval3 { curval3 } else { curminval };
                                let curval4 = sceSdHdGetVAGInfoParamCountByNoteVelocity(
                                    buffer,
                                    i,
                                    ((*p_splitblock).splitRangeHigh & 0x7F) as u32,
                                    ((*p_sampleparam).velRangeHigh & 0x7F) as u32,
                                    1,
                                );

                                curminval = if curminval < curval4 { curval4 } else { curminval };
                            }
                            k += 1;
                        }
                    }
                }
                j += 1;
            }
        }
        i += 1;
    }
    curminval
}

/// `sceSdHdModifyVelocity`.
#[no_mangle]
pub extern "C" fn sceSdHdModifyVelocity(curveType: u32, velocity: i32) -> i32 {
    let mut velocity = velocity;

    match curveType {
        1 => 128 - velocity,
        2 => {
            velocity = c_div(velocity.wrapping_mul(velocity), 0x7F);
            if velocity != 0 {
                velocity
            } else {
                1
            }
        }
        3 => {
            velocity = c_div(velocity.wrapping_mul(velocity), 0x7F);
            velocity = if velocity != 0 { velocity } else { 1 };
            128 - velocity
        }
        4 => {
            velocity = (128 - velocity).wrapping_mul(128 - velocity);
            velocity = c_div(velocity, 0x7F) & 0x3FF_FFFF;
            velocity = if velocity != 0 { velocity } else { 1 };
            128 - velocity
        }
        5 => {
            velocity = 128 - velocity;
            velocity = c_div(velocity.wrapping_mul(velocity), 0x7F);
            if velocity != 0 {
                velocity
            } else {
                1
            }
        }
        _ => velocity,
    }
}

/// `sceSdHdModifyVelocityLFO`.
#[no_mangle]
pub extern "C" fn sceSdHdModifyVelocityLFO(
    curveType: u32,
    velocity: i32,
    center: i32,
) -> i32 {
    let center = if center >= 0 {
        if center >= 128 {
            127
        } else {
            center
        }
    } else {
        0
    };
    let velocity = if velocity >= 0 {
        if velocity >= 128 {
            127
        } else {
            velocity
        }
    } else {
        0
    };
    let mut calc5: i32 = 0;
    let calcb: i32;

    match curveType {
        1 => {
            calc5 = (center - velocity) << 16;
            calc5 = c_div(calc5, 126) - (((calc5 as u32) >> 31) as i32);
        }
        2 => {
            calc5 = c_div((velocity - 1) << 15, 126).wrapping_mul(c_div((velocity - 1) << 15, 126))
                - c_div((center - 1) << 15, 126).wrapping_mul(c_div((center - 1) << 15, 126));
            calc5 = if calc5 < 0 {
                (calc5 + 0x3FFF) >> 14
            } else {
                calc5 >> 14
            };
        }
        3 => {
            calc5 = c_div(
                c_div((velocity - 1) << 15, 126).wrapping_mul(c_div((velocity - 1) << 15, 126)),
                -16384,
            ) - c_div(
                c_div((center - 1) << 15, 126).wrapping_mul(c_div((center - 1) << 15, 126)),
                -16384,
            );
        }
        4 => {
            calc5 = c_div(
                (0x10000 - c_div((center - 1) << 15, 126))
                    .wrapping_mul(0x10000 - c_div((center - 1) << 15, 126)),
                0x4000,
            ) - c_div(
                (0x10000 - c_div((velocity - 1) << 15, 126))
                    .wrapping_mul(0x10000 - c_div((velocity - 1) << 15, 126)),
                0x4000,
            );
        }
        5 => {
            calc5 = c_div(
                (0x10000 - c_div((velocity - 1) << 15, 126))
                    .wrapping_mul(0x10000 - c_div((velocity - 1) << 15, 126)),
                0x4000,
            ) - c_div(
                (0x10000 - c_div((center - 1) << 15, 126))
                    .wrapping_mul(0x10000 - c_div((center - 1) << 15, 126)),
                0x4000,
            );
        }
        6 => {
            if velocity != center {
                calc5 = if center >= velocity { center - 1 } else { 127 - center };
                calcb = (velocity - center) << 16;
                calc5 = c_div(calcb, calc5);
            }
        }
        7 => {
            if velocity != center {
                calc5 = if center >= velocity { center - 1 } else { 127 - center };
                calcb = (center - velocity) << 16;
                calc5 = c_div(calcb, calc5);
            }
        }
        8 => {
            if velocity != center {
                calcb = (velocity - center) << 15;
                if center >= velocity {
                    calc5 = c_div(
                        c_div(calcb, center - 1).wrapping_mul(c_div(calcb, center - 1)),
                        -16384,
                    );
                } else {
                    calc5 = 127 - center;
                    calc5 = c_div(calcb, calc5).wrapping_mul(c_div(calcb, calc5));
                    calc5 = if calc5 < 0 {
                        (calc5 + 0x3FFF) >> 14
                    } else {
                        calc5 >> 14
                    };
                }
            }
        }
        9 => {
            if velocity != center {
                calcb = (velocity - center) << 15;
                if center >= velocity {
                    calc5 = c_div(
                        c_div(calcb, center - 1)
                            .wrapping_add(0x8000)
                            .wrapping_mul(c_div(calcb, center - 1).wrapping_add(0x8000)),
                        0x4000,
                    ) - 0x10000;
                } else {
                    calc5 = 127 - center;
                    calc5 = (0x8000 - c_div(calcb, calc5))
                        .wrapping_mul(0x8000 - c_div(calcb, calc5));
                    calc5 = 0x10000
                        - if calc5 < 0 {
                            (calc5 + 0x3FFF) >> 14
                        } else {
                            calc5 >> 14
                        };
                }
            }
        }
        _ => {
            calc5 = (velocity - center) << 16;
            calc5 = c_div(calc5, 126) - (((calc5 as u32) >> 31) as i32);
        }
    }
    if calc5 < -65536 {
        -65536
    } else if calc5 > 0xFFFF {
        0xFFFF
    } else {
        calc5
    }
}

/// `sceSdHdGetValidProgramNumberCount`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetValidProgramNumberCount(buffer: *mut c_void) -> i32 {
    let mut validcnt: i32 = 0;
    let mut dinfo = sdhd_info::new();
    let result = do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    let result = do_get_prog_chunk(buffer, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    let mut i: u32 = 0;
    while (*dinfo.m_prog).maxProgramNumber >= i {
        if *(*dinfo.m_prog).programOffsetAddr.as_ptr().add(i as usize) != 0xFFFF_FFFF {
            validcnt += 1;
        }
        i += 1;
    }
    validcnt
}

/// `sceSdHdGetValidProgramNumber`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetValidProgramNumber(
    buffer: *mut c_void,
    ptr: *mut u32,
) -> i32 {
    let mut validcnt: i32 = 0;
    let mut dinfo = sdhd_info::new();
    let result = do_get_vers_head_chunk(buffer as *mut sceHardSynthVersionChunk, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    let result = do_get_prog_chunk(buffer, &mut dinfo);

    if result != 0 {
        return result as i32;
    }
    let mut i: u32 = 0;
    while (*dinfo.m_prog).maxProgramNumber >= i {
        if *(*dinfo.m_prog).programOffsetAddr.as_ptr().add(i as usize) != 0xFFFF_FFFF {
            *ptr.add(validcnt as usize) = i;
            validcnt += 1;
        }
        i += 1;
    }
    validcnt
}

/// `sceSdHdGetSampleNumberBySampleIndex`.
#[no_mangle]
pub unsafe extern "C" fn sceSdHdGetSampleNumberBySampleIndex(
    buffer: *mut c_void,
    sampleSetNumber: u32,
    sampleIndexNumber: u32,
) -> i32 {
    let mut p_samplesetparam: *mut sceHardSynthSampleSetParam = core::ptr::null_mut();
    let result = sceSdHdGetSampleSetParamAddr(buffer, sampleSetNumber, &mut p_samplesetparam);

    if result != 0 {
        return result;
    }
    if ((*p_samplesetparam).nSample as u32).wrapping_sub(1) < sampleIndexNumber {
        0x9006
    } else {
        *(*p_samplesetparam).sampleIndex.as_ptr().add(sampleIndexNumber as usize) as i32
    }
}

/// Empty export slot (`_retonly` in exports.tab).
#[no_mangle]
pub extern "C" fn _retonly() {}

// ---- export table ------------------------------------------------------

extern "C" {
    static _exp_sdhd: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_sdhd))
}

/// `int _start(int ac, char *av[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, _av: *mut *mut u8) -> i32 {
    let mut state = 0i32;

    if ac < 0 {
        unsafe {
            CpuSuspendIntr(&mut state);
        }
        let regres = unsafe { ReleaseLibraryEntries(exp_ptr()) };
        unsafe {
            CpuResumeIntr(state);
        }
        return if regres == 0 {
            MODULE_NO_RESIDENT_END
        } else {
            MODULE_REMOVABLE_END
        };
    }
    unsafe {
        CpuSuspendIntr(&mut state);
    }
    let regres = unsafe { RegisterLibraryEntries(exp_ptr()) };
    unsafe {
        CpuResumeIntr(state);
    }
    if regres != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sdhd\n",
    "_exp_sdhd:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"sdhd\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceSdHdGetMaxProgramNumber\n",
    ".word sceSdHdGetMaxSampleSetNumber\n",
    ".word sceSdHdGetMaxSampleNumber\n",
    ".word sceSdHdGetMaxVAGInfoNumber\n",
    ".word sceSdHdGetProgramParamAddr\n",
    ".word sceSdHdGetProgramParam\n",
    ".word sceSdHdGetSplitBlockAddr\n",
    ".word sceSdHdGetSplitBlock\n",
    ".word sceSdHdGetSampleSetParamAddr\n",
    ".word sceSdHdGetSampleSetParam\n",
    ".word sceSdHdGetSampleParamAddr\n",
    ".word sceSdHdGetSampleParam\n",
    ".word sceSdHdGetVAGInfoParamAddr\n",
    ".word sceSdHdGetVAGInfoParam\n",
    ".word sceSdHdCheckProgramNumber\n",
    ".word sceSdHdGetSplitBlockCountByNote\n",
    ".word sceSdHdGetSplitBlockAddrByNote\n",
    ".word sceSdHdGetSplitBlockByNote\n",
    ".word sceSdHdGetSampleSetParamCountByNote\n",
    ".word sceSdHdGetSampleSetParamAddrByNote\n",
    ".word sceSdHdGetSampleSetParamByNote\n",
    ".word sceSdHdGetSampleParamCountByNoteVelocity\n",
    ".word sceSdHdGetSampleParamAddrByNoteVelocity\n",
    ".word sceSdHdGetSampleParamByNoteVelocity\n",
    ".word sceSdHdGetVAGInfoParamCountByNoteVelocity\n",
    ".word sceSdHdGetVAGInfoParamAddrByNoteVelocity\n",
    ".word sceSdHdGetVAGInfoParamByNoteVelocity\n",
    ".word sceSdHdGetSampleParamCountByVelocity\n",
    ".word sceSdHdGetSampleParamAddrByVelocity\n",
    ".word sceSdHdGetSampleParamByVelocity\n",
    ".word sceSdHdGetVAGInfoParamCountByVelocity\n",
    ".word sceSdHdGetVAGInfoParamAddrByVelocity\n",
    ".word sceSdHdGetVAGInfoParamByVelocity\n",
    ".word sceSdHdGetVAGInfoParamAddrBySampleNumber\n",
    ".word sceSdHdGetVAGInfoParamBySampleNumber\n",
    ".word sceSdHdGetSplitBlockNumberBySplitNumber\n",
    ".word sceSdHdGetVAGSize\n",
    ".word sceSdHdGetSplitBlockCount\n",
    ".word sceSdHdGetMaxSplitBlockCount\n",
    ".word sceSdHdGetMaxSampleSetParamCount\n",
    ".word sceSdHdGetMaxSampleParamCount\n",
    ".word sceSdHdGetMaxVAGInfoParamCount\n",
    ".word sceSdHdModifyVelocity\n",
    ".word sceSdHdModifyVelocityLFO\n",
    ".word sceSdHdGetValidProgramNumberCount\n",
    ".word sceSdHdGetValidProgramNumber\n",
    ".word sceSdHdGetSampleNumberBySampleIndex\n",
);
