//! `Sound_Data_HD` types: the SCE HardSynth file format structures
//! (`sdhd.h` in ps2sdk).

#![allow(non_camel_case_types)]

// ---- raw file-format structures ---------------------------------------

/// `sceHardSynthVersionChunk` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct sceHardSynthVersionChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Reserved.
    pub reserved: u16,
    /// Major version.
    pub versionMajor: u8,
    /// Minor version.
    pub versionMinor: u8,
}

/// `sceHardSynthHeaderChunk` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct sceHardSynthHeaderChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Header size.
    pub headerSize: u32,
    /// Body size.
    pub bodySize: u32,
    /// Program chunk address.
    pub programChunkAddr: u32,
    /// Sample-set chunk address.
    pub sampleSetChunkAddr: u32,
    /// Sample chunk address.
    pub sampleChunkAddr: u32,
    /// VAG-info chunk address.
    pub vagInfoChunkAddr: u32,
    /// SE-timbre chunk address.
    pub seTimbreChunkAddr: u32,
}

/// `sceHardSynthProgramChunk` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthProgramChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Maximum program number.
    pub maxProgramNumber: u32,
    /// Per-program offsets (flexible array).
    pub programOffsetAddr: [u32; 0],
}

/// `sceHardSynthSampleSetChunk` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthSampleSetChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Maximum sample-set number.
    pub maxSampleSetNumber: u32,
    /// Per-sample-set offsets (flexible array).
    pub sampleSetOffsetAddr: [u32; 0],
}

/// `sceHardSynthSampleChunk` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthSampleChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Maximum sample number.
    pub maxSampleNumber: u32,
    /// Per-sample offsets (flexible array).
    pub sampleOffsetAddr: [u32; 0],
}

/// `sceHardSynthVagInfoChunk` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthVagInfoChunk {
    /// Chunk creator magic.
    pub Creator: u32,
    /// Chunk type magic.
    pub Type: u32,
    /// Chunk size.
    pub chunkSize: u32,
    /// Maximum VAG-info number.
    pub maxVagInfoNumber: u32,
    /// Per-VAG offsets (flexible array).
    pub vagInfoOffsetAddr: [u32; 0],
}

/// `sceHardSynthSplitBlock` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct sceHardSynthSplitBlock {
    /// Sample-set index.
    pub sampleSetIndex: u16,
    /// Split range low.
    pub splitRangeLow: u8,
    /// Split cross-fade.
    pub splitCrossFade: u8,
    /// Split range high.
    pub splitRangeHigh: u8,
    /// Split number.
    pub splitNumber: u8,
    /// Bend range low.
    pub splitBendRangeLow: u16,
    /// Bend range high.
    pub splitBendRangeHigh: u16,
    /// Key-follow pitch.
    pub keyFollowPitch: i8,
    /// Key-follow pitch center.
    pub keyFollowPitchCenter: u8,
    /// Key-follow amp.
    pub keyFollowAmp: i8,
    /// Key-follow amp center.
    pub keyFollowAmpCenter: u8,
    /// Key-follow pan.
    pub keyFollowPan: i8,
    /// Key-follow pan center.
    pub keyFollowPanCenter: u8,
    /// Split volume.
    pub splitVolume: u8,
    /// Split panpot.
    pub splitPanpot: i8,
    /// Split transpose.
    pub splitTranspose: i8,
    /// Split detune.
    pub splitDetune: i8,
}

/// `sceHardSynthProgramParam` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthProgramParam {
    /// Split-block address.
    pub splitBlockAddr: u32,
    /// Number of splits.
    pub nSplit: u8,
    /// Size of one split block.
    pub sizeSplitBlock: u8,
    /// Program volume.
    pub progVolume: u8,
    /// Program panpot.
    pub progPanpot: i8,
    /// Program transpose.
    pub progTranspose: i8,
    /// Program detune.
    pub progDetune: i8,
    /// Key-follow pan.
    pub keyFollowPan: i8,
    /// Key-follow pan center.
    pub keyFollowPanCenter: u8,
    /// Program attribute.
    pub progAttr: u8,
    /// Dummy.
    pub dmy: u8,
    /// LFO wave (pitch).
    pub progLfoWave: u8,
    /// LFO wave (amp).
    pub progLfoWave2: u8,
    /// LFO start phase (pitch).
    pub progLfoStartPhase: u8,
    /// LFO start phase (amp).
    pub progLfoStartPhase2: u8,
    /// LFO phase random (pitch).
    pub progLfoPhaseRandom: u8,
    /// LFO phase random (amp).
    pub progLfoPhaseRandom2: u8,
    /// LFO frequency (pitch).
    pub progLfoFreq: u16,
    /// LFO frequency (amp).
    pub progLfoFreq2: u16,
    /// LFO pitch depth (pitch).
    pub progLfoPitchDepth: i16,
    /// LFO pitch depth (amp).
    pub progLfoPitchDepth2: i16,
    /// LFO MIDI pitch depth (pitch).
    pub progLfoMidiPitchDepth: i16,
    /// LFO MIDI pitch depth (amp).
    pub progLfoMidiPitchDepth2: i16,
    /// LFO amp depth (pitch).
    pub progLfoAmpDepth: i8,
    /// LFO amp depth (amp).
    pub progLfoAmpDepth2: i8,
    /// LFO MIDI amp depth (pitch).
    pub progLfoMidiAmpDepth: i8,
    /// LFO MIDI amp depth (amp).
    pub progLfoMidiAmpDepth2: i8,
    /// Split blocks (flexible array).
    pub splitBlock: [sceHardSynthSplitBlock; 0],
}

/// `sceHardSynthSampleSetParam` (`sdh.h`).
#[repr(C)]
pub struct sceHardSynthSampleSetParam {
    /// Velocity curve.
    pub velCurve: u8,
    /// Velocity limit low.
    pub velLimitLow: u8,
    /// Velocity limit high.
    pub velLimitHigh: u8,
    /// Number of samples.
    pub nSample: u8,
    /// Sample indices (flexible array).
    pub sampleIndex: [u16; 0],
}

/// `sceHardSynthSampleParam` (`sdhd.h`).
#[repr(C)]
pub struct sceHardSynthSampleParam {
    /// VAG index.
    pub VagIndex: u16,
    /// Velocity range low.
    pub velRangeLow: u8,
    /// Velocity cross-fade.
    pub velCrossFade: u8,
    /// Velocity range high.
    pub velRangeHigh: u8,
    /// Velocity-follow pitch.
    pub velFollowPitch: i8,
    /// Velocity-follow pitch center.
    pub velFollowPitchCenter: u8,
    /// Velocity-follow pitch curve.
    pub velFollowPitchVelCurve: u8,
    /// Velocity-follow amp.
    pub velFollowAmp: i8,
    /// Velocity-follow amp center.
    pub velFollowAmpCenter: u8,
    /// Velocity-follow amp curve.
    pub velFollowAmpVelCurve: u8,
    /// Sample base note.
    pub sampleBaseNote: u8,
    /// Sample detune.
    pub sampleDetune: i8,
    /// Sample panpot.
    pub samplePanpot: i8,
    /// Sample group.
    pub sampleGroup: u8,
    /// Sample priority.
    pub samplePriority: u8,
    /// Sample volume.
    pub sampleVolume: u8,
    /// Dummy.
    pub dmy: u8,
    /// Sample ADSR1.
    pub sampleAdsr1: u16,
    /// Sample ADSR2.
    pub sampleAdsr2: u16,
    /// Key-follow AR.
    pub keyFollowAr: i8,
    /// Key-follow AR center.
    pub keyFollowArCenter: u8,
    /// Key-follow DR.
    pub keyFollowDr: i8,
    /// Key-follow DR center.
    pub keyFollowDrCenter: u8,
    /// Key-follow SR.
    pub keyFollowSr: i8,
    /// Key-follow SR center.
    pub keyFollowSrCenter: u8,
    /// Key-follow RR.
    pub keyFollowRr: i8,
    /// Key-follow RR center.
    pub keyFollowRrCenter: u8,
    /// Key-follow SL.
    pub keyFollowSl: i8,
    /// Key-follow SL center.
    pub keyFollowSlCenter: u8,
    /// Pitch LFO delay.
    pub samplePitchLfoDelay: u16,
    /// Pitch LFO fade.
    pub samplePitchLfoFade: u16,
    /// Amp LFO delay.
    pub sampleAmpLfoDelay: u16,
    /// Amp LFO fade.
    pub sampleAmpLfoFade: u16,
    /// LFO attribute.
    pub sampleLfoAttr: u8,
    /// SPU attribute.
    pub sampleSpuAttr: u8,
}

/// `sceHardSynthVagParam` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct sceHardSynthVagParam {
    /// VAG offset address.
    pub vagOffsetAddr: u32,
    /// VAG sample rate.
    pub vagSampleRate: u16,
    /// VAG attribute.
    pub vagAttribute: u8,
    /// Dummy.
    pub dmy: u8,
}

// ---- public converted structures -------------------------------------

/// `SceSdHdProgramCommon` / `SceSdHdSplitCommon` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdProgramCommon {
    /// Volume.
    pub volume: u32,
    /// Panpot.
    pub panpot: i32,
    /// Transpose.
    pub transpose: i32,
    /// Detune.
    pub detune: i32,
}

/// `SceSdHdSplitCommon` (`sdhd.h`): same layout as
/// [`SceSdHdProgramCommon`].
pub type SceSdHdSplitCommon = SceSdHdProgramCommon;

/// `SceSdHdProgramKeyFollow` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdProgramKeyFollow {
    /// Pan.
    pub pan: i32,
    /// Pan center.
    pub panCenter: u32,
}

/// `SceSdHdProgramLFO` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdProgramLFO {
    /// Wave (pitch).
    pub wavePitch: u32,
    /// Wave (amp).
    pub waveAmp: u32,
    /// Start phase (pitch).
    pub startPhasePitch: u32,
    /// Start phase (amp).
    pub startPhaseAmp: u32,
    /// Phase random (pitch).
    pub phaseRandomPitch: u32,
    /// Phase random (amp).
    pub phaseRandomAmp: u32,
    /// Cycle (pitch).
    pub cyclePitch: u32,
    /// Cycle (amp).
    pub cycleAmp: u32,
    /// Pitch depth up.
    pub pitchDepthUp: i32,
    /// Pitch depth down.
    pub pitchDepthDown: i32,
    /// MIDI pitch depth up.
    pub midiPitchDepthUp: i32,
    /// MIDI pitch depth down.
    pub midiPitchDepthDown: i32,
    /// Amp depth up.
    pub ampDepthUp: i32,
    /// Amp depth down.
    pub ampDepthDown: i32,
    /// MIDI amp depth up.
    pub midiAmpDepthUp: i32,
    /// MIDI amp depth down.
    pub midiAmpDepthDown: i32,
}

/// `SceSdHdProgramParam` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdProgramParam {
    /// Number of splits.
    pub nSplit: u32,
    /// Program attribute.
    pub progAttr: u32,
    /// Common parameters.
    pub common: SceSdHdProgramCommon,
    /// Key follow.
    pub keyFollow: SceSdHdProgramKeyFollow,
    /// LFO.
    pub LFO: SceSdHdProgramLFO,
}

/// `SceSdHdSplitRange` / `SceSdHdSampleVelRange` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSplitRange {
    /// Low.
    pub low: u32,
    /// Cross-fade.
    pub crossFade: u32,
    /// High.
    pub high: u32,
}

/// `SceSdHdSampleVelRange` (`sdhd.h`): same layout as
/// [`SceSdHdSplitRange`].
pub type SceSdHdSampleVelRange = SceSdHdSplitRange;

/// `SceSdHdSplitBendRange` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSplitBendRange {
    /// Low.
    pub low: u32,
    /// High.
    pub high: u32,
}

/// `SceSdHdSplitKeyFollow` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSplitKeyFollow {
    /// Pitch.
    pub pitch: i32,
    /// Pitch center.
    pub pitchCenter: u32,
    /// Amp.
    pub amp: i32,
    /// Amp center.
    pub ampCenter: u32,
    /// Pan.
    pub pan: i32,
    /// Pan center.
    pub panCenter: u32,
}

/// `SceSdHdSplitBlock` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSplitBlock {
    /// Sample-set index.
    pub sampleSetIndex: u32,
    /// Split number.
    pub splitNumber: u32,
    /// Range.
    pub range: SceSdHdSplitRange,
    /// Bend range.
    pub bendRange: SceSdHdSplitBendRange,
    /// Key follow.
    pub keyFollow: SceSdHdSplitKeyFollow,
    /// Common.
    pub common: SceSdHdSplitCommon,
}

/// `SceSdHdSampleSetParam` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleSetParam {
    /// Velocity curve.
    pub velCurve: u32,
    /// Velocity limit low.
    pub velLimitLow: u32,
    /// Velocity limit high.
    pub velLimitHigh: u32,
    /// Number of samples.
    pub nSample: u32,
}

/// `SceSdHdSampleVelFollow` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleVelFollow {
    /// Pitch.
    pub pitch: i32,
    /// Pitch center.
    pub pitchCenter: u32,
    /// Pitch velocity curve.
    pub pitchVelCurve: u32,
    /// Amp.
    pub amp: i32,
    /// Amp center.
    pub ampCenter: u32,
    /// Amp velocity curve.
    pub ampVelCurve: u32,
}

/// `SceSdHdSampleCommon` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleCommon {
    /// Base note.
    pub baseNote: u32,
    /// Detune.
    pub detune: i32,
    /// Panpot.
    pub panpot: i32,
    /// Group.
    pub group: u32,
    /// Priority.
    pub priority: u32,
    /// Volume.
    pub volume: u32,
}

/// `SceSdHdSampleADSR` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleADSR {
    /// ADSR1.
    pub ADSR1: u32,
    /// ADSR2.
    pub ADSR2: u32,
}

/// `SceSdHdSampleKeyFollow` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleKeyFollow {
    /// AR.
    pub ar: i32,
    /// AR center.
    pub arCenter: u32,
    /// DR.
    pub dr: i32,
    /// DR center.
    pub drCenter: u32,
    /// SR.
    pub sr: i32,
    /// SR center.
    pub srCenter: u32,
    /// RR.
    pub rr: i32,
    /// RR center.
    pub rrCenter: u32,
    /// SL.
    pub sl: i32,
    /// SL center.
    pub slCenter: u32,
}

/// `SceSdHdSampleLFO` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleLFO {
    /// Pitch LFO delay.
    pub pitchLFODelay: u32,
    /// Pitch LFO fade.
    pub pitchLFOFade: u32,
    /// Amp LFO delay.
    pub ampLFODelay: u32,
    /// Amp LFO fade.
    pub ampLFOFade: u32,
}

/// `SceSdHdSampleParam` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdSampleParam {
    /// VAG index.
    pub vagIndex: i32,
    /// SPU attribute.
    pub spuAttr: u32,
    /// LFO attribute.
    pub lfoAttr: u32,
    /// Velocity range.
    pub velRange: SceSdHdSampleVelRange,
    /// Velocity follow.
    pub velFollow: SceSdHdSampleVelFollow,
    /// Common.
    pub common: SceSdHdSampleCommon,
    /// ADSR.
    pub ADSR: SceSdHdSampleADSR,
    /// Key follow.
    pub keyFollow: SceSdHdSampleKeyFollow,
    /// LFO.
    pub LFO: SceSdHdSampleLFO,
}

/// `SceSdHdVAGInfoParam` (`sdhd.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceSdHdVAGInfoParam {
    /// VAG offset address.
    pub vagOffsetAddr: u32,
    /// VAG size.
    pub vagSize: u32,
    /// VAG sample rate.
    pub vagSampleRate: u32,
    /// VAG attribute.
    pub vagAttribute: u32,
}

/// Parsed chunk pointers (`struct sdhd_info`, private to `sdhd.c`).
#[repr(C)]
pub struct sdhd_info {
    /// Version chunk.
    pub m_vers: *mut sceHardSynthVersionChunk,
    /// Header chunk.
    pub m_head: *mut sceHardSynthHeaderChunk,
    /// Program chunk.
    pub m_prog: *mut sceHardSynthProgramChunk,
    /// Sample-set chunk.
    pub m_sset: *mut sceHardSynthSampleSetChunk,
    /// Sample chunk.
    pub m_smpl: *mut sceHardSynthSampleChunk,
    /// VAG-info chunk.
    pub m_vagi: *mut sceHardSynthVagInfoChunk,
}

impl sdhd_info {
    /// All-null info.
    pub const fn new() -> Self {
        Self {
            m_vers: core::ptr::null_mut(),
            m_head: core::ptr::null_mut(),
            m_prog: core::ptr::null_mut(),
            m_sset: core::ptr::null_mut(),
            m_smpl: core::ptr::null_mut(),
            m_vagi: core::ptr::null_mut(),
        }
    }
}
