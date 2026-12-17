//! Internal libsnd2 state (`libsnd2_internal.h` plus the globals of the
//! individual sources).
//!
//! Everything lives in one BSS struct reached through [`st`], the same
//! discipline used by `prussia_iop_libspu2` and `prussia_iop_rspu2drv`
//! (keeps srxfixup's HI16/LO16 pairing intact when this library is
//! linked into an IRX).

use prussia_iop_libspu2::state::{Libspu2Malloc, SpuReverbAttr};

use crate::types::{ProgAtr, SsFCall, VabHdr, VagAtr};

/// `libsnd2_seq_tick_env_t` (`libsnd2_internal.h`).
#[repr(C)]
pub struct SeqTickEnv {
    /// Tick mode.
    pub m_tick_mode: i32,
    /// Manual tick.
    pub m_manual_tick: i32,
    /// Tick callback.
    pub m_tick_callback: Option<extern "C" fn()>,
    /// VSync callback.
    pub m_vsync_callback: Option<extern "C" fn()>,
    /// VSync tick.
    pub m_vsync_tick: u8,
    /// Unknown.
    pub m_unk11: u8,
    /// Alarm tick.
    pub m_alarm_tick: u8,
    /// Padding.
    pub m_pad13: u8,
}

impl SeqTickEnv {
    const fn new() -> Self {
        Self {
            m_tick_mode: 60,
            m_manual_tick: 1,
            m_tick_callback: Some(crate::playback::SsSeqCalledTbyT),
            m_vsync_callback: None,
            m_vsync_tick: 0,
            m_unk11: 0,
            m_alarm_tick: 0,
            m_pad13: 0,
        }
    }
}

/// `libsnd2_vab_allocate_callback` (`libsnd2_internal.h`).
pub type VabAllocateCallback = extern "C" fn(u32, i32, i16) -> i32;

/// `libsnd2_ss_mark_callback_proc` (`libsnd2_internal.h`).
pub type SsMarkCallbackProc = extern "C" fn(i16, i16, i16);

/// `libsnd2_sequence_marker_t` (`libsnd2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SequenceMarker {
    /// 16 callback entries.
    pub m_entries: [Option<SsMarkCallbackProc>; 16],
}

impl SequenceMarker {
    const fn new() -> Self {
        Self { m_entries: [None; 16] }
    }
}

/// `libsnd2_sequence_struct_t` (`libsnd2_internal.h`).
#[repr(C)]
pub struct SequenceStruct {
    /// Sequence data pointer.
    pub m_seq_ptr: *mut u8,
    /// Unknown.
    pub m_unk04: *mut u8,
    /// Unknown.
    pub m_unk08: *mut u8,
    /// Unknown.
    pub m_unk0C: *mut u8,
    /// Unknown.
    pub m_unk10: *mut u8,
    /// Play mode.
    pub m_play_mode: i8,
    /// Unknown.
    pub m_unk15: i8,
    /// Running status.
    pub m_running_status: u8,
    /// Channel index.
    pub m_channel_idx: u8,
    /// Unknown.
    pub m_unk18: i8,
    /// Unknown.
    pub m_unk19: i8,
    /// Function index.
    pub m_fn_idx: i8,
    /// Unknown.
    pub m_unk1B: u8,
    /// Unknown.
    pub m_unk1C: i8,
    /// Unknown.
    pub m_unk1D: u8,
    /// Unknown.
    pub m_unk1E: i8,
    /// Unknown.
    pub m_unk1F: i8,
    /// Loop count.
    pub m_l_count: i8,
    /// Unknown.
    pub m_unk21: i8,
    /// Next separator.
    pub m_next_sep: i8,
    /// Next sequence.
    pub m_next_seq: i8,
    /// Rhythm numerator.
    pub m_rhythm_n: i8,
    /// Rhythm denominator.
    pub m_rhythm_d: i8,
    /// VAB id.
    pub m_vab_id: u8,
    /// Panpot per channel.
    pub m_panpot: [i8; 16],
    /// Program per channel.
    pub m_programs: [i8; 16],
    /// Unknown.
    pub m_unk47: i8,
    /// Unknown.
    pub m_unk48: i16,
    /// Unknown.
    pub m_unk4A: i16,
    /// Unknown.
    pub m_unk4C: i16,
    /// Unknown.
    pub m_unk4E: i16,
    /// Resolution of a quarter note.
    pub m_resolution_of_quarter_note: i16,
    /// Unknown.
    pub m_unk52: i16,
    /// Unknown.
    pub m_unk54: i16,
    /// Unknown.
    pub m_unk56: i16,
    /// Master volume left.
    pub m_voll: i16,
    /// Master volume right.
    pub m_volr: i16,
    /// Unknown.
    pub m_unk5C: i16,
    /// Unknown.
    pub m_unk5E: i16,
    /// Channel volumes.
    pub m_vol: [i16; 16],
    /// Channel mute mask.
    pub m_channel_mute: i16,
    /// Unknown.
    pub m_unk82: i8,
    /// Unknown.
    pub m_unk83: i8,
    /// Unknown.
    pub m_unk84: i32,
    /// Unknown.
    pub m_unk88: i32,
    /// Tempo.
    pub m_tempo: i32,
    /// Delta value.
    pub m_delta_value: i32,
    /// Unknown.
    pub m_unk94: i32,
    /// Flags.
    pub m_flags: u32,
    /// Unknown.
    pub m_unk9C: i32,
    /// Unknown.
    pub m_unkA0: i32,
    /// Unknown.
    pub m_unkA4: i32,
    /// Unknown.
    pub m_unkA8: i32,
    /// Unknown.
    pub m_unkAC: i32,
}

impl SequenceStruct {
    /// Zero-initialised sequence slot (const-constructible).
    #[allow(dead_code)] // used once sequences are allocated
    const fn new() -> Self {
        Self {
            m_seq_ptr: core::ptr::null_mut(),
            m_unk04: core::ptr::null_mut(),
            m_unk08: core::ptr::null_mut(),
            m_unk0C: core::ptr::null_mut(),
            m_unk10: core::ptr::null_mut(),
            m_play_mode: 0,
            m_unk15: 0,
            m_running_status: 0,
            m_channel_idx: 0,
            m_unk18: 0,
            m_unk19: 0,
            m_fn_idx: 0,
            m_unk1B: 0,
            m_unk1C: 0,
            m_unk1D: 0,
            m_unk1E: 0,
            m_unk1F: 0,
            m_l_count: 0,
            m_unk21: 0,
            m_next_sep: 0,
            m_next_seq: 0,
            m_rhythm_n: 0,
            m_rhythm_d: 0,
            m_vab_id: 0,
            m_panpot: [0; 16],
            m_programs: [0; 16],
            m_unk47: 0,
            m_unk48: 0,
            m_unk4A: 0,
            m_unk4C: 0,
            m_unk4E: 0,
            m_resolution_of_quarter_note: 0,
            m_unk52: 0,
            m_unk54: 0,
            m_unk56: 0,
            m_voll: 0,
            m_volr: 0,
            m_unk5C: 0,
            m_unk5E: 0,
            m_vol: [0; 16],
            m_channel_mute: 0,
            m_unk82: 0,
            m_unk83: 0,
            m_unk84: 0,
            m_unk88: 0,
            m_tempo: 0,
            m_delta_value: 0,
            m_unk94: 0,
            m_flags: 0,
            m_unk9C: 0,
            m_unkA0: 0,
            m_unkA4: 0,
            m_unkA8: 0,
            m_unkAC: 0,
        }
    }
}

/// `libsnd2_reg_buffer_struct_t` (`libsnd2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RegBuffer {
    /// Volume left.
    pub m_vol_left: i16,
    /// Volume right.
    pub m_vol_right: i16,
    /// Pitch.
    pub m_pitch: i16,
    /// ADSR1.
    pub m_adsr1: u16,
    /// ADSR2.
    pub m_adsr2: u16,
    /// Unknown.
    pub m_unka: i16,
    /// Unknown.
    pub m_unkc: i16,
    /// Unknown.
    pub m_unke: u16,
}

impl RegBuffer {
    const fn new() -> Self {
        Self {
            m_vol_left: 0,
            m_vol_right: 0,
            m_pitch: 0,
            m_adsr1: 0,
            m_adsr2: 0,
            m_unka: 0,
            m_unkc: 0,
            m_unke: 0,
        }
    }
}

/// `libsnd2_spu_voice_t` (`libsnd2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SpuVoice {
    /// VAG index.
    pub m_vag_idx: i16,
    /// Unknown.
    pub m_unk02: i16,
    /// Pitch.
    pub m_pitch: i16,
    /// Key status.
    pub m_key_stat: i16,
    /// Volume 1.
    pub m_voll1: i16,
    /// Pan.
    pub m_pan: i8,
    /// Padding.
    pub m_pad05: i8,
    /// Channel index.
    pub m_channel_idx: i16,
    /// Note.
    pub m_note: i16,
    /// Sequence/separator number.
    pub m_seq_sep_no: i16,
    /// Fake program.
    pub m_fake_program: i16,
    /// Program.
    pub m_prog: i16,
    /// Tone.
    pub m_tone: i16,
    /// VAB id.
    pub m_vab_id: i16,
    /// Priority.
    pub m_priority: i16,
    /// Padding.
    pub m_pad08: i8,
    /// Unknown.
    pub m_unk1d: i8,
    /// Auto-volume active.
    pub m_b_auto_vol: i16,
    /// Auto-volume amount.
    pub m_auto_vol_amount: i16,
    /// Auto-volume delta 1.
    pub m_auto_vol_dt1: i16,
    /// Auto-volume delta 2.
    pub m_auto_vol_dt2: i16,
    /// Auto-volume start.
    pub m_auto_vol_start: i16,
    /// Auto-volume end.
    pub m_auto_vol_end: i16,
    /// Auto-pan active.
    pub m_b_auto_pan: i16,
    /// Auto-pan amount.
    pub m_auto_pan_amount: i16,
    /// Auto-pan delta 1.
    pub m_auto_pan_dt1: i16,
    /// Auto-pan delta 2.
    pub m_auto_pan_dt2: i16,
    /// Auto-pan start.
    pub m_auto_pan_start: i16,
    /// Auto-pan end.
    pub m_auto_pan_end: i16,
    /// Volume 2.
    pub m_voll2: i16,
}

impl SpuVoice {
    const fn new() -> Self {
        Self {
            m_vag_idx: 0,
            m_unk02: 0,
            m_pitch: 0,
            m_key_stat: 0,
            m_voll1: 0,
            m_pan: 0,
            m_pad05: 0,
            m_channel_idx: 0,
            m_note: 0,
            m_seq_sep_no: 0,
            m_fake_program: 0,
            m_prog: 0,
            m_tone: 0,
            m_vab_id: 0,
            m_priority: 0,
            m_pad08: 0,
            m_unk1d: 0,
            m_b_auto_vol: 0,
            m_auto_vol_amount: 0,
            m_auto_vol_dt1: 0,
            m_auto_vol_dt2: 0,
            m_auto_vol_start: 0,
            m_auto_vol_end: 0,
            m_b_auto_pan: 0,
            m_auto_pan_amount: 0,
            m_auto_pan_dt1: 0,
            m_auto_pan_dt2: 0,
            m_auto_pan_start: 0,
            m_auto_pan_end: 0,
            m_voll2: 0,
        }
    }
}

/// `libsnd2_svm_t` (`libsnd2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Svm {
    /// Separator/sequence/tone count.
    pub m_sep_sep_no_tonecount: i8,
    /// VAB id.
    pub m_vab_id: u8,
    /// Note.
    pub m_note: i8,
    /// Fine.
    pub m_fine: i8,
    /// Volume.
    pub m_voll: i8,
    /// Unknown.
    pub m_unk05: i8,
    /// Program.
    pub m_program: i8,
    /// Fake program.
    pub m_fake_program: i8,
    /// Unknown.
    pub m_unknown: i8,
    /// Padding.
    pub m_pad09: i8,
    /// Program volume.
    pub m_mvol: i8,
    /// Program pan.
    pub m_mpan: i8,
    /// Tone.
    pub m_tone: i8,
    /// Volume.
    pub m_vol: i8,
    /// Pan.
    pub m_pan: i8,
    /// Priority.
    pub m_prior: i8,
    /// Centre note.
    pub m_centre: i8,
    /// Shift.
    pub m_shift: u8,
    /// Mode.
    pub m_mode: i8,
    /// Padding.
    pub m_pad13: i8,
    /// Sequence/separator number.
    pub m_seq_sep_no: i16,
    /// VAG index 2.
    pub m_vag_idx2: i16,
    /// Voice index.
    pub m_voice_idx: i16,
    /// Unknown.
    pub m_unk1c: i32,
}

impl Svm {
    const fn new() -> Self {
        Self {
            m_sep_sep_no_tonecount: 0,
            m_vab_id: 0,
            m_note: 0,
            m_fine: 0,
            m_voll: 0,
            m_unk05: 0,
            m_program: 0,
            m_fake_program: 0,
            m_unknown: 0,
            m_pad09: 0,
            m_mvol: 0,
            m_mpan: 0,
            m_tone: 0,
            m_vol: 0,
            m_pan: 0,
            m_prior: 0,
            m_centre: 0,
            m_shift: 0,
            m_mode: 0,
            m_pad13: 0,
            m_seq_sep_no: 0,
            m_vag_idx2: 0,
            m_voice_idx: 0,
            m_unk1c: 0,
        }
    }
}

/// `libsnd2_reg_buffer_struct_2_t` (`libsnd2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RegBuffer2 {
    /// Unknown.
    pub m_unk0: u16,
    /// Unknown.
    pub m_unk2: u16,
    /// Unknown.
    pub m_unk4: u16,
    /// Unknown.
    pub m_unk6: u16,
    /// VAG SPU address.
    pub m_vag_spu_addr: u16,
    /// VAB SPU offset.
    pub m_vab_spu_offset: u16,
    /// Unknown.
    pub m_unkc: u16,
    /// Unknown.
    pub m_unke: u16,
}

impl RegBuffer2 {
    const fn new() -> Self {
        Self {
            m_unk0: 0,
            m_unk2: 0,
            m_unk4: 0,
            m_unk6: 0,
            m_vag_spu_addr: 0,
            m_vab_spu_offset: 0,
            m_unkc: 0,
            m_unke: 0,
        }
    }
}

/// All mutable libsnd2 globals, field names kept as in the C sources.
pub struct State {
    /// Marker callbacks per sequence.
    pub _SsMarkCallback: [SequenceMarker; 32],
    /// VBlank count adjustment.
    pub VBLANK_MINUS: i32,
    /// Open flag.
    pub _snd_openflag: u32,
    /// Event flag.
    pub _snd_ev_flag: i32,
    /// MIDI dispatch table.
    pub SsFCALL: SsFCall,
    /// Sequence table.
    pub _ss_score: [*mut SequenceStruct; 32],
    /// Maximum separators.
    pub _snd_seq_s_max: i16,
    /// Maximum sequences.
    pub _snd_seq_t_max: i16,
    /// Stereo/mono.
    pub _svm_stereo_mono: i16,
    /// VAB bytes not sent yet.
    pub _svm_vab_not_send_size: i32,
    /// Reverb attributes.
    pub _svm_rattr: SpuReverbAttr,
    /// VAB slots in use.
    pub _svm_vab_used: [u8; 16],
    /// Maximum voices.
    pub _SsVmMaxVoice: u8,
    /// VAB count.
    pub _svm_vab_count: i16,
    /// Maximum programs.
    pub kMaxPrograms: i16,
    /// Current tone selection.
    pub _svm_cur: Svm,
    /// Damper state.
    pub _svm_damper: i16,
    /// Auto key-off mode.
    pub _svm_auto_kof_mode: u8,
    /// VAB headers per slot.
    pub _svm_vab_vh: [*mut VabHdr; 16],
    /// Program attributes per slot.
    pub _svm_vab_pg: [*mut ProgAtr; 16],
    /// Tone attributes per slot.
    pub _svm_vab_tn: [*mut VagAtr; 16],
    /// VAB start addresses.
    pub _svm_vab_start: [i32; 16],
    /// VAB total sizes.
    pub _svm_vab_total: [i32; 16],
    /// Current VAB header.
    pub _svm_vh: *mut VabHdr,
    /// Current program attributes.
    pub _svm_pg: *mut ProgAtr,
    /// Current tone attributes.
    pub _svm_tn: *mut VagAtr,
    /// Key-on 1.
    pub _svm_okon1: u16,
    /// Envelope history index.
    pub _svm_envx_ptr: i32,
    /// Envelope history.
    pub _svm_envx_hist: [u32; 16],
    /// SPU memory records handed to the allocator.
    pub _ss_spu_vm_rec: [Libspu2Malloc; 32],
    /// Voices.
    pub _svm_voice: [SpuVoice; 24],
    /// Key-off 1.
    pub _svm_okof1: u16,
    /// Key-off 2.
    pub _svm_okof2: u16,
    /// Key-on 2.
    pub _svm_okon2: u16,
    /// Auto-volume callback.
    pub _autovol: Option<extern "C" fn(u32)>,
    /// Auto-pan callback.
    pub _autopan: Option<extern "C" fn(u32)>,
    /// Dirty register flags.
    pub _svm_sreg_dirty: [u8; 24],
    /// Shadow register buffer.
    pub _svm_sreg_buf: [RegBuffer; 24],
    /// Shadow register buffer 2.
    pub _svm_sreg_buf2: [RegBuffer2; 24],
    /// Original reverb 2.
    pub _svm_orev2: u16,
    /// Original reverb 1.
    pub _svm_orev1: u16,
    /// Original noise 2.
    pub _svm_onos2: u16,
    /// Original noise 1.
    pub _svm_onos1: u16,
    /// VAB offsets.
    pub gVabOffet: [i16; 16],
    /// Voice mask.
    pub _snd_vmask: u32,
    /// Tick environment.
    pub _snd_seq_tick_env: SeqTickEnv,
    /// Tick interval.
    pub _snd_seq_interval: i32,
    /// VAB id of the partly-transferred body (`vs_vtbp.c`).
    pub vabid_old_2: i16,
    /// Global pitch correction.
    pub gPitchCorrect: i16,
}

impl State {
    const fn new() -> Self {
        Self {
            _SsMarkCallback: [SequenceMarker::new(); 32],
            VBLANK_MINUS: 0,
            _snd_openflag: 0,
            _snd_ev_flag: 0,
            SsFCALL: SsFCall::new(),
            _ss_score: [core::ptr::null_mut(); 32],
            _snd_seq_s_max: 0,
            _snd_seq_t_max: 0,
            _svm_stereo_mono: 0,
            _svm_vab_not_send_size: 0,
            _svm_rattr: unsafe { core::mem::zeroed() },
            _svm_vab_used: [0; 16],
            _SsVmMaxVoice: 0,
            _svm_vab_count: 0,
            kMaxPrograms: 0,
            _svm_cur: Svm::new(),
            _svm_damper: 0,
            _svm_auto_kof_mode: 0,
            _svm_vab_vh: [core::ptr::null_mut(); 16],
            _svm_vab_pg: [core::ptr::null_mut(); 16],
            _svm_vab_tn: [core::ptr::null_mut(); 16],
            _svm_vab_start: [0; 16],
            _svm_vab_total: [0; 16],
            _svm_vh: core::ptr::null_mut(),
            _svm_pg: core::ptr::null_mut(),
            _svm_tn: core::ptr::null_mut(),
            _svm_okon1: 0,
            _svm_envx_ptr: 0,
            _svm_envx_hist: [0; 16],
            _ss_spu_vm_rec: unsafe { core::mem::zeroed() },
            _svm_voice: [SpuVoice::new(); 24],
            _svm_okof1: 0,
            _svm_okof2: 0,
            _svm_okon2: 0,
            _autovol: None,
            _autopan: None,
            _svm_sreg_dirty: [0; 24],
            _svm_sreg_buf: [RegBuffer::new(); 24],
            _svm_sreg_buf2: [RegBuffer2::new(); 24],
            _svm_orev2: 0,
            _svm_orev1: 0,
            _svm_onos2: 0,
            _svm_onos1: 0,
            gVabOffet: [0; 16],
            _snd_vmask: 0,
            _snd_seq_tick_env: SeqTickEnv::new(),
            _snd_seq_interval: 1,
            vabid_old_2: -1,
            gPitchCorrect: 0,
        }
    }
}

/// `_ss_score[sep][seq]` with upstream's unchecked indexing.
#[inline(always)]
pub fn score(sep: i16, seq: i16) -> *mut SequenceStruct {
    unsafe {
        let base = *st()._ss_score.as_ptr().add(sep as u16 as usize);
        base.offset(seq as isize)
    }
}

static mut STATE: State = State::new();

/// Mutable access to the libsnd2 globals.
#[inline(never)]
pub fn st() -> &'static mut State {
    unsafe { &mut *core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}
