//! Shared global state of libspu2.
//!
//! Upstream spreads these globals across `spu.c`, `s_i.c`, `s_ini.c`,
//! `st.c` and the memory-allocation helpers. They live in one BSS
//! struct here, reached through [`st`], which keeps srxfixup happy
//! (single accessor, no scattered statics) and mirrors the C state.

use core::ffi::c_void;

/// `SpuIRQCallbackProc` (`libspu2.h`).
pub type SpuIRQCallbackProc = extern "C" fn();

/// `SpuTransferCallbackProc` (`libspu2.h`).
pub type SpuTransferCallbackProc = extern "C" fn();

/// `SpuStCallbackProc` (`libspu2.h`).
pub type SpuStCallbackProc = extern "C" fn(u32, i32);

/// `int (*callback)(void *userdata)` used by the DMA interrupt hooks.
pub type SpuDataCallback = extern "C" fn(*mut c_void) -> i32;

/// `SpuVolume` (`libspu2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SpuVolume {
    /// Left channel volume.
    pub left: i16,
    /// Right channel volume.
    pub right: i16,
}

impl SpuVolume {
    const fn new() -> Self {
        Self { left: 0, right: 0 }
    }
}

/// `SpuReverbAttr` (`libspu2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SpuReverbAttr {
    /// Mask of fields to change.
    pub mask: u32,
    /// Reverb mode.
    pub mode: i32,
    /// Reverb depth.
    pub depth: SpuVolume,
    /// Reverb delay.
    pub delay: i32,
    /// Reverb feedback.
    pub feedback: i32,
}

impl SpuReverbAttr {
    const fn new() -> Self {
        Self {
            mask: 0,
            mode: 0,
            depth: SpuVolume::new(),
            delay: 0,
            feedback: 0,
        }
    }
}

/// `SpuStVoiceAttr` (`libspu2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SpuStVoiceAttr {
    /// Voice status.
    pub status: i8,
    /// Padding.
    pub pad1: i8,
    /// Padding.
    pub pad2: i8,
    /// Padding.
    pub pad3: i8,
    /// Size of the last block.
    pub last_size: i32,
    /// Buffer address.
    pub buf_addr: u32,
    /// Data address.
    pub data_addr: u32,
}

impl SpuStVoiceAttr {
    const ZERO: Self = Self {
        status: 0,
        pad1: 0,
        pad2: 0,
        pad3: 0,
        last_size: 0,
        buf_addr: 0,
        data_addr: 0,
    };
}

/// `SpuStEnv` (`libspu2.h`).
#[repr(C)]
pub struct SpuStEnv {
    /// Stream buffer size.
    pub size: i32,
    /// Low-priority flag (`SPU_ON`/`SPU_OFF`).
    pub low_priority: i32,
    /// Per-voice streaming state.
    pub voice: [SpuStVoiceAttr; 24],
}

impl SpuStEnv {
    const fn new() -> Self {
        Self {
            size: 0,
            low_priority: 0,
            voice: [SpuStVoiceAttr::ZERO; 24],
        }
    }
}

/// `SpuVoiceAttr` (`libspu2.h`).
#[repr(C)]
pub struct SpuVoiceAttr {
    /// Voice bitmask.
    pub voice: u32,
    /// Fields to change.
    pub mask: u32,
    /// Voice volume.
    pub volume: SpuVolume,
    /// Volume mode.
    pub volmode: SpuVolume,
    /// Volume X.
    pub volumex: SpuVolume,
    /// Pitch.
    pub pitch: u16,
    /// Note.
    pub note: u16,
    /// Sample note.
    pub sample_note: u16,
    /// Envelope.
    pub envx: i16,
    /// Waveform data start address.
    pub addr: u32,
    /// Loop address.
    pub loop_addr: u32,
    /// Attack mode.
    pub a_mode: i32,
    /// Sustain mode.
    pub s_mode: i32,
    /// Release mode.
    pub r_mode: i32,
    /// Attack rate.
    pub ar: u16,
    /// Decay rate.
    pub dr: u16,
    /// Sustain rate.
    pub sr: u16,
    /// Release rate.
    pub rr: u16,
    /// Sustain level.
    pub sl: u16,
    /// ADSR1 register.
    pub adsr1: u16,
    /// ADSR2 register.
    pub adsr2: u16,
}

/// `SpuLVoiceAttr` (`libspu2.h`).
#[repr(C)]
pub struct SpuLVoiceAttr {
    /// Voice number.
    pub voiceNum: i16,
    /// Padding.
    pub pad: i16,
    /// Voice attributes.
    pub attr: SpuVoiceAttr,
}

/// `SpuExtAttr` (`libspu2.h`).
#[repr(C)]
pub struct SpuExtAttr {
    /// Volume.
    pub volume: SpuVolume,
    /// Reverb send.
    pub reverb: i32,
    /// Dry mix.
    pub mix: i32,
}

/// `SpuCommonAttr` (`libspu2.h`).
#[repr(C)]
pub struct SpuCommonAttr {
    /// Fields to change.
    pub mask: u32,
    /// Master volume.
    pub mvol: SpuVolume,
    /// Master volume mode.
    pub mvolmode: SpuVolume,
    /// Master volume X.
    pub mvolx: SpuVolume,
    /// CD input.
    pub cd: SpuExtAttr,
    /// External input.
    pub ext: SpuExtAttr,
}

/// `libspu2_reverb_param_entry_t` (`libspu2_internal.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Libspu2ReverbParamEntry {
    /// `flags`.
    pub flags: u32,
    /// `dAPF1`.
    pub dAPF1: u16,
    /// `dAPF2`.
    pub dAPF2: u16,
    /// `vIIR`.
    pub vIIR: u16,
    /// `vCOMB1`.
    pub vCOMB1: u16,
    /// `vCOMB2`.
    pub vCOMB2: u16,
    /// `vCOMB3`.
    pub vCOMB3: u16,
    /// `vCOMB4`.
    pub vCOMB4: u16,
    /// `vWALL`.
    pub vWALL: u16,
    /// `vAPF1`.
    pub vAPF1: u16,
    /// `vAPF2`.
    pub vAPF2: u16,
    /// `mLSAME`.
    pub mLSAME: u16,
    /// `mRSAME`.
    pub mRSAME: u16,
    /// `mLCOMB1`.
    pub mLCOMB1: u16,
    /// `mRCOMB1`.
    pub mRCOMB1: u16,
    /// `mLCOMB2`.
    pub mLCOMB2: u16,
    /// `mRCOMB2`.
    pub mRCOMB2: u16,
    /// `dLSAME`.
    pub dLSAME: u16,
    /// `dRSAME`.
    pub dRSAME: u16,
    /// `mLDIFF`.
    pub mLDIFF: u16,
    /// `mRDIFF`.
    pub mRDIFF: u16,
    /// `mLCOMB3`.
    pub mLCOMB3: u16,
    /// `mRCOMB3`.
    pub mRCOMB3: u16,
    /// `mLCOMB4`.
    pub mLCOMB4: u16,
    /// `mRCOMB4`.
    pub mRCOMB4: u16,
    /// `dLDIFF`.
    pub dLDIFF: u16,
    /// `dRDIFF`.
    pub dRDIFF: u16,
    /// `mLAPF1`.
    pub mLAPF1: u16,
    /// `mRAPF1`.
    pub mRAPF1: u16,
    /// `mLAPF2`.
    pub mLAPF2: u16,
    /// `mRAPF2`.
    pub mRAPF2: u16,
    /// `vLIN`.
    pub vLIN: u16,
    /// `vRIN`.
    pub vRIN: u16,
}

/// `libspu2_malloc_t` (`libspu2_internal.h`).
#[repr(C)]
pub struct Libspu2Malloc {
    /// Base address of the area.
    pub addr_area: u32,
    /// Size of the area.
    pub size_area: u32,
}

/// All mutable libspu2 globals, field names kept as in the C sources.
pub struct State {
    // ---- spu.c
    /// Transfer start addresses per core.
    pub _spu_tsa: [u32; 2],
    /// Transfer mode (0 = DMA, 1 = IO).
    pub _spu_transMode: u32,
    /// Transfer-in-progress flag.
    pub _spu_inTransfer: u32,
    /// Transfer completion callback.
    pub _spu_transferCallback: Option<SpuTransferCallbackProc>,
    /// Auto-DMA completion callback.
    pub _spu_AutoDMACallback: Option<SpuTransferCallbackProc>,
    /// IRQ callback.
    pub _spu_IRQCallback: Option<SpuIRQCallbackProc>,
    /// DMA core currently routed.
    pub g_DmaCoreIndex: i32,
    /// DMA direction of the last `_spu_t`.
    pub _spu_dma_mode: i32,
    /// Start address of the last transfer.
    pub _spu_transfer_startaddr: i32,
    /// Transfer time (in SPU words) of the last transfer.
    pub _spu_transfer_time: i32,
    /// Auto-DMA mode.
    pub gMode: i32,
    /// Auto-DMA buffer selector.
    pub gWhichBuff: i32,
    /// Auto-DMA host buffer.
    pub gHostAddr: *mut u8,
    /// Auto-DMA buffer size.
    pub gBufferSize48: i32,
    /// Queued register writes.
    pub _spu_RQ: [u16; 16],

    // ---- s_i.c
    /// Reverb end addresses per core.
    pub _spu_eea: [i32; 4],
    /// Current core.
    pub _spu_core: i32,

    // ---- s_ini.c
    /// Key-on state per core.
    pub _spu_keystat: [u32; 2],
    /// Transfer mode (SPU_TRANSFER_BY_DMA/IO).
    pub _spu_trans_mode: u32,
    /// Reverb enabled flag.
    pub _spu_rev_flag: u32,
    /// Reverb workarea reserved.
    pub _spu_rev_reserve_wa: u32,
    /// Reverb workarea offset.
    pub _spu_rev_offsetaddr: u32,
    /// Reverb attributes.
    pub _spu_rev_attr: SpuReverbAttr,
    /// Queued key-on voices.
    pub _spu_RQvoice: u32,
    /// Queued register mask.
    pub _spu_RQmask: u32,
    /// Per-voice center notes.
    pub _spu_voice_centerNote: [[i16; 24]; 2],
    /// Environment (queueing) state.
    pub _spu_env: u32,
    /// Set once `SpuStart` ran.
    pub _spu_isCalled: u32,
    /// IRQ callback actually dispatched.
    pub _spu_irq_callback: Option<SpuIRQCallbackProc>,
    /// Signalled by the DMA interrupt when no callback is installed.
    pub gDMADeliverEvent: u16,

    // ---- memory allocation (s_m_*.c)
    /// Allocated block count.
    pub _spu_AllocBlockNum: i32,
    /// Last allocated block.
    pub _spu_AllocLastNum: i32,
    /// Allocation list.
    pub _spu_memList: *mut Libspu2Malloc,

    // ---- zerobuf.c
    /// Zero buffer used for silent transfers.
    pub _spu_zerobuf: [u32; 256],

    // ---- s_rmp1.c (reverb workarea sizes, indexed by reverb mode)
    /// Reverb workarea sizes.
    pub _spu_rev_workareasize: [i32; 12],

    // ---- st.c
    /// Streaming core.
    pub _st_core: u32,
    /// Streaming state machine status.
    pub _spu_st_stat_int: i32,
    /// Voices being started.
    pub _spu_st_start_voice_bit: i32,
    /// Voices being started (temporary).
    pub _spu_st_start_tmp_voice_bit: i32,
    /// Voices to add to the start set.
    pub _spu_st_start_add_voice_bit: i32,
    /// Voices being prepared.
    pub _spu_st_start_prepare_voice_bit: i32,
    /// Voices being prepared (temporary).
    pub _spu_st_start_prepare_tmp_voice_bit: i32,
    /// Voices prepared.
    pub _spu_st_start_prepared_voice_bit: i32,
    /// Voices being stopped.
    pub _spu_st_stop_voice_bit: i32,
    /// Voices stopped (saved).
    pub _spu_st_stop_saved_voice_bit: i32,
    /// Temporary voice set.
    pub _spu_st_tmp_voice_bit: i32,
    /// Streaming environment handed to the caller.
    pub _spu_st_Info: SpuStEnv,
    /// Half of the stream buffer size.
    pub _spu_st_buf_sizeSBhalf: u32,
    /// Saved final blocks per voice.
    pub _spu_st_save_final_block: [i32; 98],
    /// Voice currently being prepared.
    pub _spu_st_start_prepare_voice_current: i32,
    /// Saved transfer callback.
    pub _spu_st_cb_transfer_saved: Option<SpuTransferCallbackProc>,
    /// Preparation-finished callback.
    pub _spu_st_cb_prepare_finished: Option<SpuStCallbackProc>,
    /// Prepare start lock.
    pub _spu_st_start_prepare_lock: i32,
    /// Auto-DMA buffer selector for streaming.
    pub _spu_st_bufferP: i32,
    /// Smallest voice being started.
    pub _spu_st_start_voice_smallest: i32,
    /// Smallest voice being stopped.
    pub _spu_st_stop_voice_smallest: i32,
    /// Saved IRQ callback.
    pub _spu_st_cb_IRQ_saved: Option<SpuIRQCallbackProc>,
    /// Stream-finished callback.
    pub _spu_st_cb_stream_finished: Option<SpuStCallbackProc>,
    /// IRQ address of the stream.
    pub _spu_st_addrIRQ: u32,
    /// Voice currently being transferred (temporary).
    pub _spu_st_start_tmp_voice_current: i32,
    /// Add start lock.
    pub _spu_st_start_add_lock: i32,
    /// Transfer-finished callback.
    pub _spu_st_cb_transfer_finished: Option<SpuStCallbackProc>,
    /// Smallest voice being prepared.
    pub _spu_st_start_prepare_voice_smallest: i32,
}

impl State {
    const fn new() -> Self {
        Self {
            _spu_tsa: [0; 2],
            _spu_transMode: 0,
            _spu_inTransfer: 1,
            _spu_transferCallback: None,
            _spu_AutoDMACallback: None,
            _spu_IRQCallback: None,
            g_DmaCoreIndex: 0,
            _spu_dma_mode: 0,
            _spu_transfer_startaddr: 0,
            _spu_transfer_time: 0,
            gMode: 0,
            gWhichBuff: 0,
            gHostAddr: core::ptr::null_mut(),
            gBufferSize48: 0,
            _spu_RQ: [0; 16],
            _spu_eea: [15, 15, 0, 0],
            _spu_core: 0,
            _spu_keystat: [0; 2],
            _spu_trans_mode: 0,
            _spu_rev_flag: 0,
            _spu_rev_reserve_wa: 0,
            _spu_rev_offsetaddr: 0,
            _spu_rev_attr: SpuReverbAttr::new(),
            _spu_RQvoice: 0,
            _spu_RQmask: 0,
            _spu_voice_centerNote: [[-16384; 24]; 2],
            _spu_env: 0,
            _spu_isCalled: 0,
            _spu_irq_callback: None,
            gDMADeliverEvent: 0,
            _spu_AllocBlockNum: 0,
            _spu_AllocLastNum: 0,
            _spu_memList: core::ptr::null_mut(),
            _spu_zerobuf: [0; 256],
            _spu_rev_workareasize: [
                0x2, 0x4d8, 0x3e8, 0x908, 0xdfc, 0x15bc, 0x1ed8, 0x3008, 0x3008, 0x780, 0x0, 0x0,
            ],
            _st_core: 0,
            _spu_st_stat_int: 0,
            _spu_st_start_voice_bit: 0,
            _spu_st_start_tmp_voice_bit: 0,
            _spu_st_start_add_voice_bit: 0,
            _spu_st_start_prepare_voice_bit: 0,
            _spu_st_start_prepare_tmp_voice_bit: 0,
            _spu_st_start_prepared_voice_bit: 0,
            _spu_st_stop_voice_bit: 0,
            _spu_st_stop_saved_voice_bit: 0,
            _spu_st_tmp_voice_bit: 0,
            _spu_st_Info: SpuStEnv::new(),
            _spu_st_buf_sizeSBhalf: 0,
            _spu_st_save_final_block: [0; 98],
            _spu_st_start_prepare_voice_current: 0,
            _spu_st_cb_transfer_saved: None,
            _spu_st_cb_prepare_finished: None,
            _spu_st_start_prepare_lock: 0,
            _spu_st_bufferP: 0,
            _spu_st_start_voice_smallest: 0,
            _spu_st_stop_voice_smallest: 0,
            _spu_st_cb_IRQ_saved: None,
            _spu_st_cb_stream_finished: None,
            _spu_st_addrIRQ: 0,
            _spu_st_start_tmp_voice_current: 0,
            _spu_st_start_add_lock: 0,
            _spu_st_cb_transfer_finished: None,
            _spu_st_start_prepare_voice_smallest: 0,
        }
    }
}

static mut STATE: State = State::new();

/// Mutable access to the libspu2 globals.
///
/// Mirrors the C global state; callers must not hold the reference
/// across a call that can re-enter the library (interrupt callbacks).
#[inline(never)]
pub fn st() -> &'static mut State {
    unsafe { &mut *core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}
