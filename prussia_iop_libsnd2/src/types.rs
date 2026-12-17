//! Public libsnd2 types and constants (`libsnd2.h`).

/// `SS_NOTICK`.
pub const SS_NOTICK: i32 = 0x1000;
/// `SS_NOTICK0`.
pub const SS_NOTICK0: i32 = 0;
/// `SS_TICK60`.
pub const SS_TICK60: i32 = 1;
/// `SS_TICK240`.
pub const SS_TICK240: i32 = 2;
/// `SS_TICK120`.
pub const SS_TICK120: i32 = 3;
/// `SS_TICK50`.
pub const SS_TICK50: i32 = 4;
/// `SS_TICKVSYNC`.
pub const SS_TICKVSYNC: i32 = 5;
/// `SS_TICKMODE_MAX`.
pub const SS_TICKMODE_MAX: i32 = 6;

/// `SSPLAY_INFINITY`.
pub const SSPLAY_INFINITY: i32 = 0;
/// `SSPLAY_PAUSE`.
pub const SSPLAY_PAUSE: i32 = 0;
/// `SSPLAY_PLAY`.
pub const SSPLAY_PLAY: i32 = 1;

/// `SS_SOFF`.
pub const SS_SOFF: i32 = 0;
/// `SS_SON`.
pub const SS_SON: i32 = 1;

/// `SS_MIX`.
pub const SS_MIX: i32 = 0;
/// `SS_REV`.
pub const SS_REV: i32 = 1;

/// `SS_SERIAL_A`.
pub const SS_SERIAL_A: i32 = 0;
/// `SS_SERIAL_B`.
pub const SS_SERIAL_B: i32 = 1;

/// `SS_MUTE_OFF`.
pub const SS_MUTE_OFF: i32 = 0;
/// `SS_MUTE_ON`.
pub const SS_MUTE_ON: i32 = 1;

/// `SS_IMEDIATE`.
pub const SS_IMEDIATE: i32 = 0;
/// `SS_IMMEDIATE`.
pub const SS_IMMEDIATE: i32 = 0;
/// `SS_WAIT_COMPLETED`.
pub const SS_WAIT_COMPLETED: i32 = 1;

/// `SS_REV_TYPE_CHECK`.
pub const SS_REV_TYPE_CHECK: i32 = -1;
/// `SS_REV_TYPE_OFF`.
pub const SS_REV_TYPE_OFF: i32 = 0;
/// `SS_REV_TYPE_ROOM`.
pub const SS_REV_TYPE_ROOM: i32 = 1;
/// `SS_REV_TYPE_STUDIO_A`.
pub const SS_REV_TYPE_STUDIO_A: i32 = 2;
/// `SS_REV_TYPE_STUDIO_B`.
pub const SS_REV_TYPE_STUDIO_B: i32 = 3;
/// `SS_REV_TYPE_STUDIO_C`.
pub const SS_REV_TYPE_STUDIO_C: i32 = 4;
/// `SS_REV_TYPE_HALL`.
pub const SS_REV_TYPE_HALL: i32 = 5;
/// `SS_REV_TYPE_SPACE`.
pub const SS_REV_TYPE_SPACE: i32 = 6;
/// `SS_REV_TYPE_ECHO`.
pub const SS_REV_TYPE_ECHO: i32 = 7;
/// `SS_REV_TYPE_DELAY`.
pub const SS_REV_TYPE_DELAY: i32 = 8;
/// `SS_REV_TYPE_PIPE`.
pub const SS_REV_TYPE_PIPE: i32 = 9;
/// `SS_REV_TYPE_MAX`.
pub const SS_REV_TYPE_MAX: i32 = 10;

/// `SSSKIP_TICK`.
pub const SSSKIP_TICK: i32 = 0;
/// `SSSKIP_NOTE4`.
pub const SSSKIP_NOTE4: i32 = 1;
/// `SSSKIP_NOTE8`.
pub const SSSKIP_NOTE8: i32 = 2;
/// `SSSKIP_BAR`.
pub const SSSKIP_BAR: i32 = 3;

/// `SS_SEQ_TABSIZ`: size of one sequence struct.
pub const SS_SEQ_TABSIZ: usize = 0xb0;

/// `SND_VOLL`.
pub const SND_VOLL: i32 = 1 << 0;
/// `SND_VOLR`.
pub const SND_VOLR: i32 = 1 << 1;
/// `SND_ADSR1`.
pub const SND_ADSR1: i32 = 1 << 2;
/// `SND_ADSR2`.
pub const SND_ADSR2: i32 = 1 << 3;
/// `SND_ADDR`.
pub const SND_ADDR: i32 = 1 << 4;
/// `SND_PITCH`.
pub const SND_PITCH: i32 = 1 << 5;

/// `CC_NUMBER`.
pub const CC_NUMBER: usize = 0;
/// `CC_BANKCHANGE`.
pub const CC_BANKCHANGE: usize = 1;
/// `CC_DATAENTRY`.
pub const CC_DATAENTRY: usize = 2;
/// `CC_MAINVOL`.
pub const CC_MAINVOL: usize = 3;
/// `CC_PANPOT`.
pub const CC_PANPOT: usize = 4;
/// `CC_EXPRESSION`.
pub const CC_EXPRESSION: usize = 5;
/// `CC_DAMPER`.
pub const CC_DAMPER: usize = 6;
/// `CC_NRPN1`.
pub const CC_NRPN1: usize = 7;
/// `CC_NRPN2`.
pub const CC_NRPN2: usize = 8;
/// `CC_RPN1`.
pub const CC_RPN1: usize = 9;
/// `CC_RPN2`.
pub const CC_RPN2: usize = 10;
/// `CC_EXTERNAL`.
pub const CC_EXTERNAL: usize = 11;
/// `CC_RESETALL`.
pub const CC_RESETALL: usize = 12;
/// `CC_MAX`.
pub const CC_MAX: usize = 13;

/// `DE_PRIORITY`.
pub const DE_PRIORITY: usize = 0;
/// `DE_MODE`.
pub const DE_MODE: usize = 1;
/// `DE_LIMITL`.
pub const DE_LIMITL: usize = 2;
/// `DE_LIMITH`.
pub const DE_LIMITH: usize = 3;
/// `DE_ADSR_AR_L`.
pub const DE_ADSR_AR_L: usize = 4;
/// `DE_ADSR_AR_E`.
pub const DE_ADSR_AR_E: usize = 5;
/// `DE_ADSR_DR`.
pub const DE_ADSR_DR: usize = 6;
/// `DE_ADSR_SL`.
pub const DE_ADSR_SL: usize = 7;
/// `DE_ADSR_SR_L`.
pub const DE_ADSR_SR_L: usize = 8;
/// `DE_ADSR_SR_E`.
pub const DE_ADSR_SR_E: usize = 9;
/// `DE_ADSR_RR_L`.
pub const DE_ADSR_RR_L: usize = 10;
/// `DE_ADSR_RR_E`.
pub const DE_ADSR_RR_E: usize = 11;
/// `DE_ADSR_SR`.
pub const DE_ADSR_SR: usize = 12;
/// `DE_VIB_TIME`.
pub const DE_VIB_TIME: usize = 13;
/// `DE_PORTA_DEPTH`.
pub const DE_PORTA_DEPTH: usize = 14;
/// `DE_REV_TYPE`.
pub const DE_REV_TYPE: usize = 15;
/// `DE_REV_DEPTH`.
pub const DE_REV_DEPTH: usize = 16;
/// `DE_ECHO_FB`.
pub const DE_ECHO_FB: usize = 17;
/// `DE_ECHO_DELAY`.
pub const DE_ECHO_DELAY: usize = 18;
/// `DE_DELAY`.
pub const DE_DELAY: usize = 19;
/// `DE_MAX`.
pub const DE_MAX: usize = 20;

/// `VabHdr` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct VabHdr {
    /// `form`.
    pub form: i32,
    /// `ver`.
    pub ver: i32,
    /// `id`.
    pub id: i32,
    /// `fsize`.
    pub fsize: u32,
    /// `reserved0`.
    pub reserved0: u16,
    /// `ps`.
    pub ps: u16,
    /// `ts`.
    pub ts: u16,
    /// `vs`.
    pub vs: u16,
    /// `mvol`.
    pub mvol: u8,
    /// `pan`.
    pub pan: u8,
    /// `attr1`.
    pub attr1: u8,
    /// `attr2`.
    pub attr2: u8,
    /// `reserved1`.
    pub reserved1: u32,
}

/// `ProgAtr` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ProgAtr {
    /// `tones`.
    pub tones: u8,
    /// `mvol`.
    pub mvol: u8,
    /// `prior`.
    pub prior: u8,
    /// `mode`.
    pub mode: u8,
    /// `mpan`.
    pub mpan: u8,
    /// `reserved0`.
    pub reserved0: i8,
    /// `attr`.
    pub attr: i16,
    /// `m_fake_prog_idx`.
    pub m_fake_prog_idx: u32,
    /// `m_vag_spu_addr_hi`.
    pub m_vag_spu_addr_hi: u16,
    /// `m_vag_spu_addr_lo`.
    pub m_vag_spu_addr_lo: u16,
}

/// `VagAtr` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct VagAtr {
    /// `prior`.
    pub prior: u8,
    /// `mode`.
    pub mode: u8,
    /// `vol`.
    pub vol: u8,
    /// `pan`.
    pub pan: u8,
    /// `center`.
    pub center: u8,
    /// `shift`.
    pub shift: u8,
    /// `min`.
    pub min: u8,
    /// `max`.
    pub max: u8,
    /// `vibW`.
    pub vibW: u8,
    /// `vibT`.
    pub vibT: u8,
    /// `porW`.
    pub porW: u8,
    /// `porT`.
    pub porT: u8,
    /// `pbmin`.
    pub pbmin: u8,
    /// `pbmax`.
    pub pbmax: u8,
    /// `reserved1`.
    pub reserved1: u8,
    /// `reserved2`.
    pub reserved2: u8,
    /// `adsr1`.
    pub adsr1: u16,
    /// `adsr2`.
    pub adsr2: u16,
    /// `prog`.
    pub prog: i16,
    /// `vag`.
    pub vag: i16,
    /// `reserved`.
    pub reserved: [i16; 4],
}

/// `SndVolume` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SndVolume {
    /// Left.
    pub left: u16,
    /// Right.
    pub right: u16,
}

/// `SndVolume2` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SndVolume2 {
    /// Left.
    pub left: i16,
    /// Right.
    pub right: i16,
}

/// `SndRegisterAttr` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SndRegisterAttr {
    /// Volume.
    pub volume: SndVolume2,
    /// Pitch.
    pub pitch: i16,
    /// Mask.
    pub mask: i16,
    /// Address.
    pub addr: i16,
    /// ADSR1.
    pub adsr1: i16,
    /// ADSR2.
    pub adsr2: i16,
}

/// `SndVoiceStats` (`libsnd2.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SndVoiceStats {
    /// `vagId`.
    pub vagId: i16,
    /// `vabId`.
    pub vabId: i16,
    /// `pitch`.
    pub pitch: u16,
    /// `note`.
    pub note: i16,
    /// `tone`.
    pub tone: i16,
    /// `prog_num`.
    pub prog_num: i16,
    /// `prog_actual`.
    pub prog_actual: i16,
    /// `vol`.
    pub vol: i16,
    /// `pan`.
    pub pan: i16,
}

/// `SsMarkCallbackProc` (`libsnd2.h`).
pub type SsMarkCallbackProc = extern "C" fn(i16, i16, i16);

/// MIDI control-change handler (`void (*)(s16 sep_no, s16 seq_no, u8)`).
pub type SsControlProc = unsafe extern "C" fn(i16, i16, u8);

/// NRPN entry handler (`void (*)(s16 vab_id, s16 prog, s16 tone,
/// VagAtr, s16 fn_idx, u8)`).
pub type SsCcentryProc = unsafe extern "C" fn(i16, i16, i16, VagAtr, i16, u8);

/// `_SsFCALL` (`libsnd2.h`): the MIDI event dispatch table.
#[repr(C)]
pub struct SsFCall {
    /// Note-on handler.
    pub noteon: Option<unsafe extern "C" fn(i16, i16, u8, u8)>,
    /// Program-change handler.
    pub programchange: Option<unsafe extern "C" fn(i16, i16, u8)>,
    /// Pitch-bend handler.
    pub pitchbend: Option<unsafe extern "C" fn(i16, i16)>,
    /// Meta-event handler.
    pub metaevent: Option<unsafe extern "C" fn(i16, i16, u8)>,
    /// Control-change handlers.
    pub control: [Option<SsControlProc>; CC_MAX],
    /// NRPN entry handlers.
    pub ccentry: [Option<SsCcentryProc>; DE_MAX],
}

impl SsFCall {
    /// All-zero table.
    pub const fn new() -> Self {
        Self {
            noteon: None,
            programchange: None,
            pitchbend: None,
            metaevent: None,
            control: [None; CC_MAX],
            ccentry: [None; DE_MAX],
        }
    }
}
