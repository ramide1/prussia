//! libspu2.h constants used across the port.

/// `SPU_OFF`.
pub const SPU_OFF: i32 = 0;
/// `SPU_ON`.
pub const SPU_ON: i32 = 1;
/// `SPU_CLEAR`.
pub const SPU_CLEAR: i32 = 2;
/// `SPU_RESET`.
pub const SPU_RESET: i32 = 3;
/// `SPU_DONT_CARE`.
pub const SPU_DONT_CARE: i32 = 4;
/// `SPU_ALL`.
pub const SPU_ALL: i32 = 0;
/// `SPU_CDONLY`.
pub const SPU_CDONLY: i32 = 5;
/// `SPU_VOICEONLY`.
pub const SPU_VOICEONLY: i32 = 6;
/// `SPU_CONT`.
pub const SPU_CONT: i32 = 7;
/// `SPU_BIT`.
pub const SPU_BIT: i32 = 8;
/// `SPU_OFF_ENV_ON`.
pub const SPU_OFF_ENV_ON: i32 = 2;
/// `SPU_ON_ENV_OFF`.
pub const SPU_ON_ENV_OFF: i32 = 3;

/// `SPU_VOICE_VOLL`.
pub const SPU_VOICE_VOLL: u32 = 1 << 0;
/// `SPU_VOICE_VOLR`.
pub const SPU_VOICE_VOLR: u32 = 1 << 1;
/// `SPU_VOICE_VOLMODEL`.
pub const SPU_VOICE_VOLMODEL: u32 = 1 << 2;
/// `SPU_VOICE_VOLMODER`.
pub const SPU_VOICE_VOLMODER: u32 = 1 << 3;
/// `SPU_VOICE_PITCH`.
pub const SPU_VOICE_PITCH: u32 = 1 << 4;
/// `SPU_VOICE_NOTE`.
pub const SPU_VOICE_NOTE: u32 = 1 << 5;
/// `SPU_VOICE_SAMPLE_NOTE`.
pub const SPU_VOICE_SAMPLE_NOTE: u32 = 1 << 6;
/// `SPU_VOICE_WDSA`.
pub const SPU_VOICE_WDSA: u32 = 1 << 7;
/// `SPU_VOICE_ADSR_AMODE`.
pub const SPU_VOICE_ADSR_AMODE: u32 = 1 << 8;
/// `SPU_VOICE_ADSR_SMODE`.
pub const SPU_VOICE_ADSR_SMODE: u32 = 1 << 9;
/// `SPU_VOICE_ADSR_RMODE`.
pub const SPU_VOICE_ADSR_RMODE: u32 = 1 << 10;
/// `SPU_VOICE_ADSR_AR`.
pub const SPU_VOICE_ADSR_AR: u32 = 1 << 11;
/// `SPU_VOICE_ADSR_DR`.
pub const SPU_VOICE_ADSR_DR: u32 = 1 << 12;
/// `SPU_VOICE_ADSR_SR`.
pub const SPU_VOICE_ADSR_SR: u32 = 1 << 13;
/// `SPU_VOICE_ADSR_RR`.
pub const SPU_VOICE_ADSR_RR: u32 = 1 << 14;
/// `SPU_VOICE_ADSR_SL`.
pub const SPU_VOICE_ADSR_SL: u32 = 1 << 15;
/// `SPU_VOICE_LSAX`.
pub const SPU_VOICE_LSAX: u32 = 1 << 16;
/// `SPU_VOICE_ADSR_ADSR1`.
pub const SPU_VOICE_ADSR_ADSR1: u32 = 1 << 17;
/// `SPU_VOICE_ADSR_ADSR2`.
pub const SPU_VOICE_ADSR_ADSR2: u32 = 1 << 18;

/// `SPU_VOICE_LINEARIncN`.
pub const SPU_VOICE_LINEARIncN: i32 = 0;
/// `SPU_VOICE_LINEARIncR`.
pub const SPU_VOICE_LINEARIncR: i32 = 1;
/// `SPU_VOICE_LINEARDecN`.
pub const SPU_VOICE_LINEARDecN: i32 = 2;
/// `SPU_VOICE_LINEARDecR`.
pub const SPU_VOICE_LINEARDecR: i32 = 3;
/// `SPU_VOICE_EXPIncN`.
pub const SPU_VOICE_EXPIncN: i32 = 4;
/// `SPU_VOICE_EXPIncR`.
pub const SPU_VOICE_EXPIncR: i32 = 5;
/// `SPU_VOICE_EXPDec`.
pub const SPU_VOICE_EXPDec: i32 = 6;

/// `SPU_EVENT_KEY`.
pub const SPU_EVENT_KEY: u32 = 1 << 0;
/// `SPU_EVENT_PITCHLFO`.
pub const SPU_EVENT_PITCHLFO: u32 = 1 << 1;
/// `SPU_EVENT_NOISE`.
pub const SPU_EVENT_NOISE: u32 = 1 << 2;
/// `SPU_EVENT_REVERB`.
pub const SPU_EVENT_REVERB: u32 = 1 << 3;

/// `SPU_TRANSFER_BY_DMA`.
pub const SPU_TRANSFER_BY_DMA: u32 = 0;
/// `SPU_TRANSFER_BY_IO`.
pub const SPU_TRANSFER_BY_IO: u32 = 1;

/// `SPU_AUTODMA_ONESHOT`.
pub const SPU_AUTODMA_ONESHOT: i32 = 0;
/// `SPU_AUTODMA_LOOP`.
pub const SPU_AUTODMA_LOOP: i32 = 1;
/// `SPU_AUTODMA_START_ADDR`.
pub const SPU_AUTODMA_START_ADDR: i32 = 1 << 1;
/// `SPU_AUTODMA_BIT4`.
pub const SPU_AUTODMA_BIT4: i32 = 1 << 4;
/// `SPU_AUTODMA_BIT6`.
pub const SPU_AUTODMA_BIT6: i32 = 1 << 6;
/// `SPU_AUTODMA_BIT7` (upstream defines it as `(1 << 6)` too).
pub const SPU_AUTODMA_BIT7: i32 = 1 << 6;
