//! Shared volume helpers: the mode decoding repeated across the
//! `s_gv*`/`s_gc*` getters and the signed conversion of raw register
//! values.

use crate::consts::*;

/// Decode the volume-mode bits of a register value (only when bit 15
/// is set), masking them off. Returns the `SPU_VOICE_*` mode.
pub fn decode_vol_mode(v: &mut u16) -> i32 {
    let mut mode = 0;

    if (*v & 0x8000) != 0 {
        match *v & 0xF000 {
            0x8000 => mode = SPU_VOICE_LINEARIncN,
            0x9000 => mode = SPU_VOICE_LINEARIncR,
            0xA000 => mode = SPU_VOICE_LINEARDecN,
            0xB000 => mode = SPU_VOICE_LINEARDecR,
            0xC000 => mode = SPU_VOICE_EXPIncN,
            0xD000 => mode = SPU_VOICE_EXPIncR,
            0xE000 | 0xF000 => mode = SPU_VOICE_EXPDec,
            _ => {}
        }
        *v &= !0xF000;
    }
    mode
}

/// Convert a raw volume register value to the signed API value
/// (`v < 0x4000 ? v : v + 0x8000`).
pub fn vol_to_s16(v: u16) -> i16 {
    if v < 0x4000 {
        v as i16
    } else {
        (v as i32 + 0x8000) as i16
    }
}

/// Encode a `SPU_VOICE_*` volume mode into its register bits.
pub fn encode_vol_mode(mode: i32) -> i32 {
    match mode {
        SPU_VOICE_LINEARIncN => 0x8000,
        SPU_VOICE_LINEARIncR => 0x9000,
        SPU_VOICE_LINEARDecN => 0xA000,
        SPU_VOICE_LINEARDecR => 0xB000,
        SPU_VOICE_EXPIncN => 0xC000,
        SPU_VOICE_EXPIncR => 0xD000,
        SPU_VOICE_EXPDec => 0xE000,
        _ => 0,
    }
}
