//! `SpuSetVoiceAttr` (`s_sva.c`) and `SpuSetKeyOnWithAttr` (`s_skowa.c`).

use crate::consts::*;
use crate::regs::{r_rxx, w_rxx};
use crate::spu::{_spu_FsetRXX, _spu_wait};
use crate::state::{st, SpuVoiceAttr};

/// `SpuSetVoiceAttr` (`s_sva.c`).
pub unsafe fn SpuSetVoiceAttr(arg: *mut SpuVoiceAttr) {
    let mut attr_mask = (*arg).mask;

    if attr_mask == 0 {
        attr_mask = 0xFFFF_FFFF;
    }
    let mut voice_num = 0;
    while voice_num < 24 {
        if ((*arg).voice & (1 << voice_num)) != 0 {
            let converted_voice_num = 8 * voice_num;
            let regtmp = 2 * (voice_num * 2 + voice_num);
            let core = st()._spu_core;
            if (attr_mask & SPU_VOICE_PITCH) != 0 {
                w_rxx(512 * core + 2 + converted_voice_num, (*arg).pitch);
            }
            if (attr_mask & SPU_VOICE_SAMPLE_NOTE) != 0 {
                *st()._spu_voice_centerNote[core as usize]
                    .as_mut_ptr()
                    .add(voice_num as usize) = (*arg).sample_note as i16;
            }
            if (attr_mask & SPU_VOICE_NOTE) != 0 {
                let cn = *st()._spu_voice_centerNote[core as usize]
                    .as_ptr()
                    .add(voice_num as usize);
                w_rxx(
                    512 * core + 2 + converted_voice_num,
                    crate::note::_spu_note2pitch(
                        (((cn as i32) >> 8) & 0xFF) as u16,
                        cn as u8 as u16,
                        ((*arg).note >> 8) & 0xFF,
                        (*arg).note as u8 as u16,
                    ),
                );
            }
            if (attr_mask & SPU_VOICE_VOLL) != 0 {
                let mut vol_left_upper = 0;
                let mut vol_left_clamped: i16 = ((*arg).volume.left as i32 & !0x8000) as i16;
                if (attr_mask & SPU_VOICE_VOLMODEL) != 0 {
                    vol_left_upper = match (*arg).volmode.left as i32 {
                        SPU_VOICE_LINEARIncN => 0x8000,
                        SPU_VOICE_LINEARIncR => 0x9000,
                        SPU_VOICE_LINEARDecN => 0xA000,
                        SPU_VOICE_LINEARDecR => 0xB000,
                        SPU_VOICE_EXPIncN => 0xC000,
                        SPU_VOICE_EXPIncR => 0xD000,
                        SPU_VOICE_EXPDec => 0xE000,
                        _ => 0,
                    };
                }
                if vol_left_upper != 0 {
                    let vol_left = (*arg).volume.left as i32;
                    if vol_left < 128 {
                        if vol_left < 0 {
                            vol_left_clamped = 0;
                        }
                    } else {
                        vol_left_clamped = 127;
                    }
                }
                w_rxx(
                    512 * core + converted_voice_num,
                    (vol_left_clamped as i32 | vol_left_upper) as u16,
                );
            }
            if (attr_mask & SPU_VOICE_VOLR) != 0 {
                let mut vol_right_upper = 0;
                let mut vol_right_clamped: i16 = ((*arg).volume.right as i32 & !0x8000) as i16;
                if (attr_mask & SPU_VOICE_VOLMODER) != 0 {
                    vol_right_upper = match (*arg).volmode.right as i32 {
                        SPU_VOICE_LINEARIncN => 0x8000,
                        SPU_VOICE_LINEARIncR => 0x9000,
                        SPU_VOICE_LINEARDecN => 0xA000,
                        SPU_VOICE_LINEARDecR => 0xB000,
                        SPU_VOICE_EXPIncN => 0xC000,
                        SPU_VOICE_EXPIncR => 0xD000,
                        SPU_VOICE_EXPDec => 0xE000,
                        _ => 0,
                    };
                }
                if vol_right_upper != 0 {
                    let vol_right = (*arg).volume.right as i32;
                    if vol_right < 128 {
                        if vol_right < 0 {
                            vol_right_clamped = 0;
                        }
                    } else {
                        vol_right_clamped = 127;
                    }
                }
                w_rxx(
                    512 * core + 1 + converted_voice_num,
                    (vol_right_clamped as i32 | vol_right_upper) as u16,
                );
            }
            if (attr_mask & SPU_VOICE_WDSA) != 0 {
                _spu_FsetRXX(regtmp + 224, ((*arg).addr >> 4) << 4, 1);
            }
            if (attr_mask & SPU_VOICE_LSAX) != 0 {
                _spu_FsetRXX(regtmp + 226, ((*arg).loop_addr >> 4) << 4, 1);
            }
            if (attr_mask & SPU_VOICE_ADSR_ADSR1) != 0 {
                w_rxx(512 * core + 3 + converted_voice_num, (*arg).adsr1);
            }
            if (attr_mask & SPU_VOICE_ADSR_ADSR2) != 0 {
                w_rxx(512 * core + 4 + converted_voice_num, (*arg).adsr2);
            }
            if (attr_mask & SPU_VOICE_ADSR_AR) != 0 {
                let mut attr_ar = (*arg).ar as u32;
                if attr_ar >= 0x80 {
                    attr_ar = 127;
                }
                let mut adsr_ar_part: i16 = 0;
                if ((attr_mask & SPU_VOICE_ADSR_AMODE) != 0)
                    && (*arg).a_mode == SPU_VOICE_EXPIncN
                {
                    adsr_ar_part = 128;
                }
                let a = 512 * core + 3 + converted_voice_num;
                w_rxx(
                    a,
                    (r_rxx(a) as u8 as u16)
                        | (((attr_ar as u16 | adsr_ar_part as u16) as i32) << 8) as u16,
                );
            }
            if (attr_mask & SPU_VOICE_ADSR_DR) != 0 {
                let mut adsr_dr_part = (*arg).dr as u32;
                if adsr_dr_part >= 0x10 {
                    adsr_dr_part = 15;
                }
                let a = 512 * core + 3 + converted_voice_num;
                w_rxx(a, (r_rxx(a) & !0xF0) | (16 * adsr_dr_part) as u16);
            }
            if (attr_mask & SPU_VOICE_ADSR_SR) != 0 {
                let mut adsr_sr_part = (*arg).sr as u32;
                if adsr_sr_part >= 0x80 {
                    adsr_sr_part = 127;
                }
                let mut converted_s_mode: i16 = 256;
                if (attr_mask & SPU_VOICE_ADSR_SMODE) != 0 {
                    converted_s_mode = match (*arg).s_mode {
                        SPU_VOICE_LINEARIncN => 0,
                        SPU_VOICE_EXPIncN => 512,
                        SPU_VOICE_EXPDec => 768,
                        _ => 256,
                    };
                }
                let a = 512 * core + 4 + converted_voice_num;
                w_rxx(
                    a,
                    (r_rxx(a) & 0x3F)
                        | (((adsr_sr_part as u16 | converted_s_mode as u16) as i32) << 6) as u16,
                );
            }
            if (attr_mask & SPU_VOICE_ADSR_RR) != 0 {
                let mut adsr_rr_part = (*arg).rr as u32;
                if adsr_rr_part >= 0x20 {
                    adsr_rr_part = 31;
                }
                let mut attr_r_mode_converted: i16 = 0;
                if (attr_mask & SPU_VOICE_ADSR_RMODE) != 0 && (*arg).r_mode == SPU_VOICE_EXPDec {
                    attr_r_mode_converted = 32;
                }
                let a = 512 * core + 4 + converted_voice_num;
                w_rxx(
                    a,
                    (r_rxx(a) & !0x3F) | adsr_rr_part as u16 | attr_r_mode_converted as u16,
                );
            }
            if (attr_mask & SPU_VOICE_ADSR_SL) != 0 {
                let mut attr_sl = (*arg).sl as u32;
                if attr_sl >= 0x10 {
                    attr_sl = 15;
                }
                let a = 512 * core + 3 + converted_voice_num;
                w_rxx(a, (r_rxx(a) & !0xF) | attr_sl as u16);
            }
        }
        voice_num += 1;
    }
    _spu_wait();
}

/// `SpuSetKeyOnWithAttr` (`s_skowa.c`).
pub unsafe fn SpuSetKeyOnWithAttr(attr: *mut SpuVoiceAttr) {
    SpuSetVoiceAttr(attr);
    crate::s_sk::SpuSetKey(SPU_ON, (*attr).voice);
}
