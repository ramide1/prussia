//! `SpuSetVoiceAttr` (`s_sva.c`), `SpuNSetVoiceAttr` (`sn_sva.c`) and
//! `SpuSetKeyOnWithAttr` (`s_skowa.c`).

use crate::consts::*;
use crate::regs::{r_rxx, w_rxx};
use crate::spu::{_spu_FsetRXX, _spu_wait};
use crate::state::{st, SpuVoiceAttr};

/// The per-voice body shared by `SpuSetVoiceAttr` and
/// `SpuNSetVoiceAttr`.
unsafe fn set_voice_fields(voice_num: i32, attr_mask: u32, arg: *mut SpuVoiceAttr) {
    let core = st()._spu_core;
    let converted_voice_num = 8 * voice_num;
    let regtmp = 2 * (voice_num * 2 + voice_num);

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
        let vol_left_upper = if (attr_mask & SPU_VOICE_VOLMODEL) != 0 {
            crate::volume::encode_vol_mode((*arg).volmode.left as i32)
        } else {
            0
        };
        let mut vol_left_clamped: i16 = ((*arg).volume.left as i32 & !0x8000) as i16;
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
        let vol_right_upper = if (attr_mask & SPU_VOICE_VOLMODER) != 0 {
            crate::volume::encode_vol_mode((*arg).volmode.right as i32)
        } else {
            0
        };
        let mut vol_right_clamped: i16 = ((*arg).volume.right as i32 & !0x8000) as i16;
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
        let adsr_ar_part: i16 = if ((attr_mask & SPU_VOICE_ADSR_AMODE) != 0)
            && (*arg).a_mode == SPU_VOICE_EXPIncN
        {
            128
        } else {
            0
        };
        let a = 512 * core + 3 + converted_voice_num;
        w_rxx(
            a,
            (r_rxx(a) as u8 as u16) | (((attr_ar as u16 | adsr_ar_part as u16) as i32) << 8) as u16,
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
            (r_rxx(a) & 0x3F) | (((adsr_sr_part as u16 | converted_s_mode as u16) as i32) << 6) as u16,
        );
    }
    if (attr_mask & SPU_VOICE_ADSR_RR) != 0 {
        let mut adsr_rr_part = (*arg).rr as u32;
        if adsr_rr_part >= 0x20 {
            adsr_rr_part = 31;
        }
        let attr_r_mode_converted: i16 =
            if (attr_mask & SPU_VOICE_ADSR_RMODE) != 0 && (*arg).r_mode == SPU_VOICE_EXPDec {
                32
            } else {
                0
            };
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

/// `SpuSetVoiceAttr` (`s_sva.c`): apply the attributes to every voice
/// in the `voice` bitmask.
pub unsafe fn SpuSetVoiceAttr(arg: *mut SpuVoiceAttr) {
    let mut attr_mask = (*arg).mask;

    if attr_mask == 0 {
        attr_mask = 0xFFFF_FFFF;
    }
    let mut voice_num = 0;
    while voice_num < 24 {
        if ((*arg).voice & (1 << voice_num)) != 0 {
            set_voice_fields(voice_num, attr_mask, arg);
        }
        voice_num += 1;
    }
    _spu_wait();
}

/// `SpuNSetVoiceAttr` (`sn_sva.c`): apply the attributes to one voice.
pub unsafe fn SpuNSetVoiceAttr(v_num: i32, arg: *mut SpuVoiceAttr) {
    let mut attr_mask = (*arg).mask;

    if attr_mask == 0 {
        attr_mask = 0xFFFF_FFFF;
    }
    set_voice_fields(v_num, attr_mask, arg);
    _spu_wait();
}

/// `SpuSetKeyOnWithAttr` (`s_skowa.c`).
pub unsafe fn SpuSetKeyOnWithAttr(attr: *mut SpuVoiceAttr) {
    SpuSetVoiceAttr(attr);
    crate::s_sk::SpuSetKey(SPU_ON, (*attr).voice);
}

/// `SpuLSetVoiceAttr` (`sl_sva.c`): apply the attributes of a voice
/// list.
pub unsafe fn SpuLSetVoiceAttr(num: i32, arg_list: *mut crate::state::SpuLVoiceAttr) {
    let mut v3 = 0;
    while v3 < num {
        let entry = arg_list.add(v3 as usize);
        let mut attr_mask = (*entry).attr.mask;

        if attr_mask == 0 {
            attr_mask = 0xFFFF_FFFF;
        }
        let voice_num = (*entry).voiceNum as i32;
        set_voice_fields(voice_num, attr_mask, core::ptr::addr_of_mut!((*entry).attr));
        v3 += 1;
    }
    _spu_wait();
}

/// `SpuRSetVoiceAttr` (`sr_sva.c`): apply the attributes to the voices
/// of `arg.voice` within `min_`..=`max_`.
pub unsafe fn SpuRSetVoiceAttr(min_: i32, max_: i32, arg: *mut SpuVoiceAttr) -> i32 {
    let mut attr_mask = (*arg).mask;

    if attr_mask == 0 {
        attr_mask = 0xFFFF_FFFF;
    }
    let mut min_ = min_;
    let mut v5 = max_;
    if min_ < 0 {
        min_ = 0;
    }
    if min_ >= 24 {
        return crate::voice_get::SPU_INVALID_ARGS;
    }
    if max_ >= 24 {
        v5 = 23;
    }
    if v5 < 0 {
        return crate::voice_get::SPU_INVALID_ARGS;
    }
    let v8 = v5 + 1;
    if v5 < min_ {
        return crate::voice_get::SPU_INVALID_ARGS;
    }
    let mut i = min_;
    while i < v8 {
        if ((*arg).voice & (1 << i)) != 0 {
            set_voice_fields(i, attr_mask, arg);
        }
        i += 1;
    }
    _spu_wait();
    crate::voice_get::SPU_SUCCESS
}
