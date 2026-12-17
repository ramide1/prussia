//! Attribute getters (`s_gca.c`, `s_gcmva.c`, `s_gvada.c`, `s_gvva.c`).

use crate::consts::*;
use crate::regs::r_rxx;
use crate::state::{st, SpuCommonAttr};
use crate::volume::{decode_vol_mode, vol_to_s16};

/// `SpuGetCommonMasterVolumeAttr` (`s_gcmva.c`).
pub unsafe fn SpuGetCommonMasterVolumeAttr(
    mvol_left: *mut i16,
    mvol_right: *mut i16,
    mvolmode_left: *mut i16,
    mvolmode_right: *mut i16,
) {
    let base = 20 * st()._spu_core;
    let mut v6 = r_rxx(base + 944);
    let mut v7 = r_rxx(base + 945);

    let v4 = decode_vol_mode(&mut v6) as i16;
    let v8 = decode_vol_mode(&mut v7) as i16;
    *mvolmode_left = v4;
    *mvolmode_right = v8;
    *mvol_left = vol_to_s16(v6);
    *mvol_right = vol_to_s16(v7);
}

/// `SpuGetCommonAttr` (`s_gca.c`).
pub unsafe fn SpuGetCommonAttr(attr: *mut SpuCommonAttr) {
    let base = 20 * st()._spu_core;
    let mut v4 = r_rxx(base + 944);
    let mut v5 = r_rxx(base + 945);

    let v2 = decode_vol_mode(&mut v4) as i16;
    let v6 = decode_vol_mode(&mut v5) as i16;
    (*attr).mvol.left = vol_to_s16(v4);
    (*attr).mvol.right = vol_to_s16(v5);
    (*attr).mvolmode.right = v6;
    (*attr).mvolmode.left = v2;
    let v11 = 20 * st()._spu_core;
    (*attr).mvolx.left = r_rxx(v11 + 972) as i16;
    (*attr).mvolx.right = r_rxx(v11 + 973) as i16;
    (*attr).cd.volume.left = r_rxx(v11 + 968) as i16;
    (*attr).cd.volume.right = r_rxx(v11 + 969) as i16;
    (*attr).cd.reverb = ((r_rxx(512 * st()._spu_core + 205) & 4) != 0) as i32;
    (*attr).cd.mix = ((r_rxx(512 * st()._spu_core + 205) & 1) != 0) as i32;
    let v13 = 20 * st()._spu_core;
    (*attr).ext.volume.left = r_rxx(v13 + 970) as i16;
    (*attr).ext.volume.right = r_rxx(v13 + 971) as i16;
    (*attr).ext.reverb = ((r_rxx(512 * st()._spu_core + 205) & 8) != 0) as i32;
    (*attr).ext.mix = ((r_rxx(512 * st()._spu_core + 205) & 2) != 0) as i32;
}

/// `SpuGetVoiceADSRAttr` (`s_gvada.c`).
pub unsafe fn SpuGetVoiceADSRAttr(
    v_num: i32,
    ar: *mut u16,
    dr: *mut u16,
    sr: *mut u16,
    rr: *mut u16,
    sl: *mut u16,
    ar_mode: *mut i32,
    sr_mode: *mut i32,
    rr_mode: *mut i32,
) {
    let base = 512 * st()._spu_core + 8 * (v_num & 0x1F);
    let v10 = r_rxx(base + 3);
    let v11 = r_rxx(base + 4) as u32;

    *ar = ((v10 >> 8) & 0x3F) as u16;
    *ar_mode = SPU_VOICE_LINEARIncN;
    if (v10 & 0x8000) != 0 {
        *ar_mode = SPU_VOICE_EXPIncN;
    }
    *dr = (((v10 & 0xF0) as u8) >> 4) as u16;
    *sr = ((v11 >> 6) & 0x7F) as u16;
    match v11 & 0xE000 {
        0xC000 => *sr_mode = SPU_VOICE_EXPDec,
        0x8000 => *sr_mode = SPU_VOICE_EXPIncN,
        0x4000 => *sr_mode = SPU_VOICE_LINEARDecN,
        _ => *sr_mode = SPU_VOICE_LINEARIncN,
    }
    *rr = (v11 & 0x1F) as u16;
    *rr_mode = SPU_VOICE_LINEARDecN;
    if (v11 & 0x20) != 0 {
        *rr_mode = SPU_VOICE_EXPDec;
    }
    *sl = (v10 & 0xF) as u16;
}

/// `SpuGetVoiceVolumeAttr` (`s_gvva.c`).
pub unsafe fn SpuGetVoiceVolumeAttr(
    v_num: i32,
    voll: *mut i16,
    volr: *mut i16,
    voll_mode: *mut i16,
    volr_mode: *mut i16,
) {
    let base = 512 * st()._spu_core + 8 * (v_num & 0x1F);
    let mut v6 = r_rxx(base);
    let mut v7 = r_rxx(base + 1);

    let v8 = decode_vol_mode(&mut v6) as i16;
    let v10 = decode_vol_mode(&mut v7) as i16;
    *voll_mode = v8;
    *volr_mode = v10;
    *voll = vol_to_s16(v6);
    *volr = vol_to_s16(v7);
}

/// `SpuGetVoiceAttr` (`s_gva.c`).
pub unsafe fn SpuGetVoiceAttr(arg: *mut crate::state::SpuVoiceAttr) {
    let mut v2: i32 = -1;
    let mut v3 = 0;
    while v3 < 24 {
        if ((*arg).voice & (1 << v3)) != 0 {
            v2 = v3;
            break;
        }
        v3 += 1;
    }
    let v6 = 8 * v2;
    if v2 == -1 {
        return;
    }
    let core = st()._spu_core;
    let mut v8 = r_rxx(512 * core + v6);
    let mut v9 = r_rxx(512 * core + v6 + 1);
    let v10 = decode_vol_mode(&mut v8) as i16;
    let v12 = decode_vol_mode(&mut v9) as i16;

    (*arg).volume.left = vol_to_s16(v8);
    (*arg).volume.right = vol_to_s16(v9);
    (*arg).volmode.left = v10;
    (*arg).volmode.right = v12;
    let v16 = 512 * core + v6;
    (*arg).volumex.left = r_rxx(v16 + 6) as i16;
    (*arg).volumex.right = r_rxx(v16 + 7) as i16;
    (*arg).pitch = r_rxx(v16 + 2);
    let cn = *st()._spu_voice_centerNote[core as usize]
        .as_ptr()
        .add(v2 as usize);
    let v17 = crate::note::_spu_pitch2note(
        (((cn as i32) >> 8) & 0xFF) as i16,
        cn as u8 as i16,
        (*arg).pitch,
    );
    if v17 < 0 {
        (*arg).note = 0;
    } else {
        (*arg).note = v17 as u16;
    }
    (*arg).sample_note = cn as u16;
    (*arg).envx = r_rxx(v16 + 5) as i16;
    (*arg).addr = crate::spu::_spu_MGFgetRXX2(224) as u32;
    (*arg).loop_addr = crate::spu::_spu_MGFgetRXX2(226) as u32;
    let v22 = r_rxx(v16 + 3) as u32;
    let v23 = r_rxx(v16 + 4) as u32;
    (*arg).a_mode = if (v22 & 0x8000) == 0 {
        SPU_VOICE_LINEARIncN
    } else {
        SPU_VOICE_EXPIncN
    };
    (*arg).s_mode = match v23 & 0xE000 {
        0xC000 => SPU_VOICE_EXPDec,
        0x8000 => SPU_VOICE_EXPIncN,
        0x4000 => SPU_VOICE_LINEARDecN,
        _ => SPU_VOICE_LINEARIncN,
    };
    (*arg).r_mode = if (v23 & 0x20) == 0 {
        SPU_VOICE_LINEARDecN
    } else {
        SPU_VOICE_EXPDec
    };
    (*arg).ar = ((v22 >> 8) & 0x3F) as u16;
    (*arg).dr = (((v22 & 0xF0) as u8) >> 4) as u16;
    (*arg).sr = ((v23 >> 6) & 0x7F) as u16;
    (*arg).rr = (v23 & 0x1F) as u16;
    (*arg).sl = (v22 & 0xF) as u16;
    (*arg).adsr1 = v22 as u16;
    (*arg).adsr2 = v23 as u16;
}

/// `SpuNGetVoiceAttr` (`sn_gva.c`).
pub unsafe fn SpuNGetVoiceAttr(v_num: i32, arg: *mut crate::state::SpuVoiceAttr) {
    let core = st()._spu_core;
    let v4 = 8 * v_num;
    let base = 512 * core + v4;
    let mut v6 = r_rxx(base);
    let mut v7 = r_rxx(base + 1);

    let v3 = decode_vol_mode(&mut v6) as i16;
    let v10 = decode_vol_mode(&mut v7) as i16;
    (*arg).volume.left = vol_to_s16(v6);
    (*arg).volume.right = vol_to_s16(v7);
    (*arg).volmode.left = v3;
    (*arg).volmode.right = v10;
    (*arg).volumex.left = r_rxx(base + 6) as i16;
    (*arg).volumex.right = r_rxx(base + 7) as i16;
    (*arg).pitch = r_rxx(base + 2);
    let cn = *st()._spu_voice_centerNote[core as usize]
        .as_ptr()
        .add(v_num as usize);
    let v15 = crate::note::_spu_pitch2note(
        (((cn as i32) >> 8) & 0xFF) as i16,
        cn as u8 as i16,
        (*arg).pitch,
    );
    if v15 < 0 {
        (*arg).note = 0;
    } else {
        (*arg).note = v15 as u16;
    }
    (*arg).sample_note = cn as u16;
    (*arg).envx = r_rxx(base + 5) as i16;
    (*arg).addr = crate::spu::_spu_MGFgetRXX2(224) as u32;
    (*arg).loop_addr = crate::spu::_spu_MGFgetRXX2(226) as u32;
    let v20 = r_rxx(base + 3) as u32;
    let v21 = r_rxx(base + 4) as u32;
    (*arg).a_mode = if (v20 & 0x8000) == 0 {
        SPU_VOICE_LINEARIncN
    } else {
        SPU_VOICE_EXPIncN
    };
    (*arg).s_mode = match v21 & 0xE000 {
        0xC000 => SPU_VOICE_EXPDec,
        0x8000 => SPU_VOICE_EXPIncN,
        0x4000 => SPU_VOICE_LINEARDecN,
        _ => SPU_VOICE_LINEARIncN,
    };
    (*arg).r_mode = if (v21 & 0x20) == 0 {
        SPU_VOICE_LINEARDecN
    } else {
        SPU_VOICE_EXPDec
    };
    (*arg).ar = ((v20 >> 8) & 0x3F) as u16;
    (*arg).dr = (((v20 & 0xF0) as u8) >> 4) as u16;
    (*arg).sr = ((v21 >> 6) & 0x7F) as u16;
    (*arg).rr = (v21 & 0x1F) as u16;
    (*arg).sl = (v20 & 0xF) as u16;
    (*arg).adsr1 = v20 as u16;
    (*arg).adsr2 = v21 as u16;
}
