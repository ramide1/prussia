//! `SpuSetCommonAttr` (`s_sca.c`).

use crate::consts::*;
use crate::regs::{r_rxx, w_rxx};
use crate::state::{st, SpuCommonAttr};

/// `SPU_COMMON_MVOLL`.
pub const SPU_COMMON_MVOLL: u32 = 1 << 0;
/// `SPU_COMMON_MVOLR`.
pub const SPU_COMMON_MVOLR: u32 = 1 << 1;
/// `SPU_COMMON_MVOLMODEL`.
pub const SPU_COMMON_MVOLMODEL: u32 = 1 << 2;
/// `SPU_COMMON_MVOLMODER`.
pub const SPU_COMMON_MVOLMODER: u32 = 1 << 3;
/// `SPU_COMMON_RVOLL`.
pub const SPU_COMMON_RVOLL: u32 = 1 << 4;
/// `SPU_COMMON_RVOLR`.
pub const SPU_COMMON_RVOLR: u32 = 1 << 5;
/// `SPU_COMMON_CDVOLL`.
pub const SPU_COMMON_CDVOLL: u32 = 1 << 6;
/// `SPU_COMMON_CDVOLR`.
pub const SPU_COMMON_CDVOLR: u32 = 1 << 7;
/// `SPU_COMMON_CDREV`.
pub const SPU_COMMON_CDREV: u32 = 1 << 8;
/// `SPU_COMMON_CDMIX`.
pub const SPU_COMMON_CDMIX: u32 = 1 << 9;
/// `SPU_COMMON_EXTVOLL`.
pub const SPU_COMMON_EXTVOLL: u32 = 1 << 10;
/// `SPU_COMMON_EXTVOLR`.
pub const SPU_COMMON_EXTVOLR: u32 = 1 << 11;
/// `SPU_COMMON_EXTREV`.
pub const SPU_COMMON_EXTREV: u32 = 1 << 12;
/// `SPU_COMMON_EXTMIX`.
pub const SPU_COMMON_EXTMIX: u32 = 1 << 13;

/// `SpuSetCommonAttr` (`s_sca.c`).
pub unsafe fn SpuSetCommonAttr(attr: *mut SpuCommonAttr) {
    let mut left_1: i16 = 0;
    let mut mask = (*attr).mask;
    let mut right_1: i16 = 0;
    let mut mov_left_part1: i32 = 0;
    let mut mov_right_part1: i32 = 0;

    if mask == 0 {
        mask = 0xFFFF_FFFF;
    }
    if (mask & SPU_COMMON_MVOLL) != 0 {
        if (mask & SPU_COMMON_MVOLMODEL) != 0 {
            match (*attr).mvolmode.left as i32 {
                SPU_VOICE_LINEARIncN => mov_left_part1 = 0x8000,
                SPU_VOICE_LINEARIncR => mov_left_part1 = 0x9000,
                SPU_VOICE_LINEARDecN => mov_left_part1 = 0xA000,
                SPU_VOICE_LINEARDecR => mov_left_part1 = 0xB000,
                SPU_VOICE_EXPIncN => mov_left_part1 = 0xC000,
                SPU_VOICE_EXPIncR => mov_left_part1 = 0xD000,
                SPU_VOICE_EXPDec => mov_left_part1 = 0xE000,
                _ => left_1 = (*attr).mvol.left,
            }
        }
        if mov_left_part1 != 0 {
            let left_2 = (*attr).mvol.left as i32;
            left_1 = 127;
            if left_2 < 128 {
                left_1 = 0;
                if left_2 >= 0 {
                    left_1 = (*attr).mvol.left;
                }
            }
        }
        w_rxx(
            20 * st()._spu_core + 944,
            ((left_1 as i32 & !0x8000) | mov_left_part1) as u16,
        );
    }
    if (mask & SPU_COMMON_MVOLR) != 0 {
        if (mask & SPU_COMMON_MVOLMODER) != 0 {
            match (*attr).mvolmode.right as i32 {
                SPU_VOICE_LINEARIncN => mov_right_part1 = 0x8000,
                SPU_VOICE_LINEARIncR => mov_right_part1 = 0x9000,
                SPU_VOICE_LINEARDecN => mov_right_part1 = 0xA000,
                SPU_VOICE_LINEARDecR => mov_right_part1 = 0xB000,
                SPU_VOICE_EXPIncN => mov_right_part1 = 0xC000,
                SPU_VOICE_EXPIncR => mov_right_part1 = 0xD000,
                SPU_VOICE_EXPDec => mov_right_part1 = 0xE000,
                _ => right_1 = (*attr).mvol.right,
            }
        }
        let mut right_masked: i16 = right_1 & !0x8000u16 as i16;
        if mov_right_part1 != 0 {
            let right_2 = (*attr).mvol.right as i32;
            let right_3: i16 = if right_2 < 128 {
                if right_2 >= 0 {
                    (*attr).mvol.right
                } else {
                    0
                }
            } else {
                127
            };
            right_masked = right_3 & !0x8000u16 as i16;
        }
        w_rxx(
            20 * st()._spu_core + 945,
            (right_masked as i32 | mov_right_part1) as u16,
        );
    }
    if (mask & SPU_COMMON_CDVOLL) != 0 {
        w_rxx(20 * st()._spu_core + 968, (*attr).cd.volume.left as u16);
    }
    if (mask & SPU_COMMON_CDVOLR) != 0 {
        w_rxx(20 * st()._spu_core + 969, (*attr).cd.volume.right as u16);
    }
    if (mask & SPU_COMMON_EXTVOLL) != 0 {
        w_rxx(20 * st()._spu_core + 970, (*attr).ext.volume.left as u16);
    }
    if (mask & SPU_COMMON_EXTVOLR) != 0 {
        w_rxx(20 * st()._spu_core + 971, (*attr).ext.volume.right as u16);
    }
    if (mask & SPU_COMMON_CDREV) != 0 {
        let base = 512 * st()._spu_core;
        let attrtmp1 = if (*attr).cd.reverb == SPU_ON {
            r_rxx(base + 205) | 4
        } else {
            r_rxx(base + 205) & !4
        };
        w_rxx(base + 205, attrtmp1);
    }
    if (mask & SPU_COMMON_CDMIX) != 0 {
        let base = 512 * st()._spu_core;
        let attrtmp2 = if (*attr).cd.mix == SPU_ON {
            r_rxx(base + 205) | 1
        } else {
            r_rxx(base + 205) & !1
        };
        w_rxx(base + 205, attrtmp2);
    }
    if (mask & SPU_COMMON_EXTREV) != 0 {
        let base = 512 * st()._spu_core;
        let attrtmp3 = if (*attr).ext.reverb == SPU_ON {
            r_rxx(base + 205) | 8
        } else {
            r_rxx(base + 205) & !8
        };
        w_rxx(base + 205, attrtmp3);
    }
    if (mask & SPU_COMMON_EXTMIX) != 0 {
        let base = 512 * st()._spu_core;
        if (*attr).ext.mix == SPU_ON {
            w_rxx(base + 205, r_rxx(base + 205) | 2);
        } else {
            w_rxx(base + 205, r_rxx(base + 205) & !2);
        }
    }
}

/// `SpuSetCommonMasterVolumeAttr` (`s_scmva.c`).
pub unsafe fn SpuSetCommonMasterVolumeAttr(
    mvol_left: i16,
    mvol_right: i16,
    mvolmode_left: i16,
    mvolmode_right: i16,
) {
    let mut v4 = mvol_left;
    let mut v5 = mvol_right;
    let v6 = match mvolmode_left as i32 {
        SPU_VOICE_LINEARIncN => 0x8000,
        SPU_VOICE_LINEARIncR => 0x9000,
        SPU_VOICE_LINEARDecN => 0xA000,
        SPU_VOICE_LINEARDecR => 0xB000,
        SPU_VOICE_EXPIncN => 0xC000,
        SPU_VOICE_EXPIncR => 0xD000,
        SPU_VOICE_EXPDec => 0xE000,
        _ => 0,
    };
    if v6 != 0 {
        v4 = 127;
        if (mvol_left as i32) < 128 {
            v4 = mvol_left;
            if mvol_left < 0 {
                v4 = 0;
            }
        }
    }
    w_rxx(
        20 * st()._spu_core + 944,
        ((v4 as i32 & !0x8000) | v6) as u16,
    );
    let v7 = match mvolmode_right as i32 {
        SPU_VOICE_LINEARIncN => 0x8000,
        SPU_VOICE_LINEARIncR => 0x9000,
        SPU_VOICE_LINEARDecN => 0xA000,
        SPU_VOICE_LINEARDecR => 0xB000,
        SPU_VOICE_EXPIncN => 0xC000,
        SPU_VOICE_EXPIncR => 0xD000,
        SPU_VOICE_EXPDec => 0xE000,
        _ => 0,
    };
    if v7 != 0 {
        v5 = 127;
        if (mvol_right as i32) < 128 {
            v5 = mvol_right;
            if mvol_right < 0 {
                v5 = 0;
            }
        }
    }
    w_rxx(
        20 * st()._spu_core + 945,
        ((v5 as i32 & !0x8000) | v7) as u16,
    );
}
