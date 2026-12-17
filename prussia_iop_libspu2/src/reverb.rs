//! Reverb control (`s_rmp2.c`, `s_sra.c`, `s_crwa.c`, `s_rrwa.c`).

use prussia_iop_kernel::imports::Kprintf;

use crate::regs::w_rxx;
use crate::s_i::SpuGetReverbEndAddr;
use crate::spu::{_spu_MGFsetRXX2, _spu_t};
use crate::state::{st, Libspu2ReverbParamEntry};

/// `SPU_REV_MODE_ECHO`.
pub const SPU_REV_MODE_ECHO: i32 = 7;
/// `SPU_REV_MODE_DELAY`.
pub const SPU_REV_MODE_DELAY: i32 = 8;
/// `SPU_REV_MODE_MAX`.
pub const SPU_REV_MODE_MAX: i32 = 10;

/// `_spu_rev_param` (`s_rmp2.c`).
pub static _spu_rev_param: [Libspu2ReverbParamEntry; 10] = [
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x0,
        dAPF2: 0x0,
        vIIR: 0x0,
        vCOMB1: 0x0,
        vCOMB2: 0x0,
        vCOMB3: 0x0,
        vCOMB4: 0x0,
        vWALL: 0x0,
        vAPF1: 0x0,
        vAPF2: 0x0,
        mLSAME: 0x1,
        mRSAME: 0x1,
        mLCOMB1: 0x0,
        mRCOMB1: 0x0,
        mLCOMB2: 0x0,
        mRCOMB2: 0x0,
        dLSAME: 0x0,
        dRSAME: 0x0,
        mLDIFF: 0x1,
        mRDIFF: 0x1,
        mLCOMB3: 0x0,
        mRCOMB3: 0x0,
        mLCOMB4: 0x0,
        mRCOMB4: 0x0,
        dLDIFF: 0x0,
        dRDIFF: 0x0,
        mLAPF1: 0x0,
        mRAPF1: 0x0,
        mLAPF2: 0x0,
        mRAPF2: 0x0,
        vLIN: 0x0,
        vRIN: 0x0,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x7d,
        dAPF2: 0x5b,
        vIIR: 0x6d80,
        vCOMB1: 0x54b8,
        vCOMB2: 0xbed0,
        vCOMB3: 0x0,
        vCOMB4: 0x0,
        vWALL: 0xba80,
        vAPF1: 0x5800,
        vAPF2: 0x5300,
        mLSAME: 0x4d6,
        mRSAME: 0x333,
        mLCOMB1: 0x3f0,
        mRCOMB1: 0x227,
        mLCOMB2: 0x374,
        mRCOMB2: 0x1ef,
        dLSAME: 0x336,
        dRSAME: 0x1b7,
        mLDIFF: 0x335,
        mRDIFF: 0x1b6,
        mLCOMB3: 0x334,
        mRCOMB3: 0x1b5,
        mLCOMB4: 0x334,
        mRCOMB4: 0x1b5,
        dLDIFF: 0x334,
        dRDIFF: 0x1b5,
        mLAPF1: 0x1b4,
        mRAPF1: 0x136,
        mLAPF2: 0xb8,
        mRAPF2: 0x5c,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x33,
        dAPF2: 0x25,
        vIIR: 0x70f0,
        vCOMB1: 0x4fa8,
        vCOMB2: 0xbce0,
        vCOMB3: 0x4410,
        vCOMB4: 0xc0f0,
        vWALL: 0x9c00,
        vAPF1: 0x5280,
        vAPF2: 0x4ec0,
        mLSAME: 0x3e4,
        mRSAME: 0x31b,
        mLCOMB1: 0x3a4,
        mRCOMB1: 0x2af,
        mLCOMB2: 0x372,
        mRCOMB2: 0x266,
        dLSAME: 0x31c,
        dRSAME: 0x25d,
        mLDIFF: 0x25c,
        mRDIFF: 0x18e,
        mLCOMB3: 0x22f,
        mRCOMB3: 0x135,
        mLCOMB4: 0x1d2,
        mRCOMB4: 0xb7,
        dLDIFF: 0x18f,
        dRDIFF: 0xb5,
        mLAPF1: 0xb4,
        mRAPF1: 0x80,
        mLAPF2: 0x4c,
        mRAPF2: 0x26,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0xb1,
        dAPF2: 0x7f,
        vIIR: 0x70f0,
        vCOMB1: 0x4fa8,
        vCOMB2: 0xbce0,
        vCOMB3: 0x4510,
        vCOMB4: 0xbef0,
        vWALL: 0xb4c0,
        vAPF1: 0x5280,
        vAPF2: 0x4ec0,
        mLSAME: 0x904,
        mRSAME: 0x76b,
        mLCOMB1: 0x824,
        mRCOMB1: 0x65f,
        mLCOMB2: 0x7a2,
        mRCOMB2: 0x616,
        dLSAME: 0x76c,
        dRSAME: 0x5ed,
        mLDIFF: 0x5ec,
        mRDIFF: 0x42e,
        mLCOMB3: 0x50f,
        mRCOMB3: 0x305,
        mLCOMB4: 0x462,
        mRCOMB4: 0x2b7,
        dLDIFF: 0x42f,
        dRDIFF: 0x265,
        mLAPF1: 0x264,
        mRAPF1: 0x1b2,
        mLAPF2: 0x100,
        mRAPF2: 0x80,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0xe3,
        dAPF2: 0xa9,
        vIIR: 0x6f60,
        vCOMB1: 0x4fa8,
        vCOMB2: 0xbce0,
        vCOMB3: 0x4510,
        vCOMB4: 0xbef0,
        vWALL: 0xa680,
        vAPF1: 0x5680,
        vAPF2: 0x52c0,
        mLSAME: 0xdfb,
        mRSAME: 0xb58,
        mLCOMB1: 0xd09,
        mRCOMB1: 0xa3c,
        mLCOMB2: 0xbd9,
        mRCOMB2: 0x973,
        dLSAME: 0xb59,
        dRSAME: 0x8da,
        mLDIFF: 0x8d9,
        mRDIFF: 0x5e9,
        mLCOMB3: 0x7ec,
        mRCOMB3: 0x4b0,
        mLCOMB4: 0x6ef,
        mRCOMB4: 0x3d2,
        dLDIFF: 0x5ea,
        dRDIFF: 0x31d,
        mLAPF1: 0x31c,
        mRAPF1: 0x238,
        mLAPF2: 0x154,
        mRAPF2: 0xaa,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x1a5,
        dAPF2: 0x139,
        vIIR: 0x6000,
        vCOMB1: 0x5000,
        vCOMB2: 0x4c00,
        vCOMB3: 0xb800,
        vCOMB4: 0xbc00,
        vWALL: 0xc000,
        vAPF1: 0x6000,
        vAPF2: 0x5c00,
        mLSAME: 0x15ba,
        mRSAME: 0x11bb,
        mLCOMB1: 0x14c2,
        mRCOMB1: 0x10bd,
        mLCOMB2: 0x11bc,
        mRCOMB2: 0xdc1,
        dLSAME: 0x11c0,
        dRSAME: 0xdc3,
        mLDIFF: 0xdc0,
        mRDIFF: 0x9c1,
        mLCOMB3: 0xbc4,
        mRCOMB3: 0x7c1,
        mLCOMB4: 0xa00,
        mRCOMB4: 0x6cd,
        dLDIFF: 0x9c2,
        dRDIFF: 0x5c1,
        mLAPF1: 0x5c0,
        mRAPF1: 0x41a,
        mLAPF2: 0x274,
        mRAPF2: 0x13a,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x33d,
        dAPF2: 0x231,
        vIIR: 0x7e00,
        vCOMB1: 0x5000,
        vCOMB2: 0xb400,
        vCOMB3: 0xb000,
        vCOMB4: 0x4c00,
        vWALL: 0xb000,
        vAPF1: 0x6000,
        vAPF2: 0x5400,
        mLSAME: 0x1ed6,
        mRSAME: 0x1a31,
        mLCOMB1: 0x1d14,
        mRCOMB1: 0x183b,
        mLCOMB2: 0x1bc2,
        mRCOMB2: 0x16b2,
        dLSAME: 0x1a32,
        dRSAME: 0x15ef,
        mLDIFF: 0x15ee,
        mRDIFF: 0x1055,
        mLCOMB3: 0x1334,
        mRCOMB3: 0xf2d,
        mLCOMB4: 0x11f6,
        mRCOMB4: 0xc5d,
        dLDIFF: 0x1056,
        dRDIFF: 0xae1,
        mLAPF1: 0xae0,
        mRAPF1: 0x7a2,
        mLAPF2: 0x464,
        mRAPF2: 0x232,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x3,
        dAPF2: 0x3,
        vIIR: 0x7fff,
        vCOMB1: 0x7fff,
        vCOMB2: 0x0,
        vCOMB3: 0x0,
        vCOMB4: 0x0,
        vWALL: 0x8100,
        vAPF1: 0x0,
        vAPF2: 0x0,
        mLSAME: 0x1ffd,
        mRSAME: 0xffd,
        mLCOMB1: 0x1009,
        mRCOMB1: 0x9,
        mLCOMB2: 0x0,
        mRCOMB2: 0x0,
        dLSAME: 0x1009,
        dRSAME: 0x9,
        mLDIFF: 0x1fff,
        mRDIFF: 0x1fff,
        mLCOMB3: 0x1ffe,
        mRCOMB3: 0x1ffe,
        mLCOMB4: 0x1ffe,
        mRCOMB4: 0x1ffe,
        dLDIFF: 0x1ffe,
        dRDIFF: 0x1ffe,
        mLAPF1: 0x1008,
        mRAPF1: 0x1004,
        mLAPF2: 0x8,
        mRAPF2: 0x4,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x3,
        dAPF2: 0x3,
        vIIR: 0x7fff,
        vCOMB1: 0x7fff,
        vCOMB2: 0x0,
        vCOMB3: 0x0,
        vCOMB4: 0x0,
        vWALL: 0x0,
        vAPF1: 0x0,
        vAPF2: 0x0,
        mLSAME: 0x1ffd,
        mRSAME: 0xffd,
        mLCOMB1: 0x1009,
        mRCOMB1: 0x9,
        mLCOMB2: 0x0,
        mRCOMB2: 0x0,
        dLSAME: 0x1009,
        dRSAME: 0x9,
        mLDIFF: 0x1fff,
        mRDIFF: 0x1fff,
        mLCOMB3: 0x1ffe,
        mRCOMB3: 0x1ffe,
        mLCOMB4: 0x1ffe,
        mRCOMB4: 0x1ffe,
        dLDIFF: 0x1ffe,
        dRDIFF: 0x1ffe,
        mLAPF1: 0x1008,
        mRAPF1: 0x1004,
        mLAPF2: 0x8,
        mRAPF2: 0x4,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
    Libspu2ReverbParamEntry {
        flags: 0x0,
        dAPF1: 0x17,
        dAPF2: 0x13,
        vIIR: 0x70f0,
        vCOMB1: 0x4fa8,
        vCOMB2: 0xbce0,
        vCOMB3: 0x4510,
        vCOMB4: 0xbef0,
        vWALL: 0x8500,
        vAPF1: 0x5f80,
        vAPF2: 0x54c0,
        mLSAME: 0x371,
        mRSAME: 0x2af,
        mLCOMB1: 0x2e5,
        mRCOMB1: 0x1df,
        mLCOMB2: 0x2b0,
        mRCOMB2: 0x1d7,
        dLSAME: 0x358,
        dRSAME: 0x26a,
        mLDIFF: 0x1d6,
        mRDIFF: 0x11e,
        mLCOMB3: 0x12d,
        mRCOMB3: 0xb1,
        mLCOMB4: 0x11f,
        mRCOMB4: 0x59,
        dLDIFF: 0x1a0,
        dRDIFF: 0xe3,
        mLAPF1: 0x58,
        mRAPF1: 0x40,
        mLAPF2: 0x28,
        mRAPF2: 0x14,
        vLIN: 0x8000,
        vRIN: 0x8000,
    },
];

/// `_spu_setReverbAttr` (`s_sra.c`).
///
/// The 32 flag bits map one-to-one onto the 32 `u16` fields after
/// `flags`, in declaration order:
/// - bits 0-1: `dAPF1`/`dAPF2` to `_spu_MGFsetRXX2(370 + 2i)`
/// - bits 2-9: `vIIR`..`vAPF2` to `_spu_RXX[20*core + 954 + i]`
/// - bits 10-29: `mLSAME`..`mRAPF2` to `_spu_MGFsetRXX2(374 + 2(i-10))`
/// - bit 30/31: `vLIN`/`vRIN` to `_spu_RXX[20*core + 962/963]`
pub unsafe fn _spu_setReverbAttr(p_rev_param_entry: *const Libspu2ReverbParamEntry) {
    let mut flags = (*p_rev_param_entry).flags;

    if flags == 0 {
        flags = 0xFFFF_FFFF;
    }
    let fields = core::ptr::addr_of!((*p_rev_param_entry).dAPF1);
    let mut i: i32 = 0;
    while i < 32 {
        if (flags & (1 << i)) != 0 {
            let v = *fields.add(i as usize);
            match i {
                0..=1 => _spu_MGFsetRXX2(370 + 2 * i, v as i32),
                2..=9 => w_rxx(20 * st()._spu_core + 954 + (i - 2), v),
                10..=29 => _spu_MGFsetRXX2(374 + 2 * (i - 10), v as i32),
                30 => w_rxx(20 * st()._spu_core + 962, v),
                31 => w_rxx(20 * st()._spu_core + 963, v),
                _ => {}
            }
        }
        i += 1;
    }
}

/// `SpuClearReverbWorkArea` (`s_crwa.c`).
pub unsafe fn SpuClearReverbWorkArea(mode: i32) -> i32 {
    if mode as u32 >= SPU_REV_MODE_MAX as u32 {
        return -1;
    }
    let mut m: u32;
    let mut n: u32;
    if mode != 0 {
        m = (8 * st()._spu_rev_workareasize[mode as usize]) as u32;
        n = (SpuGetReverbEndAddr().wrapping_sub(m)) >> 1;
    } else {
        m = 32;
        n = 2097120;
    }
    let _ = Kprintf(
        b"### addr = %u  size = %u\n\0".as_ptr(),
        n,
        m,
    );
    let t = st()._spu_transMode;
    let mut ck_1 = 0;
    if st()._spu_transMode == 1 {
        st()._spu_transMode = 0;
        ck_1 = 1;
    }
    let mut ck_2 = 1;
    let mut bk = None;
    if st()._spu_transferCallback.is_some() {
        bk = st()._spu_transferCallback;
        st()._spu_transferCallback = None;
    }
    while ck_2 != 0 {
        let mut m_tmp: u32 = 1024;
        if m < 0x401 {
            m_tmp = m;
            ck_2 = 0;
        }
        st().gDMADeliverEvent = 0;
        _spu_t(2, n, 0);
        _spu_t(1, 0, 0);
        _spu_t(3, st()._spu_zerobuf.as_ptr() as u32, m_tmp);
        while st().gDMADeliverEvent == 0 {}
        st().gDMADeliverEvent = 0;
        m = m.wrapping_sub(1024);
        n = n.wrapping_add(512);
    }
    if ck_1 != 0 {
        st()._spu_transMode = t;
    }
    if bk.is_some() {
        st()._spu_transferCallback = bk;
    }
    0
}

/// `SpuReserveReverbWorkArea` (`s_rrwa.c`).
pub fn SpuReserveReverbWorkArea(on_off: i32) -> i32 {
    match on_off {
        1 => st()._spu_rev_reserve_wa = 1,
        _ => st()._spu_rev_reserve_wa = 0,
    }
    st()._spu_rev_reserve_wa as i32
}

/// `SpuSetReverbModeDelayTime` (`s_srmdt.c`).
pub unsafe fn SpuSetReverbModeDelayTime(delay: i32) {
    match st()._spu_rev_attr.mode {
        SPU_REV_MODE_DELAY | SPU_REV_MODE_ECHO => {
            let mut v3: Libspu2ReverbParamEntry = core::mem::zeroed();
            core::ptr::copy_nonoverlapping(
                &_spu_rev_param[st()._spu_rev_attr.mode as usize],
                &mut v3,
                1,
            );
            v3.flags = 0xc011c00;
            st()._spu_rev_attr.delay = delay;
            v3.mLSAME = ((((delay as u16) as i32).wrapping_shl(13)) as i16 / 127)
                .wrapping_sub(v3.dAPF1 as i16) as u16;
            let v2 = delay.wrapping_shl(12) / 127;
            v3.mRSAME = (v2.wrapping_sub(v3.dAPF2 as i32)) as u16;
            v3.dLSAME = (v3.dRSAME as i32).wrapping_add(v2) as u16;
            v3.mLCOMB1 = (v3.mRCOMB1 as i32).wrapping_add(v2) as u16;
            v3.mRAPF1 = (v3.mRAPF2 as i32).wrapping_add(v2) as u16;
            v3.mLAPF1 = (v3.mLAPF2 as i32).wrapping_add(v2) as u16;
            _spu_setReverbAttr(&v3);
        }
        _ => {}
    }
}

/// `SpuSetReverbModeFeedback` (`s_srmfb.c`).
pub unsafe fn SpuSetReverbModeFeedback(feedback: i32) {
    match st()._spu_rev_attr.mode {
        SPU_REV_MODE_DELAY | SPU_REV_MODE_ECHO => {
            let mut v2: Libspu2ReverbParamEntry = core::mem::zeroed();
            core::ptr::copy_nonoverlapping(
                &_spu_rev_param[st()._spu_rev_attr.mode as usize],
                &mut v2,
                1,
            );
            v2.flags = 128;
            st()._spu_rev_attr.feedback = feedback;
            v2.vWALL = (33024i32.wrapping_mul(feedback) / 127) as u16;
            _spu_setReverbAttr(&v2);
        }
        _ => {}
    }
}

/// `SPU_CHECK`.
pub const SPU_CHECK: i32 = -1;
/// `SPU_DIAG`.
pub const SPU_DIAG: i32 = -2;

/// `SpuIsReverbWorkAreaReserved` (`s_irwar.c`).
pub unsafe fn SpuIsReverbWorkAreaReserved(on_off: i32) -> i32 {
    match on_off {
        SPU_CHECK => st()._spu_rev_reserve_wa as i32,
        _ => {
            if crate::memory::_SpuIsInAllocateArea_(st()._spu_rev_offsetaddr) == 0 {
                crate::consts::SPU_ON
            } else {
                crate::consts::SPU_OFF
            }
        }
    }
}
