//! Note/pitch conversion (`vm_n2p.c`): `note2pitch`, `note2pitch2`,
//! `SsPitchFromNote`.

use crate::state::st;

/// `_svm_ntable` (`vm_n2p.c`).
static _svm_ntable: [u16; 12] = [
    0x8000, 0x879c, 0x8fac, 0x9837, 0xa145, 0xaadc, 0xb504, 0xbfc8, 0xcb2f, 0xd744, 0xe411, 0xf1a1,
];

/// `_svm_ftable` (`vm_n2p.c`).
static _svm_ftable: [u16; 128] = [
    0x8000, 0x800e, 0x801d, 0x802c, 0x803b, 0x804a, 0x8058, 0x8067, 0x8076, 0x8085, 0x8094, 0x80a3, 0x80b1,
    0x80c0, 0x80cf, 0x80de, 0x80ed, 0x80fc, 0x810b, 0x811a, 0x8129, 0x8138, 0x8146, 0x8155, 0x8164, 0x8173,
    0x8182, 0x8191, 0x81a0, 0x81af, 0x81be, 0x81cd, 0x81dc, 0x81eb, 0x81fa, 0x8209, 0x8218, 0x8227, 0x8236,
    0x8245, 0x8254, 0x8263, 0x8272, 0x8282, 0x8291, 0x82a0, 0x82af, 0x82be, 0x82cd, 0x82dc, 0x82eb, 0x82fa,
    0x830a, 0x8319, 0x8328, 0x8337, 0x8346, 0x8355, 0x8364, 0x8374, 0x8383, 0x8392, 0x83a1, 0x83b0, 0x83c0,
    0x83cf, 0x83de, 0x83ed, 0x83fd, 0x840c, 0x841b, 0x842a, 0x843a, 0x8449, 0x8458, 0x8468, 0x8477, 0x8486,
    0x8495, 0x84a5, 0x84b4, 0x84c3, 0x84d3, 0x84e2, 0x84f1, 0x8501, 0x8510, 0x8520, 0x852f, 0x853e, 0x854e,
    0x855d, 0x856d, 0x857c, 0x858b, 0x859b, 0x85aa, 0x85ba, 0x85c9, 0x85d9, 0x85e8, 0x85f8, 0x8607, 0x8617,
    0x8626, 0x8636, 0x8645, 0x8655, 0x8664, 0x8674, 0x8683, 0x8693, 0x86a2, 0x86b2, 0x86c1, 0x86d1, 0x86e0,
    0x86f0, 0x8700, 0x870f, 0x871f, 0x872e, 0x873e, 0x874e, 0x875d, 0x876d, 0x877d, 0x878c,
];

/// `note2pitch` (`vm_n2p.c`).
pub unsafe fn note2pitch() -> i16 {
    let mut m_shift = st()._svm_cur.m_shift;
    if (m_shift & 0x80) != 0 {
        m_shift = 127;
    }
    SsPitchFromNote(st()._svm_cur.m_note as i16, 0, st()._svm_cur.m_centre as u8, m_shift) as i16
}

/// `note2pitch2` (`vm_n2p.c`).
pub unsafe fn note2pitch2(note: i16, fine: i16) -> i16 {
    let idx = st()._svm_cur.m_tone as i32 + st()._svm_cur.m_fake_program as i32 * 16;
    let pVag = st()._svm_tn.offset(idx as isize);
    SsPitchFromNote(note, fine, (*pVag).center, (*pVag).shift) as i16
}

/// `SsPitchFromNote` (`vm_n2p.c`).
pub fn SsPitchFromNote(note: i16, fine: i16, center: u8, shift: u8) -> u16 {
    let shift_plus_fine: i16 = (shift as i32 + fine as i32) as i16;
    let shift_plus_fine_div_minus: i32 =
        note as i32 + shift_plus_fine as i32 / 128 - center as i32;
    let mut div_minus_tmp: u32 = shift_plus_fine_div_minus as u32;
    let shift_plus_fine_mod: i32 = shift_plus_fine as i32 % 128;
    let mut mod_tmp: i32 = shift_plus_fine_mod;
    if (shift_plus_fine_mod & 0x8000) != 0 {
        mod_tmp = shift_plus_fine_mod + 128;
        div_minus_tmp = (shift_plus_fine_div_minus - 1
            + (shift_plus_fine_mod + 128) as i16 as i32 / 128) as u32;
    }
    let a = ((0x2AAAAAABu64.wrapping_mul((div_minus_tmp as i16) as i64 as u64) >> 32) as i32)
        >> 1;
    let b = (div_minus_tmp << 16 >> 31) as i32;
    let mul_minus = a - b;
    // C keeps `v10` as an `s16` but computes `(s16)x / 12 - 2` in `int`
    // before the store; doing the arithmetic in `i32` avoids a wrapping
    // subtraction at the `i16` boundary.
    let mut v10: i32 = (div_minus_tmp as i16) as i32 / 12 - 2;
    let mut v11: i32 = div_minus_tmp as i16 as i32 - 12 * mul_minus;
    if (v11 & 0x8000) != 0 {
        v11 += 12;
        v10 = mul_minus - 3;
    }
    if v10 >= 0 {
        return 0x3FFF;
    }
    let prod = (_svm_ntable[v11 as usize] as i32).wrapping_mul(_svm_ftable[mod_tmp as usize] as i32)
        >> 16;
    let shift_amt = (-v10) as u32;
    prod.wrapping_add(1i32.wrapping_shl(shift_amt - 1)).wrapping_shr(shift_amt) as u16
}
