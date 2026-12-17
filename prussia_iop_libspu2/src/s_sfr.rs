//! `SpuStopFreeRun` (`s_sfr.c`): stop the SPU2 free-running transfer
//! and reset the voice/register block.

use crate::regs::{and16, r16, w16};

/// `SpuStopFreeRun`.
pub unsafe fn spu_stop_free_run() {
    w16(0xBF90_01A8, 0);
    w16(0xBF90_01AA, 10240);
    // Fixed out-of-bounds dummy array access upstream: constant setting.
    let mut v15 = 0;
    while v15 < 16 {
        w16(0xBF90_01AC, 1799);
        v15 += 1;
    }
    w16(0xBF90_019A, (r16(0xBF90_019A) & !0x30) | 0x10);
    while (r16(0xBF90_0344) & 0x400) != 0 {}
    and16(0xBF90_019A, !0x30);

    let mut i = 0;
    while i < 24 {
        let voice = 0xBF90_0400u32.wrapping_add(i * 16);
        let voice_alt = 0xBF90_0000u32.wrapping_add(i * 16);
        let rev = 0xBF90_05C0u32.wrapping_add(i * 12);
        let rev_alt = 0xBF90_01C0u32.wrapping_add(i * 12);

        w16(voice, 0);
        w16(voice_alt, 0);
        w16(voice + 2, 0);
        w16(voice_alt + 2, 0);
        w16(voice + 4, 0x3FFF);
        w16(voice_alt + 4, 0x3FFF);
        w16(voice + 6, 0);
        w16(voice_alt + 6, 0);
        w16(voice + 8, 0);
        w16(voice_alt + 8, 0);
        w16(rev, 0);
        w16(rev_alt, 0);
        w16(rev + 2, 10240);
        w16(rev_alt + 2, 10240);

        i += 1;
    }

    w16(0xBF90_05A0, 0xFFFF);
    w16(0xBF90_01A0, 0xFFFF);
    w16(0xBF90_05A2, 255);
    w16(0xBF90_01A2, 255);
    let mut j = 0;
    while j < 3124 {
        core::hint::black_box(j);
        j += 1;
    }
    w16(0xBF90_05A4, 0xFFFF);
    w16(0xBF90_01A4, 0xFFFF);
    w16(0xBF90_05A6, 255);
    w16(0xBF90_01A6, 255);
    let mut k = 0;
    while k < 3124 {
        core::hint::black_box(k);
        k += 1;
    }
    w16(0xBF90_0342, 0);
    w16(0xBF90_0340, 0);
}
