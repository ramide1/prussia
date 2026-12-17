//! Sequencer initialisation: `_SsInit` (`ssinit.c`), `SsInit`/
//! `SsPitchCorrect` (`ssinit_c.c`) and `SsInitHot` (`ssinit_h.c`).

use prussia_iop_libspu2::misc::SpuInitHot;
use prussia_iop_libspu2::regs::w16;
use prussia_iop_libspu2::s_i::SpuInit;

use crate::state::st;
use crate::vm::_SsVmInit;

/// Initial serial/volume table written to `0xBF900760`
/// (`volume_dat_2` in `ssinit.c`).
static VOLUME_DAT_2: [i16; 16] = [
    16383, 16383, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// `_SsInit` (`ssinit.c`).
pub unsafe fn _SsInit() {
    let mut i = 0;
    while i < 16 {
        w16(0xBF90_0760 + 2 * i as u32, VOLUME_DAT_2[i] as u16);
        i += 1;
    }
    _SsVmInit(24);
    let mut j = 0;
    while j < 32 {
        let mut i = 0;
        while i < 16 {
            st()._SsMarkCallback[j].m_entries[i] = None;
            i += 1;
        }
        j += 1;
    }
    st().VBLANK_MINUS = 60;
    st()._snd_openflag = 0;
    st()._snd_ev_flag = 0;
}

/// `SsInit` (`ssinit_c.c`).
pub unsafe fn SsInit() {
    SpuInit();
    _SsInit();
}

/// `SsPitchCorrect` (`ssinit_c.c`).
pub fn SsPitchCorrect(pitch_correct: i16) {
    st().gPitchCorrect = pitch_correct;
}

/// `SsInitHot` (`ssinit_h.c`).
pub unsafe fn SsInitHot() {
    SpuInitHot();
    _SsInit();
}
