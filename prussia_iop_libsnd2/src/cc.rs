//! MIDI control-change handlers (`cc_*.c`): bank change, data entry,
//! main volume, panpot, expression, damper, external, NRPN/RPN and reset
//! all.

use crate::prog::_SsVmSetProgVol;
use crate::seq::_SsReadDeltaValue;
use crate::seq_vol::_SsVmSetVol;
use crate::state::{score, st};
use crate::types::{ProgAtr, VagAtr};
use crate::ut::{SsUtGetVagAtr, SsUtSetVagAtr};
use crate::vm_api::{
    SsUtGetProgAtr, SsUtReverbOff, SsUtSetReverbDepth, _SsVmDamperOff, _SsVmDamperOn,
};

/// `_SsContBankChange` (`cc_0.c`).
pub unsafe extern "C" fn _SsContBankChange(sep_no: i16, seq_no: i16, control_value: u8) {
    let _ = control_value;
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_vab_id = *(*score_struct).m_seq_ptr;
    (*score_struct).m_seq_ptr = (*score_struct).m_seq_ptr.add(1);
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContDataEntry` (`cc_6.c`).
pub unsafe extern "C" fn _SsContDataEntry(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let m_channel_idx = (*score_struct).m_channel_idx as usize;
    // Upstream leaves these uninitialised when the accessors fail; zero
    // them so the later unconditional use stays defined.
    let mut prog_attr: ProgAtr = core::mem::zeroed();
    let mut old_vag_attr: VagAtr = core::mem::zeroed();

    SsUtGetProgAtr(
        (*score_struct).m_vab_id as i8 as i16,
        (*score_struct).m_programs[m_channel_idx] as u8 as i16,
        &mut prog_attr,
    );
    if (*score_struct).m_unk1C == 1 {
        if (*score_struct).m_unk15 == 0 {
            (*score_struct).m_unk1D = control_value;
            (*score_struct).m_unk1C = 0;
            (*score_struct).m_unk15 = 1;
            (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
            return;
        }
    }
    if (*score_struct).m_unk1E == 2 {
        let mut tone_idx_cur: i32 = 0;
        while tone_idx_cur < prog_attr.tones as i32 {
            SsUtGetVagAtr(
                (*score_struct).m_vab_id as i8 as i16,
                (*score_struct).m_programs[m_channel_idx] as u8 as i16,
                tone_idx_cur as i16,
                &mut old_vag_attr,
            );
            if (*score_struct).m_unk18 as u8 == 0 {
                old_vag_attr.pbmax = control_value & 0x7F;
                old_vag_attr.pbmin = control_value & 0x7F;
            }
            SsUtSetVagAtr(
                (*score_struct).m_vab_id as i8 as i16,
                (*score_struct).m_programs[m_channel_idx] as u8 as i16,
                tone_idx_cur as i16,
                &old_vag_attr,
            );
            tone_idx_cur += 1;
        }
        if (*score_struct).m_unk19 != 0 {
            (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
            (*score_struct).m_unk1E = 0;
            return;
        }
    }
    if (*score_struct).m_unk1F != 2 {
        (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
        return;
    }
    let fn_idx = (*score_struct).m_fn_idx as u8 as usize;
    let tone = if (*score_struct).m_unk1B == 16 {
        0
    } else {
        (*score_struct).m_unk1B as i16
    };
    if let Some(f) = st().SsFCALL.ccentry[fn_idx] {
        f(
            (*score_struct).m_vab_id as i8 as i16,
            (*score_struct).m_programs[m_channel_idx] as u8 as i16,
            tone,
            old_vag_attr,
            (*score_struct).m_fn_idx as i16,
            control_value,
        );
    }
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
    (*score_struct).m_unk1F = 0;
}

/// `_SsContMainVol` (`cc_7.c`).
pub unsafe extern "C" fn _SsContMainVol(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let m_channel_idx = (*score_struct).m_channel_idx as usize;

    _SsVmSetVol(
        sep_no | (seq_no << 8),
        (*score_struct).m_vab_id as i8 as i16,
        (*score_struct).m_programs[m_channel_idx] as u8 as i16,
        control_value as i16,
        (*score_struct).m_panpot[m_channel_idx] as u8 as i16,
    );
    (*score_struct).m_vol[m_channel_idx] = control_value as i16;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContPanpot` (`cc_10.c`).
pub unsafe extern "C" fn _SsContPanpot(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let m_channel_idx = (*score_struct).m_channel_idx as usize;

    _SsVmSetVol(
        sep_no | (seq_no << 8),
        (*score_struct).m_vab_id as i8 as i16,
        (*score_struct).m_programs[m_channel_idx] as u8 as i16,
        (*score_struct).m_vol[m_channel_idx],
        control_value as i16,
    );
    (*score_struct).m_panpot[m_channel_idx] = control_value as i8;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContExpression` (`cc_11.c`).
pub unsafe extern "C" fn _SsContExpression(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let m_channel_idx = (*score_struct).m_channel_idx as usize;

    _SsVmSetProgVol(
        (*score_struct).m_vab_id as i8 as i16,
        (*score_struct).m_programs[m_channel_idx] as u8 as i16,
        control_value,
    );
    _SsVmSetVol(
        sep_no | (seq_no << 8),
        (*score_struct).m_vab_id as i8 as i16,
        (*score_struct).m_programs[m_channel_idx] as u8 as i16,
        (*score_struct).m_vol[m_channel_idx],
        (*score_struct).m_panpot[m_channel_idx] as u8 as i16,
    );
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContDamper` (`cc_64.c`).
pub unsafe extern "C" fn _SsContDamper(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);

    if control_value >= 0x40 {
        _SsVmDamperOn();
    } else {
        _SsVmDamperOff();
    }
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContExternal` (`cc_91.c`).
pub unsafe extern "C" fn _SsContExternal(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);

    SsUtSetReverbDepth(control_value as i16, control_value as i16);
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContNrpn1` (`cc_98.c`).
pub unsafe extern "C" fn _SsContNrpn1(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);
    let mut m_unk1B = (*score_struct).m_unk1B;

    if m_unk1B == 40 {
        // Raw-pointer access keeps the bounds-check panic path out.
        let m = st()._SsMarkCallback.as_mut_ptr().add(sep_no as u16 as usize);
        let p_func = *(*m).m_entries.as_ptr().add(seq_no as u16 as usize);

        if let Some(f) = p_func {
            f(sep_no, seq_no, control_value as i16);
        }
        m_unk1B = (*score_struct).m_unk1B;
    }
    if !(m_unk1B == 30 || m_unk1B == 20) && (m_unk1B != 40) {
        (*score_struct).m_fn_idx = control_value as i8;
        (*score_struct).m_unk1C = 0;
        (*score_struct).m_unk1F += 1;
    }
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContNrpn2` (`cc_99.c`).
pub unsafe extern "C" fn _SsContNrpn2(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);

    if control_value == 20 {
        (*score_struct).m_unk1B = control_value;
        (*score_struct).m_unk1C = 1;
        (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
        (*score_struct).m_unk08 = (*score_struct).m_seq_ptr;
        return;
    }
    if control_value != 30 {
        (*score_struct).m_unk1B = control_value;
        (*score_struct).m_unk1F += 1;
        (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
        return;
    }
    (*score_struct).m_unk1B = control_value;
    if (*score_struct).m_unk1D == 0 {
        (*score_struct).m_unk15 = 0;
        (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
        return;
    }
    if (*score_struct).m_unk1D >= 0x7F {
        _SsReadDeltaValue(sep_no, seq_no);
        (*score_struct).m_delta_value = 0;
        (*score_struct).m_seq_ptr = (*score_struct).m_unk08;
    } else {
        (*score_struct).m_unk1D -= 1;
        (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
        if (*score_struct).m_unk1D != 0 {
            (*score_struct).m_seq_ptr = (*score_struct).m_unk08;
        } else {
            (*score_struct).m_unk15 = 0;
        }
    }
}

/// `_SsContRpn1` (`cc_100.c`).
pub unsafe extern "C" fn _SsContRpn1(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_unk18 = control_value as i8;
    (*score_struct).m_unk1E += 1;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContRpn2` (`cc_101.c`).
pub unsafe extern "C" fn _SsContRpn2(sep_no: i16, seq_no: i16, control_value: u8) {
    let score_struct = score(sep_no, seq_no);

    (*score_struct).m_unk19 = control_value as i8;
    (*score_struct).m_unk1E += 1;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}

/// `_SsContResetAll` (`cc_121.c`).
pub unsafe extern "C" fn _SsContResetAll(sep_no: i16, seq_no: i16, control_value: u8) {
    let _ = control_value;
    let score_struct = score(sep_no, seq_no);

    SsUtReverbOff();
    _SsVmDamperOff();
    let ch = (*score_struct).m_channel_idx as usize;

    (*score_struct).m_programs[ch] = ch as i8;
    (*score_struct).m_unk18 = 0;
    (*score_struct).m_unk19 = 0;
    (*score_struct).m_vol[ch] = 127;
    (*score_struct).m_panpot[ch] = 64;
    (*score_struct).m_delta_value = _SsReadDeltaValue(sep_no, seq_no);
}
