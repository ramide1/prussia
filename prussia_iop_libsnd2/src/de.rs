//! NRPN VAB attribute handlers (`de_*.c`): `_SsSetNrpnVabAttr0` to
//! `_SsSetNrpnVabAttr19`.

use crate::ccadsr::{_SsUtBuildADSR, _SsUtResolveADSR};
use crate::types::VagAtr;
use crate::ut::{SsUtGetVagAtr, SsUtSetVagAtr};
use crate::ut::SsUtSetReverbType;
use crate::vm_api::{
    SsUtReverbOff, SsUtReverbOn, SsUtSetReverbDelay, SsUtSetReverbDepth,
    SsUtSetReverbFeedback,
};

/// Reload the VAG attributes of `(vab_id, prog, tone)` (upstream passes
/// the by-value argument to `SsUtGetVagAtr`, which overwrites it).
unsafe fn reload(vab_id: i16, prog: i16, tone: i16) -> VagAtr {
    let mut vag_attr: VagAtr = core::mem::zeroed();

    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr
}

/// Resolve → edit → build → store, as the ADSR `de_*` handlers do.
unsafe fn adsr_edit(
    vab_id: i16,
    prog: i16,
    tone: i16,
    edit: impl FnOnce(&mut [u16; 12]),
) {
    let mut vag_attr = reload(vab_id, prog, tone);
    let mut resolved_adsr = [0u16; 12];

    _SsUtResolveADSR(vag_attr.adsr1, vag_attr.adsr2, resolved_adsr.as_mut_ptr());
    edit(&mut resolved_adsr);
    _SsUtBuildADSR(
        resolved_adsr.as_ptr(),
        &mut vag_attr.adsr1,
        &mut vag_attr.adsr2,
    );
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// Zeroed-buffer variant used by `de_11`..`de_14`.
unsafe fn adsr_build(
    vab_id: i16,
    prog: i16,
    tone: i16,
    edit: impl FnOnce(&mut [u16; 12]),
) {
    let mut vag_attr = reload(vab_id, prog, tone);
    let mut resolved_adsr = [0u16; 12];

    edit(&mut resolved_adsr);
    _SsUtBuildADSR(
        resolved_adsr.as_ptr(),
        &mut vag_attr.adsr1,
        &mut vag_attr.adsr2,
    );
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr0` (`de_0.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr0(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.prior = attribute_value;
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr1` (`de_1.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr1(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.mode = attribute_value;
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
    match attribute_value {
        0 => SsUtReverbOff(),
        4 => SsUtReverbOn(),
        _ => {}
    }
}

/// `_SsSetNrpnVabAttr2` (`de_2.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr2(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.min = attribute_value;
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr3` (`de_3.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr3(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.max = attribute_value;
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr4` (`de_4.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr4(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[5] = 0;
        r[0] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr5` (`de_5.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr5(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[5] = 1;
        r[0] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr6` (`de_6.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr6(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[1] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr7` (`de_7.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr7(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[2] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr8` (`de_8.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr8(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[6] = 0;
        r[3] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr9` (`de_9.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr9(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[6] = 1;
        r[3] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr10` (`de_10.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr10(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_edit(vab_id, prog, tone, |r| {
        r[7] = 0;
        r[4] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr11` (`de_11.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr11(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_build(vab_id, prog, tone, |r| {
        r[7] = 1;
        r[4] = attribute_value as u16;
    });
}

/// `_SsSetNrpnVabAttr12` (`de_12.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr12(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vag_attr, fn_idx);
    adsr_build(vab_id, prog, tone, |r| {
        if attribute_value.wrapping_sub(1) >= 0x3F {
            if attribute_value.wrapping_sub(64) < 0x40 {
                r[8] = 1;
            }
        } else {
            r[8] = 0;
        }
    });
}

/// `_SsSetNrpnVabAttr13` (`de_13.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr13(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.vibT = attribute_value;
    let resolved_adsr = [0u16; 12];
    _SsUtBuildADSR(
        resolved_adsr.as_ptr(),
        &mut vag_attr.adsr1,
        &mut vag_attr.adsr2,
    );
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr14` (`de_14.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr14(
    vab_id: i16,
    prog: i16,
    tone: i16,
    mut vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = fn_idx;
    SsUtGetVagAtr(vab_id, prog, tone, &mut vag_attr);
    vag_attr.porW = attribute_value;
    let resolved_adsr = [0u16; 12];
    _SsUtBuildADSR(
        resolved_adsr.as_ptr(),
        &mut vag_attr.adsr1,
        &mut vag_attr.adsr2,
    );
    SsUtSetVagAtr(vab_id, prog, tone, &vag_attr);
}

/// `_SsSetNrpnVabAttr15` (`de_15.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr15(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vab_id, prog, tone, vag_attr, fn_idx);
    SsUtSetReverbType(attribute_value as i16);
}

/// `_SsSetNrpnVabAttr16` (`de_16.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr16(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vab_id, prog, tone, vag_attr, fn_idx);
    SsUtSetReverbDepth(attribute_value as i16, attribute_value as i16);
}

/// `_SsSetNrpnVabAttr17` (`de_17.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr17(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vab_id, prog, tone, vag_attr, fn_idx);
    SsUtSetReverbFeedback(attribute_value as i16);
}

/// `_SsSetNrpnVabAttr18` (`de_18.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr18(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vab_id, prog, tone, vag_attr, fn_idx);
    SsUtSetReverbDelay(attribute_value as i16);
}

/// `_SsSetNrpnVabAttr19` (`de_19.c`).
pub unsafe extern "C" fn _SsSetNrpnVabAttr19(
    vab_id: i16,
    prog: i16,
    tone: i16,
    vag_attr: VagAtr,
    fn_idx: i16,
    attribute_value: u8,
) {
    let _ = (vab_id, prog, tone, vag_attr, fn_idx);
    SsUtSetReverbDelay(attribute_value as i16);
}
