//! Sequence opening and closing (`ssopenq.c`, `ssopenqj.c`,
//! `ssopenp.c`, `ssopenpj.c`, `ssclose.c`).

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;

use crate::cc::{
    _SsContBankChange, _SsContDamper, _SsContDataEntry, _SsContExpression, _SsContExternal,
    _SsContMainVol, _SsContNrpn1, _SsContNrpn2, _SsContPanpot, _SsContResetAll, _SsContRpn1,
    _SsContRpn2,
};
use crate::de::{
    _SsSetNrpnVabAttr0, _SsSetNrpnVabAttr1, _SsSetNrpnVabAttr10, _SsSetNrpnVabAttr11,
    _SsSetNrpnVabAttr12, _SsSetNrpnVabAttr13, _SsSetNrpnVabAttr14, _SsSetNrpnVabAttr15,
    _SsSetNrpnVabAttr16, _SsSetNrpnVabAttr17, _SsSetNrpnVabAttr18, _SsSetNrpnVabAttr19,
    _SsSetNrpnVabAttr2, _SsSetNrpnVabAttr3, _SsSetNrpnVabAttr4, _SsSetNrpnVabAttr5,
    _SsSetNrpnVabAttr6, _SsSetNrpnVabAttr7, _SsSetNrpnVabAttr8, _SsSetNrpnVabAttr9,
};
use crate::midi_handlers::{
    _SsGetMetaEvent, _SsNoteOn, _SsSetControlChange, _SsSetPitchBend, _SsSetProgramChange,
};
use crate::seq::_SsInitSoundSeq;
use crate::seq_vol::_SsVmSetSeqVol;
use crate::sepinit::_SsInitSoundSep;
use crate::state::{score, st};
use crate::types::{
    CC_BANKCHANGE, CC_DAMPER, CC_DATAENTRY, CC_EXPRESSION, CC_EXTERNAL, CC_MAINVOL, CC_NRPN1,
    CC_NRPN2, CC_NUMBER, CC_PANPOT, CC_RESETALL, CC_RPN1, CC_RPN2, DE_ADSR_AR_E, DE_ADSR_AR_L,
    DE_ADSR_DR, DE_ADSR_RR_E, DE_ADSR_RR_L, DE_ADSR_SL, DE_ADSR_SR, DE_ADSR_SR_E, DE_ADSR_SR_L,
    DE_DELAY, DE_ECHO_DELAY, DE_ECHO_FB, DE_LIMITH, DE_LIMITL, DE_MODE, DE_PORTA_DEPTH,
    DE_PRIORITY, DE_REV_DEPTH, DE_REV_TYPE, DE_VIB_TIME,
};
use crate::vm::_SsVmSeqKeyOff;

/// Install the MIDI dispatch tables. This block is duplicated verbatim by
/// `SsSeqOpen` and `SsSepOpen` upstream.
fn set_midi_handlers() {
    st().SsFCALL.noteon = Some(_SsNoteOn);
    st().SsFCALL.programchange = Some(_SsSetProgramChange);
    st().SsFCALL.metaevent = Some(_SsGetMetaEvent);
    st().SsFCALL.pitchbend = Some(_SsSetPitchBend);
    st().SsFCALL.control[CC_NUMBER] = Some(_SsSetControlChange);
    st().SsFCALL.control[CC_BANKCHANGE] = Some(_SsContBankChange);
    st().SsFCALL.control[CC_MAINVOL] = Some(_SsContMainVol);
    st().SsFCALL.control[CC_PANPOT] = Some(_SsContPanpot);
    st().SsFCALL.control[CC_EXPRESSION] = Some(_SsContExpression);
    st().SsFCALL.control[CC_DAMPER] = Some(_SsContDamper);
    st().SsFCALL.control[CC_NRPN1] = Some(_SsContNrpn1);
    st().SsFCALL.control[CC_NRPN2] = Some(_SsContNrpn2);
    st().SsFCALL.control[CC_RPN1] = Some(_SsContRpn1);
    st().SsFCALL.control[CC_RPN2] = Some(_SsContRpn2);
    st().SsFCALL.control[CC_EXTERNAL] = Some(_SsContExternal);
    st().SsFCALL.control[CC_RESETALL] = Some(_SsContResetAll);
    st().SsFCALL.control[CC_DATAENTRY] = Some(_SsContDataEntry);
    st().SsFCALL.ccentry[DE_PRIORITY] = Some(_SsSetNrpnVabAttr0);
    st().SsFCALL.ccentry[DE_MODE] = Some(_SsSetNrpnVabAttr1);
    st().SsFCALL.ccentry[DE_LIMITL] = Some(_SsSetNrpnVabAttr2);
    st().SsFCALL.ccentry[DE_LIMITH] = Some(_SsSetNrpnVabAttr3);
    st().SsFCALL.ccentry[DE_ADSR_AR_L] = Some(_SsSetNrpnVabAttr4);
    st().SsFCALL.ccentry[DE_ADSR_AR_E] = Some(_SsSetNrpnVabAttr5);
    st().SsFCALL.ccentry[DE_ADSR_DR] = Some(_SsSetNrpnVabAttr6);
    st().SsFCALL.ccentry[DE_ADSR_SL] = Some(_SsSetNrpnVabAttr7);
    st().SsFCALL.ccentry[DE_ADSR_SR_L] = Some(_SsSetNrpnVabAttr8);
    st().SsFCALL.ccentry[DE_ADSR_SR_E] = Some(_SsSetNrpnVabAttr9);
    st().SsFCALL.ccentry[DE_ADSR_RR_L] = Some(_SsSetNrpnVabAttr10);
    st().SsFCALL.ccentry[DE_ADSR_RR_E] = Some(_SsSetNrpnVabAttr11);
    st().SsFCALL.ccentry[DE_ADSR_SR] = Some(_SsSetNrpnVabAttr12);
    st().SsFCALL.ccentry[DE_VIB_TIME] = Some(_SsSetNrpnVabAttr13);
    st().SsFCALL.ccentry[DE_PORTA_DEPTH] = Some(_SsSetNrpnVabAttr14);
    st().SsFCALL.ccentry[DE_REV_TYPE] = Some(_SsSetNrpnVabAttr15);
    st().SsFCALL.ccentry[DE_REV_DEPTH] = Some(_SsSetNrpnVabAttr16);
    st().SsFCALL.ccentry[DE_ECHO_FB] = Some(_SsSetNrpnVabAttr17);
    st().SsFCALL.ccentry[DE_ECHO_DELAY] = Some(_SsSetNrpnVabAttr18);
    st().SsFCALL.ccentry[DE_DELAY] = Some(_SsSetNrpnVabAttr19);
}

/// Find the first free sequence slot, or 0 when all are taken (the
/// caller checks the full mask first).
fn first_free_slot() -> i16 {
    let mut slot: i16 = 0;
    let mut i: u32 = 0;

    while i < 32 {
        if (st()._snd_openflag & (1u32 << i)) == 0 {
            slot = i as i16;
            break;
        }
        i += 1;
    }
    slot
}

/// `SsSeqOpen` (`ssopenq.c`).
pub unsafe fn SsSeqOpen(addr: *mut u32, vab_id: i16) -> i16 {
    if st()._snd_openflag == u32::MAX {
        let mut c = IopConsole::new();

        let _ = write!(c, "Can't Open Sequence data any more\n\n");
        return -1;
    }
    let open_counter_2 = first_free_slot();

    st()._snd_openflag |= 1u32 << open_counter_2;
    let seq_init = _SsInitSoundSeq(open_counter_2, vab_id, addr as *mut u8);

    set_midi_handlers();
    if seq_init == -1 {
        return -1;
    }
    open_counter_2
}

/// `SsSeqOpenJ` (`ssopenqj.c`).
pub unsafe fn SsSeqOpenJ(addr: *mut u32, vab_id: i16) -> i16 {
    if st()._snd_openflag == u32::MAX {
        let mut c = IopConsole::new();

        let _ = write!(c, "Can't Open Sequence data any more\n\n");
        return -1;
    }
    let v2 = first_free_slot();

    st()._snd_openflag |= 1u32 << v2;
    if _SsInitSoundSeq(v2, vab_id, addr as *mut u8) == -1 {
        return -1;
    }
    v2
}

/// `SsSepOpen` (`ssopenp.c`).
pub unsafe fn SsSepOpen(mut addr: *mut u32, vab_id: i16, seq_cnt: i16) -> i16 {
    if st()._snd_openflag == u32::MAX {
        let mut c = IopConsole::new();

        let _ = write!(c, "Can't Open Sequence data any more\n\n");
        return -1;
    }
    set_midi_handlers();
    let v4 = first_free_slot();

    st()._snd_openflag |= 1u32 << v4;
    let mut v8: i16 = 0;
    while v8 < seq_cnt {
        let inited = _SsInitSoundSep(v4, v8 as i32, vab_id as u8, addr as *mut u8);

        addr = (addr as *mut u8).add(inited as usize) as *mut u32;
        if inited == -1 {
            return -1;
        }
        v8 += 1;
    }
    v4
}

/// `SsSepOpenJ` (`ssopenpj.c`).
pub unsafe fn SsSepOpenJ(mut addr: *mut u32, vab_id: i16, seq_cnt: i16) -> i16 {
    if st()._snd_openflag == u32::MAX {
        let mut c = IopConsole::new();

        let _ = write!(c, "Can't Open Sequence data any more\n\n");
        return -1;
    }
    let v4 = first_free_slot();

    st()._snd_openflag |= 1u32 << v4;
    let mut v8: i16 = 0;
    while v8 < seq_cnt {
        let inited = _SsInitSoundSep(v4, v8 as i32, vab_id as u8, addr as *mut u8);

        addr = (addr as *mut u8).add(inited as usize) as *mut u32;
        if inited == -1 {
            return -1;
        }
        v8 += 1;
    }
    v4
}

/// `_SsClose` (`ssclose.c`, static).
unsafe fn _SsClose(seq_sep_no: i16) {
    _SsVmSetSeqVol(seq_sep_no, 0, 0);
    _SsVmSeqKeyOff(seq_sep_no);
    st()._snd_openflag &= !(1u32 << seq_sep_no);
    let sep_no = seq_sep_no;
    let mut seq_no: i32 = 0;

    while seq_no < st()._snd_seq_t_max as i32 {
        let score_struct = score(sep_no, seq_no as i16);

        (*score_struct).m_flags = 0;
        (*score_struct).m_next_sep = -1;
        (*score_struct).m_next_seq = 0;
        (*score_struct).m_unk48 = 0;
        (*score_struct).m_unk4A = 0;
        (*score_struct).m_unk9C = 0;
        (*score_struct).m_unkA0 = 0;
        (*score_struct).m_unk4C = 0;
        (*score_struct).m_unkAC = 0;
        (*score_struct).m_unkA8 = 0;
        (*score_struct).m_unkA4 = 0;
        (*score_struct).m_unk4E = 0;
        (*score_struct).m_voll = 127;
        (*score_struct).m_volr = 127;
        seq_no += 1;
    }
}

/// `SsSeqClose` (`ssclose.c`).
pub unsafe fn SsSeqClose(seq_sep_no: i16) {
    _SsClose(seq_sep_no);
}

/// `SsSepClose` (`ssclose.c`).
pub unsafe fn SsSepClose(seq_sep_no: i16) {
    _SsClose(seq_sep_no);
}
