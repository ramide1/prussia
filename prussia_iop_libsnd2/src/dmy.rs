//! Dummy MIDI handlers used by the libsnd2 test programs (`dmyprint.c`).
//! Each handler prints its name once, mirroring the upstream
//! `is_first_*` statics.

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;

use crate::types::VagAtr;

static mut IS_FIRST: [u8; 38] = [0; 38];

macro_rules! dmy_print_once {
    ($(#[$doc:meta])* $name:ident, $idx:expr, $msg:literal, ($($arg:ident: $ty:ty),*)) => {
        $(#[$doc])*
        pub extern "C" fn $name($($arg: $ty),*) {
            $(let _ = $arg;)*
            unsafe {
                if IS_FIRST[$idx] == 0 {
                    let mut c = IopConsole::new();
                    let _ = write!(c, concat!($msg, "\n"));
                    IS_FIRST[$idx] = 1;
                }
            }
        }
    };
}

/// `dmy_nothing1` (`dmyprint.c`): fully empty handler.
pub extern "C" fn dmy_nothing1(seq_no: i16, sep_no: i16, note: u8, vollr: u8) {
    let _ = (seq_no, sep_no, note, vollr);
}

dmy_print_once!(
    /// `dmy_SsNoteOn` (`dmyprint.c`).
    dmy_SsNoteOn, 0, "_SsNoteOn", (sep_no: i16, seq_no: i16, note: u8, vollr: u8)
);
dmy_print_once!(
    /// `dmy_SsSetProgramChange` (`dmyprint.c`).
    dmy_SsSetProgramChange, 1, "_SsSetProgramChange", (sep_no: i16, seq_no: i16, prog: u8)
);
dmy_print_once!(
    /// `dmy_SsGetMetaEvent` (`dmyprint.c`).
    dmy_SsGetMetaEvent, 2, "_SsGetMetaEvent", (sep_no: i16, seq_no: i16, meta_event: u8)
);
dmy_print_once!(
    /// `dmy_SsSetPitchBend` (`dmyprint.c`).
    dmy_SsSetPitchBend, 3, "_SsSetPitchBend", (sep_no: i16, seq_no: i16)
);
dmy_print_once!(
    /// `dmy_SsSetControlChange` (`dmyprint.c`).
    dmy_SsSetControlChange, 4, "_SsSetControlChange", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContBankChange` (`dmyprint.c`).
    dmy_SsContBankChange, 5, "_SsContBankChange", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContDataEntry` (`dmyprint.c`).
    dmy_SsContDataEntry, 6, "_SsContDataEntry", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContMainVol` (`dmyprint.c`).
    dmy_SsContMainVol, 7, "_SsContMainVol", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContPanpot` (`dmyprint.c`).
    dmy_SsContPanpot, 8, "_SsContPanpot", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContExpression` (`dmyprint.c`).
    dmy_SsContExpression, 9, "_SsContExpression", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContDamper` (`dmyprint.c`).
    dmy_SsContDamper, 10, "_SsContDamper", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContExternal` (`dmyprint.c`).
    dmy_SsContExternal, 11, "_SsContExternal", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContNrpn1` (`dmyprint.c`).
    dmy_SsContNrpn1, 12, "_SsContNrpn1", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContNrpn2` (`dmyprint.c`).
    dmy_SsContNrpn2, 13, "_SsContNrpn2", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContRpn1` (`dmyprint.c`).
    dmy_SsContRpn1, 14, "_SsContRpn1", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContRpn2` (`dmyprint.c`).
    dmy_SsContRpn2, 15, "_SsContRpn2", (sep_no: i16, seq_no: i16, control_value: u8)
);
dmy_print_once!(
    /// `dmy_SsContResetAll` (`dmyprint.c`).
    dmy_SsContResetAll, 16, "_SsContResetAll", (sep_no: i16, seq_no: i16, control_value: u8)
);

macro_rules! dmy_nrpn {
    ($name:ident, $idx:expr, $msg:literal) => {
        dmy_print_once!(
            $name, $idx, $msg,
            (
                vab_id: i16,
                prog: i16,
                tone: i16,
                vag_attr: VagAtr,
                fn_idx: i16,
                attribute_value: u8
            )
        );
    };
}

dmy_nrpn!(dmy_SsSetNrpnVabAttr0, 17, "_SsSetNrpnVabAttr0");
dmy_nrpn!(dmy_SsSetNrpnVabAttr1, 18, "_SsSetNrpnVabAttr1");
dmy_nrpn!(dmy_SsSetNrpnVabAttr2, 19, "_SsSetNrpnVabAttr2");
dmy_nrpn!(dmy_SsSetNrpnVabAttr3, 20, "_SsSetNrpnVabAttr3");
dmy_nrpn!(dmy_SsSetNrpnVabAttr4, 21, "_SsSetNrpnVabAttr4");
dmy_nrpn!(dmy_SsSetNrpnVabAttr5, 22, "_SsSetNrpnVabAttr5");
dmy_nrpn!(dmy_SsSetNrpnVabAttr6, 23, "_SsSetNrpnVabAttr6");
dmy_nrpn!(dmy_SsSetNrpnVabAttr7, 24, "_SsSetNrpnVabAttr7");
dmy_nrpn!(dmy_SsSetNrpnVabAttr8, 25, "_SsSetNrpnVabAttr8");
dmy_nrpn!(dmy_SsSetNrpnVabAttr9, 26, "_SsSetNrpnVabAttr9");
dmy_nrpn!(dmy_SsSetNrpnVabAttr10, 27, "_SsSetNrpnVabAttr10");
dmy_nrpn!(dmy_SsSetNrpnVabAttr11, 28, "_SsSetNrpnVabAttr11");
dmy_nrpn!(dmy_SsSetNrpnVabAttr12, 29, "_SsSetNrpnVabAttr12");
dmy_nrpn!(dmy_SsSetNrpnVabAttr13, 30, "_SsSetNrpnVabAttr13");
dmy_nrpn!(dmy_SsSetNrpnVabAttr14, 31, "_SsSetNrpnVabAttr14");
dmy_nrpn!(dmy_SsSetNrpnVabAttr15, 32, "_SsSetNrpnVabAttr15");
dmy_nrpn!(dmy_SsSetNrpnVabAttr16, 33, "_SsSetNrpnVabAttr16");
dmy_nrpn!(dmy_SsSetNrpnVabAttr17, 34, "_SsSetNrpnVabAttr17");
dmy_nrpn!(dmy_SsSetNrpnVabAttr18, 35, "_SsSetNrpnVabAttr18");
dmy_nrpn!(dmy_SsSetNrpnVabAttr19, 36, "_SsSetNrpnVabAttr19");
