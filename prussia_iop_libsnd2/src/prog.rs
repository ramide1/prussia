//! Program attribute accessors (`vm_prog.c`): `_SsVmSetProgVol`,
//! `_SsVmGetProgVol`, `_SsVmSetProgPan`, `_SsVmGetProgPan`.

use crate::state::st;
use crate::vm_api::_SsVmVSetUp;

/// `_SsVmSetProgVol` (`vm_prog.c`).
pub unsafe fn _SsVmSetProgVol(vab_id: i16, prog: i16, vol: u8) {
    if _SsVmVSetUp(vab_id, prog) == 0 {
        (*st()._svm_pg.add(prog as usize)).mvol = vol;
    }
}

/// `_SsVmGetProgVol` (`vm_prog.c`).
pub unsafe fn _SsVmGetProgVol(vab_id: i16, prog: i16) -> i32 {
    if _SsVmVSetUp(vab_id, prog) != 0 {
        return -1;
    }
    (*st()._svm_pg.add(prog as usize)).mvol as i32
}

/// `_SsVmSetProgPan` (`vm_prog.c`).
pub unsafe fn _SsVmSetProgPan(vab_id: i16, prog: i16, mpan: i8) -> i32 {
    if _SsVmVSetUp(vab_id, prog) != 0 {
        return -1;
    }
    (*st()._svm_pg.add(prog as usize)).mpan = mpan as u8;
    (*st()._svm_pg.add(prog as usize)).mpan as i32
}

/// `_SsVmGetProgPan` (`vm_prog.c`).
pub unsafe fn _SsVmGetProgPan(vab_id: i16, prog: i16) -> i32 {
    if _SsVmVSetUp(vab_id, prog) != 0 {
        return -1;
    }
    (*st()._svm_pg.add(prog as usize)).mpan as i32
}
