//! Core selection and reverb-end-address helpers (`s_i.c`).

use crate::config::{spu2_config_initialize, spu2_config_initialize_typically};
use crate::regs::{r_rxx, w_rxx};
use crate::s_ini::_SpuInit;
use crate::state::st;

/// `SpuInit` (`s_i.c`).
pub unsafe fn SpuInit() {
    st()._spu_core = 0;
    spu2_config_initialize();
    _SpuInit(0);
    spu2_config_initialize_typically();
}

/// `SpuSetCore` (`s_i.c`): select the SPU2 core, returning the old one.
pub fn SpuSetCore(which_core: u32) -> u32 {
    let result = st()._spu_core as u32;

    st()._spu_core = (which_core & 1) as i32;
    result
}

/// `SpuGetCore` (`s_i.c`).
pub fn SpuGetCore() -> u32 {
    st()._spu_core as u32
}

/// `SpuSetReverbEndAddr` (`s_i.c`).
pub unsafe fn SpuSetReverbEndAddr(eea: u32) {
    let core = st()._spu_core as usize;

    st()._spu_eea[core] = ((eea >> 17) & 0xF) as i32;
    let v = st()._spu_eea[core];
    w_rxx(512 * core as i32 + 207, v as u16);
}

/// `SpuGetReverbEndAddr` (`s_i.c`).
pub unsafe fn SpuGetReverbEndAddr() -> u32 {
    let core = st()._spu_core;

    (((r_rxx(512 * core + 414) as u32) << 17) | 0x1FFFF) as u32
}
