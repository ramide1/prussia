//! `SpuSetIRQ` (`s_si.c`): enable/disable the SPU IRQ.

use prussia_iop_kernel::imports::{DisableIntr, EnableIntr};

use crate::regs::{r_rxx, w_rxx};
use crate::s_dcb::IOP_IRQ_SPU;
use crate::spu::{spu_timeout, SpuTimeout};
use crate::state::st;

/// `SPU_OFF`.
pub const SPU_OFF: i32 = 0;
/// `SPU_ON`.
pub const SPU_ON: i32 = 1;
/// `SPU_RESET`.
pub const SPU_RESET: i32 = 3;

/// `SpuSetIRQ` (`s_si.c`).
pub unsafe fn SpuSetIRQ(on_off: i32) -> i32 {
    match on_off {
        SPU_OFF | SPU_RESET => {
            let base = 512 * st()._spu_core;

            w_rxx(base + 205, r_rxx(base + 205) & !0x40);
            let mut v3: u32 = 1;
            while (r_rxx(base + 205) & 0x40) != 0 {
                if v3 >= 0xF01 {
                    spu_timeout(SpuTimeout::IrqOn);
                    return -1;
                }
                v3 += 1;
            }
            let _ = DisableIntr(IOP_IRQ_SPU);
        }
        _ => {}
    }
    match on_off {
        SPU_ON | SPU_RESET => {
            let base = 512 * st()._spu_core;

            w_rxx(base + 205, r_rxx(base + 205) | 0x40);
            let mut v6: u32 = 1;
            while (r_rxx(base + 205) & 0x40) == 0 {
                if v6 >= 0xF01 {
                    spu_timeout(SpuTimeout::IrqOff);
                    return -1;
                }
                v6 += 1;
            }
            let _ = EnableIntr(IOP_IRQ_SPU);
        }
        _ => {}
    }
    on_off
}
