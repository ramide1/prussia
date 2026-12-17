//! `SpuSetIRQAddr` (`s_sia.c`): set the SPU IRQ address.

use crate::spu::_spu_FsetRXX;

/// `SpuSetIRQAddr` (`s_sia.c`): returns the address actually set, or 0
/// when out of range.
pub unsafe fn SpuSetIRQAddr(addr: u32) -> u32 {
    if addr > 0x1FFFF8 {
        return 0;
    }
    _spu_FsetRXX(206, addr, 1);
    // Upstream also has a dead `return 2 * (addr >> 1);` (OSDSND 110U
    // addition, not in libspu2 1600); the live return is this one.
    2u32.wrapping_mul(addr)
}
