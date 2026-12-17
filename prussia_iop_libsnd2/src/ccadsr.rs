//! ADSR register packing (`ccadsr.c`): `_SsUtResolveADSR` and
//! `_SsUtBuildADSR`.

/// `_SsUtResolveADSR` (`ccadsr.c`): unpack the ADSR bits into a 9-entry
/// working buffer (entries 9..11 are left untouched upstream too).
pub unsafe fn _SsUtResolveADSR(adsr1: u16, adsr2: u16, adsr_buf: *mut u16) {
    *adsr_buf.add(5) = adsr1 & 0x8000;
    *adsr_buf.add(6) = adsr2 & 0x8000;
    *adsr_buf.add(8) = adsr2 & 0x4000;
    *adsr_buf.add(7) = adsr2 & 0x20;
    *adsr_buf = (adsr1 >> 8) & 0x7F;
    *adsr_buf.add(1) = (adsr1 as u8 >> 4) as u16;
    *adsr_buf.add(2) = adsr1 & 0xF;
    *adsr_buf.add(3) = (adsr2 >> 6) & 0x7F;
    *adsr_buf.add(4) = adsr2 & 0x1F;
}

/// `_SsUtBuildADSR` (`ccadsr.c`): pack the working buffer back into the
/// ADSR registers.
pub unsafe fn _SsUtBuildADSR(adsr_buf: *const u16, adsr1: *mut u16, adsr2: *mut u16) {
    let v5: u32 = if *adsr_buf.add(6) != 0 { 0xFFFF_8000 } else { 0 };
    let mut v6: i16 = v5 as i16;
    let v7: u32 = if *adsr_buf.add(5) != 0 { 0xFFFF_8000 } else { 0 };

    if *adsr_buf.add(8) != 0 {
        v6 = (v5 | 0x4000) as i16;
    }
    if *adsr_buf.add(7) != 0 {
        v6 = (v6 as i32 | 0x20) as i16;
    }
    let v8: u16 = (v6 as i32
        | (((*adsr_buf.add(3) as i32) << 6) & 0x1FC0)
        | (*adsr_buf.add(4) as i32 & 0x1F)) as u16;

    *adsr1 = (v7
        | ((*adsr_buf as u32) << 8) & 0x7F00
        | (16u32.wrapping_mul(*adsr_buf.add(1) as u32)) & 0xF0
        | (*adsr_buf.add(2) as u32) & 0xF) as u16;
    *adsr2 = v8;
}
