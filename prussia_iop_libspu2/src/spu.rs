//! SPU2 core transfers (`spu.c`): DMA/IO transfers, auto-DMA, the
//! register window helpers and the interrupt entry points.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev) with the
//! default build (no `LIB_1300`/`LIB_1600`).

use core::ffi::c_void;

use prussia_iop_kernel::imports::FlushDcache;

use crate::regs::{r16, r32, r_rxx, w16, w32, w_rxx};
use crate::s_dcb::_SpuDataCallback;
use crate::s_sfr::SpuStopFreeRun;
use crate::state::{st, SpuDataCallback};

const SPU_AUTODMA_LOOP: i32 = 1;
const SPU_AUTODMA_BIT4: i32 = 1 << 4;
const SPU_AUTODMA_BIT6: i32 = 1 << 6;
const SPU_AUTODMA_BIT7: i32 = 1 << 6;

/// Timeout site reported by the SPU busy-waits.
#[derive(Clone, Copy)]
pub(crate) enum SpuTimeout {
    /// `wait (reset)`
    Reset,
    /// `wait (SPU2_STATX_WRDY_M)`
    Wrdy,
    /// `wait (SPU2_STATX_DREQ)`
    Dreq,
    /// `wait (IRQ/ON)`
    IrqOn,
    /// `wait (IRQ/OFF)`
    IrqOff,
}

/// `printf("SPU:T/O [%s]\n", where)` on the IOP console.
///
/// The message is assembled on the stack from byte immediates: a static
/// string address can end up as a lone LO16 relocation in a `jal` delay
/// slot, which breaks srxfixup's HI16/LO16 pairing.
pub(crate) unsafe fn spu_timeout(where_: SpuTimeout) {
    use prussia_iop_kernel::imports::Kprintf;

    let mut buf = [0u8; 40];
    let mut n = 0usize;
    macro_rules! push {
        ($($c:expr),+) => {{
            $(
                *buf.as_mut_ptr().add(n) = $c;
                n += 1;
            )+
        }};
    }
    push!(b'S', b'P', b'U', b':', b'T', b'/', b'O', b' ', b'[');
    match where_ {
        SpuTimeout::Reset => {
            push!(b'w', b'a', b'i', b't', b' ', b'(', b'r', b'e', b's', b'e', b't', b')')
        }
        SpuTimeout::Wrdy => push!(
            b'w', b'a', b'i', b't', b' ', b'(', b'S', b'P', b'U', b'2', b'_', b'S', b'T', b'A',
            b'T', b'X', b'_', b'W', b'R', b'D', b'Y', b'_', b'M', b')'
        ),
        SpuTimeout::Dreq => push!(
            b'w', b'a', b'i', b't', b' ', b'(', b'S', b'P', b'U', b'2', b'_', b'S', b'T', b'A',
            b'T', b'X', b'_', b'D', b'R', b'E', b'Q', b')'
        ),
        SpuTimeout::IrqOn => {
            push!(b'w', b'a', b'i', b't', b' ', b'(', b'I', b'R', b'Q', b'/', b'O', b'N', b')')
        }
        SpuTimeout::IrqOff => {
            push!(b'w', b'a', b'i', b't', b' ', b'(', b'I', b'R', b'Q', b'/', b'O', b'F', b'F', b')')
        }
    }
    push!(b']', b'\n', 0);
    let _ = Kprintf(buf.as_ptr());
}

/// `_spu_init` (`spu.c`).
pub unsafe fn _spu_init(flag: i32) -> i32 {
    if flag == 0 {
        w32(0xBF80_10F0, r32(0xBF80_10F0) | 0xB0000);
        let core = st()._spu_core;
        w_rxx(20 * core + 944, 0);
        w_rxx(20 * core + 945, 0);
        w_rxx(20 * core + 1456, 0);
        w_rxx(20 * core + 1457, 0);
        // Added in OSDSND 110U.
        w16(0xBF90_07C0, 0);
        _spu_Fw1ts();
        _spu_Fw1ts();
        w16(0xBF90_07C0, 0x8000);
        _spu_Fw1ts();
        let mut core: i32 = 0;
        while core < 2 {
            st()._spu_core = core;
            st()._spu_transMode = 0;
            st()._spu_tsa[core as usize] = 0;
            // Added in OSDSND 110U.
            w16(0xBF90_01B0 + ((core as u32) << 10), 0);
            w_rxx(512 * core + 205, 0);
            _spu_Fw1ts();
            _spu_Fw1ts();
            w_rxx(512 * core + 205, 0x8000);
            w_rxx(20 * core + 944, 0);
            w_rxx(20 * core + 945, 0);
            let mut v9: u32 = 1;
            while (r_rxx(512 * core + 418) & 0x7FF) != 0 {
                if v9 >= 0xF01 {
                    spu_timeout(SpuTimeout::Reset);
                    break;
                }
                v9 += 1;
            }
            let v11 = 20 * core;
            let v12 = 512 * core;
            w_rxx(v11 + 946, 0);
            w_rxx(v11 + 947, 0);
            w_rxx(v12 + 210, 0xFFFF);
            w_rxx(v12 + 211, 0xFFFF);
            w_rxx(205, r_rxx(205) & !0x80);
            let mut v13 = 0;
            while v13 < 10 {
                st()._spu_RQ[v13 as usize] = 0;
                v13 += 1;
            }
            core += 1;
        }
        let mut core: i32 = 0;
        while core < 2 {
            st()._spu_core = core;
            let v17 = 512 * core;
            w_rxx(v17 + 192, 0);
            w_rxx(v17 + 193, 0);
            w_rxx(v17 + 194, 0);
            w_rxx(v17 + 195, 0);
            let v18 = 20 * core;
            w_rxx(v18 + 968, 0);
            w_rxx(v18 + 969, 0);
            w_rxx(v18 + 970, 0);
            w_rxx(v18 + 971, 0);
            core += 1;
        }
    }
    st()._spu_core = 0;
    SpuStopFreeRun();
    st()._spu_inTransfer = 1;
    st()._spu_transferCallback = None;
    st()._spu_IRQCallback = None;
    0
}

/// `spu_do_set_DmaCoreIndex` (`spu.c`).
pub unsafe fn spu_do_set_DmaCoreIndex(dma_core_index: i32) -> i32 {
    let v1: SpuDataCallback;

    st().g_DmaCoreIndex = dma_core_index;
    if dma_core_index != 0 {
        _SpuDataCallback(Some(core::hint::black_box(_spu_FiAutoDMA)));
        v1 = _spu_FiDMA;
    } else {
        _SpuDataCallback(Some(core::hint::black_box(_spu_FiDMA)));
        v1 = _spu_FiAutoDMA;
    }
    crate::s_dcb::_SpuAutoDMACallback(Some(v1));
    st().g_DmaCoreIndex
}

/// `spu_do_get_DmaCoreIndex` (`spu.c`).
pub fn spu_do_get_DmaCoreIndex() -> i32 {
    st().g_DmaCoreIndex
}

/// `_spu_FwriteByIO` (`spu.c`).
unsafe fn _spu_FwriteByIO(addr: *mut u8, size: u32) {
    w_rxx(725, st()._spu_tsa[1] as u16);
    w_rxx(724, ((st()._spu_tsa[1] >> 16) & 0xFFFF) as u16);
    let mut size = size;
    while size != 0 {
        let mut v6: i32 = 64;
        if size <= 64 {
            v6 = size as i32;
        }
        let mut i: i32 = 0;
        while i < v6 {
            w16(0xBF90_01AC, core::ptr::read(addr.add(i as usize) as *const u16));
            i += 2;
        }
        w16(0xBF90_019A, (r16(0xBF90_019A) & !0x30) | 0x10);
        let mut v9: u32 = 1;
        while (r16(0xBF90_0344) & 0x400) != 0 {
            if v9 >= 0xF01 {
                spu_timeout(SpuTimeout::Wrdy);
                break;
            }
            v9 += 1;
        }
        size = size.wrapping_sub(v6 as u32);
    }
    w16(0xBF90_019A, r16(0xBF90_019A) & !0x30);
}

/// `_spu_FiDMA` (`spu.c`): transfer DMA interrupt entry.
pub extern "C" fn _spu_FiDMA(userdata: *mut c_void) -> i32 {
    unsafe {
        let _ = userdata;

        let mut v1: i32 = 1;
        while (r16(0xBF90_0744) & 0x80) != 0 {
            if v1 > 0x1000000 {
                spu_timeout(SpuTimeout::Dreq);
                break;
            }
            v1 += 1;
        }
        w_rxx(717, r_rxx(717) & !0x30);
        let mut v3: u32 = 1;
        while (r_rxx(717) & 0x30) != 0 {
            if v3 >= 0xF01 {
                break;
            }
            v3 += 1;
        }
        match st()._spu_transferCallback {
            Some(cb) => cb(),
            None => st().gDMADeliverEvent = 1,
        }
        let _ = FlushDcache();
        1
    }
}

/// `_spu_FiAutoDMA` (`spu.c`): auto-DMA interrupt entry.
pub extern "C" fn _spu_FiAutoDMA(userdata: *mut c_void) -> i32 {
    unsafe {
        let _ = userdata;

        if (st().gMode & SPU_AUTODMA_LOOP) != 0 {
            st().gWhichBuff = 1 - st().gWhichBuff;
            let dmaoff = 1088 * st().g_DmaCoreIndex as u32;
            if st().gWhichBuff != 0 {
                w32(
                    dmaoff + 0xBF80_10C0,
                    st()
                        .gHostAddr
                        .add((512 * (st().gBufferSize48 / 512)) as usize)
                        as u32,
                );
            } else {
                w32(dmaoff + 0xBF80_10C0, st().gHostAddr as u32);
            }
            if st().gWhichBuff != 0 {
                let v = 2 * st().gBufferSize48 - ((st().gBufferSize48 / 512) << 9);
                w16(dmaoff + 0xBF80_10C6, (v / 64 + (v % 64 > 0) as i32) as u16);
            } else {
                w16(dmaoff + 0xBF80_10C6, (8 * (st().gBufferSize48 / 512)) as u16);
            }
            w32(dmaoff + 0xBF80_10C8, 0x1000201);
        } else {
            w16(0xBF90_019A, r16(0xBF90_019A) & !0x30);
            w16(0xBF90_0198, r16(0xBF90_0198) & !0xC0);
            w16(0xBF90_01B0, 0);
        }
        if let Some(cb) = st()._spu_AutoDMACallback {
            cb();
        }
        let _ = FlushDcache();
        1
    }
}

/// `_spu_Fr_` (`spu.c`): start a DMA read from the SPU2.
pub unsafe fn _spu_Fr_(data: *mut c_void, addr: i32, size: u32) {
    w_rxx(725, addr as u16);
    w_rxx(724, (((addr as u32) >> 16) & 0xFFFF) as u16);
    w_rxx(717, r_rxx(717) | 0x30);
    _spu_FsetDelayR(1);
    w32(0xBF80_10C0, data as u32);
    w32(0xBF80_10C4, (size << 16) | 0x10);
    st()._spu_dma_mode = 1;
    w32(0xBF80_10C8, 16777728);
}

/// `_spu_t` (`spu.c`): program a transfer.
///
/// Upstream is variadic; `spu_tmp`/`ck` are the arguments of cases 2
/// and 3 and are ignored by the other cases.
pub unsafe fn _spu_t(count: i32, spu_tmp: u32, ck: u32) -> i32 {
    match count {
        0 => {
            st()._spu_dma_mode = 1;
            w_rxx(717, r_rxx(717) | 0x30);
        }
        1 => {
            st()._spu_dma_mode = 0;
            w_rxx(717, (r_rxx(717) & !0x30) | 0x20);
        }
        2 => {
            st()._spu_tsa[1] = spu_tmp;
            w_rxx(725, spu_tmp as u16);
            w_rxx(724, ((st()._spu_tsa[1] >> 16) & 0xFFFF) as u16);
        }
        3 => {
            if st()._spu_dma_mode == 1 {
                _spu_FsetDelayR(1);
            } else {
                _spu_FsetDelayW(1);
            }
            st()._spu_transfer_startaddr = spu_tmp as i32;
            st()._spu_transfer_time = ((ck >> 6) + ((ck & 0x3F) != 0) as u32) as i32;
            w32(0xBF80_10C0 + 272 * 4, spu_tmp);
            w32(
                0xBF80_10C4 + 272 * 4,
                ((st()._spu_transfer_time as u32) << 16) | 0x10,
            );
            let mut v6 = 0x1000201;
            if st()._spu_dma_mode == 1 {
                v6 = 16777728;
            }
            w32(0xBF80_10C8 + 272 * 4, v6);
        }
        _ => {}
    }
    0
}

/// `_spu_Fw` (`spu.c`): write `size` bytes to the SPU2.
pub unsafe fn _spu_Fw(addr: *mut u8, size: u32) -> i32 {
    if st()._spu_transMode != 0 {
        _spu_FwriteByIO(addr, size);
    } else {
        _spu_t(2, st()._spu_tsa[1], 0);
        _spu_t(1, 0, 0);
        _spu_t(3, addr as u32, size);
    }
    size as i32
}

/// `_spu_StopAutoDMA` (`spu.c`).
pub unsafe fn _spu_StopAutoDMA() -> i32 {
    let mut v0: u32 = 0;
    let mut do_set_dmacoreindex = 0;

    if (r16(0xBF90_07C0) & 4) != 0 {
        do_set_dmacoreindex = 1;
        w16(0xBF90_07C0, r16(0xBF90_07C0) & !0xC0);
    }
    let coreoff = (st().g_DmaCoreIndex as u32) << 10;
    let dmaoff = 1088 * st().g_DmaCoreIndex as u32;
    let v2 = (0xBF90_01B0 + coreoff) as *mut u16;
    if core::ptr::read_volatile(v2) != 0 {
        v0 = r32(dmaoff + 0xBF80_10C0);
    }
    w32(
        dmaoff + 0xBF80_10C8,
        r32(dmaoff + 0xBF80_10C8) & !0x1000000,
    );
    w16(0xBF90_0198 + coreoff, r16(0xBF90_0198 + coreoff) & !0xF0);
    core::ptr::write_volatile(v2, 0);
    w16(0xBF90_076E + coreoff, 0);
    w16(0xBF90_076C + coreoff, r16(0xBF90_076E + coreoff));
    if (r16(0xBF90_07C0) & 4) != 0 {
        w16(0xBF90_07C0, r16(0xBF90_07C0) & !0xC4);
    }
    if do_set_dmacoreindex != 0 {
        spu_do_set_DmaCoreIndex(0);
    }
    (st().gWhichBuff << 24) | (v0 as i32 & 0xFFFFFF)
}

/// `_spu_AutoDMAGetStatus` (`spu.c`).
pub unsafe fn _spu_AutoDMAGetStatus() -> i32 {
    let mut v0: u32 = 0;

    let coreoff = (st().g_DmaCoreIndex as u32) << 10;
    if r16(0xBF90_01B0 + coreoff) != 0 {
        v0 = r32(1088 * st().g_DmaCoreIndex as u32 + 0xBF80_10C0);
    }
    (st().gWhichBuff << 24) | (v0 as i32 & 0xFFFFFF)
}

/// `_spu_FwAutoDMA` (`spu.c`): start an auto-DMA write.
pub unsafe fn _spu_FwAutoDMA(addr: *mut u8, size: u32, mode: i32) -> u32 {
    st().gHostAddr = addr;
    st().gWhichBuff = 0;
    st().gBufferSize48 = size as i32;
    st().gMode = mode;
    if (mode & (SPU_AUTODMA_BIT4 | SPU_AUTODMA_LOOP)) != 0 {
        spu_do_set_DmaCoreIndex(1);
        w16(0xBF90_07C0, r16(0xBF90_07C0) | 4);
    }
    let coreoff = (st().g_DmaCoreIndex as u32) << 10;
    let dmaoff = 1088 * st().g_DmaCoreIndex as u32;
    w16(0xBF90_019A + coreoff, r16(0xBF90_019A + coreoff) & !0x30);
    w16(0xBF90_01A8 + coreoff, 0);
    w16(0xBF90_01AA + coreoff, 0);
    if st().g_DmaCoreIndex != 0 {
        w16(0xBF90_01B0 + coreoff, 2);
    } else {
        w16(0xBF90_01B0 + coreoff, 1);
    }
    _spu_FsetDelayW(st().g_DmaCoreIndex);
    w32(dmaoff + 0xBF80_10C0, addr as u32);
    w16(dmaoff + 0xBF80_10C4, 16);
    w16(dmaoff + 0xBF80_10C6, (8 * (size as i32 / 512)) as u16);
    if (mode & (SPU_AUTODMA_BIT4 | SPU_AUTODMA_LOOP)) != 0 {
        w16(
            0xBF90_07C0,
            r16(0xBF90_07C0) | ((mode & SPU_AUTODMA_BIT6) | (mode & SPU_AUTODMA_BIT7)) as u16,
        );
    }
    w32(dmaoff + 0xBF80_10C8, 0x1000201);
    if (mode & SPU_AUTODMA_BIT4) == 0 {
        w16(0xBF90_0198 + coreoff, r16(0xBF90_0198 + coreoff) | 0xC0);
        w16(0xBF90_076E + coreoff, 0x7FFF);
        w16(0xBF90_076C + coreoff, 0x7FFF);
    }
    size
}

/// `_spu_FwAutoDMAfrom` (`spu.c`): start an auto-DMA write from an
/// arbitrary point of the buffer.
pub unsafe fn _spu_FwAutoDMAfrom(
    addr: *mut u8,
    size: u32,
    mode: i32,
    unk_a4: *mut u8,
) -> u32 {
    let mut v4 = unk_a4;
    if v4.is_null() {
        v4 = addr;
    }
    st().gHostAddr = addr;
    st().gWhichBuff = 0;
    st().gBufferSize48 = size as i32;
    st().gMode = mode;
    let diff = (v4 as u32).wrapping_sub(addr as u32);
    let mut v5 = size.wrapping_sub(diff) as i32;
    if diff >= size {
        if (mode & SPU_AUTODMA_LOOP) == 0 {
            return 0;
        }
        st().gWhichBuff += 1;
        v5 = size.wrapping_sub(diff.wrapping_sub(size)) as i32;
    }
    if v5 % 1024 > 0 {
        v5 = (v5 / 1024 + 1) << 10;
        let off = (st().gWhichBuff as u32)
            .wrapping_mul(size)
            .wrapping_add(size)
            .wrapping_sub(v5 as u32);
        v4 = addr.add(off as usize);
    }
    if (mode & (SPU_AUTODMA_BIT4 | SPU_AUTODMA_LOOP)) != 0 {
        spu_do_set_DmaCoreIndex(1);
        w16(0xBF90_07C0, r16(0xBF90_07C0) | 4);
    }
    let coreoff = (st().g_DmaCoreIndex as u32) << 10;
    let dmaoff = 1088 * st().g_DmaCoreIndex as u32;
    w16(0xBF90_019A + coreoff, r16(0xBF90_019A + coreoff) & !0x30);
    w16(0xBF90_01A8 + coreoff, 0);
    w16(0xBF90_01AA + coreoff, 0);
    if st().g_DmaCoreIndex != 0 {
        w16(0xBF90_01B0 + coreoff, 2);
    } else {
        w16(0xBF90_01B0 + coreoff, 1);
    }
    w32(dmaoff + 0xBF80_10C0, v4 as u32);
    w16(dmaoff + 0xBF80_10C4, 16);
    w16(dmaoff + 0xBF80_10C6, (v5 / 64 + (v5 % 64 > 0) as i32) as u16);
    if (mode & (SPU_AUTODMA_BIT4 | SPU_AUTODMA_LOOP)) != 0 {
        w16(
            0xBF90_07C0,
            r16(0xBF90_07C0) | ((mode & SPU_AUTODMA_BIT6) | (mode & SPU_AUTODMA_BIT7)) as u16,
        );
    }
    w32(dmaoff + 0xBF80_10C8, 0x1000201);
    if (mode & SPU_AUTODMA_BIT4) == 0 {
        w16(0xBF90_0198 + coreoff, r16(0xBF90_0198 + coreoff) | 0xC0);
        w16(0xBF90_076E + coreoff, 0x7FFF);
        w16(0xBF90_076C + coreoff, 0x7FFF);
    }
    size
}

/// `_spu_Fr` (`spu.c`): read from the SPU2.
pub unsafe fn _spu_Fr(addr: *mut c_void, size: u32) {
    _spu_t(2, st()._spu_tsa[1], 0);
    _spu_t(0, 0, 0);
    _spu_t(3, addr as u32, size);
}

/// `_spu_MGFsetRXX2` (`spu.c`).
pub unsafe fn _spu_MGFsetRXX2(offset: i32, value: i32) {
    let v2 = value.wrapping_mul(4);
    let base = 512 * st()._spu_core + offset;

    w_rxx(base, ((v2 >> 16) & 0xFFFF) as u16);
    w_rxx(base + 1, v2 as u16);
}

/// `_spu_FsetRXX` (`spu.c`).
pub unsafe fn _spu_FsetRXX(l: i32, addr: u32, flag: i32) {
    let base = 512i32.wrapping_mul(st()._spu_core).wrapping_add(l);

    if flag != 0 {
        w_rxx(base, (addr >> 17) as u16);
        w_rxx(base + 1, (addr >> 1) as u16);
    } else {
        w_rxx(base, (addr >> 14) as u16);
        w_rxx(base + 1, addr.wrapping_mul(4) as u16);
    }
}

/// `_spu_FsetRXXa` (`spu.c`).
pub unsafe fn _spu_FsetRXXa(l: i32, flag: u32) -> i32 {
    if l == -2 {
        return flag as i32;
    }
    if l == -1 {
        return (flag >> 1) as i32;
    }
    w_rxx(512 * st()._spu_core + l, (flag >> 1) as u16);
    flag as i32
}

/// `_spu_MGFgetRXX2` (`spu.c`).
pub unsafe fn _spu_MGFgetRXX2(offset: i32) -> i32 {
    let base = 512 * st()._spu_core + offset;

    2u32.wrapping_mul((r_rxx(base + 1) as u32) | ((r_rxx(base) as u32) << 16)) as i32
}

/// `_spu_FsetPCR` (`spu.c`): placeholder, does nothing upstream.
pub fn _spu_FsetPCR(flag: i32) {
    let _ = flag;
}

/// `_spu_FsetDelayW` (`spu.c`).
unsafe fn _spu_FsetDelayW(flag: i32) {
    let addr = 0xBF80_1014 + 256 * flag as u32 * 4;

    w32(addr, (r32(addr) & !0x2F00_0000) | 0x2000_0000);
}

/// `_spu_FsetDelayR` (`spu.c`).
unsafe fn _spu_FsetDelayR(flag: i32) {
    let addr = 0xBF80_1014 + 256 * flag as u32 * 4;

    w32(addr, (r32(addr) & !0x2F00_0000) | 0x2200_0000);
}

/// `_spu_Fw1ts` (`spu.c`): transfer-wait busy loop.
pub fn _spu_Fw1ts() {
    let mut v1: i32 = 13;

    let mut i = 0;
    while i < 60 {
        v1 = v1.wrapping_mul(13);
        v1 = core::hint::black_box(v1);
        i += 1;
    }
}

/// The identical `_spu_wait_*` busy loop repeated after register
/// writes in the `s_sv*` setters (two iterations of `v1 *= 13` with an
/// optimisation barrier, upstream keeps them unrolled-off).
pub fn _spu_wait() {
    let mut v1: i32 = 1;

    let mut i = 0;
    while i < 2 {
        v1 = v1.wrapping_mul(13);
        v1 = core::hint::black_box(v1);
        i += 1;
    }
}
