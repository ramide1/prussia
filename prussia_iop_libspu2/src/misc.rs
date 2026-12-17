//! Miscellaneous SPU entry points (`s_do.c`, `s_q.c`, `s_r.c`,
//! `s_rdd.c`, `s_se.c`, `s_sm.c`, `s_w.c`, `s_wp.c`, `s_ih.c`,
//! `s_it.c`, `s_itc.c`).

use prussia_iop_kernel::imports::{CpuDisableIntr, CpuEnableIntr, DisableIntr, ReleaseIntrHandler};

use crate::config::{spu2_config_initialize, spu2_config_initialize_hot};
use crate::consts::*;
use crate::regs::{r16, r_rxx, w16, w_rxx};
use crate::s_dcb::{
    _SpuAutoDMACallback, _SpuDataCallback, IOP_IRQ_DMA_SPU, IOP_IRQ_DMA_SPU2, IOP_IRQ_SPU,
};
use crate::s_ini::_SpuInit;
use crate::spu::{
    _spu_AutoDMAGetStatus, _spu_Fr, _spu_Fr_, _spu_Fw, _spu_FwAutoDMA, _spu_FwAutoDMAfrom,
    _spu_StopAutoDMA,
};
use crate::state::st;

/// Size of one decoded-data channel (`SPU_DECODEDDATA_SIZE`).
pub const SPU_DECODEDDATA_SIZE: usize = 0x200;

/// `SpuDecodedData` (`libspu2.h`).
#[repr(C)]
pub struct SpuDecodedData {
    /// CD left.
    pub cd_left: [i16; SPU_DECODEDDATA_SIZE],
    /// CD right.
    pub cd_right: [i16; SPU_DECODEDDATA_SIZE],
    /// Voice 1.
    pub voice1: [i16; SPU_DECODEDDATA_SIZE],
    /// Voice 3.
    pub voice3: [i16; SPU_DECODEDDATA_SIZE],
}

/// `SpuEnv` (`libspu2.h`).
#[repr(C)]
pub struct SpuEnv {
    /// Mask of fields to change.
    pub mask: u32,
    /// Queueing state.
    pub queueing: u32,
}

/// `SPU_ENV_EVENT_QUEUEING`.
pub const SPU_ENV_EVENT_QUEUEING: u32 = 1 << 0;

/// `SPU_SPDIF_OUT_OFF`.
pub const SPU_SPDIF_OUT_OFF: i32 = 0;
/// `SPU_SPDIF_OUT_PCM`.
pub const SPU_SPDIF_OUT_PCM: i32 = 1;
/// `SPU_SPDIF_OUT_BITSTREAM`.
pub const SPU_SPDIF_OUT_BITSTREAM: i32 = 2;
/// `SPU_SPDIF_OUT_BYPASS`.
pub const SPU_SPDIF_OUT_BYPASS: i32 = 3;
/// `SPU_SPDIF_COPY_NORMAL`.
pub const SPU_SPDIF_COPY_NORMAL: i32 = 0x00;
/// `SPU_SPDIF_COPY_PROHIBIT`.
pub const SPU_SPDIF_COPY_PROHIBIT: i32 = 0x80;
/// `SPU_SPDIF_MEDIA_CD`.
pub const SPU_SPDIF_MEDIA_CD: i32 = 0x000;
/// `SPU_SPDIF_MEDIA_DVD`.
pub const SPU_SPDIF_MEDIA_DVD: i32 = 0x800;

/// `SPU_DECODED_FIRSTHALF`.
pub const SPU_DECODED_FIRSTHALF: i32 = 0;
/// `SPU_DECODED_SECONDHALF`.
pub const SPU_DECODED_SECONDHALF: i32 = 1;

/// `SpuSetDigitalOut` (`s_do.c`).
pub unsafe fn SpuSetDigitalOut(mode: i32) {
    let mut v1 = r16(0xBF90_07C0);
    let mut v3 = r16(0xBF90_07C6);

    match mode & 0xF {
        SPU_SPDIF_OUT_OFF => v1 &= !0x128,
        SPU_SPDIF_OUT_PCM => {
            v3 &= !2;
            v1 &= !0x128;
            v1 |= 0x20;
        }
        SPU_SPDIF_OUT_BITSTREAM => {
            v3 |= 2;
            v1 &= !0x128;
            v1 |= 0x100;
        }
        SPU_SPDIF_OUT_BYPASS => {
            v1 &= !0x128;
            v1 |= 8;
        }
        _ => {}
    }
    match mode & 0xF0 {
        SPU_SPDIF_COPY_PROHIBIT => v3 |= 0x8000,
        _ => v3 &= !0x8000,
    }
    match mode & 0xF00 {
        SPU_SPDIF_MEDIA_DVD => {
            w16(0xBF90_07C8, 512);
            v3 |= 0x1800;
        }
        SPU_SPDIF_MEDIA_CD => {
            w16(0xBF90_07C8, 0);
            v3 &= !0x1800;
        }
        _ => {
            w16(0xBF90_07C8, 512);
            v3 &= !0x1800;
            v3 |= 0x800;
        }
    }
    w16(0xBF90_07C0, v1);
    w16(0xBF90_07C6, v3);
}

/// `SpuQuit` (`s_q.c`).
pub unsafe fn SpuQuit() {
    if st()._spu_isCalled == 1 {
        st()._spu_isCalled = 0;
        let _ = CpuDisableIntr();
        st()._spu_transferCallback = None;
        st()._spu_IRQCallback = None;
        _SpuDataCallback(None);
        _SpuAutoDMACallback(None);
        let _ = ReleaseIntrHandler(IOP_IRQ_DMA_SPU2, core::ptr::null(), core::ptr::null_mut());
        let _ = ReleaseIntrHandler(IOP_IRQ_DMA_SPU, core::ptr::null(), core::ptr::null_mut());
        let _ = ReleaseIntrHandler(IOP_IRQ_SPU, core::ptr::null(), core::ptr::null_mut());
        let _ = DisableIntr(IOP_IRQ_DMA_SPU2);
        let _ = DisableIntr(IOP_IRQ_DMA_SPU);
        let _ = DisableIntr(IOP_IRQ_SPU);
        let _ = CpuEnableIntr();
    }
}

/// `SpuRead` (`s_r.c`).
pub unsafe fn SpuRead(addr: *mut u8, size: u32) -> u32 {
    let mut size_tmp = size;

    if size > 0x1FAFF0 {
        size_tmp = 0x1FAFF0;
    }
    _spu_Fr(addr as *mut core::ffi::c_void, size_tmp);
    if st()._spu_transferCallback.is_none() {
        st()._spu_inTransfer = 0;
    }
    size_tmp
}

/// `SpuReadDecodedData` (`s_rdd.c`).
pub unsafe fn SpuReadDecodedData(d_data: *mut SpuDecodedData, flag: i32) -> i32 {
    let mut d_data = d_data;
    let mut v3 = 0;
    let mut v4 = 32u32;

    match flag {
        SPU_CDONLY => {}
        SPU_VOICEONLY => {
            d_data = (d_data as *mut u8).add(2048) as *mut SpuDecodedData;
            v3 = 256;
        }
        _ => v4 = 64,
    }
    _spu_Fr_(d_data as *mut core::ffi::c_void, v3, v4);
    if (crate::regs::r_rxx(512 * st()._spu_core + 418) & 0x800) != 0 {
        SPU_DECODED_SECONDHALF
    } else {
        SPU_DECODED_FIRSTHALF
    }
}

/// `SpuSetEnv` (`s_se.c`).
pub unsafe fn SpuSetEnv(env: *const SpuEnv) {
    let mut mask = (*env).mask;

    if mask == 0 {
        mask = 0xFFFF_FFFF;
    }
    if (mask & SPU_ENV_EVENT_QUEUEING) != 0 {
        match (*env).queueing {
            1 => st()._spu_env |= 1,
            _ => st()._spu_env &= !1,
        }
    }
}

/// `SpuSetMute` (`s_sm.c`).
pub unsafe fn SpuSetMute(on_off: i32) -> i32 {
    let base = 512 * st()._spu_core;

    match on_off {
        SPU_OFF => w_rxx(base + 205, r_rxx(base + 205) | 0x4000),
        SPU_ON => w_rxx(base + 205, r_rxx(base + 205) & !0x4000),
        _ => {}
    }
    on_off
}

/// `SpuWrite` (`s_w.c`).
pub unsafe fn SpuWrite(addr: *mut u8, size: u32) -> u32 {
    let mut size_tmp = size;

    if size > 0x1FAFF0 {
        size_tmp = 0x1FAFF0;
    }
    _spu_Fw(addr, size_tmp);
    if st()._spu_transferCallback.is_none() {
        st()._spu_inTransfer = 0;
    }
    size_tmp
}

/// `SpuAutoDMAWrite` (`s_w.c`).
///
/// Upstream reads one variadic argument (`u8 *`) when
/// `SPU_AUTODMA_START_ADDR` is set; here it is an explicit parameter
/// that is ignored otherwise.
pub unsafe fn SpuAutoDMAWrite(
    addr: *mut u8,
    size: u32,
    mode: u32,
    start_addr: *mut u8,
) -> u32 {
    let mut size = size;

    if (mode as i32 & SPU_AUTODMA_LOOP) != 0 {
        size >>= 1;
    }
    if (mode as i32 & SPU_AUTODMA_START_ADDR) != 0 {
        return _spu_FwAutoDMAfrom(addr, size, mode as i32, start_addr);
    }
    _spu_FwAutoDMA(addr, size, mode as i32)
}

/// `SpuAutoDMAStop` (`s_w.c`).
pub unsafe fn SpuAutoDMAStop() -> i32 {
    _spu_StopAutoDMA()
}

/// `SpuAutoDMAGetStatus` (`s_w.c`).
pub unsafe fn SpuAutoDMAGetStatus() -> i32 {
    _spu_AutoDMAGetStatus()
}

/// `SpuWritePartly` (`s_wp.c`).
pub unsafe fn SpuWritePartly(addr: *mut u8, size: u32) -> u32 {
    let mut size_tmp = size;

    if size > 0x1FAFF0 {
        size_tmp = 0x1FAFF0;
    }
    _spu_Fw(addr, size_tmp);
    st()._spu_tsa[1] = (2u32.wrapping_mul(st()._spu_tsa[1]).wrapping_add(size_tmp)) >> 1;
    if st()._spu_transferCallback.is_none() {
        st()._spu_inTransfer = 0;
    }
    size_tmp
}

/// `SpuInitHot` (`s_ih.c`).
pub unsafe fn SpuInitHot() {
    spu2_config_initialize();
    _SpuInit(1);
    spu2_config_initialize_hot();
}

/// `_spu_setInTransfer` (`s_it.c`).
pub fn _spu_setInTransfer(mode: i32) {
    st()._spu_inTransfer = (mode != 1) as u32;
}

/// `_spu_getInTransfer` (`s_it.c`).
pub fn _spu_getInTransfer() -> i32 {
    (st()._spu_inTransfer != 1) as i32
}

/// `SpuIsTransferCompleted` (`s_itc.c`).
pub unsafe fn SpuIsTransferCompleted(flag: i32) -> i32 {
    if st()._spu_trans_mode == SPU_TRANSFER_BY_IO || st()._spu_inTransfer == 1 {
        return 1;
    }
    let result = st().gDMADeliverEvent as i16 as i32;
    if flag == 1 {
        // SPU_TRANSFER_WAIT
        while st().gDMADeliverEvent == 0 {}
        st().gDMADeliverEvent = 0;
        st()._spu_inTransfer = 1;
        return 1;
    } else if st().gDMADeliverEvent == 1 {
        st()._spu_inTransfer = st().gDMADeliverEvent as i16 as u32;
        // Added in OSDSND 110U.
        st().gDMADeliverEvent = 0;
    }
    result
}
