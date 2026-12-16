//! `Arcade_Core` IOP module (ps2sdk `iop/arcade/accore` port, v1.1):
//! arcade core services shared by the CoinOp modules. Provides the
//! arcade DMA queue (`acDmaSetup`/`acDmaRequest(I)`/`acDmaCancel(I)`/
//! module start-stop-status-restart) over dmacman channel 8, the arcade
//! interrupt dispatcher (`acIntrRegister`/`Release`/`Enable`/`Disable`/
//! `Clear`) on IOP IRQ 13, and the DEV9/ATA register bring-up.
//! Exports (`accore` v1.1): `_start` (0), `acDmaModuleRestart` (4) …
//! `acIntrClear` (21), matching `accore.h`.
//!
//! Transliteration of `accore-entry.c`, `dev9.c`, `dma.c` and `intr.c`
//! (AFL 2.0, ps2dev). Arcade hardware does not exist in this
//! environment: evidence is build + PCSX2 load, not runtime behaviour.
//!
//! Deviations: `ReleaseIntrHandler`/`DisableIntr` follow the kernel
//! import signatures used across Prussia (extra arguments / single
//! argument); the visible effect is the same as upstream.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, DisableIntr, EnableIntr, RegisterIntrHandler,
    RegisterLibraryEntries, ReleaseIntrHandler,
};
use prussia_iop_rt::imports::{
    sceEnableDMAChannel, sceDisableDMAChannel, sceSetDMAPriority, sceSetSliceDMA, sceStartDMA,
    GetAcIoDelayReg, GetAcMemDelayReg, IrxExportTable, SetAcIoDelayReg, SetAcMemDelayReg,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Core", 1, 1);

// ---- accore.h types -----------------------------------------------------

/// `acDmaState`.
type AcDmaState = i32;
/// `AC_DMA_STATE_FREE`.
const AC_DMA_STATE_FREE: AcDmaState = 0;
/// `AC_DMA_STATE_QUEUE`.
const AC_DMA_STATE_QUEUE: AcDmaState = 1;
/// `AC_DMA_STATE_READY`.
const AC_DMA_STATE_READY: AcDmaState = 2;
/// `AC_DMA_STATE_XFER`.
const AC_DMA_STATE_XFER: AcDmaState = 3;

/// `acIntrNum`.
type AcIntrNum = i32;
/// `AC_INTR_NUM_ATA`.
const AC_INTR_NUM_ATA: AcIntrNum = 0;
/// `AC_INTR_NUM_JV`.
const AC_INTR_NUM_JV: AcIntrNum = 1;
/// `AC_INTR_NUM_UART`.
const AC_INTR_NUM_UART: AcIntrNum = 2;
/// `AC_INTR_NUM_LAST`.
const AC_INTR_NUM_LAST: AcIntrNum = 2;

/// `acDmaOp`: read/write callback supplied to `do_xfer`.
type AcDmaOp = extern "C" fn(dma: *mut AcDma, ioptr: *mut c_void, buf: *mut c_void, count: i32) -> i32;
/// `acIntrHandler`.
type AcIntrHandler = extern "C" fn(arg: *mut c_void) -> i32;

/// `struct ac_queue`.
#[repr(C)]
pub struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `struct ac_dma` (`acDmaData`).
#[repr(C)]
pub struct AcDma {
    d_chain: AcQueue,
    d_ops: *mut AcDmaOps,
    d_slice: u16,
    d_attr: u8,
    d_state: u8,
}

/// `struct ac_dma_ops`.
#[repr(C)]
pub struct AcDmaOps {
    do_xfer: Option<extern "C" fn(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32>,
    do_done: Option<extern "C" fn(dma: *mut AcDma)>,
    do_error: Option<extern "C" fn(dma: *mut AcDma, intr: i32, state: AcDmaState, result: i32)>,
}

/// `struct dma_softc`.
#[repr(C)]
struct DmaSoftc {
    requestq: AcQueue,
    status: i32,
    padding: u32,
}

/// `struct intr_handler`.
#[repr(C)]
#[derive(Clone, Copy)]
struct IntrHandler {
    func: Option<AcIntrHandler>,
    arg: *mut c_void,
}

/// `struct intr_softc`.
#[repr(C)]
struct IntrSoftc {
    active: u32,
    enable: u32,
    handlers: [IntrHandler; 3],
}

/// All mutable module state (upstream file-scope statics).
struct State {
    dmac: DmaSoftc,
    intrc: IntrSoftc,
}

static mut STATE: State = State {
    dmac: DmaSoftc {
        requestq: AcQueue {
            q_prev: core::ptr::null_mut(),
            q_next: core::ptr::null_mut(),
        },
        status: 0,
        padding: 0,
    },
    intrc: IntrSoftc {
        active: 0,
        enable: 1,
        handlers: [IntrHandler {
            func: None,
            arg: core::ptr::null_mut(),
        }; 3],
    },
};

/// `black_box` accessor for the module state.
#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

/// `masks_8` (intr.c).
static MASKS_8: [u8; 3] = [128, 2, 64];

// ---- dma.c --------------------------------------------------------------

/// `dma_cancel`.
unsafe fn dma_cancel(dmac: *mut DmaSoftc, dma: *mut AcDma, intr: i32, result: i32) -> i32 {
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut d_state: AcDmaState = if !dma.is_null() { (*dma).d_state as AcDmaState } else { 0 };
    if d_state != 0 {
        if (d_state as u32) <= 3 {
            if d_state == 3 {
                sceDisableDMAChannel(8);
            }
            let q_next = (*dma).d_chain.q_next;
            let q_prev = (*dma).d_chain.q_prev;
            (*q_prev).q_next = q_next;
            (*q_next).q_prev = q_prev;
        } else {
            d_state = -13;
        }
    } else {
        d_state = -13;
    }
    CpuResumeIntr(state);
    if d_state >= 0 {
        let ops = (*dma).d_ops;
        (*dma).d_state = 0;
        if let Some(f) = (*ops).do_error {
            f(dma, intr, d_state, result);
        }
    }
    let _ = dmac;
    d_state
}

/// `dma_xfer`.
extern "C" fn dma_xfer(dma: *mut AcDma, ioptr: *mut c_void, buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        let slice = (*dma).d_slice as i32;
        let (ret, slice_v2);
        if count >= 4 << slice {
            ret = count >> (slice + 2);
            slice_v2 = 1 << slice;
        } else {
            ret = count >> 2;
            slice_v2 = 1;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ret_v3;
        if dma == (*(st())).dmac.requestq.q_next as *mut AcDma && (*dma).d_state == 2 {
            if ret > 0 {
                let attr = (*dma).d_attr;
                let v12 = (GetAcIoDelayReg() as u32) & 0x80FF_DFFF;
                let mut v13: u32 = 0x6200_0000;
                if ioptr as u32 == 0xB600_0000 {
                    v13 = 0x2400_0000;
                }
                SetAcIoDelayReg(v12 | v13);
                sceSetDMAPriority(8, (attr as u32) >> 5);
                sceEnableDMAChannel(8);
                let v14 = sceSetSliceDMA(8, buf, slice_v2 as u32, ret as u32, (attr & 1) as i32);
                if v14 == 1 {
                    core::ptr::write_volatile(
                        0x1F80_1410 as *mut u32,
                        (ioptr as u32 & 0x03FF_FFFF) | 0x1400_0000,
                    );
                    (*(st())).dmac.status = 2;
                    (*dma).d_state = 3;
                    sceStartDMA(8);
                    ret_v3 = 1;
                } else {
                    (*(st())).dmac.status = 1;
                    ret_v3 = -5;
                }
            } else {
                ret_v3 = -22;
            }
        } else {
            ret_v3 = -13;
        }
        CpuResumeIntr(state);
        ret_v3
    }
}

/// `dma_request`.
unsafe fn dma_request(dmac: *mut DmaSoftc, mut dma: *mut AcDma, intr: i32) -> i32 {
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut d_state: AcDmaState;
    if !dma.is_null() {
        d_state = (*dma).d_state as AcDmaState;
    } else {
        let q_next = (*dmac).requestq.q_next;
        d_state = AC_DMA_STATE_READY;
        if dmac == q_next as *mut DmaSoftc {
            d_state = AC_DMA_STATE_FREE;
        } else {
            dma = q_next as *mut AcDma;
            (*dma).d_state = 2;
        }
    }
    let mut ret: i32 = 0;
    if !dma.is_null() {
        let mut flg = 0;
        let ops = (*dma).d_ops;
        if d_state == AC_DMA_STATE_QUEUE {
            flg = 1;
        } else {
            if d_state != 0 {
                if d_state != AC_DMA_STATE_READY {
                    ret = -13;
                    if d_state == AC_DMA_STATE_XFER {
                        ret = 0;
                        flg = 1;
                    }
                }
            } else {
                let v10 = (*dmac).requestq.q_next;
                let state_v5 = (*dmac).requestq.q_prev as *mut AcDma;
                (*dma).d_chain.q_next = &mut (*dmac).requestq;
                let v12 = (dmac as u32) ^ (v10 as u32);
                ret = if v12 == 0 { 1 } else { 0 };
                flg = if v12 != 0 { 1 } else { 0 };
                (*dma).d_chain.q_prev = (*dmac).requestq.q_prev;
                (*state_v5).d_chain.q_next = &mut (*dma).d_chain;
                (*dmac).requestq.q_prev = &mut (*dma).d_chain;
            }
            if ret < 0 {
                flg = 0;
            }
        }
        if flg == 0 {
            ret = -13;
            if dma == (*dmac).requestq.q_next as *mut AcDma {
                if (*ops).do_xfer.is_none() {
                    ret = -14;
                } else {
                    (*dma).d_state = 2;
                    CpuResumeIntr(state);
                    ret = ((*ops).do_xfer.unwrap())(dma, intr, dma_xfer);
                    CpuSuspendIntr(&mut state);
                    if (*dma).d_state == 3 {
                        ret = 0;
                    }
                }
            }
            flg = 1;
        }
        if ret < 0 {
            flg = 0;
        }
        if flg != 0 {
            let v13 = (*dma).d_state.wrapping_add(ret as u8);
            ret = (*dma).d_state as i32;
            (*dma).d_state = v13;
        }
    }
    CpuResumeIntr(state);
    if ret < 0 {
        dma_cancel(dmac, dma, intr, ret);
    }
    ret
}

/// `acDmaRequest` (export 9).
#[no_mangle]
pub extern "C" fn acDmaRequest(dma: *mut AcDma) -> i32 {
    unsafe {
        let ret = dma_request(&mut (*st()).dmac, dma, 0);
        if ret < 0 {
            while dma_request(&mut (*st()).dmac, core::ptr::null_mut(), 0) < 0 {}
        }
        ret
    }
}

/// `acDmaRequestI` (export 10).
#[no_mangle]
pub extern "C" fn acDmaRequestI(dma: *mut AcDma) -> i32 {
    unsafe {
        let ret = dma_request(&mut (*st()).dmac, dma, 1);
        if ret < 0 {
            while dma_request(&mut (*st()).dmac, core::ptr::null_mut(), 1) < 0 {}
        }
        ret
    }
}

/// `acDmaCancel` (export 11).
#[no_mangle]
pub extern "C" fn acDmaCancel(dma: *mut AcDma, result: i32) -> i32 {
    unsafe {
        let ret = dma_cancel(&mut (*st()).dmac, dma, 0, result);
        if ret >= 0 {
            while dma_request(&mut (*st()).dmac, core::ptr::null_mut(), 0) < 0 {}
        }
        ret
    }
}

/// `acDmaCancelI` (export 12).
#[no_mangle]
pub extern "C" fn acDmaCancelI(dma: *mut AcDma, result: i32) -> i32 {
    unsafe {
        let ret = dma_cancel(&mut (*st()).dmac, dma, 1, result);
        if ret >= 0 {
            while dma_request(&mut (*st()).dmac, core::ptr::null_mut(), 1) < 0 {}
        }
        ret
    }
}

/// `dma_intr`.
extern "C" fn dma_intr(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut DmaSoftc;
        if !argt.is_null() {
            sceDisableDMAChannel(8);
            let q_next = (*argt).requestq.q_next as *mut AcDma;
            if argt != q_next as *mut DmaSoftc {
                let v3 = (*q_next).d_chain.q_next;
                let q_prev = (*q_next).d_chain.q_prev;
                let ops = (*q_next).d_ops;
                let state = (*q_next).d_state as AcDmaState;
                (*q_prev).q_next = v3;
                (*v3).q_prev = q_prev;
                (*q_next).d_state = 0;
                if state == AC_DMA_STATE_XFER {
                    if let Some(f) = (*ops).do_done {
                        f(q_next);
                    }
                } else if let Some(f) = (*ops).do_error {
                    f(q_next, 1, state, -13);
                }
            }
            while dma_request(&mut (*st()).dmac, core::ptr::null_mut(), 1) < 0 {}
        }
    }
    1
}

/// `acDmaSetup` (export 8).
#[no_mangle]
pub extern "C" fn acDmaSetup(
    dma: *mut AcDma,
    ops: *mut AcDmaOps,
    priority: i32,
    slice: i32,
    output: i32,
) -> *mut AcDma {
    unsafe {
        if !dma.is_null() {
            (*dma).d_ops = ops;
            (*dma).d_attr = ((32 * priority) | if output != 0 { 1 } else { 0 }) as u8;
            let x = slice / 4;
            let mut v6: u16 = 0;
            if x > 1 {
                v6 = 1;
                while (1u32 << v6) < x as u32 {
                    v6 += 1;
                }
                v6 -= 1;
            }
            (*dma).d_slice = v6;
            (*dma).d_state = 0;
        }
        dma
    }
}

/// `acDmaModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acDmaModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        let s = st();
        if (*s).dmac.status != 0 {
            return -16;
        }
        (*s).dmac.requestq.q_prev = &mut (*s).dmac.requestq;
        (*s).dmac.requestq.q_next = &mut (*s).dmac.requestq;
        let mut ret = RegisterIntrHandler(41, 1, dma_intr as *const c_void, &mut (*s).dmac as *mut _ as *mut c_void);
        let msg: &[u8];
        if ret == 0 || ret == -104 {
            ret = EnableIntr(41);
            if ret == 0 {
                sceDisableDMAChannel(8);
                (*s).dmac.status = 1;
                return 0;
            }
            ReleaseIntrHandler(41, core::ptr::null(), core::ptr::null_mut());
            msg = b"dma_intr_enable\0";
        } else {
            msg = b"dma_intr_register\0";
        }
        prussia_iop_rt::imports::printf(
            b"accore:dma_init:%s: error %d\n\0".as_ptr(),
            msg.as_ptr(),
            ret,
        );
    }
    -6
}

/// `acDmaModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acDmaModuleStop() -> i32 {
    unsafe {
        let s = st();
        if (*s).dmac.status != 0 {
            DisableIntr(41);
            ReleaseIntrHandler(41, core::ptr::null(), core::ptr::null_mut());
            (*s).dmac.status = 0;
        }
    }
    0
}

/// `acDmaModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acDmaModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acDmaModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acDmaModuleStatus() -> i32 {
    unsafe { (*st()).dmac.status }
}

// ---- intr.c -------------------------------------------------------------

/// `intr_intr`.
extern "C" fn intr_intr(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut IntrSoftc;
        if !argt.is_null() {
            let mut index: i32 = 2;
            let mut v2 = core::ptr::addr_of_mut!((*argt).handlers[1]);
            let sr = ((core::ptr::read_volatile(0xB241_C000 as *const u16) & 0xFF00) >> 8) as u8;
            while index >= 0 {
                if MASKS_8[index as usize] != 0
                    && MASKS_8[index as usize] == (sr & MASKS_8[index as usize])
                    && (*v2).func.is_some()
                {
                    ((*v2).func.unwrap())((*v2).arg);
                }
                index -= 1;
                v2 = v2.sub(1);
            }
        }
    }
    1
}

/// `acIntrClear` (export 21).
#[no_mangle]
pub extern "C" fn acIntrClear(inum: AcIntrNum) -> i32 {
    unsafe {
        if inum == AC_INTR_NUM_ATA {
            core::ptr::write_volatile(0xB300_0000 as *mut u16, 0);
        }
        if inum == AC_INTR_NUM_UART {
            core::ptr::write_volatile(0xB310_0000 as *mut u16, 0);
        }
    }
    0
}

/// `acIntrEnable` (export 19).
#[no_mangle]
pub extern "C" fn acIntrEnable(inum: AcIntrNum) -> i32 {
    unsafe {
        if inum as u32 >= (AC_INTR_NUM_LAST | AC_INTR_NUM_JV) as u32 {
            return -22;
        }
        let s = st();
        let enable = (*s).intrc.enable;
        (*s).intrc.enable |= 1 << inum;
        if inum != 0 {
            if inum == AC_INTR_NUM_UART {
                core::ptr::write_volatile(0xB241_511E as *mut u16, 0);
            }
        } else {
            core::ptr::write_volatile(0xB241_510C as *mut u16, 0);
            core::ptr::write_volatile(0xB300_0000 as *mut u16, 0);
        }
        if enable == 0 {
            match EnableIntr(13) {
                0 => return 0,
                _ => return -22,
            }
        }
        0
    }
}

/// `acIntrDisable` (export 20).
#[no_mangle]
pub extern "C" fn acIntrDisable(inum: AcIntrNum) -> i32 {
    unsafe {
        if inum as u32 >= (AC_INTR_NUM_LAST | AC_INTR_NUM_JV) as u32 {
            return -22;
        }
        if inum == AC_INTR_NUM_ATA {
            core::ptr::write_volatile(0xB241_510C as *mut u16, 0);
        }
        if inum == AC_INTR_NUM_UART {
            core::ptr::write_volatile(0xB241_511C as *mut u16, 0);
        }
        let v1 = 1u32 << inum;
        let s = st();
        (*s).intrc.enable &= !v1;
        if (*s).intrc.enable != 0 {
            return 0;
        }
        let enable = DisableIntr(13) as u32;
        if enable != (-103i32) as u32 {
            if enable == 0 {
                return 0;
            }
            return -22;
        }
        1
    }
}

/// `acIntrRegister` (export 17).
#[no_mangle]
pub extern "C" fn acIntrRegister(inum: AcIntrNum, func: Option<AcIntrHandler>, arg: *mut c_void) -> i32 {
    unsafe {
        let s = st();
        if inum as u32 >= (AC_INTR_NUM_LAST | AC_INTR_NUM_JV) as u32 {
            return -22;
        }
        let handler = &mut (*s).intrc.handlers[inum as usize];
        if handler.func.is_some() {
            return -11;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let active = (*s).intrc.active;
        handler.func = func;
        handler.arg = arg;
        (*s).intrc.active = active | (1 << inum);
        CpuResumeIntr(state);
        if active == 0 {
            match RegisterIntrHandler(
                13,
                1,
                intr_intr as *const c_void,
                core::ptr::addr_of_mut!((*s).intrc.handlers) as *mut c_void,
            ) {
                -104 => return -11,
                -100 => return -4,
                0 => return 0,
                _ => return -22,
            }
        }
        0
    }
}

/// `acIntrRelease` (export 18).
#[no_mangle]
pub extern "C" fn acIntrRelease(inum: AcIntrNum) -> i32 {
    unsafe {
        let s = st();
        if inum as u32 >= (AC_INTR_NUM_LAST | AC_INTR_NUM_JV) as u32 {
            return -22;
        }
        let handler = &mut (*s).intrc.handlers[inum as usize];
        if handler.func.is_none() {
            return -2;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let active = (*s).intrc.active;
        handler.func = None;
        handler.arg = core::ptr::null_mut();
        let active_v5 = active & !(1 << inum);
        (*s).intrc.active = active_v5;
        CpuResumeIntr(state);
        if active_v5 == 0 {
            match ReleaseIntrHandler(13, core::ptr::null(), core::ptr::null_mut()) {
                -100 => return -4,
                -101 => return -22,
                0 => return 0,
                _ => return -2,
            }
        }
        0
    }
}

/// `acIntrModuleStart` (export 14).
#[no_mangle]
pub extern "C" fn acIntrModuleStart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        let s = st();
        if (*s).intrc.active != 0 || (*s).intrc.enable == 0 {
            return -16;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut index: i32 = 2;
        let mut v4: i32 = 24;
        while index >= 0 {
            let v5 = (core::ptr::addr_of_mut!((*s).intrc.active) as *mut u8).offset(v4 as isize) as *mut u32;
            v4 -= 8;
            index -= 1;
            core::ptr::write(v5, 0);
            core::ptr::write(v5.add(1), 0);
        }
        CpuResumeIntr(state);
        (*s).intrc.enable = 0;
        (*s).intrc.active = 0;
    }
    0
}

/// `acIntrModuleStop` (export 16).
#[no_mangle]
pub extern "C" fn acIntrModuleStop() -> i32 {
    unsafe {
        DisableIntr(13);
        ReleaseIntrHandler(13, core::ptr::null(), core::ptr::null_mut());
        let s = st();
        (*s).intrc.enable = 0;
        (*s).intrc.active = 0;
    }
    0
}

/// `acIntrModuleRestart` (export 13).
#[no_mangle]
pub extern "C" fn acIntrModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acIntrModuleStatus` (export 15).
#[no_mangle]
pub extern "C" fn acIntrModuleStatus() -> i32 {
    unsafe {
        let s = st();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ret = if (*s).intrc.enable != 0 {
            2
        } else if (*s).intrc.active != 0 {
            1
        } else {
            0
        };
        CpuResumeIntr(state);
        ret
    }
}

// ---- dev9.c -------------------------------------------------------------

/// `acDev9ModuleStart`.
extern "C" fn ac_dev9_module_start(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        let ac_mem_delay_reg = GetAcMemDelayReg();
        SetAcMemDelayReg(((ac_mem_delay_reg as u32) & 0xFFFF_FF00) | 0x66);
        let ac_io_delay_reg = GetAcIoDelayReg();
        SetAcIoDelayReg(((ac_io_delay_reg as u32) & 0x80FF_D700) | 0x6F00_0855);
        core::ptr::write_volatile(0xB241_510C as *mut u16, 0);
        core::ptr::write_volatile(0xB241_511C as *mut u16, 0);
        core::ptr::write_volatile(0xB241_6000 as *mut u16, 0);
        core::ptr::write_volatile(0xB241_6032 as *mut u16, 0);
        core::ptr::write_volatile(0xB241_6036 as *mut u16, 0);
        core::ptr::write_volatile(0xB241_603A as *mut u16, 0);
        core::ptr::write_volatile(0xB241_7000 as *mut u16, 6);
        core::ptr::write_volatile(0xB241_601E as *mut u16, 0);
    }
    0
}

// ---- accore-entry.c -----------------------------------------------------

extern "C" {
    /// `accore` v1.1 export table (defined in asm below).
    static _exp_accore: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_accore))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acCoreEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    type AcCoreInit = extern "C" fn(i32, *mut *mut u8) -> i32;
    let inits: [AcCoreInit; 3] = [
        ac_dev9_module_start,
        acIntrModuleStart,
        acDmaModuleStart,
    ];
    let mut v4 = 0;
    let ret_v4;
    loop {
        let ret = inits[v4](argc, argv);
        if ret < 0 {
            unsafe {
                prussia_iop_rt::imports::printf(
                    b"accore:init_start:%d: error %d
 ".as_ptr(),
                    v4,
                    ret,
                );
            }
            ret_v4 = ret;
            break;
        }
        v4 += 1;
        if v4 >= 3 {
            ret_v4 = 0;
            break;
        }
    }
    if ret_v4 < 0 {
        return ret_v4;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    MODULE_RESIDENT_END
}

// accore v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_accore\n",
    "_exp_accore:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"accore\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    // 4
    ".word acDmaModuleRestart\n",
    ".word acDmaModuleStart\n",
    ".word acDmaModuleStatus\n",
    ".word acDmaModuleStop\n",
    ".word acDmaSetup\n",
    ".word acDmaRequest\n",
    ".word acDmaRequestI\n",
    ".word acDmaCancel\n",
    ".word acDmaCancelI\n",
    // 13
    ".word acIntrModuleRestart\n",
    ".word acIntrModuleStart\n",
    ".word acIntrModuleStatus\n",
    ".word acIntrModuleStop\n",
    ".word acIntrRegister\n",
    ".word acIntrRelease\n",
    ".word acIntrEnable\n",
    ".word acIntrDisable\n",
    ".word acIntrClear\n",
    ".word 0\n",
);
