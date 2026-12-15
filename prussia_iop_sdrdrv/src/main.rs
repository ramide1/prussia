//! `sdr_driver` IOP module (ps2sdk `iop/sound/sdrdrv` port,
//! v4.1): the EE sound RPC server (SID `0x80000701`, command
//! `0x8000` family) forwarding to the `libsd` SPU2 engine, plus
//! the EE callback client loop (SID `0x80000704`) fed by the
//! DMA/SPU2 interrupt handlers. Transliteration of sdd_main.c
//! + sdd_com.c + sdd_cb.c in the default build configuration
//! (no AUTODMA/LIBOSDS/OBSOLETE/EECB_COMPAT variants).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o sdrdrv.irx
//! target/iop/release/prussia_iop_sdrdrv`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    ChangeThreadPriority, CpuResumeIntr, CpuSuspendIntr, CreateThread, DeleteThread, GetThreadId,
    ReferThreadStatus, RegisterLibraryEntries, ReleaseLibraryEntries, SleepThread, StartThread,
    TerminateThread, iCancelWakeupThread, iWakeupThread, Kprintf,
};
use prussia_iop_kernel::thread::{IopThread, IopThreadInfo};
use prussia_iop_rt::imports::{
    sceSifBindRpc, sceSifCallRpc, sceSifInitRpc, sceSifRegisterRpc, sceSifRemoveRpc,
    sceSifRemoveRpcQueue, sceSifRpcLoop, sceSifSetRpcQueue, sceSdBlockTrans, sceSdBlockTransStatus,
    sceSdClearEffectWorkArea, sceSdCleanEffectWorkArea, sceSdGetAddr, sceSdGetCoreAttr,
    sceSdGetEffectAttr, sceSdGetParam, sceSdGetSwitch, sceSdInit, sceSdNote2Pitch, sceSdPitch2Note,
    sceSdProcBatch, sceSdProcBatchEx, sceSdSetAddr, sceSdSetCoreAttr, sceSdSetEffectAttr,
    sceSdSetEffectMode, sceSdSetEffectModeParams, sceSdSetParam, sceSdSetSpu2IntrHandler,
    sceSdSetSwitch, sceSdSetTransIntrHandler, sceSdStopTrans, sceSdVoiceTrans,
    sceSdVoiceTransStatus, SdBatch, SdEffectAttr, SdSpu2IntrHandler, SdTransIntrHandler,
    SifRpcClientData, SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("sdr_driver", 4, 1);

/// EE sound RPC service id.
const SCE_SDR_DEV: i32 = 0x8000_0701u32 as i32;
/// EE callback service id.
const SCE_SDRST_CB: i32 = 0x8000_0704u32 as i32;
/// TH_SELF.
const TH_SELF_ID: i32 = -1;

/// Callback mode bits (`SDR_CB_*`).
const SDR_CB_DMA0INT: i32 = 1 << 8;
/// DMA1INT.
const SDR_CB_DMA1INT: i32 = 1 << 9;
/// IRQINT.
const SDR_CB_IRQINT: i32 = 1 << 10;

/// User command handler (`sceSdrUserCommandFunction`).
pub type SdrUserCommandFunction = extern "C" fn(i32, *mut c_void, i32) -> i32;

/// `SdrEECBData` (libsdr-common.h), 64 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SdrEeCbData {
    /// Mode bits.
    pub mode: i32,
    /// Voice bit field.
    pub voice_bit: i32,
    /// Status.
    pub status: i32,
    /// Option.
    pub opt: i32,
    /// Padding.
    pub pad: [i32; 12],
}

const _: () = assert!(core::mem::size_of::<SdrEeCbData>() == 64);

/// `SdrInfo` (sdr_i.h).
struct SdrInfo {
    thid_main: i32,
    user_cmd_fns: [Option<SdrUserCommandFunction>; 16],
    rpc_qd: *mut SifRpcDataQueue,
    rpc_sd: *mut SifRpcServerData,
    procbat_returns: [i32; 384],
    e_attr: SdEffectAttr,
}

/// `SdrEECBInfo` (sdr_i.h).
struct EeCbInfo {
    ee_cb_data: SdrEeCbData,
    thid_cb: i32,
    initial_priority_cb: i32,
}

struct Inner {
    info: SdrInfo,
    ee_cb: EeCbInfo,
    rpc_arg: [u32; 16],
}

static mut SDR_INFO: Inner = Inner {
    info: SdrInfo {
        thid_main: 0,
        user_cmd_fns: [None; 16],
        rpc_qd: core::ptr::null_mut(),
        rpc_sd: core::ptr::null_mut(),
        procbat_returns: [0; 384],
        e_attr: SdEffectAttr {
            core: 0,
            mode: 0,
            depth_l: 0,
            depth_r: 0,
            delay: 0,
            feedback: 0,
        },
    },
    ee_cb: EeCbInfo {
        ee_cb_data: SdrEeCbData {
            mode: 0,
            voice_bit: 0,
            status: 0,
            opt: 0,
            pad: [0; 12],
        },
        thid_cb: 0,
        initial_priority_cb: 24,
    },
    rpc_arg: [0; 16],
};

/// RPC queue/slot storage (upstream thread-stack locals).
static mut RPC_QD: SifRpcDataQueue = SifRpcDataQueue::new();
/// RPC server slot.
static mut RPC_SD: SifRpcServerData = SifRpcServerData::new();

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(SDR_INFO))
}
#[inline(never)]
fn rpc_qd_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_QD))
}
#[inline(never)]
fn rpc_sd_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_SD))
}

// rSd command codes (libsdr-common.h)
const R_SD_INIT: i32 = 0x8000;
/// SETPARAM.
const R_SD_SET_PARAM: i32 = 0x8010;
/// GETPARAM.
const R_SD_GET_PARAM: i32 = 0x8020;
/// SETSWITCH.
const R_SD_SET_SWITCH: i32 = 0x8030;
/// GETSWITCH.
const R_SD_GET_SWITCH: i32 = 0x8040;
/// SETADDR.
const R_SD_SET_ADDR: i32 = 0x8050;
/// GETADDR.
const R_SD_GET_ADDR: i32 = 0x8060;
/// SETCOREATTR.
const R_SD_SET_CORE_ATTR: i32 = 0x8070;
/// GETCOREATTR.
const R_SD_GET_CORE_ATTR: i32 = 0x8080;
/// NOTE2PITCH.
const R_SD_NOTE2PITCH: i32 = 0x8090;
/// PITCH2NOTE.
const R_SD_PITCH2NOTE: i32 = 0x80A0;
/// PROCBATCH.
const R_SD_PROC_BATCH: i32 = 0x80B0;
/// PROCBATCHEX.
const R_SD_PROC_BATCHEX: i32 = 0x80C0;
/// VOICETRANS.
const R_SD_VOICE_TRANS: i32 = 0x80D0;
/// BLOCKTRANS.
const R_SD_BLOCK_TRANS: i32 = 0x80E0;
/// VOICETRANSSTATUS.
const R_SD_VOICE_TRANS_STATUS: i32 = 0x80F0;
/// BLOCKTRANSSTATUS.
const R_SD_BLOCK_TRANS_STATUS: i32 = 0x8100;
/// SETEFFECTATTR.
const R_SD_SET_EFFECT_ATTR: i32 = 0x8130;
/// GETEFFECTATTR.
const R_SD_GET_EFFECT_ATTR: i32 = 0x8140;
/// CLEAREFFECTWORKAREA.
const R_SD_CLEAR_EFFECT_WORK_AREA: i32 = 0x8150;
/// SETTRANSINTRHANDLER.
const R_SD_SET_TRANS_INTR_HANDLER: i32 = 0x8160;
/// SETSPU2INTRHANDLER.
const R_SD_SET_SPU2_INTR_HANDLER: i32 = 0x8170;
/// STOPTRANS.
const R_SD_STOP_TRANS: i32 = 0x8180;
/// CLEANEFFECTWORKAREA.
const R_SD_CLEAN_EFFECT_WORK_AREA: i32 = 0x8190;
/// SETEFFECTMODE.
const R_SD_SET_EFFECT_MODE: i32 = 0x81A0;
/// SETEFFECTMODEPARAMS.
const R_SD_SET_EFFECT_MODE_PARAMS: i32 = 0x81B0;
/// PROCBATCH2.
const R_SD_PROC_BATCH2: i32 = 0x81C0;
/// PROCBATCHEX2.
const R_SD_PROC_BATCHEX2: i32 = 0x81D0;
/// CHANGETHREADPRIORITY.
const R_SD_CHANGE_THREAD_PRIORITY: i32 = 0x8F10;
/// CB_INIT.
const SDR_CMD_CB_INIT: i32 = 0xE620;
/// CB_DEINIT.
const SDR_CMD_CB_DEINIT: i32 = 0xE630;

/// Word accessors over the EE packet buffer (upstream casts).
#[inline(always)]
fn w32(buf: *const c_void, i: usize) -> u32 {
    unsafe { *(buf as *const u32).add(i) }
}
#[inline(always)]
fn w16(buf: *const c_void, i: usize) -> u16 {
    unsafe { *(buf as *const u16).add(i) }
}
#[inline(always)]
fn wp(buf: *const c_void, i: usize) -> *mut c_void {
    unsafe { *(buf as *const *mut c_void).add(i) }
}


// --- interrupt handlers -> EE callback data (sdd_cb.c) ---

extern "C" fn sdr_dma0_intr_handler(_core: i32, common: *mut c_void) -> i32 {
    unsafe {
        let cbi = common as *mut EeCbInfo;
        (*cbi).ee_cb_data.mode |= SDR_CB_DMA0INT;
        iWakeupThread((*cbi).thid_cb);
    }
    0
}

extern "C" fn sdr_dma1_intr_handler(_core: i32, common: *mut c_void) -> i32 {
    unsafe {
        let cbi = common as *mut EeCbInfo;
        (*cbi).ee_cb_data.mode |= SDR_CB_DMA1INT;
        iWakeupThread((*cbi).thid_cb);
    }
    0
}

extern "C" fn sdr_spu2_intr_handler(core_bit: i32, common: *mut c_void) -> i32 {
    unsafe {
        let cbi = common as *mut EeCbInfo;
        (*cbi).ee_cb_data.mode |= SDR_CB_IRQINT;
        (*cbi).ee_cb_data.voice_bit = core_bit;
        iWakeupThread((*cbi).thid_cb);
    }
    0
}

// --- EE callback client loop (sdd_cb.c sceSifCmdLoop2) ---

#[inline(never)]
fn sif_cmd_loop2(cd: *mut SifRpcClientData, cbi: *mut EeCbInfo) {
    unsafe {
        loop {
            while (*cbi).ee_cb_data.mode == 0 {
                SleepThread();
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let send = (*cbi).ee_cb_data;
            CpuResumeIntr(state);
            sceSifCallRpc(
                cd,
                0,
                0,
                core::ptr::addr_of!(send) as *const c_void,
                core::mem::size_of::<SdrEeCbData>() as i32,
                core::ptr::null_mut(),
                0,
                None,
                core::ptr::null_mut(),
            );
            CpuSuspendIntr(&mut state);
            if (*cbi).ee_cb_data.mode == send.mode {
                (*cbi).ee_cb_data.mode = 0;
                iCancelWakeupThread(TH_SELF_ID);
                CpuResumeIntr(state);
                break;
            }
            (*cbi).ee_cb_data.mode &= !send.mode;
            CpuResumeIntr(state);
        }
    }
}

extern "C" fn sdrcb_loop(arg: *mut c_void) {
    unsafe {
        let d = inner();
        let cbi = core::ptr::addr_of_mut!((*d).ee_cb) as *mut EeCbInfo;
        let _ = arg;
        (*cbi).ee_cb_data.mode = 0;
        let mut cd: SifRpcClientData = core::mem::zeroed();
        while sceSifBindRpc(&mut cd, SCE_SDRST_CB, 0) >= 0 {
            let mut i = 0;
            while i < 10000 {
                i += 1;
            }
            if !cd.server.is_null() {
                sif_cmd_loop2(&mut cd, cbi);
            }
        }
        Kprintf(b"error \n\x00".as_ptr());
        loop {}
    }
}

// --- RPC dispatch (sdd_com.c sdrFunc) ---

extern "C" fn sdr_func(fno: i32, buffer: *mut c_void, length: i32) -> *mut c_void {
    unsafe {
        let d = inner();
        let mut ret: i32 = 0;
        match fno & 0xFFF0 {
            R_SD_INIT => {
                ret = sceSdInit(w32(buffer, 1) as i32);
            }
            R_SD_SET_PARAM => {
                sceSdSetParam(w16(buffer, 2), w16(buffer, 4));
            }
            R_SD_GET_PARAM => {
                ret = sceSdGetParam(w16(buffer, 2)) as i32;
            }
            R_SD_SET_SWITCH => {
                sceSdSetSwitch(w16(buffer, 2), w32(buffer, 2));
            }
            R_SD_GET_SWITCH => {
                ret = sceSdGetSwitch(w16(buffer, 2)) as i32;
            }
            R_SD_SET_ADDR => {
                sceSdSetAddr(w16(buffer, 2), w32(buffer, 2));
            }
            R_SD_GET_ADDR => {
                ret = sceSdGetAddr(w16(buffer, 2)) as i32;
            }
            R_SD_SET_CORE_ATTR => {
                sceSdSetCoreAttr(w16(buffer, 2), w16(buffer, 4));
            }
            R_SD_GET_CORE_ATTR => {
                ret = sceSdGetCoreAttr(w16(buffer, 2)) as i32;
            }
            R_SD_NOTE2PITCH => {
                ret = sceSdNote2Pitch(
                    w16(buffer, 2),
                    w16(buffer, 4),
                    w16(buffer, 6),
                    w16(buffer, 8) as i16,
                ) as i32;
            }
            R_SD_PITCH2NOTE => {
                ret = sceSdPitch2Note(w16(buffer, 2), w16(buffer, 4), w16(buffer, 6)) as i32;
            }
            R_SD_PROC_BATCH => {
                ret = sceSdProcBatch(
                    wp(buffer, 1) as *const SdBatch,
                    wp(buffer, 2) as *mut u32,
                    w32(buffer, 3),
                );
            }
            R_SD_PROC_BATCHEX => {
                ret = sceSdProcBatchEx(
                    wp(buffer, 1) as *const SdBatch,
                    wp(buffer, 2) as *mut u32,
                    w32(buffer, 3),
                    w32(buffer, 4),
                );
            }
            R_SD_VOICE_TRANS => {
                ret = sceSdVoiceTrans(
                    w16(buffer, 2) as i16,
                    w16(buffer, 4),
                    wp(buffer, 3) as *mut u8,
                    wp(buffer, 4) as *mut u32,
                    w32(buffer, 5),
                );
            }
            R_SD_BLOCK_TRANS => {
                ret = sceSdBlockTrans(
                    w16(buffer, 2) as i16,
                    w16(buffer, 4),
                    wp(buffer, 3) as *mut u8,
                    w32(buffer, 4),
                    wp(buffer, 5) as *mut u8,
                );
            }
            R_SD_VOICE_TRANS_STATUS => {
                ret = sceSdVoiceTransStatus(w16(buffer, 2) as i16, w16(buffer, 4) as i16) as i32;
            }
            R_SD_BLOCK_TRANS_STATUS => {
                ret = sceSdBlockTransStatus(w16(buffer, 2) as i16, w16(buffer, 4) as i16) as i32;
            }
            R_SD_SET_EFFECT_ATTR => {
                ret = sceSdSetEffectAttr(fno & 0xF, buffer as *const SdEffectAttr);
            }
            R_SD_GET_EFFECT_ATTR => {
                sceSdGetEffectAttr(fno & 0xF, core::ptr::addr_of_mut!((*d).info.e_attr));
                return core::ptr::addr_of_mut!((*d).info.e_attr) as *mut c_void;
            }
            R_SD_CLEAR_EFFECT_WORK_AREA => {
                ret = sceSdClearEffectWorkArea(
                    w32(buffer, 1) as i32,
                    w32(buffer, 2) as i32,
                    w32(buffer, 3) as i32,
                );
            }
            R_SD_SET_TRANS_INTR_HANDLER => {
                let w1 = w32(buffer, 1) != 0;
                let w2 = w32(buffer, 2) != 0;
                // upstream selection (incl. its polarity quirk)
                let handler: Option<SdTransIntrHandler> = if w2 {
                    if w1 {
                        Some(sdr_dma1_intr_handler)
                    } else {
                        None
                    }
                } else {
                    Some(sdr_dma0_intr_handler)
                };
                ret = match sceSdSetTransIntrHandler(
                    if w1 { 1 } else { 0 },
                    handler,
                    core::ptr::addr_of_mut!((*d).ee_cb) as *mut c_void,
                ) {
                    Some(f) => f as usize as i32,
                    None => 0,
                };
            }
            R_SD_SET_SPU2_INTR_HANDLER => {
                let w1 = w32(buffer, 1) != 0;
                ret = match sceSdSetSpu2IntrHandler(
                    if w1 {
                        Some(sdr_spu2_intr_handler)
                    } else {
                        None
                    },
                    core::ptr::addr_of_mut!((*d).ee_cb) as *mut c_void,
                ) {
                    Some(f) => f as usize as i32,
                    None => 0,
                };
            }
            R_SD_STOP_TRANS => {
                ret = sceSdStopTrans(w32(buffer, 1) as i32) as i32;
            }
            R_SD_CLEAN_EFFECT_WORK_AREA => {
                ret = sceSdCleanEffectWorkArea(
                    w32(buffer, 1) as i32,
                    w32(buffer, 2) as i32,
                    w32(buffer, 3) as i32,
                );
            }
            R_SD_SET_EFFECT_MODE => {
                ret = sceSdSetEffectMode(fno & 0xF, buffer as *const SdEffectAttr);
            }
            R_SD_SET_EFFECT_MODE_PARAMS => {
                ret = sceSdSetEffectModeParams(fno & 0xF, buffer as *const SdEffectAttr);
            }
            R_SD_PROC_BATCH2 => {
                ret = sceSdProcBatch(
                    (buffer as *const SdBatch).add(1),
                    (*d).info.procbat_returns.as_mut_ptr().add(1) as *mut u32,
                    w16(buffer, 1) as u32,
                );
            }
            R_SD_PROC_BATCHEX2 => {
                ret = sceSdProcBatchEx(
                    (buffer as *const SdBatch).add(1),
                    (*d).info.procbat_returns.as_mut_ptr().add(1) as *mut u32,
                    w16(buffer, 1) as u32,
                    w32(buffer, 1),
                );
            }
            R_SD_CHANGE_THREAD_PRIORITY => {
                ret = sceSdrChangeThreadPriority(w32(buffer, 1) as i32, w32(buffer, 2) as i32);
            }
            0x9000..=0x90F0 => {
                let idx = ((fno & 0xF0) >> 4) as usize;
                if let Some(f) = (*d).info.user_cmd_fns[idx] {
                    ret = f(fno, buffer, length);
                }
            }
            SDR_CMD_CB_INIT => {
                let param = IopThread {
                    attr: 0x0200_0000,
                    option: 0,
                    func: sdrcb_loop as *const c_void,
                    stack_size: 2048,
                    priority: (*d).ee_cb.initial_priority_cb as u32,
                };
                (*d).ee_cb.thid_cb =
                    CreateThread(&param as *const IopThread as *mut c_void);
                StartThread(
                    (*d).ee_cb.thid_cb,
                    core::ptr::addr_of_mut!((*d).ee_cb) as *mut c_void,
                );
                Kprintf(b"SDR callback thread created\n\x00".as_ptr());
            }
            SDR_CMD_CB_DEINIT => {
                if (*d).ee_cb.thid_cb > 0 {
                    TerminateThread((*d).ee_cb.thid_cb);
                    DeleteThread((*d).ee_cb.thid_cb);
                    (*d).ee_cb.thid_cb = 0;
                    Kprintf(b"SDR callback thread deleted\n\x00".as_ptr());
                }
            }
            _ => {
                Kprintf(b"SDR driver ERROR: unknown command\n\x00".as_ptr());
            }
        }
        (*d).info.procbat_returns[0] = ret;
        (*d).info.procbat_returns.as_mut_ptr() as *mut c_void
    }
}

extern "C" fn sce_sdr_loop(_arg: *mut c_void) {
    unsafe {
        let d = inner();
        (*d).info.rpc_qd = rpc_qd_ptr();
        (*d).info.rpc_sd = rpc_sd_ptr();
        sceSifInitRpc(0);
        let qd = rpc_qd_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = sdr_func;
        let buf = core::ptr::addr_of_mut!((*d).rpc_arg) as *mut c_void;
        sceSifRegisterRpc(rpc_sd_ptr(), SCE_SDR_DEV, f, buf, None, core::ptr::null_mut(), qd);
        let mut i = 0;
        while i < 16 {
            sceSdrSetUserCommandFunction(0x9000 + i * 0x10, None);
            i += 1;
        }
        sceSifRpcLoop(qd);
    }
}

/// `sceSdrSetUserCommandFunction` (sdrdrv ordinal 5).
#[no_mangle]
pub extern "C" fn sceSdrSetUserCommandFunction(
    command: i32,
    func: Option<SdrUserCommandFunction>,
) -> Option<SdrUserCommandFunction> {
    unsafe {
        let d = inner();
        if !(0x9000..=0x90F0).contains(&command) {
            return None; // upstream returns (fn)-1; Option has no -1, see docs
        }
        let idx = ((command & 0xF0) >> 4) as usize;
        let old = (*d).info.user_cmd_fns[idx];
        (*d).info.user_cmd_fns[idx] = func;
        old
    }
}

/// `sceSdrChangeThreadPriority` (sdrdrv ordinal 4).
#[no_mangle]
pub extern "C" fn sceSdrChangeThreadPriority(priority_main: i32, priority_cb: i32) -> i32 {
    unsafe {
        let d = inner();
        if (priority_main as u32).wrapping_sub(9) >= 0x73
            || (priority_cb as u32).wrapping_sub(9) >= 0x73
        {
            return -403;
        }
        let cur_priority = if priority_cb < priority_main {
            priority_main
        } else {
            priority_cb
        };
        let mut thstatus: IopThreadInfo = core::mem::zeroed();
        ReferThreadStatus(TH_SELF_ID, core::ptr::addr_of_mut!(thstatus) as *mut c_void);
        ChangeThreadPriority(TH_SELF_ID, 8);
        let mut ret = 0;
        if (*d).info.thid_main > 0 {
            ret = ChangeThreadPriority((*d).info.thid_main, priority_main);
        }
        if ret < 0 {
            ChangeThreadPriority(TH_SELF_ID, thstatus.current_priority);
            return ret;
        }
        if (*d).ee_cb.thid_cb > 0 {
            ret = ChangeThreadPriority((*d).ee_cb.thid_cb, cur_priority);
        }
        if ret < 0 {
            ChangeThreadPriority(TH_SELF_ID, thstatus.current_priority);
            return ret;
        }
        (*d).ee_cb.initial_priority_cb = cur_priority;
        ChangeThreadPriority(TH_SELF_ID, thstatus.current_priority);
    }
    0
}

// --- module lifecycle (sdd_main.c) ---

#[inline(never)]
fn parse_thpri(argc: i32, argv: *mut u8) -> (i32, i32) {
    let mut pri_main = 24;
    let mut pri_cb = 24;
    unsafe {
        let mut i = 1;
        while i < argc {
            let arg = *(argv as *const *const u8).add(i as usize);
            if !arg.is_null() {
                let mut ok = true;
                let mut k = 0;
                while k < 6 {
                    if *arg.add(k) != b"thpri="[k] {
                        ok = false;
                        break;
                    }
                    k += 1;
                }
                if ok {
                    let mut p = arg.add(6);
                    let mut v: i32 = 0;
                    let mut any = false;
                    while *p >= b'0' && *p <= b'9' {
                        v = v * 10 + (*p - b'0') as i32;
                        p = p.add(1);
                        any = true;
                    }
                    if any {
                        if (v as u32).wrapping_sub(9) >= 0x73 {
                            v = 24;
                        }
                        pri_main = v;
                        if *p == b',' && *p.add(1) >= b'0' && *p.add(1) <= b'9' {
                            let mut v2: i32 = 0;
                            let mut q = p.add(1);
                            while *q >= b'0' && *q <= b'9' {
                                v2 = v2 * 10 + (*q - b'0') as i32;
                                q = q.add(1);
                            }
                            if (v2 as u32).wrapping_sub(9) >= 0x73 {
                                v2 = 24;
                            }
                            pri_cb = v2;
                        }
                        if pri_cb < pri_main {
                            pri_cb = pri_main;
                        }
                    }
                }
            }
            i += 1;
        }
    }
    (pri_main, pri_cb)
}

#[inline(never)]
fn module_start(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        (*d).ee_cb.initial_priority_cb = 24;
        let (pri_main, pri_cb) = parse_thpri(argc, argv);
        (*d).ee_cb.initial_priority_cb = pri_cb;
        (*d).info.thid_main = 0;
        (*d).ee_cb.thid_cb = 0;
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: sce_sdr_loop as *const c_void,
            stack_size: 4096,
            priority: pri_main as u32,
        };
        (*d).info.thid_main = CreateThread(&param as *const IopThread as *mut c_void);
        if (*d).info.thid_main <= 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(
            (*d).info.thid_main,
            core::ptr::addr_of_mut!((*d).info) as *mut c_void,
        );
        MODULE_REMOVABLE_END
    }
}

#[inline(never)]
fn module_stop() -> i32 {
    unsafe {
        let d = inner();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let code = ReleaseLibraryEntries(exp_ptr());
        CpuResumeIntr(state);
        if code != 0 {
            return MODULE_REMOVABLE_END;
        }
        sceSdSetTransIntrHandler(0, None, core::ptr::null_mut());
        sceSdSetTransIntrHandler(1, None, core::ptr::null_mut());
        sceSdSetSpu2IntrHandler(None, core::ptr::null_mut());
        if (*d).ee_cb.thid_cb > 0 {
            TerminateThread((*d).ee_cb.thid_cb);
            DeleteThread((*d).ee_cb.thid_cb);
            (*d).ee_cb.thid_cb = 0;
        }
        if (*d).info.thid_main > 0 {
            sceSifRemoveRpc(rpc_sd_ptr(), rpc_qd_ptr());
            sceSifRemoveRpcQueue(rpc_qd_ptr());
            TerminateThread((*d).info.thid_main);
            DeleteThread((*d).info.thid_main);
            (*d).info.thid_main = 0;
        }
        Kprintf(b" sdrdrv: unloaded! \n\x00".as_ptr());
    }
    MODULE_NO_RESIDENT_END
}

extern "C" {
    /// `sdrdrv` v1.1 export table (defined in asm below).
    static _exp_sdrdrv: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_sdrdrv))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if argc >= 0 {
        unsafe {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let code = RegisterLibraryEntries(exp_ptr());
            CpuResumeIntr(state);
            if code != 0 {
                return MODULE_NO_RESIDENT_END;
            }
        }
        module_start(argc, argv)
    } else {
        module_stop()
    }
}

// sdrdrv v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sdrdrv\n",
    "_exp_sdrdrv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sdrdrv\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceSdrChangeThreadPriority\n",
    ".word sceSdrSetUserCommandFunction\n",
    ".word 0\n",
);
