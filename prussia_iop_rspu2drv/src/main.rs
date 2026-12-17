//! Rust IOP rspu2drv (SPU2 RPC driver, ps2sdk `iop/sound/rspu2drv`).
//!
//! Ported from `rsd_main.c`, `rsd_cb.c` and `rsd_com.c` (AFL 2.0,
//! ps2dev). The module is an RPC server (`sce_SPU_DEV`) that exposes the
//! SPU2 library to the EE and drives the streaming engine; a second
//! thread (`sce_SPUST_CB`) reports streaming callbacks back to the EE.
//!
//! Port status: the SPU2 half of the dispatcher (`0x00xx`, `0x01xx`,
//! `0x10xx`, `0x6xxx`, `0x7xxx`, `0x8xxx`, `0xE621`) is complete, and the
//! `0x40xx` sequencer commands are thin wrappers around
//! `prussia_iop_libsnd2` (`Ss*`).

#![no_std]
#![no_main]
#![allow(non_snake_case)]
// The RPC/streaming state lives in mutable statics by design (upstream
// globals reached from interrupt callbacks); accessor discipline is the
// same as in prussia_iop_libspu2.
#![allow(static_mut_refs)]

extern crate panic_halt;

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    CpuEnableIntr, CreateThread, EnableIntr, FlushDcache, GetThreadId, QueryBootMode, SleepThread,
    StartThread, iWakeupThread,
};
use prussia_iop_kernel::thread::{IopThread, TH_C};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};
use prussia_iop_rt::imports::{
    sceSifBindRpc, sceSifCallRpc, sceSifCheckInit, sceSifInit, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRpcLoop, sceSifSetRpcQueue, SifRpcClientData, SifRpcDataQueue, SifRpcFunc,
    SifRpcServerData,
};

use prussia_iop_libspu2 as spu2;
use prussia_iop_libsnd2 as snd;
use prussia_iop_libspu2::state::{
    SpuCommonAttr, SpuReverbAttr, SpuStEnv, SpuVoiceAttr,
};

irx_id!("rspu2_driver", 1, 3);

const SCE_SPU_DEV: i32 = 0x8000_0601u32 as i32;
#[allow(dead_code)]
const SCE_SPUST_DEV: i32 = 0x8000_0602u32 as i32;
const SCE_SPUST_CB: i32 = 0x8000_0603u32 as i32;

const IOP_IRQ_DMA_SPU: i32 = 0x24;
const IOP_IRQ_DMA_SPU2: i32 = 0x28;
const IOP_IRQ_SPU: i32 = 9;

/// `SpuEECBData` (`rs_i.h`).
#[repr(C)]
struct SpuEECBData {
    mode: i32,
    voice_bit: i32,
    status: i32,
    opt: i32,
}

// ---- shared state (upstream globals of rsd_com.c/rsd_cb.c)

/// All mutable rspu2drv globals, reached through [`state`]: one BSS
/// struct keeps srxfixup's HI16/LO16 pairing intact.
struct State {
    ret: i32,
    multi_voice_num: i32,
    auto_dma_intr_count: i32,
    auto_dma_in_processing: i32,
    st_ptr: *mut SpuStEnv,
    st_thid: i32,
    #[allow(dead_code)] // used by the pending libsnd2 dispatcher
    seq_table: [u8; 3520],
    s_attr: SpuVoiceAttr,
    c_attr: SpuCommonAttr,
    spu_malloc_rec: [u8; 1032],
    r_attr: SpuReverbAttr,
    rpc_arg: [i32; 384],
    status: [u8; 24],
    st_buff: SpuStEnv,
    auto_dma_buf: *mut u8,
    auto_dma_buf_size: i32,
    ee_cb_data: SpuEECBData,
    cd: SifRpcClientData,
}

static mut STATE: State = State {
    ret: 0,
    multi_voice_num: 0,
    auto_dma_intr_count: 0,
    auto_dma_in_processing: 0,
    st_ptr: core::ptr::null_mut(),
    st_thid: 0,
    seq_table: [0; 3520],
    s_attr: unsafe { core::mem::zeroed() },
    c_attr: unsafe { core::mem::zeroed() },
    spu_malloc_rec: [0; 1032],
    r_attr: unsafe { core::mem::zeroed() },
    rpc_arg: [0; 384],
    status: [0; 24],
    st_buff: unsafe { core::mem::zeroed() },
    auto_dma_buf: core::ptr::null_mut(),
    auto_dma_buf_size: 0,
    ee_cb_data: SpuEECBData {
        mode: 0,
        voice_bit: 0,
        status: 0,
        opt: 0,
    },
    cd: unsafe { core::mem::zeroed() },
};

/// Mutable access to the driver globals.
#[inline(never)]
fn state() -> &'static mut State {
    unsafe { &mut *core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

#[inline(always)]
fn auto_dma_intr_count() -> i32 {
    unsafe { core::ptr::read_volatile(core::ptr::addr_of!(state().auto_dma_intr_count)) }
}

#[inline(always)]
fn set_auto_dma_intr_count(v: i32) {
    unsafe { core::ptr::write_volatile(core::ptr::addr_of_mut!(state().auto_dma_intr_count), v) }
}

/// `_start` (`rsd_main.c`), adapted to the Prussia IOP runtime entry.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let _ = FlushDcache();
        let boot_mode = QueryBootMode(3);
        if !boot_mode.is_null() && (*boot_mode.add(1) & 2) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let _ = CpuEnableIntr();
        let param = IopThread {
            attr: TH_C,
            option: 0,
            func: create_th as *const c_void,
            stack_size: 1024,
            priority: 32,
        };
        let th = CreateThread(&param as *const IopThread as *mut c_void);
        if th <= 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(th, core::ptr::null_mut());
        MODULE_RESIDENT_END
    }
}

/// `create_th` (`rsd_main.c`).
extern "C" fn create_th(_userdata: *mut c_void) {
    unsafe {
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        sceSifInitRpc(0);
        let param = IopThread {
            attr: TH_C,
            option: 0,
            func: sce_spu2_loop as *const c_void,
            stack_size: 4096,
            priority: 34,
        };
        let th = CreateThread(&param as *const IopThread as *mut c_void);
        StartThread(th, core::ptr::null_mut());
        let _ = SleepThread();
    }
}

/// `sce_spu2_loop` (`rsd_com.c`): register the SPU2 RPC server and run
/// its dispatch loop.
extern "C" fn sce_spu2_loop(_userdata: *mut c_void) {
    unsafe {
        let mut qd: SifRpcDataQueue = core::mem::zeroed();
        let mut sd: SifRpcServerData = core::mem::zeroed();

        let _ = CpuEnableIntr();
        let _ = EnableIntr(IOP_IRQ_DMA_SPU);
        let _ = EnableIntr(IOP_IRQ_DMA_SPU2);
        let _ = EnableIntr(IOP_IRQ_SPU);
        sceSifSetRpcQueue(&mut qd, GetThreadId());
        let f: SifRpcFunc = spu_func;
        sceSifRegisterRpc(
            &mut sd,
            SCE_SPU_DEV,
            f,
            state().rpc_arg.as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            &mut qd,
        );
        sceSifRpcLoop(&mut qd);
    }
}

/// `AutoDmaStatusCB` (`rsd_com.c`).
extern "C" fn AutoDmaStatusCB() {
    let count = auto_dma_intr_count();
    if count < 4 && count >= 0 {
        set_auto_dma_intr_count(count + 1);
    }
}

/// `AutoDmaWaitForCompletion` (`rsd_com.c`).
unsafe fn AutoDmaWaitForCompletion(played_size: u32, mut start_wait_count: i32) -> i32 {
    while start_wait_count <= 949999 {
        let v3 = spu2::spu::_spu_AutoDMAGetStatus() as u32;
        let v4 = if ((v3 >> 24) & 0xFF) == 1 {
            (v3 & 0xFFFF_FF)
                .wrapping_sub(state().auto_dma_buf as u32)
                .wrapping_sub((state().auto_dma_buf_size / 2) as u32)
        } else {
            (v3 & 0xFFFF_FF).wrapping_sub(state().auto_dma_buf as u32)
        };
        if v4 >= played_size {
            break;
        }
        start_wait_count = core::hint::black_box(start_wait_count + 1);
    }
    start_wait_count
}

/// `spuFunc` (`rsd_com.c`): the RPC dispatcher.
extern "C" fn spu_func(command: i32, data: *mut c_void, size: i32) -> *mut c_void {
    unsafe {
        let _ = size;
        let d32 = data as *mut u32;
        let d16 = data as *mut u16;
        let d8 = data as *mut u8;

        match command as u32 {
            0x0001 => spu2::s_i::SpuInit(),
            0x0002 => state().ret = spu2::s_i::SpuSetCore(*d32.add(1)) as i32,
            0x0005 => spu2::s_sk::SpuSetKey(*d32.add(1) as i32, *d32.add(2)),
            0x0006 => state().ret = spu2::voice_set::SpuSetReverb(*d32.add(1) as i32),
            0x0007 => state().ret = spu2::reverb::SpuClearReverbWorkArea(*d32.add(1) as i32),
            0x0008 => spu2::s_i::SpuSetReverbEndAddr(*d32.add(1)),
            0x000A => spu2::voice_set::SpuSetReverbModeDepth(*d16.add(2) as i16, *d16.add(4) as i16),
            0x000B => state().ret = spu2::voice_set::SpuSetReverbVoice(*d32.add(1) as i32, *d32.add(2)) as i32,
            0x000C => state().ret = spu2::s_si::SpuSetIRQ(*d32.add(1) as i32),
            0x000D => state().ret = spu2::s_sia::SpuSetIRQAddr(*d32.add(1)) as i32,
            0x000E => state().ret = spu2::voice_set::SpuSetTransferMode(*d32.add(1) as i32),
            0x0010 => state().ret = spu2::voice_set::SpuSetTransferStartAddr(*d32.add(1)) as i32,
            0x0011 => {
                state().ret = spu2::misc::SpuWrite(*(data as *mut *mut u8).add(1), *d32.add(2)) as i32
            }
            0x0012 => state().ret = spu2::s_w0::SpuWrite0(*d32.add(1)) as i32,
            0x0013 => state().ret = spu2::misc::SpuIsTransferCompleted(*d32.add(1) as i32),
            0x0017 => state().ret = spu2::s_i::SpuGetReverbEndAddr() as i32,
            0x0018 => {
                state().ret = spu2::misc::SpuWritePartly(*(data as *mut *mut u8).add(1), *d32.add(2)) as i32
            }
            0x0019 => spu2::misc::SpuInitHot(),
            0x001A => {
                state().ret = spu2::reverb::SpuIsReverbWorkAreaReserved(*d32.add(1) as i32)
            }
            0x001B => state().ret = spu2::memory::SpuMallocWithStartAddr(*d32.add(1), *d32.add(2) as i32),
            0x001C => state().ret = spu2::misc::SpuRead(*(data as *mut *mut u8).add(1), *d32.add(2)) as i32,
            0x001D => {
                state().ret = spu2::misc::SpuReadDecodedData(
                    *(data as *mut *mut spu2::misc::SpuDecodedData).add(1),
                    *d32.add(2) as i32,
                )
            }
            0x001E => state().ret = spu2::reverb::SpuReserveReverbWorkArea(*d32.add(1) as i32),
            0x0020 => state().ret = spu2::misc::SpuSetMute(*d32.add(1) as i32),
            0x0021 => state().ret = spu2::voice_set::SpuSetNoiseClock(*d32.add(1) as i32),
            0x0022 => state().ret = spu2::voice_set::SpuSetNoiseVoice(*d32.add(1) as i32, *d32.add(2)) as i32,
            0x0023 => {
                state().ret = spu2::voice_set::SpuSetPitchLFOVoice(*d32.add(1) as i32, *d32.add(2)) as i32
            }
            0x0024 => state().ret = spu2::st::SpuStGetStatus(),
            0x0025 => state().ret = spu2::st::SpuStGetVoiceStatus() as i32,
            0x0100 => {
                state().ret = spu2::memory::SpuInitMalloc(*d32.add(1) as i32, state().spu_malloc_rec.as_mut_ptr())
            }
            0x0101 => state().ret = spu2::memory::SpuMalloc(*d32.add(1) as i32),
            0x0200 => {
                state().st_ptr = spu2::st::SpuStInit(*d32.add(1) as i32);
                state().ret = core::ptr::addr_of_mut!(state().st_buff) as i32;
                let _ = spu2::st::SpuStSetPreparationFinishedCallback(Some(
                    spustCB_preparation_finished,
                ));
                let _ = spu2::st::SpuStSetTransferFinishedCallback(Some(
                    spustCB_transfer_finished,
                ));
                let _ =
                    spu2::st::SpuStSetStreamFinishedCallback(Some(spustCB_stream_finished));
            }
            0x0201 => state().ret = spu2::st::SpuStQuit(),
            0x0202 => {
                core::ptr::copy_nonoverlapping(core::ptr::addr_of!(state().st_buff), state().st_ptr, 1);
                state().ret = spu2::st::SpuStTransfer(*d32.add(1) as i32, *d32.add(2));
            }
            0x0203 => state().ret = spu2::st::SpuStSetCore(*d32.add(1)) as i32,
            0x100C => state().ret = spu2::voice_get::SpuGetIRQAddr() as i32,
            0x1010 => state().ret = spu2::s_f::SpuFlush(*d32.add(1)) as i32,
            0x1011 => spu2::memory::SpuFree(*d32.add(1)),
            0x1013 => state().ret = spu2::voice_get::SpuGetIRQ(),
            0x1014 => state().ret = spu2::voice_get::SpuGetMute(),
            0x1015 => state().ret = spu2::voice_get::SpuGetNoiseClock(),
            0x1016 => state().ret = spu2::voice_get::SpuGetNoiseVoice() as i32,
            0x1017 => state().ret = spu2::voice_get::SpuGetPitchLFOVoice() as i32,
            0x1018 => state().ret = spu2::voice_get::SpuGetReverb(),
            0x1019 => state().ret = spu2::voice_get::SpuGetReverbVoice() as i32,
            0x101A => state().ret = spu2::voice_get::SpuGetTransferMode(),
            0x101B => state().ret = spu2::voice_get::SpuGetTransferStartAddr() as i32,
            0x101C => state().ret = spu2::voice_get::SpuGetKeyStatus(*d32.add(1)),
            0x1020 => {
                if state().auto_dma_in_processing != 0 {
                    state().ret = 0;
                } else {
                    spu2::s_stc::SpuAutoDMASetCallback(Some(AutoDmaStatusCB));
                    state().auto_dma_buf = *(data as *mut *mut u8).add(1);
                    state().auto_dma_buf_size = *d32.add(2) as i32;
                    let v7 = state().auto_dma_buf.add(0x3000) as *mut u32;
                    core::ptr::write_bytes(state().auto_dma_buf, 0, 0x3000usize);
                    let mut ii = 0;
                    while ii < 512 {
                        let mut jj = 0;
                        while jj < 128 {
                            *v7.add(jj) = *v7.add(jj) / 512 * (jj + ii) as u32;
                            jj += 1;
                        }
                        let mut kk = 0;
                        while kk < 128 {
                            *v7.add(kk) = *v7.add(kk) / 512 * (kk + ii) as u32;
                            kk += 1;
                        }
                        ii += 128;
                    }
                    set_auto_dma_intr_count(10);
                    state().ret = spu2::misc::SpuAutoDMAWrite(
                        *(data as *mut *mut u8).add(1),
                        *d32.add(2),
                        *d32.add(3),
                        core::ptr::null_mut(),
                    ) as i32;
                    state().auto_dma_in_processing = 1;
                }
            }
            0x1021 => {
                if state().auto_dma_in_processing != 0 {
                    let v11 = spu2::spu::_spu_AutoDMAGetStatus();
                    let mut v5: i32 = if v11 >> 24 == 1 {
                        ((v11 as u32 & 0xFFFF_FF)
                            .wrapping_sub(state().auto_dma_buf as u32)
                            .wrapping_sub((state().auto_dma_buf_size / 2) as u32)) as i32
                    } else {
                        ((v11 as u32 & 0xFFFF_FF).wrapping_sub(state().auto_dma_buf as u32)) as i32
                    };
                    let v19: i32;
                    let v20: i32;
                    let sizea: u32;
                    let mut n: i32;
                    let v3: *mut u32;
                    let v4: *mut c_void;

                    if v5 >= 0x6000 {
                        while v5 <= 0xefff {
                            v5 = spu2::spu::_spu_AutoDMAGetStatus();
                            if v5 >> 24 == 1 {
                                v5 = ((v5 as u32 & 0xFFFF_FF)
                                    .wrapping_sub(state().auto_dma_buf as u32)
                                    .wrapping_sub((state().auto_dma_buf_size / 2) as u32))
                                    as i32;
                            } else {
                                v5 = ((v5 as u32 & 0xFFFF_FF)
                                    .wrapping_sub(state().auto_dma_buf as u32))
                                    as i32;
                            }
                        }
                        v19 = 0;
                        v20 = 0x1c00;
                        sizea = 0x2000;
                        set_auto_dma_intr_count(0);
                        if v11 >> 24 == 1 {
                            v3 = state().auto_dma_buf as *mut u32;
                            v4 = state().auto_dma_buf.add((state().auto_dma_buf_size / 2) as usize)
                                as *mut c_void;
                        } else {
                            v3 = state().auto_dma_buf.add((state().auto_dma_buf_size / 2) as usize)
                                as *mut u32;
                            v4 = state().auto_dma_buf as *mut c_void;
                        }
                    } else {
                        let div = (v5 + 1023) / 1024;
                        v19 = div << 10;
                        v20 = 0x2000
                            - ((v19 + (if (div & 0x200000) != 0 { 0x3FF } else { 0 })) >> 10
                                << 7);
                        sizea = 0;
                        set_auto_dma_intr_count(0);
                        if v11 >> 24 == 1 {
                            v3 = state().auto_dma_buf.add((state().auto_dma_buf_size / 2) as usize)
                                as *mut u32;
                            v4 = state().auto_dma_buf as *mut c_void;
                        } else {
                            v3 = state().auto_dma_buf as *mut u32;
                            v4 = state().auto_dma_buf.add((state().auto_dma_buf_size / 2) as usize)
                                as *mut c_void;
                        }
                    }
                    let v12 = v3.add((v19 / 4) as usize);
                    let mut j = 0;
                    while j < v20 {
                        let mut k = 0;
                        while k < 128 {
                            let val = *v12.add(k as usize);
                            if v20 != 0 && !(v20 == -1 && val == 0x8000_0000) {
                                *v12.add(k as usize) =
                                    (val / v20 as u32).wrapping_mul((v20 - k - j) as u32);
                            }
                            k += 1;
                        }
                        let mut m = 0;
                        while m < 128 {
                            let val = *v12.add(m as usize);
                            if v20 != 0 && !(v20 == -1 && val == 0x8000_0000) {
                                *v12.add(m as usize) =
                                    (val / v20 as u32).wrapping_mul((v20 - m - j) as u32);
                            }
                            m += 1;
                        }
                        j += 128;
                    }
                    if sizea != 0 {
                        core::ptr::write_bytes(v12, 0, sizea as usize);
                    }
                    if v5 >= 0x6000 {
                        n = 0;
                        while auto_dma_intr_count() <= 0 && n <= 949999 {
                            n = core::hint::black_box(n + 1);
                        }
                        core::ptr::write_bytes(v4 as *mut u8, 0, (state().auto_dma_buf_size / 2) as usize);
                        while auto_dma_intr_count() < 2 && n <= 949999 {
                            n = core::hint::black_box(n + 1);
                        }
                    } else {
                        n = AutoDmaWaitForCompletion(0xF000, 0);
                        core::ptr::write_bytes(v4 as *mut u8, 0, (state().auto_dma_buf_size / 2) as usize);
                        while auto_dma_intr_count() <= 0 && n <= 949999 {
                            n = core::hint::black_box(n + 1);
                        }
                    }
                    core::ptr::write_bytes(v3, 0, (state().auto_dma_buf_size / 2) as usize);
                    AutoDmaWaitForCompletion(0x4001u32.wrapping_sub(sizea), n);
                    spu2::misc::SpuAutoDMAStop();
                    state().auto_dma_in_processing = 0;
                }
            }
            0x1022 => state().ret = spu2::spu::_spu_AutoDMAGetStatus(),
            0x1023 => spu2::voice_set::SpuSetAutoDMAAttr(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
                *d16.add(8) as i16,
            ),
            0x1024 => spu2::voice_set::SpuSetSerialInAttr(*d16.add(2) as i16, *d16.add(4) as i16),
            0x1030 => state().multi_voice_num = *d32.add(1) as i32,
            0x1031 => spu2::misc::SpuSetDigitalOut(*d32.add(1) as i32),
            // 0x4001..=0x4070: libsnd2 sequencer commands.
            0x4001 => state().ret = snd::vm::SsBlockVoiceAllocation() as i32,
            0x4002 => snd::api::SsEnd(),
            0x4003 => snd::api::SsChannelMute(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d32.add(3) as i32,
            ),
            0x4004 => {
                state().ret = snd::q_keyon::SsGetActualProgFromProg(
                    *d16.add(2) as i16,
                    *d16.add(4) as i16,
                ) as i32
            }
            0x4005 => {
                state().ret =
                    snd::api::SsGetChannelMute(*d16.add(2) as i16, *d16.add(4) as i16)
            }
            0x4006 => {
                state().ret =
                    snd::api::SsGetCurrentPoint(*d16.add(2) as i16, *d16.add(4) as i16) as i32
            }
            0x4007 => state().ret = snd::api::SsGetVoiceMask() as i32,
            0x4008 => snd::ss_init::SsInit(),
            0x4009 => {
                state().ret = snd::api::SsIsEos(*d16.add(2) as i16, *d16.add(4) as i16) as i32
            }
            0x400A => {
                snd::vm::SsAllocateVoices(*d8.add(4), *d8.add(8));
            }
            0x4010 => snd::ss_init::SsPitchCorrect(*d16.add(2) as i16),
            0x4011 => {
                state().ret = snd::pitch::SsPitchFromNote(
                    *d16.add(2) as i16,
                    *d16.add(4) as i16,
                    *d8.add(12),
                    *d8.add(16),
                ) as u16 as i32
            }
            0x4012 => snd::api::SsPlayBack(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
            ),
            0x4013 => snd::q_keyon::SsQueueKeyOn(*d32.add(1) as i32),
            0x4014 => snd::q_keyon::SsQueueReverb(*d32.add(1) as i32, *d32.add(2) as i32),
            0x4015 => snd::api::SsQuit(),
            0x4017 => snd::api::SsSetTableSize(
                state().seq_table.as_mut_ptr() as *mut i8,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
            ),
            0x4018 => snd::snd::SsSetTickMode(*d32.add(1) as i32),
            0x4019 => snd::open::SsSepClose(*d16.add(2) as i16),
            0x4020 => {
                state().ret = snd::open::SsSepOpen(
                    d32.add(1),
                    *d16.add(4) as i16,
                    *d16.add(6) as i16,
                ) as i32
            }
            0x4021 => snd::playback::SsSepPause(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4022 => snd::api::SsSepPlay(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d8.add(12) as i8,
                *d16.add(8) as i16,
            ),
            0x4023 => snd::playback::SsSepReplay(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4024 => snd::playback::SsSepSetAccelerando(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d32.add(3) as i32,
                *d32.add(4) as i32,
            ),
            0x4025 => snd::playback::SsSepSetCrescendo(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
                *d32.add(4) as i32,
            ),
            0x4026 => snd::playback::SsSepSetDecrescendo(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
                *d32.add(4) as i32,
            ),
            0x4027 => snd::playback::SsSepSetRitardando(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d32.add(3) as i32,
                *d32.add(4) as i32,
            ),
            0x4028 => snd::api::SsSepSetVol(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
                *d16.add(8) as i16,
            ),
            0x4029 => snd::playback::SsSepStop(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4030 => snd::api::SsSeqGetVol(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                d16.add(6) as *mut i16,
                d16.add(8) as *mut i16,
            ),
            0x4031 => {
                state().ret = snd::open::SsSeqOpen(d32.add(1), *d16.add(4) as i16) as i32
            }
            0x4032 => snd::playback::SsSeqPause(*d16.add(2) as i16),
            0x4033 => snd::api::SsSeqPlayPtoP(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *(data as *mut *mut u8).add(3),
                *(data as *mut *mut u8).add(4),
                *d8.add(20) as i8,
                *d16.add(12) as i16,
            ),
            0x4034 => snd::playback::SsSeqReplay(*d16.add(2) as i16),
            0x4035 => snd::playback::SsSeqSetAccelerando(
                *d16.add(2) as i16,
                *d32.add(2) as i32,
                *d32.add(3) as i32,
            ),
            0x4036 => snd::playback::SsSeqSetCrescendo(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d32.add(3) as i32,
            ),
            0x4037 => snd::playback::SsSeqSetDecrescendo(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d32.add(3) as i32,
            ),
            0x4038 => snd::playback::SsSeqSetRitardando(
                *d16.add(2) as i16,
                *d32.add(2) as i32,
                *d32.add(3) as i32,
            ),
            0x4039 => snd::api::SsSeqSetNext(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4040 => snd::playback::SsSeqCalledTbyT(),
            0x4041 => snd::open::SsSeqClose(*d16.add(2) as i16),
            0x4042 => snd::api::SsSeqPlay(
                *d16.add(2) as i16,
                *d8.add(8) as i8,
                *d16.add(6) as i16,
            ),
            0x4043 => snd::api::SsSeqSetVol(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
            ),
            0x4044 => {
                snd::ssp::SsSeqSkip(
                    *d16.add(2) as i16,
                    *d16.add(4) as i16,
                    *d8.add(12) as i8,
                    *d16.add(8) as i16,
                );
            }
            0x4045 => snd::playback::SsSeqStop(*d16.add(2) as i16),
            0x4046 => snd::vm_api::SsSetAutoKeyOffMode(*d16.add(2) as i16),
            0x4047 => {
                snd::api::SsSetCurrentPoint(
                    *d16.add(2) as i16,
                    *d16.add(4) as i16,
                    *(data as *mut *mut u8).add(3),
                );
            }
            0x4048 => snd::api::SsSetLoop(*d16.add(2) as i16, *d16.add(4) as i16, *d16.add(6) as i16),
            0x4049 => snd::vm_api::SsSetMono(),
            0x404A => snd::api::SsSetMVol(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4050 => snd::api::SsSetNext(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
                *d16.add(8) as i16,
            ),
            0x4051 => state().ret = snd::vm_api::SsSetReservedVoice(*d8.add(4) as i8) as i32,
            0x4052 => snd::vm_api::SsSetStereo(),
            0x4053 => snd::snd::SsSetTempo(
                *d16.add(2) as i16,
                *d16.add(4) as i16,
                *d16.add(6) as i16,
            ),
            0x4054 => snd::api::SsSetVoiceMask(*d32.add(1)),
            0x4055 => snd::ssstart::SsStart(),
            0x4056 => snd::ssstart::SsStart2(),
            0x4057 => state().ret = snd::vm::SsUnBlockVoiceAllocation() as i32,
            0x4058 => snd::vm_api::SsUtFlush(),
            0x4059 => state().ret = snd::vm_api::SsUtGetVagAddr(*d16.add(2) as i16, *d16.add(4) as i16),
            0x4060 => {
                state().ret = snd::vm_api::SsUtGetVagAddrFromTone(
                    *d16.add(2) as i16,
                    *d16.add(4) as i16,
                    *d16.add(6) as i16,
                ) as i32
            }
            0x4061 => state().ret = snd::vm_api::SsUtGetVBaddrInSB(*d16.add(2) as i16) as i32,
            0x4062 => snd::vm_api::SsVabClose(*d16.add(2) as i16),
            0x4063 => {
                state().ret =
                    snd::vab::SsVabOpenHead(*(data as *mut *mut u8).add(1), *d16.add(4) as i16)
                        as i32
            }
            0x4064 => {
                state().ret = snd::vab::SsVabTransBodyPartly(
                    *(data as *mut *mut u8).add(1),
                    *d32.add(2),
                    *d16.add(6) as i16,
                ) as i32
            }
            0x4065 => state().ret = snd::vm_api::SsVabTransCompleted(*d16.add(2) as i16) as i32,
            0x4066 => {
                snd::vm_api::SsVabTransBody(*(data as *mut *mut u8).add(1), *d16.add(4) as i16);
            }
            0x4067 => {
                state().ret = snd::q_keyon::SsVoiceCheck(
                    *d32.add(1) as i32,
                    *d32.add(2) as i32,
                    *d16.add(6) as i16,
                ) as i32
            }
            0x4068 => state().ret = snd::api::SsVoKeyOff(*d32.add(1) as i32, *d32.add(2) as i32),
            0x4069 => {
                state().ret = snd::api::SsVoKeyOn(
                    *d32.add(1) as i32,
                    *d32.add(2) as i32,
                    *d16.add(6),
                    *d16.add(8),
                )
            }
            0x4070 => {
                state().ret = snd::vab::SsVabOpenHeadSticky(
                    *(data as *mut *mut u8).add(1),
                    *d16.add(4) as i16,
                    *d32.add(3),
                ) as i32
            }
            0x6128 => {
                spu2::attr_get::SpuGetCommonAttr(core::ptr::addr_of_mut!(state().c_attr));
                return core::ptr::addr_of_mut!(state().c_attr) as *mut c_void;
            }
            0x6240 => {
                state().s_attr.voice = *d32.add(2);
                spu2::attr_get::SpuGetVoiceAttr(core::ptr::addr_of_mut!(state().s_attr));
                return core::ptr::addr_of_mut!(state().s_attr) as *mut c_void;
            }
            0x6314 => {
                spu2::voice_get::SpuGetReverbModeParam(core::ptr::addr_of_mut!(state().r_attr));
                return core::ptr::addr_of_mut!(state().r_attr) as *mut c_void;
            }
            0x6418 => {
                spu2::voice_get::SpuGetAllKeysStatus(state().status.as_mut_ptr());
                return state().status.as_mut_ptr() as *mut c_void;
            }
            0x7128 => spu2::common_set::SpuSetCommonAttr(data as *mut SpuCommonAttr),
            0x7240 => spu2::attr_set::SpuSetVoiceAttr(data as *mut SpuVoiceAttr),
            0x7314 => {
                let _ = spu2::reverb::SpuSetReverbModeParam(data as *mut SpuReverbAttr);
            }
            0x7440 => spu2::attr_set::SpuSetKeyOnWithAttr(data as *mut SpuVoiceAttr),
            0x7508 => spu2::misc::SpuSetEnv(data as *const spu2::misc::SpuEnv),
            0x7600 => {
                let mut i = 0;
                while i < state().multi_voice_num {
                    spu2::attr_set::SpuSetVoiceAttr((data as *mut SpuVoiceAttr).add(i as usize));
                    i += 1;
                }
            }
            0x8100 => {
                let _ = spu2::s_stc::SpuSetTransferCallback(Some(DMA1CallBackProc));
            }
            0x8200 => {
                let _ = spu2::s_sic::SpuSetIRQCallback(Some(IRQCallBackProc));
            }
            0x8600 => {
                let _ = spu2::s_stc::SpuAutoDMASetCallback(Some(DMA0CallBackProc));
            }
            0xE621 => {
                let param = IopThread {
                    attr: TH_C,
                    option: 0,
                    func: sce_spust_loop as *const c_void,
                    stack_size: 4096,
                    priority: 34,
                };
                state().st_thid = CreateThread(&param as *const IopThread as *mut c_void);
                StartThread(state().st_thid, core::ptr::null_mut());
            }
            _ => {}
        }
        core::ptr::addr_of_mut!(state().ret) as *mut c_void
    }
}

// ---- rsd_cb.c

/// `sceSifCmdLoop2` (`rsd_cb.c`): forward streaming callbacks to the EE.
extern "C" fn sceSifCmdLoop2() {
    unsafe {
        loop {
            if state().ee_cb_data.mode != 0 {
                let send = core::ptr::addr_of!(state().ee_cb_data) as *const c_void;
                let _ = sceSifCallRpc(
                    core::ptr::addr_of_mut!(state().cd),
                    0,
                    0,
                    send,
                    16,
                    core::ptr::null_mut(),
                    0,
                    None,
                    core::ptr::null_mut(),
                );
                if state().ee_cb_data.mode < 4 {
                    // Upstream memcpy's unconditionally; gStPtr is set by
                    // command 0x0200 before callbacks can fire, the null
                    // check only avoids Rust UB.
                    if !state().st_ptr.is_null() {
                        core::ptr::copy_nonoverlapping(
                            core::ptr::addr_of!(state().st_buff),
                            state().st_ptr,
                            1,
                        );
                    }
                }
                state().ee_cb_data.mode = 0;
            }
            let _ = SleepThread();
        }
    }
}

/// `DMA0CallBackProc`.
extern "C" fn DMA0CallBackProc() {
    unsafe {
        state().ee_cb_data.mode = 4;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `DMA1CallBackProc`.
extern "C" fn DMA1CallBackProc() {
    unsafe {
        state().ee_cb_data.mode = 5;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `IRQCallBackProc`.
extern "C" fn IRQCallBackProc() {
    unsafe {
        state().ee_cb_data.mode = 6;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `spustCB_preparation_finished`.
extern "C" fn spustCB_preparation_finished(voice_bit: u32, p_status: i32) {
    unsafe {
        state().ee_cb_data.mode = 1;
        state().ee_cb_data.voice_bit = voice_bit as i32;
        state().ee_cb_data.status = p_status;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `spustCB_transfer_finished`.
extern "C" fn spustCB_transfer_finished(voice_bit: u32, t_status: i32) {
    unsafe {
        state().ee_cb_data.mode = 2;
        state().ee_cb_data.voice_bit = voice_bit as i32;
        state().ee_cb_data.status = t_status;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `spustCB_stream_finished`.
extern "C" fn spustCB_stream_finished(voice_bit: u32, s_status: i32) {
    unsafe {
        state().ee_cb_data.mode = 3;
        state().ee_cb_data.voice_bit = voice_bit as i32;
        state().ee_cb_data.status = s_status;
        let _ = iWakeupThread(state().st_thid);
    }
}

/// `sce_spust_loop` (`rsd_cb.c`): bind the callback client and forward
/// events.
extern "C" fn sce_spust_loop(_userdata: *mut c_void) {
    unsafe {
        state().ee_cb_data.mode = 0;
        while sceSifBindRpc(core::ptr::addr_of_mut!(state().cd), SCE_SPUST_CB, 0) >= 0 {
            let mut i = 0;
            while i < 10000 {
                i = core::hint::black_box(i + 1);
            }
            if !(*core::ptr::addr_of!(state().cd)).server.is_null() {
                sceSifCmdLoop2();
            }
        }
        loop {}
    }
}

/// Thread entry type used by `CreateThread`.
type ThreadEntry = extern "C" fn(*mut c_void);
const _: ThreadEntry = create_th;
const _: ThreadEntry = sce_spu2_loop;
const _: ThreadEntry = sce_spust_loop;
