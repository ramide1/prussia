//! `freesd` IOP module (ps2sdk `iop/sound/libsd` port, v1.1
//! module id / libsd v1.4 library): the SPU2 hardware engine
//! behind the `sceSd*` library — voice/core parameter access,
//! DMA and IO voice/block transfers, batch processing, and the
//! reverb effect engine. Transliteration of freesd.c + voice.c
//! + block.c + batch.c + effect.c, plus the six Sony-libsd
//! v1.5 entries (`sceSdGetTransIntrHandlerArgument`,
//! `GetSpu2IntrHandlerArgument`, `StopTrans`,
//! `CleanEffectWorkArea`, `SetEffectMode`,
//! `SetEffectModeParams`) that `sdrdrv` links against
//! (documented extension of the ps2sdk export table).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o libsd.irx
//! target/iop/release/prussia_iop_libsd`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, DisableIntr, EnableIntr, FlushDcache, RegisterIntrHandler,
    ReleaseIntrHandler,
};
use prussia_iop_rt::imports::{
    sceSifDmaStat, sceSifSetDma, SdBatch, SdEffectAttr, SdIntrCallback, SdSpu2IntrHandler,
    SdTransIntrHandler, SifDmaTransfer,
};
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("freesd", 1, 1);

/// SPU2 register bases (spu2regs.h).
const SPU2_U16_BASE: usize = 0xBF90_0000;
/// U32 register base.
const SPU2_U32_BASE: usize = 0xBF80_0000;

/// IRQ numbers (upstream numeric literals).
const IRQ_DMA_SPU: i32 = 0x24;
/// DMA SPU2.
const IRQ_DMA_SPU2: i32 = 0x28;
/// SPU.
const IRQ_SPU: i32 = 0x9;

/// Core-attr bits.
const SD_SPU2_ON: u16 = 1 << 15;
/// Mute.
const SD_MUTE: u16 = 1 << 14;
/// Effects enable.
const SD_ENABLE_EFFECTS: u16 = 1 << 7;
/// EX input enable.
const SD_ENABLE_EX_INPUT: u16 = 1 << 0;
/// DMA IO mode bits.
const SD_DMA_IO: u16 = 1 << 4;
/// DMA write bits.
const SD_DMA_WRITE: u16 = 2 << 4;
/// DMA read bits.
const SD_DMA_READ: u16 = 3 << 4;
/// DMA busy mask.
const SD_DMA_IN_PROCESS: u16 = 3 << 4;
/// SD_CORE_DMA mask.
const SD_CORE_DMA: u16 = 3 << 4;
/// IO in-process bit (STATX).
const SD_IO_IN_PROCESS: u16 = 1 << 10;

/// Transfer modes.
const SD_TRANS_WRITE: u16 = 0;
/// READ.
const SD_TRANS_READ: u16 = 1;
/// STOP.
const SD_TRANS_STOP: u16 = 2;
/// WRITE_FROM.
const SD_TRANS_WRITE_FROM: u16 = 3;
/// LOOP (block).
const SD_TRANS_LOOP: u16 = 0x10;
/// IO mode.
const SD_TRANS_MODE_IO: u16 = 8;

/// Effect mode CLEAR flag.
const SD_EFFECT_MODE_CLEAR: i32 = 0x100;

/// Batch codes.
const SD_BATCH_SETPARAM: u16 = 0x1;
/// SETSWITCH.
const SD_BATCH_SETSWITCH: u16 = 0x2;
/// SETADDR.
const SD_BATCH_SETADDR: u16 = 0x3;
/// SETCORE.
const SD_BATCH_SETCORE: u16 = 0x4;
/// WRITEIOP.
const SD_BATCH_WRITEIOP: u16 = 0x5;
/// WRITEEE.
const SD_BATCH_WRITEEE: u16 = 0x6;
/// EERETURN.
const SD_BATCH_EERETURN: u16 = 0x7;
/// GETPARAM.
const SD_BATCH_GETPARAM: u16 = 0x11;
/// GETSWITCH.
const SD_BATCH_GETSWITCH: u16 = 0x12;
/// GETADDR.
const SD_BATCH_GETADDR: u16 = 0x13;
/// GETCORE.
const SD_BATCH_GETCORE: u16 = 0x14;

/// `IntrData` (freesd.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IntrData {
    /// Mode word.
    pub mode: u32,
    /// Handler argument.
    pub data: *mut c_void,
}

/// 16-byte aligned word (batch DMA scratch).
#[repr(C, align(16))]
struct AlignedU32(u32);

struct Inner {
    spdif_settings: u16,
    spu2_intr_data: *mut c_void,
    trans_handlers: [Option<SdTransIntrHandler>; 2],
    trans_callbacks: [Option<SdIntrCallback>; 2],
    spu2_handler: Option<SdSpu2IntrHandler>,
    spu2_callback: Option<SdIntrCallback>,
    trans_intr_data: [IntrData; 2],
    voice_trans_status: [u32; 2],
    voice_trans_complete: [u16; 2],
    voice_trans_io_mode: [u32; 2],
    block_trans_buff: [u32; 2],
    block_trans_addr: [u32; 2],
    block_trans_size: [u32; 2],
    effect_attr: [SdEffectAttr; 2],
    effect_addr: [u32; 2],
    batch_data: AlignedU32,
}

static mut DATA: Inner = Inner {
    spdif_settings: 0,
    spu2_intr_data: core::ptr::null_mut(),
    trans_handlers: [None, None],
    trans_callbacks: [None, None],
    spu2_handler: None,
    spu2_callback: None,
    trans_intr_data: [
        IntrData {
            mode: 0,
            data: core::ptr::null_mut(),
        },
        IntrData {
            mode: 1,
            data: core::ptr::null_mut(),
        },
    ],
    voice_trans_status: [1, 1],
    voice_trans_complete: [0, 0],
    voice_trans_io_mode: [0, 0],
    block_trans_buff: [0, 0],
    block_trans_addr: [0, 0],
    block_trans_size: [0, 0],
    effect_attr: [
        SdEffectAttr {
            core: 0,
            mode: 0,
            depth_l: 0,
            depth_r: 0,
            delay: 0,
            feedback: 0,
        },
        SdEffectAttr {
            core: 1,
            mode: 0,
            depth_l: 0,
            depth_r: 0,
            delay: 0,
            feedback: 0,
        },
    ],
    effect_addr: [0, 0],
    batch_data: AlignedU32(0),
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

// --- register helpers (spu2regs.h) ---

#[inline(always)]
fn u16_reg(off: u32) -> *mut u16 {
    (SPU2_U16_BASE + off as usize) as *mut u16
}
#[inline(always)]
fn u32_reg(off: u32) -> *mut u32 {
    (SPU2_U32_BASE | off as usize) as *mut u32
}
#[inline(always)]
fn r16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(u16_reg(off)) }
}
#[inline(always)]
fn w16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(u16_reg(off), v) }
}
#[inline(always)]
fn r32(off: u32) -> u32 {
    unsafe { core::ptr::read_volatile(u32_reg(off)) }
}
#[inline(always)]
fn w32(off: u32, v: u32) {
    unsafe { core::ptr::write_volatile(u32_reg(off), v) }
}
#[inline(always)]
fn or16(off: u32, v: u16) {
    w16(off, r16(off) | v);
}
#[inline(always)]
fn and16(off: u32, v: u16) {
    w16(off, r16(off) & v);
}
#[inline(always)]
fn or32(off: u32, v: u32) {
    w32(off, r32(off) | v);
}
#[inline(always)]
fn and32(off: u32, v: u32) {
    w32(off, r32(off) & v);
}

/// Voice register offset (SD_VP_REG).
#[inline(always)]
fn vp_off(core: u32, voice: u32, reg: u32) -> u32 {
    (core << 10) + (voice << 4) + reg
}
/// Core switch register offset (SD_S_REG).
#[inline(always)]
fn s_off(core: u32, reg: u32) -> u32 {
    0x180 + (core << 10) + reg
}
/// Core address register offset (SD_A_REG).
#[inline(always)]
fn a_off(core: u32, reg: u32) -> u32 {
    0x1A0 + (core << 10) + reg
}
/// Voice address register offset (SD_VA_REG).
#[inline(always)]
fn va_off(core: u32, voice: u32, reg: u32) -> u32 {
    0x1C0 + (core << 10) + voice * 12 + reg
}
/// Param register offset (SD_P_REG).
#[inline(always)]
fn p_off(core: u32, reg: u32) -> u32 {
    0x760 + core * 40 + reg
}
/// Reverb register offset (SD_R_REG).
#[inline(always)]
fn r_off(core: u32, reg: u32) -> u32 {
    0x2E0 + (core << 10) + reg
}

/// SD_CORE_ATTR(core) offset.
#[inline(always)]
fn core_attr_off(core: u32) -> u32 {
    s_off(core, 0x1A)
}
/// SD_C_STATX core offset.
#[inline(always)]
fn statx_off(core: u32) -> u32 {
    0x344 + core * 1024
}

/// DMA channel registers (absolute addresses).
#[inline(always)]
fn dma_addr_reg(chan: u32) -> *mut u32 {
    (0xBF80_10C0 + chan * 1088) as *mut u32
}
#[inline(always)]
fn dma_mode_reg(chan: u32) -> *mut u16 {
    (0xBF80_10C4 + chan * 1088) as *mut u16
}
#[inline(always)]
fn dma_size_reg(chan: u32) -> *mut u16 {
    (0xBF80_10C6 + chan * 1088) as *mut u16
}
#[inline(always)]
fn dma_msize_reg(chan: u32) -> *mut u32 {
    (0xBF80_10C4 + chan * 1088) as *mut u32
}
#[inline(always)]
fn dma_chcr_reg(chan: u32) -> *mut u32 {
    (0xBF80_10C8 + chan * 1088) as *mut u32
}
/// SD_DMA_START.
const SD_DMA_START: u32 = 1 << 24;
/// SD_DMA_CS.
const SD_DMA_CS: u32 = 1 << 9;
/// Direction IOP->SPU2.
const SD_DMA_DIR_IOP2SPU: u32 = 1;
/// Direction SPU2->IOP.
const SD_DMA_DIR_SPU2IOP: u32 = 0;

#[inline(never)]
fn get_eea(core: i32) -> u32 {
    (r16(r_off(core as u32, 0x5C)) as u32) << 17 | 0x1FFFF
}

#[inline(never)]
fn set_esa(core: i32, value: u32) {
    let base = r_off(core as u32, 0);
    w16(base, (value >> 17) as u16);
    w16(base + 2, (value >> 1) as u16);
}

// --- init / interrupts (freesd.c) ---

#[inline(never)]
fn nopdelay() {
    let mut i = 0i32;
    while i < 0x10000 {
        unsafe {
            core::arch::asm!("nop", "nop", "nop", "nop", "nop", options(nostack));
        }
        i += 1;
    }
}

#[inline(never)]
fn init_spu2() {
    w32(0x1404, 0xBF90_0000);
    w32(0x140C, 0xBF90_0800);
    or32(0x10F0, 0x80000);
    or32(0x1570, 8);
    w32(0x1014, 0x200B_31E1);
    w32(0x1414, 0x200B_31E1);
}

extern "C" fn trans_interrupt(data: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let intr = data as *const IntrData;
        let mode = (*intr).mode;
        let dir = if mode & 0x200 < 1 { 1 } else { 0 };
        let core = (mode & 0xFF) as usize;
        if mode & 0x100 == 0 {
            // voice transfer
            while r16(statx_off(core as u32)) & 0x80 == 0 {}
            and16(core_attr_off(core as u32), !SD_CORE_DMA);
            while r16(core_attr_off(core as u32)) & 0x30 != 0 {}
            if let Some(h) = (*d).trans_handlers[core] {
                h(core as i32, (*intr).data);
            } else if let Some(cb) = (*d).trans_callbacks[core] {
                cb(core::ptr::null_mut());
            } else {
                (*d).voice_trans_complete[core] = 1;
            }
            if dir == SD_DMA_DIR_SPU2IOP {
                FlushDcache();
            }
            return 1;
        }
        // block transfer
        if mode & ((SD_TRANS_LOOP as u32) << 8) != 0 {
            (*d).block_trans_buff[core] = 1 - (*d).block_trans_buff[core];
            let addr = (*d).block_trans_size[core] * (*d).block_trans_buff[core]
                + (*d).block_trans_addr[core];
            core::ptr::write_volatile(dma_addr_reg(core as u32), addr);
            let sz = (*d).block_trans_size[core];
            core::ptr::write_volatile(
                dma_size_reg(core as u32),
                ((sz / 64) + ((sz & 63) > 0) as u32) as u16,
            );
            let chcr = dma_chcr_reg(core as u32);
            core::ptr::write_volatile(chcr, SD_DMA_START | SD_DMA_CS | dir);
        } else {
            and16(core_attr_off(core as u32), !SD_CORE_DMA);
            and16(s_off(core as u32, 0x18), 0xFF3F);
            w16(0x1B0 + (core as u32) * 1024, 0);
        }
        if let Some(h) = (*d).trans_handlers[core] {
            h(core as i32, (*intr).data);
        } else if let Some(cb) = (*d).trans_callbacks[core] {
            cb(core::ptr::null_mut());
        }
        if dir == SD_DMA_DIR_SPU2IOP {
            FlushDcache();
        }
    }
    1
}

extern "C" fn spu2_interrupt(_data: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let val = (r16(0x7C2) & 0xC) >> 2;
        if val == 0 {
            return 1;
        }
        if val & 1 != 0 {
            let a = core_attr_off(0);
            w16(a, r16(a) & 0xFFBF);
        }
        if val & 2 != 0 {
            let a = core_attr_off(1);
            w16(a, r16(a) & 0xFFBF);
        }
        if let Some(h) = (*d).spu2_handler {
            h(val as i32, (*d).spu2_intr_data);
        } else if let Some(cb) = (*d).spu2_callback {
            cb(core::ptr::null_mut());
        }
    }
    1
}

#[inline(never)]
fn register_interrupts() {
    unsafe {
        let d = inner();
        DisableIntr(IRQ_DMA_SPU);
        DisableIntr(IRQ_DMA_SPU2);
        DisableIntr(IRQ_SPU);
        ReleaseIntrHandler(IRQ_DMA_SPU, trans_interrupt as *const c_void, core::ptr::addr_of_mut!((*d).trans_intr_data[0]) as *mut c_void);
        ReleaseIntrHandler(IRQ_DMA_SPU2, trans_interrupt as *const c_void, core::ptr::addr_of_mut!((*d).trans_intr_data[1]) as *mut c_void);
        RegisterIntrHandler(
            IRQ_DMA_SPU,
            1,
            trans_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).trans_intr_data[0]) as *mut c_void,
        );
        RegisterIntrHandler(
            IRQ_DMA_SPU2,
            1,
            trans_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).trans_intr_data[1]) as *mut c_void,
        );
        (*d).voice_trans_complete[0] = 0;
        (*d).voice_trans_complete[1] = 0;
        ReleaseIntrHandler(IRQ_SPU, spu2_interrupt as *const c_void, core::ptr::addr_of_mut!((*d).spu2_intr_data) as *mut c_void);
        RegisterIntrHandler(
            IRQ_SPU,
            1,
            spu2_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).spu2_intr_data) as *mut c_void,
        );
    }
}

#[inline(never)]
fn reset_all() {
    unsafe {
        let d = inner();
        w16(0x7C0, 0);
        nopdelay();
        w16(0x7C0, 0x8000);
        nopdelay();
        or32(0x10F0, 0xB0000);
        let mut core = 0u32;
        while core < 2 {
            (*d).voice_trans_io_mode[core as usize] = 0;
            w16(0x1B0, 0);
            w16(core_attr_off(core), 0);
            nopdelay();
            w16(core_attr_off(core), SD_SPU2_ON);
            w16(p_off(core, 0x00), 0);
            w16(p_off(core, 0x02), 0);
            while r16(statx_off(core)) & 0x7FF != 0 {}
            w16(a_off(core, 0x04), 0xFFFF);
            w16(a_off(core, 0x06), 0xFFFF);
            core += 1;
        }
        w16(s_off(1, 0x00), 0);
        w16(s_off(1, 0x02), 0);
        w16(s_off(1, 0x04), 0);
        w16(s_off(1, 0x06), 0);
    }
}

#[inline(never)]
fn reset(flag: i32) {
    unsafe {
        let d = inner();
        if flag == 0 {
            reset_all();
        }
        (*d).voice_trans_status = [1, 1];
        (*d).trans_callbacks = [None, None];
        (*d).trans_handlers = [None, None];
        (*d).trans_intr_data[0].mode = 0;
        (*d).trans_intr_data[1].mode = 1;
        (*d).trans_intr_data[0].data = core::ptr::null_mut();
        (*d).trans_intr_data[1].data = core::ptr::null_mut();
        (*d).voice_trans_io_mode = [0, 0];
        (*d).spu2_handler = None;
        (*d).spu2_callback = None;
        (*d).spu2_intr_data = core::ptr::null_mut();
        register_interrupts();
        let mut core = 0usize;
        while core < 2 {
            (*d).effect_attr[core].core = core as i32;
            (*d).effect_attr[core].mode = 0;
            (*d).effect_attr[core].depth_l = 0;
            (*d).effect_attr[core].depth_r = 0;
            (*d).effect_attr[core].delay = 0;
            (*d).effect_attr[core].feedback = 0;
            core += 1;
        }
        if flag == 0 {
            let mut core = 0usize;
            while core < 2 {
                (*d).effect_addr[core] =
                    get_eea(core as i32) - ((EFFECT_SIZES[0] << 4) - 2);
                set_esa(core as i32, (*d).effect_addr[core]);
                core += 1;
            }
        }
    }
}


// --- init sequences (freesd.c) ---

#[inline(never)]
fn init_voices() {
    w16(a_off(0, 0x08), 0);
    w16(a_off(0, 0x0A), 0x5000 >> 1);
    let mut i = 0;
    while i < 16 {
        let v = if i < 8 { 0x707u16 } else { 0 };
        w16(a_off(0, 0x0C), v);
        i += 1;
    }
    let ca = core_attr_off(0);
    w16(ca, (r16(ca) & !SD_CORE_DMA) | SD_DMA_IO);
    while r16(statx_off(0)) & SD_IO_IN_PROCESS != 0 {}
    and16(ca, !SD_CORE_DMA);
    let mut voice = 0u32;
    while voice < 24 {
        w16(vp_off(0, voice, 0x00), 0);
        w16(vp_off(0, voice, 0x02), 0);
        w16(vp_off(0, voice, 0x04), 0x3FFF);
        w16(vp_off(0, voice, 0x06), 0);
        w16(vp_off(0, voice, 0x08), 0);
        w16(vp_off(1, voice, 0x00), 0);
        w16(vp_off(1, voice, 0x02), 0);
        w16(vp_off(1, voice, 0x04), 0x3FFF);
        w16(vp_off(1, voice, 0x06), 0);
        w16(vp_off(1, voice, 0x08), 0);
        w16(va_off(0, voice, 0x00), 0);
        w16(va_off(0, voice, 0x02), 0x5000 >> 1);
        w16(va_off(1, voice, 0x00), 0);
        w16(va_off(1, voice, 0x02), 0x5000 >> 1);
        voice += 1;
    }
    w16(a_off(0, 0x00), 0xFFFF);
    w16(a_off(0, 0x02), 0xFF);
    w16(a_off(1, 0x00), 0xFFFF);
    w16(a_off(1, 0x02), 0xFF);
    nopdelay();
    w16(a_off(0, 0x04), 0xFFFF);
    w16(a_off(0, 0x06), 0xFF);
    w16(a_off(1, 0x04), 0xFFFF);
    w16(a_off(1, 0x06), 0xFF);
    nopdelay();
    w16(0x340, 0);
    w16(0x342, 0);
}

#[inline(never)]
fn init_core_volume(flag: i32) {
    w16(0x7C0, 0xC032);
    if flag != 0 {
        w16(core_attr_off(0), SD_SPU2_ON | SD_ENABLE_EFFECTS | SD_MUTE);
        w16(
            core_attr_off(1),
            SD_SPU2_ON | SD_ENABLE_EFFECTS | SD_MUTE | SD_ENABLE_EX_INPUT,
        );
    } else {
        w16(core_attr_off(0), SD_SPU2_ON | SD_MUTE);
        w16(core_attr_off(1), SD_SPU2_ON | SD_MUTE | SD_ENABLE_EX_INPUT);
    }
    let mut core = 0u32;
    while core < 2 {
        w16(s_off(core, 0x08), 0xFFFF);
        w16(s_off(core, 0x0A), 0xFF);
        w16(s_off(core, 0x10), 0xFFFF);
        w16(s_off(core, 0x12), 0xFF);
        w16(s_off(core, 0x0C), 0xFFFF);
        w16(s_off(core, 0x0E), 0xFF);
        w16(s_off(core, 0x14), 0xFFFF);
        w16(s_off(core, 0x16), 0xFF);
        core += 1;
    }
    w16(s_off(0, 0x18), 0xFF0);
    w16(s_off(1, 0x18), 0xFFC);
    if flag == 0 {
        w16(p_off(0, 0x00), 0);
        w16(p_off(0, 0x02), 0);
        w16(p_off(1, 0x00), 0);
        w16(p_off(1, 0x02), 0);
        w16(p_off(0, 0x04), 0);
        w16(p_off(1, 0x04), 0);
        w16(p_off(0, 0x06), 0);
        w16(p_off(1, 0x06), 0);
        w16(r_off(0, 0x5C), 0xE);
        w16(r_off(1, 0x5C), 0xF);
    }
    w16(p_off(0, 0x08), 0);
    w16(p_off(0, 0x0A), 0);
    w16(p_off(1, 0x08), 0x7FFF);
    w16(p_off(1, 0x0A), 0x7FFF);
    w16(p_off(0, 0x0C), 0);
    w16(p_off(0, 0x0E), 0);
    w16(p_off(1, 0x0C), 0);
    w16(p_off(1, 0x0E), 0);
}

#[inline(never)]
fn init_spdif() {
    w16(0x7C6, 0x900);
    w16(0x7C8, 0x200);
    w16(0x7CA, 8);
}

/// `sceSdInit` (libsd ordinal 4).
#[no_mangle]
pub extern "C" fn sceSdInit(flag_in: i32) -> i32 {
    let flag = flag_in & 1;
    init_spu2();
    init_spdif();
    reset(flag);
    init_voices();
    init_core_volume(flag);
    unsafe {
        EnableIntr(IRQ_DMA_SPU);
        EnableIntr(IRQ_DMA_SPU2);
        EnableIntr(IRQ_SPU);
    }
    0
}

/// `sceSdQuit` (libsd ordinal 2).
#[no_mangle]
pub extern "C" fn sceSdQuit() -> i32 {
    unsafe {
        let d = inner();
        dma_stop(0);
        dma_stop(1);
        let _ = d;
        let mut ret: i32 = 0;
        DisableIntr(IRQ_DMA_SPU2);
        DisableIntr(IRQ_DMA_SPU);
        DisableIntr(IRQ_SPU);
        ReleaseIntrHandler(
            IRQ_DMA_SPU2,
            trans_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).trans_intr_data[1]) as *mut c_void,
        );
        ReleaseIntrHandler(
            IRQ_DMA_SPU,
            trans_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).trans_intr_data[0]) as *mut c_void,
        );
        ReleaseIntrHandler(
            IRQ_SPU,
            spu2_interrupt as *const c_void,
            core::ptr::addr_of_mut!((*d).spu2_intr_data) as *mut c_void,
        );
        let _ = ret;
    }
    0
}

// --- parameter access (freesd.c ParamRegList) ---

/// Register offsets indexed by `(reg >> 8) & 0xFF` (ParamRegList).
const PARAM_REGS: [u32; 41] = [
    0x000, 0x002, 0x004, 0x006, 0x008, 0x00A, 0x00C, 0x00E, // 0-7 voice
    0x198, // 8 MMIX (SD_S_REG 0 + 0x18)
    0x760, 0x762, 0x764, 0x766, 0x768, 0x76A, 0x76C, 0x76E, 0x770, 0x772, // 9-18 P
    0x180, 0x184, 0x1A0, 0x1A4, 0x340, 0x188, 0x18C, 0x190, 0x194, // 19-27 switches hi
    0x2E0, 0x33C, 0x1A8, 0x19C, // 28-31 ESA/EEA/TSA/IRQA
    0x1C0, 0x1C4, 0x1C8, // 32-34 SSA/LSAX/NAX
    0x19A, // 35 CORE_ATTR
    0x1A8, // 36 TSA (dup upstream)
    0x1AC, // 37 STD
    0x1AE, 0x1B0, // 38-39
    0x334, // 40 STATX0
];

#[inline(always)]
fn param_ptr16(reg: u16) -> *mut u16 {
    let core = (reg & 1) as u32;
    let offs = if reg & 0x80 != 0 {
        (40 * core) >> 1
    } else {
        (1024 * core) >> 1
    };
    let reg_index = ((reg >> 8) & 0xFF) as usize;
    let voice = ((reg & 0x3E) as u32) << 2;
    let idx = reg_index.min(PARAM_REGS.len() - 1);
    let off = PARAM_REGS[idx] + offs * 2 + voice * 2;
    u16_reg(off)
}

/// `sceSdSetParam` (libsd ordinal 5).
#[no_mangle]
pub extern "C" fn sceSdSetParam(reg: u16, val: u16) {
    let p = param_ptr16(reg);
    unsafe { core::ptr::write_volatile(p, val) };
}

/// `sceSdGetParam` (libsd ordinal 6).
#[no_mangle]
pub extern "C" fn sceSdGetParam(reg: u16) -> u16 {
    let p = param_ptr16(reg);
    unsafe { core::ptr::read_volatile(p) }
}

/// `sceSdSetSwitch` (libsd ordinal 7).
#[no_mangle]
pub extern "C" fn sceSdSetSwitch(reg: u16, val: u32) {
    let core = (reg & 1) as u32;
    let idx = ((reg >> 8) & 0xFF) as usize;
    let base = PARAM_REGS[idx.min(PARAM_REGS.len() - 1)] + (core << 10);
    w16(base, val as u16);
    w16(base + 2, ((val >> 16) & 0xFF) as u16);
}

/// `sceSdGetSwitch` (libsd ordinal 8).
#[no_mangle]
pub extern "C" fn sceSdGetSwitch(reg: u16) -> u32 {
    let core = (reg & 1) as u32;
    let idx = ((reg >> 8) & 0xFF) as usize;
    let base = PARAM_REGS[idx.min(PARAM_REGS.len() - 1)] + (core << 10);
    (r16(base) as u32) | (((r16(base + 2) as u32)) << 16)
}

/// `sceSdSetAddr` (libsd ordinal 9).
#[no_mangle]
pub extern "C" fn sceSdSetAddr(reg: u16, val: u32) {
    let core = (reg & 1) as u32;
    let idx = ((reg >> 8) & 0xFF) as usize;
    let mut base = PARAM_REGS[idx.min(PARAM_REGS.len() - 1)] + (core << 10);
    let voice = (reg & 0x3E) as u32;
    base += (voice << 1) + voice;
    w16(base, ((val >> 17) & 0xFFFF) as u16);
    if reg & 0xFF00 != 0x1D00 {
        w16(base + 2, ((val >> 1) & 0xFFF8) as u16);
    }
}

/// `sceSdGetAddr` (libsd ordinal 10).
#[no_mangle]
pub extern "C" fn sceSdGetAddr(reg_in: u16) -> u32 {
    let core = (reg_in & 1) as u32;
    let idx = ((reg_in >> 8) & 0xFF) as usize;
    let mut base = PARAM_REGS[idx.min(PARAM_REGS.len() - 1)] + (core << 10);
    let voice = (reg_in & 0x3E) as u32;
    base += (voice << 1) + voice;
    let mut rethi = (r16(base) as u32) << 17;
    let mut retlo = 0x1FFFFu32;
    let reg = reg_in & 0xFF00;
    if reg != 0x1D00 {
        retlo = (r16(base + 2) as u32) << 1;
        if reg == 0x2100 || reg == 0x2200 {
            let hi = (r16(base) as u32) << 17;
            let lo = (r16(base + 2) as u32) << 1;
            if rethi == hi || retlo != lo {
                retlo = lo;
                rethi = hi;
            }
        }
    }
    rethi | retlo
}

// --- core attr / SPDIF (freesd.c) ---

const CORE_ATTR_SHIFTS: [u32; 4] = [7, 6, 14, 8];

#[inline(never)]
fn set_spdif_mode(val: u16) {
    unsafe {
        let d = inner();
        let mut out = r16(0x7C0);
        let mut mode = r16(0x7C6);
        match val & 0xF {
            0 => {
                mode &= 0xFFFD;
                out = (val & 0xFEF7) | 0x20;
            }
            1 => {
                mode |= 2;
                out = (out & 0xFFD7) | 0x100;
            }
            2 => {
                out &= 0xFED7;
            }
            0xF => {
                out = (out & 0xFEDF) | 8;
            }
            _ => return,
        }
        if val & 0x80 != 0 {
            mode |= 0x8000;
        } else {
            mode &= 0x7FFF;
        }
        match val & 0xF00 {
            0x800 => {
                w16(0x7C8, 0x200);
                mode |= 0x1800;
            }
            0x400 => {
                w16(0x7C8, 0);
                mode &= 0xE7FF;
            }
            _ => {
                w16(0x7C8, 0x200);
                mode = (mode & 0xE7FF) | 0x800;
            }
        }
        w16(0x7C0, out);
        w16(0x7C6, mode);
        (*d).spdif_settings = val;
    }
}

/// `sceSdSetCoreAttr` (libsd ordinal 11).
#[no_mangle]
pub extern "C" fn sceSdSetCoreAttr(entry_in: u16, val: u16) {
    let core = (entry_in & 1) as u32;
    let ca = core_attr_off(core);
    match entry_in & !1 {
        0x8 => {
            // SD_CORE_NOISE_CLK
            w16(ca, r16(ca).wrapping_sub(0x3F01) | ((val & 0x3F) << 8));
        }
        0xA => {
            // SD_CORE_SPDIF_MODE
            set_spdif_mode(val);
        }
        _ => {
            let entry = ((entry_in >> 1) as usize).saturating_sub(1).min(3);
            let shift = CORE_ATTR_SHIFTS[entry];
            let mut attr = r16(ca);
            attr &= !(1 << shift);
            attr |= (val & 1) << shift;
            w16(ca, attr);
        }
    }
}

/// `sceSdGetCoreAttr` (libsd ordinal 12).
#[no_mangle]
pub extern "C" fn sceSdGetCoreAttr(entry_in: u16) -> u16 {
    let core = (entry_in & 1) as u32;
    match entry_in & !1 {
        0x8 => (r16(core_attr_off(core)) >> 8) & 0x3F,
        0xA => unsafe { (*inner()).spdif_settings },
        _ => {
            let entry = ((entry_in >> 1) as usize).saturating_sub(1).min(3);
            (r16(core_attr_off(core)) >> CORE_ATTR_SHIFTS[entry]) & 1
        }
    }
}

// --- pitch conversions (freesd.c) ---

/// Note/pitch table (freesd.c `NotePitchTable`).
const NOTE_PITCH_TABLE: [u16; 140] = [
    0x8000, 0x879C, 0x8FAC, 0x9837, 0xA145, 0xAADC, 0xB504, 0xBFC8, 0xCB2F, 0xD744, 0xE411,
    0xF1A1, 0x8000, 0x800E, 0x801D, 0x802C, 0x803B, 0x804A, 0x8058, 0x8067, 0x8076, 0x8085,
    0x8094, 0x80A3, 0x80B1, 0x80C0, 0x80CF, 0x80DE, 0x80ED, 0x80FC, 0x810B, 0x811A, 0x8129,
    0x8138, 0x8146, 0x8155, 0x8164, 0x8173, 0x8182, 0x8191, 0x81A0, 0x81AF, 0x81BE, 0x81CD,
    0x81DC, 0x81EB, 0x81FA, 0x8209, 0x8218, 0x8227, 0x8236, 0x8245, 0x8254, 0x8263, 0x8272,
    0x8282, 0x8291, 0x82A0, 0x82AF, 0x82BE, 0x82CD, 0x82DC, 0x82EB, 0x82FA, 0x830A, 0x8319,
    0x8328, 0x8337, 0x8346, 0x8355, 0x8364, 0x8374, 0x8383, 0x8392, 0x83A1, 0x83B0, 0x83C0,
    0x83CF, 0x83DE, 0x83ED, 0x83FD, 0x840C, 0x841B, 0x842A, 0x843A, 0x8449, 0x8458, 0x8468,
    0x8477, 0x8486, 0x8495, 0x84A5, 0x84B4, 0x84C3, 0x84D3, 0x84E2, 0x84F1, 0x8501, 0x8510,
    0x8520, 0x852F, 0x853E, 0x854E, 0x855D, 0x856D, 0x857C, 0x858B, 0x859B, 0x85AA, 0x85BA,
    0x85C9, 0x85D9, 0x85E8, 0x85F8, 0x8607, 0x8617, 0x8626, 0x8636, 0x8645, 0x8655, 0x8664,
    0x8674, 0x8683, 0x8693, 0x86A2, 0x86B2, 0x86C1, 0x86D1, 0x86E0, 0x86F0, 0x8700, 0x870F,
    0x871F, 0x872E, 0x873E, 0x874E, 0x875D, 0x876D, 0x877D, 0x878C,
];

/// `sceSdNote2Pitch` (libsd ordinal 13).
#[no_mangle]
pub extern "C" fn sceSdNote2Pitch(center_note: u16, center_fine: u16, note: u16, fine: i16) -> u16 {
    let fine_total = fine as i32 + center_fine as i32;
    let mut fine2 = fine_total;
    if fine2 < 0 {
        fine2 += 127;
    }
    let fine2q = fine2 / 128;
    let note_rel = note as i32 + fine2q - center_note as i32;
    let mut val3 = note_rel / 6;
    if note_rel < 0 {
        val3 -= 1;
    }
    let mut offset2 = fine_total - fine2q * 128;
    let mut val2 = if val3 < 0 { -1 } else { 0 };
    if val3 < 0 {
        val3 -= 1;
    }
    val2 = (val3 / 2) - val2;
    let mut val = val2 - 2;
    let mut offset1 = note_rel - val2 * 12;
    if offset1 < 0 || (offset1 == 0 && offset2 < 0) {
        offset1 += 12;
        val = val2 - 3;
    }
    if offset2 < 0 {
        offset1 = (offset1 - 1) + fine2q;
        offset2 += (fine2q + 1) * 128;
    }
    let o1 = offset1.clamp(0, 139) as usize;
    let o2 = (offset2 + 12).clamp(0, 139) as usize;
    let mut ret = (NOTE_PITCH_TABLE[o1] as i32 * NOTE_PITCH_TABLE[o2] as i32) / 0x10000;
    if val < 0 {
        let sh = (-val) as u32;
        ret = (ret + ((1i32) << (sh - 1))) >> sh;
    }
    ret as u16
}

/// `sceSdPitch2Note` (libsd ordinal 14).
#[no_mangle]
pub extern "C" fn sceSdPitch2Note(center_note: u16, center_fine: u16, pitch_in: u16) -> u16 {
    let mut pitch = pitch_in;
    if pitch >= 0x4000 {
        pitch = 0x3FFF;
    }
    let mut p = pitch as i32;
    let mut bit = 0i32;
    let mut i = 0i32;
    loop {
        if p & 1 == 1 {
            bit = i;
        }
        p >>= 1;
        i += 1;
        if i >= 14 {
            break;
        }
    }
    let mut val: i32 = ((pitch as i32) << (15 - bit)) & 0xFFFF;
    i = 11;
    let mut offset1 = 0i32;
    loop {
        if (val as u16) >= NOTE_PITCH_TABLE[i as usize] {
            offset1 = i;
            break;
        }
        i -= 1;
        if i < 0 {
            break;
        }
    }
    val = ((val as u16 as i32) * 0x8000) / NOTE_PITCH_TABLE[offset1 as usize] as i32;
    i = 127;
    let mut offset2 = 0i32;
    loop {
        if (val as u16) >= NOTE_PITCH_TABLE[12 + i as usize] {
            offset2 = i;
            break;
        }
        i -= 1;
        if i < 0 {
            break;
        }
    }
    let v2 = (center_fine as i32 + offset2 + 1) as u16 as i32;
    let mut ret = (center_note as i32 + offset1 + (bit - 12) * 12 + (v2 / 128)) * 256;
    ret = (ret + (v2 & 0x7E)) & 0xFFFE;
    ret as u16
}


// --- DMA helpers (voice.c/block.c shared) ---

#[inline(never)]
fn dma_stop(core: u32) -> u32 {
    unsafe {
        let d = inner();
        let core = (core & 1) as usize;
        let mut retval: u32 = 0;
        if r16(0x1B0 + (core as u32) * 1024) != 0 {
            retval = core::ptr::read_volatile(dma_addr_reg(core as u32));
        }
        and32(0x10C8 + (core as u32) * 1088, !SD_DMA_START);
        w16(0x1B0 + (core as u32) * 1024, 0);
        ((*d).block_trans_buff[core] << 24) | (retval & 0xFF_FFFF)
    }
}

#[inline(never)]
fn set_dma_write(chan: i32) {
    let off = 0x1014 + ((chan as u32) << 10);
    let v = r32(off);
    w32(off, (v & 0xF0FF_FFFF) | 0x2000_0000);
}

#[inline(never)]
fn set_dma_read(chan: i32) {
    let off = 0x1014 + ((chan as u32) << 10);
    let v = r32(off);
    w32(off, (v & 0xF0FF_FFFF) | 0x2200_0000);
}

// --- voice transfers (voice.c) ---

#[inline(never)]
fn voice_trans_dma(chan: i16, mode: u16, iop_addr: *mut u8, spu_addr: u32, size: u32) -> i32 {
    unsafe {
        let d = inner();
        let chan_u = (chan as u32) & 1;
        if r16(core_attr_off(chan_u)) & SD_DMA_IN_PROCESS != 0 {
            return -1;
        }
        if core::ptr::read_volatile(dma_chcr_reg(chan_u)) & SD_DMA_START != 0 {
            return -1;
        }
        w16(a_off(chan_u, 0x08), (spu_addr >> 17) as u16);
        w16(a_off(chan_u, 0x0A), (spu_addr >> 1) as u16);
        let direction: u32;
        if mode == SD_TRANS_WRITE {
            (*d).trans_intr_data[chan_u as usize].mode = chan_u;
            direction = SD_DMA_DIR_IOP2SPU;
            let ca = core_attr_off(chan_u);
            w16(ca, (r16(ca) & !SD_CORE_DMA) | SD_DMA_WRITE);
            set_dma_write(chan_u as i32);
        } else if mode == SD_TRANS_READ {
            (*d).trans_intr_data[chan_u as usize].mode = (chan_u << 2) | 0x200;
            direction = SD_DMA_DIR_SPU2IOP;
            let ca = core_attr_off(chan_u);
            w16(ca, (r16(ca) & !SD_CORE_DMA) | SD_DMA_READ);
            set_dma_read(chan_u as i32);
        } else {
            return -1;
        }
        core::ptr::write_volatile(dma_addr_reg(chan_u), iop_addr as u32);
        core::ptr::write_volatile(
            dma_msize_reg(chan_u),
            (((size + 63) / 64) << 16) | 0x10,
        );
        core::ptr::write_volatile(dma_chcr_reg(chan_u), SD_DMA_CS | SD_DMA_START | direction);
        size as i32
    }
}

#[inline(never)]
fn voice_trans_write_io(iopaddr: u32, spu_addr: u32, size_in: i32, chan: i16) -> i32 {
    unsafe {
        let d = inner();
        let chan_u = (chan as u32) & 1;
        if r16(core_attr_off(chan_u)) & SD_DMA_IN_PROCESS != 0 {
            return -1;
        }
        if core::ptr::read_volatile(dma_chcr_reg(chan_u)) & SD_DMA_START != 0 {
            return -1;
        }
        w16(a_off(chan_u, 0x08), (spu_addr >> 17) as u16);
        w16(a_off(chan_u, 0x0A), (spu_addr >> 1) as u16);
        (*d).trans_intr_data[chan_u as usize].mode = chan_u;
        let mut size = size_in;
        let mut mem = iopaddr;
        while size > 0 {
            let count = if size > 64 { 64 } else { size };
            let mut reg = a_off(chan_u, 0x0C);
            let mut loop_i = 0;
            while loop_i < count {
                w16(reg, core::ptr::read_volatile(mem as *const u16));
                mem += 2;
                loop_i += 2;
                reg += 2;
            }
            let ca = core_attr_off(chan_u);
            w16(ca, (r16(ca) & !SD_CORE_DMA) | SD_DMA_IO);
            while r16(statx_off(chan_u)) & SD_IO_IN_PROCESS != 0 {}
            size -= count;
        }
        and16(core_attr_off(chan_u), !SD_CORE_DMA);
    }
    0
}

/// `sceSdVoiceTrans` (libsd ordinal 17).
#[no_mangle]
pub extern "C" fn sceSdVoiceTrans(
    chan_in: i16,
    mode: u16,
    iopaddr: *mut u8,
    spuaddr: *mut u32,
    size: u32,
) -> i32 {
    unsafe {
        let d = inner();
        let chan = (chan_in as u32) & 1;
        if mode & SD_TRANS_MODE_IO != 0 {
            (*d).voice_trans_io_mode[chan as usize] = 1;
        } else {
            (*d).voice_trans_io_mode[chan as usize] = 0;
        }
        let mut res = size as i32;
        if (*d).voice_trans_io_mode[chan as usize] == 0 {
            res = voice_trans_dma(chan_in, mode & 3, iopaddr, spuaddr as u32, size);
        } else if (mode & 3) == SD_TRANS_WRITE {
            res = voice_trans_write_io(iopaddr as u32, spuaddr as u32, size as i32, chan_in);
        }
        (*d).voice_trans_status[chan as usize] = 0;
        res
    }
}

/// `sceSdVoiceTransStatus` (libsd ordinal 19).
#[no_mangle]
pub extern "C" fn sceSdVoiceTransStatus(chan_in: i16, flag_in: i16) -> u32 {
    unsafe {
        let d = inner();
        let chan = (chan_in as u32) & 1;
        let flag = (flag_in as u32) & 1;
        if (*d).voice_trans_io_mode[chan as usize] == 1
            || (*d).voice_trans_status[chan as usize] == 1
        {
            return 1;
        }
        if flag != 0 {
            while (*d).voice_trans_complete[chan as usize] == 0 {
                core::hint::spin_loop();
            }
            (*d).voice_trans_status[chan as usize] = 1;
            (*d).voice_trans_complete[chan as usize] = 0;
            return 1;
        }
        if (*d).voice_trans_complete[chan as usize] == 0 {
            return 0;
        }
        (*d).voice_trans_status[chan as usize] = 1;
        (*d).voice_trans_complete[chan as usize] = 0;
    }
    0
}

// --- block transfers (block.c) ---

#[inline(never)]
fn block_trans_write_from(
    iopaddr: *mut u8,
    size: u32,
    chan: i32,
    mode: u16,
    startaddr: *const u8,
) -> i32 {
    unsafe {
        let d = inner();
        let core = (chan & 1) as usize;
        (*d).block_trans_buff[core] = 0;
        (*d).block_trans_size[core] = size;
        (*d).block_trans_addr[core] = iopaddr as u32;
        let mut start = startaddr;
        if start.is_null() {
            start = iopaddr;
        }
        let mut offset = (start as i64 - iopaddr as i64) as u32;
        if offset > size {
            if mode & SD_TRANS_LOOP != 0 {
                offset -= size;
                (*d).block_trans_buff[core] = 1;
            } else {
                return -1;
            }
        }
        if offset & 1023 != 0 {
            offset += 1024;
            offset &= !1023;
        }
        let addr = iopaddr.add(((*d).block_trans_size[core] * (*d).block_trans_buff[core]) as usize + offset as usize);
        let core_u = core as u32;
        if r16(core_attr_off(core_u)) & SD_DMA_IN_PROCESS != 0 {
            return -1;
        }
        if core::ptr::read_volatile(dma_chcr_reg(core_u)) & SD_DMA_START != 0 {
            return -1;
        }
        and16(core_attr_off(core_u), 0xFFCF);
        w16(a_off(core_u, 0x08), 0);
        w16(a_off(core_u, 0x0A), 0);
        w16(0x1B0 + core_u * 1024, (1u16 << core) as u16);
        set_dma_write(core as i32);
        core::ptr::write_volatile(dma_addr_reg(core_u), addr as u32);
        core::ptr::write_volatile(dma_mode_reg(core_u), 0x10);
        core::ptr::write_volatile(
            dma_size_reg(core_u),
            ((size / 64) + ((size & 63) > 0) as u32) as u16,
        );
        core::ptr::write_volatile(
            dma_chcr_reg(core_u),
            SD_DMA_CS | SD_DMA_START | SD_DMA_DIR_IOP2SPU,
        );
        0
    }
}

#[inline(never)]
fn block_trans_write(iopaddr: *mut u8, size: u32, chan: i32) -> i32 {
    unsafe {
        let d = inner();
        let core = (chan & 1) as usize;
        (*d).block_trans_buff[core] = 0;
        (*d).block_trans_size[core] = size;
        (*d).block_trans_addr[core] = iopaddr as u32;
        let core_u = core as u32;
        if r16(core_attr_off(core_u)) & SD_DMA_IN_PROCESS != 0 {
            return -1;
        }
        if core::ptr::read_volatile(dma_chcr_reg(core_u)) & SD_DMA_START != 0 {
            return -1;
        }
        and16(core_attr_off(core_u), 0xFFCF);
        w16(a_off(core_u, 0x08), 0);
        w16(a_off(core_u, 0x0A), 0);
        w16(0x1B0 + core_u * 1024, (1u16 << core) as u16);
        set_dma_write(core as i32);
        core::ptr::write_volatile(dma_addr_reg(core_u), iopaddr as u32);
        core::ptr::write_volatile(dma_mode_reg(core_u), 0x10);
        core::ptr::write_volatile(
            dma_size_reg(core_u),
            ((size / 64) + ((size & 63) > 0) as u32) as u16,
        );
        core::ptr::write_volatile(
            dma_chcr_reg(core_u),
            SD_DMA_CS | SD_DMA_START | SD_DMA_DIR_IOP2SPU,
        );
        0
    }
}

#[inline(never)]
fn block_trans_read(mut iopaddr: *mut u8, size: u32, chan: i32, mode: u16) -> i32 {
    unsafe {
        let d = inner();
        let core = (chan & 1) as usize;
        (*d).block_trans_buff[core] = 0;
        (*d).block_trans_size[core] = size;
        (*d).block_trans_addr[core] = iopaddr as u32;
        let core_u = core as u32;
        if r16(core_attr_off(core_u)) & SD_DMA_IN_PROCESS != 0 {
            return -1;
        }
        if core::ptr::read_volatile(dma_chcr_reg(core_u)) & SD_DMA_START != 0 {
            return -1;
        }
        and16(core_attr_off(core_u), 0xFFCF);
        w16(a_off(core_u, 0x08), 0);
        w16(
            a_off(core_u, 0x0A),
            (((mode & 0xF00) as u32) << 1) as u16 + 0x400,
        );
        w16(
            0x1AE + core_u * 1024,
            (((mode & 0xF000) as u32) >> 11) as u16,
        );
        let mut i = 0x4937i32;
        while i > 0 {
            i -= 1;
        }
        w16(0x1B0 + core_u * 1024, 4);
        set_dma_read(chan & 1);
        core::ptr::write_volatile(dma_addr_reg(core_u), iopaddr as u32);
        core::ptr::write_volatile(dma_mode_reg(core_u), 0x10);
        core::ptr::write_volatile(
            dma_size_reg(core_u),
            ((size / 64) + ((size & 63) > 0) as u32) as u16,
        );
        core::ptr::write_volatile(
            dma_chcr_reg(core_u),
            SD_DMA_CS | SD_DMA_START | SD_DMA_DIR_SPU2IOP,
        );
        let _ = &mut iopaddr;
        0
    }
}

/// `sceSdBlockTrans` (libsd ordinal 18).
#[no_mangle]
pub extern "C" fn sceSdBlockTrans(
    chan_in: i16,
    mode: u16,
    iopaddr: *mut u8,
    size: u32,
    startaddr: *mut u8,
) -> i32 {
    unsafe {
        let d = inner();
        let core = (chan_in as i32) & 1;
        let mut sz = size;
        match mode & 3 {
            0 => {
                // WRITE
                (*d).trans_intr_data[core as usize].mode = 0x100 | core as u32;
                if mode & SD_TRANS_LOOP != 0 {
                    (*d).trans_intr_data[core as usize].mode |= (SD_TRANS_LOOP as u32) << 8;
                    sz /= 2;
                }
                if block_trans_write(iopaddr, sz, core) >= 0 {
                    return 0;
                }
            }
            1 => {
                (*d).trans_intr_data[core as usize].mode = 0x300 | core as u32;
                if mode & SD_TRANS_LOOP != 0 {
                    (*d).trans_intr_data[core as usize].mode |= (SD_TRANS_LOOP as u32) << 8;
                    sz /= 2;
                }
                if block_trans_read(iopaddr, sz, chan_in as i32, mode) >= 0 {
                    return 0;
                }
            }
            2 => {
                return dma_stop(core as u32) as i32;
            }
            3 => {
                (*d).trans_intr_data[core as usize].mode = 0x100 | core as u32;
                if mode & SD_TRANS_LOOP != 0 {
                    (*d).trans_intr_data[core as usize].mode |= (SD_TRANS_LOOP as u32) << 8;
                    sz /= 2;
                }
                if block_trans_write_from(iopaddr, sz, core, mode, startaddr) >= 0 {
                    return 0;
                }
            }
            _ => {}
        }
    }
    -1
}

/// `sceSdBlockTransStatus` (libsd ordinal 20).
#[no_mangle]
pub extern "C" fn sceSdBlockTransStatus(chan_in: i16, _flag: i16) -> u32 {
    unsafe {
        let d = inner();
        let chan = (chan_in as u32) & 1;
        let mut retval: u32 = 0;
        if r16(0x1B0 + chan * 1024) != 0 {
            retval = core::ptr::read_volatile(dma_addr_reg(chan));
        }
        ((*d).block_trans_buff[chan as usize] << 24) | (retval & 0xFF_FFFF)
    }
}

// --- batch (batch.c) ---

#[inline(never)]
fn sif_dma_batch(ee_addr: u32, iop_addr: *mut u8, size: u32) -> i32 {
    unsafe {
        let mut dma = SifDmaTransfer {
            src: iop_addr,
            dest: ee_addr as *mut u8,
            size: size as i32,
            attr: 0,
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let dma_id = sceSifSetDma(&mut dma, 1);
        CpuResumeIntr(state);
        while sceSifDmaStat(dma_id) >= 0 {}
        if dma_id == 0 {
            return -1;
        }
    }
    0
}

fn batch_one(
    func: u16,
    entry: u16,
    value: u32,
    rets: *mut u32,
    ret_slot: usize,
) -> i32 {
    unsafe {
        let d = inner();
        let mut ret: u32 = 0;
        match func {
            SD_BATCH_SETPARAM => sceSdSetParam(entry, value as u16),
            SD_BATCH_GETPARAM => ret = sceSdGetParam(entry) as u32,
            SD_BATCH_SETSWITCH => sceSdSetSwitch(entry, value),
            SD_BATCH_GETSWITCH => ret = sceSdGetSwitch(entry),
            SD_BATCH_SETADDR => sceSdSetAddr(entry, value),
            SD_BATCH_GETADDR => ret = sceSdGetAddr(entry),
            SD_BATCH_SETCORE => sceSdSetCoreAttr(entry, value as u16),
            SD_BATCH_GETCORE => ret = sceSdGetCoreAttr(entry) as u32,
            SD_BATCH_WRITEIOP => {
                core::ptr::write_volatile(value as *mut u32, entry as u32);
            }
            SD_BATCH_WRITEEE => {
                (*d).batch_data.0 = entry as u32;
                let bd = core::ptr::addr_of_mut!((*d).batch_data) as *mut u8;
                sif_dma_batch(value, bd, 4);
            }
            SD_BATCH_EERETURN => {
                sif_dma_batch(value, rets as *mut u8, entry as u32);
            }
            _ => return -1,
        }
        if !rets.is_null() {
            *rets.add(ret_slot) = ret;
        }
    }
    0
}

/// `sceSdProcBatch` (libsd ordinal 15).
#[no_mangle]
pub extern "C" fn sceSdProcBatch(batch: *const SdBatch, rets: *mut u32, num: u32) -> i32 {
    let mut loop_i = 0i32;
    while (loop_i as u32) < num {
        let b = unsafe { &*batch.add(loop_i as usize) };
        if batch_one(b.func, b.entry, b.value, rets, loop_i as usize) < 0 {
            return -1 - loop_i;
        }
        loop_i += 1;
    }
    loop_i
}

/// `sceSdProcBatchEx` (libsd ordinal 16).
#[no_mangle]
pub extern "C" fn sceSdProcBatchEx(
    batch: *const SdBatch,
    rets: *mut u32,
    num: u32,
    voice: u32,
) -> i32 {
    unsafe {
        let mut cmd_count: i32 = 0;
        let mut loop_i = 0u32;
        while loop_i < num {
            let b = &*batch.add(loop_i as usize);
            let expanded = b.entry & 0x3E == 0x3E
                && (b.func == SD_BATCH_SETPARAM
                    || b.func == SD_BATCH_GETPARAM
                    || b.func == SD_BATCH_SETADDR
                    || b.func == SD_BATCH_GETADDR);
            if expanded {
                let mut voice_loop = 0u32;
                while voice_loop < 24 {
                    if voice & (1 << voice_loop) != 0 {
                        let entry = (b.entry & 0xFFC1) | (1u16 << (voice_loop + 1));
                        if b.func == SD_BATCH_GETPARAM || b.func == SD_BATCH_GETADDR {
                            let r = if b.func == SD_BATCH_GETPARAM {
                                sceSdGetParam(entry) as u32
                            } else {
                                sceSdGetAddr(entry)
                            };
                            if !rets.is_null() {
                                *rets.add(cmd_count as usize) = r;
                            }
                        } else if b.func == SD_BATCH_SETPARAM {
                            sceSdSetParam(entry, b.value as u16);
                        } else {
                            sceSdSetAddr(entry, b.value);
                        }
                        cmd_count += 1;
                    } else if b.func == SD_BATCH_GETPARAM || b.func == SD_BATCH_GETADDR {
                        if !rets.is_null() {
                            *rets.add(cmd_count as usize) = 0;
                        }
                    }
                    voice_loop += 1;
                }
                cmd_count -= 1;
            } else {
                if batch_one(b.func, b.entry, b.value, rets, cmd_count as usize) < 0 {
                    return -1 - cmd_count;
                }
            }
            cmd_count += 1;
            loop_i += 1;
        }
        cmd_count
    }
}


// --- effects (effect.c) ---

/// Effect work-area sizes (words, PSX-descended table).
const EFFECT_SIZES: [u32; 10] = [
    0x1, 0x26C, 0x1F4, 0x484, 0x6FE, 0xADE, 0xF6C, 0x1804, 0x1804, 0x3C0,
];

/// Effect register parameter tables (160 words, 16 per mode).
const EFFECT_PARAMS: [u32; 160] = [
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00010001, 0x00000000, 0x00000000,
    0x00000000, 0x00010001, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x005B007D, 0x54B86D80, 0x0000BED0, 0xBA800000, 0x53005800, 0x033304D6, 0x022703F0, 0x01EF0374,
    0x01B70336, 0x01B60335, 0x01B50334, 0x01B50334, 0x01B50334, 0x013601B4, 0x005C00B8, 0x80008000,
    0x00250033, 0x4FA870F0, 0x4410BCE0, 0x9C00C0F0, 0x4EC05280, 0x031B03E4, 0x02AF03A4, 0x02660372,
    0x025D031C, 0x018E025C, 0x0135022F, 0x00B701D2, 0x00B5018F, 0x008000B4, 0x0026004C, 0x80008000,
    0x007F00B1, 0x4FA870F0, 0x4510BCE0, 0xB4C0BEF0, 0x4EC05280, 0x076B0904, 0x065F0824, 0x061607A2,
    0x05ED076C, 0x042E05EC, 0x0305050F, 0x02B70462, 0x0265042F, 0x01B20264, 0x00800100, 0x80008000,
    0x00A900E3, 0x4FA86F60, 0x4510BCE0, 0xA680BEF0, 0x52C05680, 0x0B580DFB, 0x0A3C0D09, 0x09730BD9,
    0x08DA0B59, 0x05E908D9, 0x04B007EC, 0x03D206EF, 0x031D05EA, 0x0238031C, 0x00AA0154, 0x80008000,
    0x013901A5, 0x50006000, 0xB8004C00, 0xC000BC00, 0x5C006000, 0x11BB15BA, 0x10BD14C2, 0x0DC111BC,
    0x0DC311C0, 0x09C10DC0, 0x07C10BC4, 0x06CD0A00, 0x05C109C2, 0x041A05C0, 0x013A0274, 0x80008000,
    0x0231033D, 0x50007E00, 0xB000B400, 0xB0004C00, 0x54006000, 0x1A311ED6, 0x183B1D14, 0x16B21BC2,
    0x15EF1A32, 0x105515EE, 0x0F2D1334, 0x0C5D11F6, 0x0AE11056, 0x07A20AE0, 0x02320464, 0x80008000,
    0x00030003, 0x7FFF7FFF, 0x00000000, 0x81000000, 0x00000000, 0x0FFD1FFD, 0x00091009, 0x00000000,
    0x00091009, 0x1FFF1FFF, 0x1FFE1FFE, 0x1FFE1FFE, 0x1FFE1FFE, 0x10041008, 0x00040008, 0x80008000,
    0x00030003, 0x7FFF7FFF, 0x00000000, 0x00000000, 0x00000000, 0x0FFD1FFD, 0x00091009, 0x00000000,
    0x00091009, 0x1FFF1FFF, 0x1FFE1FFE, 0x1FFE1FFE, 0x1FFE1FFE, 0x10041008, 0x00040008, 0x80008000,
    0x00130017, 0x4FA870F0, 0x4510BCE0, 0x8500BEF0, 0x54C05F80, 0x02AF0371, 0x01DF02E5, 0x01D702B0,
    0x026A0358, 0x011E01D6, 0x00B1012D, 0x0059011F, 0x00E301A0, 0x00400058, 0x00140028, 0x80008000,
];

#[inline(never)]
fn set_effect_register(base: u32, val: u32) {
    w16(base, (val >> 14) as u16);
    w16(base + 2, (val << 2) as u16);
}

#[inline(never)]
fn set_effect_data(mode_data: *const u16, core: u32) {
    unsafe {
        set_effect_register(r_off(core, 0x04), *mode_data as u32);
        set_effect_register(r_off(core, 0x08), *mode_data.add(1) as u32);
        let mut i = 0;
        while i < 8 {
            w16(p_off(core, 0x14) + (i as u32) * 2, *mode_data.add(2 + i));
            i += 1;
        }
        let mut i = 0;
        while i < 20 {
            set_effect_register(
                r_off(core, 0x0C) + (i as u32) * 4,
                *mode_data.add(10 + i) as u32,
            );
            i += 1;
        }
        w16(p_off(core, 0x24), *mode_data.add(30));
        w16(p_off(core, 0x26), *mode_data.add(31));
    }
}

/// `sceSdClearEffectWorkArea` (libsd ordinal 25).
#[no_mangle]
pub extern "C" fn sceSdClearEffectWorkArea(core_in: i32, chan_in: i32, effect_type: i32) -> i32 {
    unsafe {
        let d = inner();
        if effect_type > 9 {
            return -1;
        }
        if effect_type != 0 {
            let core = (core_in & 1) as usize;
            let chan = (chan_in & 1) as usize;
            let mut effect_size = (EFFECT_SIZES[effect_type as usize] << 4) as i32;
            let mut effect_addr = get_eea(core as i32) - (effect_size as u32 - 2);
            let mut aligned_addr = 0u32;
            if effect_size & 127 != 0 {
                effect_size &= !127;
                aligned_addr = get_eea(core as i32) - (effect_size as u32 - 2);
            }
            let old_iomode = (*d).voice_trans_io_mode[chan];
            if (*d).voice_trans_io_mode[chan] == 1 {
                (*d).voice_trans_io_mode[chan] = 0;
            }
            let old_handler = (*d).trans_handlers[chan];
            if (*d).trans_handlers[chan].is_some() {
                (*d).trans_handlers[chan] = None;
            }
            let old_callback = (*d).trans_callbacks[chan];
            if (*d).trans_callbacks[chan].is_some() {
                (*d).trans_callbacks[chan] = None;
            }
            if aligned_addr != 0 {
                let clear = clear_effect_data_ptr();
                sceSdVoiceTrans(
                    chan as i16,
                    0,
                    clear as *mut u8,
                    effect_addr as *mut u32,
                    64,
                );
                sceSdVoiceTransStatus(chan as i16, 1);
                effect_addr = aligned_addr;
            }
            let mut remaining = effect_size;
            while remaining > 0 {
                let size = if (remaining as u32) < 1024 {
                    remaining as u32
                } else {
                    1024
                };
                sceSdVoiceTrans(
                    chan as i16,
                    0,
                    clear_effect_data_ptr() as *mut u8,
                    effect_addr as *mut u32,
                    size,
                );
                sceSdVoiceTransStatus(chan as i16, 1);
                remaining -= 1024;
                effect_addr += 1024;
            }
            (*d).voice_trans_io_mode[chan] = old_iomode;
            if let Some(h) = old_handler {
                (*d).trans_handlers[chan] = Some(h);
            }
            if let Some(cb) = old_callback {
                (*d).trans_callbacks[chan] = Some(cb);
            }
        }
    }
    0
}

/// Zero-fill work area source (effect.c `ClearEffectData`).
static CLEAR_EFFECT_DATA: [u32; 256] = [0; 256];

#[inline(never)]
fn clear_effect_data_ptr() -> *const u32 {
    core::hint::black_box(core::ptr::addr_of!(CLEAR_EFFECT_DATA)) as *const u32
}

/// `sceSdSetEffectAttr` (libsd ordinal 23).
#[no_mangle]
pub extern "C" fn sceSdSetEffectAttr(core_in: i32, attr: *const SdEffectAttr) -> i32 {
    unsafe {
        let d = inner();
        let mut mode = (*attr).mode as u32;
        let mut clearram = 0u32;
        let mut last_mode = 0i32;
        let core = (core_in & 1) as usize;
        let core_u = core as u32;
        if mode & SD_EFFECT_MODE_CLEAR as u32 != 0 {
            mode &= !(SD_EFFECT_MODE_CLEAR as u32);
            clearram = 1;
            last_mode = (*d).effect_attr[core].mode;
        }
        if mode > 9 {
            return -1;
        }
        (*d).effect_addr[core] = get_eea(core as i32) - ((EFFECT_SIZES[mode as usize] << 4) - 2);
        let mut mode_data = [0u16; 32];
        let src = EFFECT_PARAMS.as_ptr().add(mode as usize * 16) as *const u16;
        let mut k = 0;
        while k < 32 {
            mode_data[k] = *src.add(k);
            k += 1;
        }
        (*d).effect_attr[core] = *attr;
        (*d).effect_attr[core].core = core as i32;
        match mode {
            7 => {
                // SD_EFFECT_MODE_ECHO
                (*d).effect_attr[core].feedback = 0x80;
                (*d).effect_attr[core].delay = 0x80;
            }
            8 => {
                (*d).effect_attr[core].feedback = 0;
                (*d).effect_attr[core].delay = 0x80;
            }
            _ => {
                (*d).effect_attr[core].feedback = 0;
                (*d).effect_attr[core].delay = 0;
            }
        }
        if mode == 8 || mode == 7 {
            let delay = (((*attr).delay + 1) << 5) as u16;
            let feedback = ((((*attr).feedback << 7) + (*attr).feedback) << 1) as u16;
            mode_data[7] = feedback;
            mode_data[10] = (delay << 1).wrapping_sub(mode_data[0]);
            mode_data[11] = delay.wrapping_sub(mode_data[1]);
            mode_data[16] = mode_data[17].wrapping_add(delay);
            mode_data[12] = mode_data[13].wrapping_add(delay);
            mode_data[27] = mode_data[29].wrapping_add(delay);
            mode_data[26] = mode_data[28].wrapping_add(delay);
        }
        let mut effects_disabled = 0;
        if r16(core_attr_off(core_u)) & SD_ENABLE_EFFECTS != 0 {
            effects_disabled = 1;
            and16(core_attr_off(core_u), !SD_ENABLE_EFFECTS);
        }
        if effects_disabled != 0 && clearram != 0 {
            sceSdClearEffectWorkArea(core as i32, 0, last_mode);
        }
        w16(p_off(core_u, 0x04), (*attr).depth_l as u16);
        w16(p_off(core_u, 0x06), (*attr).depth_r as u16);
        set_effect_data(mode_data.as_ptr(), core_u);
        set_esa(core as i32, (*d).effect_addr[core]);
        if clearram != 0 {
            sceSdClearEffectWorkArea(core as i32, 0, mode as i32);
        }
        if effects_disabled != 0 {
            or16(core_attr_off(core_u), SD_ENABLE_EFFECTS);
        }
    }
    0
}

/// `sceSdGetEffectAttr` (libsd ordinal 24).
#[no_mangle]
pub extern "C" fn sceSdGetEffectAttr(core_in: i32, attr: *mut SdEffectAttr) {
    unsafe {
        *attr = (*inner()).effect_attr[(core_in & 1) as usize];
    }
}

// --- handler registration ---

/// `sceSdSetSpu2IntrHandler` (libsd ordinal 27).
#[no_mangle]
pub extern "C" fn sceSdSetSpu2IntrHandler(
    handler: Option<SdSpu2IntrHandler>,
    data: *mut c_void,
) -> Option<SdSpu2IntrHandler> {
    unsafe {
        let d = inner();
        let old = (*d).spu2_handler;
        (*d).spu2_handler = handler;
        (*d).spu2_intr_data = data;
        old
    }
}

/// `sceSdSetTransIntrHandler` (libsd ordinal 26).
#[no_mangle]
pub extern "C" fn sceSdSetTransIntrHandler(
    chan: i32,
    func: Option<SdTransIntrHandler>,
    data: *mut c_void,
) -> Option<SdTransIntrHandler> {
    unsafe {
        let d = inner();
        let c = (chan & 1) as usize;
        let old = (*d).trans_handlers[c];
        (*d).trans_handlers[c] = func;
        (*d).trans_intr_data[c].data = data;
        old
    }
}

/// `sceSdSetTransCallback` (libsd ordinal 21).
#[no_mangle]
pub extern "C" fn sceSdSetTransCallback(
    core_in: i32,
    cb: Option<SdIntrCallback>,
) -> Option<SdIntrCallback> {
    unsafe {
        let d = inner();
        let c = (core_in & 1) as usize;
        let old = (*d).trans_callbacks[c];
        (*d).trans_callbacks[c] = cb;
        old
    }
}

/// `sceSdSetIRQCallback` (libsd ordinal 22).
#[no_mangle]
pub extern "C" fn sceSdSetIRQCallback(cb: Option<SdIntrCallback>) -> Option<SdIntrCallback> {
    unsafe {
        let d = inner();
        let old = (*d).spu2_callback;
        (*d).spu2_callback = cb;
        old
    }
}

// --- Sony v1.5 extras (documented extension) ---

/// `sceSdGetTransIntrHandlerArgument` (libsd ordinal 28).
#[no_mangle]
pub extern "C" fn sceSdGetTransIntrHandlerArgument(chan: i32) -> *mut c_void {
    unsafe { (*inner()).trans_intr_data[(chan & 1) as usize].data }
}

/// `sceSdGetSpu2IntrHandlerArgument` (libsd ordinal 29).
#[no_mangle]
pub extern "C" fn sceSdGetSpu2IntrHandlerArgument() -> *mut c_void {
    unsafe { (*inner()).spu2_intr_data }
}

/// `sceSdStopTrans` (libsd ordinal 30).
#[no_mangle]
pub extern "C" fn sceSdStopTrans(chan: i32) -> u32 {
    dma_stop((chan & 1) as u32)
}

/// `sceSdCleanEffectWorkArea` (libsd ordinal 31): alias of the
/// clear routine on the channel matching the core (Sony
/// behaviour approximated; documented).
#[no_mangle]
pub extern "C" fn sceSdCleanEffectWorkArea(core: i32, chan: i32, effect_type: i32) -> i32 {
    sceSdClearEffectWorkArea(core, chan, effect_type)
}

/// `sceSdSetEffectMode` (libsd ordinal 32): alias of SetEffectAttr.
#[no_mangle]
pub extern "C" fn sceSdSetEffectMode(core: i32, attr: *const SdEffectAttr) -> i32 {
    sceSdSetEffectAttr(core, attr)
}

/// `sceSdSetEffectModeParams` (libsd ordinal 33): alias.
#[no_mangle]
pub extern "C" fn sceSdSetEffectModeParams(core: i32, attr: *const SdEffectAttr) -> i32 {
    sceSdSetEffectAttr(core, attr)
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `libsd` v1.4 export table (defined in asm below).
    static _exp_libsd: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_libsd))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(exp_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    init_spu2();
    MODULE_RESIDENT_END
}

// libsd v1.4 export table (upstream exports.tab) extended with
// the v1.5 entries 28-33 that sdrdrv links against.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_libsd\n",
    "_exp_libsd:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0104\n",
    ".short 0\n",
    ".ascii \"libsd\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word sceSdQuit\n",
    ".word _retonly\n",
    ".word sceSdInit\n",
    ".word sceSdSetParam\n",
    ".word sceSdGetParam\n",
    ".word sceSdSetSwitch\n",
    ".word sceSdGetSwitch\n",
    ".word sceSdSetAddr\n",
    ".word sceSdGetAddr\n",
    ".word sceSdSetCoreAttr\n",
    ".word sceSdGetCoreAttr\n",
    ".word sceSdNote2Pitch\n",
    ".word sceSdPitch2Note\n",
    ".word sceSdProcBatch\n",
    ".word sceSdProcBatchEx\n",
    ".word sceSdVoiceTrans\n",
    ".word sceSdBlockTrans\n",
    ".word sceSdVoiceTransStatus\n",
    ".word sceSdBlockTransStatus\n",
    ".word sceSdSetTransCallback\n",
    ".word sceSdSetIRQCallback\n",
    ".word sceSdSetEffectAttr\n",
    ".word sceSdGetEffectAttr\n",
    ".word sceSdClearEffectWorkArea\n",
    ".word sceSdSetTransIntrHandler\n",
    ".word sceSdSetSpu2IntrHandler\n",
    ".word sceSdGetTransIntrHandlerArgument\n",
    ".word sceSdGetSpu2IntrHandlerArgument\n",
    ".word sceSdStopTrans\n",
    ".word sceSdCleanEffectWorkArea\n",
    ".word sceSdSetEffectMode\n",
    ".word sceSdSetEffectModeParams\n",
    ".word 0\n",
);
