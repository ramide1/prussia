//! `sbus_driver` IOP module (ps2sdk `common/sbus` IOP side port, v1.1):
//! SBUS register access, SBUS interrupt dispatch, SIF2 DMA transfers and
//! the SIF2 command protocol to the EE. Exports (`sbus` v1.1):
//! `_start` (0), `_stop` (2), `SBUS_init` (4), `SBUS_deinit` (5),
//! `SBUS_set_irq_handler` (6), `SBUS_rem_irq_handler` (7),
//! `SBUS_get_reg` (8), `SBUS_set_reg` (9), `SBUS_interrupt_remote` (10),
//! `SBUS_check_intr` (11), `SIF2_init` (12), `SIF2_deinit` (13),
//! `SIF2_set_dma` (14), `SIF2_sync_dma` (15), `SIF2_init_cmd` (16),
//! `SIF2_set_cmd_handler` (17), `SIF2_rem_cmd_handler` (18),
//! `SIF2_send_cmd` (19).
//!
//! Transliteration of `common/sbus/src/{iop_sbus.c,iop_sif2.c,sif2cmd.c,
//! ps2_sbus.c}` (AFL 2.0, ps2dev). The SBUS/DMAC/SIF registers are the
//! IOP MMIO addresses from `iop_regs.h`; the register read/write
//! helpers keep the upstream double-read stability loop.
//!
//! Deviations: the whole mutable driver state lives in one `State`
//! struct reached through a `black_box` accessor (srxfixup IRX1 needs
//! adjacent HI16/LO16 pairs); `memcpy` is a byte loop. The IOP side has
//! no `WriteBackDCache` (that is the EE path).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, DisableIntr, EnableIntr, RegisterIntrHandler,
    RegisterLibraryEntries, ReleaseIntrHandler, ReleaseLibraryEntries,
};
use prussia_iop_rt::imports::{printf, IrxExportTable};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("sbus_driver", 1, 0);

// ---- register addresses (iop_regs.h / ps2_reg_defs.h) ------------------

/// `R_IOP_SBUS(reg)` base (`A_IOP_SBUS_REG_BASE`).
const IOP_SBUS_REG_BASE: u32 = 0xBD00_0000;
/// `PS2_SBUS_MS_FLAG`.
const PS2_SBUS_MS_FLAG: u32 = 2;
/// `PS2_SBUS_SM_FLAG`.
const PS2_SBUS_SM_FLAG: u32 = 3;
/// `PS2_SBUS_REG4`.
const PS2_SBUS_REG4: u32 = 4;
/// `PS2_IRQ_SBUS`.
const PS2_IRQ_SBUS: i32 = 1;
/// `R_IOP_IRQ_CTRL`.
const R_IOP_IRQ_CTRL: *mut u32 = 0xBF80_1450 as *mut u32;
/// `R_IOP_I_STAT`.
const R_IOP_I_STAT: *mut u32 = 0xBF80_1070 as *mut u32;
/// `R_IOP_I_MASK`.
const R_IOP_I_MASK: *mut u32 = 0xBF80_1074 as *mut u32;
/// `R_IOP_D2_MADR`.
const R_IOP_D2_MADR: *mut u32 = 0xBF80_10A0 as *mut u32;
/// `R_IOP_D2_BCR`.
const R_IOP_D2_BCR: *mut u32 = 0xBF80_10A4 as *mut u32;
/// `R_IOP_D2_BCR_BS`.
const R_IOP_D2_BCR_BS: *mut u16 = 0xBF80_10A4 as *mut u16;
/// `R_IOP_D2_BCR_BC`.
const R_IOP_D2_BCR_BC: *mut u16 = 0xBF80_10A6 as *mut u16;
/// `R_IOP_D2_CHCR`.
const R_IOP_D2_CHCR: *mut u32 = 0xBF80_10A8 as *mut u32;
/// `R_IOP_DPCR`.
const R_IOP_DPCR: *mut u32 = 0xBF80_10F0 as *mut u32;
/// `IOP_I_STAT_SBUS`.
const IOP_I_STAT_SBUS: u32 = 1 << 1;
/// `IOP_CHCR_30`.
const IOP_CHCR_30: u32 = 1 << 30;
/// `IOP_CHCR_TR`.
const IOP_CHCR_TR: u32 = 1 << 24;
/// `IOP_IRQ_DMA_SIF2` (intrman.h).
const IOP_IRQ_DMA_SIF2: i32 = 0x22;
/// `PS2_DMA_TO_MEM`.
const PS2_DMA_TO_MEM: u32 = 0;
/// `PS2_DMA_FROM_MEM`.
const PS2_DMA_FROM_MEM: u32 = 1;
/// `SIF2_MAX_CMD_HANDLERS`.
const SIF2_MAX_CMD_HANDLERS: usize = 32;
/// `SIF2_XFER_CHUNK_SIZE`.
const SIF2_XFER_CHUNK_SIZE: u32 = 128;
/// `SBUS_IRQ_XFER`.
const SBUS_IRQ_XFER: i32 = 30;
/// `SBUS_IRQ_EXEC`.
const SBUS_IRQ_EXEC: i32 = 31;
/// `SIF2_CMD_SET_XFER_PARAMS`.
const SIF2_CMD_SET_XFER_PARAMS: i32 = 0;
/// `SIF2_XFER_RECV`.
const SIF2_XFER_RECV: u32 = 0;
/// `SIF2_XFER_SEND`.
const SIF2_XFER_SEND: u32 = 1;

// ---- public protocol types (ps2_sbus.h) --------------------------------

/// `SBUS_IrqHandlerFunc`.
pub type SbusIrqHandlerFunc = extern "C" fn(irq: i32, param: *mut c_void);

/// `SBUS_IrqHandler`.
#[repr(C)]
#[derive(Clone, Copy)]
struct SbusIrqHandler {
    func: Option<SbusIrqHandlerFunc>,
    param: *mut c_void,
}

/// `SIF2_CmdPkt`.
#[repr(C)]
pub struct Sif2CmdPkt {
    /// 32-bit command id.
    pub cid: u32,
    /// 32-bit size of command packet.
    pub size: u32,
    /// 32-bit remote address of parameters.
    pub extra: u32,
    /// 32-bit size of remote parameters.
    pub extra_size: u32,
}

/// `SIF2_CmdHandlerFunc`.
pub type Sif2CmdHandlerFunc = extern "C" fn(pkt: *mut Sif2CmdPkt, param: *mut c_void);

/// `SIF2_CmdHandler`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sif2CmdHandler {
    func: Option<Sif2CmdHandlerFunc>,
    param: *mut c_void,
}

/// 512-byte command buffer, 16-byte aligned (`DMA_BUF_ALIGNMENT` on
/// the IOP).
#[repr(C, align(16))]
struct DmaCmdBuf([u32; 128]);

/// All mutable driver state.
struct State {
    irq_handlers: [SbusIrqHandler; 32],
    cmd_handlers: [Sif2CmdHandler; SIF2_MAX_CMD_HANDLERS],
    dma_cmd_buf: DmaCmdBuf,
    req_type: u32,
    req_addr: u32,
    req_size: u32,
    cmd_inited: i32,
    sbus_init: i32,
    sif2_inited: i32,
    xfer_addr: u32,
    xfer_size: u32,
    xfer_attr: u32,
    xfer_chunk_size: u32,
    xfer_cb: Option<extern "C" fn()>,
}

static mut STATE: State = State {
    irq_handlers: [SbusIrqHandler {
        func: None,
        param: core::ptr::null_mut(),
    }; 32],
    cmd_handlers: [Sif2CmdHandler {
        func: None,
        param: core::ptr::null_mut(),
    }; SIF2_MAX_CMD_HANDLERS],
    dma_cmd_buf: DmaCmdBuf([0; 128]),
    req_type: 0,
    req_addr: 0,
    req_size: 0,
    cmd_inited: 0,
    sbus_init: 0,
    sif2_inited: 0,
    xfer_addr: 0,
    xfer_size: 0,
    xfer_attr: 0,
    xfer_chunk_size: 0,
    xfer_cb: None,
};

/// `black_box` accessor for the driver state (single HI16/LO16 pair).
#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

// ---- helpers -----------------------------------------------------------

/// Format for [`printf_msg`], reached through a function so the
/// merged string constant yields one adjacent HI16/LO16 pair.
#[inline(never)]
fn fmt_ss() -> *const u8 {
    core::hint::black_box(b"%s%s\0".as_ptr())
}

/// `printf` on a constant message (two `%s` keep LLVM from turning it
/// into a `puts` call, which is not imported).
fn printf_msg(msg: *const u8) {
    unsafe {
        // second %s: the empty tail of `msg` (avoids another merged
        // string constant)
        printf(fmt_ss(), msg, msg.add(strlen(msg)));
    }
}

fn memcpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        unsafe {
            *dst.add(i) = *src.add(i);
        }
        i += 1;
    }
}

fn strlen(s: *const u8) -> usize {
    let mut n = 0;
    unsafe {
        while *s.add(n) != 0 {
            n += 1;
        }
    }
    n
}

/// `R_LOCAL_SBUS(reg)`.
fn sbus_reg(reg: u32) -> *mut u32 {
    (IOP_SBUS_REG_BASE + reg * 0x10) as *mut u32
}

/// `_get_reg`: read twice until stable.
fn get_reg(reg: *mut u32) -> u32 {
    unsafe {
        let mut v2 = core::ptr::read_volatile(reg);
        loop {
            let v1 = v2;
            v2 = core::ptr::read_volatile(reg);
            if v1 == v2 {
                return v1;
            }
        }
    }
}

/// `_set_reg`: write then wait for stability.
fn set_reg(reg: *mut u32, val: u32) {
    unsafe {
        core::ptr::write_volatile(reg, val);
    }
    get_reg(reg);
}

// ---- SBUS (ps2_sbus.c) --------------------------------------------------

/// `SBUS_get_reg` (export 8).
#[no_mangle]
pub extern "C" fn SBUS_get_reg(reg_no: i32) -> u32 {
    get_reg(sbus_reg(reg_no as u32))
}

/// `SBUS_set_reg` (export 9).
#[no_mangle]
pub extern "C" fn SBUS_set_reg(reg_no: i32, val: u32) {
    set_reg(sbus_reg(reg_no as u32), val);
}

/// `__local_sbus_irq_handler`.
extern "C" fn local_sbus_irq_handler() -> i32 {
    // LR_FLAG on the IOP is SM_FLAG; RL_FLAG is MS_FLAG.
    let mut flag = SBUS_get_reg(PS2_SBUS_SM_FLAG as i32);
    let mut irq: i32 = 31;
    while flag != 0 && irq >= 0 {
        if flag & (1 << irq) != 0 {
            let h = unsafe { (*st()).irq_handlers[irq as usize] };
            if let Some(f) = h.func {
                f(irq, h.param);
            }
            SBUS_set_reg(PS2_SBUS_SM_FLAG as i32, 1 << irq);
            flag ^= 1 << irq;
        }
        irq -= 1;
    }
    1
}

/// `SBUS_set_irq_handler` (export 6).
#[no_mangle]
pub extern "C" fn SBUS_set_irq_handler(
    irq: i32,
    func: Option<SbusIrqHandlerFunc>,
    param: *mut c_void,
) -> *mut c_void {
    let mut rv: *mut c_void = core::ptr::null_mut();
    if irq < 32 {
        let mut oldi: i32 = 0;
        unsafe {
            CpuSuspendIntr(&mut oldi);
            let s = st();
            rv = (*s).irq_handlers[irq as usize].func.map(|f| f as *mut c_void).unwrap_or(core::ptr::null_mut());
            (*s).irq_handlers[irq as usize].func = func;
            (*s).irq_handlers[irq as usize].param = param;
            CpuResumeIntr(oldi);
        }
    }
    rv
}

/// `SBUS_rem_irq_handler` (export 7).
#[no_mangle]
pub extern "C" fn SBUS_rem_irq_handler(irq: i32) -> i32 {
    if irq < 32 {
        let mut oldi: i32 = 0;
        unsafe {
            CpuSuspendIntr(&mut oldi);
            let s = st();
            (*s).irq_handlers[irq as usize].func = None;
            (*s).irq_handlers[irq as usize].param = core::ptr::null_mut();
            CpuResumeIntr(oldi);
        }
        return 0;
    }
    -1
}

/// `SBUS_init` (export 4).
#[no_mangle]
pub extern "C" fn SBUS_init() -> i32 {
    unsafe {
        let s = st();
        if (*s).sbus_init != 0 {
            return -1;
        }
        let mut old_intr_state: i32 = 0;
        CpuSuspendIntr(&mut old_intr_state);
        DisableIntr(PS2_IRQ_SBUS);
        ReleaseIntrHandler(PS2_IRQ_SBUS, core::ptr::null(), core::ptr::null_mut());
        for i in 0..32 {
            (*s).irq_handlers[i].func = None;
            (*s).irq_handlers[i].param = core::ptr::null_mut();
        }
        RegisterIntrHandler(
            PS2_IRQ_SBUS,
            1,
            local_sbus_irq_handler as *const c_void,
            core::ptr::null_mut(),
        );
        EnableIntr(PS2_IRQ_SBUS);
        CpuResumeIntr(old_intr_state);
        (*s).sbus_init = 1;
    }
    0
}

/// `SBUS_deinit` (export 5).
#[no_mangle]
pub extern "C" fn SBUS_deinit() -> i32 {
    unsafe {
        let s = st();
        if (*s).sbus_init == 0 {
            return -1;
        }
        let mut old_intr_state: i32 = 0;
        CpuSuspendIntr(&mut old_intr_state);
        DisableIntr(PS2_IRQ_SBUS);
        ReleaseIntrHandler(PS2_IRQ_SBUS, core::ptr::null(), core::ptr::null_mut());
        CpuResumeIntr(old_intr_state);
        (*s).sbus_init = 0;
    }
    0
}

/// `SBUS_interrupt_remote` (export 10).
#[no_mangle]
pub extern "C" fn SBUS_interrupt_remote(irq: i32) -> i32 {
    unsafe {
        // wait for remote to clear "irq" bit
        while SBUS_get_reg(PS2_SBUS_MS_FLAG as i32) & (1 << irq) != 0 {}
        // set the SBUS "irq" bit for remote interrupt.
        SBUS_set_reg(PS2_SBUS_MS_FLAG as i32, 1 << irq);
        // cause SBUS interrupt on remote.
        *R_IOP_IRQ_CTRL |= 1 << PS2_IRQ_SBUS;
        // clear the SBUS interrupt on remote.
        *R_IOP_IRQ_CTRL &= !(1 << PS2_IRQ_SBUS);
    }
    irq
}

/// `SBUS_check_intr` (export 11).
#[no_mangle]
pub extern "C" fn SBUS_check_intr() {
    unsafe {
        if *R_IOP_I_MASK & IOP_I_STAT_SBUS == 0 {
            *R_IOP_I_MASK |= IOP_I_STAT_SBUS;
        }
        if *R_IOP_I_STAT & IOP_I_STAT_SBUS != 0 {
            local_sbus_irq_handler();
            *R_IOP_I_STAT &= !IOP_I_STAT_SBUS;
        }
    }
}

// ---- SIF2 DMA (iop_sif2.c) ---------------------------------------------

/// `SIF2_RestartDma`.
fn sif2_restart_dma() -> i32 {
    unsafe {
        let s = st();
        if get_reg(sbus_reg(PS2_SBUS_REG4)) & 0x80 == 0 {
            set_reg(sbus_reg(PS2_SBUS_REG4), 0x80);
        }
        core::ptr::write_volatile(R_IOP_D2_CHCR, 0);
        let _ = core::ptr::read_volatile(R_IOP_D2_CHCR);
        core::ptr::write_volatile(R_IOP_D2_MADR, (*s).xfer_addr & 0x00FF_FFFF);
        (*s).xfer_chunk_size = if (*s).xfer_size > SIF2_XFER_CHUNK_SIZE {
            SIF2_XFER_CHUNK_SIZE
        } else {
            (*s).xfer_size
        };
        let mut bs = ((*s).xfer_chunk_size + 3) / 4;
        if bs > 32 {
            bs = 32;
        }
        let bc = ((*s).xfer_chunk_size + (bs * 4 - 1)) / (bs * 4);
        core::ptr::write_volatile(R_IOP_D2_BCR_BS, bs as u16);
        core::ptr::write_volatile(R_IOP_D2_BCR_BC, bc as u16);
        core::ptr::write_volatile(R_IOP_D2_CHCR, (*s).xfer_attr);
        let _ = core::ptr::read_volatile(R_IOP_D2_CHCR);
    }
    0
}

/// `SIF2_sync_dma` (export 15).
#[no_mangle]
pub extern "C" fn SIF2_sync_dma() {
    unsafe {
        let s = st();
        loop {
            if core::ptr::read_volatile(R_IOP_D2_CHCR) & IOP_CHCR_TR == 0 {
                if (*s).xfer_addr != 0 && (*s).xfer_size > 0 {
                    (*s).xfer_addr += (*s).xfer_chunk_size;
                    (*s).xfer_size -= (*s).xfer_chunk_size;
                }
                if (*s).xfer_addr != 0 && (*s).xfer_size > 0 {
                    sif2_restart_dma();
                } else {
                    (*s).xfer_addr = 0;
                    (*s).xfer_size = 0;
                    if let Some(cb) = (*s).xfer_cb {
                        cb();
                    }
                    return;
                }
            }
        }
    }
}

/// `SIF2_set_dma` (export 14).
#[no_mangle]
pub extern "C" fn SIF2_set_dma(addr: u32, size: u32, attr: u32) -> i32 {
    unsafe {
        let s = st();
        // just a precaution...
        while core::ptr::read_volatile(R_IOP_D2_CHCR) & IOP_CHCR_TR != 0 {}
        let size = ((size + 3) / 4) * 4;
        (*s).xfer_addr = addr;
        (*s).xfer_size = size;
        let mut attr = attr;
        if attr & PS2_DMA_FROM_MEM == 0 {
            attr |= IOP_CHCR_30;
        }
        (*s).xfer_attr = IOP_CHCR_TR | attr;
        sif2_restart_dma();
    }
    0
}

/// `SIF2_init` (export 12).
#[no_mangle]
pub extern "C" fn SIF2_init() -> i32 {
    unsafe {
        let s = st();
        if (*s).sif2_inited != 0 {
            return -1;
        }
        let mut old_stat: i32 = 0;
        CpuSuspendIntr(&mut old_stat);
        core::ptr::write_volatile(R_IOP_D2_CHCR, 0);
        // Enable DMA CH2
        if *R_IOP_DPCR & 0x0800 == 0 {
            *R_IOP_DPCR |= 0x0800;
            let _ = core::ptr::read_volatile(R_IOP_DPCR);
        }
        DisableIntr(IOP_IRQ_DMA_SIF2);
        CpuResumeIntr(old_stat);
        (*s).sif2_inited = 1;
    }
    0
}

/// `SIF2_deinit` (export 13).
#[no_mangle]
pub extern "C" fn SIF2_deinit() -> i32 {
    unsafe {
        let s = st();
        if (*s).sif2_inited == 0 {
            return -1;
        }
        let mut old_stat: i32 = 0;
        CpuSuspendIntr(&mut old_stat);
        core::ptr::write_volatile(R_IOP_D2_CHCR, 0);
        // Disable DMA CH2 (upstream sets the bit again; preserved).
        if *R_IOP_DPCR & 0x0800 != 0 {
            *R_IOP_DPCR |= 0x0800;
            let _ = core::ptr::read_volatile(R_IOP_DPCR);
        }
        DisableIntr(IOP_IRQ_DMA_SIF2);
        CpuResumeIntr(old_stat);
        (*s).sif2_inited = 0;
    }
    0
}

// ---- SIF2 command protocol (sif2cmd.c) ---------------------------------

/// `SIF2_set_cmd_handler` (export 17).
#[no_mangle]
pub extern "C" fn SIF2_set_cmd_handler(
    cid: i32,
    func: Option<Sif2CmdHandlerFunc>,
    param: *mut c_void,
) -> i32 {
    if cid < 0 || cid as usize >= SIF2_MAX_CMD_HANDLERS {
        return -1;
    }
    unsafe {
        let s = st();
        // return an error if a handler already exists (you must remove it first)
        if (*s).cmd_handlers[cid as usize].func.is_some() {
            return -2;
        }
        (*s).cmd_handlers[cid as usize].func = func;
        (*s).cmd_handlers[cid as usize].param = param;
    }
    0
}

/// `SIF2_rem_cmd_handler` (export 18).
#[no_mangle]
pub extern "C" fn SIF2_rem_cmd_handler(cid: i32) -> i32 {
    if cid < 0 || cid as usize >= SIF2_MAX_CMD_HANDLERS {
        return -1;
    }
    unsafe {
        let s = st();
        (*s).cmd_handlers[cid as usize].func = None;
        (*s).cmd_handlers[cid as usize].param = core::ptr::null_mut();
    }
    0
}

/// `_sif2_irq_xfer`.
extern "C" fn sif2_irq_xfer(_irq: i32, _param: *mut c_void) {
    unsafe {
        let s = st();
        if (*s).req_type == SIF2_XFER_RECV {
            // remote has requested us to receive a transfer from remote.
            SIF2_set_dma((*s).req_addr, (*s).req_size, PS2_DMA_TO_MEM);
        } else if (*s).req_type == SIF2_XFER_SEND {
            // remote has requested us to send a transfer to remote.
            SIF2_set_dma((*s).req_addr, (*s).req_size, PS2_DMA_FROM_MEM);
        }
    }
}

/// `_sif2_irq_exec`.
extern "C" fn sif2_irq_exec(_irq: i32, _param: *mut c_void) {
    unsafe {
        let s = st();
        // remote is waiting to DMA the command parameters
        let buf = core::ptr::addr_of_mut!((*s).dma_cmd_buf.0) as *mut u32;
        SIF2_set_dma(buf as u32, 512, PS2_DMA_TO_MEM);
        SIF2_sync_dma();
        let pkt = buf as *mut Sif2CmdPkt;
        let cid = (*pkt).cid as usize;
        if let Some(f) = (*s).cmd_handlers[cid].func {
            f(pkt, (*s).cmd_handlers[cid].param);
        }
    }
}

/// `SIF2_send_cmd` (export 19).
#[no_mangle]
pub extern "C" fn SIF2_send_cmd(cid: u32, extra: *mut c_void, extra_size: i32) {
    unsafe {
        let s = st();
        let buf = core::ptr::addr_of_mut!((*s).dma_cmd_buf.0) as *mut u32;
        let cmd = buf as *mut Sif2CmdPkt;
        (*cmd).cid = cid;
        (*cmd).size = core::mem::size_of::<Sif2CmdPkt>() as u32;
        (*cmd).extra = 0;
        (*cmd).extra_size = 0;
        if !extra.is_null() {
            if extra_size as usize <= 512 - core::mem::size_of::<Sif2CmdPkt>() {
                memcpy(
                    (buf as *mut u8).add(core::mem::size_of::<Sif2CmdPkt>()),
                    extra as *const u8,
                    extra_size as usize,
                );
                (*cmd).size += extra_size as u32;
            } else {
                (*cmd).extra = extra as u32;
                (*cmd).extra_size = extra_size as u32;
            }
        }
        // set up the DMA transfer to send the cmd packet to remote.
        SIF2_set_dma(buf as u32, 512, PS2_DMA_FROM_MEM);
        // interrupt the remote CPU with "EXEC".
        SBUS_interrupt_remote(SBUS_IRQ_EXEC);
        // wait for transfer to complete.
        SIF2_sync_dma();
        if (*cmd).extra != 0 {
            // set up the DMA transfer to send the extra data to remote.
            SIF2_set_dma((*cmd).extra, (*cmd).extra_size, PS2_DMA_FROM_MEM);
            // wait for transfer to complete.
            SIF2_sync_dma();
        }
    }
}

/// `_sif2_cmd_set_req_params`.
extern "C" fn sif2_cmd_set_req_params(cmd: *mut Sif2CmdPkt, _param: *mut c_void) {
    unsafe {
        let p = (cmd as *mut u32).add(4);
        let s = st();
        (*s).req_type = *p;
        (*s).req_addr = *p.add(1);
        (*s).req_size = *p.add(2);
    }
}

/// `SIF2_init_cmd` (export 16).
#[no_mangle]
pub extern "C" fn SIF2_init_cmd() -> i32 {
    unsafe {
        let s = st();
        if (*s).cmd_inited != 0 {
            return -1;
        }
        (*s).req_type = 0;
        (*s).req_addr = 0;
        (*s).req_size = 0;
        // init SIF2, if not already
        SIF2_init();
        SBUS_set_irq_handler(SBUS_IRQ_XFER, Some(sif2_irq_xfer), core::ptr::null_mut());
        SBUS_set_irq_handler(SBUS_IRQ_EXEC, Some(sif2_irq_exec), core::ptr::null_mut());
        SIF2_set_cmd_handler(SIF2_CMD_SET_XFER_PARAMS, Some(sif2_cmd_set_req_params), core::ptr::null_mut());
        (*s).cmd_inited = 1;
    }
    0
}

// ---- module entry ------------------------------------------------------

extern "C" {
    /// `sbus` v1.1 export table (defined in asm below).
    static _exp_sbus: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_sbus))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _stop(int argc, char *argv[])` (export 2).
#[no_mangle]
pub extern "C" fn _stop(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        ReleaseLibraryEntries(exp_ptr());
        SBUS_deinit();
        SIF2_deinit();
    }
    MODULE_NO_RESIDENT_END
}

/// `int _start(int argc, char *argv[])`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if SBUS_init() != 0 {
        printf_msg(b"IOP: SBUS_init() failed!\n\0".as_ptr());
        return MODULE_NO_RESIDENT_END;
    }
    if SIF2_init() != 0 {
        printf_msg(b"IOP: SIF2_init() failed!\n\0".as_ptr());
        return MODULE_NO_RESIDENT_END;
    }
    if SIF2_init_cmd() != 0 {
        printf_msg(b"IOP: SIF2_init_cmd() failed!\n\0".as_ptr());
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            printf_msg(b"IOP: Error registering SBUS library!\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
    }
    printf_msg(b"IOP: SBUS driver loaded!\n\0".as_ptr());
    MODULE_RESIDENT_END
}

// sbus v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sbus\n",
    "_exp_sbus:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sbus\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _stop\n",
    ".word _retonly\n",
    // 4
    ".word SBUS_init\n",
    ".word SBUS_deinit\n",
    ".word SBUS_set_irq_handler\n",
    ".word SBUS_rem_irq_handler\n",
    ".word SBUS_get_reg\n",
    ".word SBUS_set_reg\n",
    ".word SBUS_interrupt_remote\n",
    ".word SBUS_check_intr\n",
    // 12
    ".word SIF2_init\n",
    ".word SIF2_deinit\n",
    ".word SIF2_set_dma\n",
    ".word SIF2_sync_dma\n",
    // 16
    ".word SIF2_init_cmd\n",
    ".word SIF2_set_cmd_handler\n",
    ".word SIF2_rem_cmd_handler\n",
    ".word SIF2_send_cmd\n",
    ".word 0\n",
);