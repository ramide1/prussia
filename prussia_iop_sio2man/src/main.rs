//! `sio2man` IOP module (ps2sdk `iop/sio/sio2man` port): the SIO2
//! hardware driver for pads and memory cards, plus its library
//! exports (`sio2man` v2.7 and the legacy `sio2man1` v1.2 table)
//! that padman/mcman link against. Register-level port of
//! `sio2man.c` (526 lines): MMIO at `0xBF800000 + 0x8200`, IRQ 17,
//! DMA channels 11 (in) / 12 (out), transfer + interrupt
//! semaphores, sdk13x compatibility flags, multitap callbacks.
//! The `sio2log` cargo feature builds the upstream
//! `SIO2MAN_ENABLE_LOGGING` (SIO2LOG) flavor: binary transfer
//! logging to `host0:sio2.log` (see `log_*` below; one safety
//! deviation: the 10 KiB log buffer is bounds-checked where
//! upstream writes past it unchecked). The `nano` cargo
//! feature builds the sio2man-nano flavor (helper exports become
//! `_retonly` slots, as upstream `SIO2MAN_NANO`).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o sio2man.irx
//! target/iop/release/prussia_iop_sio2man`.
//!
//! NOTE on statics access: every access to `DATA` goes through the
//! `black_box` accessor below. `srxfixup` rejects a `R_MIPS_LO16`
//! without a paired `R_MIPS_HI16` and LLVM otherwise CSEs one `lui`
//! across several `addiu` uses of the same global address within a
//! function (see ramdrv/blink).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{DeleteSema, SignalSema, WaitSema};
#[cfg(feature = "sio2log")]
use prussia_iop_kernel::imports::{io_close, io_open, io_write};
use prussia_iop_kernel::sema::{Sema, SemaConfig};
use prussia_iop_rt::imports::{
    sceDisableDMAChannel, sceEnableDMAChannel, sceSetDMAPriority, sceSetSliceDMA, sceStartDMA,
    DMAC_FROM_MEM, DMAC_TO_MEM,
};
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

#[cfg(not(feature = "sio2log"))]
irx_id!("sio2man", 3, 17);
#[cfg(feature = "sio2log")]
irx_id!("sio2man_logger", 3, 17);

/// `IOP_IRQ_SIO2`.
const IRQ_SIO2: i32 = 17;
/// `IOP_DMAC_SIO2in`.
const DMAC_SIO2_IN: u32 = 11;
/// `IOP_DMAC_SIO2out`.
const DMAC_SIO2_OUT: u32 = 12;

/// SIO2 MMIO base (`0xBF800000 + 0x8200` in `iop_mmio_hwport_t`).
const SIO2_BASE: usize = 0xBF80_8200;
/// `send3_buf[N]` (register data) offset.
const REG_SEND3: usize = 0x00;
/// `send1_2_buf[N]` (port control registers) offset.
const REG_SEND1_2: usize = 0x40;
/// `out_fifo` offset.
const REG_OUT_FIFO: usize = 0x60;
/// `in_fifo` offset.
const REG_IN_FIFO: usize = 0x64;
/// `ctrl` offset.
const REG_CTRL: usize = 0x68;
/// `recv1` (stat6c) offset.
const REG_RECV1: usize = 0x6c;
/// `recv2` (stat70) offset.
const REG_RECV2: usize = 0x70;
/// `recv3` (stat74) offset.
const REG_RECV3: usize = 0x74;
/// `unk_78` offset.
const REG_UNK78: usize = 0x78;
/// `unk_7c` offset.
const REG_UNK7C: usize = 0x7c;
/// `stat` offset.
const REG_STAT: usize = 0x80;

fn reg32(off: usize) -> *mut u32 {
    (SIO2_BASE + off) as *mut u32
}

fn read32(off: usize) -> u32 {
    unsafe { core::ptr::read_volatile(reg32(off)) }
}

fn write32(off: usize, val: u32) {
    unsafe { core::ptr::write_volatile(reg32(off), val) }
}

/// One sliced-DMA argument (`struct _sio2_dma_arg`, 12 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Sio2DmaArg {
    /// IOP memory address.
    pub addr: *mut u8,
    /// Slice size.
    pub size: i32,
    /// Slice count.
    pub count: i32,
}

/// `sio2_transfer_data_t` (sio2man.h), 148 bytes.
#[repr(C)]
pub struct TransferData {
    /// Receive register 1 snapshot.
    pub stat6c: u32,
    /// Per-port control 1 values to load.
    pub port_ctrl1: [u32; 4],
    /// Per-port control 2 values to load.
    pub port_ctrl2: [u32; 4],
    /// Receive register 2 snapshot.
    pub stat70: u32,
    /// Register data words to load.
    pub regdata: [u32; 16],
    /// Receive register 3 snapshot.
    pub stat74: u32,
    /// Bytes to clock out through the FIFO.
    pub in_size: u32,
    /// Bytes to clock in from the FIFO.
    pub out_size: u32,
    /// Outgoing FIFO bytes.
    pub in_buf: *mut u8,
    /// Incoming FIFO bytes.
    pub out_buf: *mut u8,
    /// Optional sliced DMA for outgoing data.
    pub in_dma: Sio2DmaArg,
    /// Optional sliced DMA for incoming data.
    pub out_dma: Sio2DmaArg,
}

const _: () = assert!(core::mem::size_of::<TransferData>() == 148);
const _: () = assert!(core::mem::size_of::<Sio2DmaArg>() == 12);

/// Multitap change-slot callback (`sio2_mtap_change_slot_cb_t`).
pub type MtapChangeSlotCb = extern "C" fn(*mut i32) -> i32;
/// Multitap slot-max callback (`sio2_mtap_get_slot_max_cb_t`).
pub type MtapGetSlotMaxCb = extern "C" fn(i32) -> i32;
/// Multitap update callback (`sio2_mtap_update_slots_t`).
pub type MtapUpdateSlotsCb = extern "C" fn();

type IntrHandlerFn = extern "C" fn(*mut c_void) -> i32;

struct Inner {
    inited: bool,
    intr_sema: i32,
    transfer_sema: i32,
    sdk13x_curflag: i32,
    sdk13x_totalflag: i32,
    mtap_change_slot_cb: Option<MtapChangeSlotCb>,
    mtap_get_slot_max_cb: Option<MtapGetSlotMaxCb>,
    mtap_get_slot_max2_cb: Option<MtapGetSlotMaxCb>,
    mtap_update_slots_cb: Option<MtapUpdateSlotsCb>,
    intr_handler: IntrHandlerFn,
    intr_arg: *mut c_void,
}

static mut DATA: Inner = Inner {
    inited: false,
    intr_sema: -1,
    transfer_sema: -1,
    sdk13x_curflag: 0,
    sdk13x_totalflag: 0,
    mtap_change_slot_cb: None,
    mtap_get_slot_max_cb: None,
    mtap_get_slot_max2_cb: None,
    mtap_update_slots_cb: None,
    intr_handler: sio2_intr_handler,
    intr_arg: core::ptr::null_mut(),
};

fn data() -> &'static mut Inner {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(DATA));
    unsafe { &mut *p }
}

// --- register accessors (exported) ---

#[no_mangle]
pub extern "C" fn sio2_ctrl_set(val: u32) {
    write32(REG_CTRL, val);
}

#[no_mangle]
pub extern "C" fn sio2_ctrl_get() -> u32 {
    read32(REG_CTRL)
}

#[no_mangle]
pub extern "C" fn sio2_stat6c_get() -> u32 {
    read32(REG_RECV1)
}

#[no_mangle]
pub extern "C" fn sio2_portN_ctrl1_set(n: i32, val: u32) {
    write32(REG_SEND1_2 + (n as usize) * 8, val);
}

#[no_mangle]
pub extern "C" fn sio2_portN_ctrl1_get(n: i32) -> u32 {
    read32(REG_SEND1_2 + (n as usize) * 8)
}

#[no_mangle]
pub extern "C" fn sio2_portN_ctrl2_set(n: i32, val: u32) {
    write32(REG_SEND1_2 + (n as usize) * 8 + 4, val);
}

#[no_mangle]
pub extern "C" fn sio2_portN_ctrl2_get(n: i32) -> u32 {
    read32(REG_SEND1_2 + (n as usize) * 8 + 4)
}

#[no_mangle]
pub extern "C" fn sio2_stat70_get() -> u32 {
    read32(REG_RECV2)
}

#[no_mangle]
pub extern "C" fn sio2_regN_set(n: i32, val: u32) {
    write32(REG_SEND3 + (n as usize) * 4, val);
}

#[no_mangle]
pub extern "C" fn sio2_regN_get(n: i32) -> u32 {
    read32(REG_SEND3 + (n as usize) * 4)
}

#[no_mangle]
pub extern "C" fn sio2_stat74_get() -> u32 {
    read32(REG_RECV3)
}

#[no_mangle]
pub extern "C" fn sio2_unkn78_set(val: u32) {
    write32(REG_UNK78, val);
}

#[no_mangle]
pub extern "C" fn sio2_unkn78_get() -> u32 {
    read32(REG_UNK78)
}

#[no_mangle]
pub extern "C" fn sio2_unkn7c_set(val: u32) {
    write32(REG_UNK7C, val);
}

#[no_mangle]
pub extern "C" fn sio2_unkn7c_get() -> u32 {
    read32(REG_UNK7C)
}

#[no_mangle]
pub extern "C" fn sio2_data_out(val: u8) {
    unsafe { core::ptr::write_volatile((SIO2_BASE + REG_OUT_FIFO) as *mut u8, val) };
}

#[no_mangle]
pub extern "C" fn sio2_data_in() -> u8 {
    unsafe { core::ptr::read_volatile((SIO2_BASE + REG_IN_FIFO) as *const u8) }
}

#[no_mangle]
pub extern "C" fn sio2_stat_set(val: u32) {
    write32(REG_STAT, val);
}

#[no_mangle]
pub extern "C" fn sio2_stat_get() -> u32 {
    read32(REG_STAT)
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

#[no_mangle]
pub extern "C" fn sio2_set_ctrl_c() {
    sio2_ctrl_set(sio2_ctrl_get() | 0xC);
}

#[no_mangle]
pub extern "C" fn sio2_set_ctrl_1() {
    sio2_ctrl_set(sio2_ctrl_get() | 1);
}

#[no_mangle]
pub extern "C" fn sio2_wait_for_intr() {
    let id = data().intr_sema;
    if id >= 0 {
        unsafe { WaitSema(id) };
    }
}

#[no_mangle]
pub extern "C" fn sio2_set_intr_handler(
    handler: Option<IntrHandlerFn>,
    userdata: *mut c_void,
) {
    let d = data();
    let cur = d.intr_handler;
    let cur_arg = d.intr_arg;
    prussia_iop_kernel::intr::interrupts_free(|_| {
        let _ = prussia_iop_kernel::intr::disable(IRQ_SIO2);
        let _ = prussia_iop_kernel::intr::release_handler(IRQ_SIO2, cur, cur_arg);
        let (h, a): (IntrHandlerFn, *mut c_void) = match handler {
            Some(h) => (h, userdata),
            None => (sio2_intr_handler, d.intr_arg),
        };
        let _ = prussia_iop_kernel::intr::register_handler(IRQ_SIO2, 1, h, a);
        let _ = prussia_iop_kernel::intr::enable(IRQ_SIO2);
        d.intr_handler = h;
        d.intr_arg = a;
    });
}

extern "C" fn sio2_intr_handler(userdata: *mut c_void) -> i32 {
    sio2_stat_set(sio2_stat_get());
    let d = if userdata.is_null() {
        data()
    } else {
        let p = core::hint::black_box(userdata as *mut Inner);
        unsafe { &mut *p }
    };
    let id = d.intr_sema;
    if id >= 0 {
        let _ = Sema::i_signal_id(id);
    }
    1
}

// --- SIO2LOG logging (ps2sdk sio2man/src/log.c) ---
// Binary record stream to host0:sio2.log. Record types per
// include/log.h enum (LOG_HEADER=2 .. LOG_RESET=15).

/// `LOG_PAD_READY`.
#[cfg(feature = "sio2log")]
const LOG_PAD_READY: u8 = 3;
/// `LOG_TRS`.
#[cfg(feature = "sio2log")]
const LOG_TRS: u8 = 6;
/// `LOG_TRS_PD`.
#[cfg(feature = "sio2log")]
const LOG_TRS_PD: u8 = 7;
/// `LOG_TRS_RD`.
#[cfg(feature = "sio2log")]
const LOG_TRS_RD: u8 = 8;
/// `LOG_TRS_DATA`.
#[cfg(feature = "sio2log")]
const LOG_TRS_DATA: u8 = 9;
/// `LOG_TRS_DMA_IN`.
#[cfg(feature = "sio2log")]
const LOG_TRS_DMA_IN: u8 = 10;
/// `LOG_TRS_DMA_OUT`.
#[cfg(feature = "sio2log")]
const LOG_TRS_DMA_OUT: u8 = 11;
/// `LOG_TRR`.
#[cfg(feature = "sio2log")]
const LOG_TRR: u8 = 12;
/// `LOG_TRR_STAT`.
#[cfg(feature = "sio2log")]
const LOG_TRR_STAT: u8 = 13;
/// `LOG_TRR_DATA`.
#[cfg(feature = "sio2log")]
const LOG_TRR_DATA: u8 = 14;
/// `LOG_RESET`.
#[cfg(feature = "sio2log")]
const LOG_RESET: u8 = 15;

#[cfg(feature = "sio2log")]
const LOG_FLUSH_COUNT_MAX: i32 = 4;
#[cfg(feature = "sio2log")]
const LOG_DMA_MAX: i32 = 1024;
#[cfg(feature = "sio2log")]
const LOG_FILE: &[u8] = b"host0:sio2.log\0";
// FIO_O_WRONLY | FIO_O_CREAT / FIO_O_APPEND (io_common.h).
#[cfg(feature = "sio2log")]
const FIO_O_WRONLY: i32 = 0x0001;
#[cfg(feature = "sio2log")]
const FIO_O_CREAT: i32 = 0x0200;
#[cfg(feature = "sio2log")]
const FIO_O_APPEND: i32 = 0x0100;

#[cfg(feature = "sio2log")]
static mut LOG_BUF: [u8; 10 * 1024] = [0; 10 * 1024];
#[cfg(feature = "sio2log")]
static mut LOG_STATE: (bool, bool, i32, usize, i32) = (false, true, -1, 0, 0);

/// black_box accessors: direct addr_of_mut! uses CSE one
/// lui across several LO16s (srxfixup rejects dual LO16).
#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_state() -> *mut (bool, bool, i32, usize, i32) {
    core::hint::black_box(core::ptr::addr_of_mut!(LOG_STATE))
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_buf() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(LOG_BUF) as *mut u8)
}
// (inited, logging, fd, writesize, flushcount) per log.c statics.

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_init() -> bool {
    unsafe {
        let st = &mut *log_state();
        st.1 = true;
        st.2 = io_open(LOG_FILE.as_ptr(), FIO_O_WRONLY | FIO_O_CREAT);
        if st.2 < 0 {
            st.1 = false;
        }
        st.0 = true;
        true
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_write8(val: u8) {
    unsafe {
        let st = &mut *log_state();
        if !st.0 && !log_init() {
            return;
        }
        let buf = unsafe { core::slice::from_raw_parts_mut(log_buf(), 10 * 1024) };
        // Bounds check deviates from upstream (unchecked).
        if st.3 < buf.len() {
            buf[st.3] = val;
            st.3 += 1;
        }
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_write32(val: u32) {
    unsafe {
        let st = &mut *log_state();
        if !st.0 && !log_init() {
            return;
        }
        let buf = unsafe { core::slice::from_raw_parts_mut(log_buf(), 10 * 1024) };
        if st.3 + 4 <= buf.len() {
            buf[st.3] = (val & 0xff) as u8;
            buf[st.3 + 1] = ((val >> 8) & 0xff) as u8;
            buf[st.3 + 2] = ((val >> 16) & 0xff) as u8;
            buf[st.3 + 3] = ((val >> 24) & 0xff) as u8;
            st.3 += 4;
        }
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_flush(now: bool) {
    unsafe {
        let st = &mut *log_state();
        if !st.0 && !log_init() {
            return;
        }
        if !st.1 || st.2 < 0 {
            return;
        }
        st.4 += 1;
        if now || st.4 >= LOG_FLUSH_COUNT_MAX {
            let buf = unsafe { core::slice::from_raw_parts(log_buf(), 10 * 1024) };
            let _ = io_write(st.2, buf.as_ptr() as *const c_void, st.3 as u32);
            let _ = io_close(st.2);
            st.2 = io_open(LOG_FILE.as_ptr(), FIO_O_WRONLY | FIO_O_APPEND);
            if st.2 < 0 {
                st.1 = false;
            }
            st.3 = 0;
        }
        if st.4 >= LOG_FLUSH_COUNT_MAX {
            st.4 = 0;
        }
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_default(t: u8) {
    unsafe {
        if (*log_state()).1 {
            log_write8(t);
        }
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_portdata(pd1: &[u32; 4], pd2: &[u32; 4]) {
    log_default(LOG_TRS_PD);
    for i in 0..4 {
        log_write32(pd1[i]);
        log_write32(pd2[i]);
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_regdata(rd: &[u32; 16]) {
    log_default(LOG_TRS_RD);
    for i in 0..16 {
        log_write32(rd[i]);
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_data(t: u8, data: *const u8, size: u32) {
    log_default(t);
    log_write32(size);
    for i in 0..size as usize {
        log_write8(unsafe { *data.add(i) });
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_dma(t: u8, arg: &Sio2DmaArg) {
    log_default(t);
    log_write32(arg.addr as u32);
    log_write32(arg.size as u32);
    log_write32(arg.count as u32);
    let mut effective = arg.size * 4 * arg.count;
    if effective > LOG_DMA_MAX {
        effective = LOG_DMA_MAX;
    }
    for i in 0..effective as usize {
        log_write8(unsafe { *arg.addr.add(i) });
    }
}

#[cfg(feature = "sio2log")]
#[inline(never)]
fn log_stat(s6c: u32, s70: u32, s74: u32) {
    log_default(LOG_TRR_STAT);
    log_write32(s6c);
    log_write32(s70);
    log_write32(s74);
}

fn send_td(td: *const TransferData) {
    #[cfg(feature = "sio2log")]
    log_default(LOG_TRS);
    for i in 0..4i32 {
        sio2_portN_ctrl1_set(i, unsafe { (*td).port_ctrl1[i as usize] });
        sio2_portN_ctrl2_set(i, unsafe { (*td).port_ctrl2[i as usize] });
    }
    #[cfg(feature = "sio2log")]
    unsafe {
        log_portdata(&(*td).port_ctrl1, &(*td).port_ctrl2);
    }
    for i in 0..16i32 {
        sio2_regN_set(i, unsafe { (*td).regdata[i as usize] });
    }
    #[cfg(feature = "sio2log")]
    unsafe {
        log_regdata(&(*td).regdata);
    }
    let in_size = unsafe { (*td).in_size };
    let in_buf = unsafe { (*td).in_buf };
    for i in 0..in_size as usize {
        sio2_data_out(unsafe { *in_buf.add(i) });
    }
    #[cfg(feature = "sio2log")]
    if in_size != 0 {
        log_data(LOG_TRS_DATA, in_buf, in_size);
    }
    let in_dma = unsafe { (*td).in_dma };
    if !in_dma.addr.is_null() {
        unsafe {
            sceSetSliceDMA(
                DMAC_SIO2_IN,
                in_dma.addr as *mut c_void,
                in_dma.size as u32,
                in_dma.count as u32,
                DMAC_FROM_MEM,
            );
            sceStartDMA(DMAC_SIO2_IN);
        }
        #[cfg(feature = "sio2log")]
        log_dma(LOG_TRS_DMA_IN, &in_dma);
    }
    let out_dma = unsafe { (*td).out_dma };
    if !out_dma.addr.is_null() {
        unsafe {
            sceSetSliceDMA(
                DMAC_SIO2_OUT,
                out_dma.addr as *mut c_void,
                out_dma.size as u32,
                out_dma.count as u32,
                DMAC_TO_MEM,
            );
            sceStartDMA(DMAC_SIO2_OUT);
        }
        #[cfg(feature = "sio2log")]
        log_dma(LOG_TRS_DMA_OUT, &out_dma);
    }
}

fn recv_td(td: *mut TransferData) {
    #[cfg(feature = "sio2log")]
    log_default(LOG_TRR);
    unsafe {
        (*td).stat6c = sio2_stat6c_get();
        (*td).stat70 = sio2_stat70_get();
        (*td).stat74 = sio2_stat74_get();
        #[cfg(feature = "sio2log")]
        log_stat((*td).stat6c, (*td).stat70, (*td).stat74);
        let out_size = (*td).out_size;
        let out_buf = (*td).out_buf;
        for i in 0..out_size as usize {
            *out_buf.add(i) = sio2_data_in();
        }
        #[cfg(feature = "sio2log")]
        if out_size != 0 {
            log_data(LOG_TRR_DATA, out_buf, out_size);
        }
    }
}

#[no_mangle]
pub extern "C" fn sio2_transfer(td: *mut TransferData) -> i32 {
    sio2_set_ctrl_c();
    send_td(td);
    sio2_set_ctrl_1();
    sio2_wait_for_intr();
    recv_td(td);
    if data().sdk13x_curflag != 0 {
        sio2_transfer_reset();
    }
    #[cfg(feature = "sio2log")]
    log_flush(false);
    1
}

#[no_mangle]
pub extern "C" fn sio2_pad_transfer_init() {
    #[cfg(feature = "sio2log")]
    log_flush(false);
    let id = data().transfer_sema;
    if id >= 0 {
        unsafe { WaitSema(id) };
    }
    #[cfg(feature = "sio2log")]
    log_default(LOG_PAD_READY);
    data().sdk13x_curflag = 0;
}

#[no_mangle]
pub extern "C" fn sio2_pad_transfer_init_possiblysdk13x() {
    sio2_pad_transfer_init();
    let d = data();
    d.sdk13x_curflag |= d.sdk13x_totalflag & 1;
}

#[no_mangle]
pub extern "C" fn sio2_mc_transfer_init_possiblysdk13x() {
    sio2_pad_transfer_init();
    let d = data();
    d.sdk13x_curflag |= d.sdk13x_totalflag & 2;
}

#[no_mangle]
pub extern "C" fn sio2_transfer_reset() {
    let d = data();
    d.sdk13x_curflag = 0;
    let id = d.transfer_sema;
    if id >= 0 {
        unsafe { SignalSema(id) };
    }
    #[cfg(feature = "sio2log")]
    log_default(LOG_RESET);
}

extern "C" fn mtap_change_slot_default(arg: *mut i32) -> i32 {
    let mut sum = 0i32;
    for i in 0..4 {
        let v = unsafe { *arg.add(i) };
        unsafe { *arg.add(4 + i) = ((v + 1) < 2) as i32 };
        sum += unsafe { *arg.add(4 + i) };
    }
    (sum == 4) as i32
}

extern "C" fn mtap_get_slot_max_default(_port: i32) -> i32 {
    1
}

extern "C" fn mtap_update_slots_default() {}

#[no_mangle]
pub extern "C" fn sio2_mtap_change_slot_set(cb: Option<MtapChangeSlotCb>) {
    data().mtap_change_slot_cb = Some(cb.unwrap_or(mtap_change_slot_default));
}

#[no_mangle]
pub extern "C" fn sio2_mtap_get_slot_max_set(cb: Option<MtapGetSlotMaxCb>) {
    data().mtap_get_slot_max_cb = Some(cb.unwrap_or(mtap_get_slot_max_default));
}

#[no_mangle]
pub extern "C" fn sio2_mtap_get_slot_max2_set(cb: Option<MtapGetSlotMaxCb>) {
    data().mtap_get_slot_max2_cb = Some(cb.unwrap_or(mtap_get_slot_max_default));
}

#[no_mangle]
pub extern "C" fn sio2_mtap_update_slots_set(cb: Option<MtapUpdateSlotsCb>) {
    data().mtap_update_slots_cb = Some(cb.unwrap_or(mtap_update_slots_default));
}

#[no_mangle]
pub extern "C" fn sio2_mtap_change_slot(arg: *mut i32) -> i32 {
    let d = data();
    d.sdk13x_curflag &= !d.sdk13x_totalflag;
    let cb = d.mtap_change_slot_cb.unwrap_or(mtap_change_slot_default);
    cb(arg)
}

#[no_mangle]
pub extern "C" fn sio2_mtap_get_slot_max(port: i32) -> i32 {
    let cb = data().mtap_get_slot_max_cb.unwrap_or(mtap_get_slot_max_default);
    cb(port)
}

#[no_mangle]
pub extern "C" fn sio2_mtap_get_slot_max2(port: i32) -> i32 {
    let cb = data()
        .mtap_get_slot_max2_cb
        .unwrap_or(mtap_get_slot_max_default);
    cb(port)
}

#[no_mangle]
pub extern "C" fn sio2_mtap_update_slots() {
    let cb = data()
        .mtap_update_slots_cb
        .unwrap_or(mtap_update_slots_default);
    cb();
}

#[no_mangle]
pub extern "C" fn _deinit() {
    let d = data();
    if !d.inited {
        return;
    }
    #[cfg(feature = "sio2log")]
    log_flush(true);
    d.inited = false;
    let (h, a, intr_id, transfer_id) = (
        d.intr_handler,
        d.intr_arg,
        d.intr_sema,
        d.transfer_sema,
    );
    prussia_iop_kernel::intr::interrupts_free(|_| {
        let _ = prussia_iop_kernel::intr::disable(IRQ_SIO2);
        let _ = prussia_iop_kernel::intr::release_handler(IRQ_SIO2, h, a);
    });
    unsafe {
        sceDisableDMAChannel(DMAC_SIO2_IN);
        sceDisableDMAChannel(DMAC_SIO2_OUT);
        if intr_id >= 0 {
            DeleteSema(intr_id);
        }
        if transfer_id >= 0 {
            DeleteSema(transfer_id);
        }
    }
    let d = data();
    d.intr_sema = -1;
    d.transfer_sema = -1;
}

extern "C" {
    /// `sio2man` v2.7 export table (defined in asm below).
    static _exp_sio2man: IrxExportTable;
    /// Legacy `sio2man1` v1.2 export table (asm below).
    static _exp_sio2man1: IrxExportTable;
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(core::ptr::addr_of!(_exp_sio2man)) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if unsafe { RegisterLibraryEntries(core::ptr::addr_of!(_exp_sio2man1)) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    let d = data();
    if d.inited {
        return MODULE_NO_RESIDENT_END;
    }
    d.inited = true;
    d.sdk13x_curflag = 0;
    d.sdk13x_totalflag = 3;
    d.intr_arg = d as *mut Inner as *mut c_void;
    sio2_mtap_change_slot_set(None);
    sio2_mtap_get_slot_max_set(None);
    sio2_mtap_get_slot_max2_set(None);
    sio2_mtap_update_slots_set(None);
    sio2_ctrl_set(0x3BC);
    let self_ptr = data() as *mut Inner as *mut c_void;
    prussia_iop_kernel::intr::interrupts_free(|_| {
        let _ = prussia_iop_kernel::intr::register_handler(
            IRQ_SIO2,
            1,
            sio2_intr_handler,
            self_ptr,
        );
        let _ = prussia_iop_kernel::intr::enable(IRQ_SIO2);
    });
    unsafe {
        sceSetDMAPriority(DMAC_SIO2_IN, 3);
        sceSetDMAPriority(DMAC_SIO2_OUT, 3);
        sceEnableDMAChannel(DMAC_SIO2_IN);
        sceEnableDMAChannel(DMAC_SIO2_OUT);
    }
    match Sema::create(SemaConfig::counting(1, 64)) {
        Ok(s) => {
            data().transfer_sema = s.id();
            core::mem::forget(s);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    match Sema::create(SemaConfig::counting(0, 64)) {
        Ok(s) => {
            data().intr_sema = s.id();
            core::mem::forget(s);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    #[cfg(feature = "sio2log")]
    unsafe {
        prussia_iop_kernel::imports::Kprintf(b"sio2man_logger: Logging started.\n\0".as_ptr());
    }
    MODULE_RESIDENT_END
}

// Export tables (`sio2man` v2.7 and legacy `sio2man1` v1.2), laid
// out exactly as ps2sdk's exports.tab: header (magic 0x41c00000,
// next=0, version, mode=0, name[8]) then one .word per entry,
// terminated by a zero word. Alias entries (.word of the base
// function) follow the #define aliases in exports.tab.
#[cfg(not(feature = "nano"))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sio2man\n",
    "_exp_sio2man:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0207\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _deinit\n",
    ".word _retonly\n",
    ".word sio2_ctrl_set\n",
    ".word sio2_ctrl_get\n",
    ".word sio2_stat6c_get\n",
    ".word sio2_portN_ctrl1_set\n",
    ".word sio2_portN_ctrl1_get\n",
    ".word sio2_portN_ctrl2_set\n",
    ".word sio2_portN_ctrl2_get\n",
    ".word sio2_stat70_get\n",
    ".word sio2_regN_set\n",
    ".word sio2_regN_get\n",
    ".word sio2_stat74_get\n",
    ".word sio2_unkn78_set\n",
    ".word sio2_unkn78_get\n",
    ".word sio2_unkn7c_set\n",
    ".word sio2_unkn7c_get\n",
    ".word sio2_data_out\n",
    ".word sio2_data_in\n",
    ".word sio2_stat_set\n",
    ".word sio2_stat_get\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_ctrl_set\n",
    ".word sio2_ctrl_set\n",
    ".word sio2_stat6c_get\n",
    ".word sio2_portN_ctrl1_set\n",
    ".word sio2_portN_ctrl1_get\n",
    ".word sio2_portN_ctrl2_set\n",
    ".word sio2_portN_ctrl2_get\n",
    ".word sio2_stat70_get\n",
    ".word sio2_regN_set\n",
    ".word sio2_regN_get\n",
    ".word sio2_stat74_get\n",
    ".word sio2_unkn78_set\n",
    ".word sio2_unkn78_get\n",
    ".word sio2_unkn7c_set\n",
    ".word sio2_unkn7c_get\n",
    ".word sio2_data_out\n",
    ".word sio2_data_in\n",
    ".word sio2_stat_set\n",
    ".word sio2_stat_get\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_mtap_change_slot_set\n",
    ".word sio2_mtap_get_slot_max_set\n",
    ".word sio2_mtap_get_slot_max2_set\n",
    ".word sio2_mtap_update_slots_set\n",
    ".word sio2_mtap_change_slot\n",
    ".word sio2_mtap_get_slot_max\n",
    ".word sio2_mtap_get_slot_max2\n",
    ".word sio2_mtap_update_slots\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_set_intr_handler\n",
    ".word sio2_set_ctrl_c\n",
    ".word sio2_set_ctrl_1\n",
    ".word sio2_wait_for_intr\n",
    ".word 0\n",
    ".globl _exp_sio2man1\n",
    "_exp_sio2man1:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _deinit\n",
    ".word _retonly\n",
    ".word sio2_ctrl_set\n",
    ".word sio2_ctrl_get\n",
    ".word sio2_stat6c_get\n",
    ".word sio2_portN_ctrl1_set\n",
    ".word sio2_portN_ctrl1_get\n",
    ".word sio2_portN_ctrl2_set\n",
    ".word sio2_portN_ctrl2_get\n",
    ".word sio2_stat70_get\n",
    ".word sio2_regN_set\n",
    ".word sio2_regN_get\n",
    ".word sio2_stat74_get\n",
    ".word sio2_unkn78_set\n",
    ".word sio2_unkn78_get\n",
    ".word sio2_unkn7c_set\n",
    ".word sio2_unkn7c_get\n",
    ".word sio2_data_out\n",
    ".word sio2_data_in\n",
    ".word sio2_stat_set\n",
    ".word sio2_stat_get\n",
    ".word sio2_pad_transfer_init_possiblysdk13x\n",
    ".word sio2_mc_transfer_init_possiblysdk13x\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_ctrl_set\n",
    ".word sio2_ctrl_get\n",
    ".word sio2_stat6c_get\n",
    ".word sio2_portN_ctrl1_set\n",
    ".word sio2_portN_ctrl1_get\n",
    ".word sio2_portN_ctrl2_set\n",
    ".word sio2_portN_ctrl2_get\n",
    ".word sio2_stat70_get\n",
    ".word sio2_regN_set\n",
    ".word sio2_regN_get\n",
    ".word sio2_stat74_get\n",
    ".word sio2_unkn78_set\n",
    ".word sio2_unkn78_get\n",
    ".word sio2_unkn7c_set\n",
    ".word sio2_unkn7c_get\n",
    ".word sio2_data_out\n",
    ".word sio2_data_in\n",
    ".word sio2_stat_set\n",
    ".word sio2_stat_get\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_mtap_change_slot_set\n",
    ".word sio2_mtap_get_slot_max_set\n",
    ".word sio2_mtap_get_slot_max2_set\n",
    ".word sio2_mtap_update_slots_set\n",
    ".word sio2_mtap_change_slot\n",
    ".word sio2_mtap_get_slot_max\n",
    ".word sio2_mtap_get_slot_max2\n",
    ".word sio2_mtap_update_slots\n",
    ".word 0\n",
);#[cfg(feature = "nano")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sio2man\n",
    "_exp_sio2man:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0207\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _deinit\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_stat70_get\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_stat70_get\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_mtap_change_slot_set\n",
    ".word sio2_mtap_get_slot_max_set\n",
    ".word sio2_mtap_get_slot_max2_set\n",
    ".word sio2_mtap_update_slots_set\n",
    ".word sio2_mtap_change_slot\n",
    ".word sio2_mtap_get_slot_max\n",
    ".word sio2_mtap_get_slot_max2\n",
    ".word sio2_mtap_update_slots\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_pad_transfer_init\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_wait_for_intr\n",
    ".word 0\n",
    ".globl _exp_sio2man1\n",
    "_exp_sio2man1:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _deinit\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_stat70_get\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_pad_transfer_init_possiblysdk13x\n",
    ".word sio2_mc_transfer_init_possiblysdk13x\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_stat70_get\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_pad_transfer_init\n",
    ".word sio2_transfer\n",
    ".word sio2_transfer_reset\n",
    ".word sio2_mtap_change_slot_set\n",
    ".word sio2_mtap_get_slot_max_set\n",
    ".word sio2_mtap_get_slot_max2_set\n",
    ".word sio2_mtap_update_slots_set\n",
    ".word sio2_mtap_change_slot\n",
    ".word sio2_mtap_get_slot_max\n",
    ".word sio2_mtap_get_slot_max2\n",
    ".word sio2_mtap_update_slots\n",
    ".word 0\n",
);
