//! `mx4sio` IOP module (ps2sdk `iop/sio/mx4sio_bd` port,
//! v1.2): BDM block driver for SD cards accessed through
//! an MX4SIO adapter in memory-card slot 2 (SIO2 port 3,
//! SPI mode). It bit-bangs SPI over raw SIO2 registers
//! (PIO byte transfers + sliced DMA sector transfers with
//! IRQ completion), hooks sio2man's `sio2_transfer`
//! export so other drivers' transfers to port 3 become
//! no-ops while an SD transfer owns the bus, implements
//! the SD SPI protocol (init/identify/CSD/CID, multi-block
//! read/write with retries, card recovery), and registers
//! the card as BDM device `sdc` (path `mx4sio`).
//!
//! Layout mirrors upstream files: SIO2 registers
//! (`sio2regs.h`), ioplib/loadcore hooking
//! (`sio2man_hook.c`), MX SIO2 transport (`mx4sio.c`),
//! SPI SD driver (`spi_sdcard_driver.c`), CRC7 (runtime
//! mode — same values as upstream's ROM table, which is
//! what its macro typo actually selects) and CRC16
//! (behind the `crc16` feature, upstream commented out).
//!
//! Deviations: CSD bitfields are decoded by byte offsets
//! (upstream casts to packed bitfield structs whose
//! layout it itself calls unfixed); the `mini` feature
//! only drops the `M_PRINTF` diagnostics (upstream
//! `MINI_DRIVER`); the module-stop path returns
//! `MODULE_NO_RESIDENT_END` exactly like upstream.
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o mx4sio_bd.irx target/iop/release/prussia_iop_mx4sio_bd`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    self as imp, ClearEventFlag, CpuResumeIntr, CpuSuspendIntr, DeleteEventFlag, DelayThread,
    DeleteThread, GetLoadcoreInternalData, IopLibrary, IrxImportStub, IrxImportTable, Kprintf,
    StartThread, WaitEventFlag,
};
use prussia_iop_kernel::intr;
use prussia_iop_rt::imports::{
    bdm_connect_bd, bdm_disconnect_bd, sceEnableDMAChannel, sceSetDMAPriority, sceSetSliceDMA,
    sceStartDMA, BlockDevice, DMAC_FROM_MEM, DMAC_TO_MEM,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("mx4sio", 1, 2);

// --- constants (mx4sio.h / spi_sdcard_driver.h) ---

const SIO2_BAUD_DIV_SLOW: u8 = 0x78;
const SIO2_BAUD_DIV_FAST: u8 = 0x2;
const SIO2_MAX_TRANSFER_SIZE: u32 = 256;
const EF_SIO2_INTR_REVERSE: u32 = 0x0000_0100;
const EF_SIO2_INTR_COMPLETE: u32 = 0x0000_0200;
const INTR_NONE: u8 = 0;
const INTR_RX: u8 = 1;
const INTR_TX: u8 = 2;
const PORT_NR: u32 = 3;
const SECTOR_SIZE: usize = 512;
const READ_TOKEN_TIMEOUT: u32 = 4000;
const CMD_ABORT_NO_READ_TOKEN: u8 = 0x1;
#[cfg(feature = "crc16")]
const CMD_ABORT_CRC16_INVALID: u8 = 0x2;
const SPISD_RESULT_OK: u8 = 0;
const SPISD_RESULT_ERROR: u8 = 1;
const SPISD_RESULT_TIMEOUT: u8 = 3;
const CARD_TYPE_SDV1: u8 = 0x01;
const CARD_TYPE_SDV2: u8 = 0x02;
const CARD_TYPE_SDV2HC: u8 = 0x04;
const CARD_TYPE_MMC: u8 = 0x00;
const IRQ_DMA_SIO2_IN: i32 = 44;
const IRQ_DMA_SIO2_OUT: i32 = 45;
const DMAC_SIO2_IN: u32 = 11;
const DMAC_SIO2_OUT: u32 = 12;

// --- SIO2 registers (sio2regs.h) ---

const SIO2_BASE: u32 = 0x1F80_8000 + 0xA000_0000;
const REG_BASE: u32 = SIO2_BASE + 0x200;
const REG_PORT0_CTRL1: u32 = SIO2_BASE + 0x240;
const REG_PORT0_CTRL2: u32 = SIO2_BASE + 0x244;
const REG_DATA_OUT: u32 = SIO2_BASE + 0x260;
const REG_DATA_IN: u32 = SIO2_BASE + 0x264;
const REG_CTRL: u32 = SIO2_BASE + 0x268;
const REG_STAT6C: u32 = SIO2_BASE + 0x26C;
const REG_STAT70: u32 = SIO2_BASE + 0x270;
const REG_STAT74: u32 = SIO2_BASE + 0x274;
const REG_STAT: u32 = SIO2_BASE + 0x280;

#[inline(never)]
fn reg32(addr: u32) -> *mut u32 {
    addr as *mut u32
}

#[inline(never)]
fn inl_ctrl_set(v: u32) {
    unsafe {
        core::ptr::write_volatile(reg32(REG_CTRL), v);
    }
}
#[inline(never)]
fn inl_ctrl_get() -> u32 {
    unsafe { core::ptr::read_volatile(reg32(REG_CTRL)) }
}
#[inline(never)]
fn inl_stat6c_get() -> u32 {
    unsafe { core::ptr::read_volatile(reg32(REG_STAT6C)) }
}
#[inline(never)]
fn inl_stat70_get() -> u32 {
    unsafe { core::ptr::read_volatile(reg32(REG_STAT70)) }
}
#[inline(never)]
fn inl_stat74_get() -> u32 {
    unsafe { core::ptr::read_volatile(reg32(REG_STAT74)) }
}
#[inline(never)]
fn inl_port_ctrl1_set(n: u32, v: u32) {
    unsafe {
        core::ptr::write_volatile(reg32(REG_PORT0_CTRL1 + n * 8), v);
    }
}
#[inline(never)]
fn inl_port_ctrl2_set(n: u32, v: u32) {
    unsafe {
        core::ptr::write_volatile(reg32(REG_PORT0_CTRL2 + n * 8), v);
    }
}
#[inline(never)]
fn inl_reg_set(n: u32, v: u32) {
    unsafe {
        core::ptr::write_volatile(reg32(REG_BASE + n * 4), v);
    }
}
#[inline(never)]
fn inl_data_out(v: u8) {
    unsafe {
        core::ptr::write_volatile(REG_DATA_OUT as *mut u8, v);
    }
}
#[inline(never)]
fn inl_data_in() -> u8 {
    unsafe { core::ptr::read_volatile(REG_DATA_IN as *const u8) }
}
#[inline(never)]
fn inl_stat_set(v: u32) {
    unsafe {
        core::ptr::write_volatile(reg32(REG_STAT), v);
    }
}
#[inline(never)]
fn inl_stat_get() -> u32 {
    unsafe { core::ptr::read_volatile(reg32(REG_STAT)) }
}

// TR_CTRL field macros (sio2regs.h).
const fn tr_port(x: u32) -> u32 {
    (x & 3) << 0
}
const fn tr_pause(x: u32) -> u32 {
    (x & 1) << 2
}
const fn tr_tx_dma(x: u32) -> u32 {
    (x & 1) << 4
}
const fn tr_rx_dma(x: u32) -> u32 {
    (x & 1) << 5
}
const fn tr_normal(x: u32) -> u32 {
    (x & 1) << 6
}
const fn tr_special(x: u32) -> u32 {
    (x & 1) << 7
}
const fn tr_tx_sz(x: u32) -> u32 {
    (x & 0x1FF) << 8
}
const fn tr_rx_sz(x: u32) -> u32 {
    (x & 0x1FF) << 18
}
const fn tr_baud_div(x: u32) -> u32 {
    (x & 1) << 30
}
const fn tr_wait_ack(x: u32) -> u32 {
    (x & 1) << 31
}

// --- byte reversal LUT + buffer reversal ---

const fn make_rev_lut() -> [u8; 256] {
    let mut lut = [0u8; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut v = i as u8;
        let mut r: u8 = 0;
        let mut b = 0;
        while b < 8 {
            r = (r << 1) | (v & 1);
            v >>= 1;
            b += 1;
        }
        lut[i] = r;
        i += 1;
    }
    lut
}

static REV_LUT: [u8; 256] = make_rev_lut();

/// `reverse_byte_LUT8[n]` (single materialisation site).
#[inline(never)]
fn rev_byte(n: u8) -> u8 {
    let lut = core::hint::black_box(core::ptr::addr_of!(REV_LUT)) as *const u8;
    unsafe { *lut.add(n as usize) }
}

/// `reverse_buffer` (word-wise bit reversal).
#[inline(never)]
fn reverse_buffer(buffer: *mut u32, count: u32) {
    let mask0f: u32 = 0x0F0F_0F0F;
    let maskf0: u32 = 0xF0F0_F0F0;
    let mask33: u32 = 0x3333_3333;
    let maskcc: u32 = 0xCCCC_CCCC;
    let mask55: u32 = 0x5555_5555;
    let maskaa: u32 = 0xAAAA_AAAA;
    let mut i = 0u32;
    while i < count {
        let mut n = unsafe { *buffer.add(i as usize) };
        n = ((n & maskf0) >> 4) | ((n & mask0f) << 4);
        n = ((n & maskcc) >> 2) | ((n & mask33) << 2);
        n = ((n & maskaa) >> 1) | ((n & mask55) << 1);
        unsafe {
            *buffer.add(i as usize) = n;
        }
        i += 1;
    }
}

// --- CRC7 (runtime mode, same output as upstream table) ---

#[inline(never)]
fn crc7(message: *const u8, length: usize) -> u8 {
    let poly: u8 = 0x89;
    let mut crc: u8 = 0;
    let mut i = 0usize;
    while i < length {
        crc ^= unsafe { *message.add(i) };
        let mut j = 0;
        while j < 8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ (poly << 1)
            } else {
                crc << 1
            };
            j += 1;
        }
        i += 1;
    }
    crc >> 1
}

#[cfg(feature = "crc16")]
#[inline(never)]
fn crc16(buf: *const u8, len_in: i32) -> u16 {
    let mut poly: u32 = 0;
    let mut len = len_in / 2;
    let mut i = 0;
    while i < len {
        let w = unsafe { core::ptr::read_unaligned(buf.add((i as usize) * 2) as *const u16) };
        let di = (((w as u32) << 8) & 0xFF00) | (((w as u32) >> 8) & 0xFF);
        let mut poly_in = poly;
        poly_in ^= ((poly_in ^ di) >> 4) & 0x0F00;
        poly_in ^= ((poly_in ^ di) >> 4) & 0x00F0;
        poly_in ^= ((poly_in ^ di) >> 11) & 0x001F;
        poly_in ^= ((poly_in ^ di) >> 4) & 0x000F;
        poly_in ^= di;
        poly = poly_in ^ (poly_in << 5) ^ (poly_in << 12);
        i += 1;
    }
    let _ = &mut len;
    poly as u16
}

// --- diagnostics (M_PRINTF gated by `mini`) ---

#[cfg(not(feature = "mini"))]
macro_rules! m_printf {
    ($s:literal) => {{
        #[inline(never)]
        fn print_it() {
            unsafe {
                Kprintf($s.as_ptr());
            }
        }
        print_it();
    }};
}

#[cfg(feature = "mini")]
macro_rules! m_printf {
    ($s:literal) => {};
}

// --- global state ---

/// `dma_command_t` (without the CRC16 array unless enabled).
struct DmaCmd {
    buffer: *mut u8,
    sector_count: u16,
    sectors_transferred: u16,
    sectors_reversed: u16,
    #[cfg(feature = "crc16")]
    crc: [u16; 512],
    response: u8,
    abort: u8,
}

static mut CMD: DmaCmd = DmaCmd {
    buffer: core::ptr::null_mut(),
    sector_count: 0,
    sectors_transferred: 0,
    sectors_reversed: 0,
    #[cfg(feature = "crc16")]
    crc: [0; 512],
    response: 0,
    abort: 0,
};

static mut SIO2_EVENT_FLAG: i32 = -1;
static mut SD_DETECT_THREAD_ID: i32 = -1;

#[inline(never)]
fn cmd_ptr() -> *mut DmaCmd {
    core::hint::black_box(core::ptr::addr_of_mut!(CMD))
}

#[inline(never)]
fn event_flag_id() -> i32 {
    unsafe { *core::ptr::addr_of!(SIO2_EVENT_FLAG) }
}

#[inline(never)]
fn set_event_flag(v: i32) {
    unsafe {
        *core::ptr::addr_of_mut!(SIO2_EVENT_FLAG) = v;
    }
}

// --- MX SIO2 transport (mx4sio.c) ---

/// Port-control state for `mx_sio2_init_td/init_ports`.
struct PortCtrl {
    ctrl1: [u32; 4],
    ctrl2: [u32; 4],
}

static mut GLOBAL_CTRL: PortCtrl = PortCtrl {
    ctrl1: [0; 4],
    ctrl2: [0; 4],
};
static mut CURRENT_BAUD: u8 = SIO2_BAUD_DIV_SLOW;
static mut SAVE_CTRL: u32 = 0;

#[inline(never)]
fn global_ctrl() -> *mut PortCtrl {
    core::hint::black_box(core::ptr::addr_of_mut!(GLOBAL_CTRL))
}

#[inline(never)]
fn mx_init_ports(ctrl: *const PortCtrl) {
    for i in 0..4u32 {
        inl_port_ctrl1_set(i, unsafe { (*ctrl).ctrl1[i as usize] });
        inl_port_ctrl2_set(i, unsafe { (*ctrl).ctrl2[i as usize] });
    }
}

#[inline(never)]
fn mx_init_td(ctrl: *mut PortCtrl) {
    unsafe {
        for i in 0..4 {
            (*ctrl).ctrl1[i] = 0;
            (*ctrl).ctrl2[i] = 0;
        }
        let baud = *core::ptr::addr_of!(CURRENT_BAUD);
        (*ctrl).ctrl1[PORT_NR as usize] = (0x5 & 0xFF)
            | ((0x5 & 0xFF) << 8)
            | ((0x78 & 0xFF) << 16)
            | ((baud as u32 & 0xFF) << 24);
        (*ctrl).ctrl2[PORT_NR as usize] = (0x12C & 0xFFFF)
            | ((0 & 0xFF) << 16)
            | ((0 & 1) << 24)
            | ((0 & 1) << 25);
    }
}

#[inline(never)]
fn mx_set_baud(baud: u8) {
    unsafe {
        *core::ptr::addr_of_mut!(CURRENT_BAUD) = baud;
    }
    let ctrl = global_ctrl();
    mx_init_td(ctrl);
    mx_init_ports(ctrl);
}

/// Queue-slot-0 transfer word shared by the PIO helpers.
#[inline(never)]
fn tr_word(tx_sz: u32, rx_sz: u32) -> u32 {
    tr_port(PORT_NR)
        | tr_pause(0)
        | tr_tx_dma(0)
        | tr_rx_dma(0)
        | tr_normal(1)
        | tr_special(0)
        | tr_baud_div(1)
        | tr_wait_ack(0)
        | tr_tx_sz(tx_sz)
        | tr_rx_sz(rx_sz)
}

#[inline(never)]
fn pio_xfer(tx: *const u8, tx_sz: u32, rx_sz: u32) {
    inl_ctrl_set(0x0bc);
    inl_reg_set(0, tr_word(tx_sz, rx_sz));
    inl_reg_set(1, 0);
    if !tx.is_null() {
        for i in 0..tx_sz as usize {
            inl_data_out(rev_byte(unsafe { *tx.add(i) }));
        }
    }
    inl_ctrl_set(inl_ctrl_get() | 1);
    while inl_stat6c_get() & (1 << 12) == 0 {}
}

#[inline(never)]
fn mx_write_byte(byte: u8) -> u8 {
    pio_xfer(&byte, 1, 1);
    rev_byte(inl_data_in())
}

#[inline(never)]
fn mx_write_dummy() -> u8 {
    inl_ctrl_set(0x0bc);
    inl_reg_set(0, tr_word(1, 1));
    inl_reg_set(1, 0);
    inl_data_out(0xFF);
    inl_ctrl_set(inl_ctrl_get() | 1);
    while inl_stat6c_get() & (1 << 12) == 0 {}
    rev_byte(inl_data_in())
}

#[inline(never)]
fn mx_wait_equal(value: u8, count_in: u32) -> u8 {
    let exp = rev_byte(value);
    let mut in_byte: u8 = 0;
    let mut count = count_in;
    while count > 0 && in_byte != exp {
        inl_ctrl_set(0x0bc);
        inl_reg_set(0, tr_word(0, 1));
        inl_reg_set(1, 0);
        inl_ctrl_set(inl_ctrl_get() | 1);
        while inl_stat6c_get() & (1 << 12) == 0 {}
        in_byte = inl_data_in();
        count -= 1;
    }
    if exp != in_byte {
        SPISD_RESULT_ERROR
    } else {
        SPISD_RESULT_OK
    }
}

#[inline(never)]
fn mx_wait_not_equal(value: u8, count_in: u32) -> u8 {
    let exp = rev_byte(value);
    let mut in_byte = exp;
    let mut count = count_in;
    while count > 0 && in_byte == exp {
        inl_ctrl_set(0x0bc);
        inl_reg_set(0, tr_word(0, 1));
        inl_reg_set(1, 0);
        inl_ctrl_set(inl_ctrl_get() | 1);
        while inl_stat6c_get() & (1 << 12) == 0 {}
        in_byte = inl_data_in();
        count -= 1;
    }
    rev_byte(in_byte)
}

#[inline(never)]
fn mx_wait_equal_masked(value: u8, mask: u8, count_in: u32) -> u8 {
    let exp = rev_byte(value);
    let rev_mask = rev_byte(mask);
    let mut in_byte: u8 = 0;
    let mut count = count_in;
    while count > 0 && in_byte != exp {
        inl_ctrl_set(0x0bc);
        inl_reg_set(0, tr_word(0, 1));
        inl_reg_set(1, 0);
        inl_ctrl_set(inl_ctrl_get() | 1);
        while inl_stat6c_get() & (1 << 12) == 0 {}
        in_byte = inl_data_in() & rev_mask;
        count -= 1;
    }
    rev_byte(in_byte)
}

#[inline(never)]
fn mx_rx_pio(buffer: *mut u8, mut size: u32) {
    let mut buf = buffer;
    while size > 0 {
        let transfer_size = core::cmp::min(size, SIO2_MAX_TRANSFER_SIZE);
        inl_ctrl_set(0x0bc);
        inl_reg_set(0, tr_word(0, transfer_size));
        inl_reg_set(1, 0);
        inl_ctrl_set(inl_ctrl_get() | 1);
        while inl_stat6c_get() & (1 << 12) == 0 {}
        for _ in 0..transfer_size {
            unsafe {
                *buf = rev_byte(inl_data_in());
                buf = buf.add(1);
            }
        }
        size -= transfer_size;
    }
}

#[inline(never)]
fn mx_tx_pio(buffer: *const u8, mut size: u32) {
    let mut buf = buffer;
    while size > 0 {
        let transfer_size = core::cmp::min(size, SIO2_MAX_TRANSFER_SIZE);
        inl_ctrl_set(0x0bc);
        inl_reg_set(0, tr_word(transfer_size, 0));
        inl_reg_set(1, 0);
        for _ in 0..transfer_size {
            let b = unsafe { *buf };
            inl_data_out(rev_byte(b));
            buf = unsafe { buf.add(1) };
        }
        inl_ctrl_set(inl_ctrl_get() | 1);
        while inl_stat6c_get() & (1 << 12) == 0 {}
        size -= transfer_size;
    }
}

#[inline(never)]
fn mx_start_rx_dma(buffer: *mut u8) {
    let tr_dma = tr_pause(0)
        | tr_tx_dma(0)
        | tr_rx_dma(1)
        | tr_normal(1)
        | tr_special(0)
        | tr_tx_sz(0)
        | tr_rx_sz(0x100)
        | tr_baud_div(1)
        | tr_wait_ack(0)
        | tr_port(PORT_NR);
    let tr_pio = tr_pause(0)
        | tr_tx_dma(0)
        | tr_rx_dma(0)
        | tr_normal(1)
        | tr_special(0)
        | tr_tx_sz(0)
        | tr_rx_sz(3)
        | tr_baud_div(1)
        | tr_wait_ack(0)
        | tr_port(PORT_NR);
    inl_ctrl_set(0x0bc);
    inl_reg_set(0, tr_dma);
    inl_reg_set(1, tr_dma);
    inl_reg_set(2, tr_pio);
    inl_reg_set(3, 0);
    unsafe {
        sceSetSliceDMA(DMAC_SIO2_OUT, buffer as *mut c_void, 0x100 >> 2, 2, DMAC_TO_MEM);
        sceStartDMA(DMAC_SIO2_OUT);
    }
    inl_ctrl_set(inl_ctrl_get() | 1);
}

#[inline(never)]
fn mx_start_tx_dma(buffer: *mut u8) {
    let tr_dma = tr_pause(0)
        | tr_tx_dma(1)
        | tr_rx_dma(0)
        | tr_normal(1)
        | tr_special(0)
        | tr_tx_sz(0x100)
        | tr_rx_sz(0)
        | tr_baud_div(1)
        | tr_wait_ack(0)
        | tr_port(PORT_NR);
    inl_ctrl_set(0x0bc);
    inl_reg_set(0, tr_dma);
    inl_reg_set(1, tr_dma);
    inl_reg_set(2, 0);
    inl_reg_set(3, 0);
    unsafe {
        sceSetSliceDMA(DMAC_SIO2_IN, buffer as *mut c_void, 0x100 >> 2, 2, DMAC_FROM_MEM);
        sceStartDMA(DMAC_SIO2_IN);
    }
    inl_ctrl_set(inl_ctrl_get() | 1);
}

// --- DMA interrupt handlers (mx4sio.c ISRs) ---

extern "C" fn mx_dma_isr_rx(arg: *mut c_void) -> i32 {
    unsafe {
        let ef = *(arg as *const i32);
        let mut eflags = EF_SIO2_INTR_REVERSE;
        inl_stat_set(inl_stat_get());
        while inl_stat6c_get() & (1 << 12) == 0 {}
        #[cfg(feature = "crc16")]
        {
            let c = cmd_ptr();
            let idx = (*c).sectors_transferred as usize;
            (*c).crc[idx] = (rev_byte(inl_data_in()) as u16) << 8;
            (*c).crc[idx] |= rev_byte(inl_data_in()) as u16;
        }
        #[cfg(not(feature = "crc16"))]
        {
            let _ = inl_data_in();
            let _ = inl_data_in();
        }
        let c = cmd_ptr();
        if inl_data_in() != 0xFE {
            (*c).response = mx_wait_equal(0xFE, READ_TOKEN_TIMEOUT);
        } else {
            (*c).response = SPISD_RESULT_OK;
        }
        (*c).sectors_transferred += 1;
        if (*c).sectors_transferred < (*c).sector_count && (*c).abort == 0 {
            if (*c).response == SPISD_RESULT_OK {
                let next = (*c).buffer.add((*c).sectors_transferred as usize * SECTOR_SIZE);
                mx_start_rx_dma(next);
                let _ = imp::iSetEventFlag(ef, eflags);
                return 1;
            }
            (*c).abort = CMD_ABORT_NO_READ_TOKEN;
        }
        eflags |= EF_SIO2_INTR_COMPLETE;
        let _ = imp::iSetEventFlag(ef, eflags);
    }
    1
}

extern "C" fn mx_dma_isr_tx(arg: *mut c_void) -> i32 {
    unsafe {
        let ef = *(arg as *const i32);
        inl_stat_set(inl_stat_get());
        while inl_stat6c_get() & (1 << 12) == 0 {}
        let _ = mx_write_dummy();
        let _ = mx_write_dummy();
        let c = cmd_ptr();
        (*c).sectors_transferred += 1;
        (*c).response = mx_wait_equal_masked(0x5, 0x1F, 10);
        if (*c).response != 0x5 {
            (*c).abort = 1;
        }
        (*c).response = mx_wait_equal(0xFF, 0x80000);
        if (*c).response != SPISD_RESULT_OK {
            (*c).abort = 1;
        }
        if (*c).sectors_transferred < (*c).sector_count && (*c).abort == 0 {
            let _ = mx_write_byte(0xFC);
            let next = (*c).buffer.add((*c).sectors_transferred as usize * SECTOR_SIZE);
            mx_start_tx_dma(next);
            return 1;
        }
        let _ = imp::iSetEventFlag(ef, EF_SIO2_INTR_COMPLETE);
    }
    1
}

/// Single registration site: the flag-address LO16 must
/// stay adjacent to its HI16 (a call-site materialisation
/// lands it in the jal delay slot -> standalone LO16).
#[inline(never)]
fn register_dma_isr(irq: i32, handler: intr::IntrHandler) {
    let arg = core::ptr::addr_of_mut!(SIO2_EVENT_FLAG) as *mut c_void;
    let _ = intr::register_handler(irq, 1, handler, arg);
    let _ = intr::enable(irq);
}

#[inline(never)]
fn mx_lock(intr_type: u8) {
    hook_sio2_lock();
    unsafe {
        *core::ptr::addr_of_mut!(SAVE_CTRL) = inl_ctrl_get();
    }
    mx_init_ports(global_ctrl());
    intr::interrupts_free(|_| {
        if intr_type == INTR_RX {
            register_dma_isr(IRQ_DMA_SIO2_OUT, mx_dma_isr_rx);
        }
        if intr_type == INTR_TX {
            register_dma_isr(IRQ_DMA_SIO2_IN, mx_dma_isr_tx);
        }
    });
}

#[inline(never)]
fn mx_unlock(intr_type: u8) {
    intr::interrupts_free(|_| {
        if intr_type == INTR_RX {
            let _ = intr::disable(IRQ_DMA_SIO2_OUT);
        }
        if intr_type == INTR_TX {
            let _ = intr::disable(IRQ_DMA_SIO2_IN);
        }
    });
    let saved = unsafe { *core::ptr::addr_of!(SAVE_CTRL) };
    inl_ctrl_set(saved | 0xc);
    hook_sio2_unlock();
}

// --- ioplib (loadcore library walking/hooking) ---

#[inline(never)]
fn lib_name(lib: *const IopLibrary) -> *const u8 {
    unsafe { (*lib).name.as_ptr() }
}

#[inline(never)]
fn lib_exports(lib: *const IopLibrary) -> *mut *mut c_void {
    unsafe { (lib as *const u8).add(24) as *mut *mut c_void }
}

#[inline(never)]
fn lib_table_size(lib: *const IopLibrary) -> u32 {
    if lib.is_null() {
        return 0;
    }
    let exp = lib_exports(lib);
    let mut size = 0u32;
    unsafe {
        while !(*exp.add(size as usize)).is_null() {
            size += 1;
        }
    }
    size
}

/// `ioplib_iterateByName`: callback returns nonzero to stop.
#[inline(never)]
fn ioplib_iterate_by_name<F: FnMut(*mut IopLibrary) -> bool>(name: &[u8; 8], mut cb: F) -> i32 {
    let mut count = 0i32;
    unsafe {
        let internals = GetLoadcoreInternalData();
        if internals.is_null() {
            return 0;
        }
        let mut libptr = (*internals).let_next as *mut IopLibrary;
        while !libptr.is_null() {
            let mut i = 0;
            while i < 8 {
                if *lib_name(libptr).add(i) != name[i] {
                    break;
                }
                i += 1;
            }
            if i == 8 {
                count += 1;
                if cb(libptr) {
                    break;
                }
            }
            libptr = (*libptr).prev;
        }
    }
    count
}

#[inline(never)]
fn ioplib_hook_same(lib: *mut IopLibrary, entry: u32, func: *mut c_void) -> *mut c_void {
    let table_size = lib_table_size(lib);
    if entry >= table_size {
        return core::ptr::null_mut();
    }
    let mut state: i32 = 0;
    let mut oldfunc: *mut c_void = core::ptr::null_mut();
    unsafe {
        CpuSuspendIntr(&mut state);
        let exp = lib_exports(lib);
        oldfunc = *exp.add(entry as usize);
        let mut i = 0u32;
        while i < table_size {
            if *exp.add(i as usize) == oldfunc {
                *exp.add(i as usize) = func;
            }
            i += 1;
        }
        CpuResumeIntr(state);
    }
    oldfunc
}

#[inline(never)]
fn ioplib_relink(lib: *const IopLibrary) {
    unsafe {
        let mut table = (*lib).caller;
        while !table.is_null() {
            let mut stub = (table as *const u8).add(20) as *mut IrxImportStub;
            while (*stub).jump != 0 {
                let fno = (*stub).fno as usize;
                let target = *lib_exports(lib).add(fno) as u32;
                (*stub).jump = 0x0800_0000 | ((target << 4) >> 6);
                stub = stub.add(1);
            }
            table = (*table).next;
        }
    }
}

// --- sio2man hook (sio2man_hook.c) ---

/// `sio2_transfer_data_t` head (regdata at offset 40).
#[repr(C)]
struct TransferHead {
    stat6c: u32,
    port_ctrl1: [u32; 4],
    port_ctrl2: [u32; 4],
    stat70: u32,
    regdata: [u32; 16],
}

type TransferFn = extern "C" fn(*mut c_void) -> i32;
type TransferInitFn = extern "C" fn();

struct HookData {
    lib: *mut IopLibrary,
    orig23: *mut c_void,
    orig25: *mut c_void,
    orig26: *mut c_void,
}

const HOOK_EMPTY: HookData = HookData {
    lib: core::ptr::null_mut(),
    orig23: core::ptr::null_mut(),
    orig25: core::ptr::null_mut(),
    orig26: core::ptr::null_mut(),
};

static mut HOOK_DATA: [HookData; 2] = [HOOK_EMPTY, HOOK_EMPTY];
static mut LOADCORE_LIB: *mut IopLibrary = core::ptr::null_mut();
static mut ORIG_REGISTER: *mut c_void = core::ptr::null_mut();

#[inline(never)]
fn hook_data() -> *mut HookData {
    core::hint::black_box(core::ptr::addr_of_mut!(HOOK_DATA) as *mut HookData)
}

#[inline(never)]
fn loadcore_lib_ptr() -> *mut *mut IopLibrary {
    core::hint::black_box(core::ptr::addr_of_mut!(LOADCORE_LIB))
}

#[inline(never)]
fn orig_register_ptr() -> *mut *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(ORIG_REGISTER))
}

/// Zeroed transfer descriptor for blocked port-3 transfers.
static mut NULL_TD: TransferHead = TransferHead {
    stat6c: 0,
    port_ctrl1: [0; 4],
    port_ctrl2: [0; 4],
    stat70: 0,
    regdata: [0; 16],
};

#[inline(never)]
fn null_td_ptr() -> *mut TransferHead {
    core::hint::black_box(core::ptr::addr_of_mut!(NULL_TD))
}

#[inline(never)]
fn sio2_transfer_checked(orig: *mut c_void, td: *mut c_void) -> i32 {
    if td.is_null() || orig.is_null() {
        return 0;
    }
    unsafe {
        let head = td as *const TransferHead;
        let mut i = 0usize;
        while i < 16 {
            let reg = *(*core::hint::black_box(head)).regdata.get_unchecked(i);
            if reg == 0 {
                break;
            }
            if reg & 3 == PORT_NR {
                let f: TransferFn = core::mem::transmute(orig);
                return f(null_td_ptr() as *mut c_void);
            }
            i += 1;
        }
        let f: TransferFn = core::mem::transmute(orig);
        f(td)
    }
}

extern "C" fn hook_transfer_v1(td: *mut c_void) -> i32 {
    let orig = unsafe { (*hook_data()).orig25 };
    sio2_transfer_checked(orig, td)
}

extern "C" fn hook_transfer_v2(td: *mut c_void) -> i32 {
    let orig = unsafe { (*hook_data().add(1)).orig25 };
    sio2_transfer_checked(orig, td)
}

#[inline(never)]
fn hook_sio2man_lib(lib: *mut IopLibrary) {
    let mut state: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state);
        let version = (*lib).version;
        if version == 0x0102 || version == 0x0207 {
            let major = ((version >> 8) & 0xFF) as usize;
            let hd = hook_data().add(major - 1);
            (*hd).lib = lib;
            let exp = lib_exports(lib);
            (*hd).orig23 = *exp.add(23);
            let hook_fn = if major == 1 {
                hook_transfer_v1 as *mut c_void
            } else {
                hook_transfer_v2 as *mut c_void
            };
            (*hd).orig25 = ioplib_hook_same(lib, 25, hook_fn);
            (*hd).orig26 = *exp.add(26);
            ioplib_relink(lib);
        }
        if !(*hook_data()).lib.is_null() && !(*hook_data().add(1)).lib.is_null() {
            unhook_loadcore();
        }
        CpuResumeIntr(state);
    }
}

extern "C" fn hook_register_library(lib: *mut IopLibrary) -> i32 {
    let orig: extern "C" fn(*mut IopLibrary) -> i32 = unsafe {
        core::mem::transmute(*orig_register_ptr())
    };
    let ret = orig(lib);
    if ret != 0 {
        return ret;
    }
    unsafe {
        let mut same = true;
        let mut i = 0;
        while i < 8 {
            if *lib_name(lib).add(i) != b"sio2man\0\0"[i] {
                same = false;
                break;
            }
            i += 1;
        }
        if same {
            hook_sio2man_lib(lib);
        }
    }
    ret
}

#[inline(never)]
fn unhook_loadcore() {
    let mut state: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state);
        let lp = loadcore_lib_ptr();
        if !(*lp).is_null() {
            let orig = *orig_register_ptr();
            if !orig.is_null() {
                ioplib_hook_same(*lp, 6, orig);
            }
            *lp = core::ptr::null_mut();
        }
        CpuResumeIntr(state);
    }
}

#[inline(never)]
fn hook_init() -> i32 {
    // Hook sio2man now if already loaded.
    let mut found = false;
    ioplib_iterate_by_name(b"sio2man\0", |lib| {
        let major = unsafe { ((*lib).version >> 8) & 0xFF };
        if major == 1 || major == 2 {
            hook_sio2man_lib(lib);
            found = unsafe {
                !(*hook_data()).lib.is_null() && !(*hook_data().add(1)).lib.is_null()
            };
            return found;
        }
        false
    });
    if !found {
        // Hook loadcore registration for future sio2man loads.
        ioplib_iterate_by_name(b"loadcore", |lib| {
            unsafe {
                *loadcore_lib_ptr() = lib;
            }
            true
        });
        let lc = unsafe { *loadcore_lib_ptr() };
        if lc.is_null() {
            return -1;
        }
        let orig = ioplib_hook_same(lc, 6, hook_register_library as *mut c_void);
        unsafe {
            *orig_register_ptr() = orig;
        }
        ioplib_relink(lc);
    }
    0
}

#[inline(never)]
fn hook_deinit() {
    unsafe {
        let hd = hook_data();
        let mut i = 0;
        while i < 2 {
            let entry = hd.add(i);
            if !(*entry).lib.is_null() {
                if !(*entry).orig25.is_null() {
                    ioplib_hook_same((*entry).lib, 25, (*entry).orig25);
                    (*entry).orig25 = core::ptr::null_mut();
                }
                ioplib_relink((*entry).lib);
                (*entry).lib = core::ptr::null_mut();
            }
            i += 1;
        }
    }
    unhook_loadcore();
}

#[inline(never)]
fn hook_sio2_lock() {
    unsafe {
        let p = (*hook_data().add(1)).orig23;
        if !p.is_null() {
            let f: TransferInitFn = core::mem::transmute(p);
            f();
        }
    }
}

#[inline(never)]
fn hook_sio2_unlock() {
    unsafe {
        let p = (*hook_data().add(1)).orig26;
        if !p.is_null() {
            let f: TransferInitFn = core::mem::transmute(p);
            f();
        }
    }
}

// --- SPI SD card driver (spi_sdcard_driver.c) ---

const CMD0: u8 = 0 | 0x40;
const CMD1: u8 = 1 | 0x40;
const CMD8: u8 = 8 | 0x40;
const CMD9: u8 = 9 | 0x40;
const CMD10: u8 = 10 | 0x40;
const CMD12: u8 = 12 | 0x40;
const CMD13: u8 = 13 | 0x40;
const CMD16: u8 = 16 | 0x40;
const CMD18: u8 = 18 | 0x40;
const ACMD23: u8 = 23 | 0x40;
const CMD25: u8 = 25 | 0x40;
const ACMD41: u8 = 41 | 0x40;
const CMD55: u8 = 55 | 0x40;
const CMD58: u8 = 58 | 0x40;
const CMD59: u8 = 59 | 0x40;
const R1_IDLE: u8 = 0x01;
const R1_ILLEGAL: u8 = 0x04;
const CMD_WAIT_RESP_TIMEOUT: u32 = 100;
const WAIT_IDLE_TIMEOUT: u16 = 50;
const MAX_RETRIES: u16 = 4;

/// `spisd_t` SD card state.
struct SdCard {
    csd: [u8; 16],
    card_type: u8,
    initialized: u8,
    used: u8,
}

const SDCARD_EMPTY: SdCard = SdCard {
    csd: [0; 16],
    card_type: 0,
    initialized: 0,
    used: 0,
};

static mut SDCARD: SdCard = SDCARD_EMPTY;

#[inline(never)]
fn sdcard() -> *mut SdCard {
    core::hint::black_box(core::ptr::addr_of_mut!(SDCARD))
}

#[inline(never)]
fn spisd_send_cmd(cmd: u8, arg: u32) -> u8 {
    if cmd != CMD12 && cmd != CMD0 {
        let _ = mx_write_dummy();
    }
    let mut packet = [0u8; 6];
    packet[0] = cmd;
    packet[1] = (arg >> 24) as u8;
    packet[2] = (arg >> 16) as u8;
    packet[3] = (arg >> 8) as u8;
    packet[4] = arg as u8;
    packet[5] = (crc7(packet.as_ptr(), 5) << 1) | 1;
    mx_tx_pio(packet.as_ptr(), 6);
    if cmd == CMD12 {
        let _ = mx_write_dummy();
    }
    let response = mx_wait_not_equal(0xFF, CMD_WAIT_RESP_TIMEOUT);
    if cmd != CMD9 && cmd != CMD10 && cmd != CMD13 && cmd != CMD18 && cmd != CMD25 {
        let _ = mx_write_dummy();
    }
    response
}

#[inline(never)]
fn spisd_send_cmd_recv_data(cmd: u8, arg: u32, data: *mut u8, size: usize) -> u8 {
    let _ = mx_write_dummy();
    let mut packet = [0u8; 6];
    packet[0] = cmd;
    packet[1] = (arg >> 24) as u8;
    packet[2] = (arg >> 16) as u8;
    packet[3] = (arg >> 8) as u8;
    packet[4] = arg as u8;
    packet[5] = (crc7(packet.as_ptr(), 5) << 1) | 1;
    mx_tx_pio(packet.as_ptr(), 6);
    let response = mx_wait_not_equal(0xFF, CMD_WAIT_RESP_TIMEOUT);
    if response != 0xFF {
        mx_rx_pio(data, size as u32);
    }
    let _ = mx_write_dummy();
    response
}

#[inline(never)]
fn spisd_read_register(buff: *mut u8, len: u32) -> u8 {
    let results = mx_wait_equal(0xFE, 2000);
    if results == SPISD_RESULT_OK {
        mx_rx_pio(buff, len);
    }
    results
}

/// `spisd_read_status_register`: R1 + 2 status bytes.
#[inline(never)]
fn spisd_read_status_register() -> u16 {
    let mut response = (spisd_send_cmd(CMD13, 0) as u16) << 8;
    response |= mx_write_dummy() as u16;
    let _ = mx_write_dummy();
    response
}

#[inline(never)]
fn spisd_init_card() -> i32 {
    mx_set_baud(SIO2_BAUD_DIV_SLOW);
    for _ in 0..16 {
        let _ = mx_write_dummy();
    }
    let mut timeout = WAIT_IDLE_TIMEOUT;
    let mut response: u8;
    loop {
        response = spisd_send_cmd(CMD0, 0);
        timeout -= 1;
        if response == R1_IDLE || timeout == 0 {
            break;
        }
    }
    if timeout == 0 {
        return SPISD_RESULT_TIMEOUT as i32;
    }
    let mut buffer = [0u8; 6];
    response = spisd_send_cmd_recv_data(CMD8, 0x1AA, buffer.as_mut_ptr(), 6);
    let sd = sdcard();
    if response == R1_IDLE {
        if buffer[2] != 0x01 || buffer[3] != 0xAA {
            return SPISD_RESULT_ERROR as i32;
        }
        let mut i = 0;
        loop {
            response = spisd_send_cmd(CMD55, 0);
            if response != 0x01 {
                return SPISD_RESULT_TIMEOUT as i32;
            }
            response = spisd_send_cmd(ACMD41, 0x4000_0000);
            if response == 0x00 {
                break;
            }
            i += 1;
            if i >= 0xFFF {
                break;
            }
        }
        if response != 0x00 {
            return SPISD_RESULT_TIMEOUT as i32;
        }
        response = spisd_send_cmd_recv_data(CMD58, 0, buffer.as_mut_ptr(), 6);
        if response != 0x00 {
            return SPISD_RESULT_TIMEOUT as i32;
        }
        unsafe {
            (*sd).card_type = if buffer[0] & 0x40 != 0 {
                CARD_TYPE_SDV2HC
            } else {
                CARD_TYPE_SDV2
            };
        }
        mx_set_baud(SIO2_BAUD_DIV_FAST);
    } else if response & R1_ILLEGAL != 0 {
        let _ = mx_write_dummy();
        let mut i = 0;
        loop {
            response = spisd_send_cmd(CMD55, 0);
            if response != 0x01 {
                return SPISD_RESULT_TIMEOUT as i32;
            }
            response = spisd_send_cmd(ACMD41, 0);
            if response == 0x00 {
                break;
            }
            i += 1;
            if i >= 0xFFF {
                break;
            }
        }
        if response != 0x00 {
            let mut j = 0;
            loop {
                response = spisd_send_cmd(CMD1, 0);
                if response == 0x00 {
                    break;
                }
                j += 1;
                if j >= 0xFFF {
                    break;
                }
            }
            if response != 0x00 {
                return SPISD_RESULT_TIMEOUT as i32;
            }
            unsafe {
                (*sd).card_type = CARD_TYPE_MMC;
            }
        } else {
            unsafe {
                (*sd).card_type = CARD_TYPE_SDV1;
            }
        }
        mx_set_baud(SIO2_BAUD_DIV_FAST);
        response = spisd_send_cmd(CMD59, 0);
        if response != 0x00 {
            return SPISD_RESULT_TIMEOUT as i32;
        }
        response = spisd_send_cmd(CMD16, 512);
        if response != 0x00 {
            return SPISD_RESULT_TIMEOUT as i32;
        }
    } else {
        return SPISD_RESULT_ERROR as i32;
    }
    SPISD_RESULT_OK as i32
}

/// `spisd_get_card_info`: CMD9 CSD (+CMD10 CID read for
/// protocol fidelity), compute sector count into `bd`.
#[inline(never)]
fn spisd_get_card_info() -> i32 {
    unsafe {
        let sd = sdcard();
        let csd_p = (*sd).csd.as_mut_ptr();
        let mut result = spisd_send_cmd(CMD9, 0);
        if result != 0x0 {
            return result as i32;
        }
        result = spisd_read_register(csd_p, 18);
        let _ = mx_write_dummy();
        if result != 0x0 {
            return SPISD_RESULT_ERROR as i32;
        }
        let mut reg_data = [0u8; 18];
        result = spisd_send_cmd(CMD10, 0);
        if result != 0x0 {
            return SPISD_RESULT_ERROR as i32;
        }
        result = spisd_read_register(reg_data.as_mut_ptr(), 18);
        let _ = mx_write_dummy();
        if result != 0x0 {
            return SPISD_RESULT_ERROR as i32;
        }
        let bd_p = bd_ptr();
        let csd_struct = (*sd).csd[0] >> 6;
        if csd_struct == 0 {
            // CSD v1 (byte offsets per the packed layout;
            // see crate docs).
            let c = (*sd).csd;
            let read_bl_len = c[5] & 0xF;
            let c_size_mult = (((c[9] & 0x3) as u32) << 1) | ((c[10] & 0x1) as u32);
            let c_size = (((c[6] & 0x3) as u32) << 10) | ((c[7] as u32) << 2) | ((c[8] & 0x3) as u32);
            let block_nr = (c_size + 1) << (c_size_mult + 2);
            let block_len = 1u32 << read_bl_len;
            let capacity = block_nr * block_len;
            (*bd_p).sector_count = (capacity / 512) as u64;
        } else if csd_struct == 1 {
            let c = (*sd).csd;
            let c_size = (((c[7] & 0x3F) as u32) << 16) | ((c[8] as u32) << 8) | (c[9] as u32);
            (*bd_p).sector_count = ((c_size + 1) * 1024) as u64;
        }
        #[cfg(not(feature = "mini"))]
        {
            let sc = (*bd_p).sector_count as u32;
            let ss = (*bd_p).sector_size;
            Kprintf(
                b"MX4SIO: %lu %u-byte logical blocks: (%luMB / %luMiB)\n\0".as_ptr(),
                sc,
                ss,
                sc / ((1000 * 1000) / ss),
                sc / ((1024 * 1024) / ss),
            );
        }
    }
    SPISD_RESULT_OK as i32
}

#[inline(never)]
fn spisd_recover() -> i32 {
    let mut rv: u32 = 0;
    for _ in 0..64 {
        mx_rx_pio(core::ptr::addr_of_mut!(rv) as *mut u8, 4);
    }
    if spisd_init_card() != SPISD_RESULT_OK as i32 {
        return SPISD_RESULT_ERROR as i32;
    }
    if spisd_get_card_info() != SPISD_RESULT_OK as i32 {
        return SPISD_RESULT_ERROR as i32;
    }
    SPISD_RESULT_OK as i32
}

#[inline(never)]
fn spisd_read_multi_begin(sector_in: u32) -> u8 {
    let mut results = mx_wait_equal(0xFF, 4000);
    if results == SPISD_RESULT_OK {
        let mut sector = sector_in;
        if unsafe { (*sdcard()).card_type } != CARD_TYPE_SDV2HC {
            sector <<= 9;
        }
        results = spisd_send_cmd(CMD18, sector);
        if results == SPISD_RESULT_OK {
            results = mx_wait_equal(0xFE, 100000);
        }
    }
    results
}

#[inline(never)]
fn spisd_read_multi_do(buffer: *mut u8, count: u16) -> i32 {
    unsafe {
        let c = cmd_ptr();
        (*c).buffer = buffer;
        (*c).sector_count = count;
        (*c).sectors_transferred = 0;
        (*c).sectors_reversed = 0;
        (*c).response = SPISD_RESULT_OK;
        (*c).abort = 0;
        mx_start_rx_dma(buffer);
        loop {
            let mut resbits: u32 = 0;
            let _ = WaitEventFlag(
                event_flag_id(),
                EF_SIO2_INTR_REVERSE | EF_SIO2_INTR_COMPLETE,
                1,
                &mut resbits,
            );
            if resbits & EF_SIO2_INTR_REVERSE != 0 {
                let _ = ClearEventFlag(event_flag_id(), !EF_SIO2_INTR_REVERSE);
                while (*c).sectors_reversed < (*c).sectors_transferred && (*c).abort == 0 {
                    let buf = (*c).buffer.add((*c).sectors_reversed as usize * SECTOR_SIZE) as *mut u32;
                    reverse_buffer(buf, (SECTOR_SIZE / 4) as u32);
                    #[cfg(feature = "crc16")]
                    {
                        let crc_a = crc16(buf as *const u8, SECTOR_SIZE as i32);
                        let crc_b = (*c).crc[(*c).sectors_reversed as usize];
                        if crc_a != crc_b {
                            (*c).abort = CMD_ABORT_CRC16_INVALID;
                        }
                    }
                    if (*c).abort == 0 {
                        (*c).sectors_reversed += 1;
                    }
                }
            }
            if resbits & EF_SIO2_INTR_COMPLETE != 0 {
                let _ = ClearEventFlag(event_flag_id(), !EF_SIO2_INTR_COMPLETE);
                break;
            }
        }
        (*c).sectors_reversed as i32
    }
}

#[inline(never)]
fn spisd_read_multi_end() {
    let _ = spisd_send_cmd(CMD12, 0);
}

#[inline(never)]
fn spisd_write_multi_begin(sector_in: u32, count: u16) -> u8 {
    let mut results = mx_wait_equal(0xFF, 4000);
    if results == SPISD_RESULT_OK {
        let mut sector = sector_in;
        if unsafe { (*sdcard()).card_type } != CARD_TYPE_SDV2HC {
            sector <<= 9;
        }
        if unsafe { (*sdcard()).card_type } != CARD_TYPE_MMC {
            let _ = spisd_send_cmd(CMD55, 0);
            results = spisd_send_cmd(ACMD23, count as u32);
        }
        results = spisd_send_cmd(CMD25, sector);
    }
    let _ = mx_write_dummy();
    let _ = mx_write_dummy();
    let _ = mx_write_dummy();
    results
}

#[inline(never)]
fn spisd_write_multi_do(buffer: *mut u8, count: u16) -> i32 {
    unsafe {
        let c = cmd_ptr();
        (*c).buffer = buffer;
        (*c).sector_count = count;
        (*c).sectors_transferred = 0;
        (*c).sectors_reversed = 0;
        (*c).response = SPISD_RESULT_OK;
        (*c).abort = 0;
        let _ = mx_write_byte(0xFC);
        mx_start_tx_dma(buffer);
        let mut resbits: u32 = 0;
        let _ = WaitEventFlag(event_flag_id(), EF_SIO2_INTR_COMPLETE, 1, &mut resbits);
        if resbits & EF_SIO2_INTR_COMPLETE != 0 {
            let _ = ClearEventFlag(event_flag_id(), !EF_SIO2_INTR_COMPLETE);
        }
        (*c).sectors_transferred as i32
    }
}

#[inline(never)]
fn spisd_write_multi_end() -> u8 {
    let mut results = mx_write_byte(0xFD);
    if results != 0x0 {
        let _ = mx_write_dummy();
        let _ = mx_write_dummy();
        results = mx_wait_equal(0xFF, 0x800000);
        if results == SPISD_RESULT_OK {
            let _ = mx_write_dummy();
            let _ = mx_write_dummy();
        }
    }
    let _ = mx_write_dummy();
    results
}

static mut BOUNCE: [u32; SECTOR_SIZE / 4] = [0; SECTOR_SIZE / 4];

#[inline(never)]
fn bounce_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(BOUNCE) as *mut u32)
}

extern "C" fn spisd_read(_bd: *mut BlockDevice, sector_in: u64, buffer: *mut c_void, count: u16) -> i32 {
    if count == 0 {
        return 0;
    }
    unsafe {
        if (buffer as u32) & 3 != 0 {
            let mut i: u16 = 0;
            while i < count {
                if spisd_read(_bd, sector_in + i as u64, bounce_ptr() as *mut c_void, 1) != 1 {
                    break;
                }
                core::ptr::copy_nonoverlapping(
                    bounce_ptr() as *const u8,
                    (buffer as *mut u8).add(i as usize * SECTOR_SIZE),
                    SECTOR_SIZE,
                );
                i += 1;
            }
            return i as i32;
        }
    }
    let mut sectors_left = count;
    let mut results: u16 = 0;
    let mut retries: u16 = 0;
    let mut sector = sector_in as u32;
    let mut buf = buffer as *mut u8;
    mx_lock(INTR_RX);
    while sectors_left > 0 && retries < MAX_RETRIES {
        let r = spisd_read_multi_begin(sector);
        if r != SPISD_RESULT_OK {
            break;
        }
        results = spisd_read_multi_do(buf, sectors_left).max(0) as u16;
        sectors_left -= results;
        if sectors_left > 0 {
            buf = unsafe { buf.add(results as usize * SECTOR_SIZE) };
            sector += results as u32;
            let abort = unsafe { (*cmd_ptr()).abort };
            if abort == CMD_ABORT_NO_READ_TOKEN {
                if spisd_recover() != SPISD_RESULT_OK as i32 {
                    break;
                }
            }
        }
        spisd_read_multi_end();
        retries += 1;
    }
    unsafe {
        (*sdcard()).used = 1;
    }
    mx_unlock(INTR_RX);
    (count - sectors_left) as i32
}

extern "C" fn spisd_write(_bd: *mut BlockDevice, sector_in: u64, buffer: *const c_void, count: u16) -> i32 {
    if count == 0 {
        return 0;
    }
    unsafe {
        if (buffer as u32) & 3 != 0 {
            let mut i: u16 = 0;
            while i < count {
                core::ptr::copy_nonoverlapping(
                    (buffer as *const u8).add(i as usize * SECTOR_SIZE),
                    bounce_ptr() as *mut u8,
                    SECTOR_SIZE,
                );
                if spisd_write(_bd, sector_in + i as u64, bounce_ptr() as *const c_void, 1) != 1 {
                    break;
                }
                i += 1;
            }
            return i as i32;
        }
    }
    let mut sectors_left = count;
    let mut results: u16 = 0;
    let mut retries: u16 = 0;
    let mut sector = sector_in as u32;
    let mut wbuf = buffer as *mut u8;
    reverse_buffer(wbuf as *mut u32, ((count as usize * SECTOR_SIZE) / 4) as u32);
    mx_lock(INTR_TX);
    while sectors_left > 0 && retries < MAX_RETRIES {
        let r = spisd_write_multi_begin(sector, sectors_left);
        if r != SPISD_RESULT_OK {
            break;
        }
        results = spisd_write_multi_do(wbuf, sectors_left).max(0) as u16;
        sectors_left -= results;
        if sectors_left > 0 {
            wbuf = unsafe { wbuf.add(results as usize * SECTOR_SIZE) };
            sector += results as u32;
        }
        let er = spisd_write_multi_end();
        if er != SPISD_RESULT_OK {
            break;
        }
        retries += 1;
    }
    unsafe {
        (*sdcard()).used = 1;
    }
    mx_unlock(INTR_TX);
    (count - sectors_left) as i32
}

extern "C" fn spisd_flush(_bd: *mut BlockDevice) {}

extern "C" fn spisd_stop(_bd: *mut BlockDevice) -> i32 {
    0
}

static mut BD: BlockDevice = BlockDevice {
    priv_: core::ptr::null_mut(),
    name: b"sdc\0".as_ptr(),
    dev_nr: 1,
    par_nr: 0,
    par_id: 0x00,
    sector_size: SECTOR_SIZE as u32,
    sector_offset: 0,
    sector_count: 0,
    read: Some(spisd_read),
    write: Some(spisd_write),
    flush: Some(spisd_flush),
    stop: Some(spisd_stop),
    path: b"mx4sio\0".as_ptr(),
};

#[inline(never)]
fn bd_ptr() -> *mut BlockDevice {
    core::hint::black_box(core::ptr::addr_of_mut!(BD))
}

// --- card detection thread + module lifecycle ---

#[inline(never)]
fn sd_detect() {
    mx_lock(INTR_NONE);
    unsafe {
        let sd = sdcard();
        if (*sd).initialized == 0 {
            #[cfg(not(feature = "mini"))]
            m_printf!(b"MX4SIO: Trying to init card\n\0");
            if spisd_init_card() == SPISD_RESULT_OK as i32 {
                if spisd_get_card_info() == SPISD_RESULT_OK as i32 {
                    bdm_connect_bd(bd_ptr());
                    (*sd).initialized = 1;
                }
            }
        } else {
            let results = spisd_read_status_register();
            if results != 0x0 {
                let r2 = spisd_recover();
                if (*sd).initialized == 1 && r2 != SPISD_RESULT_OK as i32 {
                    bdm_disconnect_bd(bd_ptr());
                    (*sd).initialized = 0;
                }
            }
        }
    }
    mx_unlock(INTR_NONE);
}

extern "C" fn sd_detect_thread(_arg: *mut c_void) {
    #[cfg(not(feature = "mini"))]
    m_printf!(b"MX4SIO: card detection thread running\n\0");
    loop {
        unsafe {
            DelayThread(1000 * 1000);
        }
        unsafe {
            let sd = sdcard();
            if (*sd).used == 0 {
                sd_detect();
            }
            (*sd).used = 0;
        }
    }
}

#[inline(never)]
fn module_start(argc: i32, argv: *mut u8) -> i32 {
    #[cfg(not(feature = "mini"))]
    {
        m_printf!(b"MX4SIO: Starting module\n\0");
        let mut i = 0;
        while i < argc {
            unsafe {
                let s = *(argv as *const *const u8).add(i as usize);
                Kprintf(b"MX4SIO:  - argv[%d] = %s\n\0".as_ptr(), i, s);
            }
            i += 1;
        }
    }
    #[cfg(feature = "mini")]
    let _ = (argc, argv);
    mx_init_td(global_ctrl());
    // Event flag (EA_MULTI).
    let param = prussia_iop_kernel::eventflag::IopEvent {
        attr: 2,
        option: 0,
        bits: 0,
    };
    let ef = unsafe { imp::CreateEventFlag(&param as *const _ as *const c_void) };
    if ef < 0 {
        return MODULE_NO_RESIDENT_END;
    }
    set_event_flag(ef);
    if hook_init() < 0 {
        unsafe {
            DeleteEventFlag(ef);
        }
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        sceSetDMAPriority(DMAC_SIO2_IN, 3);
        sceSetDMAPriority(DMAC_SIO2_OUT, 3);
        sceEnableDMAChannel(DMAC_SIO2_IN);
        sceEnableDMAChannel(DMAC_SIO2_OUT);
    }
    // Flush the post-reboot response garbage (upstream).
    mx_lock(INTR_NONE);
    let mut rv: u32 = 0;
    mx_rx_pio(core::ptr::addr_of_mut!(rv) as *mut u8, 4);
    mx_unlock(INTR_NONE);
    // Detection thread.
    let tparam = prussia_iop_kernel::thread::IopThread {
        attr: prussia_iop_kernel::thread::TH_C,
        option: 0,
        func: sd_detect_thread as *const c_void,
        stack_size: 0x1000,
        priority: prussia_iop_kernel::thread::USER_LOWEST_PRIORITY as u32,
    };
    let tid = unsafe {
        imp::CreateThread(&tparam as *const prussia_iop_kernel::thread::IopThread as *mut c_void)
    };
    if tid < 0 {
        hook_deinit();
        unsafe {
            DeleteEventFlag(ef);
        }
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        *core::ptr::addr_of_mut!(SD_DETECT_THREAD_ID) = tid;
        let r = StartThread(tid, core::ptr::null_mut());
        if r < 0 {
            DeleteThread(tid);
            hook_deinit();
            DeleteEventFlag(ef);
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

#[inline(never)]
fn module_stop(argc: i32, argv: *mut u8) -> i32 {
    #[cfg(not(feature = "mini"))]
    {
        m_printf!(b"MX4SIO: Stopping module\n\0");
        let mut i = 0;
        while i < argc {
            unsafe {
                let s = *(argv as *const *const u8).add(i as usize);
                Kprintf(b"MX4SIO:  - argv[%d] = %s\n\0".as_ptr(), i, s);
            }
            i += 1;
        }
    }
    #[cfg(feature = "mini")]
    let _ = (argc, argv);
    unsafe {
        DeleteThread(*core::ptr::addr_of!(SD_DETECT_THREAD_ID));
    }
    hook_deinit();
    unsafe {
        DeleteEventFlag(event_flag_id());
    }
    // Upstream returns MODULE_NO_RESIDENT_END here (unload).
    MODULE_NO_RESIDENT_END
}

/// Module entry (upstream `_start`: argc<0 is the stop path).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    #[cfg(not(feature = "mini"))]
    m_printf!(b"MX4SIO: MX4SIO v1.2\n\0");
    if argc >= 0 {
        module_start(argc, argv)
    } else {
        module_stop(-argc, argv)
    }
}
