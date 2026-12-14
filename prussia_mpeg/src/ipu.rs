//! IPU hardware control layer (port of ps2sdk `libmpeg_core.c`,
//! Academic Free License 2.0): bitstream FIFO feeding over DMA
//! channel 4, VDEC/BDEC command issue, suspend/resume around
//! CSC conversion on channel 3, and reference-image staging over
//! the SPR-to-SPR DMA channel 9.
//!
//! Register addresses are from `ee_regs.h`. All I/O is volatile
//! MMIO; module-level state mirrors the C globals (the decoder
//! is a singleton).

use crate::{BlockFn, MotionFn};
use core::ptr;
use prussia_kernel::handlers::{add_dmac_handler, i_disable_dmac, remove_dmac_handler, DmacHandlerRegistration};
use prussia_kernel::sema::{Sema, SemaConfig};
use prussia_kernel::InInterrupt;

// ---- IPU / DMAC registers (ee_regs.h) ----

const IPU_CMD: usize = 0x1000_2000;
const IPU_CTRL: usize = 0x1000_2010;
const IPU_BP: usize = 0x1000_2020;
const IPU_TOP: usize = 0x1000_2030;
const IPU_IN_FIFO: usize = 0x1000_7010;
const D3_CHCR: usize = 0x1000_b000;
const D3_MADR: usize = 0x1000_b010;
const D3_QWC: usize = 0x1000_b020;
const D4_CHCR: usize = 0x1000_b400;
const D4_MADR: usize = 0x1000_b410;
const D4_QWC: usize = 0x1000_b420;
const D9_CHCR: usize = 0x1000_d400;
const D9_QWC: usize = 0x1000_d420;
const D9_TADR: usize = 0x1000_d430;
const D9_SADR: usize = 0x1000_d480;
const D_STAT: usize = 0x1000_e010;
const D_ENABLER: usize = 0x1000_f520;
const D_ENABLEW: usize = 0x1000_f590;

/// Address of the IPU control register (for direct access by
/// the sequence-extension parser, as in C).
pub(crate) const IPU_CTRL_ADDR: usize = IPU_CTRL;

fn rd32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}
fn wr32(addr: usize, v: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, v) }
}
fn rd64(addr: usize) -> u64 {
    unsafe { ptr::read_volatile(addr as *const u64) }
}
fn wr64(addr: usize, v: u64) {
    unsafe { ptr::write_volatile(addr as *mut u64, v) }
}

const IPU_CMD_BUSY: u64 = 1 << 63;
const IPU_CTRL_BUSY: u32 = 1 << 31;
const IPU_CTRL_RST: u32 = 1 << 30;
const IPU_CTRL_MP1: u32 = 1 << 23;
const IPU_CTRL_ECD: u32 = 1 << 14;

const CMD_BCLR: u64 = 0x0000_0000;
const CMD_BDEC: u64 = 0x2000_0000;
const CMD_VDEC: u64 = 0x3000_0000;
const CMD_FDEC: u64 = 0x4000_0000;
const CMD_SETIQ: u64 = 0x5000_0000;
const CMD_CSC: u64 = 0x7000_0000;

const VDEC_MBAI: u64 = 0x0000_0000;
const VDEC_MBTYPE: u64 = 0x0400_0000;
const VDEC_MCODE: u64 = 0x0800_0000;
const VDEC_DMV: u64 = 0x0c00_0000;

const CODE_SEQ_END: u32 = 0x0000_01b7;

/// One 8x8-subpicture macroblock in decoder frame storage
/// (`_MPEGMacroBlock8`, 384 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct MacroBlock8 {
    /// Luma plane (16x16).
    pub y: [[u8; 16]; 16],
    /// Cb plane (8x8).
    pub cb: [[u8; 8]; 8],
    /// Cr plane (8x8).
    pub cr: [[u8; 8]; 8],
}

/// Macroblock raster coordinate (`_MPEGMBXY`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct MbXy {
    /// Horizontal macroblock index.
    pub x: u8,
    /// Vertical macroblock index.
    pub y: u8,
}

/// One motion-compensation reference (`_MPEGMotion`); field
/// offsets are consumed by the vendored asm kernels.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Motion {
    /// Reference macroblock pointer.
    pub p_src: *mut u8,
    /// Destination luma (shorts, SPR or frame).
    pub p_dst_y: *mut i16,
    /// Destination chroma (shorts).
    pub p_dst_cbcr: *mut i16,
    /// Horizontal offset within the reference macroblock.
    pub x: i32,
    /// Vertical offset within the reference macroblock.
    pub y: i32,
    /// Block height (8 or 16).
    pub h: i32,
    /// Interlace flag (field vs frame addressing).
    pub f_int: i32,
    /// Source field (0/1).
    pub field: i32,
    /// Luma motion kernel (asm).
    pub mc_luma: Option<MotionFn>,
    /// Chroma motion kernel (asm).
    pub mc_chroma: Option<MotionFn>,
}

/// Motion-compensation work set for one macroblock
/// (`_MPEGMotions`); offsets consumed by asm kernels.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Motions {
    /// Macroblock destination luma base.
    pub p_mb_dst_y: *mut u8,
    /// Macroblock destination chroma base.
    pub p_mb_dst_cbcr: *mut u8,
    /// Block source (SPR staging/result).
    pub p_src: *mut u8,
    /// SPR block staging address.
    pub p_spr_blk: *mut u8,
    /// SPR result staging address.
    pub p_spr_res: *mut u8,
    /// SPR motion-reference staging address.
    pub p_spr_mc: *mut u8,
    /// Frame stride in bytes.
    pub stride: i32,
    /// Number of valid `motion` entries.
    pub n_motions: i32,
    /// Block put/add kernel (asm).
    pub block_op: Option<BlockFn>,
    /// Reference list; index 0 is the terminator slot check.
    pub motion: [Motion; 7],
}

const _: () = assert!(core::mem::size_of::<MacroBlock8>() == 384);
const _: () = assert!(core::mem::size_of::<Motion>() == 40);
const _: () = assert!(core::mem::size_of::<Motions>() == 316);

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct CscParam {
    source: u32,
    dest: u32,
    blocks: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct IpuState {
    d4_chcr: u32,
    d4_madr: u32,
    d4_qwc: u32,
    d3_chcr: u32,
    d3_madr: u32,
    d3_qwc: u32,
    ipu_ctrl: u32,
    ipu_bp: u32,
}

#[repr(C, align(64))]
struct DmaPack([u8; 17 * 16]);

#[repr(C, align(64))]
struct FeedBounce([u8; 2048]);

static mut DMA_PACK: DmaPack = DmaPack([0; 17 * 16]);
static mut FEED_BOUNCE: FeedBounce = FeedBounce([0; 2048]);
static mut SET_DMA_FUNC: Option<extern "C" fn(*mut core::ffi::c_void) -> i32> = None;
static mut SET_DMA_ARG: *mut core::ffi::c_void = ptr::null_mut();
static mut P_EOF: *mut i32 = ptr::null_mut();
static mut SEMA: Option<Sema> = None;
static mut CSC_HANDLER: Option<DmacHandlerRegistration> = None;
static mut DUMMY4_HANDLER: Option<DmacHandlerRegistration> = None;
static mut DUMMY9_HANDLER: Option<DmacHandlerRegistration> = None;
static mut CSC_PARAM: CscParam = CscParam {
    source: 0,
    dest: 0,
    blocks: 0,
};
static mut CSC_FLAG: u32 = 0;
static mut IPU_STATE: IpuState = IpuState {
    d4_chcr: 0,
    d4_madr: 0,
    d4_qwc: 0,
    d3_chcr: 0,
    d3_madr: 0,
    d3_qwc: 0,
    ipu_ctrl: 0,
    ipu_bp: 0,
};
static mut BITS_BUFFERED: u32 = 0;
static mut LOCAL_BITS: u32 = 0;

static QM_INTRA: [u32; 16] = [
    0x1310_1008, 0x1616_1310, 0x1616_1616, 0x1b1a_181a, 0x1a1a_1b1b, 0x1b1b_1a1a, 0x1d1d_1d1b,
    0x1d22_2222, 0x1b1b_1d1d, 0x2020_1d1d, 0x2625_2222, 0x2223_2325, 0x2826_2623, 0x3030_2828,
    0x3838_2e2e, 0x5345_453a,
];
static QM_NON_INTRA: [u32; 16] = [0x1010_1010; 16];

fn syncl() {
    unsafe { core::arch::asm!("sync", options(nostack, nomem)) }
}

fn intr_save() -> u32 {
    let saved = prussia_rt::cop0::Status::load().bits();
    prussia_rt::interrupts::disable();
    saved
}

fn intr_restore(saved: u32) {
    if saved & 0x3 != 0 {
        prussia_rt::interrupts::enable();
    }
}

// ---- lifecycle ----

/// `_MPEG_Initialize`: reset IPU, start MP1 mode, register the
/// CSC completion handler, clear bit-reader state.
pub fn initialize(
    data_cb: extern "C" fn(*mut core::ffi::c_void) -> i32,
    cb_user: *mut core::ffi::c_void,
    eof_flag: *mut i32,
) {
    wr32(IPU_CTRL, IPU_CTRL_RST);
    while rd32(IPU_CTRL) & IPU_CTRL_BUSY != 0 {}
    wr64(IPU_CMD, CMD_BCLR);
    while rd32(IPU_CTRL) & IPU_CTRL_BUSY != 0 {}
    wr32(IPU_CTRL, rd32(IPU_CTRL) | IPU_CTRL_MP1);
    wr32(D3_QWC, 0);
    wr32(D4_QWC, 0);
    // Channels 3 (IPU->EE), 4 (EE->IPU) and 9 (SPR->SPR) are
    // programmed by raw MMIO below; make sure the DMAC enables
    // for them are set (ps2sdk sample does the equivalent via
    // dma_channel_initialize).
    let _ = prussia_kernel::handlers::enable_dmac(3);
    let _ = prussia_kernel::handlers::enable_dmac(4);
    let _ = prussia_kernel::handlers::enable_dmac(9);
    unsafe {
        SET_DMA_FUNC = Some(data_cb);
        SET_DMA_ARG = cb_user;
        P_EOF = eof_flag;
        *eof_flag = 0;
        BITS_BUFFERED = 0;
        LOCAL_BITS = 0;
        CSC_FLAG = 0;
    }
    // Dummy handlers for the TIE interrupts of channels 4 and 9:
    // completion there is polled via STR, but an unhandled DMAC
    // interrupt wedges PCSX2's HLE kernel dispatch.
    let dummy4 = add_dmac_handler(4, dummy_handler, 0, ptr::null_mut()).ok();
    let dummy9 = add_dmac_handler(9, dummy_handler, 0, ptr::null_mut()).ok();
    let sema = Sema::create(SemaConfig::new(1, 0)).expect("mpeg csc sema");
    let reg = add_dmac_handler(
        3,
        csc_handler,
        0,
        unsafe { ptr::addr_of_mut!(CSC_PARAM) as *mut core::ffi::c_void },
    )
    .ok();
    unsafe {
        SEMA = Some(sema);
        CSC_HANDLER = reg;
        DUMMY4_HANDLER = dummy4;
        DUMMY9_HANDLER = dummy9;
    }
}

/// `_MPEG_Destroy`: wait out any CSC, unregister handler/semaphore.
pub fn destroy() {
    while unsafe { ptr::read_volatile(ptr::addr_of!(CSC_FLAG)) } != 0 {}
    unsafe {
        if let Some(reg) = CSC_HANDLER.take() {
            let _ = remove_dmac_handler(reg);
        }
        if let Some(reg) = DUMMY4_HANDLER.take() {
            let _ = remove_dmac_handler(reg);
        }
        if let Some(reg) = DUMMY9_HANDLER.take() {
            let _ = remove_dmac_handler(reg);
        }
        SEMA = None;
    }
}

// ---- suspend / resume ----

fn ipu_suspend() {
    let saved = intr_save();
    let enabler = rd32(D_ENABLER);
    wr32(D_ENABLEW, enabler | 0x10000);
    syncl();
    wr32(D4_CHCR, rd32(D4_CHCR) & !0x100);
    unsafe {
        let st = &mut *ptr::addr_of_mut!(IPU_STATE);
        st.d4_chcr = rd32(D4_CHCR);
        st.d4_madr = rd32(D4_MADR);
        st.d4_qwc = rd32(D4_QWC);
    }
    wr32(D_ENABLEW, enabler);
    intr_restore(saved);

    while rd32(IPU_CTRL) & 0xf0 != 0 {}

    let saved = intr_save();
    let enabler = rd32(D_ENABLER);
    wr32(D_ENABLEW, enabler | 0x10000);
    syncl();
    wr32(D3_CHCR, rd32(D3_CHCR) & !0x100);
    unsafe {
        let st = &mut *ptr::addr_of_mut!(IPU_STATE);
        st.d3_chcr = rd32(D3_CHCR);
        st.d3_madr = rd32(D3_MADR);
        st.d3_qwc = rd32(D3_QWC);
        st.ipu_ctrl = rd32(IPU_CTRL);
        st.ipu_bp = rd32(IPU_BP);
    }
    wr32(D_ENABLEW, enabler);
    intr_restore(saved);
}

/// `_MPEG_Suspend` (asm counterpart in `libmpeg_op.s` is not
/// used; suspend is core-only).
pub fn suspend() {
    while unsafe { ptr::read_volatile(ptr::addr_of!(CSC_FLAG)) } != 0 {}
    ipu_suspend();
}

fn ipu_resume() {
    let st = unsafe { &*ptr::addr_of!(IPU_STATE) };
    if st.d3_qwc != 0 {
        wr32(D3_MADR, st.d3_madr);
        wr32(D3_QWC, st.d3_qwc);
        wr32(D3_CHCR, st.d3_chcr | 0x100);
    }
    let qw_to_reinsert = ((st.ipu_bp >> 16) & 3) + ((st.ipu_bp >> 8) & 0xf);
    let actual_qwc = st.d4_qwc + qw_to_reinsert;
    if actual_qwc != 0 {
        wr64(IPU_CMD, CMD_BCLR | (st.ipu_bp as u64 & 0x7f));
        while rd64(IPU_CMD) & IPU_CMD_BUSY != 0 {}
        wr32(IPU_CTRL, st.ipu_ctrl);
        wr32(D4_MADR, st.d4_madr.wrapping_sub(qw_to_reinsert * 16));
        wr32(D4_QWC, actual_qwc);
        wr32(D4_CHCR, st.d4_chcr | 0x100);
    }
}

/// `_MPEG_Resume`.
pub fn resume() {
    ipu_resume();
}

// ---- CSC (YUV macroblocks -> RGBA32 tiles) ----

fn dummy_handler(_token: &mut InInterrupt, _channel: i32, _user: *mut core::ffi::c_void) -> i32 {
    0
}

fn csc_handler(_token: &mut InInterrupt, _channel: i32, user: *mut core::ffi::c_void) -> i32 {
    let cp = unsafe { &mut *(user as *mut CscParam) };
    if cp.blocks == 0 {
        let _ = i_disable_dmac(_token, 3);
        unsafe {
            if let Some(sema) = (*ptr::addr_of!(SEMA)).as_ref() {
                let _ = sema.i_signal(_token);
            }
            ptr::write_volatile(ptr::addr_of_mut!(CSC_FLAG), 0);
        }
        return -1;
    }
    let mut mbc = cp.blocks;
    if mbc > 0x3ff {
        mbc = 0x3ff;
    }
    wr32(D3_MADR, cp.dest);
    wr32(D4_MADR, cp.source);
    cp.source = cp.source.wrapping_add((mbc as u32) * (core::mem::size_of::<MacroBlock8>() as u32));
    cp.dest = cp.dest.wrapping_add((mbc as u32) * (16 * 16 * 4));
    cp.blocks -= mbc;
    wr32(D3_QWC, ((mbc as u32) * (16 * 16 * 4)) >> 4);
    wr32(D4_QWC, ((mbc as u32) * (core::mem::size_of::<MacroBlock8>() as u32)) >> 4);
    wr32(D4_CHCR, 0x101);
    wr64(IPU_CMD, CMD_CSC | mbc as u64);
    wr32(D3_CHCR, 0x100);
    -1
}

/// `_MPEG_CSCImage`: convert `mbcount` YUV macroblocks at
/// `source` into RGBA32 tiles at `dest` (blocking). Returns the
/// first chunk's block count like upstream.
pub fn csc_image(source: *const u8, dest: *mut u8, mbcount: i32) -> i32 {
    ipu_suspend();
    wr64(IPU_CMD, CMD_BCLR);
    wr32(D_STAT, 8);
    let mut mbc = mbcount;
    if mbc > 0x3ff {
        mbc = 0x3ff;
    }
    wr32(D3_MADR, dest as u32);
    wr32(D4_MADR, source as u32);
    unsafe {
        let cp = &mut *ptr::addr_of_mut!(CSC_PARAM);
        cp.source = (source as u32).wrapping_add((mbc as u32) * (core::mem::size_of::<MacroBlock8>() as u32));
        cp.dest = (dest as u32).wrapping_add((mbc as u32) * (16 * 16 * 4));
        cp.blocks = mbcount - mbc;
    }
    wr32(D4_QWC, ((mbc as u32) * (core::mem::size_of::<MacroBlock8>() as u32)) >> 4);
    wr32(D3_QWC, ((mbc as u32) * (16 * 16 * 4)) >> 4);
    let _ = prussia_kernel::handlers::enable_dmac(3);
    wr32(D4_CHCR, 0x101);
    wr64(IPU_CMD, CMD_CSC | mbc as u64);
    wr32(D3_CHCR, 0x100);
    unsafe {
        ptr::write_volatile(ptr::addr_of_mut!(CSC_FLAG), 1);
        if let Some(sema) = (*ptr::addr_of!(SEMA)).as_ref() {
            let _ = sema.wait();
        }
    }
    ipu_resume();
    mbc
}

// ---- bitstream feeding / reading ----

/// Feed one chunk (<=2048 bytes) to the IPU input FIFO over D4
/// (normal mode); tail padding uses a static bounce buffer.
pub fn feed_chunk(src: *const u8, len: usize) {
    {
        let mut spin = 0u32;
        while rd32(D4_CHCR) & 0x100 != 0 {
            spin += 1;
            if spin == 1_000_000 {


            }
        }
    }
    let (madr, qwc) = if len % 16 == 0 {
        (src, (len / 16) as u32)
    } else {
        let bounce = unsafe { ptr::addr_of_mut!(FEED_BOUNCE.0) as *mut u8 };
        unsafe {
            ptr::copy_nonoverlapping(src, bounce, len);
            ptr::write_bytes(bounce.add(len), 0, 16 - (len % 16));
        }
        (bounce as *const u8, ((len + 15) / 16) as u32)
    };
    prussia_kernel::sync_dcache(madr, unsafe { madr.add((qwc as usize) * 16) });
    wr32(D4_MADR, madr as u32);
    wr32(D4_QWC, qwc);
    wr32(D4_CHCR, 0x101);
}

fn bits_in_fifo() -> i32 {
    let bp_reg = rd32(IPU_BP);
    let bp = (bp_reg & 0x7f) as i32;
    let ifc = ((bp_reg >> 8) & 0xf) as i32;
    let fp = ((bp_reg >> 16) & 0x3) as i32;
    (ifc << 7) + (fp << 7) - bp
}

fn needs_bits() -> bool {
    bits_in_fifo() < 32
}

fn req_data() -> bool {
    if rd32(D4_QWC) == 0 {
        let cb = unsafe { *ptr::addr_of!(SET_DMA_FUNC) };
        let arg = unsafe { *ptr::addr_of!(SET_DMA_ARG) };
        let empty = match cb {
            Some(f) => f(arg) == 0,
            None => true,
        };
        if empty {
            unsafe {
                BITS_BUFFERED = 32;
                LOCAL_BITS = CODE_SEQ_END;
                if !P_EOF.is_null() {
                    *P_EOF = 1;
                }
            }
            return true;
        }
    }
    false
}

fn ipu_sync() {
    let mut ctrl = rd32(IPU_CTRL);
    let mut i = 0;
    // Bounded (~2 emulated seconds): after a wait_bdec teardown
    // the IPU/D4 state can leave ECD/BUSY stuck on PCSX2; callers
    // treat expiry as no-progress (EOF synthesis in req_data
    // normally terminates scans long before this bound).
    let t0 = prussia_rt::cop0::TimerCount::load().value();
    while ctrl & IPU_CTRL_ECD == 0 {
        if prussia_rt::cop0::TimerCount::load().value().wrapping_sub(t0) > 600_000_000 {
            return;
        }
        if needs_bits() && req_data() {
            return;
        }
        if i > 500 && req_data() {
            return;
        }
        if ctrl & IPU_CTRL_BUSY == 0 {
            return;
        }
        ctrl = rd32(IPU_CTRL);
        i += 1;
    }
}

fn ipu_sync_data() -> u32 {
    let mut ctrl = rd32(IPU_CTRL);
    let mut cmd = rd64(IPU_CMD);
    let mut i = 0;
    while ctrl & IPU_CTRL_ECD == 0 {
        if needs_bits() && req_data() {
            return CODE_SEQ_END;
        }
        if i > 500 && req_data() {
            return CODE_SEQ_END;
        }
        if cmd & IPU_CMD_BUSY == 0 {
            return cmd as u32;
        }
        cmd = rd64(IPU_CMD);
        ctrl = rd32(IPU_CTRL);
        i += 1;
        if i == 200000 {
        }
    }
    cmd as u32
}

fn get_bits_raw(bits: u32) -> u32 {
    ipu_sync();
    let buffered = unsafe { BITS_BUFFERED };
    if buffered < bits {
        wr64(IPU_CMD, CMD_FDEC);
        let v = ipu_sync_data();
        unsafe {
            LOCAL_BITS = v;
            BITS_BUFFERED = 32;
        }
    }
    wr64(IPU_CMD, CMD_FDEC | bits as u64);
    unsafe {
        BITS_BUFFERED -= bits;
        let ret = LOCAL_BITS >> ((32 - bits) & 0x1f);
        LOCAL_BITS <<= bits & 0x1f;
        ret
    }
}

fn show_bits_raw(bits: u32) -> u32 {
    if unsafe { BITS_BUFFERED } < bits {
        ipu_sync();
        wr64(IPU_CMD, CMD_FDEC);
        let v = ipu_sync_data();
        unsafe {
            LOCAL_BITS = v;
            BITS_BUFFERED = 32;
        }
    }
    unsafe { LOCAL_BITS >> ((32 - bits) & 0x1f) }
}

/// `_MPEG_GetBits`.
pub fn get_bits(bits: u32) -> u32 {
    get_bits_raw(bits)
}

/// `_MPEG_ShowBits`.
pub fn show_bits(bits: u32) -> u32 {
    show_bits_raw(bits)
}

/// `_MPEG_AlignBits`.
pub fn align_bits() {
    ipu_sync();
    let var3 = (0u32).wrapping_sub(rd32(IPU_BP) & 7) & 7;
    if var3 != 0 {
        get_bits_raw(var3);
    }
}

/// `_MPEG_NextStartCode`: next 32-bit start code (0x000001xx).
pub fn next_start_code() -> u32 {
    align_bits();
    // Bounded scan (~4MB of bits): at stream end req_data
    // synthesizes SEQ_END, but a desynced FIFO can otherwise
    // spin here forever; report SEQ_END instead.
    let mut scanned = 0u32;
    while show_bits_raw(24) != 1 {
        get_bits_raw(8);
        scanned += 1;
        if scanned > 4_000_000 {
            return CODE_SEQ_END;
        }
    }
    show_bits_raw(32)
}

// ---- quantizer / VDEC / BDEC commands ----

fn fifo_write_qword(src: *const u32) {
    // 128-bit store into the IPU in-FIFO (lq/sq in C). A volatile
    // u128 access compiles to the same pair on this target.
    unsafe {
        let v = ptr::read_volatile(src as *const u128);
        ptr::write_volatile(IPU_IN_FIFO as *mut u128, v);
    }
}

/// `_MPEG_SetDefQM`: load default intra/non-intra quantizers.
pub fn set_def_qm() {
    ipu_suspend();
    wr64(IPU_CMD, CMD_BCLR);
    while rd32(IPU_CTRL) & IPU_CTRL_BUSY != 0 {}
    for i in 0..4 {
        fifo_write_qword(unsafe { QM_INTRA.as_ptr().add(i * 4) });
    }
    wr64(IPU_CMD, CMD_SETIQ);
    while rd32(IPU_CTRL) & IPU_CTRL_BUSY != 0 {}
    for i in 0..4 {
        fifo_write_qword(unsafe { QM_NON_INTRA.as_ptr().add(i * 4) });
    }
    wr64(IPU_CMD, CMD_SETIQ | 0x0800_0000);
    while rd32(IPU_CTRL) & IPU_CTRL_BUSY != 0 {}
    ipu_resume();
}

/// `_MPEG_SetQM`: select a quantizer loaded from the stream.
pub fn set_qm(iqm: i32) {
    ipu_sync();
    wr64(IPU_CMD, CMD_SETIQ | ((iqm as u64) << 27));
    unsafe { BITS_BUFFERED = 0 };
}

fn refill_from_top() {
    unsafe {
        BITS_BUFFERED = 32;
        LOCAL_BITS = rd64(IPU_TOP) as u32;
    }
}

/// `_MPEG_GetMBAI` (macroblock address increment).
pub fn get_mbai() -> i32 {
    let mut mbai = 0i32;
    let mut guard = 0u32;
    ipu_sync();
    loop {
        guard += 1;
        if guard == 1_000_000 {
        }
        wr64(IPU_CMD, CMD_VDEC | VDEC_MBAI);
        let ret = (ipu_sync_data() & 0xffff) as i32;
        if ret == 0 {
            return 0;
        }
        if ret == 0x23 {
            mbai += 0x21;
        }
        if ret < 0x22 {
            mbai += ret;
            break;
        }
    }
    refill_from_top();
    mbai
}

/// `_MPEG_GetMBType`.
pub fn get_mb_type() -> i32 {
    ipu_sync();
    wr64(IPU_CMD, CMD_VDEC | VDEC_MBTYPE);
    let mut ret = ipu_sync_data();
    if ret != 0 {
        ret &= 0xffff;
        refill_from_top();
    }
    ret as i32
}

/// `_MPEG_GetMotionCode`; -32768 on error (no code).
pub fn get_motion_code() -> i32 {
    ipu_sync();
    wr64(IPU_CMD, CMD_VDEC | VDEC_MCODE);
    let ret = ipu_sync_data();
    if ret == 0 {
        return -32768;
    }
    refill_from_top();
    ret as u16 as i16 as i32
}

/// `_MPEG_GetDMVector`.
pub fn get_dm_vector() -> i32 {
    ipu_sync();
    wr64(IPU_CMD, CMD_VDEC | VDEC_DMV);
    let ret = ipu_sync_data() & 0xffff;
    refill_from_top();
    ret as i32
}

/// `_MPEG_SetIDCP` (intra DC precision from the stream).
pub fn set_idcp() {
    let var1 = get_bits_raw(2);
    wr32(IPU_CTRL, (rd32(IPU_CTRL) & !0x3_0000) | (var1 << 0x10));
}

/// `_MPEG_SetQSTIVFAS` (quantizer scale type / intra VLC / AVC).
pub fn set_qstivfas() {
    let qst = get_bits_raw(1);
    let ivf = get_bits_raw(1);
    let asc = get_bits_raw(1);
    wr32(
        IPU_CTRL,
        (rd32(IPU_CTRL) & !0x0070_0000) | (qst << 22) | (ivf << 21) | (asc << 20),
    );
}

/// `_MPEG_SetPCT`: picture coding type into IPU ctrl.
pub fn set_pct(arg0: u32) {
    ipu_sync();
    wr32(IPU_CTRL, (rd32(IPU_CTRL) & !0x0700_0000) | (arg0 << 0x18));
}

/// `_MPEG_BDEC`: decode one macroblock's coefficients into SPR.
pub fn bdec(mbi: i32, dcr: i32, dt: i32, qsc: i32, spaddr: *mut u8) {
    wr32(D3_MADR, ((spaddr as u32) & !0xf000_0000) | 0x8000_0000);
    wr32(D3_QWC, 0x30);
    wr32(D3_CHCR, 0x100);
    ipu_sync();
    wr64(
        IPU_CMD,
        CMD_BDEC
            | ((mbi as u64) << 27)
            | ((dcr as u64) << 26)
            | ((dt as u64) << 25)
            | ((qsc as u64) << 16),
    );
}

/// `_MPEG_WaitBDEC`: 1 when a macroblock is ready, 0 at stream end.
pub fn wait_bdec() -> i32 {
    // Bounded wait (~1 emulated second by COP0 timer): on
    // hardware BDEC completes in microseconds, but PCSX2's IPU
    // emulation can leave D3_QWC nonzero forever for some
    // B-picture macroblocks; taking the same teardown path as
    // EOF there keeps decoding moving instead of hanging.
    let t0 = prussia_rt::cop0::TimerCount::load().value();
    loop {
        if prussia_rt::cop0::TimerCount::load().value().wrapping_sub(t0) > 300_000_000 {
            break;
        }
        ipu_sync();
        let eof = unsafe { if P_EOF.is_null() { 0 } else { *P_EOF } };
        if eof != 0 {
            break;
        }
        if rd32(IPU_CTRL) & IPU_CTRL_ECD != 0 {
            break;
        }
        if rd32(D3_QWC) == 0 {
            refill_from_top();
            return 1;
        }
    }
    ipu_suspend();
    wr32(IPU_CTRL, IPU_CTRL_RST);
    ipu_resume();
    let saved = intr_save();
    let enabler = rd32(D_ENABLER);
    wr32(D_ENABLEW, enabler | 0x10000);
    wr32(D3_CHCR, 0);
    wr32(D_ENABLEW, enabler & !0x10000);
    intr_restore(saved);
    wr32(D3_QWC, 0);
    unsafe {
        BITS_BUFFERED = 0;
        LOCAL_BITS = 0;
    }
    0
}

/// `_MPEG_dma_ref_image`: stage reference macroblocks into SPR
/// over the D9 (SPR-to-SPR) DMA chain. `motions[i].p_src` is
/// rewritten to the staged slot; the slot after the last motion
/// gets a null luma kernel as terminator.
pub fn dma_ref_image(mb: *mut MacroBlock8, motions: *mut Motion, n_motions: i64, width: i32) {
    if n_motions <= 0 {
        return;
    }
    if n_motions > 7 {
        return;
    }
    let mbwidth = (width as usize) * core::mem::size_of::<MacroBlock8>();
    while rd32(D9_CHCR) & 0x100 != 0 {}
    wr32(D9_QWC, 0);
    wr32(D9_SADR, mb as u32 & 0x0fff_ffff);
    let pack_base = unsafe { ptr::addr_of_mut!(DMA_PACK.0) as *mut u8 };
    wr32(D9_TADR, pack_base as u32);
    let mut q = pack_base as usize | 0x2000_0000;
    let mut cur = mb;
    for i in 0..n_motions as usize {
        let motion = unsafe { &mut *motions.add(i) };
        let src = motion.p_src as u32;
        for off in [0u32, mbwidth as u32] {
            let tag = prussia_dma::make_dmatag(0x30, prussia_dma::dmatag_id::REF, (src + off) as u64);
            unsafe { ptr::write_volatile(q as *mut u64, tag) };
            q += 8;
            unsafe { ptr::write_volatile(q as *mut u64, 0) };
            q += 8;
        }
        motion.p_src = cur as *mut u8;
        cur = unsafe { cur.add(4) };
    }
    // DMATAG_REFE(q,0,0,0,0,0): id 0 / qwc 0 terminator.
    unsafe {
        ptr::write_volatile(q as *mut u64, 0);
        ptr::write_volatile((q + 8) as *mut u64, 0);
    }
    unsafe {
        let last = &mut *motions.add(n_motions as usize);
        last.mc_luma = None;
    }
    syncl();
    wr32(D9_CHCR, 0x105);
}
