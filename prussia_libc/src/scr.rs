//! EE on-screen debug console (`ee/debug` scr_* + callstack,
//! transliteration of `scr_printf.c`/`font.c`/`callstack.c`,
//! AFL 2.0): raw GS programming plus direct GIF-channel DMA
//! (channel 2 register pokes, exactly upstream — including
//! `DmaReset` nuking the whole DMAC at `init_scr`, so call it
//! before any SIF/DMA use like upstream expects).
//!
//! Deviations: the Rust entry point is [`scr_print`] taking
//! `core::fmt::Arguments` (the C ABI `scr_printf`/`scr_vprintf`
//! are provided too, formatting through this crate's printf
//! core). `ps2GetStackTrace`'s `main` comparison uses the
//! program's `main` symbol (present in EE binaries built the
//! usual way); the fixed `ra_limit = 0x200000` scan bound is
//! upstream's and preserved.

use core::ffi::c_void;

/// 8x8 MSX font (`font.c` `msx[]`, 2047 bytes + implicit NUL).
static MSX: [u8; 2048] = [
    0, 0, 0, 0, 0, 0, 0, 0, 60, 66, 165, 129, 165, 153, 66, 60,
    60, 126, 219, 255, 255, 219, 102, 60, 108, 254, 254, 254, 124, 56, 16, 0,
    16, 56, 124, 254, 124, 56, 16, 0, 16, 56, 84, 254, 84, 16, 56, 0,
    16, 56, 124, 254, 254, 16, 56, 0, 0, 0, 0, 48, 48, 0, 0, 0,
    255, 255, 255, 231, 231, 255, 255, 255, 56, 68, 130, 130, 130, 68, 56, 0,
    199, 187, 125, 125, 125, 187, 199, 255, 15, 3, 5, 121, 136, 136, 136, 112,
    56, 68, 68, 68, 56, 16, 124, 16, 48, 40, 36, 36, 40, 32, 224, 192,
    60, 36, 60, 36, 36, 228, 220, 24, 16, 84, 56, 238, 56, 84, 16, 0,
    16, 16, 16, 124, 16, 16, 16, 16, 16, 16, 16, 255, 0, 0, 0, 0,
    0, 0, 0, 255, 16, 16, 16, 16, 16, 16, 16, 240, 16, 16, 16, 16,
    16, 16, 16, 31, 16, 16, 16, 16, 16, 16, 16, 255, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 0, 0, 0, 255, 0, 0, 0, 0,
    0, 0, 0, 31, 16, 16, 16, 16, 0, 0, 0, 240, 16, 16, 16, 16,
    16, 16, 16, 31, 0, 0, 0, 0, 16, 16, 16, 240, 0, 0, 0, 0,
    129, 66, 36, 24, 24, 36, 66, 129, 1, 2, 4, 8, 16, 32, 64, 128,
    128, 64, 32, 16, 8, 4, 2, 1, 0, 16, 16, 255, 16, 16, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 32, 32, 32, 32, 0, 0, 32, 0,
    80, 80, 80, 0, 0, 0, 0, 0, 80, 80, 248, 80, 248, 80, 80, 0,
    32, 120, 160, 112, 40, 240, 32, 0, 192, 200, 16, 32, 64, 152, 24, 0,
    64, 160, 64, 168, 144, 152, 96, 0, 16, 32, 64, 0, 0, 0, 0, 0,
    16, 32, 64, 64, 64, 32, 16, 0, 64, 32, 16, 16, 16, 32, 64, 0,
    32, 168, 112, 32, 112, 168, 32, 0, 0, 32, 32, 248, 32, 32, 0, 0,
    0, 0, 0, 0, 0, 32, 32, 64, 0, 0, 0, 120, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 96, 96, 0, 0, 0, 8, 16, 32, 64, 128, 0,
    112, 136, 152, 168, 200, 136, 112, 0, 32, 96, 160, 32, 32, 32, 248, 0,
    112, 136, 8, 16, 96, 128, 248, 0, 112, 136, 8, 48, 8, 136, 112, 0,
    16, 48, 80, 144, 248, 16, 16, 0, 248, 128, 224, 16, 8, 16, 224, 0,
    48, 64, 128, 240, 136, 136, 112, 0, 248, 136, 16, 32, 32, 32, 32, 0,
    112, 136, 136, 112, 136, 136, 112, 0, 112, 136, 136, 120, 8, 16, 96, 0,
    0, 0, 32, 0, 0, 32, 0, 0, 0, 0, 32, 0, 0, 32, 32, 64,
    24, 48, 96, 192, 96, 48, 24, 0, 0, 0, 248, 0, 248, 0, 0, 0,
    192, 96, 48, 24, 48, 96, 192, 0, 112, 136, 8, 16, 32, 0, 32, 0,
    112, 136, 8, 104, 168, 168, 112, 0, 32, 80, 136, 136, 248, 136, 136, 0,
    240, 72, 72, 112, 72, 72, 240, 0, 48, 72, 128, 128, 128, 72, 48, 0,
    224, 80, 72, 72, 72, 80, 224, 0, 248, 128, 128, 240, 128, 128, 248, 0,
    248, 128, 128, 240, 128, 128, 128, 0, 112, 136, 128, 184, 136, 136, 112, 0,
    136, 136, 136, 248, 136, 136, 136, 0, 112, 32, 32, 32, 32, 32, 112, 0,
    56, 16, 16, 16, 144, 144, 96, 0, 136, 144, 160, 192, 160, 144, 136, 0,
    128, 128, 128, 128, 128, 128, 248, 0, 136, 216, 168, 168, 136, 136, 136, 0,
    136, 200, 200, 168, 152, 152, 136, 0, 112, 136, 136, 136, 136, 136, 112, 0,
    240, 136, 136, 240, 128, 128, 128, 0, 112, 136, 136, 136, 168, 144, 104, 0,
    240, 136, 136, 240, 160, 144, 136, 0, 112, 136, 128, 112, 8, 136, 112, 0,
    248, 32, 32, 32, 32, 32, 32, 0, 136, 136, 136, 136, 136, 136, 112, 0,
    136, 136, 136, 136, 80, 80, 32, 0, 136, 136, 136, 168, 168, 216, 136, 0,
    136, 136, 80, 32, 80, 136, 136, 0, 136, 136, 136, 112, 32, 32, 32, 0,
    248, 8, 16, 32, 64, 128, 248, 0, 112, 64, 64, 64, 64, 64, 112, 0,
    0, 0, 128, 64, 32, 16, 8, 0, 112, 16, 16, 16, 16, 16, 112, 0,
    32, 80, 136, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 248, 0,
    64, 32, 16, 0, 0, 0, 0, 0, 0, 0, 112, 8, 120, 136, 120, 0,
    128, 128, 176, 200, 136, 200, 176, 0, 0, 0, 112, 136, 128, 136, 112, 0,
    8, 8, 104, 152, 136, 152, 104, 0, 0, 0, 112, 136, 248, 128, 112, 0,
    16, 40, 32, 248, 32, 32, 32, 0, 0, 0, 104, 152, 152, 104, 8, 112,
    128, 128, 240, 136, 136, 136, 136, 0, 32, 0, 96, 32, 32, 32, 112, 0,
    16, 0, 48, 16, 16, 16, 144, 96, 64, 64, 72, 80, 96, 80, 72, 0,
    96, 32, 32, 32, 32, 32, 112, 0, 0, 0, 208, 168, 168, 168, 168, 0,
    0, 0, 176, 200, 136, 136, 136, 0, 0, 0, 112, 136, 136, 136, 112, 0,
    0, 0, 176, 200, 200, 176, 128, 128, 0, 0, 104, 152, 152, 104, 8, 8,
    0, 0, 176, 200, 128, 128, 128, 0, 0, 0, 120, 128, 240, 8, 240, 0,
    64, 64, 240, 64, 64, 72, 48, 0, 0, 0, 144, 144, 144, 144, 104, 0,
    0, 0, 136, 136, 136, 80, 32, 0, 0, 0, 136, 168, 168, 168, 80, 0,
    0, 0, 136, 80, 32, 80, 136, 0, 0, 0, 136, 136, 152, 104, 8, 112,
    0, 0, 248, 16, 32, 64, 248, 0, 24, 32, 32, 64, 32, 32, 24, 0,
    32, 32, 32, 0, 32, 32, 32, 0, 192, 32, 32, 16, 32, 32, 192, 0,
    64, 168, 16, 0, 0, 0, 0, 0, 0, 0, 32, 80, 248, 0, 0, 0,
    112, 136, 128, 128, 136, 112, 32, 96, 144, 0, 0, 144, 144, 144, 104, 0,
    16, 32, 112, 136, 248, 128, 112, 0, 32, 80, 112, 8, 120, 136, 120, 0,
    72, 0, 112, 8, 120, 136, 120, 0, 32, 16, 112, 8, 120, 136, 120, 0,
    32, 0, 112, 8, 120, 136, 120, 0, 0, 112, 128, 128, 128, 112, 16, 96,
    32, 80, 112, 136, 248, 128, 112, 0, 80, 0, 112, 136, 248, 128, 112, 0,
    32, 16, 112, 136, 248, 128, 112, 0, 80, 0, 0, 96, 32, 32, 112, 0,
    32, 80, 0, 96, 32, 32, 112, 0, 64, 32, 0, 96, 32, 32, 112, 0,
    80, 0, 32, 80, 136, 248, 136, 0, 32, 0, 32, 80, 136, 248, 136, 0,
    16, 32, 248, 128, 240, 128, 248, 0, 0, 0, 108, 18, 126, 144, 110, 0,
    62, 80, 144, 156, 240, 144, 158, 0, 96, 144, 0, 96, 144, 144, 96, 0,
    144, 0, 0, 96, 144, 144, 96, 0, 64, 32, 0, 96, 144, 144, 96, 0,
    64, 160, 0, 160, 160, 160, 80, 0, 64, 32, 0, 160, 160, 160, 80, 0,
    144, 0, 144, 144, 176, 80, 16, 224, 80, 0, 112, 136, 136, 136, 112, 0,
    80, 0, 136, 136, 136, 136, 112, 0, 32, 32, 120, 128, 128, 120, 32, 32,
    24, 36, 32, 248, 32, 226, 92, 0, 136, 80, 32, 248, 32, 248, 32, 0,
    192, 160, 160, 200, 156, 136, 136, 140, 24, 32, 32, 248, 32, 32, 32, 64,
    16, 32, 112, 8, 120, 136, 120, 0, 16, 32, 0, 96, 32, 32, 112, 0,
    32, 64, 0, 96, 144, 144, 96, 0, 32, 64, 0, 144, 144, 144, 104, 0,
    80, 160, 0, 160, 208, 144, 144, 0, 40, 80, 0, 200, 168, 152, 136, 0,
    0, 112, 8, 120, 136, 120, 0, 248, 0, 96, 144, 144, 144, 96, 0, 240,
    32, 0, 32, 64, 128, 136, 112, 0, 0, 0, 0, 248, 128, 128, 0, 0,
    0, 0, 0, 248, 8, 8, 0, 0, 132, 136, 144, 168, 84, 132, 8, 28,
    132, 136, 144, 168, 88, 168, 60, 8, 32, 0, 0, 32, 32, 32, 32, 0,
    0, 0, 36, 72, 144, 72, 36, 0, 0, 0, 144, 72, 36, 72, 144, 0,
    40, 80, 32, 80, 136, 248, 136, 0, 40, 80, 112, 8, 120, 136, 120, 0,
    40, 80, 0, 112, 32, 32, 112, 0, 40, 80, 0, 32, 32, 32, 112, 0,
    40, 80, 0, 112, 136, 136, 112, 0, 80, 160, 0, 96, 144, 144, 96, 0,
    40, 80, 0, 136, 136, 136, 112, 0, 80, 160, 0, 160, 160, 160, 80, 0,
    252, 72, 72, 72, 232, 8, 80, 32, 0, 80, 0, 80, 80, 80, 16, 32,
    192, 68, 200, 84, 236, 84, 158, 4, 16, 168, 64, 0, 0, 0, 0, 0,
    0, 32, 80, 136, 80, 32, 0, 0, 136, 16, 32, 64, 128, 40, 0, 0,
    124, 168, 168, 104, 40, 40, 40, 0, 56, 64, 48, 72, 72, 48, 8, 112,
    0, 0, 0, 0, 0, 0, 255, 255, 240, 240, 240, 240, 15, 15, 15, 15,
    0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 60, 60, 0, 0, 0, 255, 255, 255, 255, 255, 255, 0, 0,
    192, 192, 192, 192, 192, 192, 192, 192, 15, 15, 15, 15, 240, 240, 240, 240,
    252, 252, 252, 252, 252, 252, 252, 252, 3, 3, 3, 3, 3, 3, 3, 3,
    63, 63, 63, 63, 63, 63, 63, 63, 17, 34, 68, 136, 17, 34, 68, 136,
    136, 68, 34, 17, 136, 68, 34, 17, 254, 124, 56, 16, 0, 0, 0, 0,
    0, 0, 0, 0, 16, 56, 124, 254, 128, 192, 224, 240, 224, 192, 128, 0,
    1, 3, 7, 15, 7, 3, 1, 0, 255, 126, 60, 24, 24, 60, 126, 255,
    129, 195, 231, 255, 255, 231, 195, 129, 240, 240, 240, 240, 0, 0, 0, 0,
    0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0,
    0, 0, 0, 0, 240, 240, 240, 240, 51, 51, 204, 204, 51, 51, 204, 204,
    0, 32, 32, 80, 80, 136, 248, 0, 32, 32, 112, 32, 112, 32, 32, 0,
    0, 0, 0, 80, 136, 168, 80, 0, 255, 255, 255, 255, 255, 255, 255, 255,
    0, 0, 0, 0, 255, 255, 255, 255, 240, 240, 240, 240, 240, 240, 240, 240,
    15, 15, 15, 15, 15, 15, 15, 15, 255, 255, 255, 255, 0, 0, 0, 0,
    0, 0, 104, 144, 144, 144, 104, 0, 48, 72, 72, 112, 72, 72, 112, 192,
    248, 136, 128, 128, 128, 128, 128, 0, 248, 80, 80, 80, 80, 80, 152, 0,
    248, 136, 64, 32, 64, 136, 248, 0, 0, 0, 120, 144, 144, 144, 96, 0,
    0, 80, 80, 80, 80, 104, 128, 128, 0, 80, 160, 32, 32, 32, 32, 0,
    248, 32, 112, 168, 168, 112, 32, 248, 32, 80, 136, 248, 136, 80, 32, 0,
    112, 136, 136, 136, 80, 80, 216, 0, 48, 64, 64, 32, 80, 80, 80, 32,
    0, 0, 0, 80, 168, 168, 80, 0, 8, 112, 168, 168, 168, 112, 128, 0,
    56, 64, 128, 248, 128, 64, 56, 0, 112, 136, 136, 136, 136, 136, 136, 0,
    0, 248, 0, 248, 0, 248, 0, 0, 32, 32, 248, 32, 32, 0, 248, 0,
    192, 48, 8, 48, 192, 0, 248, 0, 24, 96, 128, 96, 24, 0, 248, 0,
    16, 40, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 160, 64,
    0, 32, 0, 248, 0, 32, 0, 0, 0, 80, 160, 0, 80, 160, 0, 0,
    0, 24, 36, 36, 24, 0, 0, 0, 0, 48, 120, 120, 48, 0, 0, 0,
    0, 0, 0, 0, 48, 0, 0, 0, 62, 32, 32, 32, 160, 96, 32, 0,
    160, 80, 80, 80, 0, 0, 0, 0, 64, 160, 32, 64, 224, 0, 0, 0,
    0, 56, 56, 56, 56, 56, 56, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

const MX: i16 = 80;
const MY: i16 = 40;

static mut CUR_X: i16 = 0;
static mut CUR_Y: i16 = 0;
static mut BG_COLOR: u32 = 0;
static mut FONT_COLOR: u32 = 0x00ff_ffff;
static mut CURSOR_COLOR: u32 = 0x00ff_ffff;
static mut CURSOR_ON: i16 = 0;
static mut DEFCOLS: [u32; 16] = [0; 16];

fn cur_x() -> i16 { unsafe { *core::ptr::addr_of!(CUR_X) } }
fn cur_y() -> i16 { unsafe { *core::ptr::addr_of!(CUR_Y) } }
fn set_cur_x(v: i16) { unsafe { *core::ptr::addr_of_mut!(CUR_X) = v } }
fn set_cur_y(v: i16) { unsafe { *core::ptr::addr_of_mut!(CUR_Y) = v } }

// DMAC channel 2 (GIF) registers (ee_regs.h).
const D2_CHCR: usize = 0x1000_a000;
const D2_MADR: usize = 0x1000_a010;
const D2_QWC: usize = 0x1000_a020;
const D2_TADR: usize = 0x1000_a030;
const D2_ASR0: usize = 0x1000_a040;
const D2_ASR1: usize = 0x1000_a050;
const D_STAT: usize = 0x1000_e010;
const D_CTRL: usize = 0x1000_e000;
const D_PCR: usize = 0x1000_e020;
const D_SQWC: usize = 0x1000_e030;
const D_RBSR: usize = 0x1000_e040;
const D_RBOR: usize = 0x1000_e050;
// GS privileged registers.
const GS_CSR: usize = 0x1200_1000;
const GS_PMODE: usize = 0x1200_0000;
const GS_DISPFB2: usize = 0x1200_0090;
const GS_DISPLAY2: usize = 0x1200_00a0;

fn w32(addr: usize, v: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, v) }
}
fn r32(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn dma02_wait() {
    while r32(D2_CHCR) & 0x100 != 0 {}
}

fn progdma(addr: usize, size_qwords: u32) {
    w32(D2_QWC, size_qwords);
    w32(D2_MADR, addr as u32);
    w32(D2_CHCR, 0x101);
}

fn dma_reset() {
    w32(0x1000_a080, 0);
    w32(D2_CHCR, 0);
    w32(D2_TADR, 0);
    w32(D2_MADR, 0);
    w32(D2_ASR1, 0);
    w32(D2_ASR0, 0);
    w32(D_STAT, 0xff1f);
    w32(D_STAT, r32(D_STAT) & (0xff1f << 16));
    w32(D_CTRL, 0);
    w32(D_PCR, 0);
    w32(D_SQWC, 0);
    w32(D_RBOR, 0);
    w32(D_RBSR, 0);
    w32(D_CTRL, r32(D_CTRL) | 1);
}

/// `t_setupscr` (scr_printf.c): 15-qword environment packet.
#[repr(C, align(16))]
struct SetupScr {
    dd0: [u64; 6],
    dw0: [u32; 2],
    dd1: [u64; 1],
    dh: [u16; 4],
    dd2: [u64; 21],
}

const SETUPSCR_TEMPLATE: SetupScr = SetupScr {
    dd0: [0x100000000000800E, 0xE, 0xA0000, 0x4C, 0x8C, 0x4E],
    dw0: [27648, 30976],
    dd1: [0x18],
    dh: [0, 639, 0, 223],
    dd2: [
        0x40, 1, 0x1a, 1, 0x46, 0, 0x45, 0x70000,
        0x47, 0x30000, 0x47, 6, 0, 0x3F80000000000000, 1, 0x79006C00, 5,
        0x87009400, 5, 0x70000, 0x47,
    ],
};

/// `t_setupchar` (scr_printf.c): 6-qword glyph blit header.
#[repr(C, align(16))]
struct SetupChar {
    dd0: [u64; 4],
    dw0: [u32; 1],
    x: u16,
    y: u16,
    dd1: [u64; 1],
    dw1: [u32; 2],
    dd2: [u64; 5],
}

const SETUPCHAR_TEMPLATE: SetupChar = SetupChar {
    dd0: [0x1000000000000004, 0xE, 0xA000000000000, 0x50],
    dw0: [0],
    x: 100,
    y: 100,
    dd1: [0x51],
    dw1: [8, 8],
    dd2: [0x52, 0, 0x53, 0x800000000008010, 0],
};

const _: () = assert!(core::mem::size_of::<SetupScr>() == 15 * 16);
const _: () = assert!(core::mem::size_of::<SetupChar>() == 6 * 16);

static mut SETUPSCR: SetupScr = SetupScr { dd0: [0; 6], dw0: [0; 2], dd1: [0; 1], dh: [0; 4], dd2: [0; 21] };
static mut SETUPCHAR: SetupChar = SetupChar { dd0: [0; 4], dw0: [0], x: 0, y: 0, dd1: [0], dw1: [0; 2], dd2: [0; 5] };
#[repr(C, align(16))]
struct CharMap([u32; 64]);
static mut CHARMAP: CharMap = CharMap([0; 64]);

fn uncached<T>(p: *mut T) -> *mut T {
    (p as usize | 0x2000_0000) as *mut T
}

/// `init_scr`: reset DMAC + GS, program NTSC/PAL interlaced
/// FIELD mode (region from ROMVER, as upstream), upload the
/// environment packet, clear state. **Resets the whole DMAC**
/// (upstream DmaReset) — call before SIF/DMA use.
#[no_mangle]
pub extern "C" fn init_scr() {
    unsafe {
        *uncached(core::ptr::addr_of_mut!(SETUPSCR)) = SETUPSCR_TEMPLATE;
    }
    set_cur_x(0);
    set_cur_y(0);
    scr_setbgcolor(0);
    scr_setfontcolor(0x00ff_ffff);
    scr_setcursorcolor(0x00ff_ffff);
    let defs: [u32; 16] = [
        0x000000, 0xDA3700, 0xDD963A, 0x981788, 0x1F0FC5, 0xCCCCCC, 0x009CC1, 0x767676,
        0xFF783B, 0xD6D661, 0x0CC616, 0x9E00B4, 0x5648E7, 0xF2F2F2, 0xA5F1F9, 0xFFFFFF,
    ];
    unsafe {
        *core::ptr::addr_of_mut!(DEFCOLS) = defs;
    }
    scr_setCursor(1);
    dma_reset();
    // Init_GS(1, PAL ? 3 : 2, 0)
    prussia_rt::atomic::write_u64(GS_CSR, 0x200);
    prussia_kernel::gs_put_imr(0xff00);
    let mode = if prussia_fileio::setup_rom_info()[4] == b'E' { 3 } else { 2 };
    prussia_kernel::set_gs_crt(1, mode, 0);
    // SetVideoMode
    prussia_rt::atomic::write_u64(GS_PMODE, 0xff62);
    prussia_rt::atomic::write_u64(GS_DISPFB2, 0x1400);
    prussia_rt::atomic::write_u64(GS_DISPLAY2, 0x001b_f9ff_0983_227c);
    dma02_wait();
    progdma(core::ptr::addr_of!(SETUPSCR) as usize, 15);
    dma02_wait();
}

/// `scr_setbgcolor`.
#[no_mangle]
pub extern "C" fn scr_setbgcolor(color: u32) {
    unsafe { *core::ptr::addr_of_mut!(BG_COLOR) = color }
}

/// `scr_setfontcolor`.
#[no_mangle]
pub extern "C" fn scr_setfontcolor(color: u32) {
    unsafe { *core::ptr::addr_of_mut!(FONT_COLOR) = color }
}

/// `scr_setcursorcolor`.
#[no_mangle]
pub extern "C" fn scr_setcursorcolor(color: u32) {
    unsafe { *core::ptr::addr_of_mut!(CURSOR_COLOR) = color }
}

fn hex2int(c: u8) -> i32 {
    if c.is_ascii_digit() {
        return (c - b'0') as i32;
    }
    let c = c & !0x20;
    if (b'A'..=b'F').contains(&c) {
        return (c - b'A' + 10) as i32;
    }
    -1
}

/// `scr_change_defaultcolor(index, color)`.
#[no_mangle]
pub extern "C" fn scr_change_defaultcolor(index: i32, color: u32) {
    if (0..16).contains(&index) {
        unsafe {
            (*core::ptr::addr_of_mut!(DEFCOLS))[index as usize] = color;
        }
    }
}

/// `scr_setfontcolorescape(bg_digit, fg_digit)` (not in debug.h;
/// defined upstream in scr_printf.c).
pub fn scr_setfontcolorescape(n1: u8, n2: u8) {
    let bg = hex2int(n1);
    let fg = hex2int(n2);
    if bg >= 0 {
        let c = unsafe { (*core::ptr::addr_of!(DEFCOLS))[bg as usize] };
        scr_setbgcolor(c);
    }
    if fg >= 0 {
        let c = unsafe { (*core::ptr::addr_of!(DEFCOLS))[fg as usize] };
        scr_setfontcolor(c);
    }
}

/// `scr_putchar(x, y, color, ch)`: blit one 8x8 glyph through a
/// BITBLTBUF/TRXPOS/TRXREG/TRXDIR setup + IMAGE packet on the
/// GIF DMA channel (upstream order preserved).
#[no_mangle]
pub extern "C" fn scr_putchar(x: i32, y: i32, color: u32, ch: i32) {
    unsafe {
        let sc = uncached(core::ptr::addr_of_mut!(SETUPCHAR));
        *sc = SETUPCHAR_TEMPLATE;
        (*sc).x = x as u16;
        (*sc).y = y as u16;
    }
    progdma(core::ptr::addr_of!(SETUPCHAR) as usize, 6);
    let bgcolor = unsafe { *core::ptr::addr_of!(BG_COLOR) };
    let base = ((ch as u8) as usize) * 8;
    unsafe {
        let cm = uncached(core::ptr::addr_of_mut!(CHARMAP)) as *mut u32;
        let mut l = 0usize;
        for i in 0..8 {
            let font = MSX[base + i];
            for j in 0..8 {
                let pixel = if font & (128 >> j) != 0 { color } else { bgcolor };
                *cm.add(l + j) = pixel;
            }
            l += 8;
        }
    }
    dma02_wait();
    progdma(core::ptr::addr_of!(CHARMAP) as usize, (8 * 8 * 4) / 16);
    dma02_wait();
}

/// `scr_clearchar(X, Y)` (cell coords).
#[no_mangle]
pub extern "C" fn scr_clearchar(cx: i32, cy: i32) {
    let bg = unsafe { *core::ptr::addr_of!(BG_COLOR) };
    scr_putchar(cx * 8, cy * 8, bg, b' ' as i32);
}

/// `scr_clearline(Y)`.
#[no_mangle]
pub extern "C" fn scr_clearline(cy: i32) {
    for i in 0..MX {
        scr_putchar(i as i32 * 8, cy * 8, unsafe { *core::ptr::addr_of!(BG_COLOR) }, b' ' as i32);
    }
}

fn process_text(buf: &[u8]) {
    let bufsz = buf.len() as i32;
    let mut i = 0i32;
    while i < bufsz {
        let c = buf[i as usize];
        match c {
            b'\n' => {
                set_cur_x(0);
                let mut y = cur_y() + 1;
                if y == MY {
                    y = 0;
                }
                set_cur_y(y);
                scr_clearline(y as i32);
            }
            b'\t' => {
                for _ in 0..5 {
                    scr_putchar(cur_x() as i32 * 7, cur_y() as i32 * 8, unsafe { *core::ptr::addr_of!(FONT_COLOR) }, b' ' as i32);
                    set_cur_x(cur_x() + 1);
                }
            }
            b'\r' => set_cur_x(0),
            0x1b => {
                if i + 2 < bufsz && buf[(i + 1) as usize].is_ascii_hexdigit() && buf[(i + 2) as usize].is_ascii_hexdigit() {
                    scr_setfontcolorescape(buf[(i + 1) as usize], buf[(i + 2) as usize]);
                    i += 2;
                }
            }
            _ => {
                scr_putchar(cur_x() as i32 * 7, cur_y() as i32 * 8, unsafe { *core::ptr::addr_of!(FONT_COLOR) }, c as i32);
                let mut x = cur_x() + 1;
                if x == MX {
                    x = 0;
                    let mut y = cur_y() + 1;
                    if y == MY {
                        y = 0;
                    }
                    set_cur_y(y);
                    scr_clearline(y as i32);
                }
                set_cur_x(x);
            }
        }
        i += 1;
    }
    if unsafe { *core::ptr::addr_of!(CURSOR_ON) } != 0 {
        scr_putchar(cur_x() as i32 * 7, cur_y() as i32 * 8, unsafe { *core::ptr::addr_of!(CURSOR_COLOR) }, 219);
    }
}

/// `scr_vprintf(format, ap)`.
#[no_mangle]
pub unsafe extern "C" fn scr_vprintf(format: *const u8, mut ap: core::ffi::VaList) {
    let mut buff = [0u8; 2048];
    let n = crate::stdio::vsnprintf_core(buff.as_mut_ptr(), buff.len(), format, &mut ap);
    let len = if n < 0 { 0 } else { core::cmp::min(n as usize, buff.len()) };
    process_text(&buff[..len]);
}

/// `scr_printf(format, ...)`.
#[no_mangle]
pub unsafe extern "C" fn scr_printf(format: *const u8, mut ap: ...) {
    scr_vprintf(format, ap);
}

/// Rust entry point: formatted on-screen print
/// (`scr_print!("{}", x)` style, via `format_args!`).
pub fn scr_print(args: core::fmt::Arguments) {
    struct Sink<'a> {
        buf: &'a mut [u8],
        pos: usize,
    }
    impl core::fmt::Write for Sink<'_> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let bytes = s.as_bytes();
            let n = core::cmp::min(bytes.len(), self.buf.len().saturating_sub(self.pos));
            self.buf[self.pos..self.pos + n].copy_from_slice(&bytes[..n]);
            self.pos += n;
            Ok(())
        }
    }
    let mut buff = [0u8; 2048];
    let pos = {
        let mut sink = Sink { buf: &mut buff, pos: 0 };
        let _ = core::fmt::Write::write_fmt(&mut sink, args);
        sink.pos
    };
    process_text(&buff[..pos]);
}

/// `scr_setXY(x, y)` (bounds-checked like upstream).
#[no_mangle]
pub extern "C" fn scr_setXY(x: i32, y: i32) {
    if x < MX as i32 && x >= 0 {
        set_cur_x(x as i16);
    }
    if y < MY as i32 && y >= 0 {
        set_cur_y(y as i16);
    }
}

/// `scr_getX`.
#[no_mangle]
pub extern "C" fn scr_getX() -> i32 {
    cur_x() as i32
}

/// `scr_getY`.
#[no_mangle]
pub extern "C" fn scr_getY() -> i32 {
    cur_y() as i32
}

/// `scr_clear`: blank all 40 rows and home the cursor.
#[no_mangle]
pub extern "C" fn scr_clear() {
    for y in 0..MY {
        scr_clearline(y as i32);
    }
    scr_setXY(0, 0);
}

/// `scr_setCursor(enable)`.
#[no_mangle]
pub extern "C" fn scr_setCursor(enable: i32) {
    unsafe { *core::ptr::addr_of_mut!(CURSOR_ON) = enable as i16 }
}

/// `scr_getCursor`.
#[no_mangle]
pub extern "C" fn scr_getCursor() -> i32 {
    unsafe { *core::ptr::addr_of!(CURSOR_ON) as i32 }
}

// ---------------------------------------------------------------------
// ps2GetStackTrace (callstack.c transliteration): scans each
// return-address site for epilogue patterns to recover the
// saved-$ra stack offset and $sp adjustment, then walks frames.

const RESTORE_RETURNVAL: u32 = 0x8fbf_0000;
const RESTORE_RETURNVAL_MASK: u32 = 0xffff_0000;
const ADJUST_STACKP_C: u32 = 0x27bd_0000;
const ADJUST_STACKP_V: u32 = 0x03a1_e821;
const SET_UPPER_C: u32 = 0x3c01_0000;
const OR_LOWER_C: u32 = 0x3421_0000;
const SET_LOWER_C: u32 = 0x3401_0000;
const RETURN: u32 = 0x03e0_0008;
const HASH_SIZE: usize = 256;

#[derive(Clone, Copy)]
struct ReturnCacheRec {
    return_address: *const u32,
    ra_offset: i32,
    sp_adjust: i32,
}

static mut RETURN_CACHE: [ReturnCacheRec; HASH_SIZE] = [ReturnCacheRec {
    return_address: core::ptr::null(),
    ra_offset: 0,
    sp_adjust: 0,
}; HASH_SIZE];

extern "C" {
    fn main();
}

fn get_return_address() -> *mut u32 {
    let ra: *mut u32;
    unsafe {
        core::arch::asm!("move {}, $31", out(reg) ra, options(nostack, nomem));
    }
    ra
}

fn get_stack_pointer() -> *mut u32 {
    let sp: *mut u32;
    unsafe {
        core::arch::asm!("move {}, $29", out(reg) sp, options(nostack, nomem));
    }
    sp
}

/// `ps2GetStackTrace(results, max)`: fill `results` with return
/// addresses (each `ra - 8`), terminated by a 0 entry; at most
/// `max` entries are written on the normal path exactly like
/// upstream (the terminating 0 may exceed `max` by one when the
/// walk ends on the last slot — preserved upstream behaviour).
/// Caveat (upstream algorithm): the epilogue matcher looks for
/// GCC-style `lw $31,off($sp)` restores; LLVM/Rust frames use
/// `sw $31` stores instead, so walks on Rust binaries commonly
/// terminate early with the `spAdjust <= 0` punt (verified on
/// PCSX2: first entry garbage-oracle, then terminator).
#[no_mangle]
pub extern "C" fn ps2GetStackTrace(results: *mut u32, max: i32) {
    let mut results = results;
    let mut max = max;
    let mut ra = get_return_address();
    let mut sp = get_stack_pointer();
    let main_call: u32 = 0x0c00_0000 | (((main as *const core::ffi::c_void as usize) >> 2) as u32 & 0x03ff_ffff);

    while !ra.is_null() && max != 0 {
        let hash = (((ra as usize) >> 2) & (HASH_SIZE - 1)) as usize;
        let (ra_offset, sp_adjust) = unsafe {
            let rc = unsafe { &mut *core::ptr::addr_of_mut!(RETURN_CACHE).cast::<ReturnCacheRec>().add(hash) };
            if rc.return_address != ra {
                let mut found_ra = false;
                let mut found_sp = false;
                let mut found_upper = false;
                let mut found_lower = false;
                let mut const_upper: u32 = 0;
                let mut const_lower: u32 = 0;
                rc.return_address = ra;
                let mut ra_limit = 0x20_0000 as *mut u32;
                let mut ra_offset: i32 = 0;
                let mut sp_adjust: i32 = -1;
                let mut p = ra;
                while ((!found_ra || !found_sp) && (p as usize) < (ra_limit as usize)) {
                    let inst = unsafe { core::ptr::read(p) };
                    if inst & RESTORE_RETURNVAL_MASK == RESTORE_RETURNVAL
                        || inst & RESTORE_RETURNVAL_MASK == 0xdfbf_0000
                        || inst & RESTORE_RETURNVAL_MASK == 0x7bbf_0000
                    {
                        ra_offset = (inst & !RESTORE_RETURNVAL_MASK) as i32;
                        found_ra = true;
                    } else if inst & RESTORE_RETURNVAL_MASK == ADJUST_STACKP_C {
                        sp_adjust = (inst & !RESTORE_RETURNVAL_MASK) as i32;
                        found_sp = true;
                    } else if inst == ADJUST_STACKP_V {
                        sp_adjust = 0;
                        found_sp = true;
                    } else if inst & RESTORE_RETURNVAL_MASK == SET_UPPER_C {
                        const_upper = inst & !RESTORE_RETURNVAL_MASK;
                        const_lower = 0;
                        found_upper = true;
                    } else if inst & RESTORE_RETURNVAL_MASK == OR_LOWER_C {
                        const_lower = inst & !RESTORE_RETURNVAL_MASK;
                        found_lower = true;
                    } else if inst & RESTORE_RETURNVAL_MASK == SET_LOWER_C {
                        const_lower = inst & !RESTORE_RETURNVAL_MASK;
                        const_upper = 0;
                        found_lower = true;
                    } else if inst == RETURN {
                        ra_limit = unsafe { p.add(2) };
                    }
                    p = unsafe { p.add(1) };
                }
                if sp_adjust == 0 && (found_upper || found_lower) {
                    sp_adjust = ((const_upper << 16) | const_lower) as i32;
                }
                rc.ra_offset = ra_offset;
                rc.sp_adjust = sp_adjust;
                (rc.ra_offset, rc.sp_adjust)
            } else {
                (rc.ra_offset, rc.sp_adjust)
            }
        };
        if sp_adjust <= 0 {
            unsafe {
                *results = 0;
            }
            break;
        }
        ra = {
            let slot = unsafe { sp.add((ra_offset >> 2) as usize) };
            unsafe { core::ptr::read(slot) as *mut u32 }
        };
        sp = unsafe { sp.add((sp_adjust >> 2) as usize) };
        if ra.is_null() {
            unsafe {
                *results = 0;
            }
            break;
        }
        unsafe {
            *results = (ra as u32).wrapping_sub(8);
            results = results.add(1);
        }
        let prev2 = unsafe { *ra.sub(2) };
        if prev2 == main_call {
            unsafe {
                *results = 0;
            }
            break;
        }
        max -= 1;
    }
}


// ---------------------------------------------------------------------
// Screenshot (screenshot.c transliteration): GS -> EE transfer
// of one framebuffer rectangle through the VIF1/FIFO path
// (DMAC channel 1 register pokes, GS BUSDIR reversal), plus the
// TGA row writer. File output goes through `prussia_fileio`
// instead of upstream's POSIX open/write (documented; same
// EE fileio backend underneath libcglue).

const SS_D1_CHCR: usize = 0x1000_9000;
const SS_D1_MADR: usize = 0x1000_9010;
const SS_D1_QWC: usize = 0x1000_9020;
const SS_GS_CSR: usize = 0x1200_1000;
const SS_GS_BUSDIR: usize = 0x1200_1040;
const SS_VIF1_STAT: usize = 0x1000_3c00;
const SS_VIF1_FIFO: usize = 0x1000_5000;
const SS_CSR_FINISH: u64 = 1 << 1;
const SS_VIF1_FDR: u32 = 1 << 23;

fn ss_sync() {
    // EE_SYNCL equivalent (plain sync, as elsewhere in Prussia).
    unsafe {
        core::arch::asm!("sync", options(nostack, nomem));
    }
}

#[repr(C, align(16))]
struct U128x4([u32; 4]);
static mut ENABLE_PATH3: U128x4 = U128x4([(0x8000u32) | (0x06 << 24), 0, 0, 0]);

static mut SS_IN_BUFFER: [u32; 4096] = [0; 4096];
static mut SS_OUT_BUFFER: [u32; 4096] = [0; 4096];

const fn ss_giftag(nloop: u64, eop: u64, pre: u64, prim: u64, flg: u64, nreg: u64) -> u64 {
    nloop | (eop << 15) | (pre << 46) | (prim << 47) | (flg << 58) | (nreg << 60)
}
const fn ss_bitbltbuf(sbp: u64, sbw: u64, spsm: u64, dbp: u64, dbw: u64, dpsm: u64) -> u64 {
    sbp | (sbw << 16) | (spsm << 24) | (dbp << 32) | (dbw << 48) | (dpsm << 56)
}
const fn ss_trxreg(rrw: u64, rrh: u64) -> u64 {
    rrw | (rrh << 32)
}
const fn ss_trxpos(ssax: u64, ssay: u64, dsax: u64, dsay: u64, dir: u64) -> u64 {
    ssax | (ssay << 16) | (dsax << 32) | (dsay << 48) | (dir << 59)
}

/// `ps2_screenshot(pDest, VramAdress, x, y, Width, Height, Psm)`:
/// download one GS VRAM rectangle to EE memory. Returns 1 on
/// success, 0 when DMA channel 1 is busy (upstream behaviour).
/// `Psm` uses the GS PSM codes (0=CT32, 1=CT24, 2=CT16).
#[no_mangle]
pub extern "C" fn ps2_screenshot(
    pdest: *mut c_void,
    vram_address: u32,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    psm: u32,
) -> i32 {
    // PS2SS_GSPSMCT32=0, CT24=1, CT16=2 (screenshot.h local codes).
    let uq_size: u32 = if psm == 2 {
        (width * height * 2) / 16
    } else if psm == 1 {
        (width * height * 3) / 16
    } else {
        (width * height * 4) / 16
    };

    // VIF1 header words precede the GIF stream in the same buffer:
    // [NOP, MSKPATH3(0x8000), FLUSHA, DIRECT(6)] as u32s, then the
    // GIF qwords follow. Upstream overlays via u32*/u64* casts on
    // one array; we keep the same byte layout explicitly.
    #[repr(C, align(16))]
    struct FullChain {
        vif: [u32; 4],
        gif: [u64; 12],
    }
    static mut FULL_CHAIN: FullChain = FullChain { vif: [0; 4], gif: [0; 12] };
    unsafe {
        let fc = &mut *core::ptr::addr_of_mut!(FULL_CHAIN);
        fc.vif = [0, 0x8000 | (0x06 << 24), 0x13 << 24, 6 | (0x50 << 24)];
        fc.gif[0] = ss_giftag(5, 1, 0, 0, 0, 1);
        fc.gif[1] = 0x0e;
        fc.gif[2] = ss_bitbltbuf(
            vram_address as u64,
            (width / 64) as u64,
            psm as u64,
            0,
            0,
            psm as u64,
        );
        fc.gif[3] = 0x50;
        fc.gif[4] = ss_trxpos(x as u64, y as u64, 0, 0, 0);
        fc.gif[5] = 0x51;
        fc.gif[6] = ss_trxreg(width as u64, height as u64);
        fc.gif[7] = 0x52;
        fc.gif[8] = 0;
        fc.gif[9] = 0x61;
        fc.gif[10] = 1;
        fc.gif[11] = 0x53;
    }

    let prev_imr = prussia_kernel::gs_get_imr();
    prussia_kernel::gs_put_imr(prev_imr | 0x0200);
    let prev_chcr = r32(SS_D1_CHCR);
    if prev_chcr & 0x0100 != 0 {
        return 0;
    }
    prussia_rt::atomic::write_u64(SS_GS_CSR, SS_CSR_FINISH);
    prussia_kernel::flush_cache(0);
    w32(SS_D1_QWC, 0x7);
    w32(SS_D1_MADR, core::ptr::addr_of!(FULL_CHAIN) as u32);
    w32(SS_D1_CHCR, 0x101);
    ss_sync();
    while r32(SS_D1_CHCR) & 0x0100 != 0 {}
    while prussia_rt::atomic::read_u64(SS_GS_CSR) & SS_CSR_FINISH == 0 {}
    while r32(SS_VIF1_STAT) & 0x1f00_0000 != 0 {}
    w32(SS_VIF1_STAT, SS_VIF1_FDR);
    prussia_rt::atomic::write_u64(SS_GS_BUSDIR, 1);
    prussia_kernel::flush_cache(0);
    w32(SS_D1_QWC, uq_size);
    w32(SS_D1_MADR, pdest as u32);
    w32(SS_D1_CHCR, 0x100);
    ss_sync();
    while r32(SS_D1_CHCR) & 0x0100 != 0 {}
    w32(SS_D1_CHCR, prev_chcr);
    ss_sync();
    w32(SS_VIF1_STAT, 0);
    prussia_rt::atomic::write_u64(SS_GS_BUSDIR, 0);
    prussia_kernel::gs_put_imr(prev_imr);
    prussia_rt::atomic::write_u64(SS_GS_CSR, SS_CSR_FINISH);
    // Enable path3 again through the VIF1 FIFO.
    unsafe {
        let v = core::ptr::addr_of!(ENABLE_PATH3) as *const u128;
        core::ptr::write_volatile(SS_VIF1_FIFO as *mut u128, *v);
    }
    1
}

/// `ps2_screenshot_16to32_line` (upstream: empty stub).
pub fn ps2_screenshot_16to32_line(_ptemp: *mut c_void, _w: u32) {}

/// `ps2_screenshot_16to32_buffer` (upstream: empty stub).
pub fn ps2_screenshot_16to32_buffer(_ptemp: *mut c_void, _w: u32, _h: u32) {}

/// `ps2_screenshot_file(path, VramAdress, Width, Height, Psm)`:
/// write the framebuffer rectangle as a bottom-up 32-bit TGA.
/// Returns 0 (also on success — upstream returns 0 on both
/// paths; preserved).
#[no_mangle]
pub extern "C" fn ps2_screenshot_file(
    path: *const u8,
    vram_address: u32,
    width: u32,
    height: u32,
    psm: u32,
) -> i32 {
    let path_str = match cstr_lossy(path) {
        Some(s) => s,
        None => return 0,
    };
    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(_) => return 0,
    };
    let mut file = match io.open(&path_str, prussia_fileio::O_WRONLY | prussia_fileio::O_CREAT | prussia_fileio::O_TRUNC) {
        Ok(f) => f,
        Err(_) => return 0,
    };
    let mut header = [0u8; 18];
    header[2] = 2;
    header[16] = 32;
    header[17] = 8;
    let wlo = (width & 0xff) as u8;
    let whi = ((width >> 8) & 0xff) as u8;
    let hlo = (height & 0xff) as u8;
    let hhi = ((height >> 8) & 0xff) as u8;
    header[12] = wlo;
    header[13] = whi;
    header[14] = hlo;
    header[15] = hhi;
    let _ = file.write(&header);

    for y in 0..height {
        let src_y = (height - 1).wrapping_sub(y);
        let inbuf = unsafe { core::ptr::addr_of_mut!(SS_IN_BUFFER) as *mut u8 };
        ps2_screenshot(inbuf as *mut c_void, vram_address, 0, src_y, width, 1, psm);
        let out_ptr = unsafe { core::ptr::addr_of_mut!(SS_OUT_BUFFER) as *mut u32 };
        let out = unsafe { core::slice::from_raw_parts_mut(out_ptr, width as usize) };
        if psm == 2 {
            // CT16 -> 5/5/5 expand (upstream shifts).
            for (x, px) in out.iter_mut().enumerate() {
                let v = unsafe { *(inbuf.add(x * 2) as *const u16) } as u32;
                let r = (v & 31) << 3;
                let g = ((v >> 5) & 31) << 3;
                let b = ((v >> 10) & 31) << 3;
                *px = (0xff << 24) | (r << 16) | (g << 8) | b;
            }
        } else if psm == 1 {
            for (x, px) in out.iter_mut().enumerate() {
                let r = unsafe { *inbuf.add(x * 3) } as u32;
                let g = unsafe { *inbuf.add(x * 3 + 1) } as u32;
                let b = unsafe { *inbuf.add(x * 3 + 2) } as u32;
                *px = (0xff << 24) | (r << 16) | (g << 8) | b;
            }
        } else {
            for (x, px) in out.iter_mut().enumerate() {
                let r = unsafe { *inbuf.add(x * 4) } as u32;
                let g = unsafe { *inbuf.add(x * 4 + 1) } as u32;
                let b = unsafe { *inbuf.add(x * 4 + 2) } as u32;
                let a = unsafe { *inbuf.add(x * 4 + 3) } as u32;
                *px = (a << 24) | (r << 16) | (g << 8) | b;
            }
        }
        let bytes = unsafe {
            core::slice::from_raw_parts(out_ptr as *const u8, width as usize * 4)
        };
        let _ = file.write(bytes);
    }
    0
}

fn cstr_lossy(p: *const u8) -> Option<alloc::string::String> {
    if p.is_null() {
        return None;
    }
    let bytes = unsafe { core::ffi::CStr::from_ptr(p as *const i8) }.to_bytes();
    Some(alloc::string::String::from_utf8_lossy(bytes).into_owned())
}
