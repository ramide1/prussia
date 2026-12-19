//! GS display initialisation (graph_* subset), VRAM allocator, vsync.
//! Behavioural port of ps2sdk `ee/graph/src/graph{,_mode,_vram}.c`.

use crate::regs;
use core::cell::Cell;
use prussia_kernel::handlers::{
    add_intc_handler, enable_intc, remove_intc_handler, IntcHandler, IntcHandlerRegistration,
};
use prussia_kernel::Result as KernelResult;

/// GS video mode: one row of ps2sdk's `graph_mode` table
/// (`{x, y, width, height, mode}`), where `mode` is the `SetGsCrt`
/// mode code. NTSC/PAL are the domestic defaults; the HDTV and VGA
/// rows are programmed exactly as upstream (kernel mode tables),
/// but need a display/encoder path that accepts them (component
/// or VGA-capable output) — composite AV will not lock to them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct VideoMode {
    x: u64,
    y: u64,
    width: u64,
    height: u64,
    crt_code: i16,
}

impl VideoMode {
    /// NTSC (mode code 0x02).
    pub const NTSC: Self = Self { x: 652, y: 26, width: 2560, height: 224, crt_code: 0x02 };
    /// PAL (mode code 0x03).
    pub const PAL: Self = Self { x: 680, y: 37, width: 2560, height: 256, crt_code: 0x03 };
    /// HDTV 480p (mode code 0x50).
    pub const HDTV_480P: Self = Self { x: 232, y: 35, width: 1440, height: 480, crt_code: 0x50 };
    /// HDTV 576p (mode code 0x53; needs kernel/BIOS >= 2.20, see
    /// [`Display::init_with`]).
    pub const HDTV_576P: Self = Self { x: 320, y: 64, width: 1312, height: 576, crt_code: 0x53 };
    /// HDTV 720p (mode code 0x52).
    pub const HDTV_720P: Self = Self { x: 420, y: 40, width: 1280, height: 720, crt_code: 0x52 };
    /// HDTV 1080i (mode code 0x51; always interlaced).
    pub const HDTV_1080I: Self = Self { x: 300, y: 120, width: 1920, height: 540, crt_code: 0x51 };
    /// VGA 640x480@60 (mode code 0x1a).
    pub const VGA_640_60: Self = Self { x: 280, y: 18, width: 1280, height: 480, crt_code: 0x1a };
    /// VGA 640x480@72 (mode code 0x1b).
    pub const VGA_640_72: Self = Self { x: 330, y: 18, width: 1280, height: 480, crt_code: 0x1b };
    /// VGA 640x480@75 (mode code 0x1c).
    pub const VGA_640_75: Self = Self { x: 360, y: 18, width: 1280, height: 480, crt_code: 0x1c };
    /// VGA 640x480@85 (mode code 0x1d).
    pub const VGA_640_85: Self = Self { x: 260, y: 18, width: 1280, height: 480, crt_code: 0x1d };
    /// VGA 800x600@56 (mode code 0x2a).
    pub const VGA_800_56: Self = Self { x: 450, y: 25, width: 1600, height: 600, crt_code: 0x2a };
    /// VGA 800x600@60 (mode code 0x2b).
    pub const VGA_800_60: Self = Self { x: 465, y: 25, width: 1600, height: 600, crt_code: 0x2b };
    /// VGA 800x600@72 (mode code 0x2c).
    pub const VGA_800_72: Self = Self { x: 465, y: 25, width: 1600, height: 600, crt_code: 0x2c };
    /// VGA 800x600@75 (mode code 0x2d).
    pub const VGA_800_75: Self = Self { x: 510, y: 25, width: 1600, height: 600, crt_code: 0x2d };
    /// VGA 800x600@85 (mode code 0x2e).
    pub const VGA_800_85: Self = Self { x: 500, y: 25, width: 1600, height: 600, crt_code: 0x2e };
    /// VGA 1024x768@60 (mode code 0x3b).
    pub const VGA_1024_60: Self = Self { x: 580, y: 30, width: 2048, height: 768, crt_code: 0x3b };
    /// VGA 1024x768@72 (mode code 0x3c).
    pub const VGA_1024_72: Self = Self { x: 266, y: 30, width: 1024, height: 768, crt_code: 0x3c };
    /// VGA 1024x768@75 (mode code 0x3d).
    pub const VGA_1024_75: Self = Self { x: 330, y: 30, width: 1024, height: 768, crt_code: 0x3d };
    /// VGA 1024x768@85 (mode code 0x3e).
    pub const VGA_1024_85: Self = Self { x: 290, y: 30, width: 1024, height: 768, crt_code: 0x3e };
    /// VGA 1280x1024@60 (mode code 0x4a).
    pub const VGA_1280_60: Self = Self { x: 350, y: 40, width: 1280, height: 1024, crt_code: 0x4a };
    /// VGA 1280x1024@75 (mode code 0x4b).
    pub const VGA_1280_75: Self = Self { x: 350, y: 40, width: 1280, height: 1024, crt_code: 0x4b };

    /// Custom mode row (same fields as the table entries).
    pub const fn new(x: u64, y: u64, width: u64, height: u64, crt_code: i16) -> Self {
        Self { x, y, width, height, crt_code }
    }

    /// Mode by `SetGsCrt` code (0x02 NTSC, 0x03 PAL, 0x50-0x53 HDTV,
    /// 0x1a-0x4b VGA); `None` for unknown codes.
    pub fn from_crt_code(code: i16) -> Option<Self> {
        Some(match code {
            0x02 => Self::NTSC,
            0x03 => Self::PAL,
            0x50 => Self::HDTV_480P,
            0x53 => Self::HDTV_576P,
            0x52 => Self::HDTV_720P,
            0x51 => Self::HDTV_1080I,
            0x1a => Self::VGA_640_60,
            0x1b => Self::VGA_640_72,
            0x1c => Self::VGA_640_75,
            0x1d => Self::VGA_640_85,
            0x2a => Self::VGA_800_56,
            0x2b => Self::VGA_800_60,
            0x2c => Self::VGA_800_72,
            0x2d => Self::VGA_800_75,
            0x2e => Self::VGA_800_85,
            0x3b => Self::VGA_1024_60,
            0x3c => Self::VGA_1024_72,
            0x3d => Self::VGA_1024_75,
            0x3e => Self::VGA_1024_85,
            0x4a => Self::VGA_1280_60,
            0x4b => Self::VGA_1280_75,
            _ => return None,
        })
    }

    /// X offset from the mode table.
    pub const fn x(self) -> u64 {
        self.x
    }

    /// Y offset from the mode table (non-interlaced basis).
    pub const fn y(self) -> u64 {
        self.y
    }

    /// Mode width in GS units (2559 max display width basis).
    pub const fn width(self) -> u64 {
        self.width
    }

    /// Mode height (non-interlaced basis).
    pub const fn height(self) -> u64 {
        self.height
    }

    /// `SetGsCrt` mode code (second syscall argument).
    pub const fn crt_code(self) -> i16 {
        self.crt_code
    }

    /// Console region video mode (ps2sdk `graph_get_region`
    /// equivalent): PAL when ROMVER's region byte (index 4) is
    /// `'E'`, NTSC otherwise. ROMVER comes from the boot ROM ROMDIR
    /// (see [`romver_from_boot_rom`]), so no SIF I/O happens before the display is
    /// up - EE-side `rom0:` reads wedge on hardware after a launcher
    /// exec (see HW_T26). If the boot ROM is not readable, fall back
    /// to the GS SMODE1 CMOD field (2 = NTSC, 3 = PAL) that the
    /// launcher left programmed, then to NTSC.
    pub fn for_console() -> Self {
        if let Some(bytes) = romver_from_boot_rom() {
            return if bytes[4] == b'E' { Self::PAL } else { Self::NTSC };
        }
        let smode1 = regs::read_reg(regs::REG_SMODE1);
        match (smode1 >> 13) & 0x7 {
            3 => Self::PAL,
            _ => Self::NTSC,
        }
    }
}

/// GS pixel storage modes (`GS_PSM_*` in gs_psm.h).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Psm {
    /// 32-bit RGBA.
    Ps32 = 0x00,
    /// 24-bit RGB.
    Ps24 = 0x01,
    /// 16-bit RGBA (5551).
    Ps16 = 0x02,
    /// 16-bit RGBA swizzled.
    Ps16S = 0x0a,
    /// 8-bit paletted.
    Ps8 = 0x13,
    /// 4-bit paletted.
    Ps4 = 0x14,
}

impl Psm {
    fn code(self) -> u64 {
        self as u64
    }
}

/// Maximum VRAM in 32-bit words (4 MiB).
pub const VRAM_MAX_WORDS: u32 = 1024 * 1024;
/// Page alignment for framebuffers, in words (`GRAPH_ALIGN_PAGE`).
pub const ALIGN_PAGE_WORDS: u32 = 2048;

/// A framebuffer allocation in GS VRAM.
#[derive(Clone, Copy, Debug)]
pub struct Framebuffer {
    /// VRAM word address (32-bit words, as ps2sdk's
    /// `graph_vram_allocate`): FBP is `address >> 11`.
    pub address: u32,
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Pixel storage mode.
    pub psm: Psm,
}

/// Size in VRAM words for a `width`x`height` buffer, aligned up to
/// `alignment` words (`graph_vram_size`).
pub fn vram_size_words(width: u32, height: u32, psm: Psm, alignment: u32) -> u32 {
    let mut w = width;
    if w > 16 {
        w = match psm {
            Psm::Ps8 | Psm::Ps4 => (w + 127) & !127,
            _ => (w + 63) & !63,
        };
    }
    let mut size = match psm {
        Psm::Ps4 => w * (height >> 3),
        Psm::Ps8 => w * (height >> 2),
        Psm::Ps32 | Psm::Ps24 => w * height,
        Psm::Ps16 | Psm::Ps16S => w * (height >> 1),
    };
    if alignment > 1 {
        size = (size + alignment - 1) & !(alignment - 1);
    }
    size
}

static mut VRAM_PTR_WORDS: u32 = 0;

/// Bump-allocate a VRAM buffer (`graph_vram_allocate`); returns the
/// VRAM word address (32-bit words), like upstream.
pub fn vram_allocate(width: u32, height: u32, psm: Psm, alignment_words: u32) -> Option<u32> {
    let size = vram_size_words(width, height, psm, alignment_words);
    if size == 0 {
        return None;
    }
    let ptr = unsafe {
        VRAM_PTR_WORDS += size;
        VRAM_PTR_WORDS = (VRAM_PTR_WORDS + alignment_words - 1) & !(alignment_words - 1);
        if VRAM_PTR_WORDS > VRAM_MAX_WORDS {
            VRAM_PTR_WORDS -= size;
            return None;
        }
        VRAM_PTR_WORDS - size
    };
    Some(ptr)
}

/// Release VRAM back to `address` (FIFO-style, `graph_vram_free`).
pub fn vram_free(address: u32) {
    unsafe {
        VRAM_PTR_WORDS = address;
    }
}

/// Reset the VRAM allocator (`graph_vram_clear`).
pub fn vram_clear() {
    unsafe {
        VRAM_PTR_WORDS = 0;
    }
}

/// `smode1_values[22]` from `graph_mode.c` (index 0 = AUTO, unused):
/// per-mode `GS_SET_SMODE1` rows, "old bios has GCONT enabled".
const SMODE1_VALUES: [u64; 22] = [
    0,
    regs::set_smode1(4, 32, 1, 0, 2, 0, 1, 1, 0, 0, 4, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0), // 0x02 NTSC
    regs::set_smode1(4, 32, 1, 0, 3, 0, 1, 1, 0, 0, 4, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0), // 0x03 PAL
    regs::set_smode1(4, 32, 1, 0, 0, 0, 1, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1), // 0x50 480P
    regs::set_smode1(4, 32, 1, 0, 0, 0, 1, 1, 0, 1, 2, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1), // 0x53 576P
    regs::set_smode1(2, 22, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x52 720P
    regs::set_smode1(2, 22, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0), // 0x51 1080I
    regs::set_smode1(2, 15, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x1A
    regs::set_smode1(3, 28, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x1B
    regs::set_smode1(3, 28, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x1C
    regs::set_smode1(3, 16, 0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x1D
    regs::set_smode1(3, 16, 0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x2A
    regs::set_smode1(6, 71, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x2B
    regs::set_smode1(5, 74, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x2C
    regs::set_smode1(3, 44, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x2D
    regs::set_smode1(3, 25, 0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x2E
    regs::set_smode1(3, 29, 0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x3B
    regs::set_smode1(6, 67, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x3C
    regs::set_smode1(3, 35, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x3D
    regs::set_smode1(1, 7, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x3E
    regs::set_smode1(1, 8, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x4A
    regs::set_smode1(1, 10, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1), // 0x4B
];

/// `__udelay` equivalent (EE busy loop, ~148 iterations per usec at
/// the EE clock upstream; approximate — only reachable from
/// `set_smode1`'s dead-code branch, see there).
fn udelay(usecs: u32) {
    let mut i = usecs.saturating_mul(148);
    while i > 0 {
        core::hint::black_box(i);
        i -= 1;
    }
}

fn sync_p() {
    // EE_SYNCP() in ps2sdk; LLVM asm only accepts the plain `sync` form.
    unsafe {
        core::arch::asm!("sync", options(nostack, nomem));
    }
}

/// EE mapping of the boot ROM (BIOS).
const BOOT_ROM_BASE: usize = 0xBFC0_0000;

/// Cached ROMVER string (14 bytes, upstream
/// `g_rom0_info_data.m_romver`): read once from the boot ROM, then
/// served from RAM.
static mut ROMVER_CACHE: Option<[u8; 14]> = None;

/// Read ROMVER straight from the boot ROM ROMDIR at `0xBFC0_0000`.
///
/// Upstream `SetupRomInfo` reads `rom:ROMVER` through the IOP
/// (iopheap + `sceSifGetOtherData`) because PPCIOP/arcade images can
/// patch the region string. On a retail EE the boot ROM is mapped and
/// its ROMDIR is directly readable, so region detection needs no SIF
/// I/O at all - SIF reads before the display is up can wedge after a
/// uLaunchELF launch (see HW_T26).
///
/// ROMDIR entries are 16 bytes (`name[10]`, `u16` extinfo size, `u32`
/// file size; ps2sdk `struct RomDirEntry`). File data starts right
/// after the directory and every file is 16-byte aligned, so an
/// entry's data offset is the sum of the aligned sizes of the
/// previous entries. Returns `None` if the directory is not readable
/// or the string does not look like a version.
pub fn romver_from_boot_rom() -> Option<[u8; 14]> {
    if let Some(cached) = unsafe { *core::ptr::addr_of!(ROMVER_CACHE) } {
        return Some(cached);
    }
    let base = BOOT_ROM_BASE as *const u8;
    // Locate the ROMDIR: ps2sdk romdrv scans 16-byte slots for the
    // RESET entry whose aligned file size equals its own offset (the
    // boot code sits at offset 0, the directory right after it).
    let mut dir = None;
    let mut pos = 0usize;
    while pos < 0x40000 {
        let p = unsafe { base.add(pos) };
        let mut name = [0u8; 10];
        let mut i = 0;
        while i < 10 {
            name[i] = unsafe { core::ptr::read_volatile(p.add(i)) };
            i += 1;
        }
        if name == *b"RESET\0\0\0\0\0" {
            let mut size = [0u8; 4];
            let mut i = 0;
            while i < 4 {
                size[i] = unsafe { core::ptr::read_volatile(p.add(12 + i)) };
                i += 1;
            }
            if (u32::from_le_bytes(size) as usize + 15) & !15 == pos {
                dir = Some(pos);
                break;
            }
        }
        pos += 16;
    }
    let dir = dir?;
    let mut offset = 0usize;
    let mut data_off = None;
    let mut entry = 0usize;
    while entry < 256 {
        let p = unsafe { base.add(dir + entry * 16) };
        let mut name = [0u8; 10];
        let mut i = 0;
        while i < 10 {
            name[i] = unsafe { core::ptr::read_volatile(p.add(i)) };
            i += 1;
        }
        if name[0] == 0 {
            break;
        }
        let mut size = [0u8; 4];
        let mut i = 0;
        while i < 4 {
            size[i] = unsafe { core::ptr::read_volatile(p.add(12 + i)) };
            i += 1;
        }
        if &name[..6] == b"ROMVER" {
            data_off = Some(offset);
            break;
        }
        offset += (u32::from_le_bytes(size) as usize + 15) & !15;
        entry += 1;
    }
    let data_off = data_off?;
    let mut out = [0u8; 14];
    let mut i = 0;
    while i < 14 {
        out[i] = unsafe { core::ptr::read_volatile(base.add(data_off + i)) };
        i += 1;
    }
    // Sanity: printable ASCII with the region letter in its usual
    // position; anything else means the boot ROM is not mapped here.
    if !out.iter().all(|b| (0x20..0x7f).contains(b)) || !out[4].is_ascii_alphabetic() {
        return None;
    }
    unsafe { *core::ptr::addr_of_mut!(ROMVER_CACHE) = Some(out) };
    Some(out)
}

/// Whether the BIOS/kernel version (ROMVER leading number,
/// upstream `strtol`) predates 2.20; 576p is downgraded to PAL
/// then, exactly as in `graph_set_mode`.
fn bios_before_220() -> bool {
    let Some(buf) = romver_from_boot_rom() else {
        return false;
    };
    let mut ver: u32 = 0;
    let mut any = false;
    for &b in &buf {
        if b.is_ascii_digit() {
            ver = ver * 10 + (b - b'0') as u32;
            any = true;
        } else {
            break;
        }
    }
    any && ver < 220
}

/// GS display state (single output configuration, flicker filter on,
/// like `graph_initialize`).
pub struct Display {
    framebuffer: Framebuffer,
    filter: bool,
    mode: VideoMode,
    interlace: bool,
    frame_mode: bool,
    /// Last PMODE value written by `set_output` (upstream
    /// `graph_pmode`); interior cell because the output setters
    /// take `&self` like upstream's global writers.
    pmode: Cell<u64>,
    /// Screen offset/size from the last `set_screen` call
    /// (upstream `graph_x/y/width/height`).
    disp_x: Cell<i32>,
    disp_y: Cell<i32>,
    disp_w: Cell<u32>,
    disp_h: Cell<u32>,
}

impl Display {
    /// Initialise the GS like `graph_initialize`: reset, SetGsCrt
    /// interlaced FIELD, screen geometry, black bgcolor, framebuffer
    /// (filtered), output enabled.
    pub fn init(framebuffer: Framebuffer, mode: VideoMode) -> Self {
        Self::init_with(framebuffer, mode, true, false)
    }

    /// Full `graph_set_mode` equivalent: like [`Display::init`] but
    /// with explicit interlace/frame selection (upstream ffmd:
    /// 0 = FIELD, 1 = FRAME). Upstream rules mirrored: 1080i is
    /// forced interlaced; the flicker filter is disabled for
    /// non-interlaced modes; 576p downgrades to PAL when the BIOS
    /// predates 2.20 (version read directly from the boot ROM,
    /// [`romver_from_boot_rom`], no SIF I/O before the display is
    /// up).
    /// Passing FRAME (1) while geometry assumes FIELD doubling (or
    /// vice versa) loses TV sync on real hardware (black screen;
    /// PCSX2 tolerates both).
    pub fn init_with(framebuffer: Framebuffer, mode: VideoMode, interlace: bool, frame_mode: bool) -> Self {
        let mut mode = mode;
        let mut interlace = interlace;
        if mode.crt_code() == 0x53 && bios_before_220() {
            mode = VideoMode::PAL;
        }
        if mode.crt_code() == 0x51 {
            interlace = true;
        }
        // Reset GS.
        regs::write_reg(regs::REG_CSR, 1 << 9);
        regs::write_reg(regs::REG_CSR, regs::set_csr_zero());
        prussia_kernel::gs_put_imr(0x7700);
        sync_p();
        unsafe { core::arch::asm!("nop", options(nostack, nomem)) };
        prussia_kernel::set_gs_crt(interlace as i16, mode.crt_code(), frame_mode as i16);
        let display = Self {
            framebuffer,
            filter: interlace,
            mode,
            interlace,
            frame_mode,
            pmode: Cell::new(0),
            disp_x: Cell::new(0),
            disp_y: Cell::new(0),
            disp_w: Cell::new(framebuffer.width),
            disp_h: Cell::new(framebuffer.height),
        };
        display.set_screen(0, 0, framebuffer.width, framebuffer.height);
        display.set_bgcolor(0, 0, 0);
        display.set_framebuffer_filtered(&framebuffer);
        display.enable_output();
        display
    }

    /// `graph_mode` table index of the current mode (0 = AUTO /
    /// unknown CRT code), as upstream's `graph_crtmode`.
    pub fn mode_index(&self) -> u32 {
        match self.mode.crt_code() {
            0x02 => 1,
            0x03 => 2,
            0x50 => 3,
            0x53 => 4,
            0x52 => 5,
            0x51 => 6,
            0x1a => 7,
            0x1b => 8,
            0x1c => 9,
            0x1d => 10,
            0x2a => 11,
            0x2b => 12,
            0x2c => 13,
            0x2d => 14,
            0x2e => 15,
            0x3b => 16,
            0x3c => 17,
            0x3d => 18,
            0x3e => 19,
            0x4a => 20,
            0x4b => 21,
            _ => 0,
        }
    }

    /// Whether the current mode is interlaced (`graph_interlace`).
    pub fn is_interlaced(&self) -> bool {
        self.interlace
    }

    /// Whether the current field mode is FRAME (`graph_ffmd`).
    pub fn is_frame_mode(&self) -> bool {
        self.frame_mode
    }

    /// Whether the flicker filter is enabled (`graph_filter`).
    pub fn flicker_filter_enabled(&self) -> bool {
        self.filter
    }

    /// Screen X offset from the last [`Display::set_screen`].
    pub fn screen_x(&self) -> i32 {
        self.disp_x.get()
    }

    /// Screen Y offset from the last [`Display::set_screen`].
    pub fn screen_y(&self) -> i32 {
        self.disp_y.get()
    }

    /// Apply a new CRT mode (`graph_set_mode`): 576P downgrades to
    /// PAL on pre-2.20 BIOS, 1080I is forced interlaced, and a
    /// non-interlaced mode disables the flicker filter — exactly
    /// upstream. Unlike [`Display::init_with`] this does not reset
    /// the GS; it reprograms `SetGsCrt`, the screen registers
    /// (at the stored offset/size) and the output PMODE.
    pub fn set_mode(&mut self, interlace: bool, mode: VideoMode, frame_mode: bool, flicker_filter: bool) {
        let mut mode = mode;
        let mut interlace = interlace;
        let mut flicker_filter = flicker_filter;
        if mode.crt_code() == 0x53 && bios_before_220() {
            mode = VideoMode::PAL;
        }
        if mode.crt_code() == 0x51 {
            interlace = true;
        }
        if !interlace {
            flicker_filter = false;
        }
        self.mode = mode;
        self.interlace = interlace;
        self.frame_mode = frame_mode;
        self.filter = flicker_filter;
        prussia_kernel::set_gs_crt(interlace as i16, mode.crt_code(), frame_mode as i16);
        let (x, y, w, h) = (self.disp_x.get(), self.disp_y.get(), self.disp_w.get(), self.disp_h.get());
        self.set_screen(x, y, w, h);
        self.enable_output();
    }

    /// Screen geometry (`graph_set_screen`): stores the offset and
    /// size (used by [`Display::aspect_ratio`]), then programs
    /// DISPLAY1/2 from the mode table with magnification
    /// `mode.width/width` x `mode.height/height` (minimum 1).
    /// Returns -1 without programming anything when the current
    /// mode index is AUTO (0), like upstream.
    pub fn set_screen(&self, x: i32, y: i32, width: u32, height: u32) -> i32 {
        self.disp_x.set(x);
        self.disp_y.set(y);
        self.disp_w.set(width);
        self.disp_h.set(height);
        if self.mode_index() == 0 {
            return -1;
        }
        let (mut dy, mut dh) = (self.mode.y() as i64, self.mode.height() as i64);
        let dw = self.mode.width() as i64;
        // Interlaced + FIELD: double Y offset (minus 1) and mode height.
        if self.interlace && !self.frame_mode {
            dy = (dy - 1) * 2;
            dh *= 2;
        }
        dy += y as i64;
        let magh = core::cmp::max(1i64, if width == 0 { 1 } else { dw / width as i64 });
        let magv = core::cmp::max(1i64, if height == 0 { 1 } else { dh / height as i64 });
        let dx = self.mode.x() as i64 + x as i64;
        let d1 = regs::set_display(
            dx as u64,
            dy as u64,
            (magh - 1) as u64,
            (magv - 1) as u64,
            (dw - 1) as u64,
            height as u64 - 1,
        );
        regs::write_reg(regs::REG_DISPLAY1, d1);
        let dh2 = if self.filter {
            height as u64 - 2
        } else {
            height as u64 - 1
        };
        let d2 = regs::set_display(dx as u64, dy as u64, (magh - 1) as u64, (magv - 1) as u64, (dw - 1) as u64, dh2);
        regs::write_reg(regs::REG_DISPLAY2, d2);
        0
    }

    /// `graph_set_smode1(cmod, gcont)` — **use at own risk**:
    /// upstream declares it "Doesn't work..." with the prototype
    /// commented out in `graph.h`; the definition in
    /// `graph_mode.c` is transliterated here faithfully, including
    /// its index-vs-code comparisons (`graph_crtmode` is the
    /// 0..21 table index, so the `> 0x50` and `>= 0x1A` branches
    /// are unreachable — preserved verbatim). `cmod`: 2 = NTSC,
    /// 3 = PAL subcarrier; `gcont`: 0 = RGB, 1 = RGB->YCrCb.
    /// Programs PMODE (read circuits off) and SMODE1 with PRST
    /// sequencing, then restores PMODE.
    pub fn set_smode1(&self, cmod: i32, gcont: i32) {
        let crt = self.mode_index() as i32;
        let mut smode1_val = SMODE1_VALUES[self.mode_index() as usize];
        if smode1_val == 0 {
            return;
        }
        let pmode_val = self.pmode.get();
        if crt < 0x04 || crt > 0x50 {
            smode1_val |= ((gcont & 1) as u64) << 25;
        }
        if crt < 0x04 && cmod > 0x01 && cmod < 0x04 {
            smode1_val |= ((cmod & 3) as u64) << 13;
        }
        // Turn off read circuits.
        regs::write_reg(regs::REG_PMODE, pmode_val & !3);
        // PRST on (TV modes) / enabled for other modes.
        regs::write_reg(regs::REG_SMODE1, smode1_val | (1 << 16));
        sync_p();
        // Unreachable with table indices 0..21 (upstream bug,
        // preserved): VESA/1080I/720P PRST-off + 2.5ms delay.
        if crt >= 0x1A && crt != 0x50 && crt != 0x53 {
            regs::write_reg(regs::REG_SMODE1, smode1_val & !(1 << 16));
            udelay(2500);
        }
        // PRST + SINT off, read circuits back on.
        regs::write_reg(regs::REG_SMODE1, smode1_val & !(1 << 16) & !(1 << 17));
        regs::write_reg(regs::REG_PMODE, pmode_val);
        sync_p();
    }

    /// Current framebuffer.
    pub fn framebuffer(&self) -> &Framebuffer {
        &self.framebuffer
    }

    /// Set both display framebuffer registers (filtered: +1 line offset).
    pub fn set_framebuffer_filtered(&self, fb: &Framebuffer) {
        let fbp = (fb.address >> 11) as u64;
        let fbw = (fb.width >> 6) as u64;
        regs::write_reg(
            regs::REG_DISPFB1,
            regs::set_dispfb(fbp, fbw, fb.psm.code(), 0, 0),
        );
        regs::write_reg(
            regs::REG_DISPFB2,
            regs::set_dispfb(fbp, fbw, fb.psm.code(), 0, 1),
        );
    }

    /// Point DISPFB1/2 at `fb` after a vsync (double-buffer flip).
    pub fn flip_to(&mut self, fb: Framebuffer) {
        self.framebuffer = fb;
        self.set_framebuffer_filtered(&fb);
    }

    /// Set background colour (visible where nothing is drawn).
    pub fn set_bgcolor(&self, r: u8, g: u8, b: u8) {
        regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(r as u64, g as u64, b as u64));
    }

    /// Output control (`graph_set_output`): stores the PMODE value
    /// (later restored by [`Display::set_smode1`]) and writes it.
    pub fn set_output(&self, rc1: u64, rc2: u64, alpha_select: u64, alpha_output: u64, blend_method: u64, alpha: u64) {
        let v = regs::set_pmode(rc1, rc2, alpha_select, alpha_output, blend_method, alpha);
        self.pmode.set(v);
        regs::write_reg(regs::REG_PMODE, v);
    }

    /// Enable display output (`graph_enable_output`; flicker-filter
    /// blend when filtered).
    pub fn enable_output(&self) {
        if self.filter {
            // graph_set_output(1,1, GRAPH_VALUE_ALPHA=1, GRAPH_RC1_ALPHA=0, GRAPH_BLEND_RC2=0, 0x70)
            self.set_output(1, 1, 1, 0, 0, 0x70);
        } else {
            self.set_output(0, 1, 0, 1, 0, 0x80);
        }
    }

    /// Disable display output (`graph_disable_output`).
    pub fn disable_output(&self) {
        self.set_output(0, 0, 0, 0, 0, 0);
    }

    /// Display aspect ratio (`graph_aspect_ratio`): 1.78 for a 16:9
    /// OSD screen type, 1.33 otherwise, scaled by height/width of
    /// this framebuffer.
    pub fn aspect_ratio(&self) -> f32 {
        let factor = if prussia_kernel::osd_config::tv_screen_type() == 2 {
            1.78
        } else {
            1.33
        };
        factor * (self.disp_h.get() as f32 / self.disp_w.get() as f32)
    }

    /// Arm the vsync wait (`graph_start_vsync`): writes the
    /// current VSINT bit back to CSR (clearing a pending flag),
    /// transliterated from upstream's
    /// `*GS_REG_CSR |= *GS_REG_CSR & 8` read-modify-write. The
    /// write carries only bit 3 (8 or 0), so no other CSR flag
    /// (e.g. FINISH) can be clobbered.
    pub fn start_vsync(&self) {
        let v = regs::read_reg(regs::REG_CSR) & 8;
        regs::write_reg(regs::REG_CSR, v);
    }

    /// Wait for the next vertical sync (CSR VSINT poll, as graph_wait_vsync).
    pub fn wait_vsync(&self) {
        // Write only the VSINT clear bit (1-to-clear): a full CSR
        // read-back write — as in same-purpose ps2sdk helpers —
        // would also clear a FINISH flag that landed meanwhile.
        regs::write_reg(regs::REG_CSR, 8);
        while regs::read_reg(regs::REG_CSR) & 8 == 0 {}
    }

    /// Wait for the next horizontal sync (CSR HSINT poll).
    pub fn wait_hsync(&self) {
        regs::write_reg(regs::REG_CSR, 4);
        while regs::read_reg(regs::REG_CSR) & 4 == 0 {}
    }

    /// Clear the CSR FINISH flag (bit 1; write-1-to-clear). Call
    /// before sending a packet ending in the FINISH register
    /// (`Packet::finish`), then [`Display::wait_finish_flag`]
    /// after the send — the `draw_wait_finish` sequence. Clearing
    /// first avoids losing a FINISH that lands between the
    /// sender's DMA completion and the poll.
    ///
    /// [`Display::wait_finish_flag`]: Display::wait_finish_flag
    pub fn clear_finish_flag(&self) {
        // Single-bit write (see wait_vsync): never clear other flags.
        regs::write_reg(regs::REG_CSR, 2);
    }

    /// Wait until the CSR FINISH flag is set (a FINISH register
    /// write has been processed and all preceding GS transfers
    /// completed).
    pub fn wait_finish_flag(&self) {
        while regs::read_reg(regs::REG_CSR) & 2 == 0 {}
    }

    /// Clear-then-wait on the CSR FINISH flag. Prefer the
    /// clear/wait pair around the send if the GS might finish
    /// the packet before this call (see
    /// [`Display::clear_finish_flag`]).
    ///
    /// [`Display::clear_finish_flag`]: Display::clear_finish_flag
    pub fn wait_finish(&self) {
        self.clear_finish_flag();
        self.wait_finish_flag();
    }

    /// Whether the vsync flag is currently set (CSR bit 3).
    pub fn check_vsync(&self) -> bool {
        regs::read_reg(regs::REG_CSR) & 8 != 0
    }

    /// Register a VBlank-start INTC handler (`graph_add_vsync_handler`).
    pub fn add_vsync_handler(
        handler: IntcHandler,
        user: *mut core::ffi::c_void,
    ) -> KernelResult<IntcHandlerRegistration> {
        const INTC_VBLANK_S: i32 = 2;
        let reg = add_intc_handler(INTC_VBLANK_S, handler, -1, user)?;
        enable_intc(INTC_VBLANK_S)?;
        Ok(reg)
    }

    /// Remove a vsync handler (`graph_remove_vsync_handler`).
    pub fn remove_vsync_handler(reg: IntcHandlerRegistration) {
        const INTC_VBLANK_S: i32 = 2;
        let _ = prussia_kernel::handlers::disable_intc(INTC_VBLANK_S);
        let _ = remove_intc_handler(reg);
    }

    /// Shut the GS output down and reset it (`graph_shutdown`).
    pub fn shutdown(&self) {
        self.disable_output();
        regs::write_reg(regs::REG_CSR, 1 << 9);
        regs::write_reg(regs::REG_CSR, regs::set_csr_zero());
    }
}
