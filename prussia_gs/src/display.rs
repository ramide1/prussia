//! GS display initialisation (graph_* subset), VRAM allocator, vsync.
//! Behavioural port of ps2sdk `ee/graph/src/graph{,_mode,_vram}.c`.

use crate::regs;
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
    /// equivalent): reads the ROMVER string the way upstream
    /// `SetupRomInfo`/`GetRomName` does — `SifLoadIopHeap` of
    /// `"rom:ROMVER"` into an IOP heap block, then
    /// `sceSifGetOtherData` into EE RAM — and returns PAL when
    /// the region byte (index 4) is `'E'`, NTSC otherwise
    /// (including when the read fails, matching upstream's
    /// zero-filled cache). Hardcoding NTSC on a PAL console
    /// leaves the TV without sync (black screen) on real
    /// hardware. Note the EE fileio `rom0:` device is NOT used:
    /// EE-side file reads of ROMVER wedge on hardware after a
    /// launcher exec (IOP->EE read path), which hung display
    /// init before the GS was ever programmed.
    pub fn for_console() -> Self {
        match romver() {
            Some(bytes) if bytes[4] == b'E' => Self::PAL,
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
    /// VRAM byte address.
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

/// Bump-allocate a VRAM buffer (`graph_vram_allocate`); returns byte address.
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
    Some(ptr * 4)
}

/// Release VRAM back to `address` (FIFO-style, `graph_vram_free`).
pub fn vram_free(address: u32) {
    unsafe {
        VRAM_PTR_WORDS = address / 4;
    }
}

/// Reset the VRAM allocator (`graph_vram_clear`).
pub fn vram_clear() {
    unsafe {
        VRAM_PTR_WORDS = 0;
    }
}

fn sync_p() {
    // EE_SYNCP() in ps2sdk; LLVM asm only accepts the plain `sync` form.
    unsafe {
        core::arch::asm!("sync", options(nostack, nomem));
    }
}

/// Cached ROMVER string (14 bytes, upstream
/// `g_rom0_info_data.m_romver`): read once via the IOP heap
/// (`SetupRomInfo` equivalent), then served from RAM. The
/// bounce buffer is static BSS, never stack: the IOP DMAs the
/// data into it (`sceSifGetOtherData` destination).
static mut ROMVER_CACHE: Option<[u8; 14]> = None;
static mut ROMVER_BUF: [u8; 64] = [0; 64];

/// Read `rom0:ROMVER` exactly like upstream `SetupRomInfo`:
/// allocate 256 bytes on the IOP heap, `SifLoadIopHeap` the
/// `"rom:ROMVER"` file into it, copy it back with
/// `sceSifGetOtherData`, free the block. `None` on any failure
/// (upstream then operates on a zero-filled romver string).
fn romver() -> Option<[u8; 14]> {
    if let Some(cached) = unsafe { *core::ptr::addr_of!(ROMVER_CACHE) } {
        return Some(cached);
    }
    // Initialise the SIF RPC layer through the fileio client
    // first: direct first-use iopheap binds can lose their reply
    // on some boot paths (observed hanging on PCSX2 when reached
    // from display init), while the fileio init bind is the
    // sequence every sample already relies on. Result ignored:
    // the heap sequence below reports its own failure.
    let _ = prussia_fileio::FileIo::init();
    let iop_addr = prussia_sif::bootstrap::alloc_iop_heap(256).ok()?;
    let loaded = prussia_sif::bootstrap::load_iop_heap("rom:ROMVER", iop_addr);
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(ROMVER_BUF) };
    let read = if loaded.is_ok() {
        prussia_sif::sbv::iop_read(iop_addr as u32, buf)
    } else {
        Err(prussia_sif::sbv::SbvError::Sif(prussia_sif::SifError(-1)))
    };
    // NOTE: upstream frees the IOP heap block here
    // (`SifFreeIopHeap`), but on PCSX2's HLE IOP the free RPC
    // never replies and blocks forever; the result is cached,
    // so the one-off 256-byte leak per program is harmless.
    read.ok()?;
    let mut out = [0u8; 14];
    out.copy_from_slice(&buf[..14]);
    unsafe { *core::ptr::addr_of_mut!(ROMVER_CACHE) = Some(out) };
    Some(out)
}

/// Whether the BIOS/kernel version (ROMVER leading number,
/// upstream `strtol`) predates 2.20; 576p is downgraded to PAL
/// then, exactly as in `graph_set_mode`.
fn bios_before_220() -> bool {
    let Some(buf) = romver() else {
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
    /// predates 2.20 (checked via `rom0:ROMVER`, like upstream).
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
        };
        display.set_screen(0, 0);
        display.set_bgcolor(0, 0, 0);
        display.set_framebuffer_filtered(&framebuffer);
        display.enable_output();
        display
    }

    fn set_screen(&self, x: u32, y: u32) {
        let fb = self.framebuffer;
        let (mut dy, mut dh) = (self.mode.y(), self.mode.height());
        let dw = self.mode.width();
        // Interlaced + FIELD: double Y offset (minus 1) and mode height.
        if self.interlace && !self.frame_mode {
            dy = (dy - 1) * 2;
            dh *= 2;
        }
        dy += y as u64;
        let magh = core::cmp::max(1, dw / fb.width as u64);
        let magv = core::cmp::max(1, dh / fb.height as u64);
        let dx = self.mode.x() + x as u64;
        let d1 = regs::set_display(
            dx,
            dy,
            magh - 1,
            magv - 1,
            dw - 1,
            fb.height as u64 - 1,
        );
        regs::write_reg(regs::REG_DISPLAY1, d1);
        let dh2 = if self.filter {
            fb.height as u64 - 2
        } else {
            fb.height as u64 - 1
        };
        let d2 = regs::set_display(dx, dy, magh - 1, magv - 1, dw - 1, dh2);
        regs::write_reg(regs::REG_DISPLAY2, d2);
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

    /// Enable display output (PMODE; flicker-filter blend when filtered).
    pub fn enable_output(&self) {
        if self.filter {
            // graph_set_output(1,1, GRAPH_VALUE_ALPHA=1, GRAPH_RC1_ALPHA=0, GRAPH_BLEND_RC2=0, 0x70)
            regs::write_reg(regs::REG_PMODE, regs::set_pmode(1, 1, 1, 0, 0, 0x70));
        } else {
            regs::write_reg(regs::REG_PMODE, regs::set_pmode(0, 1, 0, 1, 0, 0x80));
        }
    }

    /// Disable display output.
    pub fn disable_output(&self) {
        regs::write_reg(regs::REG_PMODE, regs::set_pmode(0, 0, 0, 0, 0, 0));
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
        factor * (self.framebuffer.height as f32 / self.framebuffer.width as f32)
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
