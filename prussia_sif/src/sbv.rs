//! SBV patches (ps2sdk `ee/sbv`): runtime patches to the IOP
//! kernel modules and EE kernel that make stock BIOS/LOADFILE
//! behaviour usable for homebrew.
//!
//! Ports (behavioural, Academic Free License 2.0):
//! - `smod` module-list walk and `slib` export-library search,
//!   used to locate IOP modules and their export tables.
//! - `patch_disable_prefix_check`: replaces MODLOAD's device
//!   prefix check (export 15) with `return 0` via SIF DMA.
//! - `patch_enable_lmb`: installs the LoadModuleBuffer RPC stub
//!   (vendored MIPS code blob, as in ps2sdk) when the stock
//!   LOADFILE dispatcher pattern matches.
//! - `patch_fileio`: installs the FILEIO remove/getstat/dread
//!   fix stub (vendored blob) for `FILEIO_service` version 0x101.
//! - `patch_user_mem_clear`: rewrites the EE kernel's
//!   `InitializeUserMemory` clear-address constant.
//! - `patch_romdrv_set_rom1_info`: points ROMDRV's rom1: mount at
//!   a caller-supplied IOPRP image in IOP RAM (for `iop_reboot`).
//!
//! IOP memory access goes through `sceSifGetOtherData`
//! ([`iop_read`]) and SIF DMA writes ([`iop_write_word`]), over a
//! single static bounce buffer exactly like ps2sdk's `smem_buf`:
//! these helpers are therefore not reentrant across threads.

use crate::rpc::RpcHeader;
use crate::server::{get_other_data, ReceiveData};
use crate::SifError;
use core::ptr;
use prussia_kernel::sifdma;

/// Errors returned by SBV patch operations.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SbvError {
    /// Named IOP module or export library not present.
    NotFound,
    /// A signature the patch searches for was not found.
    PatternMismatch,
    /// Module/library version is not the one the patch targets.
    UnsupportedVersion,
    /// Export library layout is malformed or exceeds local caps.
    InvalidLibrary,
    /// ROMDRV rom1: mount info did not pass sanity checks.
    InvalidRomdrvInfo,
    /// Out of IOP heap memory for a patch payload.
    OutOfMemory,
    /// Underlying SIF error.
    Sif(SifError),
    /// Underlying EE kernel error.
    Kernel(prussia_kernel::KernelError),
}

impl From<SifError> for SbvError {
    fn from(e: SifError) -> Self {
        SbvError::Sif(e)
    }
}

impl From<prussia_kernel::KernelError> for SbvError {
    fn from(e: prussia_kernel::KernelError) -> Self {
        SbvError::Kernel(e)
    }
}

/// Result of an SBV patch operation.
pub type SbvResult<T> = core::result::Result<T, SbvError>;

/// `smod_mod_info_t` (IOP module list entry, 48 bytes).
#[derive(Clone, Copy, Debug)]
pub struct ModInfo {
    /// Next module info address in IOP RAM (0 = end of list).
    pub next: u32,
    /// Pointer to the module name string in IOP RAM.
    pub name_ptr: u32,
    /// Module version.
    pub version: u16,
    /// Newer MODLOAD flags word.
    pub newflags: u16,
    /// Module id (0 for the list terminator in ps2sdk's walk).
    pub id: u16,
    /// `_start` entry point in IOP RAM.
    pub entry: u32,
    /// Module `$gp` value.
    pub gp: u32,
    /// Text segment start in IOP RAM.
    pub text_start: u32,
    /// Text segment size in bytes.
    pub text_size: u32,
    /// Data segment size in bytes.
    pub data_size: u32,
    /// BSS segment size in bytes.
    pub bss_size: u32,
    /// Module name bytes (only filled by [`get_mod_by_name`]).
    pub name: [u8; 64],
}

/// `slib_exp_lib_t` export library, capped at 64 exports.
#[derive(Clone, Copy, Debug)]
pub struct ExpLib {
    /// Library name (8 bytes, not necessarily NUL-terminated).
    pub name: [u8; 8],
    /// Library version.
    pub version: u16,
    /// Library flags.
    pub flags: u16,
    /// Export entry points in IOP RAM.
    pub exports: [u32; 64],
    /// Number of valid entries in `exports`.
    pub count: usize,
}

/// Outcome of [`init`]: per-patch results (patches are
/// independent; a failure does not stop the others).
#[derive(Clone, Copy, Debug)]
pub struct SbvReport {
    /// `patch_disable_prefix_check` result.
    pub disable_prefix_check: SbvResult<()>,
    /// `patch_enable_lmb` result.
    pub enable_lmb: SbvResult<()>,
    /// `patch_fileio` result.
    pub fileio: SbvResult<()>,
}

#[repr(C, align(64))]
struct SmemBuf([u8; 0x300]);
static mut SMEM_BUF: SmemBuf = SmemBuf([0; 0x300]);

fn smem_ptr() -> *mut u8 {
    unsafe { ptr::addr_of_mut!(SMEM_BUF.0) as *mut u8 }
}

fn smem_word(idx: usize) -> u32 {
    unsafe { ptr::read_unaligned(smem_ptr().add(idx * 4) as *const u32) }
}

fn smem_bytes(from: usize, len: usize) -> [u8; 64] {
    let mut out = [0u8; 64];
    let n = core::cmp::min(len, 64);
    unsafe {
        core::ptr::copy_nonoverlapping(smem_ptr().add(from), out.as_mut_ptr(), n);
    }
    out
}

/// Read IOP RAM into `buf` (`sceSifGetOtherData`, sync mode).
///
/// `buf` receives data by IOP DMA: keep it in static, cache-line
/// friendly memory (not the stack) on hardware.
pub fn iop_read(addr: u32, buf: &mut [u8]) -> SbvResult<()> {
    let mut rd = ReceiveData {
        hdr: RpcHeader {
            pkt_addr: ptr::null_mut(),
            rpc_id: 0,
            sema_id: -1,
            mode: 0,
        },
        src: ptr::null_mut(),
        dest: ptr::null_mut(),
        size: 0,
    };
    get_other_data(
        &mut rd,
        addr as *const u8,
        buf.as_mut_ptr(),
        buf.len(),
    )?;
    // The IOP wrote EE RAM bypassing the D-cache; drop it so the
    // CPU reads see the transferred bytes on hardware.
    prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
    Ok(())
}

fn dma_to_iop(src: *const u8, dest: u32, size: usize) -> SbvResult<()> {
    prussia_kernel::sync_dcache(src, unsafe { src.add(size) });
    let dmat = sifdma::SifDmaTransfer {
        src: src as usize,
        dest: dest as usize,
        size: size as i32,
        attr: 0,
    };
    let qid = sifdma::set_dma(&[dmat])?;
    if qid == 0 {
        return Err(SbvError::Sif(crate::SifError(-1)));
    }
    while sifdma::dma_stat(qid) >= 0 {}
    Ok(())
}

/// Read `size` bytes of IOP RAM into the shared bounce buffer
/// (ps2sdk `SyncDCache` + `sceSifGetOtherData` pattern).
fn read_bounce(addr: u32, size: usize) -> SbvResult<()> {
    prussia_kernel::sync_dcache(smem_ptr(), unsafe { smem_ptr().add(size) });
    let slice = unsafe { core::slice::from_raw_parts_mut(smem_ptr(), size) };
    iop_read(addr, slice)
}

/// Write one word in IOP RAM (`smem_write_word`): read-modify-write
/// its 64-byte block around the word and DMA it back.
pub fn iop_write_word(addr: u32, value: u32) -> SbvResult<()> {
    let aligned = addr & !0x3f;
    read_bounce(aligned, 64)?;
    let off = (addr & 0x3f) as usize;
    unsafe {
        ptr::write_volatile(crate::uncached(smem_ptr().add(off)) as *mut u32, value);
    }
    dma_to_iop(smem_ptr(), aligned, 64)
}

fn parse_mod_info() -> ModInfo {
    ModInfo {
        next: smem_word(0),
        name_ptr: smem_word(1),
        version: (smem_word(2) & 0xffff) as u16,
        newflags: (smem_word(2) >> 16) as u16,
        id: (smem_word(3) & 0xffff) as u16,
        entry: smem_word(4),
        gp: smem_word(5),
        text_start: smem_word(6),
        text_size: smem_word(7),
        data_size: smem_word(8),
        bss_size: smem_word(9),
        name: [0; 64],
    }
}

/// Next entry in the IOP module list (`smod_get_next_mod`): with
/// `cur = None`, the list head (IOP address 0x800).
pub fn get_next_mod(cur: Option<&ModInfo>) -> SbvResult<Option<ModInfo>> {
    let addr = match cur {
        None => 0x800,
        Some(c) => {
            if c.next == 0 {
                return Ok(None);
            }
            c.next
        }
    };
    read_bounce(addr, 48)?;
    Ok(Some(parse_mod_info()))
}

/// Find an IOP module by (prefix) name (`smod_get_mod_by_name`).
/// The returned info also carries the module's name bytes.
pub fn get_mod_by_name(name: &str) -> SbvResult<ModInfo> {
    let mut info = get_next_mod(None)?.ok_or(SbvError::NotFound)?;
    loop {
        read_bounce(info.name_ptr, 64)?;
        let found = smem_bytes(0, 64);
        if found[..name.len()] == *name.as_bytes() {
            info.name = found;
            return Ok(info);
        }
        match get_next_mod(Some(&info))? {
            Some(next) => info = next,
            None => return Err(SbvError::NotFound),
        }
    }
}

/// Locate LOADCORE's export-library list (`slib_exp_lib_list`):
/// walk its module info, find the `loadcore` export library just
/// past its text, then decode the internal-data getter stub.
/// Returns `(tail, head)` library addresses in IOP RAM.
fn exp_lib_list() -> SbvResult<(u32, u32)> {
    read_bounce(0x800, 48)?;
    let next_mod = smem_word(0);
    if next_mod == 0 {
        return Err(SbvError::InvalidLibrary);
    }
    read_bounce(next_mod, 48)?;
    let core = parse_mod_info();
    let core_end = core
        .text_start
        .checked_add(core.text_size)
        .ok_or(SbvError::InvalidLibrary)?;
    let base = core_end
        .checked_sub(512)
        .ok_or(SbvError::InvalidLibrary)?;
    read_bounce(base, 512)?;
    let mut found_at = None;
    let mut i = 0usize;
    while i < 512 {
        if i + 20 <= 512 && smem_word(i / 4) == 0x830 && smem_bytes(i + 12, 8)[..8] == *b"loadcore"
        {
            found_at = Some(i);
            break;
        }
        i += 4;
    }
    let i = found_at.ok_or(SbvError::InvalidLibrary)?;
    // exports[3] of the loadcore library (20-byte header + 3*4).
    let getter = unsafe { ptr::read_unaligned(smem_ptr().add(i + 32) as *const u32) };
    read_bounce(getter, 8)?;
    let (w0, w1) = (smem_word(0), smem_word(1));
    if (w0 & 0xffff_0000) != 0x3c02_0000 || (w1 & 0xffff_0000) != 0x2442_0000 {
        return Err(SbvError::InvalidLibrary);
    }
    let addr = ((w0 & 0xffff) << 16)
        .wrapping_add((w1 & 0xffff) as u16 as i16 as u32);
    read_bounce(addr, 8)?;
    Ok((smem_word(0), smem_word(1)))
}

/// Find an IOP export library by (prefix) name
/// (`slib_get_exp_lib`); exports are capped at 64 entries.
pub fn get_exp_lib(name: &str) -> SbvResult<ExpLib> {
    let (mut cur, _) = exp_lib_list()?;
    let mut guard = 0u32;
    while cur != 0 {
        guard += 1;
        if guard > 512 {
            return Err(SbvError::InvalidLibrary);
        }
        read_bounce(cur, 0x300)?;
        let prev = smem_word(0);
        let lib_name = smem_bytes(12, 8);
        if lib_name[..name.len()] == *name.as_bytes() {
            // Count exports (20-byte header), capped.
            let mut count = 0usize;
            loop {
                let off = 20 + count * 4;
                if off + 4 > 0x300 {
                    return Err(SbvError::InvalidLibrary);
                }
                if unsafe { ptr::read_unaligned(smem_ptr().add(off) as *const u32) } == 0 {
                    break;
                }
                count += 1;
                if count > 64 {
                    return Err(SbvError::InvalidLibrary);
                }
            }
            let mut exports = [0u32; 64];
            for (slot, out) in exports.iter_mut().enumerate().take(count) {
                *out = unsafe {
                    ptr::read_unaligned(smem_ptr().add(20 + slot * 4) as *const u32)
                };
            }
            let mut name_arr = [0u8; 8];
            name_arr.copy_from_slice(&lib_name[..8]);
            return Ok(ExpLib {
                name: name_arr,
                version: (smem_word(2) & 0xffff) as u16,
                flags: (smem_word(2) >> 16) as u16,
                exports,
                count,
            });
        }
        cur = prev;
    }
    Err(SbvError::NotFound)
}

/// `sbv_patch_disable_prefix_check`: make MODLOAD's device prefix
/// check (export 15) return 0, so unsigned modules load from any
/// device (hardware retail BIOS signature/list check bypass).
pub fn patch_disable_prefix_check() -> SbvResult<()> {
    #[repr(C, align(16))]
    struct PatchBuf([u32; 4]);
    static mut PATCH: PatchBuf = PatchBuf([0x03e0_0008, 0x0000_1021, 0, 0]);
    let lib = get_exp_lib("modload")?;
    if lib.count <= 15 {
        return Err(SbvError::InvalidLibrary);
    }
    let src = unsafe { crate::uncached(ptr::addr_of_mut!(PATCH.0) as *mut u8) };
    dma_to_iop(src, lib.exports[15], 16)
}

const fn jal(addr: u32) -> u32 {
    0x0c00_0000 | (0x03ff_ffff & (addr >> 2))
}
const fn jmp(addr: u32) -> u32 {
    0x0800_0000 | (0x03ff_ffff & (addr >> 2))
}
const fn hi16(addr: u32) -> u32 {
    0x3c11_0000 | (((addr) >> 16) & 0xffff)
}
const fn lo16(addr: u32) -> u32 {
    0x3631_0000 | ((addr) & 0xffff)
}

/// Environment note (verified on PCSX2): the pattern matches
/// and the stub installs, but invoking RPC 6 through it hangs
/// PCSX2's HLE loadfile/modload (its exports differ from the
/// retail layout the stub was written for). PCSX2's LOADFILE
/// supports LoadModuleBuffer natively, so the patch is
/// unnecessary there; on retail BIOS with an old LOADFILE it is
/// the upstream-proven path.
///
/// `sbv_patch_enable_lmb`: enable the LoadModuleBuffer RPC
/// (call 6) in the stock LOADFILE dispatcher by installing a
/// stub (vendored from ps2sdk, AFL 2.0) on the IOP and patching
/// LOADFILE's jump table + range check. No-ops with
/// [`SbvError::PatternMismatch`] when the dispatcher does not
/// match the expected signature (newer LOADFILE builds already
/// support the call).
pub fn patch_enable_lmb() -> SbvResult<()> {
    static LMB_PATCH: [u32; 32] = [
        0x27bd_ffd8, 0xafb0_0018, 0xafbf_0020, 0x0080_8021, 0x8c84_0000, 0x0c00_0000, 0xafb1_001c,
        0x3c11_0000, 0x0440_0008, 0x3631_0000, 0x0040_2021, 0x2625_0008, 0x8e06_0004, 0x2607_0104,
        0x2628_0004, 0x0c00_0000, 0xafa8_0010, 0xae22_0000, 0x0220_1021, 0x8fbf_0020, 0x8fb1_001c,
        0x8fb0_0018, 0x03e0_0008, 0x27bd_0028, 0x0000_0000, 0x0000_0000, 0x7962_424c, 0x0000_4545,
        0x0000_0000, 0x0000_0000, 0x0000_0000, 0x0000_0000,
    ];
    #[repr(C, align(16))]
    struct PatchBuf([u32; 32]);
    static mut PATCH: PatchBuf = PatchBuf([0; 32]);

    let lib = get_exp_lib("modload")?;
    if lib.count < 16 {
        return Err(SbvError::InvalidLibrary);
    }
    let start_module = lib.exports[8];
    let load_module_buffer = lib.exports[10];
    let loadfile = get_mod_by_name("LoadModuleByEE")?;
    if loadfile.text_size < 0x4c4 + 128 {
        return Err(SbvError::InvalidLibrary);
    }
    let dispatch = loadfile.text_start + 0x4c4;
    read_bounce(dispatch, 128)?;
    let w = |i: usize| smem_word(i);
    if !(w(0) == 0x27bd_ffe8
        && w(1) == 0x2c82_0006
        && w(2) == 0x1440_0003
        && w(3) == 0xafbf_0010
        && w(5) == 0x0000_1021
        && w(6) == 0x0004_1080)
    {
        return Err(SbvError::PatternMismatch);
    }
    let table_end = (((w(7) & 0xffff) << 16) as u32)
        .wrapping_add((w(9) as u16 as i16) as u32)
        .wrapping_add(0x18);

    let patch_addr = crate::bootstrap::alloc_iop_heap(128)
        .map_err(SbvError::Sif)? as u32;
    if patch_addr == 0 {
        return Err(SbvError::OutOfMemory);
    }
    let result = patch_addr + 96;
    let patch = unsafe { &mut *ptr::addr_of_mut!(PATCH.0) };
    patch.copy_from_slice(&LMB_PATCH);
    patch[5] = jal(load_module_buffer);
    patch[7] = hi16(result);
    patch[9] = lo16(result);
    patch[15] = jal(start_module);
    let src = unsafe { crate::uncached(ptr::addr_of_mut!(PATCH.0) as *mut u8) };
    dma_to_iop(src, patch_addr, 128)?;

    iop_write_word(table_end, patch_addr)?;
    // sltiu v0, a0, 7 (allow RPC call 6 through the range check).
    iop_write_word(dispatch + 4, 0x2c82_0007)
}

/// `sbv_patch_fileio`: fix FILEIO's `remove()` fallthrough into
/// `mkdir()` and missing interrupt suspension around
/// `sceSifSetDma` in getstat/dread, for `FILEIO_service` version
/// 0x101 (vendored stub from ps2sdk, AFL 2.0). The offsets patched
/// in the module text are version-specific; the version gate is
/// the only guard, exactly as in ps2sdk.
pub fn patch_fileio() -> SbvResult<()> {
    static NEW_FILEIO: [u32; 20] = [
        0x0c00_01ce, 0x0000_0000, 0x0800_033a, 0x0000_0000, 0x27bd_fff0, 0xafbf_0000, 0xafa4_0004,
        0xafa5_0008, 0x0c00_0423, 0x27a4_000c, 0x8fa4_0004, 0x0c00_0430, 0x8fa5_0008, 0x8fa4_000c,
        0x0c00_0425, 0xafa2_0004, 0x8fbf_0000, 0x8fa2_0004, 0x03e0_0008, 0x27bd_0010,
    ];
    #[repr(C, align(16))]
    struct PatchBuf([u32; 20]);
    static mut PATCH: PatchBuf = PatchBuf([0; 20]);

    let info = get_mod_by_name("FILEIO_service")?;
    if info.version != 0x101 {
        return Err(SbvError::UnsupportedVersion);
    }
    let patch_addr = crate::bootstrap::alloc_iop_heap(80).map_err(SbvError::Sif)? as u32;
    if patch_addr == 0 {
        return Err(SbvError::OutOfMemory);
    }
    let patch = unsafe { &mut *ptr::addr_of_mut!(PATCH.0) };
    patch.copy_from_slice(&NEW_FILEIO);
    let rel = info.text_start >> 2;
    for i in [0usize, 2, 8, 11, 14] {
        patch[i] = patch[i].wrapping_add(rel);
    }
    let src = unsafe { crate::uncached(ptr::addr_of_mut!(PATCH.0) as *mut u8) };
    dma_to_iop(src, patch_addr, 80)?;

    iop_write_word(info.text_start + 0x0bb8, jmp(patch_addr))?;
    iop_write_word(info.text_start + 0x09cc, jal(patch_addr + 16))?;
    iop_write_word(info.text_start + 0x0a58, jal(patch_addr + 16))
}

/// `sbv_patch_user_mem_clear`: change the EE kernel's
/// `InitializeUserMemory` clear start address (call
/// `sbv_patch_user_mem_clear(0x0200_0000)` to disable the clear).
/// Scans kernel memory for the exact `lui/jal/ori` signature
/// first; writes happen in kernel mode with interrupts off.
pub fn patch_user_mem_clear(start: u32) -> SbvResult<()> {
    use prussia_rt::cop0::Status;
    prussia_rt::interrupts::disable();
    let saved = Status::load();
    Status::from_bits_truncate(saved.bits() & !0x18).store();
    unsafe { core::arch::asm!("sync", options(nostack, nomem)) };

    let mut found = false;
    let mut addr = 0x8000_1000u32;
    // SAFETY: fixed EE kernel text window, signature-checked
    // before any write, interrupts off, kernel mode entered.
    while addr + 12 <= 0x8008_0000 {
        unsafe {
        let p = addr as *const u32;
        let (w0, w1, w2) = (
            ptr::read_volatile(p),
            ptr::read_volatile(p.add(1)),
            ptr::read_volatile(p.add(2)),
        );
        if w0 == 0x3c04_0008 && (w1 & 0xfc00_0000) == 0x0c00_0000 && w2 == 0x3484_2000 {
            ptr::write_volatile(p as *mut u32, 0x3c04_0000 | (start >> 16));
            ptr::write_volatile(p.add(2) as *mut u32, 0x3484_0000 | (start & 0xffff));
            found = true;
            break;
        }
        }
        addr += 4;
    }

    unsafe { core::arch::asm!("sync", options(nostack, nomem)) };
    Status::from_bits_truncate(saved.bits() | 0x10).store();
    prussia_rt::interrupts::enable();
    if found {
        Ok(())
    } else {
        Err(SbvError::PatternMismatch)
    }
}

/// `sbv_patch_romdrv_set_rom1_info`: point ROMDRV's rom1: mount
/// (image start, romdir start/end in its BSS mount table) at the
/// IOPRP image staged at `iop_addr` in IOP RAM. Used by
/// [`crate::bootstrap::iop_reboot`].
pub fn patch_romdrv_set_rom1_info(iop_addr: u32, romdir_size: u32) -> SbvResult<()> {
    let info = get_mod_by_name("ROM_file_driver")?;
    let dest = info
        .text_start
        .checked_add(info.text_size)
        .and_then(|v| v.checked_add(info.data_size))
        .and_then(|v| v.checked_add(0x40))
        .ok_or(SbvError::InvalidRomdrvInfo)?;
    read_bounce(dest, 64)?;
    let (w0, w1, w2) = (smem_word(0), smem_word(1), smem_word(2));
    if w0 != 0xbfc0_0000 || w1 <= w0 || w2 <= w1 {
        return Err(SbvError::InvalidRomdrvInfo);
    }
    unsafe {
        let base = crate::uncached(smem_ptr());
        ptr::write_volatile(base.add(12) as *mut u32, iop_addr);
        ptr::write_volatile(base.add(16) as *mut u32, iop_addr);
        ptr::write_volatile(base.add(20) as *mut u32, iop_addr + romdir_size);
    }
    dma_to_iop(smem_ptr(), dest, 64)
}

/// Apply the stock SBV patch set (prefix check, LoadModuleBuffer,
/// FILEIO fixes), collecting each result instead of stopping at
/// the first failure. On modern LOADFILE builds the LMB patch
/// reports [`SbvError::PatternMismatch`] and changes nothing,
/// which is the expected outcome on PCSX2.
pub fn init() -> SbvReport {
    SbvReport {
        disable_prefix_check: patch_disable_prefix_check(),
        enable_lmb: patch_enable_lmb(),
        fileio: patch_fileio(),
    }
}

