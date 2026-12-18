//! `libapa` IOP library (ps2sdk `iop/hdd/libapa` port): APA
//! partition-table cache layer over raw ATA sector transfers
//! (`sceAtaDmaTransfer`), with journaling for header updates.
//! Used by the `hdck`/`hdsk` maintenance drivers.
//!
//! Transliterated from ps2sdk `libapa/src/*.c` (Academic Free
//! License 2.0). Deviations: `apaGetNextHeader` reads the next
//! pointer before freeing (upstream reads it after, relying on
//! cache-pool retention); the journal record count is bounded to
//! the 126-slot journal buffer (upstream increments unchecked);
//! the cache pool allocation failure path frees the header pool
//! (upstream leaks it). Password support follows the hdck build
//! (`APA_ENABLE_PASSWORDS` off: `apa_pass_cmp` always passes); the
//! `password-only` feature builds just the DES helpers for consumers
//! such as the apa driver.

#![no_std]

#[cfg(not(feature = "password-only"))]
pub mod apa;
#[cfg(not(feature = "password-only"))]
pub mod cache;
#[cfg(not(feature = "password-only"))]
pub mod free;
#[cfg(not(feature = "password-only"))]
pub mod journal;
#[cfg(not(feature = "password-only"))]
pub mod misc;
pub mod password;

#[cfg(not(feature = "password-only"))]
pub use apa::*;
#[cfg(not(feature = "password-only"))]
pub use cache::*;
#[cfg(not(feature = "password-only"))]
pub use free::*;
#[cfg(not(feature = "password-only"))]
pub use journal::*;
#[cfg(not(feature = "password-only"))]
pub use misc::*;
pub use password::*;

/// `APA_SECTOR_MBR`.
pub const APA_SECTOR_MBR: u32 = 0;
/// `APA_SECTOR_SECTOR_ERROR` (non-GPT build, as in hdck).
pub const APA_SECTOR_SECTOR_ERROR: u32 = 6;
/// `APA_SECTOR_PART_ERROR`.
pub const APA_SECTOR_PART_ERROR: u32 = APA_SECTOR_SECTOR_ERROR + 1;
/// `APA_SECTOR_APAL`.
pub const APA_SECTOR_APAL: u32 = APA_SECTOR_PART_ERROR + 1;
/// `APA_SECTOR_APAL_HEADERS`.
pub const APA_SECTOR_APAL_HEADERS: u32 = APA_SECTOR_APAL + 2;

/// `APA_MAGIC`.
pub const APA_MAGIC: u32 = 0x0041_5041;
/// `APA_MBR_VERSION`.
pub const APA_MBR_VERSION: u32 = 2;
/// `APA_MODVER` for the hdck build (1.4).
pub const APA_MODVER: u32 = (1 << 8) | 4;
/// `APA_IDMAX`.
pub const APA_IDMAX: usize = 32;
/// `APA_PASSMAX`.
pub const APA_PASSMAX: usize = 8;
/// `APA_MAXSUB`.
pub const APA_MAXSUB: usize = 64;
/// `APA_TYPE_FREE`.
pub const APA_TYPE_FREE: u16 = 0x0000;
/// `APA_FLAG_SUB`.
pub const APA_FLAG_SUB: u16 = 0x0001;
/// `APA_CACHE_FLAG_DIRTY`.
pub const APA_CACHE_FLAG_DIRTY: u16 = 0x01;
/// `APA_IO_MODE_READ`.
pub const APA_IO_MODE_READ: u32 = 0;
/// `APA_IO_MODE_WRITE`.
pub const APA_IO_MODE_WRITE: u32 = 1;
/// `BLKIO_DIR_READ` (ATA_DIR_READ).
pub const BLKIO_DIR_READ: i32 = 0;
/// `BLKIO_DIR_WRITE` (ATA_DIR_WRITE).
pub const BLKIO_DIR_WRITE: i32 = 1;

/// `apa_ps2time_t` (8 bytes).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ApaPs2Time {
    /// Unused byte.
    pub unused: u8,
    /// Seconds.
    pub sec: u8,
    /// Minutes.
    pub min: u8,
    /// Hours.
    pub hour: u8,
    /// Day of month.
    pub day: u8,
    /// Month.
    pub month: u8,
    /// Year.
    pub year: u16,
}

/// `apa_sub_t`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApaSub {
    /// Sector start.
    pub start: u32,
    /// Sector length.
    pub length: u32,
}

/// `apa_header_t` (1024 bytes, two sectors).
#[repr(C)]
pub struct ApaHeader {
    /// Header checksum (sum of words 1..256).
    pub checksum: u32,
    /// `APA_MAGIC`.
    pub magic: u32,
    /// Next partition sector (0 = end).
    pub next: u32,
    /// Previous partition sector.
    pub prev: u32,
    /// Partition id (`APA_IDMAX` bytes).
    pub id: [u8; APA_IDMAX],
    /// Read password (`APA_PASSMAX` bytes).
    pub rpwd: [u8; APA_PASSMAX],
    /// Full password (`APA_PASSMAX` bytes).
    pub fpwd: [u8; APA_PASSMAX],
    /// Sector start.
    pub start: u32,
    /// Sector length.
    pub length: u32,
    /// Partition type (0 = free).
    pub typ: u16,
    /// Flags (`APA_FLAG_SUB`).
    pub flags: u16,
    /// Sub-partition count.
    pub nsub: u32,
    /// Creation time.
    pub created: ApaPs2Time,
    /// Main partition sector (sub-partitions).
    pub main: u32,
    /// Sub-partition number.
    pub number: u32,
    /// Module version (`APA_MODVER`).
    pub modver: u32,
    /// Reserved words.
    pub pading1: [u32; 7],
    /// Reserved bytes.
    pub pading2: [u8; 128],
    /// MBR block (only meaningful in partition 0's header).
    pub mbr: ApaMbr,
    /// Sub-partition table.
    pub subs: [ApaSub; APA_MAXSUB],
}

const _: () = assert!(core::mem::size_of::<ApaHeader>() == 1024);
const _: () = assert!(core::mem::offset_of!(ApaHeader, start) == 64);
const _: () = assert!(core::mem::offset_of!(ApaHeader, subs) == 512);

/// MBR sub-struct of `apa_header_t` (non-GPT layout).
#[repr(C)]
pub struct ApaMbr {
    /// MBR magic string field.
    pub magic: [u8; 32],
    /// MBR version.
    pub version: u32,
    /// Total sectors.
    pub nsector: u32,
    /// Creation time.
    pub created: ApaPs2Time,
    /// OSD start sector.
    pub osd_start: u32,
    /// OSD size.
    pub osd_size: u32,
    /// Reserved bytes.
    pub pading3: [u8; 200],
}

const _: () = assert!(core::mem::size_of::<ApaMbr>() == 256);

/// `apa_cache_t`.
#[repr(C)]
pub struct ApaCache {
    /// Next list link.
    pub next: *mut ApaCache,
    /// Previous list link (tail pointer in upstream naming).
    pub tail: *mut ApaCache,
    /// Cache flags (`APA_CACHE_FLAG_DIRTY`).
    pub flags: u16,
    /// Reference count.
    pub nused: u16,
    /// Drive unit (0/1, -1 = free).
    pub device: i32,
    /// Sector this header was read from.
    pub sector: u32,
    /// Header buffer (or error-lba word via the same slot).
    pub header: *mut ApaHeader,
}

const _: () = assert!(core::mem::size_of::<ApaCache>() == 24);

/// `apa_params_t` (partition creation parameters).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ApaParams {
    /// Partition id.
    pub id: [u8; APA_IDMAX],
    /// Full password.
    pub fpwd: [u8; APA_PASSMAX],
    /// Read password.
    pub rpwd: [u8; APA_PASSMAX],
    /// Size in sectors.
    pub size: u32,
    /// Partition type.
    pub typ: u16,
    /// Flags.
    pub flags: u16,
    /// Main partition (sub-partitions).
    pub main: u32,
    /// Sub-partition number.
    pub number: u32,
}

/// `apa_journal_t` (one sector).
#[repr(C)]
pub struct ApaJournal {
    /// `APAL_MAGIC`.
    pub magic: u32,
    /// Number of journaled sectors.
    pub num: i32,
    /// Journaled header sectors, in order.
    pub sectors: [u32; 126],
}

const _: () = assert!(core::mem::size_of::<ApaJournal>() == 512);

/// `APAL_MAGIC`.
pub const APAL_MAGIC: u32 = 0x4150_414c;

/// `apa_device_t` (per-drive info used by free-space accounting).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ApaDeviceInfo {
    /// Total sectors.
    pub total_lba: u32,
    /// Partition max size.
    pub partition_max_size: u32,
    /// Format version.
    pub format: i32,
    /// Status.
    pub status: i32,
}

/// `blkIoDmaTransfer` (hdd_blkio.h: direct sceAtaDmaTransfer).
#[inline(never)]
pub fn blkio_dma_transfer(device: i32, buf: *mut core::ffi::c_void, lba: u32, nsectors: u32, dir: i32) -> i32 {
    unsafe { prussia_iop_rt::imports::sceAtaDmaTransfer(device, buf, lba, nsectors, dir) }
}

/// `blkIoFlushCache`.
#[inline(never)]
pub fn blkio_flush_cache(device: i32) -> i32 {
    unsafe { prussia_iop_rt::imports::sceAtaFlushCache(device) }
}
