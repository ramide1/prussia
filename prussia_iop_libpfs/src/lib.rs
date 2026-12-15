//! PFS filesystem library (`libpfs`, ps2sdk `iop/hdd/libpfs`
//! port): zone/bitmap/inode/directory/journal manipulation
//! over a block-device vtable (`hdd:` through iomanX ioctl2,
//! the upstream default; the `bhdd` XOSD variant is not built).
//!
//! Consumers are the `fsck`/`fssk` checker drivers (and, in
//! upstream, the `pfs` driver itself, which Prussia ports
//! separately over BDM in `prussia_iop_pfs`). Transliterated
//! from the upstream C (Academic Free License 2.0) module by
//! module: `misc`, `super`, `super_write`, `cache`, `journal`,
//! `bitmap`, `block`, `block_write`, `inode`, `dir`.
//!
//! Deviations from upstream (documented): log lines use the
//! `pfs:` tag instead of the including module's `PFS_DRV_NAME`
//! (the shared rlib is built once for both `fsck` and `fssk`;
//! numbers and formats are unchanged); `PFS_PRINTF`/`printf`
//! is `Kprintf`; cache/journal buffers go through the same
//! `AllocSysMemory` intr-guarded wrappers as `libapa`;
//! fixed-size name copies are bounded where upstream overflows
//! its stack buffers; the `bhdd` extended-zone-size and
//! journal-skip paths are not compiled (upstream non-BHDD
//! build); `pfsBlockSize`/`pfsMetaSize` are constants (1 and
//! 1024 in every upstream IOP build) instead of mutable globals.

#![no_std]
#![feature(asm_experimental_arch)]

pub mod bitmap;
pub mod block;
pub mod block_write;
pub mod cache;
pub mod dir;
pub mod inode;
pub mod journal;
pub mod misc;
pub mod super_block;
pub mod super_write;

use core::ffi::c_void;

/// Zone size in sectors scale: block = 1 << PFS_BLOCK_SCALE sectors.
pub const PFS_BLOCK_SCALE: u32 = 1;
/// Metadata structure size in bytes.
pub const PFS_META_SIZE: usize = 1024;
/// `PFS_SUPER_MAGIC` ("PFS\0").
pub const PFS_SUPER_MAGIC: u32 = 0x5046_5300;
/// `PFS_JOUNRNAL_MAGIC` ("PFSL"; upstream spelling kept).
pub const PFS_JOURNAL_MAGIC: u32 = 0x5046_534C;
/// `PFS_SEGD_MAGIC` ("SEGD").
pub const PFS_SEGD_MAGIC: u32 = 0x5345_4744;
/// `PFS_SEGI_MAGIC` ("SEGI").
pub const PFS_SEGI_MAGIC: u32 = 0x5345_4749;
/// `PFS_MAX_SUBPARTS`.
pub const PFS_MAX_SUBPARTS: usize = 64;
/// `PFS_NAME_LEN`.
pub const PFS_NAME_LEN: usize = 255;
/// `PFS_FORMAT_VERSION`.
pub const PFS_FORMAT_VERSION: u32 = 3;
/// `PFS_INODE_MAX_BLOCKS`.
pub const PFS_INODE_MAX_BLOCKS: usize = 114;
/// `PFS_SUPER_SECTOR`.
pub const PFS_SUPER_SECTOR: u32 = 8192;
/// `PFS_SUPER_BACKUP_SECTOR`.
pub const PFS_SUPER_BACKUP_SECTOR: u32 = 8193;
/// `PFS_MAJOR` (fsck/fssk builds).
pub const PFS_MAJOR: u32 = 1;
/// `PFS_MINOR` (fsck/fssk builds).
pub const PFS_MINOR: u32 = 4;

/// `PFS_CACHE_FLAG_DIRTY`.
pub const CACHE_DIRTY: u16 = 0x01;
/// `PFS_CACHE_FLAG_NOLOAD`.
pub const CACHE_NOLOAD: u16 = 0x02;
/// `PFS_CACHE_FLAG_MASKSTATUS`.
pub const CACHE_MASKSTATUS: u16 = 0x0F;
/// `PFS_CACHE_FLAG_NOTHING`.
pub const CACHE_NOTHING: u16 = 0x00;
/// `PFS_CACHE_FLAG_SEGD`.
pub const CACHE_SEGD: u16 = 0x10;
/// `PFS_CACHE_FLAG_SEGI`.
pub const CACHE_SEGI: u16 = 0x20;
/// `PFS_CACHE_FLAG_BITMAP`.
pub const CACHE_BITMAP: u16 = 0x40;
/// `PFS_CACHE_FLAG_MASKTYPE`.
pub const CACHE_MASKTYPE: u16 = 0xF0;

/// `PFS_FSCK_STAT_OK`.
pub const FSCK_STAT_OK: u32 = 0x00;
/// `PFS_FSCK_STAT_WRITE_ERROR`.
pub const FSCK_STAT_WRITE_ERROR: u32 = 0x01;
/// `PFS_FSCK_STAT_ERRORS_FIXED`.
pub const FSCK_STAT_ERRORS_FIXED: u32 = 0x02;

/// `PFS_MODE_SET_FLAG`.
pub const MODE_SET_FLAG: i32 = 0x00;
/// `PFS_MODE_REMOVE_FLAG`.
pub const MODE_REMOVE_FLAG: i32 = 0x01;
/// `PFS_MODE_CHECK_FLAG`.
pub const MODE_CHECK_FLAG: i32 = 0x02;

/// `PFS_FIO_ATTR_EXECUTABLE` (mount flag checked at mount).
pub const FIO_ATTR_EXECUTABLE: u32 = 0x0004;
/// `FIO_S_IFMT`.
pub const FIO_S_IFMT: u16 = 0xF000;
/// `FIO_S_IFDIR`.
pub const FIO_S_IFDIR: u16 = 0x1000;
/// `FIO_S_IFLNK`.
pub const FIO_S_IFLNK: u16 = 0x4000;
/// `FIO_S_IFREG`.
pub const FIO_S_IFREG: u16 = 0x2000;
/// `FIO_O_WRONLY`.
pub const FIO_O_WRONLY: i32 = 0x0002;
/// `FIO_MT_RDONLY` mount flag.
pub const FIO_MT_RDONLY: u32 = 0x01;

/// `PFS_IO_MODE_READ` (`hdd-ioctl.h`).
pub const IO_MODE_READ: u32 = 0x00;
/// `PFS_IO_MODE_WRITE`.
pub const IO_MODE_WRITE: u32 = 0x01;

/// `HIOCNSUB` (`hdd-ioctl.h`).
pub const HIOCNSUB: i32 = 0x6803;
/// `HIOCFLUSH`.
pub const HIOCFLUSH: i32 = 0x6804;
/// `HIOCTRANSFER`.
pub const HIOCTRANSFER: i32 = 0x6832;
/// `HIOCGETSIZE`.
pub const HIOCGETSIZE: i32 = 0x6833;
/// `HIOCSETPARTERROR`.
pub const HIOCSETPARTERROR: i32 = 0x6834;

/// `pfs_journal_t` (1024 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PfsJournalEntry {
    /// Sector for partition.
    pub sector: u32,
    /// Main (0) / sub (+1) partition.
    pub sub: u16,
    /// Block/sector offset in journal area.
    pub log_sector: u16,
}

/// `pfs_journal_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PfsJournal {
    /// `PFS_JOURNAL_MAGIC`.
    pub magic: u32,
    /// Number of valid entries.
    pub num: u16,
    /// Checksum over words 2..256.
    pub checksum: u16,
    /// Journal entries.
    pub log: [PfsJournalEntry; 127],
}

const _: () = assert!(core::mem::size_of::<PfsJournal>() == 1024);

/// `pfs_aentry_t` (7 bytes; packed as upstream).
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct PfsAEntry {
    /// Key length.
    pub klen: u8,
    /// Value length.
    pub vlen: u8,
    /// Allocated length.
    pub alen: u16,
    /// Key/value bytes.
    pub str_: [u8; 3],
}

/// `pfs_dentry_t` (512 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PfsDentry {
    /// Inode (block) number.
    pub inode: u32,
    /// Sub-partition.
    pub sub: u8,
    /// Path length.
    pub plen: u8,
    /// Allocated length (low 12 bits) | mode bits.
    pub alen: u16,
    /// Path bytes (not NUL-terminated on disk).
    pub path: [u8; 504],
}

const _: () = assert!(core::mem::size_of::<PfsDentry>() == 512);

/// `pfs_blockinfo_t`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PfsBlockInfo {
    /// Block/zone number.
    pub number: u32,
    /// Sub-partition (0 = main, 1+ = subs).
    pub subpart: u16,
    /// Block/zone count.
    pub count: u16,
}

const _: () = assert!(core::mem::size_of::<PfsBlockInfo>() == 8);

/// `pfs_datetime_t` (8 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PfsDateTime {
    /// Unused.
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

const _: () = assert!(core::mem::size_of::<PfsDateTime>() == 8);

/// `pfs_super_block_t` (40 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PfsSuperBlock {
    /// Magic.
    pub magic: u32,
    /// Format version.
    pub version: u32,
    /// Module version.
    pub modver: u32,
    /// Fsck status flags.
    pub pfs_fsck_stat: u32,
    /// Zone size in bytes.
    pub zone_size: u32,
    /// Number of sub-partitions.
    pub num_subs: u32,
    /// Log block info.
    pub log: PfsBlockInfo,
    /// Root directory block info.
    pub root: PfsBlockInfo,
}

const _: () = assert!(core::mem::size_of::<PfsSuperBlock>() == 40);

/// `pfs_inode_t` (1024 bytes = one metadata block).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PfsInode {
    /// Sum of all other words.
    pub checksum: u32,
    /// `PFS_SEGD_MAGIC` / `PFS_SEGI_MAGIC`.
    pub magic: u32,
    /// Start block of inode.
    pub inode_block: PfsBlockInfo,
    /// Next segment descriptor inode.
    pub next_segment: PfsBlockInfo,
    /// Last segment descriptor inode.
    pub last_segment: PfsBlockInfo,
    /// Unused.
    pub unused: PfsBlockInfo,
    /// Data block segments.
    pub data: [PfsBlockInfo; PFS_INODE_MAX_BLOCKS],
    /// File mode.
    pub mode: u16,
    /// File attributes.
    pub attr: u16,
    /// User id.
    pub uid: u16,
    /// Group id.
    pub gid: u16,
    /// Access time.
    pub atime: PfsDateTime,
    /// Creation time.
    pub ctime: PfsDateTime,
    /// Modification time.
    pub mtime: PfsDateTime,
    /// File size.
    pub size: u64,
    /// Blocks/zones used.
    pub number_blocks: u32,
    /// Used entries in data array.
    pub number_data: u32,
    /// Indirect segment descriptors.
    pub number_segdesg: u32,
    /// Sub-partition of inode.
    pub subpart: u32,
    /// Reserved.
    pub reserved: [u32; 4],
}

const _: () = assert!(core::mem::size_of::<PfsInode>() == 1024);
const _: () = assert!(core::mem::size_of::<PfsAEntry>() == 7);

/// Block transfer callback (`pfs_block_device_t.transfer`).
pub type TransferFn =
    extern "C" fn(fd: i32, buffer: *mut c_void, sub: u32, sector: u32, size: u32, mode: u32) -> i32;
/// Sub-count callback.
pub type GetSubNumberFn = extern "C" fn(fd: i32) -> u32;
/// Partition size callback.
pub type GetSizeFn = extern "C" fn(fd: i32, sub: u32) -> u32;
/// Partition-error callback.
pub type SetPartitionErrorFn = extern "C" fn(fd: i32);
/// Flush callback.
pub type FlushCacheFn = extern "C" fn(fd: i32) -> i32;

/// `pfs_block_device_t` (block device vtable).
#[repr(C)]
pub struct PfsBlockDevice {
    /// Device name ("hdd").
    pub dev_name: *const u8,
    /// Sector transfer.
    pub transfer: TransferFn,
    /// Sub-partition count.
    pub get_sub_number: GetSubNumberFn,
    /// Partition size in sectors.
    pub get_size: GetSizeFn,
    /// Mark partition error.
    pub set_partition_error: SetPartitionErrorFn,
    /// Flush cache.
    pub flush_cache: FlushCacheFn,
}

// The vtable is a static with a `'static` name pointer; the
// raw pointer field only blocks auto-`Sync` for statics.
unsafe impl Sync for PfsBlockDevice {}

/// `pfs_mount_t`.
#[repr(C)]
pub struct PfsMount {
    /// Block device vtable.
    pub block_dev: *const PfsBlockDevice,
    /// Open fd on the block device.
    pub fd: i32,
    /// Mount flags.
    pub flags: u32,
    /// Total zones in the filesystem.
    pub total_zones: u32,
    /// Free zones.
    pub zfree: u32,
    /// Sectors per zone scale (zone = 1 << sector_scale sectors).
    pub sector_scale: u32,
    /// Inodes per zone scale.
    pub inode_scale: u32,
    /// Zone size in bytes.
    pub zsize: u32,
    /// Sub-partitions in the filesystem.
    pub num_subs: u32,
    /// Root directory block info.
    pub root_dir: PfsBlockInfo,
    /// Log block info.
    pub log: PfsBlockInfo,
    /// Current directory block info.
    pub current_dir: PfsBlockInfo,
    /// Last error (0 = none).
    pub last_error: u32,
    /// Free zones per partition (main + 64 subs).
    pub free_zone: [u32; 65],
}

impl Default for PfsMount {
    fn default() -> Self {
        Self {
            block_dev: core::ptr::null(),
            fd: 0,
            flags: 0,
            total_zones: 0,
            zfree: 0,
            sector_scale: 0,
            inode_scale: 0,
            zsize: 0,
            num_subs: 0,
            root_dir: PfsBlockInfo::default(),
            log: PfsBlockInfo::default(),
            current_dir: PfsBlockInfo::default(),
            last_error: 0,
            free_zone: [0; 65],
        }
    }
}

/// `pfs_cache_t` (metadata cache node; the `u` union collapses
/// to the raw data pointer like upstream's `void *data`).
#[repr(C)]
pub struct PfsCache {
    /// Next list link.
    pub next: *mut PfsCache,
    /// Previous list link.
    pub prev: *mut PfsCache,
    /// Cache flags (status low nibble | type high nibble).
    pub flags: u16,
    /// Reference count.
    pub nused: u16,
    /// Owning mount (null for clean/alloc slots).
    pub mount: *mut PfsMount,
    /// Partition (0 = main, 1+ = subs).
    pub sub: u32,
    /// Block within partition.
    pub block: u32,
    /// Buffer data (inode/dentry/bitmap/superblock views).
    pub data: *mut u8,
}

const _: () = assert!(core::mem::size_of::<PfsCache>() == 28);

impl PfsCache {
    /// Inode view of the buffer.
    pub fn inode(&self) -> *mut PfsInode {
        self.data as *mut PfsInode
    }
    /// Dentry view of the buffer.
    pub fn dentry(&self) -> *mut PfsDentry {
        self.data as *mut PfsDentry
    }
    /// Bitmap view (word array).
    pub fn bitmap(&self) -> *mut u32 {
        self.data as *mut u32
    }
    /// Superblock view of the buffer.
    pub fn superblock(&self) -> *mut PfsSuperBlock {
        self.data as *mut PfsSuperBlock
    }
    /// Attribute-entry view of the buffer.
    pub fn aentry(&self) -> *mut PfsAEntry {
        self.data as *mut PfsAEntry
    }
}

/// `pfs_blockpos_t` (position inside an inode's data).
#[repr(C)]
pub struct PfsBlockPos {
    /// Segment inode (used-counted).
    pub inode: *mut PfsCache,
    /// Index into the inode data array.
    pub block_segment: u32,
    /// Block offset in the current segment.
    pub block_offset: u32,
    /// Byte offset into the current zone.
    pub byte_offset: u32,
}

/// `pfs_bitmapInfo_t`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PfsBitmapInfo {
    /// Bitmap chunk index.
    pub chunk: u32,
    /// Word index in chunk.
    pub index: u32,
    /// Bit in word.
    pub bit: u32,
    /// Chunks in partition.
    pub partition_chunks: u32,
    /// Remainder bits in last chunk.
    pub partition_remainder: u32,
}

/// `pfsFixIndex` (misc.c): map a logical data index to the
/// physical slot in the current segment descriptor inode.
#[inline(never)]
pub fn pfs_fix_index(mut index: u32) -> u32 {
    if index < PFS_INODE_MAX_BLOCKS as u32 {
        return index;
    }
    index -= PFS_INODE_MAX_BLOCKS as u32;
    index % 123
}
