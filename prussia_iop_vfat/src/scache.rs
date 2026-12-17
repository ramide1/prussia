//! Sector cache (`scache.c`).
//!
//! Upstream builds this file per consumer with macros selecting the
//! device type and the sector read/write functions; here the device is an
//! opaque pointer plus the two callbacks handed to [`scache_init`], and
//! the cache block size is a parameter (4096 in every flavour except
//! `IEEE1394_disk`, which uses 16384).
//!
//! The `BUILDING_USBHDFSD`-only variant (`scache_flushSector` in the
//! write path and `scache_invalidate`) belongs to the vfat-ioman USBHDFSD
//! flavour that Prussia does not port (see `prussia_iop_usbhdfsd`), so
//! the common branch is implemented.

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, FreeSysMemory,
};

/// Number of cache slots (1 slot = 1 block).
pub const CACHE_SIZE: usize = 32;

/// A cache slot record (`cache_record`).
#[repr(C)]
pub struct CacheRecord {
    /// First sector held by this slot.
    pub sector: u32,
    /// Replacement priority (higher = keep longer).
    pub tax: i32,
    /// Nonzero when the slot holds written, not-yet-flushed data.
    pub write_dirty: u8,
}

const EMPTY_RECORD: CacheRecord = CacheRecord {
    sector: 0,
    tax: 0,
    write_dirty: 0,
};

/// Sector read callback (`READ_SECTOR` upstream): read `count` sectors
/// from `dev` into `buf`.
pub type SectorRead = extern "C" fn(dev: *mut c_void, sector: u32, buf: *mut u8, count: u32) -> i32;
/// Sector write callback (`WRITE_SECTOR` upstream).
pub type SectorWrite =
    extern "C" fn(dev: *mut c_void, sector: u32, buf: *const u8, count: u32) -> i32;

/// The cache set (`cache_set`).
#[repr(C)]
pub struct CacheSet {
    /// Device the cache belongs to (`cache->dev`).
    pub dev: *mut c_void,
    /// Sector read callback.
    pub read: SectorRead,
    /// Sector write callback.
    pub write: SectorWrite,
    /// Sector size in bytes.
    pub sector_size: u32,
    /// Sectors per cache slot (`block_size / sector_size`).
    pub index_limit: u32,
    /// Sector contents (one block per slot).
    pub sector_buf: *mut u8,
    /// Per-slot bookkeeping.
    pub rec: [CacheRecord; CACHE_SIZE],
    /// Cache accesses (statistics).
    pub cache_access: u32,
    /// Cache hits (statistics).
    pub cache_hits: u32,
    /// Number of unflushed writes.
    pub write_flag: u32,
    /// Bytes per slot (upstream compile-time `BLOCK_SIZE`).
    pub block_size: u32,
}

/// `malloc` (the modules' sysmem wrapper: interrupts suspended).
fn cache_malloc(size: u32) -> *mut c_void {
    unsafe {
        let mut old_state: i32 = 0;
        CpuSuspendIntr(&mut old_state);
        let p = AllocSysMemory(0, size as i32, core::ptr::null_mut());
        CpuResumeIntr(old_state);
        p
    }
}

/// `free` (the modules' sysmem wrapper).
fn cache_free(p: *mut c_void) {
    unsafe {
        let mut old_state: i32 = 0;
        CpuSuspendIntr(&mut old_state);
        FreeSysMemory(p);
        CpuResumeIntr(old_state);
    }
}

/// `initRecords`.
fn init_records(cache: &mut CacheSet) {
    for i in 0..CACHE_SIZE {
        cache.rec[i].sector = 0xFFFF_FFF0;
        cache.rec[i].tax = 0;
        cache.rec[i].write_dirty = 0;
    }
    cache.write_flag = 0;
}

/// `getSlot`: slot holding `sector`, or -1.
fn get_slot(cache: &CacheSet, sector: u32) -> i32 {
    for i in 0..CACHE_SIZE {
        if sector >= cache.rec[i].sector
            && sector < cache.rec[i].sector.wrapping_add(cache.index_limit)
        {
            return i as i32;
        }
    }
    -1
}

/// `getIndexRead`: cached sector offset (in sectors into the buffer) or
/// -1, updating the replacement taxes.
fn get_index_read(cache: &mut CacheSet, sector: u32) -> i32 {
    let mut index: i32 = -1;

    for i in 0..CACHE_SIZE {
        if sector >= cache.rec[i].sector
            && sector < cache.rec[i].sector.wrapping_add(cache.index_limit)
        {
            if cache.rec[i].tax < 0 {
                cache.rec[i].tax = 0;
            }
            cache.rec[i].tax += 2;
            index = i as i32;
        }
        if cache.rec[i].tax > 1 {
            // Apply tax penalty.
            cache.rec[i].tax -= 1;
        }
    }

    if index < 0 {
        index
    } else {
        ((index as u32).wrapping_mul(cache.index_limit))
            .wrapping_add(sector.wrapping_sub(cache.rec[index as usize].sector)) as i32
    }
}

/// `getIndexWrite`: pick the slot with the lowest tax, flush it if dirty,
/// and claim it for `sector`; returns the buffer offset in sectors.
fn get_index_write(cache: &mut CacheSet, sector: u32) -> i32 {
    let mut min_tax: i32 = 0x0FFF_FFFF;
    let mut index: usize = 0;

    for i in 0..CACHE_SIZE {
        if cache.rec[i].tax < min_tax {
            index = i;
            min_tax = cache.rec[i].tax;
        }
    }

    // This sector is dirty - flush it first (common branch; the
    // USBHDFSD flavour routes through scache_flushSector instead).
    if cache.rec[index].write_dirty != 0 {
        let ret = (cache.write)(
            cache.dev,
            cache.rec[index].sector,
            unsafe { cache.sector_buf.add(index * cache.block_size as usize) },
            cache.block_size / cache.sector_size,
        );
        cache.rec[index].write_dirty = 0;
        if ret < 0 {
            // Upstream only prints an error here.
        }
    }

    cache.rec[index].tax += 2;
    cache.rec[index].sector = sector;

    (index as u32 * cache.index_limit) as i32
}

/// `scache_flushSectors`: write back all dirty slots.
pub fn scache_flush_sectors(cache: &mut CacheSet) -> i32 {
    // No write operation since the last flush.
    if cache.write_flag == 0 {
        return 0;
    }

    let mut counter = 0;
    for i in 0..CACHE_SIZE {
        if cache.rec[i].write_dirty != 0 {
            let ret = (cache.write)(
                cache.dev,
                cache.rec[i].sector,
                unsafe { cache.sector_buf.add(i * cache.block_size as usize) },
                cache.block_size,
            );
            cache.rec[i].write_dirty = 0;
            if ret < 0 {
                return ret;
            }
        }
        counter += 1;
    }
    cache.write_flag = 0;
    counter
}

/// `scache_readSector`: return a pointer to `sector`'s contents,
/// loading its block from the device when not cached.
pub fn scache_read_sector(cache: *mut CacheSet, sector: u32, buf: *mut *mut u8) -> i32 {
    if cache.is_null() {
        return -1;
    }

    let cache = unsafe { &mut *cache };
    cache.cache_access += 1;

    let mut index = get_index_read(cache, sector);
    if index >= 0 {
        // Sector found in cache.
        cache.cache_hits += 1;
        unsafe {
            *buf = cache
                .sector_buf
                .add(index as usize * cache.sector_size as usize);
        }
        return cache.sector_size as i32;
    }

    // Compute the aligned sector, to prevent duplicate sectors in slots.
    let aligned_sector = (sector / cache.index_limit) * cache.index_limit;
    index = get_index_write(cache, aligned_sector);
    let ret = (cache.read)(
        cache.dev,
        aligned_sector,
        unsafe { cache.sector_buf.add(index as usize * cache.sector_size as usize) },
        cache.block_size / cache.sector_size,
    );

    if ret < 0 {
        return ret;
    }
    unsafe {
        *buf = cache
            .sector_buf
            .add(index as usize * cache.sector_size as usize)
            .add((sector % cache.index_limit) as usize * cache.sector_size as usize);
    }

    cache.sector_size as i32
}

/// `scache_writeSector`: mark the cached sector as written.
pub fn scache_write_sector(cache: *mut CacheSet, sector: u32) -> i32 {
    let cache = unsafe { &mut *cache };

    let index = get_slot(cache, sector);
    if index < 0 {
        // The sector is not allocated.
        return -1;
    }

    // Prefer written sectors to stay in cache longer than read ones.
    cache.rec[index as usize].tax += 2;

    // Set the dirty status.
    cache.rec[index as usize].write_dirty = 1;
    cache.write_flag += 1;

    cache.sector_size as i32
}

/// `scache_kill`: free the cache without flushing (disconnection events).
pub fn scache_kill(cache: *mut CacheSet) {
    let cache = unsafe { &mut *cache };
    if !cache.sector_buf.is_null() {
        cache_free(cache.sector_buf as *mut c_void);
        cache.sector_buf = core::ptr::null_mut();
    }
    cache_free(cache as *mut CacheSet as *mut c_void);
}

/// `scache_close`: flush and free.
pub fn scache_close(cache: *mut CacheSet) {
    scache_flush_sectors(unsafe { &mut *cache });
    scache_kill(cache);
}

/// `scache_getStat`.
pub fn scache_get_stat(cache: &CacheSet, access: *mut u32, hits: *mut u32) {
    unsafe {
        *access = cache.cache_access;
        *hits = cache.cache_hits;
    }
}

/// `scache_init`: allocate and initialise a cache set over `dev`.
pub fn scache_init(
    dev: *mut c_void,
    read: SectorRead,
    write: SectorWrite,
    sector_size: u32,
    block_size: u32,
) -> *mut CacheSet {
    let cache = cache_malloc(core::mem::size_of::<CacheSet>() as u32) as *mut CacheSet;
    if cache.is_null() {
        return core::ptr::null_mut();
    }

    let sector_buf = cache_malloc(block_size * CACHE_SIZE as u32) as *mut u8;
    if sector_buf.is_null() {
        cache_free(cache as *mut c_void);
        return core::ptr::null_mut();
    }

    unsafe {
        core::ptr::write(
            cache,
            CacheSet {
                dev,
                read,
                write,
                sector_size,
                index_limit: block_size / sector_size,
                sector_buf,
                rec: [EMPTY_RECORD; CACHE_SIZE],
                cache_access: 0,
                cache_hits: 0,
                write_flag: 0,
                block_size,
            },
        );
        init_records(&mut *cache);
    }

    cache
}
