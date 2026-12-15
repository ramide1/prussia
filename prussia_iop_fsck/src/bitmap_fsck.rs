//! Temporary shadow-bitmap pool (`bitmap_fsck.c`): five
//! 128 KiB bitmap windows over the raw `hdd0:` device via
//! `HIOCTRANSFER`, used by the zone-overlap checker. The
//! first two fields overlay the libpfs cache list links,
//! exactly like upstream's cast-based list handling.

use core::ffi::c_void;
use prussia_iop_kernel::imports::Kprintf;
use prussia_iop_libpfs::cache::{pfs_cache_get_data, pfs_cache_link, pfs_cache_unlink};
use prussia_iop_libpfs::misc::pfs_alloc_mem;
use prussia_iop_libpfs::{PfsCache, PfsMount, CACHE_BITMAP, PFS_BLOCK_SCALE};
use prussia_iop_rt::imports::iomanX_ioctl2;

const ENOMEM: i32 = 12;
const NUM_BITMAP_ENTRIES: usize = 5;
const BITMAP_BUFFER_SECTORS: u32 = 256;
const BITMAP_BUFFER_BYTES: usize = (BITMAP_BUFFER_SECTORS * 512) as usize;
const HIOCTRANSFER: i32 = 0x6832;
const IO_MODE_READ: u32 = 0;
const IO_MODE_WRITE: u32 = 1;

/// `pfs_bitmap_t` (bitmap_fsck.h), 20 bytes.
#[repr(C)]
pub struct FsckBitmap {
    /// Next list link (overlays `PfsCache.next`).
    pub next: *mut FsckBitmap,
    /// Previous list link (overlays `PfsCache.prev`).
    pub prev: *mut FsckBitmap,
    /// Dirty flag.
    pub is_dirty: u16,
    /// Use count.
    pub nused: u16,
    /// Bitmap window index.
    pub index: u32,
    /// 128 KiB bitmap window.
    pub bitmap: *mut u32,
}

const _: () = assert!(core::mem::size_of::<FsckBitmap>() == 20);

static mut BITMAP_DATA: *mut FsckBitmap = core::ptr::null_mut();
static mut BITMAP_BUFFER: *mut c_void = core::ptr::null_mut();
static mut TEMP_FD: i32 = 0;

#[inline(never)]
fn bitmap_data() -> *mut FsckBitmap {
    core::hint::black_box(unsafe { *core::ptr::addr_of!(BITMAP_DATA) })
}

#[inline(never)]
fn temp_fd() -> i32 {
    unsafe { *core::ptr::addr_of!(TEMP_FD) }
}

#[inline(never)]
fn as_cache(p: *mut FsckBitmap) -> *mut PfsCache {
    p as *mut PfsCache
}

/// `pfsBitmapReadPartition`.
#[inline(never)]
pub fn pfs_bitmap_read_partition(mount: *mut PfsMount, subpart: u16, chunk: u32) -> *mut PfsCache {
    let mut block = chunk.wrapping_add(1u32 << unsafe { (*mount).inode_scale });
    if subpart == 0 {
        block = block.wrapping_add(0x2000 >> PFS_BLOCK_SCALE);
    }
    let mut result: i32 = 0;
    pfs_cache_get_data(mount, subpart as u32, block, CACHE_BITMAP as i32, &mut result)
}

/// `hddIoctl2Transfer_t` local mirror.
#[repr(C)]
struct HddIoctl2Transfer {
    sub: u32,
    sector: u32,
    size: u32,
    mode: u32,
    buffer: *mut c_void,
}

/// `pfsBitmapTransfer`.
#[inline(never)]
fn pfs_bitmap_transfer(bitmap: *mut FsckBitmap, mode: u32) -> i32 {
    let mut xfer = HddIoctl2Transfer {
        sub: 0,
        sector: unsafe { (*bitmap).index << 8 },
        size: BITMAP_BUFFER_SECTORS,
        mode,
        buffer: unsafe { (*bitmap).bitmap } as *mut c_void,
    };
    let result = unsafe {
        iomanX_ioctl2(
            temp_fd(),
            HIOCTRANSFER,
            &mut xfer as *mut HddIoctl2Transfer as *mut c_void,
            0,
            core::ptr::null_mut(),
            0,
        )
    };
    if result < 0 {
        unsafe { Kprintf(b"error: could not read/write bitmap.\n\0".as_ptr()) };
    } else {
        unsafe { (*bitmap).is_dirty = 0 };
    }
    result
}

/// `pfsBitmapRead`.
#[inline(never)]
pub fn pfs_bitmap_read(index: u32) -> *mut FsckBitmap {
    let data = bitmap_data();
    let mut found: *mut FsckBitmap = core::ptr::null_mut();
    let mut i = 1usize;
    while i < NUM_BITMAP_ENTRIES {
        let entry = unsafe { data.add(i) };
        if unsafe { (*entry).index } == index {
            found = entry;
            break;
        }
        i += 1;
    }
    if !found.is_null() {
        if unsafe { (*found).nused } == 0 {
            pfs_cache_unlink(as_cache(found));
            unsafe { (*found).nused += 1 };
            // pfs_cache_unlink returns the node; upstream reassigns.
            let returned = as_cache(found) as *mut FsckBitmap;
            return returned;
        }
        unsafe { (*found).nused += 1 };
        return found;
    }
    let mut p_bitmap = unsafe { (*data).next };
    if unsafe { (*p_bitmap).is_dirty } != 0
        && pfs_bitmap_transfer(p_bitmap, IO_MODE_WRITE) < 0
    {
        return core::ptr::null_mut();
    }
    unsafe {
        (*p_bitmap).index = index;
        (*p_bitmap).is_dirty = 0;
        (*p_bitmap).nused = 1;
    }
    if pfs_bitmap_transfer(p_bitmap, IO_MODE_READ) < 0 {
        return core::ptr::null_mut();
    }
    pfs_cache_unlink(as_cache(p_bitmap)) as *mut FsckBitmap
}

/// `pfsBitmapFree`.
#[inline(never)]
pub fn pfs_bitmap_free(bitmap: *mut FsckBitmap) {
    if unsafe { (*bitmap).nused } == 0 {
        unsafe { Kprintf(b"error: unused cache returned\n\0".as_ptr()) };
    } else {
        unsafe { (*bitmap).nused -= 1 };
        if unsafe { (*bitmap).nused } == 0 {
            let data = bitmap_data();
            let prev = unsafe { (*data).prev };
            pfs_cache_link(as_cache(prev), as_cache(bitmap));
        }
    }
}

/// `pfsGetBitmapEntry`: word pointer for zone `index` in the
/// shadow bitmap (entry freed right after, like upstream).
#[inline(never)]
pub fn pfs_get_bitmap_entry(index: u32) -> *mut u32 {
    let bitmap = pfs_bitmap_read(index >> 20);
    if bitmap.is_null() {
        return core::ptr::null_mut();
    }
    pfs_bitmap_free(bitmap);
    let words = unsafe { (*bitmap).bitmap };
    let word_index = ((index >> 5) & 0x7FFF) as usize;
    unsafe { words.add(word_index) }
}

/// `pfsBitmapPartInit`: zero-mark the whole-disk shadow bitmap
/// when it does not fit in the five resident windows.
#[inline(never)]
pub fn pfs_bitmap_part_init(size: u32) -> i32 {
    let data = bitmap_data();
    let bitmap_count = (size >> 20) + if ((size >> 3) & 0x1_FFFF) != 0 { 1 } else { 0 };
    let mut i = 1usize;
    while i < NUM_BITMAP_ENTRIES {
        let entry = unsafe { data.add(i) };
        unsafe {
            (*entry).is_dirty = 0;
            (*entry).nused = 0;
            (*entry).index = (i - 1) as u32;
            core::ptr::write_bytes((*entry).bitmap as *mut u8, 0, BITMAP_BUFFER_BYTES);
        }
        i += 1;
    }
    let mut result: i32 = 0;
    if bitmap_count >= NUM_BITMAP_ENTRIES as u32 {
        let mut i = 1usize;
        while i < NUM_BITMAP_ENTRIES {
            let entry = unsafe { data.add(i) };
            result = pfs_bitmap_transfer(entry, IO_MODE_WRITE);
            if result < 0 {
                unsafe { Kprintf(b"error: could not initialize bitmap.\n\0".as_ptr()) };
                return result;
            }
            i += 1;
        }
        let mut idx = (NUM_BITMAP_ENTRIES - 1) as i32;
        while (idx as u32) < bitmap_count {
            let last = unsafe { data.add(NUM_BITMAP_ENTRIES - 1) };
            unsafe { (*last).index = idx as u32 };
            result = pfs_bitmap_transfer(last, IO_MODE_WRITE);
            if result < 0 {
                unsafe { Kprintf(b"error: could not initialize bitmap.\n\0".as_ptr()) };
                return result;
            }
            idx += 1;
        }
    }
    result
}

/// `pfsBitmapInit`: open `hdd0:__mbr` and allocate the pool.
#[inline(never)]
pub fn pfs_bitmap_init() -> i32 {
    use prussia_iop_rt::imports::iomanX_open;
    let fd = unsafe { iomanX_open(b"hdd0:__mbr\0".as_ptr(), 2, 0) };
    unsafe { *core::ptr::addr_of_mut!(TEMP_FD) = fd };
    if fd < 0 {
        unsafe { Kprintf(b"error: could not open mbr partition.\n\0".as_ptr()) };
        return fd;
    }
    let buffer = pfs_alloc_mem(((NUM_BITMAP_ENTRIES - 1) * BITMAP_BUFFER_BYTES) as i32);
    if buffer.is_null() {
        return -ENOMEM;
    }
    let data = pfs_alloc_mem(
        (NUM_BITMAP_ENTRIES * core::mem::size_of::<FsckBitmap>()) as i32,
    ) as *mut FsckBitmap;
    if data.is_null() {
        return -ENOMEM;
    }
    unsafe {
        *core::ptr::addr_of_mut!(BITMAP_BUFFER) = buffer;
        *core::ptr::addr_of_mut!(BITMAP_DATA) = data;
        core::ptr::write_bytes(data, 0, NUM_BITMAP_ENTRIES);
        (*data).next = data;
        (*data).prev = data;
        let mut bitmap = buffer as *mut u32;
        let mut i = 1usize;
        while i < NUM_BITMAP_ENTRIES {
            let entry = data.add(i);
            (*entry).bitmap = bitmap;
            bitmap = (bitmap as *mut u8).add(BITMAP_BUFFER_BYTES) as *mut u32;
            let prev = (*data).prev;
            pfs_cache_link(as_cache(prev), as_cache(entry));
            i += 1;
        }
    }
    0
}
