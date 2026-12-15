//! Main APA routines (`apa.c`): header fill/insert/find/remove/
//! delete-with-coalescing, checksum and sector-error helpers.
//!
//! Ownership mirrors upstream: functions return cache slots the
//! caller must free with `apa_cache_free`. Two upstream
//! use-after-free reads (`apaGetNextHeader`, `apaDelete`'s
//! backward walk, `apaInsertPartition`'s tail) are snapshotted
//! before freeing here — behaviour identical because the cache
//! pool retains freed contents until reuse.

use crate::cache::{
    apa_cache_alloc, apa_cache_flush_all_dirty, apa_cache_free, apa_cache_get_header,
};
use crate::misc::apa_get_time;
use crate::{
    blkio_dma_transfer, blkio_flush_cache, ApaCache, ApaHeader, ApaParams,
    APA_CACHE_FLAG_DIRTY, APA_FLAG_SUB, APA_IDMAX, APA_IO_MODE_READ, APA_IO_MODE_WRITE, APA_MAGIC,
    APA_MODVER, APA_SECTOR_MBR, APA_SECTOR_PART_ERROR, APA_SECTOR_SECTOR_ERROR, APA_TYPE_FREE,
    BLKIO_DIR_READ, BLKIO_DIR_WRITE,
};
use prussia_iop_kernel::imports::Kprintf;

const ENOMEM: i32 = 12;
const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EACCES: i32 = 13;

pub(crate) const HEADER_WORDS: usize = 256;

#[inline(never)]
fn mbr_magic_str() -> *const u8 {
    // First 32 bytes of "Sony Computer Entertainment Inc."
    core::hint::black_box(b"Sony Computer Entertainment Inc.".as_ptr())
}

/// `apaSaveError`.
pub fn apa_save_error(device: i32, buffer: *mut core::ffi::c_void, lba: u32, err_lba: u32) {
    unsafe {
        core::ptr::write_bytes(buffer as *mut u8, 0, 512);
        *(buffer as *mut u32) = err_lba;
    }
    let _ = blkio_dma_transfer(device, buffer, lba, 1, BLKIO_DIR_WRITE);
    let _ = blkio_flush_cache(device);
}

/// `apaSetPartErrorSector`.
pub fn apa_set_part_error_sector(device: i32, lba: u32) {
    let clink = apa_cache_alloc();
    if clink.is_null() {
        return;
    }
    let hdr = unsafe { (*clink).header } as *mut core::ffi::c_void;
    apa_save_error(device, hdr, APA_SECTOR_PART_ERROR, lba);
    apa_cache_free(clink);
}

/// `apaGetPartErrorSector` (upstream leaks the slot on read error;
/// preserved).
pub fn apa_get_part_error_sector(device: i32, lba: u32, lba_out: *mut u32) -> i32 {
    let clink = apa_cache_alloc();
    if clink.is_null() {
        return -ENOMEM;
    }
    let hdr = unsafe { (*clink).header };
    if blkio_dma_transfer(device, hdr as *mut core::ffi::c_void, lba, 1, BLKIO_DIR_READ) != 0 {
        return -EIO;
    }
    let err_word = unsafe { *(hdr as *const u32) };
    if !lba_out.is_null() {
        unsafe { *lba_out = err_word };
    }
    let rv = if err_word != 0 { 1 } else { 0 };
    apa_cache_free(clink);
    rv
}

/// `apaGetPartErrorName`.
pub fn apa_get_part_error_name(device: i32, name: *mut u8) -> i32 {
    let mut lba: u32 = 0;
    let mut rv = apa_get_part_error_sector(device, APA_SECTOR_PART_ERROR, &mut lba);
    if rv <= 0 {
        return rv;
    }
    let mut clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut rv);
    while !clink.is_null() {
        let (typ, flags, start) = unsafe {
            ((*(*clink).header).typ, (*(*clink).header).flags, (*(*clink).header).start)
        };
        if typ != APA_TYPE_FREE && flags & APA_CACHE_FLAG_DIRTY == 0 && start == lba {
            if !name.is_null() {
                unsafe {
                    let src = (*(*clink).header).id.as_ptr();
                    let mut i = 0;
                    while i < APA_IDMAX - 1 {
                        *name.add(i) = *src.add(i);
                        i += 1;
                    }
                    *name.add(APA_IDMAX - 1) = 0;
                }
            }
            apa_cache_free(clink);
            return 1;
        }
        clink = apa_get_next_header(clink, &mut rv);
    }
    if rv == 0 {
        apa_set_part_error_sector(device, 0);
    }
    rv
}

/// `apaFillHeader`.
pub fn apa_fill_header(
    device: i32,
    params: &ApaParams,
    start: u32,
    next: u32,
    prev: u32,
    length: u32,
    err: &mut i32,
) -> *mut ApaCache {
    let clink = apa_cache_get_header(device, start, APA_IO_MODE_WRITE, err);
    if clink.is_null() {
        return core::ptr::null_mut();
    }
    unsafe {
        let h = &mut *(*clink).header;
        core::ptr::write_bytes(h as *mut ApaHeader as *mut u8, 0, 1024);
        h.magic = APA_MAGIC;
        h.start = start;
        h.next = next;
        h.prev = prev;
        h.length = length;
        h.typ = params.typ;
        h.flags = params.flags;
        h.modver = APA_MODVER;
        h.id.copy_from_slice(&params.id);
        if params.flags & APA_FLAG_SUB != 0 {
            h.main = params.main;
            h.number = params.number;
        } else if !(h.id[0] == b'_' && h.id[1] == b't' && h.id[2] == b'm' && h.id[3] == b'p' && h.id[4] == 0) {
            h.rpwd.copy_from_slice(&params.rpwd);
            h.fpwd.copy_from_slice(&params.fpwd);
        }
        apa_get_time(&mut h.created);
        (*clink).flags |= APA_CACHE_FLAG_DIRTY;
    }
    clink
}

/// `apaInsertPartition`.
pub fn apa_insert_partition(
    device: i32,
    params: &ApaParams,
    sector: u32,
    err: &mut i32,
) -> *mut ApaCache {
    let clink_this = apa_cache_get_header(device, sector, APA_IO_MODE_READ, err);
    if clink_this.is_null() {
        return core::ptr::null_mut();
    }
    while unsafe { (*(*clink_this).header).length } != params.size {
        let (this_start, this_next, _this_prev) = unsafe {
            (
                (*(*clink_this).header).start,
                (*(*clink_this).header).next,
                (*(*clink_this).header).prev,
            )
        };
        let clink_next = apa_cache_get_header(device, this_next, APA_IO_MODE_READ, err);
        if clink_next.is_null() {
            apa_cache_free(clink_this);
            return core::ptr::null_mut();
        }
        unsafe { (*(*clink_this).header).length >>= 1 };
        let new_len = unsafe { (*(*clink_this).header).length };
        let clink_empty = apa_remove_partition(
            device,
            this_start + new_len,
            this_next,
            this_start,
            new_len,
        );
        // Upstream dereferences clink_empty unconditionally; fall
        // back to the computed empty-block start if allocation failed.
        let empty_start = if clink_empty.is_null() {
            this_start + new_len
        } else {
            unsafe { (*(*clink_empty).header).start }
        };
        unsafe {
            (*(*clink_this).header).next = empty_start;
            (*clink_this).flags |= APA_CACHE_FLAG_DIRTY;
            (*(*clink_next).header).prev = empty_start;
            (*clink_next).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device);
        apa_cache_free(clink_empty);
        apa_cache_free(clink_next);
    }
    let (s, n, p) = unsafe {
        (
            (*(*clink_this).header).start,
            (*(*clink_this).header).next,
            (*(*clink_this).header).prev,
        )
    };
    apa_cache_free(clink_this);
    let filled = apa_fill_header(device, params, s, n, p, params.size, err);
    apa_cache_flush_all_dirty(device);
    filled
}

/// `apaFindPartition`.
pub fn apa_find_partition(device: i32, id: *const u8, err: &mut i32) -> *mut ApaCache {
    let mut clink = apa_cache_get_header(device, 0, APA_IO_MODE_READ, err);
    while !clink.is_null() {
        let (flags, hid) = unsafe { ((*(*clink).header).flags, (*(*clink).header).id.as_ptr()) };
        if flags & APA_FLAG_SUB == 0 {
            let mut eq = true;
            let mut i = 0;
            while i < APA_IDMAX {
                if unsafe { *hid.add(i) } != unsafe { *id.add(i) } {
                    eq = false;
                    break;
                }
                i += 1;
            }
            if eq {
                return clink;
            }
        }
        clink = apa_get_next_header(clink, err);
    }
    if *err == 0 {
        *err = -ENOENT;
    } else {
        *err = 0;
    }
    core::ptr::null_mut()
}

/// `apaAddEmptyBlock`.
pub fn apa_add_empty_block(header: &ApaHeader, empty_blocks: &mut [u32; 32]) {
    if header.typ == APA_TYPE_FREE {
        let mut i = 0u32;
        while i < 32 {
            if header.length == (1u32 << i) {
                if empty_blocks[i as usize] == APA_TYPE_FREE as u32 {
                    empty_blocks[i as usize] = header.start;
                }
                return;
            }
            i += 1;
        }
    }
}

/// `apaRemovePartition`.
pub fn apa_remove_partition(
    device: i32,
    start: u32,
    next: u32,
    prev: u32,
    length: u32,
) -> *mut ApaCache {
    let mut err: i32 = 0;
    let clink = apa_cache_get_header(device, start, APA_IO_MODE_WRITE, &mut err);
    if clink.is_null() {
        return core::ptr::null_mut();
    }
    unsafe {
        let h = &mut *(*clink).header;
        core::ptr::write_bytes(h as *mut ApaHeader as *mut u8, 0, 1024);
        h.magic = APA_MAGIC;
        h.start = start;
        h.next = next;
        h.prev = prev;
        h.length = length;
        let id = b"__empty\0";
        h.id[..id.len()].copy_from_slice(id);
        apa_get_time(&mut h.created);
        (*clink).flags |= APA_CACHE_FLAG_DIRTY;
    }
    clink
}

/// `apaMakeEmpty`.
pub fn apa_make_empty(clink: *mut ApaCache) {
    unsafe {
        let h = &mut *(*clink).header;
        let (s, n, p, l) = (h.start, h.next, h.prev, h.length);
        core::ptr::write_bytes(h as *mut ApaHeader as *mut u8, 0, 1024);
        h.magic = APA_MAGIC;
        h.start = s;
        h.next = n;
        h.prev = p;
        h.length = l;
        apa_get_time(&mut h.created);
        let id = b"__empty\0";
        h.id[..id.len()].copy_from_slice(id);
        (*clink).flags |= APA_CACHE_FLAG_DIRTY;
    }
}

/// `apaDeleteFixPrev` (hdck coalescing walk to the previous side).
pub fn apa_delete_fix_prev(mut clink: *mut ApaCache, err: &mut i32) -> *mut ApaCache {
    let device = unsafe { (*clink).device } as u32;
    let (mut length, saved_next, saved_length) = unsafe {
        (
            (*(*clink).header).length,
            (*(*clink).header).next,
            (*(*clink).header).length,
        )
    };
    const MAXSIZE: u32 = 0x1fffff;
    let mut header_start = unsafe { (*(*clink).header).start };
    loop {
        if header_start == 0 {
            break;
        }
        let prev_sector = unsafe { (*(*clink).header).prev };
        let clink2 = apa_cache_get_header(device as i32, prev_sector, APA_IO_MODE_READ, err);
        if clink2.is_null() {
            apa_cache_free(clink);
            return core::ptr::null_mut();
        }
        let (h_start, h_len, h_type, h_prev) = unsafe {
            (
                (*(*clink2).header).start,
                (*(*clink2).header).length,
                (*(*clink2).header).typ,
                (*(*clink2).header).prev,
            )
        };
        let _ = h_prev;
        let tmp = h_len.wrapping_add(length);
        if tmp > MAXSIZE || h_type != 0 || h_start.wrapping_rem(tmp) != 0 || tmp & (tmp.wrapping_sub(1)) != 0 {
            apa_cache_free(clink2);
            break;
        }
        length = tmp;
        apa_cache_free(clink);
        clink = clink2;
        header_start = h_start;
    }
    if length != saved_length {
        let clink2 = apa_cache_get_header(device as i32, saved_next, APA_IO_MODE_READ, err);
        if clink2.is_null() {
            apa_cache_free(clink);
            return core::ptr::null_mut();
        }
        unsafe {
            (*(*clink).header).length = length;
            (*(*clink).header).next = (*(*clink).header).start + length;
            (*(*clink2).header).prev = (*(*clink).header).start;
            (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
            (*clink).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device as i32);
        apa_cache_free(clink2);
    }
    clink
}

/// `apaDeleteFixNext` (coalescing walk to the next side).
pub fn apa_delete_fix_next(clink: *mut ApaCache, err: &mut i32) -> *mut ApaCache {
    let device = unsafe { (*clink).device } as u32;
    let (mut length, saved_length, mut lnext) = unsafe {
        (
            (*(*clink).header).length,
            (*(*clink).header).length,
            (*(*clink).header).next,
        )
    };
    const MAXSIZE: u32 = 0x1fffff;
    while lnext != 0 {
        let clink1 = apa_cache_get_header(device as i32, lnext, APA_IO_MODE_READ, err);
        if clink1.is_null() {
            apa_cache_free(clink);
            return core::ptr::null_mut();
        }
        let (h_len, h_type, h_next) = unsafe {
            (
                (*(*clink1).header).length,
                (*(*clink1).header).typ,
                (*(*clink1).header).next,
            )
        };
        let tmp = h_len.wrapping_add(length);
        if tmp > MAXSIZE || h_type != 0 {
            apa_cache_free(clink1);
            break;
        }
        if unsafe { (*(*clink).header).start }.wrapping_rem(tmp) != 0 || tmp & (tmp.wrapping_sub(1)) != 0 {
            apa_cache_free(clink1);
            break;
        }
        length = tmp;
        apa_cache_free(clink1);
        lnext = h_next;
    }
    if length != saved_length {
        let clink2 = apa_cache_get_header(device as i32, lnext, APA_IO_MODE_READ, err);
        if clink2.is_null() {
            apa_cache_free(clink);
            return core::ptr::null_mut();
        }
        unsafe {
            (*(*clink).header).length = length;
            (*(*clink).header).next = lnext;
        }
        apa_make_empty(clink);
        unsafe {
            (*(*clink2).header).prev = (*(*clink).header).start;
            (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device as i32);
        apa_cache_free(clink2);
    }
    clink
}

/// `apaDelete`.
pub fn apa_delete(mut clink: *mut ApaCache) -> i32 {
    let mut rv: i32 = 0;
    let device = unsafe { (*clink).device };
    let start = unsafe { (*(*clink).header).start };
    if start == 0 {
        apa_cache_free(clink);
        return -EACCES;
    }
    if unsafe { (*(*clink).header).next } == 0 {
        let clink_mbr = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut rv);
        if clink_mbr.is_null() {
            apa_cache_free(clink);
            return rv;
        }
        loop {
            // Upstream reads device/prev after freeing (pool retains
            // the contents); snapshot them here instead.
            let (dev_snap, prev_snap) = unsafe {
                ((*clink).device, (*(*clink).header).prev)
            };
            apa_cache_free(clink);
            let next_clink = apa_cache_get_header(dev_snap, prev_snap, APA_IO_MODE_READ, &mut rv);
            if next_clink.is_null() {
                // Upstream leaks clink_mbr on this path; freed here.
                apa_cache_free(clink_mbr);
                return 0;
            }
            clink = next_clink;
            let cstart = unsafe { (*(*clink).header).start };
            unsafe {
                (*(*clink).header).next = 0;
                (*clink).flags |= APA_CACHE_FLAG_DIRTY;
                (*(*clink_mbr).header).prev = cstart;
                (*clink_mbr).flags |= APA_CACHE_FLAG_DIRTY;
            }
            apa_cache_flush_all_dirty(device);
            // do-while condition upstream: while the new clink is a
            // free block, keep absorbing predecessors.
            if unsafe { (*(*clink).header).typ } != 0 {
                break;
            }
        }
        apa_cache_free(clink_mbr);
    } else {
        let length = unsafe { (*(*clink).header).length };
        for _ in 0..2 {
            let c1 = apa_delete_fix_prev(clink, &mut rv);
            if c1.is_null() {
                return 0;
            }
            clink = c1;
            let c2 = apa_delete_fix_next(clink, &mut rv);
            if c2.is_null() {
                return 0;
            }
            clink = c2;
        }
        if unsafe { (*(*clink).header).start } == start
            && unsafe { (*(*clink).header).length } == length
        {
            apa_make_empty(clink);
            apa_cache_flush_all_dirty(unsafe { (*clink).device });
        }
    }
    apa_cache_free(clink);
    rv
}

/// `apaCheckSum` (non-GPT build: fullcheck ignored).
pub fn apa_check_sum(header: *const ApaHeader) -> i32 {
    let words = header as *const u32;
    let mut sum: u32 = 0;
    let mut i = 1;
    while i < HEADER_WORDS {
        sum = sum.wrapping_add(unsafe { *words.add(i) });
        i += 1;
    }
    sum as i32
}

/// `apaReadHeader`.
pub fn apa_read_header(device: i32, header: &mut ApaHeader, lba: u32) -> i32 {
    if blkio_dma_transfer(device, header as *mut ApaHeader as *mut core::ffi::c_void, lba, 2, BLKIO_DIR_READ) != 0 {
        return -EIO;
    }
    if header.magic != APA_MAGIC {
        return -EIO;
    }
    if apa_check_sum(header) as u32 != header.checksum {
        return -EIO;
    }
    if lba == APA_SECTOR_MBR {
        let magic = mbr_magic_str();
        let mut eq = true;
        let mut i = 0;
        while i < 32 {
            if header.mbr.magic[i] != unsafe { *magic.add(i) } {
                eq = false;
                break;
            }
            i += 1;
        }
        if eq {
            return 0;
        }
        unsafe {
            Kprintf(b"hdck: error: invalid partition table or version newer than I know.\n\0".as_ptr());
        }
        return -EIO;
    }
    0
}

/// `apaWriteHeader`.
pub fn apa_write_header(device: i32, header: &mut ApaHeader, lba: u32) -> i32 {
    if blkio_dma_transfer(device, header as *mut ApaHeader as *mut core::ffi::c_void, lba, 2, BLKIO_DIR_WRITE) != 0 {
        return -EIO;
    }
    0
}

/// `apaGetFormat`: returns 1 when the drive looks APA-formatted.
pub fn apa_get_format(device: i32, format: &mut i32) -> i32 {
    let clink = apa_cache_alloc();
    if clink.is_null() {
        return 0;
    }
    *format = 0;
    let mut rv: i32 = 0;
    let hdr = unsafe { &mut *(*clink).header };
    if apa_read_header(device, hdr, 0) == 0 {
        *format = hdr.mbr.version as i32;
        if blkio_dma_transfer(
            device,
            hdr as *mut ApaHeader as *mut core::ffi::c_void,
            APA_SECTOR_SECTOR_ERROR,
            2,
            BLKIO_DIR_READ,
        ) != 0
        {
            rv = -EIO;
        }
        if rv == 0 {
            let words = hdr as *const ApaHeader as *const u32;
            let mut i = 0;
            while i < 256 {
                if (i & 0x7f) != 0 && unsafe { *words.add(i) } != 0 {
                    rv = 1;
                }
                i += 1;
            }
        }
    } else {
        rv = -EIO;
    }
    apa_cache_free(clink);
    if rv == 0 { 1 } else { 0 }
}

/// `apaGetPartitionMax` (exact translation of the upstream loop).
pub fn apa_get_partition_max(total_lba: u32) -> u32 {
    let total = total_lba >> 6;
    let mut size: u32 = 1u32 << 31;
    let mut i: u32 = 31;
    while i != 0 {
        size = 1u32 << i;
        if size & total != 0 {
            break;
        }
        i -= 1;
    }
    if size < total {
        i += 1;
    }
    1u32 << i
}

/// `apaGetNextHeader`.
pub fn apa_get_next_header(clink: *mut ApaCache, err: &mut i32) -> *mut ApaCache {
    let (start, next, device) = unsafe {
        (
            (*(*clink).header).start,
            (*(*clink).header).next,
            (*clink).device,
        )
    };
    apa_cache_free(clink);
    if next == 0 {
        return core::ptr::null_mut();
    }
    let next_clink = apa_cache_get_header(device, next, APA_IO_MODE_READ, err);
    if next_clink.is_null() {
        return core::ptr::null_mut();
    }
    if start != unsafe { (*(*next_clink).header).prev } {
        unsafe {
            Kprintf(b"hdck: Warning: Invalid partition information. start != prev\n\0".as_ptr());
            (*(*next_clink).header).prev = start;
            (*next_clink).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device);
    }
    next_clink
}
