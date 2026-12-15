//! PFS bitmap routines (`bitmap.c`): zone allocation/free
//! accounting over the per-partition bitmap chunks.

use crate::block::pfs_block_get_next_segment;
use crate::cache::{inode_of, pfs_cache_free, pfs_cache_get_data, pfs_cache_mark_clean, pfs_cache_used_add};
use crate::misc::pfs_print_bitmap;
use crate::{
    pfs_fix_index, PfsBitmapInfo, PfsBlockInfo, PfsCache, PfsMount, CACHE_BITMAP, CACHE_DIRTY,
    PFS_BLOCK_SCALE, PFS_META_SIZE,
};
use prussia_iop_kernel::imports::Kprintf;

const EIO: i32 = 5;
const ENOSPC: i32 = 28;

/// Bits per bitmap chunk (1024 bytes).
pub const BITS_PER_CHUNK: u32 = 8192;

const BITMAP_ALLOC: u32 = 0;
const BITMAP_FREE: u32 = 1;

/// `pfsBitmapSetupInfo`.
#[inline(never)]
pub fn pfs_bitmap_setup_info(mount: *mut PfsMount, info: *mut PfsBitmapInfo, subpart: u32, number: u32) {
    let dev = unsafe { (*mount).block_dev };
    let size = unsafe { ((*dev).get_size)((*mount).fd, subpart) } >> unsafe { (*mount).sector_scale };
    unsafe {
        (*info).chunk = number / BITS_PER_CHUNK;
        (*info).bit = number & 31;
        (*info).index = (number % BITS_PER_CHUNK) / 32;
        (*info).partition_chunks = size / BITS_PER_CHUNK;
        (*info).partition_remainder = size % BITS_PER_CHUNK;
    }
}

#[inline(never)]
fn bitmap_sector(mount: *mut PfsMount, subpart: u32, chunk: u32) -> u32 {
    let mut sector = (1u32 << unsafe { (*mount).inode_scale }).wrapping_add(chunk);
    if subpart == 0 {
        sector = sector.wrapping_add(0x2000 >> PFS_BLOCK_SCALE);
    }
    sector
}

/// `pfsBitmapAllocFree`.
#[inline(never)]
pub fn pfs_bitmap_alloc_free(
    mut clink: *mut PfsCache,
    operation: u32,
    subpart: u32,
    mut chunk: u32,
    mut index: u32,
    mut bit: u32,
    mut count: u32,
) {
    let mut result: i32 = 0;
    while !clink.is_null() {
        let mount = unsafe { (*clink).mount };
        let data = unsafe { (*clink).data };
        let end_word = unsafe { data.add(PFS_META_SIZE) } as *mut u32;
        let mut word = unsafe { (data as *mut u32).add(index as usize) };
        while word < end_word && count != 0 {
            let mut b = bit;
            while b < 32 && count != 0 {
                let mask = 1u32 << b;
                if operation == BITMAP_ALLOC {
                    if unsafe { *word } & mask != 0 {
                        unsafe { Kprintf(b"pfs: Error: Tried to allocate used block!\n\0".as_ptr()) };
                    }
                    unsafe { *word |= mask };
                } else {
                    if unsafe { *word } & mask == 0 {
                        unsafe { Kprintf(b"pfs: Error: Tried to free unused block!\n\0".as_ptr()) };
                    }
                    unsafe { *word &= !mask };
                }
                b += 1;
                count -= 1;
            }
            word = unsafe { word.add(1) };
            bit = 0;
        }
        index = 0;
        unsafe { (*clink).flags |= CACHE_DIRTY };
        pfs_cache_free(clink);
        if count == 0 {
            break;
        }
        chunk += 1;
        let sector = bitmap_sector(mount, subpart, chunk);
        clink = pfs_cache_get_data(mount, subpart, sector, CACHE_BITMAP as i32, &mut result);
    }
    let _ = EIO;
}

/// `pfsBitmapAllocateAdditionalZones`.
#[inline(never)]
pub fn pfs_bitmap_allocate_additional_zones(mount: *mut PfsMount, bi: *mut PfsBlockInfo, count_in: u32) -> i32 {
    let mut count = count_in;
    let mut info = PfsBitmapInfo::default();
    let (bi_number, bi_count, bi_subpart) = unsafe { ((*bi).number, (*bi).count, (*bi).subpart) };
    pfs_bitmap_setup_info(mount, &mut info, bi_subpart as u32, bi_number.wrapping_add(bi_count as u32));
    if (u16::MAX as u32).wrapping_sub(bi_count as u32) < count {
        count = (u16::MAX as u32).wrapping_sub(bi_count as u32);
    }
    let mut res: i32 = 0;
    let mut exit_loop = false;
    while !exit_loop
        && (((info.partition_remainder == 0) && (info.chunk < info.partition_chunks))
            || ((info.partition_remainder != 0) && (info.chunk < info.partition_chunks + 1)))
        && count != 0
    {
        let sector = bitmap_sector(mount, bi_subpart as u32, info.chunk);
        let mut result: i32 = 0;
        let c = pfs_cache_get_data(mount, bi_subpart as u32, sector, CACHE_BITMAP as i32, &mut result);
        if c.is_null() {
            break;
        }
        let bitmap_max = if info.chunk == info.partition_chunks {
            info.partition_remainder / 8
        } else {
            PFS_META_SIZE as u32
        };
        let data = unsafe { (*c).data };
        let end_word = unsafe { data.add(bitmap_max as usize) } as *mut u32;
        let mut word = unsafe { (data as *mut u32).add(info.index as usize) };
        while word < end_word && count != 0 {
            while info.bit < 32 && count != 0 {
                if unsafe { *word } & (1u32 << info.bit) != 0 {
                    pfs_cache_free(c);
                    exit_loop = true;
                    break;
                }
                res += 1;
                unsafe {
                    *word |= 1u32 << info.bit;
                    (*c).flags |= CACHE_DIRTY;
                }
                info.bit += 1;
                count -= 1;
            }
            if exit_loop {
                break;
            }
            word = unsafe { word.add(1) };
            info.bit = 0;
        }
        if exit_loop {
            break;
        }
        pfs_cache_free(c);
        info.index = 0;
        info.chunk += 1;
    }
    unsafe {
        (*mount).free_zone[bi_subpart as usize] -= res as u32;
        (*mount).zfree -= res as u32;
    }
    res
}

/// `pfsBitmapAllocZones`.
#[inline(never)]
pub fn pfs_bitmap_alloc_zones(mount: *mut PfsMount, bi: *mut PfsBlockInfo, amount: u32) -> i32 {
    let mut info = PfsBitmapInfo::default();
    let bi_subpart = unsafe { (*bi).subpart } as u32;
    let bi_number0 = unsafe { (*bi).number };
    pfs_bitmap_setup_info(mount, &mut info, bi_subpart, bi_number0);
    let mut start_bit: u32 = 0;
    let mut start_pos: u32 = 0;
    let mut start_chunk: u32 = 0;
    let mut count: u32 = 0;
    while ((info.partition_remainder == 0 && info.chunk < info.partition_chunks)
        || (info.partition_remainder != 0 && info.chunk < info.partition_chunks + 1))
    {
        let sector = bitmap_sector(mount, bi_subpart, info.chunk);
        let mut result: i32 = 0;
        let mut bitmap = pfs_cache_get_data(mount, bi_subpart, sector, CACHE_BITMAP as i32, &mut result);
        if bitmap.is_null() {
            return 0;
        }
        let bitmap_max = if info.chunk == info.partition_chunks {
            info.partition_remainder / 8
        } else {
            PFS_META_SIZE as u32
        };
        let data = unsafe { (*bitmap).data };
        let end_word = unsafe { data.add(bitmap_max as usize) } as *mut u32;
        let base_word = data as *mut u32;
        let mut word = unsafe { base_word.add(info.index as usize) };
        while word < end_word {
            let mut i = info.bit;
            while i < 32 {
                if unsafe { *word } >> i & 1 == 0 {
                    if count == 0 {
                        start_bit = i;
                        start_chunk = info.chunk;
                        start_pos = unsafe { word.offset_from(base_word) } as u32;
                    }
                    count += 1;
                    if count == amount {
                        unsafe {
                            (*bi).number =
                                start_pos.wrapping_mul(32).wrapping_add(start_chunk.wrapping_mul(BITS_PER_CHUNK)).wrapping_add(start_bit);
                            if count < (*bi).count as u32 {
                                (*bi).count = count as u16;
                            }
                        }
                        let expect_block =
                            start_chunk.wrapping_add(1u32 << unsafe { (*mount).inode_scale });
                        if unsafe { (*bitmap).block } != expect_block {
                            pfs_cache_free(bitmap);
                            let sector2 = bitmap_sector(mount, bi_subpart, start_chunk);
                            bitmap = pfs_cache_get_data(
                                mount,
                                bi_subpart,
                                sector2,
                                CACHE_BITMAP as i32,
                                &mut result,
                            );
                        }
                        let bi_count = unsafe { (*bi).count } as u32;
                        pfs_bitmap_alloc_free(
                            bitmap,
                            BITMAP_ALLOC,
                            bi_subpart,
                            start_chunk,
                            start_pos,
                            start_bit,
                            bi_count,
                        );
                        return 1;
                    }
                } else {
                    count = 0;
                }
                i += 1;
            }
            info.bit = 0;
            word = unsafe { word.add(1) };
        }
        pfs_cache_free(bitmap);
        info.index = 0;
        info.chunk += 1;
    }
    0
}

/// `pfsBitmapSearchFreeZone`.
#[inline(never)]
pub fn pfs_bitmap_search_free_zone(mount: *mut PfsMount, bi: *mut PfsBlockInfo, max_count: u32) -> i32 {
    let num_subs = unsafe { (*mount).num_subs };
    let mut num = num_subs + 1;
    let mut subpart = unsafe { (*bi).subpart } as u32;
    if subpart >= num {
        subpart = 0;
        unsafe { (*bi).subpart = 0 };
    }
    if unsafe { (*bi).number } != 0 {
        num = num_subs + 2;
    }
    let mut count = if max_count < 33 { max_count } else { 32 };
    let bi_count = unsafe { (*bi).count } as u32;
    if count < bi_count {
        count = bi_count;
    }
    let mut i = num.wrapping_sub(1);
    while i < num {
        let mut n = count;
        while n != 0 {
            let cur_sub = unsafe { (*bi).subpart } as usize;
            if unsafe { (*mount).free_zone[cur_sub] } >= n
                && pfs_bitmap_alloc_zones(mount, bi, n) != 0
            {
                let used = unsafe { (*bi).count } as u32;
                unsafe {
                    (*mount).free_zone[cur_sub] -= used;
                    (*mount).zfree -= used;
                }
                return 0;
            }
            n /= 2;
        }
        unsafe {
            (*bi).number = 0;
            (*bi).subpart += 1;
            if (*bi).subpart as u32 == num_subs + 1 {
                (*bi).subpart = 0;
            }
        }
        i += 1;
    }
    -ENOSPC
}

/// `pfsBitmapFreeBlockSegment`.
#[inline(never)]
pub fn pfs_bitmap_free_block_segment(mount: *mut PfsMount, bi: *mut PfsBlockInfo) {
    let mut info = PfsBitmapInfo::default();
    let (subpart, number, count) = unsafe {
        ((*bi).subpart as u32, (*bi).number, (*bi).count as u32)
    };
    pfs_bitmap_setup_info(mount, &mut info, subpart, number);
    let sector = bitmap_sector(mount, subpart, info.chunk);
    let mut rv: i32 = 0;
    let clink = pfs_cache_get_data(mount, subpart, sector, CACHE_BITMAP as i32, &mut rv);
    if !clink.is_null() {
        pfs_bitmap_alloc_free(clink, BITMAP_FREE, subpart, info.chunk, info.index, info.bit, count);
        unsafe {
            (*mount).free_zone[subpart as usize] += count;
            (*mount).zfree += count;
        }
    }
}

/// "Free zone" map for `pfsBitmapCalcFreeZones` (4 bits at a
/// time). Module-level static behind an accessor so the table
/// address is materialized at a single site (srxfixup pairing).
static FREE_TABLE: [u32; 16] = [4, 3, 3, 2, 3, 2, 2, 1, 3, 2, 2, 1, 2, 1, 1, 0];

#[inline(never)]
fn free_table() -> *const u32 {
    core::hint::black_box(FREE_TABLE.as_ptr())
}

/// `pfsBitmapCalcFreeZones`.
#[inline(never)]
pub fn pfs_bitmap_calc_free_zones(mount: *mut PfsMount, sub: i32) -> i32 {
    let mut info = PfsBitmapInfo::default();
    pfs_bitmap_setup_info(mount, &mut info, sub as u32, 0);
    let mut zone_free: u32 = 0;
    while ((info.partition_remainder != 0 && info.chunk < info.partition_chunks + 1)
        || (info.partition_remainder == 0 && info.chunk < info.partition_chunks))
    {
        let bitmap_size = if info.chunk == info.partition_chunks {
            info.partition_remainder / 8
        } else {
            PFS_META_SIZE as u32
        };
        let sector = bitmap_sector(mount, sub as u32, info.chunk);
        let mut result: i32 = 0;
        let clink = pfs_cache_get_data(mount, sub as u32, sector, CACHE_BITMAP as i32, &mut result);
        if !clink.is_null() {
            let data = unsafe { (*clink).data };
            let table = free_table();
            let mut i = 0u32;
            while i < bitmap_size {
                let byte = unsafe { *data.add(i as usize) };
                zone_free += unsafe { *table.add((byte & 0xF) as usize) }
                    + unsafe { *table.add((byte >> 4) as usize) };
                i += 1;
            }
            pfs_cache_free(clink);
        }
        info.chunk += 1;
    }
    zone_free as i32
}

/// `pfsBitmapShow` (debug).
#[inline(never)]
pub fn pfs_bitmap_show(mount: *mut PfsMount) {
    let num_subs = unsafe { (*mount).num_subs };
    let mut pn = 0u32;
    while pn < num_subs + 1 {
        let mut bitcnt = BITS_PER_CHUNK;
        let mut info = PfsBitmapInfo::default();
        pfs_bitmap_setup_info(mount, &mut info, pn, 0);
        while ((info.partition_remainder != 0 && info.chunk < info.partition_chunks + 1)
            || (info.partition_remainder == 0 && info.chunk < info.partition_chunks))
        {
            let sector = bitmap_sector(mount, pn, info.chunk);
            let mut result: i32 = 0;
            let clink = pfs_cache_get_data(mount, pn, sector, CACHE_BITMAP as i32, &mut result);
            if info.chunk == info.partition_chunks {
                bitcnt = info.partition_remainder;
            }
            unsafe {
                Kprintf(
                    b"pfs: Zone show: pn %ld, bn %ld, bitcnt %ld\n\0".as_ptr(),
                    pn as i32,
                    info.chunk as i32,
                    bitcnt as i32,
                );
                let data = (*clink).data as *const u32;
                let mut i = 0u32;
                while i < (1u32 << PFS_BLOCK_SCALE) && i.wrapping_mul(512) < bitcnt / 8 {
                    pfs_print_bitmap(data.add((128 * i) as usize));
                    i += 1;
                }
            }
            pfs_cache_free(clink);
            info.chunk += 1;
        }
        pn += 1;
    }
}

/// `pfsBitmapFreeInodeBlocks`.
#[inline(never)]
pub fn pfs_bitmap_free_inode_blocks(mut clink: *mut PfsCache) {
    let mount = unsafe { (*clink).mount };
    let inode = inode_of(clink);
    let number_data = unsafe { (*inode).number_data };
    clink = pfs_cache_used_add(clink);
    let mut i: u32 = 0;
    while i < number_data {
        let index = pfs_fix_index(i);
        if i != 0 && index == 0 {
            let mut err: i32 = 0;
            let next = pfs_block_get_next_segment(clink, &mut err);
            if next.is_null() {
                return;
            }
            clink = next;
        }
        let inode = inode_of(clink);
        let mut bi = unsafe { (*inode).data[index as usize] };
        pfs_bitmap_free_block_segment(mount, &mut bi);
        let inode_scale = unsafe { (*mount).inode_scale };
        let start = bi.number << inode_scale;
        let end = bi.number.wrapping_add(bi.count as u32) << inode_scale;
        pfs_cache_mark_clean(mount, bi.subpart as u32, start, end);
        i += 1;
    }
    pfs_cache_free(clink);
}
