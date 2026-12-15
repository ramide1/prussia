//! PFS block (write) routines (`blockWrite.c`): segment
//! expansion and allocation when growing a file.

use crate::bitmap::{
    pfs_bitmap_allocate_additional_zones, pfs_bitmap_search_free_zone,
};
use crate::cache::{inode_of, pfs_cache_free, pfs_cache_get_data, pfs_cache_is_full};
use crate::{pfs_fix_index, PfsBlockInfo, PfsBlockPos, PfsCache, CACHE_DIRTY, CACHE_NOLOAD, CACHE_SEGI, PFS_SEGI_MAGIC};
use prussia_iop_kernel::imports::Kprintf;

const ENOMEM: i32 = 12;

/// `pfsBlockExpandSegment`.
#[inline(never)]
pub fn pfs_block_expand_segment(clink: *mut PfsCache, blockpos: *mut PfsBlockPos, count: u32) -> i32 {
    if pfs_fix_index(unsafe { (*blockpos).block_segment }) == 0 {
        return 0;
    }
    let mount = unsafe { (*clink).mount };
    let pos_inode = inode_of(unsafe { (*blockpos).inode });
    let seg = unsafe { (*blockpos).block_segment };
    let bi_ptr = unsafe { (*pos_inode).data.as_mut_ptr().add(pfs_fix_index(seg) as usize) };
    let ret = pfs_bitmap_allocate_additional_zones(mount, bi_ptr, count);
    if ret != 0 {
        unsafe {
            (*bi_ptr).count += ret as u16;
            let inode = inode_of(clink);
            (*inode).number_blocks += ret as u32;
            (*(*blockpos).inode).flags |= CACHE_DIRTY;
            (*clink).flags |= CACHE_DIRTY;
        }
    }
    ret
}

/// `pfsBlockAllocNewSegment`.
#[inline(never)]
pub fn pfs_block_alloc_new_segment(
    clink: *mut PfsCache,
    blockpos: *mut PfsBlockPos,
    blocks_in: u32,
) -> i32 {
    let mount = unsafe { (*clink).mount };
    let mut blocks = blocks_in;
    let old_blocks = blocks;
    if pfs_cache_is_full() != 0 {
        return -ENOMEM;
    }

    let clink_inode = inode_of(clink);
    if pfs_fix_index(unsafe { (*clink_inode).number_data }) == 0 {
        // Create an indirect segment descriptor inode.
        let pos_inode = inode_of(unsafe { (*blockpos).inode });
        let seg = unsafe { (*blockpos).block_segment };
        let bi2 = unsafe { (*pos_inode).data[pfs_fix_index(seg) as usize] };
        let mut bi = PfsBlockInfo {
            number: bi2.number.wrapping_add(bi2.count as u32),
            subpart: bi2.subpart,
            count: 1,
        };
        let mut result = pfs_bitmap_search_free_zone(mount, &mut bi, unsafe {
            (*clink_inode).number_blocks
        });
        if result < 0 {
            unsafe { Kprintf(b"pfs: Error: Couldnt allocate zone! (1)\n\0".as_ptr()) };
            return result;
        }
        let inode_scale = unsafe { (*mount).inode_scale };
        let mut clink2 = pfs_cache_get_data(
            mount,
            bi.subpart as u32,
            bi.number << inode_scale,
            (CACHE_SEGI | CACHE_NOLOAD) as i32,
            &mut result,
        );
        if clink2.is_null() {
            return result;
        }
        unsafe {
            let in2 = inode_of(clink2);
            core::ptr::write_bytes(in2 as *mut u8, 0, 1024);
            (*in2).magic = PFS_SEGI_MAGIC;
            let cin = inode_of(clink);
            (*in2).inode_block = (*cin).inode_block;
            (*in2).last_segment = (*pos_inode).data[0];
            (*in2).data[0] = bi;
            (*clink2).flags |= CACHE_DIRTY;
            (*cin).number_blocks += bi.count as u32;
            (*cin).number_data += 1;
            (*cin).last_segment = bi;
            (*cin).number_segdesg += 1;
            (*clink).flags |= CACHE_DIRTY;
            (*blockpos).block_segment += 1;
            (*blockpos).block_offset = 0;
            (*pos_inode).next_segment = bi;
            (*(*blockpos).inode).flags |= CACHE_DIRTY;
        }
        pfs_cache_free(unsafe { (*blockpos).inode });
        unsafe { (*blockpos).inode = clink2 };
        let _ = &mut clink2;
    }

    let pos_inode = inode_of(unsafe { (*blockpos).inode });
    let seg = unsafe { (*blockpos).block_segment };
    let bi2 = unsafe { (*pos_inode).data[pfs_fix_index(seg) as usize] };
    let mut bi = PfsBlockInfo {
        number: bi2.number.wrapping_add(bi2.count as u32),
        subpart: bi2.subpart,
        count: blocks as u16,
    };
    let number_blocks = unsafe { (*inode_of(clink)).number_blocks };
    let mut result = pfs_bitmap_search_free_zone(mount, &mut bi, number_blocks);
    if result < 0 {
        unsafe { Kprintf(b"pfs: Error: Couldnt allocate zone! (2)\n\0".as_ptr()) };
        return result;
    }
    unsafe {
        let cin = inode_of(clink);
        (*cin).number_blocks += bi.count as u32;
        (*cin).number_data += 1;
        (*clink).flags |= CACHE_DIRTY;
        (*blockpos).block_offset = 0;
        (*blockpos).block_segment += 1;
        let i = pfs_fix_index((*cin).number_data - 1) as usize;
        let pin = inode_of((*blockpos).inode);
        (*pin).data[i] = bi;
        (*(*blockpos).inode).flags |= CACHE_DIRTY;
    }
    blocks = blocks.wrapping_sub(bi.count as u32);
    if blocks != 0 {
        let extra = pfs_block_expand_segment(clink, blockpos, blocks);
        blocks = blocks.wrapping_sub(extra as u32);
    }
    (old_blocks.wrapping_sub(blocks)) as i32
}

/// `pfsBlockGetCurrent`.
#[inline(never)]
pub fn pfs_block_get_current(blockpos: *mut PfsBlockPos) -> *mut PfsBlockInfo {
    let inode = inode_of(unsafe { (*blockpos).inode });
    let seg = unsafe { (*blockpos).block_segment };
    unsafe { (*inode).data.as_mut_ptr().add(pfs_fix_index(seg) as usize) }
}

/// `pfsBlockGetLastSegmentDescriptorInode` (flags 16/32 are
/// the upstream raw SEGD/SEGI type values).
#[inline(never)]
pub fn pfs_block_get_last_segment_descriptor_inode(
    clink: *mut PfsCache,
    result: &mut i32,
) -> *mut PfsCache {
    let inode = inode_of(clink);
    let mount = unsafe { (*clink).mount };
    let inode_scale = unsafe { (*mount).inode_scale };
    let last = unsafe { (*inode).last_segment };
    let same = last.subpart == unsafe { (*inode).inode_block.subpart }
        && last.number == unsafe { (*inode).inode_block.number };
    let flags: i32 = if same { 16 } else { 32 };
    pfs_cache_get_data(mount, last.subpart as u32, last.number << inode_scale, flags, result)
}
