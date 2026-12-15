//! PFS block-position routines (`block.c`): segment walking
//! for read positions inside an inode.

use crate::cache::{inode_of, pfs_cache_free, pfs_cache_get_data, pfs_cache_used_add};
use crate::{pfs_fix_index, PfsBlockPos, PfsCache, CACHE_SEGI};
use prussia_iop_kernel::imports::Kprintf;

const EINVAL: i32 = 22;

/// `pfsBlockGetNextSegment`: free `clink`, fetch the inode's
/// next segment descriptor (frees the passed slot like upstream).
#[inline(never)]
pub fn pfs_block_get_next_segment(clink: *mut PfsCache, result: &mut i32) -> *mut PfsCache {
    let mount = unsafe { (*clink).mount };
    let inode_scale = unsafe { (*mount).inode_scale };
    let inode = inode_of(clink);
    let next = unsafe { (*inode).next_segment };
    pfs_cache_free(clink);
    if next.number != 0 {
        let block = next.number << inode_scale;
        return pfs_cache_get_data(mount, next.subpart as u32, block, CACHE_SEGI as i32, result);
    }
    unsafe { Kprintf(b"pfs: Error: There is no next segment descriptor\n\0".as_ptr()) };
    *result = -EINVAL;
    core::ptr::null_mut()
}

/// `pfsBlockSeekNextSegment`.
#[inline(never)]
pub fn pfs_block_seek_next_segment(clink: *mut PfsCache, blockpos: *mut PfsBlockPos) -> i32 {
    let mut result: i32 = 0;
    if unsafe { (*blockpos).byte_offset } != 0 {
        unsafe { Kprintf(b"pfs: Panic: This is a bug!\n\0".as_ptr()) };
        return -1;
    }
    let seg = unsafe { (*blockpos).block_segment };
    if pfs_fix_index(seg + 1) == 0 {
        let pos_inode = unsafe { (*blockpos).inode };
        let next_segment = pfs_block_get_next_segment(pfs_cache_used_add(pos_inode), &mut result);
        if next_segment.is_null() {
            return result;
        }
        pfs_cache_free(pos_inode);
        unsafe { (*blockpos).inode = next_segment };
        let clink_inode = inode_of(clink);
        let number_data = unsafe { (*clink_inode).number_data };
        unsafe { (*blockpos).block_segment += 1 };
        if number_data.wrapping_sub(1) == unsafe { (*blockpos).block_segment } {
            return -EINVAL;
        }
    }
    unsafe {
        (*blockpos).block_offset = 0;
        (*blockpos).block_segment += 1;
    }
    result
}

/// `pfsBlockSyncPos`: fold byte `size` into zones, return whole zones.
#[inline(never)]
pub fn pfs_block_sync_pos(blockpos: *mut PfsBlockPos, size: u64) -> u32 {
    let inode_clink = unsafe { (*blockpos).inode };
    let mount = unsafe { (*inode_clink).mount };
    let zsize = unsafe { (*mount).zsize } as u64;
    let mut i = (size / zsize) as u32;
    unsafe {
        (*blockpos).byte_offset = ((*blockpos).byte_offset as u64 + size % zsize) as u32;
        if (*blockpos).byte_offset as u64 >= zsize {
            (*blockpos).byte_offset -= zsize as u32;
            i += 1;
        }
    }
    i
}

/// `pfsBlockInitPos`.
#[inline(never)]
pub fn pfs_block_init_pos(clink: *mut PfsCache, blockpos: *mut PfsBlockPos, position: u64) -> i32 {
    unsafe {
        (*blockpos).inode = pfs_cache_used_add(clink);
        (*blockpos).byte_offset = 0;
        let inode = inode_of(clink);
        if (*inode).size != 0 {
            (*blockpos).block_segment = 1;
            (*blockpos).block_offset = 0;
        } else {
            (*blockpos).block_segment = 0;
            (*blockpos).block_offset = 1;
        }
        let number_data = (*inode).number_data;
        crate::inode::pfs_inode_sync(blockpos, position, number_data)
    }
}
