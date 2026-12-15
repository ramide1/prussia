//! PFS inode routines (`inode.c`): checksum, print, time
//! stamping, position sync and dentry-chunk fetch.

use crate::block::pfs_block_sync_pos;
use crate::cache::{inode_of, pfs_cache_free, pfs_cache_get_data, pfs_cache_used_add};
use crate::misc::pfs_get_time;
use crate::{pfs_fix_index, PfsBlockPos, PfsCache, PfsDateTime, PfsInode, PfsMount, CACHE_DIRTY, CACHE_NOTHING, CACHE_SEGD, PFS_META_SIZE};
use prussia_iop_kernel::imports::Kprintf;

const EINVAL: i32 = 22;

/// `pfsInodePrint` (debug).
#[inline(never)]
pub fn pfs_inode_print(inode: *mut PfsInode) {
    unsafe {
        Kprintf(
            b"pfs: pfsInodePrint: Checksum = 0x%lX, Magic = 0x%lX\n\0".as_ptr(),
            (*inode).checksum as i32,
            (*inode).magic as i32,
        );
        Kprintf(
            b"pfs:     Mode = 0x%X, attr = 0x%X\n\0".as_ptr(),
            (*inode).mode as i32,
            (*inode).attr as i32,
        );
        Kprintf(
            b"pfs:     size = 0x%08lX%08lX\n\0".as_ptr(),
            ((*inode).size >> 32) as i32,
            ((*inode).size & 0xFFFF_FFFF) as i32,
        );
    }
}

/// `pfsInodeCheckSum`: sum of words 1..256.
#[inline(never)]
pub fn pfs_inode_check_sum(inode: *mut PfsInode) -> u32 {
    let ptr = inode as *const u32;
    let mut sum: u32 = 0;
    let mut i = 1;
    while i < 256 {
        sum = sum.wrapping_add(unsafe { *ptr.add(i) });
        i += 1;
    }
    sum
}

/// `pfsInodeGetData`.
#[inline(never)]
pub fn pfs_inode_get_data(
    mount: *mut PfsMount,
    sub: u32,
    inode_no: u32,
    result: &mut i32,
) -> *mut PfsCache {
    let block = inode_no << unsafe { (*mount).inode_scale };
    pfs_cache_get_data(mount, sub, block, CACHE_SEGD as i32, result)
}

/// `pfsInodeSetTime`.
#[inline(never)]
pub fn pfs_inode_set_time(clink: *mut PfsCache) {
    let inode = inode_of(clink);
    let mut tm = PfsDateTime::default();
    pfs_get_time(&mut tm);
    unsafe {
        (*inode).mtime = tm;
        (*inode).ctime = tm;
        (*inode).atime = tm;
        (*clink).flags |= CACHE_DIRTY;
    }
}

/// `pfsInodeSetTimeParent`.
#[inline(never)]
pub fn pfs_inode_set_time_parent(parent: *mut PfsCache, self_ino: *mut PfsCache) {
    pfs_inode_set_time(parent);
    unsafe { (*self_ino).flags |= CACHE_DIRTY };
}

/// `pfsInodeSync`: advance `blockpos` by byte `size` across
/// segment descriptors; returns error or 0.
#[inline(never)]
pub fn pfs_inode_sync(blockpos: *mut PfsBlockPos, size: u64, used_segments: u32) -> i32 {
    let mut result: i32 = 0;
    let mut i = pfs_block_sync_pos(blockpos, size);
    while i != 0 {
        let inode = inode_of(unsafe { (*blockpos).inode });
        let seg = unsafe { (*blockpos).block_segment };
        let count = unsafe { (*inode).data[pfs_fix_index(seg) as usize].count } as u32;
        i = i.wrapping_add(unsafe { (*blockpos).block_offset });

        if i < count {
            unsafe { (*blockpos).block_offset = i };
            break;
        }

        i = i.wrapping_sub(count);

        if unsafe { (*blockpos).block_segment } + 1 == used_segments {
            unsafe { (*blockpos).block_offset = count };
            if i != 0 || unsafe { (*blockpos).byte_offset } != 0 {
                unsafe {
                    Kprintf(b"pfs: panic: fp exceeds file.\n\0".as_ptr())
                };
                return -EINVAL;
            }
        } else {
            unsafe {
                (*blockpos).block_offset = 0;
                (*blockpos).block_segment += 1;
            }
        }

        if pfs_fix_index(unsafe { (*blockpos).block_segment }) != 0 {
            continue;
        }

        let next = crate::block::pfs_block_get_next_segment(unsafe { (*blockpos).inode }, &mut result);
        if next.is_null() {
            break;
        }
        unsafe { (*blockpos).inode = next };
        i = i.wrapping_add(1);
    }
    result
}

/// `pfsGetDentriesChunk`.
#[inline(never)]
pub fn pfs_get_dentries_chunk(position: *mut PfsBlockPos, result: &mut i32) -> *mut PfsCache {
    let inode_clink = unsafe { (*position).inode };
    let inode = inode_of(inode_clink);
    let mount = unsafe { (*inode_clink).mount };
    let seg = unsafe { (*position).block_segment };
    let bi = unsafe { (*inode).data[pfs_fix_index(seg) as usize] };
    let block = ((bi.number + unsafe { (*position).block_offset }) << unsafe { (*mount).inode_scale })
        + unsafe { (*position).byte_offset } / PFS_META_SIZE as u32;
    pfs_cache_get_data(mount, bi.subpart as u32, block, CACHE_NOTHING as i32, result)
}

/// `pfsGetDentriesAtPos`.
#[inline(never)]
pub fn pfs_get_dentries_at_pos(
    clink: *mut PfsCache,
    position: u64,
    offset: &mut i32,
    result: &mut i32,
) -> *mut PfsCache {
    let mut blockpos = PfsBlockPos {
        inode: core::ptr::null_mut(),
        block_segment: 0,
        block_offset: 0,
        byte_offset: 0,
    };
    *result = crate::block::pfs_block_init_pos(clink, &mut blockpos, position);
    if *result != 0 {
        return core::ptr::null_mut();
    }
    *offset = (unsafe { blockpos.byte_offset } % PFS_META_SIZE as u32) as i32;
    let r = pfs_get_dentries_chunk(&mut blockpos, result);
    pfs_cache_free(blockpos.inode);
    let _ = pfs_cache_used_add;
    r
}
