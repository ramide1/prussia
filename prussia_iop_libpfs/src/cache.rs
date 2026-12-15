//! PFS metadata cache (`cache.c`): doubly-linked buffer pool
//! with journalled dirty flush.
//!
//! Deviation: on allocation failure `pfs_cache_init` frees the
//! data block (upstream leaks it); observable only on ENOMEM.
//! The disk-error stat block (`setPartitionError` +
//! `WRITE_ERROR` flag + `lastError`) is always compiled in:
//! upstream `fsck` builds it out via `PFS_NO_WRITE_ERROR_STAT`
//! while `fssk`/`pfs` builds keep it; the shared rlib follows
//! the `fssk` semantics (documented deviation for `fsck`).

use crate::journal::{pfs_journal_reset, pfs_journal_write};
use crate::misc::{pfs_alloc_mem, pfs_free_mem, pfs_fsck_stat};
use crate::{
    PfsCache, PfsMount, CACHE_DIRTY, CACHE_MASKSTATUS, CACHE_MASKTYPE, CACHE_NOLOAD,
    FSCK_STAT_WRITE_ERROR, IO_MODE_READ, MODE_SET_FLAG, PFS_BLOCK_SCALE,
};
use core::ffi::c_void;
use prussia_iop_kernel::imports::Kprintf;

const ENOMEM: i32 = 12;
const EINVAL: i32 = 22;
const EIO: i32 = 5;

static mut CACHE_BUF: *mut PfsCache = core::ptr::null_mut();
static mut CACHE_NUM: u32 = 0;

#[inline(never)]
pub fn cache_buf() -> *mut PfsCache {
    core::hint::black_box(unsafe { *core::ptr::addr_of!(CACHE_BUF) })
}

#[inline(never)]
pub fn cache_num() -> u32 {
    unsafe { *core::ptr::addr_of!(CACHE_NUM) }
}

/// `pfsCacheFree`.
#[inline(never)]
pub fn pfs_cache_free(clink: *mut PfsCache) {
    if clink.is_null() {
        unsafe { Kprintf(b"pfs: Warning: NULL buffer returned\n\0".as_ptr()) };
        return;
    }
    if unsafe { (*clink).nused } == 0 {
        unsafe { Kprintf(b"pfs: Error: Unused cache returned\n\0".as_ptr()) };
        return;
    }
    unsafe { (*clink).nused -= 1 };
    if !unsafe { (*clink).mount }.is_null() {
        if unsafe { (*clink).nused } != 0 {
            return;
        }
        let buf = cache_buf();
        let prev = unsafe { (*buf).prev };
        pfs_cache_link(prev, clink);
        return;
    }
    if unsafe { (*clink).nused } != 0 {
        unsafe { Kprintf(b"pfs: Warning: Invalidated buffer is in use\n\0".as_ptr()) };
        return;
    }
    let buf = cache_buf();
    pfs_cache_link(buf, clink);
}

/// `pfsCacheLink`: insert `cnew` after `clink`.
#[inline(never)]
pub fn pfs_cache_link(clink: *mut PfsCache, cnew: *mut PfsCache) {
    unsafe {
        (*cnew).prev = clink;
        (*cnew).next = (*clink).next;
        (*(*clink).next).prev = cnew;
        (*clink).next = cnew;
    }
}

/// `pfsCacheUnLink`.
#[inline(never)]
pub fn pfs_cache_unlink(clink: *mut PfsCache) -> *mut PfsCache {
    unsafe {
        (*(*clink).prev).next = (*clink).next;
        (*(*clink).next).prev = (*clink).prev;
    }
    clink
}

/// `pfsCacheUsedAdd`: bump the use count, return the slot.
#[inline(never)]
pub fn pfs_cache_used_add(clink: *mut PfsCache) -> *mut PfsCache {
    unsafe { (*clink).nused += 1 };
    clink
}

/// Inode view shortcut used across modules.
#[inline(never)]
pub fn inode_of(clink: *mut PfsCache) -> *mut crate::PfsInode {
    unsafe { (*clink).inode() }
}

/// `pfsCacheTransfer` (mode 0 = read through, 1 = write).
#[inline(never)]
pub fn pfs_cache_transfer(clink: *mut PfsCache, mode: i32) -> i32 {
    let mount = unsafe { (*clink).mount };
    let mut err: i32 = 0;
    if unsafe { (*mount).last_error } == 0 {
        let dev = unsafe { (*(*mount).block_dev).transfer };
        err = unsafe {
            dev(
                (*mount).fd,
                (*clink).data as *mut c_void,
                (*clink).sub,
                (*clink).block << PFS_BLOCK_SCALE,
                1 << PFS_BLOCK_SCALE,
                mode as u32,
            )
        };
        if err == 0 && mode == IO_MODE_READ as i32 {
            let flags = unsafe { (*clink).flags };
            let inode = inode_of(clink);
            if flags & crate::CACHE_SEGD != 0 && unsafe { (*inode).magic } != crate::PFS_SEGD_MAGIC {
                err = -EIO;
            }
            if flags & crate::CACHE_SEGI != 0 && unsafe { (*inode).magic } != crate::PFS_SEGI_MAGIC {
                err = -EIO;
            }
            if flags & (crate::CACHE_SEGD | crate::CACHE_SEGI) != 0 {
                if unsafe { (*inode).checksum }
                    != crate::inode::pfs_inode_check_sum(inode) as u32
                {
                    err = -EIO;
                }
            }
        }
        if err != 0 {
            unsafe {
                Kprintf(
                    b"pfs: Error: Disk error partition %ld, block %ld, err %d\n\0".as_ptr(),
                    (*clink).sub as i32,
                    (*clink).block as i32,
                    err,
                );
                let dev = (*mount).block_dev;
                ((*dev).set_partition_error)((*mount).fd);
                pfs_fsck_stat(mount, (*clink).superblock(), FSCK_STAT_WRITE_ERROR, MODE_SET_FLAG);
                (*mount).last_error = err as u32;
            }
        }
    }
    unsafe { (*clink).flags &= !CACHE_DIRTY };
    unsafe { (*mount).last_error as i32 }
}

/// `pfsCacheFlushAllDirty`: journal, flush, then reset the log.
#[inline(never)]
pub fn pfs_cache_flush_all_dirty(mount: *mut PfsMount) {
    let buf = cache_buf();
    let num = cache_num();
    let mut found = false;
    let mut i = 1;
    while i < num + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).mount } == mount && unsafe { (*c).flags } & CACHE_DIRTY != 0 {
            found = true;
        }
        i += 1;
    }
    if found {
        pfs_journal_write(mount, unsafe { buf.add(1) }, num);
        let mut i = 1;
        while i < num + 1 {
            let c = unsafe { buf.add(i as usize) };
            if unsafe { (*c).mount } == mount && unsafe { (*c).flags } & CACHE_DIRTY != 0 {
                pfs_cache_transfer(c, 1);
            }
            i += 1;
        }
    }
    let _ = pfs_journal_reset(mount);
}

/// `pfsCacheAlloc`.
#[inline(never)]
pub fn pfs_cache_alloc(
    mount: *mut PfsMount,
    sub: u32,
    block: u32,
    flags: i32,
    result: &mut i32,
) -> *mut PfsCache {
    let buf = cache_buf();
    if unsafe { (*buf).prev } == buf && unsafe { (*(*buf).prev).next } == unsafe { (*buf).prev } {
        unsafe { Kprintf(b"pfs: Error: Free buffer list is empty\n\0".as_ptr()) };
        *result = -ENOMEM;
        return core::ptr::null_mut();
    }
    let allocated = unsafe { (*buf).next };
    if allocated.is_null() {
        unsafe { Kprintf(b"pfs: Panic: Null pointer allocated\n\0".as_ptr()) };
        return core::ptr::null_mut();
    }
    let alloc_mount = unsafe { (*allocated).mount };
    if !alloc_mount.is_null() && unsafe { (*allocated).flags } & CACHE_DIRTY != 0 {
        pfs_cache_flush_all_dirty(alloc_mount);
    }
    unsafe {
        (*allocated).flags = (flags as u16) & CACHE_MASKTYPE;
        (*allocated).mount = mount;
        (*allocated).sub = sub;
        (*allocated).block = block;
        (*allocated).nused = 1;
    }
    pfs_cache_unlink(allocated)
}

/// `pfsCacheGetData` (flags 0 = read through; `CACHE_NOLOAD`
/// allocates without reading).
#[inline(never)]
pub fn pfs_cache_get_data(
    mount: *mut PfsMount,
    sub: u32,
    block: u32,
    flags: i32,
    result: &mut i32,
) -> *mut PfsCache {
    *result = 0;
    let buf = cache_buf();
    let num = cache_num();
    let mut i = 1;
    while i < num + 1 {
        let c = unsafe { buf.add(i as usize) };
        if !unsafe { (*c).mount }.is_null()
            && unsafe { (*c).mount } == mount
            && unsafe { (*c).block } == block
            && unsafe { (*c).sub } == sub
        {
            unsafe {
                (*c).flags &= CACHE_MASKSTATUS;
                (*c).flags |= (flags as u16) & CACHE_MASKTYPE;
                if (*c).nused == 0 {
                    pfs_cache_unlink(c);
                }
                (*c).nused += 1;
            }
            return c;
        }
        i += 1;
    }

    let clink = pfs_cache_alloc(mount, sub, block, flags, result);
    if !clink.is_null() {
        if flags & CACHE_NOLOAD as i32 != 0 {
            return clink;
        }
        *result = pfs_cache_transfer(clink, IO_MODE_READ as i32);
        if *result >= 0 {
            return clink;
        }
        unsafe { (*clink).mount = core::ptr::null_mut() };
        pfs_cache_free(clink);
    }
    core::ptr::null_mut()
}

/// `pfsCacheAllocClean` (slot without a mount; for format/
/// superblock staging buffers).
#[inline(never)]
pub fn pfs_cache_alloc_clean(result: &mut i32) -> *mut PfsCache {
    *result = 0;
    pfs_cache_alloc(core::ptr::null_mut(), 0, 0, 0, result)
}

/// `pfsCacheIsFull`.
#[inline(never)]
pub fn pfs_cache_is_full() -> i32 {
    let buf = cache_buf();
    if unsafe { (*buf).prev } != buf {
        return 0;
    }
    if unsafe { (*(*buf).prev).next } == unsafe { (*buf).prev } {
        1
    } else {
        0
    }
}

/// `pfsCacheInit`.
#[inline(never)]
pub fn pfs_cache_init(num_buf: u32, buf_size: u32) -> i32 {
    if num_buf > 127 {
        unsafe {
            Kprintf(
                b"pfs: Error: Number of buffers larger than 127.\n\0".as_ptr()
            )
        };
        return -EINVAL;
    }
    let cache_data = pfs_alloc_mem((num_buf * buf_size) as i32) as *mut u8;
    if cache_data.is_null() {
        return -ENOMEM;
    }
    let buf = pfs_alloc_mem(((num_buf + 1) as usize * core::mem::size_of::<PfsCache>()) as i32)
        as *mut PfsCache;
    if buf.is_null() {
        pfs_free_mem(cache_data as *mut c_void);
        return -ENOMEM;
    }
    unsafe {
        *core::ptr::addr_of_mut!(CACHE_BUF) = buf;
        *core::ptr::addr_of_mut!(CACHE_NUM) = num_buf;
        core::ptr::write_bytes(buf, 0, (num_buf + 1) as usize);
        (*buf).next = buf;
        (*buf).prev = buf;
        let mut data_ptr = cache_data;
        let mut i = 1u32;
        while i < num_buf + 1 {
            let node = buf.add(i as usize);
            (*node).data = data_ptr;
            pfs_cache_link((*buf).prev, node);
            data_ptr = data_ptr.add(buf_size as usize);
            i += 1;
        }
    }
    0
}

/// `pfsCacheDeinit`.
#[inline(never)]
pub fn pfs_cache_deinit() -> i32 {
    let buf = cache_buf();
    if cache_num() > 1 {
        let data = unsafe { (*buf.add(1)).data };
        pfs_free_mem(data as *mut c_void);
    }
    pfs_free_mem(buf as *mut c_void);
    0
}

/// `pfsCacheClose`: flush and detach the mount from all slots.
#[inline(never)]
pub fn pfs_cache_close(mount: *mut PfsMount) {
    pfs_cache_flush_all_dirty(mount);
    let buf = cache_buf();
    let num = cache_num();
    let mut i = 1;
    while i < num + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).mount } == mount {
            unsafe { (*c).mount = core::ptr::null_mut() };
        }
        i += 1;
    }
}

/// `pfsCacheMarkClean`.
#[inline(never)]
pub fn pfs_cache_mark_clean(mount: *mut PfsMount, subpart: u32, block_start: u32, block_end: u32) {
    let buf = cache_buf();
    let num = cache_num();
    let mut i = 1;
    while i < num + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).mount } == mount && unsafe { (*c).sub } == subpart {
            let b = unsafe { (*c).block };
            if b >= block_start && b < block_end {
                unsafe { (*c).flags &= !CACHE_DIRTY };
            }
        }
        i += 1;
    }
}
