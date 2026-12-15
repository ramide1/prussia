//! PFS directory routines (`dir.c`): dentry scan/add/remove,
//! inode fill/create, path resolution with symlink following.

use crate::bitmap::pfs_bitmap_free_inode_blocks;
use crate::cache::{
    inode_of, pfs_cache_free, pfs_cache_flush_all_dirty, pfs_cache_used_add,
};
use crate::inode::{
    pfs_get_dentries_at_pos, pfs_get_dentries_chunk, pfs_inode_get_data, pfs_inode_sync,
    pfs_inode_set_time_parent,
};
use crate::misc::pfs_get_time;
use crate::{
    pfs_fix_index, PfsBlockInfo, PfsBlockPos, PfsCache, PfsDentry, PfsMount, CACHE_DIRTY,
    FIO_MT_RDONLY, FIO_O_WRONLY, FIO_S_IFDIR, FIO_S_IFLNK, FIO_S_IFMT, PFS_META_SIZE,
};
use prussia_iop_kernel::imports::Kprintf;

const ENOENT: i32 = 2;
const EACCES: i32 = 13;
const ENOTDIR: i32 = 20;
const EROFS: i32 = 30;
const ELOOP: i32 = 92;
const ENAMETOOLONG: i32 = 91;

#[inline(never)]
fn cstr_len(s: *const u8) -> usize {
    let mut n = 0usize;
    while unsafe { *s.add(n) } != 0 {
        n += 1;
    }
    n
}

#[inline(never)]
fn cstr_bytes(s: *const u8) -> &'static [u8] {
    let n = cstr_len(s);
    unsafe { core::slice::from_raw_parts(s, n) }
}

/// `pfsGetDentry`: scan the directory inode's dentries for a
/// match per `option` (0 = path equal, 1 = space for a new
/// entry of `path`'s length, 2 = first real file). Returns
/// the chunk cache slot holding `*dentry_out` (caller frees)
/// or null. `size_out` accumulates scanned bytes.
#[inline(never)]
pub fn pfs_get_dentry(
    clink: *mut PfsCache,
    path: *const u8,
    dentry_out: *mut *mut PfsDentry,
    size_out: *mut u32,
    option: i32,
) -> *mut PfsCache {
    let mut len: usize = 0;
    let mut new_dentry_len: u32 = 0;
    if !path.is_null() {
        len = cstr_len(path);
        new_dentry_len = ((len + 8 + 3) & !3) as u32;
    }
    unsafe { *size_out = 0 };

    let mut block_pos = PfsBlockPos {
        inode: pfs_cache_used_add(clink),
        block_segment: 1,
        block_offset: 0,
        byte_offset: 0,
    };
    let mut result: i32 = 0;
    let mut dent_cache = pfs_get_dentries_chunk(&mut block_pos, &mut result);
    if dent_cache.is_null() {
        pfs_cache_free(block_pos.inode);
        return core::ptr::null_mut();
    }

    let dir_inode = inode_of(clink);
    let dir_size = unsafe { (*dir_inode).size };
    let mut d = unsafe { (*dent_cache).dentry() };
    let mut exit_early = false;
    while (unsafe { *size_out } as u64) < dir_size && !exit_early {
        let chunk_end = unsafe { (*dent_cache).data.add(PFS_META_SIZE) } as *mut u8;
        if d as *mut u8 >= chunk_end {
            let number_data = unsafe { (*dir_inode).number_data };
            if pfs_inode_sync(&mut block_pos, PFS_META_SIZE as u64, number_data) != 0 {
                break;
            }
            pfs_cache_free(dent_cache);
            dent_cache = pfs_get_dentries_chunk(&mut block_pos, &mut result);
            if dent_cache.is_null() {
                break;
            }
            d = unsafe { (*dent_cache).dentry() };
            continue;
        }
        let sector_end = unsafe { (d as *mut u8).add(512) };
        while (d as *mut u8) < sector_end {
            let (a_len_raw, p_len, ino_no) = unsafe { ((*d).alen, (*d).plen, (*d).inode) };
            let a_len = (a_len_raw & 0xFFF) as u32;
            if a_len & 3 != 0 {
                unsafe { Kprintf(b"pfs: Error: dentry allocated length/4 != 0\n\0".as_ptr()) };
                exit_early = true;
                break;
            }
            let dentry_len = ((p_len as u32 + 8 + 3) & 0x1FC) as u32;
            if a_len < dentry_len {
                unsafe { Kprintf(b"pfs: Error: dentry is too small\n\0".as_ptr()) };
                exit_early = true;
                break;
            }
            if sector_end < unsafe { (d as *mut u8).add(a_len as usize) } {
                unsafe { Kprintf(b"pfs: Error: dentry across sectors\n\0".as_ptr()) };
                exit_early = true;
                break;
            }
            let matched: bool = match option {
                0 => {
                    // memcmp over pLen bytes (lengths equal first)
                    len == p_len as usize && {
                        let dpath = unsafe { (*d).path.as_ptr() };
                        let mut eq = true;
                        let mut k = 0usize;
                        while k < p_len as usize {
                            if unsafe { *dpath.add(k) } != unsafe { *path.add(k) } {
                                eq = false;
                            }
                            k += 1;
                        }
                        eq
                    }
                }
                1 => {
                    if ino_no != 0 || a_len < new_dentry_len {
                        a_len.wrapping_sub(dentry_len) >= new_dentry_len
                    } else {
                        true
                    }
                }
                2 => {
                    p_len != 0
                        && !(p_len == 1 && unsafe { (*d).path[0] } == b'.')
                        && !(p_len == 2
                            && unsafe { (*d).path[0] } == b'.'
                            && unsafe { (*d).path[1] } == b'.')
                }
                _ => {
                    exit_early = true;
                    false
                }
            };
            if matched {
                unsafe { *dentry_out = d };
                pfs_cache_free(block_pos.inode);
                return dent_cache;
            }
            unsafe { *size_out += a_len };
            d = unsafe { (d as *mut u8).add(a_len as usize) as *mut PfsDentry };
        }
    }
    if !dent_cache.is_null() {
        pfs_cache_free(dent_cache);
    }
    pfs_cache_free(block_pos.inode);
    core::ptr::null_mut()
}

/// `pfsGetNextDentry`: read the dentry at `*position`,
/// copying its name (NUL-terminated) into `name`.
#[inline(never)]
pub fn pfs_get_next_dentry(
    clink: *mut PfsCache,
    blockpos: *mut PfsBlockPos,
    position: *mut u32,
    name: *mut u8,
    bi: *mut PfsBlockInfo,
) -> i32 {
    let clink_inode = inode_of(clink);
    let dir_size = unsafe { (*clink_inode).size };
    let number_data = unsafe { (*clink_inode).number_data };
    let mut len: i32 = 0;
    while len == 0 && (unsafe { *position } as u64) < dir_size {
        let mut result: i32 = 0;
        let dcache = pfs_get_dentries_chunk(blockpos, &mut result);
        if dcache.is_null() {
            unsafe { Kprintf(b"pfs: couldnt get dentries chunk for dread!\n\0".as_ptr()) };
            break;
        }
        let off = (unsafe { (*blockpos).byte_offset } % PFS_META_SIZE as u32) as usize;
        let dentry = unsafe { (*dcache).data.add(off) } as *mut PfsDentry;
        len = unsafe { (*dentry).plen } as i32;
        unsafe {
            core::ptr::copy_nonoverlapping(
                (*dentry).path.as_ptr(),
                name,
                len as usize,
            );
            *name.add(len as usize) = 0;
            (*bi).subpart = (*dentry).sub as u16;
            (*bi).number = (*dentry).inode;
        }
        pfs_cache_free(dcache);
        let a_len = (unsafe { (*dentry).alen } & 0xFFF) as u32;
        unsafe { *position += a_len };
        if pfs_inode_sync(blockpos, a_len as u64, number_data) != 0 {
            break;
        }
    }
    len
}

/// `pfsFillDentry`.
#[inline(never)]
pub fn pfs_fill_dentry(
    clink: *mut PfsCache,
    dentry: *mut PfsDentry,
    path1: *const u8,
    bi: *const PfsBlockInfo,
    len: u32,
    mode: u16,
) -> *mut PfsCache {
    let p_len = cstr_len(path1);
    unsafe {
        (*dentry).inode = (*bi).number;
        (*dentry).sub = (*bi).subpart as u8;
        (*dentry).plen = p_len as u8;
        (*dentry).alen = (len as u16) | (mode & FIO_S_IFMT);
        core::ptr::copy_nonoverlapping(path1, (*dentry).path.as_mut_ptr(), p_len & 0xFF);
    }
    clink
}

/// `pfsAllocZones` (dir.c): grow the inode to fit `msize`.
#[inline(never)]
pub fn pfs_alloc_zones(clink: *mut PfsCache, msize: i32, mode: i32) -> i32 {
    let mount = unsafe { (*clink).mount };
    let zsize = unsafe { (*mount).zsize } as i32;
    let mut result: i32 = 0;
    let mut val = (((msize - 1 + zsize) & (-zsize)) / zsize) as u32;

    let inode = inode_of(clink);
    if mode == 0 {
        let capacity = ((unsafe { (*inode).number_blocks }
            .wrapping_sub(unsafe { (*inode).number_segdesg })) as u64)
            * zsize as u64;
        if capacity >= unsafe { (*inode).size } + msize as u64 {
            return 0;
        }
    }

    let mut blockpos = PfsBlockPos {
        inode: core::ptr::null_mut(),
        block_segment: 0,
        block_offset: 0,
        byte_offset: 0,
    };
    blockpos.inode =
        crate::block_write::pfs_block_get_last_segment_descriptor_inode(clink, &mut result);
    if !blockpos.inode.is_null() {
        unsafe {
            blockpos.block_offset = 0;
            blockpos.byte_offset = 0;
            blockpos.block_segment = (*inode_of(clink)).number_data.wrapping_sub(1);
        }
        let expanded =
            crate::block_write::pfs_block_expand_segment(clink, &mut blockpos, val);
        val = val.wrapping_sub(expanded as u32);
        while val != 0 {
            result = crate::block_write::pfs_block_alloc_new_segment(clink, &mut blockpos, val);
            if result < 0 {
                break;
            }
            val = val.wrapping_sub(result as u32);
            result = 0;
        }
        pfs_cache_free(blockpos.inode);
    }
    result
}

/// `pfsDirAddEntry`.
#[inline(never)]
pub fn pfs_dir_add_entry(
    dir: *mut PfsCache,
    filename: *const u8,
    bi: *const PfsBlockInfo,
    mode: u16,
    result: &mut i32,
) -> *mut PfsCache {
    let mut dentry: *mut PfsDentry = core::ptr::null_mut();
    let mut size: u32 = 0;
    let dcache = pfs_get_dentry(dir, filename, &mut dentry, &mut size, 1);
    let (slot, dent, len) = if !dcache.is_null() {
        let mut len = unsafe { (*dentry).alen & 0xFFF } as u32;
        if unsafe { (*dentry).plen } != 0 {
            len -= (unsafe { (*dentry).plen } as u32 + 11) & 0x1FC;
        }
        unsafe {
            (*dentry).alen =
                ((*dentry).alen & FIO_S_IFMT) | (((*dentry).alen & 0xFFF) - len as u16);
        }
        let dent = unsafe { (dentry as *mut u8).add((unsafe { (*dentry).alen } & 0xFFF) as usize) }
            as *mut PfsDentry;
        (dcache, dent, len)
    } else {
        let mut offset: i32 = 0;
        *result = pfs_alloc_zones(dir, core::mem::size_of::<PfsDentry>() as i32, 0);
        if *result < 0 {
            return core::ptr::null_mut();
        }
        let dir_inode = inode_of(dir);
        let dir_size = unsafe { (*dir_inode).size };
        let slot = pfs_get_dentries_at_pos(dir, dir_size, &mut offset, result);
        if slot.is_null() {
            return core::ptr::null_mut();
        }
        unsafe { (*inode_of(dir)).size += core::mem::size_of::<PfsDentry>() as u64 };
        let dent = unsafe { ((*slot).dentry() as *mut u8).add(offset as usize) } as *mut PfsDentry;
        (slot, dent, core::mem::size_of::<PfsDentry>() as u32)
    };
    pfs_fill_dentry(slot, dent, filename, bi, len, mode)
}

/// `pfsDirRemoveEntry`.
#[inline(never)]
pub fn pfs_dir_remove_entry(clink: *mut PfsCache, path: *const u8) -> *mut PfsCache {
    let mut dentry: *mut PfsDentry = core::ptr::null_mut();
    let mut size: u32 = 0;
    let c = pfs_get_dentry(clink, path, &mut dentry, &mut size, 0);
    if c.is_null() {
        return core::ptr::null_mut();
    }
    let base = unsafe { (*c).dentry() } as *const u8;
    let mut val = unsafe { (dentry as *const u8).offset_from(base) };
    if val < 0 {
        val += 511;
    }
    val = (val / 512) * 512;
    let mut dnext = unsafe { (base.add(val as usize)) as *mut PfsDentry };
    let mut dlast: *mut PfsDentry = core::ptr::null_mut();
    let mut i: u32 = 0;
    loop {
        let a_len = (unsafe { (*dnext).alen } & 0xFFF) as u32;
        if dnext == dentry {
            if !dlast.is_null() {
                unsafe {
                    (*dlast).alen = ((*dlast).alen & FIO_S_IFMT)
                        | (((*dlast).alen & 0xFFF) + a_len as u16);
                }
            } else {
                unsafe {
                    (*dnext).inode = 0;
                    (*dnext).plen = 0;
                    let inode = inode_of(clink);
                    if size.wrapping_add(a_len) >= (*inode).size as u32 {
                        (*inode).size -= a_len as u64;
                    }
                }
            }
            return c;
        }
        i += a_len;
        dlast = dnext;
        dnext = unsafe { (dnext as *mut u8).add(a_len as usize) } as *mut PfsDentry;
        if i >= 512 {
            break;
        }
    }
    pfs_cache_free(c);
    core::ptr::null_mut()
}

/// `pfsCheckDirForFiles`: 1 when no real file entries exist.
#[inline(never)]
pub fn pfs_check_dir_for_files(clink: *mut PfsCache) -> i32 {
    let mut dentry: *mut PfsDentry = core::ptr::null_mut();
    let mut size: u32 = 0;
    let dcache = pfs_get_dentry(clink, core::ptr::null(), &mut dentry, &mut size, 2);
    if !dcache.is_null() {
        pfs_cache_free(dcache);
        return 0;
    }
    1
}

/// `pfsFillSelfAndParentDentries`.
#[inline(never)]
pub fn pfs_fill_self_and_parent_dentries(
    clink: *mut PfsCache,
    self_bi: *const PfsBlockInfo,
    parent: *const PfsBlockInfo,
) {
    let dentry = unsafe { (*clink).dentry() };
    unsafe {
        core::ptr::write_bytes(dentry as *mut u8, 0, PFS_META_SIZE);
        (*dentry).inode = (*self_bi).number;
        (*dentry).path[0] = b'.';
        (*dentry).path[1] = 0;
        (*dentry).sub = (*self_bi).subpart as u8;
        (*dentry).plen = 1;
        (*dentry).alen = 12 | FIO_S_IFDIR;
        let d2 = (dentry as *mut u8).add(12) as *mut PfsDentry;
        (*d2).inode = (*parent).number;
        (*d2).path[0] = b'.';
        (*d2).path[1] = b'.';
        (*d2).path[2] = 0;
        (*d2).sub = (*parent).subpart as u8;
        (*d2).plen = 2;
        (*d2).alen = 500 | FIO_S_IFDIR;
    }
}

/// `pfsSetDentryParent`.
#[inline(never)]
pub fn pfs_set_dentry_parent(
    clink: *mut PfsCache,
    bi: *const PfsBlockInfo,
    result: &mut i32,
) -> *mut PfsCache {
    let mut offset: i32 = 0;
    let dcache = pfs_get_dentries_at_pos(clink, 0, &mut offset, result);
    if !dcache.is_null() {
        let d = unsafe { ((*dcache).data).add(12) } as *mut PfsDentry;
        unsafe {
            (*d).inode = (*bi).number;
            (*d).sub = (*bi).subpart as u8;
        }
    }
    dcache
}

/// `pfsCheckAccess`.
#[inline(never)]
pub fn pfs_check_access(clink: *mut PfsCache, flags: i32) -> i32 {
    let mount = unsafe { (*clink).mount };
    if unsafe { (*mount).flags } & FIO_MT_RDONLY != 0 && flags & FIO_O_WRONLY != 0 {
        return -EROFS;
    }
    let inode = inode_of(clink);
    let mode = if unsafe { (*inode).mode } & FIO_S_IFMT != FIO_S_IFDIR
        && unsafe { (*inode).mode } & 0o111 == 0
    {
        6
    } else {
        7
    };
    if (mode & flags) & 7 == flags {
        0
    } else {
        -EACCES
    }
}

/// `pfsInodeGetFileInDir`.
#[inline(never)]
pub fn pfs_inode_get_file_in_dir(
    dir_inode: *mut PfsCache,
    path: *const u8,
    result: &mut i32,
) -> *mut PfsCache {
    if unsafe { *path } == 0 {
        return pfs_cache_used_add(dir_inode);
    }
    let mount = unsafe { (*dir_inode).mount };
    let root_block = unsafe { (*mount).root_dir.number << (*mount).inode_scale };
    let path_bytes = cstr_bytes(path);
    if unsafe { (*dir_inode).block } == root_block
        && unsafe { (*dir_inode).sub } == unsafe { (*mount).root_dir.subpart } as u32
        && path_bytes == b".."
    {
        return pfs_cache_used_add(dir_inode);
    }
    *result = pfs_check_access(dir_inode, 1);
    if *result < 0 {
        return core::ptr::null_mut();
    }
    let mut dentry: *mut PfsDentry = core::ptr::null_mut();
    let mut size: u32 = 0;
    let clink = pfs_get_dentry(dir_inode, path, &mut dentry, &mut size, 0);
    if !clink.is_null() {
        let (sub, inode_no) = unsafe { ((*dentry).sub, (*dentry).inode) };
        pfs_cache_free(clink);
        return pfs_inode_get_data(mount, sub as u32, inode_no, result);
    }
    *result = -ENOENT;
    core::ptr::null_mut()
}

/// `pfsSplitPath`: split off the first component of `filename`
/// into `path` (caller buffer, 256 bytes), return remainder.
#[inline(never)]
pub fn pfs_split_path<'a>(filename: *const u8, path: *mut u8, result: &mut i32) -> *mut u8 {
    let mut i = 0usize;
    while unsafe { *filename.add(i) } == b'/' {
        i += 1;
    }
    let mut j = 0usize;
    while i < 1024 && unsafe { *filename.add(i) } != b'/' {
        if unsafe { *filename.add(i) } == 0 {
            break;
        }
        if j < 255 {
            unsafe { *path.add(j) = *filename.add(i) };
            j += 1;
        }
        i += 1;
    }
    if j < 256 {
        unsafe { *path.add(j) = 0 };
    }
    while unsafe { *filename.add(i) } == b'/' {
        if i < 1024 {
            i += 1;
        } else {
            break;
        }
    }
    if i < 1024 {
        return unsafe { filename.add(i) } as *mut u8;
    }
    *result = -ENAMETOOLONG;
    core::ptr::null_mut()
}

static mut SYMLINK_DEPTH: i32 = 0;

#[inline(never)]
fn symlink_depth() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(SYMLINK_DEPTH))
}

/// `pfsInodeGetParent`: resolve to the containing directory
/// inode. Consumes `clink` like upstream (frees it on most
/// paths, returns the parent slot used-counted).
#[inline(never)]
pub fn pfs_inode_get_parent(
    mount: *mut PfsMount,
    mut clink: *mut PfsCache,
    filename: *const u8,
    path: *mut u8,
    result: &mut i32,
) -> *mut PfsCache {
    if unsafe { *filename } == 0 {
        *result = -ENOENT;
        if !clink.is_null() {
            pfs_cache_free(clink);
        }
        return core::ptr::null_mut();
    }
    if unsafe { *filename } == b'/' {
        if !clink.is_null() {
            pfs_cache_free(clink);
        }
        clink = pfs_inode_get_data(
            mount,
            unsafe { (*mount).root_dir.subpart } as u32,
            unsafe { (*mount).root_dir.number },
            result,
        );
        if clink.is_null() {
            return core::ptr::null_mut();
        }
    } else if clink.is_null() {
        clink = pfs_inode_get_data(
            mount,
            unsafe { (*mount).current_dir.subpart } as u32,
            unsafe { (*mount).current_dir.number },
            result,
        );
        if clink.is_null() {
            return core::ptr::null_mut();
        }
    }

    let mut filename2 = filename as *mut u8;
    loop {
        filename2 = pfs_split_path(filename2, path, result);
        if filename2.is_null() {
            return core::ptr::null_mut();
        }
        if unsafe { *filename2 } == 0 {
            let inode = inode_of(clink);
            if unsafe { (*inode).mode } & FIO_S_IFMT == FIO_S_IFDIR {
                return clink;
            }
            pfs_cache_free(clink);
            *result = -ENOTDIR;
            return core::ptr::null_mut();
        }

        let mut inode = pfs_inode_get_file_in_dir(clink, path, result);
        if !inode.is_null() {
            let mode = unsafe { (*inode_of(inode)).mode };
            if mode & FIO_S_IFMT == FIO_S_IFLNK {
                if unsafe { *symlink_depth() } >= 4 {
                    *result = -ELOOP;
                    pfs_cache_free(clink);
                    pfs_cache_free(inode);
                    return core::ptr::null_mut();
                }
                unsafe { *symlink_depth() += 1 };
                // Symlink target bytes live in data[1] (see crate docs).
                let target = unsafe { (*inode_of(inode)).data.as_ptr().add(1) } as *const u8;
                let link = pfs_inode_get_file(mount, clink, target, result);
                unsafe { *symlink_depth() -= 1 };
                if link.is_null() {
                    pfs_cache_free(inode);
                    return core::ptr::null_mut();
                }
                // Upstream: clink=inode (old), inode=link; then
                // free clink (old) below and clink=inode (link).
                pfs_cache_free(inode);
                inode = link;
            }
        }
        pfs_cache_free(clink);
        clink = inode;
        if inode.is_null() {
            break;
        }
    }
    core::ptr::null_mut()
}

/// `pfsInodeGetFile`: full path resolution to a file inode.
#[inline(never)]
pub fn pfs_inode_get_file(
    mount: *mut PfsMount,
    clink: *mut PfsCache,
    name: *const u8,
    result: &mut i32,
) -> *mut PfsCache {
    let mut path = [0u8; 256];
    let c = pfs_inode_get_parent(mount, clink, name, path.as_mut_ptr(), result);
    if !c.is_null() {
        let file_inode = pfs_inode_get_file_in_dir(c, path.as_ptr(), result);
        pfs_cache_free(c);
        return file_inode;
    }
    core::ptr::null_mut()
}

/// `pfsInodeFill`.
#[inline(never)]
pub fn pfs_inode_fill(ci: *mut PfsCache, bi: *const PfsBlockInfo, mode: u16, uid: u16, gid: u16) {
    let inode = inode_of(ci);
    unsafe {
        core::ptr::write_bytes(inode as *mut u8, 0, PFS_META_SIZE);
        (*inode).magic = crate::PFS_SEGD_MAGIC;
        (*inode).inode_block.number = (*bi).number;
        (*inode).inode_block.subpart = (*bi).subpart;
        (*inode).inode_block.count = (*bi).count;
        (*inode).last_segment.number = (*bi).number;
        (*inode).last_segment.subpart = (*bi).subpart;
        (*inode).last_segment.count = (*bi).count;
        (*inode).mode = mode;
        (*inode).uid = uid;
        (*inode).gid = gid;
        let val: u32;
        if mode & FIO_S_IFMT == FIO_S_IFDIR {
            (*inode).attr = 0xA0;
            (*inode).size = core::mem::size_of::<PfsDentry>() as u64;
            val = 2;
        } else {
            (*inode).size = 0;
            val = 1;
        }
        (*inode).number_data = val;
        (*inode).number_blocks = val;
        let mut tm = crate::PfsDateTime::default();
        pfs_get_time(&mut tm);
        (*inode).ctime = tm;
        (*inode).atime = tm;
        (*inode).mtime = tm;
        (*inode).number_segdesg = 1;
        (*inode).data[0].number = (*bi).number;
        (*inode).data[0].subpart = (*bi).subpart;
        (*inode).data[0].count = (*bi).count;
        (*inode).subpart = (*bi).subpart as u32;
        (*ci).flags |= CACHE_DIRTY;
    }
}

/// `pfsInodeRemove`.
#[inline(never)]
pub fn pfs_inode_remove(parent: *mut PfsCache, inode: *mut PfsCache, path: *mut u8) -> i32 {
    let mut rv: i32 = 0;
    let entry = pfs_dir_remove_entry(parent, path);
    if !entry.is_null() {
        pfs_inode_set_time_parent(parent, entry);
        pfs_cache_free(entry);
    } else {
        rv = -ENOENT;
    }
    let mount = unsafe { (*parent).mount };
    pfs_cache_free(parent);
    if rv == 0 {
        unsafe { (*inode).flags &= !CACHE_DIRTY };
        pfs_bitmap_free_inode_blocks(inode);
        pfs_cache_flush_all_dirty(mount);
    }
    pfs_cache_free(inode);
    rv
}

/// `pfsGetMaxIndex`: sub-partition with the highest free %.
#[inline(never)]
pub fn pfs_get_max_index(mount: *mut PfsMount) -> u16 {
    let mut max: u64 = 0;
    let mut max_i: u32 = 0;
    let dev = unsafe { (*mount).block_dev };
    let num_subs = unsafe { (*mount).num_subs };
    let mut i = 0u32;
    while i < num_subs + 1 {
        let size_sectors_total = unsafe { ((*dev).get_size)((*mount).fd, i) } >> unsafe { (*mount).sector_scale };
        let v = if size_sectors_total == 0 {
            0
        } else {
            (unsafe { (*mount).free_zone[i as usize] } as u64 * 100) / size_sectors_total as u64
        };
        if max < v {
            max = v;
            max_i = i;
        }
        i += 1;
    }
    max_i as u16
}

/// `pfsInodeCreate`.
#[inline(never)]
pub fn pfs_inode_create(
    clink: *mut PfsCache,
    mode: u16,
    uid: u16,
    gid: u16,
    result: &mut i32,
) -> *mut PfsCache {
    let mount = unsafe { (*clink).mount };
    let mut a = PfsBlockInfo::default();
    let mut b = PfsBlockInfo::default();
    let clink_inode = inode_of(clink);
    if mode & FIO_S_IFMT == FIO_S_IFDIR {
        let num_subs = unsafe { (*mount).num_subs };
        let cur_sub = unsafe { (*clink_inode).subpart };
        if num_subs > cur_sub {
            unsafe { (*clink_inode).subpart += 1 };
        } else {
            unsafe { (*clink_inode).subpart = 0 };
        }
        a.number = 0;
        a.subpart = unsafe { (*clink_inode).subpart } as u16;
        let dev = unsafe { (*mount).block_dev };
        let total = unsafe { (*mount).total_zones } as u64;
        let j = if total == 0 {
            0
        } else {
            (unsafe { (*mount).zfree } as u64 * 100) / total
        };
        let sub_total = (unsafe { ((*dev).get_size)((*mount).fd, a.subpart as u32) }
            >> unsafe { (*mount).sector_scale }) as u64;
        let i_pct = if sub_total == 0 {
            0
        } else {
            (unsafe { (*mount).free_zone[a.subpart as usize] } as u64 * 100) / sub_total
        };
        if i_pct < j && j - i_pct >= 11 {
            a.subpart = pfs_get_max_index(mount);
        }
    } else {
        a.number = unsafe { (*clink_inode).inode_block.number };
        a.subpart = unsafe { (*clink_inode).inode_block.subpart };
    }
    a.count = 1;
    *result = crate::bitmap::pfs_bitmap_search_free_zone(mount, &mut a, 2);
    if *result < 0 {
        return core::ptr::null_mut();
    }
    let inode_scale = unsafe { (*mount).inode_scale };
    let inode = crate::cache::pfs_cache_get_data(
        mount,
        a.subpart as u32,
        a.number << inode_scale,
        (crate::CACHE_SEGD | crate::CACHE_NOLOAD) as i32,
        result,
    );
    if inode.is_null() {
        return core::ptr::null_mut();
    }
    pfs_inode_fill(inode, &a, mode, uid, gid);
    if mode & FIO_S_IFMT != FIO_S_IFDIR {
        return inode;
    }
    b.number = a.number;
    b.subpart = a.subpart;
    b.count = a.count;
    *result = crate::bitmap::pfs_bitmap_search_free_zone(mount, &mut a, 0);
    if *result < 0 {
        pfs_cache_free(inode);
        crate::bitmap::pfs_bitmap_free_block_segment(mount, &mut b);
        return core::ptr::null_mut();
    }
    let inode2 = inode_of(inode);
    unsafe {
        (*inode2).data[1].number = a.number;
        (*inode2).data[1].subpart = a.subpart;
        (*inode2).data[1].count = a.count;
    }
    inode
}

/// `pfsFreeZones` (dir.c): shrink an inode's allocation to fit.
#[inline(never)]
pub fn pfs_free_zones(pfree: *mut PfsCache) {
    let mount = unsafe { (*pfree).mount };
    let inode = inode_of(pfree);
    let zsize = unsafe { (*mount).zsize } as u64;
    let mut zones = (unsafe { (*inode).size } / zsize) as u32;
    if unsafe { (*inode).size } % zsize != 0 {
        zones += 1;
    }
    if unsafe { (*inode).number_segdesg } + zones == unsafe { (*inode).number_blocks } {
        return;
    }
    let limit = unsafe { (*inode).number_data };
    let mut j = zones;
    let mut b = PfsBlockInfo::default();
    let mut nextsegdesc: u32 = 1;
    let mut clink = pfs_cache_used_add(pfree);
    let mut i: u32 = 1;
    while i < limit && j != 0 {
        if pfs_fix_index(i) == 0 {
            let mut result: i32 = 0;
            let next = crate::block::pfs_block_get_next_segment(clink, &mut result);
            if next.is_null() {
                return;
            }
            clink = next;
            nextsegdesc += 1;
        } else {
            let cinode = inode_of(clink);
            let idx = pfs_fix_index(i) as usize;
            let bi_count = unsafe { (*cinode).data[idx].count } as u32;
            if j < bi_count {
                unsafe {
                    let bi = &mut (*cinode).data[idx];
                    bi.count -= j as u16;
                    b.subpart = bi.subpart;
                    b.count = j as u16;
                    b.number = bi.number.wrapping_add(bi.count as u32);
                    (*clink).flags |= CACHE_DIRTY;
                }
                j = 0;
            } else {
                j -= bi_count;
            }
        }
        i += 1;
    }

    unsafe {
        let pinode = inode_of(pfree);
        (*pinode).number_data = i;
        (*pinode).number_blocks = zones + nextsegdesc;
        (*pinode).number_segdesg = nextsegdesc;
        let cinode = inode_of(clink);
        (*pinode).last_segment.number = (*cinode).data[0].number;
        (*pinode).last_segment.subpart = (*cinode).data[0].subpart;
        (*pinode).last_segment.count = (*cinode).data[0].count;
        (*pfree).flags |= CACHE_DIRTY;
    }
    if b.number != 0 {
        crate::bitmap::pfs_bitmap_free_block_segment(mount, &mut b);
    }
    while i < limit {
        if pfs_fix_index(i) == 0 {
            let mut result: i32 = 0;
            let next = crate::block::pfs_block_get_next_segment(clink, &mut result);
            if next.is_null() {
                return;
            }
            clink = next;
        }
        let cinode = inode_of(clink);
        let mut bi = unsafe { (*cinode).data[pfs_fix_index(i) as usize] };
        crate::bitmap::pfs_bitmap_free_block_segment(mount, &mut bi);
        let inode_scale = unsafe { (*mount).inode_scale };
        let start = bi.number << inode_scale;
        let end = bi.number.wrapping_add(bi.count as u32) << inode_scale;
        crate::cache::pfs_cache_mark_clean(mount, bi.subpart as u32, start, end);
        i += 1;
    }
    pfs_cache_free(clink);
}
