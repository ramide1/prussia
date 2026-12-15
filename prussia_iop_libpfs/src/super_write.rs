//! PFS superblock (write) routines (`superWrite.c`): partition
//! formatting, superblock update at mount, mount sequence.

use crate::cache::{pfs_cache_alloc_clean, pfs_cache_free};
use crate::dir::{pfs_fill_self_and_parent_dentries, pfs_inode_fill};
use crate::inode::pfs_inode_check_sum;
use crate::journal::{pfs_journal_reset_this, pfs_journal_restore};
use crate::misc::pfs_get_scale;
use crate::super_block::{
    pfs_check_zone_size, pfs_get_bitmap_size_blocks, pfs_get_bitmap_size_sectors,
};
use crate::{
    PfsBlockDevice, PfsMount, IO_MODE_READ, IO_MODE_WRITE, PFS_BLOCK_SCALE, PFS_FORMAT_VERSION,
    PFS_MAJOR, PFS_MINOR, PFS_SUPER_BACKUP_SECTOR, PFS_SUPER_MAGIC, PFS_SUPER_SECTOR,
};
use core::ffi::c_void;
use prussia_iop_kernel::imports::Kprintf;

const EIO: i32 = 5;
const EINVAL: i32 = 22;

/// `pfsFormatSub`: fill a partition's bitmaps with the
/// fragment pattern and mark the reserved zones.
#[inline(never)]
pub fn pfs_format_sub(
    dev: *const PfsBlockDevice,
    fd: i32,
    sub: u32,
    reserved_in: u32,
    scale: u32,
    fragment: u32,
) -> i32 {
    let mut reserved = reserved_in;
    let size = unsafe { ((*dev).get_size)(fd, sub) };
    let mut sector = 1u32 << scale;
    let mut count = pfs_get_bitmap_size_sectors(scale as i32, size);
    if reserved >= 2 {
        sector = sector.wrapping_add(0x2000);
    }
    reserved = reserved.wrapping_add(pfs_get_bitmap_size_blocks(scale, size));

    let mut result: i32 = 0;
    let cache = pfs_cache_alloc_clean(&mut result);
    if !cache.is_null() {
        unsafe {
            Kprintf(
                b"pfs: Format sub: sub = %ld, sector start = %ld, \0".as_ptr(),
                sub as i32,
                sector as i32,
            )
        };
        let mut first: u32 = 0;
        while count != 0 && result >= 0 {
            let words = unsafe { (*cache).bitmap() };
            let mut j = 0u32;
            while j < 128 {
                unsafe { *words.add(j as usize) = fragment };
                j += 1;
            }
            let mut j = first;
            while j < reserved && j < first.wrapping_add(4096) {
                let idx = (j - first) >> 5;
                unsafe { *words.add(idx as usize) |= 1u32 << (j & 0x1F) };
                j += 1;
            }
            result = unsafe {
                ((*dev).transfer)(
                    fd,
                    words as *mut c_void,
                    sub,
                    sector,
                    1,
                    IO_MODE_WRITE,
                )
            };
            sector = sector.wrapping_add(1);
            count -= 1;
            first = first.wrapping_add(4096);
        }
        unsafe { Kprintf(b"sector end = %ld\n\0".as_ptr(), sector.wrapping_sub(1) as i32) };
        pfs_cache_free(cache);
    }
    result
}

/// `pfsFormat`: format main + subs and write both superblocks.
#[inline(never)]
pub fn pfs_format(dev: *const PfsBlockDevice, fd: i32, zonesize: i32, fragment: u32) -> i32 {
    let mut result: i32 = 0;
    let subnumber = unsafe { ((*dev).get_sub_number)(fd) };
    let mainsize = unsafe { ((*dev).get_size)(fd, 0) };
    if pfs_check_zone_size(zonesize as u32) == 0 {
        return -EINVAL;
    }
    let scale = pfs_get_scale(zonesize as u32, 512);

    let clink = pfs_cache_alloc_clean(&mut result);
    if !clink.is_null() {
        let sb = unsafe { (*clink).superblock() };
        unsafe {
            core::ptr::write_bytes(sb as *mut u8, 0, crate::PFS_META_SIZE);
            (*sb).magic = PFS_SUPER_MAGIC;
            (*sb).version = PFS_FORMAT_VERSION;
            (*sb).modver = (PFS_MAJOR << 8) | PFS_MINOR;
            (*sb).zone_size = zonesize as u32;
            (*sb).num_subs = subnumber;
            (*sb).log.number = pfs_get_bitmap_size_blocks(scale, mainsize)
                .wrapping_add(0x2000 >> scale)
                .wrapping_add(1);
            (*sb).log.count = if zonesize == 0 {
                1
            } else if (0x20000u32 / zonesize as u32) != 0 {
                (0x20000u32 / zonesize as u32) as u16
            } else {
                1
            };
            Kprintf(
                b"pfs: Format: log.number = %ld, log.count = %d\n\0".as_ptr(),
                ((*sb).log.number << scale) as i32,
                (*sb).log.count as i32,
            );
            (*sb).root.count = 1;
            (*sb).root.number = (*sb).log.number.wrapping_add((*sb).log.count as u32);
        }
        let log_sector = unsafe { (*sb).log.number << scale };
        result = pfs_journal_reset_this(dev, fd, log_sector);
        if result >= 0 {
            let mut result2: i32 = 0;
            let cache = pfs_cache_alloc_clean(&mut result2);
            if !cache.is_null() {
                let (root_number, root_count) = unsafe { ((*sb).root.number, (*sb).root.count) };
                let root_bi = crate::PfsBlockInfo {
                    number: root_number,
                    subpart: 0,
                    count: root_count,
                };
                pfs_fill_self_and_parent_dentries(cache, &root_bi, &root_bi);
                let dentry_sector = root_number.wrapping_add(1) << scale;
                result2 = unsafe {
                    ((*dev).transfer)(
                        fd,
                        (*cache).dentry() as *mut c_void,
                        0,
                        dentry_sector,
                        1 << PFS_BLOCK_SCALE,
                        IO_MODE_WRITE,
                    )
                };
                if result2 == 0 {
                    pfs_inode_fill(cache, &root_bi, 0x11FF, 0, 0);
                    let inode = unsafe { (*cache).inode() };
                    unsafe {
                        (*inode).data[1].subpart = 0;
                        (*inode).data[1].number = root_number.wrapping_add(1);
                        (*inode).data[1].count = 1;
                        (*inode).checksum = pfs_inode_check_sum(inode);
                    }
                    result2 = unsafe {
                        ((*dev).transfer)(
                            fd,
                            inode as *mut c_void,
                            0,
                            root_number << scale,
                            1 << PFS_BLOCK_SCALE,
                            IO_MODE_WRITE,
                        )
                    };
                }
                pfs_cache_free(cache);
            }
            result = result2;
            if result >= 0 {
                let mut i = 0u32;
                while i < subnumber + 1 {
                    let reserved = if i != 0 {
                        1
                    } else {
                        (0x2000u32 >> scale).wrapping_add(unsafe { (*sb).log.count } as u32).wrapping_add(3)
                    };
                    result = pfs_format_sub(dev, fd, i, reserved, scale, fragment);
                    if result < 0 {
                        break;
                    }
                    i += 1;
                }
                if result == 0 {
                    result = unsafe {
                        ((*dev).transfer)(
                            fd,
                            sb as *mut c_void,
                            0,
                            PFS_SUPER_BACKUP_SECTOR,
                            1,
                            IO_MODE_WRITE,
                        )
                    };
                    if result == 0 {
                        result = unsafe {
                            ((*dev).transfer)(
                                fd,
                                sb as *mut c_void,
                                0,
                                PFS_SUPER_SECTOR,
                                1,
                                IO_MODE_WRITE,
                            )
                        };
                    }
                }
            }
        }
        pfs_cache_free(clink);
        unsafe { ((*dev).flush_cache)(fd) };
    }
    result
}

/// `pfsUpdateSuperBlock`: format newly added subs, persist.
#[inline(never)]
pub fn pfs_update_super_block(
    mount: *mut PfsMount,
    superblock: *mut crate::PfsSuperBlock,
    sub: u32,
) -> i32 {
    let scale = pfs_get_scale(unsafe { (*superblock).zone_size }, 512);
    let mut i = unsafe { (*superblock).num_subs }.wrapping_add(1);
    while i < sub.wrapping_add(1) {
        let dev = unsafe { (*mount).block_dev };
        let fd = unsafe { (*mount).fd };
        let rv = pfs_format_sub(dev, fd, i, 1, scale, 0);
        if rv < 0 {
            return rv;
        }
        i += 1;
    }
    unsafe { (*superblock).num_subs = sub };
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let mut rv = unsafe {
        ((*dev).transfer)(
            fd,
            superblock as *mut c_void,
            0,
            PFS_SUPER_SECTOR,
            1,
            IO_MODE_WRITE,
        )
    };
    if rv == 0 {
        rv = unsafe {
            ((*dev).transfer)(
                fd,
                superblock as *mut c_void,
                0,
                PFS_SUPER_BACKUP_SECTOR,
                1,
                IO_MODE_WRITE,
            )
        };
    }
    unsafe { ((*dev).flush_cache)(fd) };
    rv
}

/// `pfsMountSuperBlock`.
#[inline(never)]
pub fn pfs_mount_super_block(mount: *mut PfsMount) -> i32 {
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let sub = unsafe { ((*dev).get_sub_number)(fd) };

    let mut result: i32 = 0;
    let clink = pfs_cache_alloc_clean(&mut result);
    if clink.is_null() {
        return result;
    }
    let superblock = unsafe { (*clink).superblock() };
    result = unsafe {
        ((*dev).transfer)(
            fd,
            superblock as *mut c_void,
            0,
            PFS_SUPER_SECTOR,
            1,
            IO_MODE_READ,
        )
    };
    if result == 0 {
        if unsafe { (*superblock).magic } != PFS_SUPER_MAGIC
            || unsafe { (*superblock).version } > PFS_FORMAT_VERSION
        {
            unsafe { Kprintf(b"pfs: Error: Invalid magic/version\n\0".as_ptr()) };
            pfs_cache_free(clink);
            return -EIO;
        }
        if pfs_check_zone_size(unsafe { (*superblock).zone_size }) == 0 {
            result = -EIO;
        }
        if unsafe { (*superblock).pfs_fsck_stat } & crate::FSCK_STAT_WRITE_ERROR != 0
            && unsafe { (*mount).flags } & crate::FIO_ATTR_EXECUTABLE != 0
        {
            result = -EIO;
        }
        if sub < unsafe { (*superblock).num_subs } {
            unsafe { Kprintf(b"pfs: Error: Filesystem larger than partition\n\0".as_ptr()) };
            result = -EIO;
        }
        if result == 0 && unsafe { (*superblock).num_subs } < sub {
            unsafe { Kprintf(b"pfs: New subs added, updating filesystem..\n\0".as_ptr()) };
            result = pfs_update_super_block(mount, superblock, sub);
        }
        if result == 0 {
            unsafe {
                (*mount).zsize = (*superblock).zone_size;
                (*mount).sector_scale = pfs_get_scale((*mount).zsize, 512);
                (*mount).inode_scale = pfs_get_scale((*mount).zsize, crate::PFS_META_SIZE as u32);
                (*mount).num_subs = (*superblock).num_subs;
                (*mount).root_dir = (*superblock).root;
                (*mount).log = (*superblock).log;
                (*mount).current_dir = (*superblock).root;
                (*mount).total_zones = 0;
            }
            let _ = pfs_journal_restore(mount);
            let mut i = 0u32;
            while i < unsafe { (*mount).num_subs } + 1 {
                let size = unsafe { ((*dev).get_size)(fd, i) };
                unsafe {
                    (*mount).total_zones += size >> (*mount).sector_scale;
                }
                let free = crate::bitmap::pfs_bitmap_calc_free_zones(mount, i as i32);
                unsafe {
                    (*mount).free_zone[i as usize] = free as u32;
                    (*mount).zfree += free as u32;
                }
                i += 1;
            }
        }
    }
    pfs_cache_free(clink);
    result
}
