//! FAT driver (`fat_driver.c`): mount, cluster chains, directory parsing,
//! directory iteration and file reads over the sector cache.

use core::ffi::c_void;

use crate::common::{get_ui16, get_ui32, get_ui32_2, kmalloc, nz};
use crate::fat::{
    Fat32RawBpb, FatDirentry, FatDirentrySummary, FatRawBpb, FAT32, FAT12, FAT16, FAT_MAX_NAME,
};
use crate::scache::{scache_read_sector, CacheSet};

/// `DIR_CHAIN_SIZE`.
pub const DIR_CHAIN_SIZE: usize = 32;
/// `MAX_DIR_CLUSTER`.
pub const MAX_DIR_CLUSTER: usize = 512;
/// `MAX_DE_STACK`.
pub const MAX_DE_STACK: usize = 21;
/// `SEQ_MASK_SIZE`.
pub const SEQ_MASK_SIZE: usize = 2048;
/// `DIR_MASK_SIZE`.
pub const DIR_MASK_SIZE: usize = 2048 * 11;
/// `MAX_CLUSTER_STACK`.
pub const MAX_CLUSTER_STACK: usize = 128;
/// `NUM_DRIVES`.
pub const NUM_DRIVES: usize = 10;

pub const FAT_ATTR_READONLY: u8 = 0x01;
pub const FAT_ATTR_HIDDEN: u8 = 0x02;
pub const FAT_ATTR_SYSTEM: u8 = 0x04;
pub const FAT_ATTR_VOLUME_LABEL: u8 = 0x08;
pub const FAT_ATTR_DIRECTORY: u8 = 0x10;
pub const FAT_ATTR_ARCHIVE: u8 = 0x20;

const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EFAULT: i32 = 14;
const ENOTDIR: i32 = 20;

/// Partition BIOS parameter block (`fat_bpb`).
#[repr(C)]
pub struct FatBpb {
    pub sector_size: u32,
    pub cluster_size: u8,
    pub res_sectors: u32,
    pub fat_count: u8,
    pub root_size: u32,
    pub fat_size: u32,
    pub track_size: u32,
    pub head_count: u32,
    pub sector_count: u32,
    pub part_start: u32,
    pub root_dir_start: u32,
    pub root_dir_cluster: u32,
    pub active_fat: u32,
    pub fat_type: u8,
    pub fat_id: [u8; 9],
    pub data_start: u32,
}

/// One FAT driver instance (`fat_driver`).
#[repr(C)]
pub struct FatDriver {
    pub dev: *mut c_void,
    pub cache: *mut CacheSet,
    pub part_bpb: FatBpb,

    pub cbuf: [u32; MAX_DIR_CLUSTER],
    pub last_chain_cluster: u32,
    pub last_chain_result: i32,

    pub de_sec: [u32; MAX_DE_STACK],
    pub de_ofs: [i32; MAX_DE_STACK],
    pub de_idx: i32,

    pub seq_mask: [u8; SEQ_MASK_SIZE / 8],
    pub dir_used_mask: [u8; DIR_MASK_SIZE / 8],

    pub cl_stack: [u32; MAX_CLUSTER_STACK],
    pub cl_stack_index: i32,
    pub cl_stack_last: u32,
}

/// Directory iteration state (`fat_dir_list`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FatDirList {
    pub direntry_cluster: u32,
    pub direntry_index: i32,
}

/// Seek cache record (`fat_dir_chain_record`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FatDirChainRecord {
    pub cluster: u32,
    pub index: u32,
}

/// A decoded directory entry / open file (`fat_dir`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FatDir {
    pub attr: u8,
    pub name: [u8; FAT_MAX_NAME],
    pub cdate: [u8; 4],
    pub ctime: [u8; 3],
    pub adate: [u8; 4],
    pub atime: [u8; 3],
    pub mdate: [u8; 4],
    pub mtime: [u8; 3],
    pub size: u32,
    pub parent_dir_cluster: u32,
    pub start_cluster: u32,
    pub last_cluster: u32,
    pub chain: [FatDirChainRecord; DIR_CHAIN_SIZE],
}


/// Raw access to one cluster-stack slot (upstream indexes it without
/// bounds checks; the panic path also breaks srxfixup's HI16/LO16
/// pairing).
#[inline(always)]
pub(crate) unsafe fn cl_stack_slot(fatd: *mut FatDriver, index: i32) -> *mut u32 {
    core::ptr::addr_of_mut!((*fatd).cl_stack[0]).add(index as usize)
}

/// `fat_cluster2sector` (`fat.h`).
#[inline(always)]
pub(crate) fn fat_cluster2sector(part_bpb: &FatBpb, cluster: u32) -> u32 {
    part_bpb
        .data_start
        .wrapping_add((part_bpb.cluster_size as u32).wrapping_mul(cluster.wrapping_sub(2)))
}

static mut G_FATD: [*mut FatDriver; NUM_DRIVES] = [core::ptr::null_mut(); NUM_DRIVES];

#[inline(never)]
fn g_fatd() -> *mut *mut FatDriver {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(G_FATD[0]) })
}

#[inline(always)]
unsafe fn fatd_slot(i: usize) -> *mut *mut FatDriver {
    g_fatd().add(i)
}

/// Read one sector through the cache.
unsafe fn read_sector(fatd: *mut FatDriver, sector: u32) -> Result<*mut u8, i32> {
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let ret = scache_read_sector((*fatd).cache, sector, &mut sbuf);
    if ret < 0 {
        Err(ret)
    } else {
        Ok(sbuf)
    }
}

/// `InitFAT`.
pub fn init_fat() -> i32 {
    unsafe {
        let mut i = 0;
        while i < NUM_DRIVES {
            *fatd_slot(i) = core::ptr::null_mut();
            i += 1;
        }
    }
    0
}

/// `strEqual`: case-insensitive string comparison of NUL-terminated
/// byte strings (returns 0 when equal).
pub fn str_equal(s1_in: *const u8, s2_in: *const u8) -> i32 {
    let mut s1 = s1_in;
    let mut s2 = s2_in;
    loop {
        unsafe {
            let mut u1 = *s1;
            s1 = s1.add(1);
            let mut u2 = *s2;
            s2 = s2.add(1);
            if u1 > 64 && u1 < 91 {
                u1 = u1.wrapping_add(32);
            }
            if u2 > 64 && u2 < 91 {
                u2 = u2.wrapping_add(32);
            }
            if u1 != u2 {
                return -1;
            }
            if u1 == 0 {
                return 0;
            }
        }
    }
}

/// `fat_getClusterRecord12`.
pub fn fat_get_cluster_record12(buf: *const u8, type_: i32) -> u32 {
    unsafe {
        if type_ != 0 {
            (((*buf.add(1)) as u32) << 4).wrapping_add(((*buf) >> 4) as u32)
        } else {
            ((((*buf.add(1)) & 0x0F) as u32) << 8).wrapping_add(*buf as u32)
        }
    }
}

/// `fat_getClusterChain12`.
unsafe fn fat_get_cluster_chain12(
    fatd: *mut FatDriver,
    mut cluster: u32,
    buf: *mut u32,
    buf_size: u32,
    start_flag: i32,
) -> i32 {
    let mut xbuf = [0u8; 4];
    let mut cont: u8 = 1;
    let mut last_fat_sector: u32 = 0xFFFF_FFFF;
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let mut i: u32 = 0;
    if start_flag != 0 {
        *buf = cluster;
        i += 1;
    }
    while i < buf_size && cont != 0 {
        let record_offset = cluster.wrapping_mul(3) / 2;
        let fat_sector = record_offset / nz((*fatd).part_bpb.sector_size);
        let mut sector_span: u8 = 0;
        if (record_offset % nz((*fatd).part_bpb.sector_size))
            == ((*fatd).part_bpb.sector_size - 1)
        {
            sector_span = 1;
        }
        if last_fat_sector != fat_sector || sector_span != 0 {
            sbuf = match read_sector(
                fatd,
                (*fatd)
                    .part_bpb
                    .part_start
                    .wrapping_add((*fatd).part_bpb.res_sectors)
                    .wrapping_add(fat_sector),
            ) {
                Ok(p) => p,
                Err(_) => return -EIO,
            };
            last_fat_sector = fat_sector;

            if sector_span != 0 {
                xbuf[0] = *sbuf.add((*fatd).part_bpb.sector_size as usize - 2);
                xbuf[1] = *sbuf.add((*fatd).part_bpb.sector_size as usize - 1);
                sbuf = match read_sector(
                    fatd,
                    (*fatd)
                        .part_bpb
                        .part_start
                        .wrapping_add((*fatd).part_bpb.res_sectors)
                        .wrapping_add(fat_sector)
                        .wrapping_add(1),
                ) {
                    Ok(p) => p,
                    Err(_) => return -EIO,
                };
                xbuf[2] = *sbuf;
                xbuf[3] = *sbuf.add(1);
            }
        }

        if sector_span != 0 {
            cluster = fat_get_cluster_record12(
                xbuf
                    .as_ptr()
                    .add((record_offset % nz((*fatd).part_bpb.sector_size)) as usize)
                    .sub((*fatd).part_bpb.sector_size as usize - 2),
                (cluster % 2) as i32,
            );
        } else {
            cluster = fat_get_cluster_record12(
                sbuf.add((record_offset % nz((*fatd).part_bpb.sector_size)) as usize),
                (cluster % 2) as i32,
            );
        }

        if (cluster & 0xFFF) >= 0xFF8 {
            cont = 0;
        } else {
            *buf.add(i as usize) = cluster & 0xFFF;
            i += 1;
        }
    }
    i as i32
}

/// `fat_getClusterChain16`.
unsafe fn fat_get_cluster_chain16(
    fatd: *mut FatDriver,
    mut cluster: u32,
    buf: *mut u32,
    buf_size: u32,
    start_flag: i32,
) -> i32 {
    let mut cont: u8 = 1;
    let index_count = nz((*fatd).part_bpb.sector_size / 2);
    let mut last_fat_sector: u32 = 0xFFFF_FFFF;
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let mut i: u32 = 0;
    if start_flag != 0 {
        *buf = cluster;
        i += 1;
    }
    while i < buf_size && cont != 0 {
        let fat_sector = cluster / index_count;
        if last_fat_sector != fat_sector {
            sbuf = match read_sector(
                fatd,
                (*fatd)
                    .part_bpb
                    .part_start
                    .wrapping_add((*fatd).part_bpb.res_sectors)
                    .wrapping_add(fat_sector),
            ) {
                Ok(p) => p,
                Err(_) => return -EIO,
            };
            last_fat_sector = fat_sector;
        }
        cluster = get_ui16(sbuf.add(((cluster % index_count) * 2) as usize));
        if (cluster & 0xFFFF) >= 0xFFF8 {
            cont = 0;
        } else {
            *buf.add(i as usize) = cluster & 0xFFFF;
            i += 1;
        }
    }
    i as i32
}

/// `fat_getClusterChain32`.
unsafe fn fat_get_cluster_chain32(
    fatd: *mut FatDriver,
    mut cluster: u32,
    buf: *mut u32,
    buf_size: u32,
    start_flag: i32,
) -> i32 {
    let mut cont: u8 = 1;
    let index_count = nz((*fatd).part_bpb.sector_size / 4);
    let mut last_fat_sector: u32 = 0xFFFF_FFFF;
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let mut i: u32 = 0;
    if start_flag != 0 {
        *buf = cluster;
        i += 1;
    }
    while i < buf_size && cont != 0 {
        let fat_sector = cluster / index_count;
        if last_fat_sector != fat_sector {
            sbuf = match read_sector(
                fatd,
                (*fatd)
                    .part_bpb
                    .part_start
                    .wrapping_add((*fatd).part_bpb.res_sectors)
                    .wrapping_add(fat_sector),
            ) {
                Ok(p) => p,
                Err(_) => return -EIO,
            };
            last_fat_sector = fat_sector;
        }
        cluster = get_ui32(sbuf.add(((cluster % index_count) * 4) as usize));
        if (cluster & 0x0FFF_FFFF) >= 0x0FFF_FFF8 {
            cont = 0;
        } else {
            *buf.add(i as usize) = cluster & 0x0FFF_FFFF;
            i += 1;
        }
    }
    i as i32
}

/// `fat_getClusterChain` (with the last-result cache).
pub unsafe fn fat_get_cluster_chain(
    fatd: *mut FatDriver,
    cluster: u32,
    buf: *mut u32,
    buf_size: u32,
    start_flag: i32,
) -> i32 {
    if cluster == (*fatd).last_chain_cluster {
        return (*fatd).last_chain_result;
    }

    match (*fatd).part_bpb.fat_type {
        FAT12 => (*fatd).last_chain_result =
            fat_get_cluster_chain12(fatd, cluster, buf, buf_size, start_flag),
        FAT16 => (*fatd).last_chain_result =
            fat_get_cluster_chain16(fatd, cluster, buf, buf_size, start_flag),
        FAT32 => (*fatd).last_chain_result =
            fat_get_cluster_chain32(fatd, cluster, buf, buf_size, start_flag),
        _ => {}
    }
    (*fatd).last_chain_cluster = cluster;
    (*fatd).last_chain_result
}

/// `fat_CheckChain`: verify that a cluster chain is contiguous.
pub unsafe fn fat_check_chain(fatd: *mut FatDriver, mut cluster: u32) -> i32 {
    let cbuf = core::ptr::addr_of_mut!((*fatd).cbuf[0]);
    let mut next_chain = 1;
    let mut cluster_chain_start = 1;

    if cluster < 2 {
        return 0;
    }

    while next_chain != 0 {
        let chain_size = fat_get_cluster_chain(
            fatd,
            cluster,
            cbuf,
            MAX_DIR_CLUSTER as u32,
            cluster_chain_start,
        );
        cluster_chain_start = 0;
        if chain_size as u32 >= MAX_DIR_CLUSTER as u32 {
            cluster = *cbuf.add(MAX_DIR_CLUSTER - 1);
        } else {
            next_chain = 0;
        }

        let mut i: i32 = 0;
        while i < (chain_size - 1) {
            if (*cbuf.add(i as usize)).wrapping_add(1) != *cbuf.add(i as usize + 1) {
                return 0;
            }
            i += 1;
        }
    }

    1
}

/// `fat_invalidateLastChainResult`.
pub unsafe fn fat_invalidate_last_chain_result(fatd: *mut FatDriver) {
    (*fatd).last_chain_cluster = 0;
}

/// `fat_determineFatType`.
unsafe fn fat_determine_fat_type(part_bpb: *mut FatBpb) {
    let mut sector = fat_cluster2sector(&*part_bpb, 0);
    sector = sector.wrapping_sub((*part_bpb).part_start);
    sector = (*part_bpb).sector_count.wrapping_sub(sector);
    let cluster_count = sector / nz((*part_bpb).cluster_size as u32);

    if cluster_count < 4085 {
        (*part_bpb).fat_type = FAT12;
    } else if cluster_count < 65525 {
        (*part_bpb).fat_type = FAT16;
    } else {
        (*part_bpb).fat_type = FAT32;
    }
}

/// `fat_getPartitionBootSector`.
unsafe fn fat_get_partition_boot_sector(
    cache: *mut CacheSet,
    sector: u32,
    part_bpb: *mut FatBpb,
) -> i32 {
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let ret = scache_read_sector(cache, sector, &mut sbuf);
    if ret < 0 {
        return -EIO;
    }

    let bpb_raw = sbuf as *mut FatRawBpb;
    let bpb32_raw = sbuf as *mut Fat32RawBpb;

    (*part_bpb).sector_size = get_ui16((*bpb_raw).sector_size.as_ptr());
    (*part_bpb).cluster_size = (*bpb_raw).cluster_size;
    (*part_bpb).res_sectors = get_ui16((*bpb_raw).res_sectors.as_ptr());
    (*part_bpb).fat_count = (*bpb_raw).fat_count;
    (*part_bpb).root_size = get_ui16((*bpb_raw).root_size.as_ptr());
    (*part_bpb).fat_size = get_ui16((*bpb_raw).fat_size.as_ptr());
    (*part_bpb).track_size = get_ui16((*bpb_raw).track_size.as_ptr());
    (*part_bpb).head_count = get_ui16((*bpb_raw).head_count.as_ptr());
    (*part_bpb).sector_count = get_ui16((*bpb_raw).sector_count_o.as_ptr());
    if (*part_bpb).sector_count == 0 {
        // Large partition.
        (*part_bpb).sector_count = get_ui32((*bpb_raw).sector_count.as_ptr());
    }
    (*part_bpb).part_start = sector;
    (*part_bpb).root_dir_start = (*part_bpb)
        .part_start
        .wrapping_add((*part_bpb).fat_count as u32 * (*part_bpb).fat_size)
        .wrapping_add((*part_bpb).res_sectors);
    let mut ret: i32 = 0;
    while ret < 8 {
        (*part_bpb).fat_id[ret as usize] = (*bpb_raw).fat_id[ret as usize];
        ret += 1;
    }
    (*part_bpb).fat_id[ret as usize] = 0;
    (*part_bpb).root_dir_cluster = 0;
    (*part_bpb).data_start = (*part_bpb)
        .root_dir_start
        .wrapping_add((*part_bpb).root_size / nz((*part_bpb).sector_size >> 5));

    fat_determine_fat_type(part_bpb);

    // FAT32-specific info.
    if (*part_bpb).fat_type == FAT32 && (*part_bpb).fat_size == 0 {
        (*part_bpb).fat_size = get_ui32((*bpb32_raw).fat_size32.as_ptr());
        (*part_bpb).active_fat = get_ui16((*bpb32_raw).fat_status.as_ptr());
        if ((*part_bpb).active_fat & 0x80) != 0 {
            // FATs not synchronised.
            (*part_bpb).active_fat &= 0xF;
        } else {
            (*part_bpb).active_fat = 0;
        }
        (*part_bpb).root_dir_start = (*part_bpb)
            .part_start
            .wrapping_add((*part_bpb).fat_count as u32 * (*part_bpb).fat_size)
            .wrapping_add((*part_bpb).res_sectors);
        (*part_bpb).root_dir_cluster = get_ui32((*bpb32_raw).root_dir_cluster.as_ptr());
        ret = 0;
        while ret < 8 {
            (*part_bpb).fat_id[ret as usize] = (*bpb32_raw).fat_id[ret as usize];
            ret += 1;
        }
        (*part_bpb).fat_id[ret as usize] = 0;
        (*part_bpb).data_start = (*part_bpb).root_dir_start;
    }

    1
}

/// Copy the 13 LFN characters carried by one directory entry.
unsafe fn lfn_part(
    dir: *mut FatDirentrySummary,
    chars: *const u8,
    count: usize,
    offset: &mut u32,
    cont: &mut u8,
) {
    let mut i = 0;
    while i < count && *cont != 0 {
        let character =
            (*chars.add(i) as u16) | ((*chars.add(i + 1) as u16) << 8);
        let slot = core::ptr::addr_of_mut!((*dir).name[0]).add(*offset as usize);
        if character == 0 || *offset >= (FAT_MAX_NAME as u32 - 1) {
            *slot = 0;
            *cont = 0;
        } else {
            *slot = if character <= u8::MAX as u16 {
                *chars.add(i)
            } else {
                b'?'
            };
            *offset += 1;
        }
        i += 2;
    }
}

/// `fat_getDirentry`: decode one directory entry.
/// Returns 0 (no more entries), 1 (SFN), 2 (LFN), 3 (deleted).
pub unsafe fn fat_get_direntry(
    fat_type: u8,
    dir_entry: *mut FatDirentry,
    dir: *mut FatDirentrySummary,
) -> i32 {
    // Detect last entry - all zeros.
    if (*dir_entry).sfn.name[0] == 0 {
        return 0;
    }
    // Deleted entry - ignored.
    if (*dir_entry).sfn.name[0] == 0xE5 {
        return 3;
    }

    // Long filename entry.
    if (*dir_entry).lfn.rshv == 0x0F
        && (*dir_entry).lfn.reserved1 == 0x00
        && (*dir_entry).lfn.reserved2[0] == 0x00
    {
        let mut offset = (u32::from((*dir_entry).lfn.entry_seq) & 0x3F).wrapping_sub(1);
        offset = offset.wrapping_mul(13);
        let mut cont: u8 = 1;

        lfn_part(
            dir,
            (*dir_entry).lfn.name1.as_ptr(),
            10,
            &mut offset,
            &mut cont,
        );
        lfn_part(
            dir,
            (*dir_entry).lfn.name2.as_ptr(),
            12,
            &mut offset,
            &mut cont,
        );
        lfn_part(
            dir,
            (*dir_entry).lfn.name3.as_ptr(),
            4,
            &mut offset,
            &mut cont,
        );

        if ((*dir_entry).lfn.entry_seq & 0x40) != 0 {
            // Terminate-string flag.
            *core::ptr::addr_of_mut!((*dir).name[0]).add(offset as usize) = 0;
        }
        return 2;
    }

    // Short filename.
    let mut i: usize = 0;
    while i < 8 && (*dir_entry).sfn.name[i] != b' ' {
        (*dir).sname[i] = (*dir_entry).sfn.name[i];
        // NT-adaption for LaunchELF.
        if ((*dir_entry).sfn.reserved_nt & 0x08) != 0
            && (*dir).sname[i] >= b'A'
            && (*dir).sname[i] <= b'Z'
        {
            (*dir).sname[i] = (*dir).sname[i].wrapping_add(0x20);
        }
        i += 1;
    }
    let mut j: usize = 0;
    while j < 3 && (*dir_entry).sfn.ext[j] != b' ' {
        if j == 0 {
            (*dir).sname[i] = b'.';
            i += 1;
        }
        (*dir).sname[i + j] = (*dir_entry).sfn.ext[j];
        // NT-adaption for LaunchELF.
        if ((*dir_entry).sfn.reserved_nt & 0x10) != 0
            && (*dir).sname[i + j] >= b'A'
            && (*dir).sname[i + j] <= b'Z'
        {
            (*dir).sname[i + j] = (*dir).sname[i + j].wrapping_add(0x20);
        }
        j += 1;
    }
    (*dir).sname[i + j] = 0;
    if (*dir).name[0] == 0 {
        // Long name doesn't exist.
        let mut k = 0;
        while (*dir).sname[k] != 0 {
            (*dir).name[k] = (*dir).sname[k];
            k += 1;
        }
        (*dir).name[k] = 0;
    }
    (*dir).attr = (*dir_entry).sfn.attr;
    (*dir).size = get_ui32((*dir_entry).sfn.size.as_ptr());
    (*dir).cluster = if fat_type == FAT32 {
        get_ui32_2(
            (*dir_entry).sfn.cluster_l.as_ptr(),
            (*dir_entry).sfn.cluster_h.as_ptr(),
        )
    } else {
        get_ui16((*dir_entry).sfn.cluster_l.as_ptr())
    };

    1
}

/// `fat_setFatDirChain`: fill the seek cache of `fat_dir`.
pub unsafe fn fat_set_fat_dir_chain(fatd: *mut FatDriver, fat_dir: *mut FatDir) {
    let cbuf = core::ptr::addr_of_mut!((*fatd).cbuf[0]);
    let mut file_cluster = (*fat_dir).chain[0].cluster;
    if file_cluster < 2 {
        return;
    }

    let block_size = (*fat_dir).size / DIR_CHAIN_SIZE as u32;

    let mut next_chain: u8 = 1;
    let mut cluster_chain_start = 0;
    let mut j: u32 = 1;
    let mut file_size: u32 = 0;
    let mut index: u32 = 0;
    let mut i: u32 = 0;

    while next_chain != 0 {
        let chain_size = fat_get_cluster_chain(fatd, file_cluster, cbuf, MAX_DIR_CLUSTER as u32, 1);
        if chain_size >= 0 {
            if chain_size as u32 >= MAX_DIR_CLUSTER as u32 {
                file_cluster = *cbuf.add(MAX_DIR_CLUSTER - 1);
            } else {
                next_chain = 0;
            }
        } else {
            return;
        }

        i = cluster_chain_start;
        while i < chain_size as u32 {
            file_size += (*fatd).part_bpb.cluster_size as u32 * (*fatd).part_bpb.sector_size;
            while file_size >= j.wrapping_mul(block_size) && j < DIR_CHAIN_SIZE as u32 {
                (*fat_dir).chain[j as usize].cluster = *cbuf.add(i as usize);
                (*fat_dir).chain[j as usize].index = index;
                j += 1;
            }
            index += 1;
            i += 1;
        }
        cluster_chain_start = 1;
    }
    // Upstream reads cbuf[i - 1] after the loop (wraps when the chain is empty).
    (*fat_dir).last_cluster = *cbuf.wrapping_offset((i as isize).wrapping_sub(1));
}

/// `fat_setFatDir`: fill base attributes of one entry.
unsafe fn fat_set_fat_dir(
    fatd: *mut FatDriver,
    fat_dir: *mut FatDir,
    parent_dir_cluster: u32,
    dsfn: *mut crate::fat::FatDirentrySfn,
    dir: *mut FatDirentrySummary,
    get_cluster_info: i32,
) {
    let src_name: *const u8 = if (*dir).name[0] != 0 {
        (*dir).name.as_ptr()
    } else {
        (*dir).sname.as_ptr()
    };

    let dst_name = core::ptr::addr_of_mut!((*fat_dir).name[0]);
    let mut i: usize = 0;
    while *src_name.add(i) != 0 {
        *dst_name.add(i) = *src_name.add(i);
        i += 1;
    }
    *dst_name.add(i) = 0;

    (*fat_dir).attr = (*dir).attr;
    (*fat_dir).size = (*dir).size;

    // Created date: Day, Month, Year-low, Year-high.
    (*fat_dir).cdate[0] = (*dsfn).date_create[0] & 0x1F;
    (*fat_dir).cdate[1] =
        ((*dsfn).date_create[0] >> 5) + (((*dsfn).date_create[1] & 0x01) << 3);
    let mut y: u32 = 1980 + ((*dsfn).date_create[1] >> 1) as u32;
    (*fat_dir).cdate[2] = (y & 0xFF) as u8;
    (*fat_dir).cdate[3] = ((y & 0xFF00) >> 8) as u8;

    // Created time: Hours, Minutes, Seconds.
    (*fat_dir).ctime[0] = ((*dsfn).time_create[1] & 0xF8) >> 3;
    (*fat_dir).ctime[1] =
        (((*dsfn).time_create[1] & 0x07) << 3) + (((*dsfn).time_create[0] & 0xE0) >> 5);
    (*fat_dir).ctime[2] = ((*dsfn).time_create[0] & 0x1F) << 1;

    // Accessed date.
    (*fat_dir).adate[0] = (*dsfn).date_access[0] & 0x1F;
    (*fat_dir).adate[1] =
        ((*dsfn).date_access[0] >> 5) + (((*dsfn).date_access[1] & 0x01) << 3);
    y = 1980 + ((*dsfn).date_access[1] >> 1) as u32;
    (*fat_dir).adate[2] = (y & 0xFF) as u8;
    (*fat_dir).adate[3] = ((y & 0xFF00) >> 8) as u8;

    // Modified date.
    (*fat_dir).mdate[0] = (*dsfn).date_write[0] & 0x1F;
    (*fat_dir).mdate[1] =
        ((*dsfn).date_write[0] >> 5) + (((*dsfn).date_write[1] & 0x01) << 3);
    y = 1980 + ((*dsfn).date_write[1] >> 1) as u32;
    (*fat_dir).mdate[2] = (y & 0xFF) as u8;
    (*fat_dir).mdate[3] = ((y & 0xFF00) >> 8) as u8;

    // Modified time.
    (*fat_dir).mtime[0] = ((*dsfn).time_write[1] & 0xF8) >> 3;
    (*fat_dir).mtime[1] =
        (((*dsfn).time_write[1] & 0x07) << 3) + (((*dsfn).time_write[0] & 0xE0) >> 5);
    (*fat_dir).mtime[2] = ((*dsfn).time_write[0] & 0x1F) << 1;

    (*fat_dir).chain[0].cluster = (*dir).cluster;
    (*fat_dir).chain[0].index = 0;
    if get_cluster_info != 0 {
        fat_set_fat_dir_chain(fatd, fat_dir);
    }

    (*fat_dir).parent_dir_cluster = parent_dir_cluster;
    (*fat_dir).start_cluster = (*dir).cluster;
}

/// `fat_getDirentrySectorData`.
pub unsafe fn fat_get_direntry_sector_data(
    fatd: *mut FatDriver,
    start_cluster: *mut u32,
    start_sector: *mut u32,
    dir_sector: *mut u32,
) -> i32 {
    if *start_cluster == 0 && (*fatd).part_bpb.fat_type < FAT32 {
        // Root directory.
        *start_sector = (*fatd).part_bpb.root_dir_start;
        *dir_sector = (*fatd).part_bpb.root_size / ((*fatd).part_bpb.sector_size / 32);
        return 0;
    }
    if *start_cluster == 0 && (*fatd).part_bpb.fat_type == FAT32 {
        *start_cluster = (*fatd).part_bpb.root_dir_cluster;
    }
    *start_sector = fat_cluster2sector(&(*fatd).part_bpb, *start_cluster);
    let chain_size = fat_get_cluster_chain(
        fatd,
        *start_cluster,
        core::ptr::addr_of_mut!((*fatd).cbuf[0]),
        MAX_DIR_CLUSTER as u32,
        1,
    );
    if chain_size as u32 >= MAX_DIR_CLUSTER as u32 {
        return -EFAULT;
    } else if chain_size > 0 {
        *dir_sector = chain_size as u32 * (*fatd).part_bpb.cluster_size as u32;
    } else {
        return -EFAULT;
    }

    chain_size
}

/// `fat_getDirentryStartCluster`.
unsafe fn fat_get_direntry_start_cluster(
    fatd: *mut FatDriver,
    dir_name: *mut u8,
    start_cluster: *mut u32,
    fat_dir: *mut FatDir,
) -> i32 {
    let mut dir = FatDirentrySummary {
        attr: 0,
        name: [0; FAT_MAX_NAME],
        sname: [0; 13],
        size: 0,
        cluster: 0,
    };
    let mut start_sector: u32 = 0;
    let mut dir_sector: u32 = 0;
    let mut cont: u8 = 1;

    dir.sname[0] = 0;
    dir.name[0] = 0;

    let ret = fat_get_direntry_sector_data(fatd, start_cluster, &mut start_sector, &mut dir_sector);
    if ret < 0 {
        return ret;
    }

    let mut i: u32 = 0;
    while i < dir_sector && cont != 0 {
        let mut dir_pos: u32 = 0;

        // At cluster borders, get the correct sector from the chain buffer.
        if *start_cluster != 0 && (i % nz((*fatd).part_bpb.cluster_size as u32)) == 0 {
            start_sector = fat_cluster2sector(
                &(*fatd).part_bpb,
                *core::ptr::addr_of!((*fatd).cbuf[0])
                    .add((i / nz((*fatd).part_bpb.cluster_size as u32)) as usize),
            )
            .wrapping_sub(i);
        }

        let sbuf = match read_sector(fatd, start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };

        while cont != 0 && dir_pos < (*fatd).part_bpb.sector_size {
            let dir_entry = sbuf.add(dir_pos as usize) as *mut FatDirentry;
            cont = fat_get_direntry((*fatd).part_bpb.fat_type, dir_entry, &mut dir) as u8;
            if cont == 1 {
                // Short name entry.
                if (dir.attr & FAT_ATTR_VOLUME_LABEL) == 0 {
                    if str_equal(dir.sname.as_ptr(), dir_name) == 0
                        || str_equal(dir.name.as_ptr(), dir_name) == 0
                    {
                        if !fat_dir.is_null() {
                            fat_set_fat_dir(
                                fatd,
                                fat_dir,
                                *start_cluster,
                                core::ptr::addr_of_mut!((*dir_entry).sfn),
                                &mut dir,
                                1,
                            );
                        }
                        *start_cluster = dir.cluster;
                        return dir.attr as i32;
                    }
                }
                dir.sname[0] = 0;
                dir.name[0] = 0;
            }
            dir_pos += core::mem::size_of::<FatDirentry>() as u32;
        }
        i += 1;
    }

    -ENOENT
}

/// `fat_getFileStartCluster`.
pub unsafe fn fat_get_file_start_cluster(
    fatd: *mut FatDriver,
    fname: *const u8,
    start_cluster: *mut u32,
    fat_dir: *mut FatDir,
) -> i32 {
    let mut tmp_name = [0u8; FAT_MAX_NAME + 1];
    let tmp = core::ptr::addr_of_mut!(tmp_name[0]);
    let mut offset: usize = 0;
    let mut i: usize = 0;

    *start_cluster = 0;
    if !fat_dir.is_null() {
        core::ptr::write_bytes(fat_dir as *mut u8, 0, core::mem::size_of::<FatDir>());
        (*fat_dir).attr = FAT_ATTR_DIRECTORY;
    }
    if *fname.add(i) == b'/' {
        i += 1;
    }

    while *fname.add(i) != 0 {
        if *fname.add(i) == b'/' {
            *tmp.add(offset) = 0;
            let ret = fat_get_direntry_start_cluster(fatd, tmp, start_cluster, fat_dir);
            if ret < 0 {
                return -ENOENT;
            }
            offset = 0;
        } else {
            *tmp.add(offset) = *fname.add(i);
            offset += 1;
        }
        i += 1;
    }

    // The final file.
    *tmp.add(offset) = 0;
    if !fat_dir.is_null() {
        // If the last char was a slash, the name was already found.
        if offset == 0 {
            return 2;
        }
        let ret = fat_get_direntry_start_cluster(fatd, tmp, start_cluster, fat_dir);
        if ret < 0 {
            return ret;
        }
    }

    1
}

/// `fat_getClusterAtFilePos`.
pub unsafe fn fat_get_cluster_at_file_pos(
    fatd: *mut FatDriver,
    fat_dir: *mut FatDir,
    file_pos: u32,
    cluster: *mut u32,
    cluster_pos: *mut u32,
) {
    let block_size = (*fatd).part_bpb.cluster_size as u32 * (*fatd).part_bpb.sector_size;

    let mut j: usize = DIR_CHAIN_SIZE - 1;
    let mut i: usize = 0;
    while i < DIR_CHAIN_SIZE - 1 {
        if (*fat_dir).chain[i].index.wrapping_mul(block_size) <= file_pos
            && (*fat_dir).chain[i + 1].index.wrapping_mul(block_size) > file_pos
        {
            j = i;
            break;
        }
        i += 1;
    }
    *cluster = (*fat_dir).chain[j].cluster;
    *cluster_pos = (*fat_dir).chain[j].index.wrapping_mul(block_size);
}

/// `fat_readFile`.
pub unsafe fn fat_read_file(
    fatd: *mut FatDriver,
    fat_dir: *mut FatDir,
    file_pos: u32,
    buffer: *mut u8,
    mut size: u32,
) -> i32 {
    let mut file_cluster: u32 = 0;
    let mut cluster_pos: u32 = 0;
    fat_get_cluster_at_file_pos(fatd, fat_dir, file_pos, &mut file_cluster, &mut cluster_pos);

    let mut sector_skip = (file_pos.wrapping_sub(cluster_pos)) / (*fatd).part_bpb.sector_size;
    let mut cluster_skip = sector_skip / (*fatd).part_bpb.cluster_size as u32;
    sector_skip %= (*fatd).part_bpb.cluster_size as u32;
    let mut data_skip = file_pos % (*fatd).part_bpb.sector_size;
    let mut buffer_pos: u32 = 0;

    if file_cluster < 2 {
        return 0;
    }

    let mut buf_size: u32 = (*(*fatd).cache).sector_size;
    let mut next_chain: u8 = 1;
    let mut cluster_chain_start = 1;

    while next_chain != 0 && size > 0 {
        let mut chain_size = fat_get_cluster_chain(
            fatd,
            file_cluster,
            core::ptr::addr_of_mut!((*fatd).cbuf[0]),
            MAX_DIR_CLUSTER as u32,
            cluster_chain_start,
        );
        if chain_size < 0 {
            return chain_size;
        }

        cluster_chain_start = 0;
        if chain_size as u32 >= MAX_DIR_CLUSTER as u32 {
            file_cluster = *core::ptr::addr_of!((*fatd).cbuf[0]).add(MAX_DIR_CLUSTER - 1);
        } else {
            next_chain = 0;
        }
        while cluster_skip >= MAX_DIR_CLUSTER as u32 {
            chain_size = fat_get_cluster_chain(
                fatd,
                file_cluster,
                core::ptr::addr_of_mut!((*fatd).cbuf[0]),
                MAX_DIR_CLUSTER as u32,
                cluster_chain_start,
            );
            cluster_chain_start = 0;
            if chain_size as u32 >= MAX_DIR_CLUSTER as u32 {
                file_cluster = *core::ptr::addr_of!((*fatd).cbuf[0]).add(MAX_DIR_CLUSTER - 1);
            } else {
                next_chain = 0;
            }
            cluster_skip -= MAX_DIR_CLUSTER as u32;
        }

        let mut i = cluster_skip;
        while i < chain_size as u32 && size > 0 {
            let start_sector = fat_cluster2sector(
                &(*fatd).part_bpb,
                *core::ptr::addr_of!((*fatd).cbuf[0]).add(i as usize),
            );

            let mut j = sector_skip;
            while j < (*fatd).part_bpb.cluster_size as u32 && size > 0 {
                let sbuf = match read_sector(fatd, start_sector.wrapping_add(j)) {
                    Ok(p) => p,
                    Err(_) => return buffer_pos as i32,
                };

                if size < buf_size {
                    buf_size = size.wrapping_add(data_skip);
                }
                if buf_size > (*(*fatd).cache).sector_size {
                    buf_size = (*(*fatd).cache).sector_size;
                }
                core::ptr::copy_nonoverlapping(
                    sbuf.add(data_skip as usize),
                    buffer.add(buffer_pos as usize),
                    buf_size.wrapping_sub(data_skip) as usize,
                );
                size = size.wrapping_sub(buf_size - data_skip);
                buffer_pos = buffer_pos.wrapping_add(buf_size - data_skip);
                data_skip = 0;
                buf_size = (*(*fatd).cache).sector_size;
                j += 1;
            }

            sector_skip = 0;
            i += 1;
        }
        cluster_skip = 0;
    }

    buffer_pos as i32
}

/// `fat_getNextDirentry`.
pub unsafe fn fat_get_next_direntry(
    fatd: *mut FatDriver,
    fatdlist: *mut FatDirList,
    fat_dir: *mut FatDir,
) -> i32 {
    let mut dir = FatDirentrySummary {
        attr: 0,
        name: [0; FAT_MAX_NAME],
        sname: [0; 13],
        size: 0,
        cluster: 0,
    };
    let mut start_sector: u32 = 0;
    let mut dir_sector: u32 = 0;

    // The getFirst function was not called.
    if (*fatdlist).direntry_cluster == 0xFFFF_FFFF || fat_dir.is_null() {
        return -EFAULT;
    }

    let mut dir_cluster = (*fatdlist).direntry_cluster;

    dir.sname[0] = 0;
    dir.name[0] = 0;

    let ret = fat_get_direntry_sector_data(fatd, &mut dir_cluster, &mut start_sector, &mut dir_sector);
    if ret < 0 {
        return ret;
    }

    let mut cont: u8 = 1;
    let mut new_entry: u8 = 1;
    let mut dir_pos = ((*fatdlist).direntry_index as u32)
        .wrapping_mul(32)
        % (*fatd).part_bpb.sector_size;
    let mut i = (((*fatdlist).direntry_index as u32).wrapping_mul(32))
        / (*fatd).part_bpb.sector_size;
    while i < dir_sector && cont != 0 {
        // At cluster borders, get the correct sector from the chain buffer.
        if dir_cluster != 0
            && (new_entry != 0 || (i % nz((*fatd).part_bpb.cluster_size as u32)) == 0)
        {
            start_sector = fat_cluster2sector(
                &(*fatd).part_bpb,
                *core::ptr::addr_of!((*fatd).cbuf[0])
                    .add((i / nz((*fatd).part_bpb.cluster_size as u32)) as usize),
            )
            .wrapping_sub(i)
            .wrapping_add(i % nz((*fatd).part_bpb.cluster_size as u32));
            new_entry = 0;
        }

        let sbuf = match read_sector(fatd, start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };

        while cont != 0 && dir_pos < (*fatd).part_bpb.sector_size {
            let dir_entry = sbuf.add(dir_pos as usize) as *mut FatDirentry;
            cont = fat_get_direntry((*fatd).part_bpb.fat_type, dir_entry, &mut dir) as u8;
            (*fatdlist).direntry_index += 1;
            if cont == 1 {
                fat_set_fat_dir(
                    fatd,
                    fat_dir,
                    dir_cluster,
                    core::ptr::addr_of_mut!((*dir_entry).sfn),
                    &mut dir,
                    0,
                );
                return 1;
            }
            dir_pos += core::mem::size_of::<FatDirentry>() as u32;
        }
        dir_pos = 0;
        i += 1;
    }

    // No more entries.
    (*fatdlist).direntry_cluster = 0xFFFF_FFFF;
    0
}

/// `fat_getFirstDirentry`.
pub unsafe fn fat_get_first_direntry(
    fatd: *mut FatDriver,
    dir_name: *const u8,
    fatdlist: *mut FatDirList,
    fat_dir_host: *mut FatDir,
    fat_dir: *mut FatDir,
) -> i32 {
    let mut start_cluster: u32 = 0;

    let ret = fat_get_file_start_cluster(fatd, dir_name, &mut start_cluster, fat_dir_host);
    if ret < 0 {
        return -ENOENT;
    }
    // Check that the entry is a directory.
    if ((*fat_dir_host).attr & FAT_ATTR_DIRECTORY) == 0 {
        return -ENOTDIR;
    }
    (*fatdlist).direntry_cluster = start_cluster;
    (*fatdlist).direntry_index = 0;
    fat_get_next_direntry(fatd, fatdlist, fat_dir)
}

/// `fat_mount`: attach `dev` (with its cache) and read its boot sector.
pub unsafe fn fat_mount(dev: *mut c_void, cache: *mut CacheSet, start: u32, _count: u32) -> i32 {
    let mut fatd: *mut FatDriver = core::ptr::null_mut();

    let mut i = 0;
    while i < NUM_DRIVES && fatd.is_null() {
        let slot = fatd_slot(i);
        if (*slot).is_null() {
            *slot = kmalloc(core::mem::size_of::<FatDriver>() as u32) as *mut FatDriver;
            if !(*slot).is_null() {
                core::ptr::write_bytes(*slot as *mut u8, 0, core::mem::size_of::<FatDriver>());
                (*(*slot)).dev = core::ptr::null_mut();
            }
            fatd = *slot;
        } else if (*(*slot)).dev.is_null() {
            fatd = *slot;
        }
        i += 1;
    }

    if fatd.is_null() {
        return -1;
    }

    if !(*fatd).dev.is_null() {
        fat_force_unmount((*fatd).dev);
    }

    if fat_get_partition_boot_sector(cache, start, core::ptr::addr_of_mut!((*fatd).part_bpb)) < 0 {
        return -1;
    }

    (*fatd).dev = dev;
    (*fatd).cache = cache;
    (*fatd).de_idx = 0;
    (*fatd).cl_stack_index = 0;
    (*fatd).cl_stack_last = 0;
    (*fatd).last_chain_cluster = 0xFFFF_FFFF;
    (*fatd).last_chain_result = -1;
    0
}

/// `fat_forceUnmount`.
pub unsafe fn fat_force_unmount(dev: *mut c_void) {
    let mut i = 0;
    while i < NUM_DRIVES {
        let slot = fatd_slot(i);
        if !(*slot).is_null() && (*(*slot)).dev == dev {
            *slot = core::ptr::null_mut();
        }
        i += 1;
    }
}

/// `fat_getData`.
pub unsafe fn fat_get_data(device: i32) -> *mut FatDriver {
    if device < 0 || device as usize >= NUM_DRIVES {
        return core::ptr::null_mut();
    }
    let slot = fatd_slot(device as usize);
    if (*slot).is_null() || (*(*slot)).dev.is_null() {
        return core::ptr::null_mut();
    }
    *slot
}
