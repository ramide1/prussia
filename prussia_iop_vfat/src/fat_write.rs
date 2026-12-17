//! FAT write support (`fat_write.c`): free-cluster stack, FAT record
//! updates, directory-space management (create/enlarge/delete/rename)
//! and file writes.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev; by Marek
//! Olejnik). The `BUILDING_USBHDFSD` raw-write flavour is not built
//! (Prussia ports `usbmass_bd` instead; see `prussia_iop_usbhdfsd`):
//! writes go through the sector cache, as in the generic upstream
//! build used by `IEEE1394_disk`. `XPRINTF`/`M_DEBUG` diagnostics are
//! omitted.

use prussia_iop_rt::imports::{sceCdReadClock, CdClock};

use crate::common::{get_ui16, get_ui32, get_ui32_2, nz};
use crate::fat::{
    FatDirentry, FatDirentryLfn, FatDirentrySfn, FatDirentrySummary, FAT12, FAT16, FAT32,
    FAT_MAX_NAME, FAT_MAX_PATH,
};
use crate::fat_driver::{
    cl_stack_slot, fat_cluster2sector, fat_get_cluster_at_file_pos, fat_get_cluster_chain,
    fat_get_cluster_record12, fat_get_direntry, fat_get_direntry_sector_data,
    fat_get_file_start_cluster, fat_invalidate_last_chain_result, str_equal, FatDir, FatDriver,
    DIR_MASK_SIZE, FAT_ATTR_ARCHIVE, FAT_ATTR_DIRECTORY, FAT_ATTR_READONLY, FAT_ATTR_VOLUME_LABEL,
    MAX_CLUSTER_STACK, MAX_DIR_CLUSTER, SEQ_MASK_SIZE,
};
use crate::scache::{scache_flush_sectors, scache_read_sector, scache_write_sector};

const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EACCES: i32 = 13;
const EFAULT: i32 = 14;
const EEXIST: i32 = 17;
const EISDIR: i32 = 21;
const EINVAL: i32 = 22;
const ENOSPC: i32 = 28;
const EMLINK: i32 = 31;
const ENAMETOOLONG: i32 = 91;
const ENOTEMPTY: i32 = 90;
const ENOTDIR: i32 = 20;

const DATE_CREATE: i32 = 1;
const DATE_MODIFY: i32 = 2;

// --- device access ------------------------------------------------------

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

/// Mark one cached sector as written.
unsafe fn write_sector(fatd: *mut FatDriver, sector: u32) -> i32 {
    scache_write_sector((*fatd).cache, sector)
}

/// Write back every dirty cached sector.
unsafe fn flush_sectors(fatd: *mut FatDriver) -> i32 {
    scache_flush_sectors(&mut *(*fatd).cache)
}

#[inline(always)]
unsafe fn sector_size(fatd: *mut FatDriver) -> u32 {
    (*(*fatd).cache).sector_size
}

// --- C string helpers ---------------------------------------------------

unsafe fn c_strlen(s: *const u8) -> usize {
    let mut i = 0;
    while *s.add(i) != 0 {
        i += 1;
    }
    i
}

unsafe fn c_strcpy(dst: *mut u8, src: *const u8) {
    let mut i = 0;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return;
        }
        i += 1;
    }
}

/// `strncpy`: copies at most `n` bytes, zero-padding the rest.
unsafe fn c_strncpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        let c = *src.add(i);
        *dst.add(i) = c;
        i += 1;
        if c == 0 {
            break;
        }
    }
    while i < n {
        *dst.add(i) = 0;
        i += 1;
    }
}

unsafe fn c_memcmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let x = *a.add(i);
        let y = *b.add(i);
        if x != y {
            return x as i32 - y as i32;
        }
        i += 1;
    }
    0
}

/// `strtol(s, NULL, 10)`.
unsafe fn c_strtol10(s: *const u8) -> i32 {
    let mut p = s;
    while *p == b' ' || *p == b'\t' {
        p = p.add(1);
    }
    let mut negative = false;
    if *p == b'-' {
        negative = true;
        p = p.add(1);
    } else if *p == b'+' {
        p = p.add(1);
    }
    let mut value: i32 = 0;
    while *p >= b'0' && *p <= b'9' {
        value = value
            .wrapping_mul(10)
            .wrapping_add((*p - b'0') as i32);
        p = p.add(1);
    }
    if negative {
        value.wrapping_neg()
    } else {
        value
    }
}

/// `sprintf(buf, "%d", value)`; returns the length.
unsafe fn format_i32(buf: *mut u8, value: i32) -> usize {
    let mut tmp = [0u8; 12];
    let mut len = 0;
    let mut v = value as u32;
    let negative = value < 0;
    if negative {
        v = (value as i64).unsigned_abs() as u32;
    }
    if v == 0 {
        tmp[0] = b'0';
        len = 1;
    } else {
        while v != 0 && len < tmp.len() {
            tmp[len] = b'0' + (v % 10) as u8;
            v /= 10;
            len += 1;
        }
    }
    let mut out = 0;
    if negative {
        *buf = b'-';
        out = 1;
    }
    let mut i = len;
    while i > 0 {
        i -= 1;
        *buf.add(out) = tmp[i];
        out += 1;
    }
    *buf.add(out) = 0;
    out
}

#[inline(always)]
fn toupper(c: u8) -> u8 {
    if c >= b'a' && c <= b'z' {
        c - 32
    } else {
        c
    }
}

/// `btoi`: packed BCD to integer.
fn btoi(bcd: u8) -> i32 {
    ((bcd >> 4) as i32) * 10 + (bcd & 0x0F) as i32
}

// --- cluster stack ------------------------------------------------------

/// Reorder (swap) the cluster stack records.
fn swap_cl_stack(fatd: *mut FatDriver, start_index: i32, end_index: i32) {
    let mut size = end_index - start_index;
    if size < 2 {
        return;
    }

    size /= 2;
    let mut i = 0;
    while i < size {
        let offset1 = start_index + i;
        let offset2 = end_index - 1 - i;
        unsafe {
            let tmp = *cl_stack_slot(fatd, offset1);
            *cl_stack_slot(fatd, offset1) = *cl_stack_slot(fatd, offset2);
            *cl_stack_slot(fatd, offset2) = tmp;
        }
        i += 1;
    }
}

/// Scan FAT12 for free clusters and store them in the cluster stack.
unsafe fn fat_read_empty_clusters12(fatd: *mut FatDriver) -> i32 {
    let old_cl_stack_index = (*fatd).cl_stack_index;

    let mut last_fat_sector: i32 = -1;
    let mut cluster = (*fatd).cl_stack_last;
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let mut xbuf = [0u8; 4];

    let size = nz(sector_size(fatd));

    while ((*fatd).cl_stack_index as usize) < MAX_CLUSTER_STACK {
        let record_offset = cluster.wrapping_mul(3) / 2;
        let fat_sector = record_offset / size;
        let mut sector_span = 0;
        if (record_offset % size) == (size - 1) {
            sector_span = 1;
        }
        if last_fat_sector != fat_sector as i32 || sector_span != 0 {
            let base = (*fatd)
                .part_bpb
                .part_start
                .wrapping_add((*fatd).part_bpb.res_sectors)
                .wrapping_add(fat_sector);
            sbuf = match read_sector(fatd, base) {
                Ok(p) => p,
                Err(_) => return -EIO,
            };
            last_fat_sector = fat_sector as i32;

            if sector_span != 0 {
                xbuf[0] = *sbuf.add((size - 2) as usize);
                xbuf[1] = *sbuf.add((size - 1) as usize);
                sbuf = match read_sector(fatd, base.wrapping_add(1)) {
                    Ok(p) => p,
                    Err(_) => return -EIO,
                };
                xbuf[2] = *sbuf;
                xbuf[3] = *sbuf.add(1);
            }
        }
        let cluster_value = if sector_span != 0 {
            fat_get_cluster_record12(
                xbuf.as_ptr().add((record_offset % size) as usize - (size as usize - 2)),
                (cluster % 2) as i32,
            )
        } else {
            fat_get_cluster_record12(sbuf.add((record_offset % size) as usize), (cluster % 2) as i32)
        };
        if cluster_value == 0 {
            (*fatd).cl_stack_last = cluster;
            *cl_stack_slot(fatd, (*fatd).cl_stack_index) = cluster;
            (*fatd).cl_stack_index += 1;
        }
        cluster = cluster.wrapping_add(1);
    }

    // LIFO stack filled FIFO: reverse to keep the natural order.
    swap_cl_stack(fatd, old_cl_stack_index, (*fatd).cl_stack_index);
    (*fatd).cl_stack_index
}

/// Scan FAT32 for free clusters and store them in the cluster stack.
unsafe fn fat_read_empty_clusters32(fatd: *mut FatDriver) -> i32 {
    let old_cl_stack_index = (*fatd).cl_stack_index;

    let index_count = nz(sector_size(fatd) / 4);
    let sector_skip = (*fatd).cl_stack_last / index_count;
    let mut record_skip = (*fatd).cl_stack_last % index_count;

    let fat_start_sector = (*fatd)
        .part_bpb
        .part_start
        .wrapping_add((*fatd).part_bpb.res_sectors);

    let mut i = sector_skip;
    while i < (*fatd).part_bpb.fat_size && ((*fatd).cl_stack_index as usize) < MAX_CLUSTER_STACK {
        let sbuf = match read_sector(fatd, fat_start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        let mut j = record_skip;
        while j < index_count && ((*fatd).cl_stack_index as usize) < MAX_CLUSTER_STACK {
            let cluster = get_ui32(sbuf.add((j * 4) as usize));
            if cluster == 0 {
                let cluster_value = i.wrapping_mul(index_count).wrapping_add(j);
                if cluster_value < 0xFFFF_FF7 {
                    (*fatd).cl_stack_last = cluster_value;
                    *cl_stack_slot(fatd, (*fatd).cl_stack_index) = cluster_value;
                    (*fatd).cl_stack_index += 1;
                }
            }
            j += 1;
        }
        record_skip = 0;
        i += 1;
    }

    swap_cl_stack(fatd, old_cl_stack_index, (*fatd).cl_stack_index);
    (*fatd).cl_stack_index
}

/// Scan FAT16 for free clusters and store them in the cluster stack.
unsafe fn fat_read_empty_clusters16(fatd: *mut FatDriver) -> i32 {
    let old_cl_stack_index = (*fatd).cl_stack_index;

    let index_count = nz(sector_size(fatd) / 2);
    let sector_skip = (*fatd).cl_stack_last / index_count;
    let mut record_skip = (*fatd).cl_stack_last % index_count;

    let fat_start_sector = (*fatd)
        .part_bpb
        .part_start
        .wrapping_add((*fatd).part_bpb.res_sectors);

    let mut i = sector_skip;
    while i < (*fatd).part_bpb.fat_size && ((*fatd).cl_stack_index as usize) < MAX_CLUSTER_STACK {
        let sbuf = match read_sector(fatd, fat_start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        let mut j = record_skip;
        while j < index_count && ((*fatd).cl_stack_index as usize) < MAX_CLUSTER_STACK {
            let cluster = get_ui16(sbuf.add((j * 2) as usize));
            if cluster == 0 {
                (*fatd).cl_stack_last = i.wrapping_mul(index_count).wrapping_add(j);
                *cl_stack_slot(fatd, (*fatd).cl_stack_index) = (*fatd).cl_stack_last;
                (*fatd).cl_stack_index += 1;
            }
            j += 1;
        }
        record_skip = 0;
        i += 1;
    }

    swap_cl_stack(fatd, old_cl_stack_index, (*fatd).cl_stack_index);
    (*fatd).cl_stack_index
}

/// Scan the FAT for free clusters and store them in the cluster stack.
unsafe fn fat_read_empty_clusters(fatd: *mut FatDriver) -> i32 {
    match (*fatd).part_bpb.fat_type {
        FAT12 => fat_read_empty_clusters12(fatd),
        FAT16 => fat_read_empty_clusters16(fatd),
        FAT32 => fat_read_empty_clusters32(fatd),
        _ => -1,
    }
}

// --- FAT record updates -------------------------------------------------

/// Set a single FAT12 cluster record in `buf`.
unsafe fn fat_set_cluster_record12(buf: *mut u8, cluster: u32, type_: i32) {
    if type_ != 0 {
        *buf = (*buf & 0x0F) + (((cluster & 0x0F) << 4) as u8);
        *buf.add(1) = ((cluster & 0xFF0) >> 4) as u8;
    } else {
        *buf = (cluster & 0xFF) as u8;
        *buf.add(1) = (*buf.add(1) & 0xF0) + (((cluster & 0xF00) >> 8) as u8);
    }
}

unsafe fn fat_set_cluster_record12_part1(buf: *mut u8, cluster: u32, type_: i32) {
    if type_ != 0 {
        *buf = (*buf & 0x0F) + (((cluster & 0x0F) << 4) as u8);
    } else {
        *buf = (cluster & 0xFF) as u8;
    }
}

unsafe fn fat_set_cluster_record12_part2(buf: *mut u8, cluster: u32, type_: i32) {
    if type_ != 0 {
        *buf = ((cluster & 0xFF0) >> 4) as u8;
    } else {
        *buf = (*buf & 0xF0) + (((cluster & 0xF00) >> 8) as u8);
    }
}

/// Save a value at the FAT12 cluster record (all FAT copies).
unsafe fn fat_save_cluster_record12(
    fatd: *mut FatDriver,
    current_cluster: u32,
    value: u32,
) -> i32 {
    let mut ret: i32 = -1;
    let record_offset = current_cluster.wrapping_mul(3) / 2;
    let size = nz(sector_size(fatd));

    let mut fat_number = 0u8;
    while fat_number < (*fatd).part_bpb.fat_count {
        let mut fat_sector = (*fatd)
            .part_bpb
            .part_start
            .wrapping_add((*fatd).part_bpb.res_sectors)
            .wrapping_add((fat_number as u32).wrapping_mul((*fatd).part_bpb.fat_size));
        fat_sector = fat_sector.wrapping_add(record_offset / size);

        let mut sector_span = size.wrapping_sub(record_offset % size);
        if sector_span > 1 {
            sector_span = 0;
        }
        let record_type = (current_cluster % 2) as i32;

        let mut sbuf = match read_sector(fatd, fat_sector) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        if sector_span == 0 {
            fat_set_cluster_record12(
                sbuf.add((record_offset % size) as usize),
                value,
                record_type,
            );
            ret = write_sector(fatd, fat_sector);
            if ret < 0 {
                return -EIO;
            }
        } else {
            // The record is split across two sectors.
            fat_set_cluster_record12_part1(
                sbuf.add((record_offset % size) as usize),
                value,
                record_type,
            );
            ret = write_sector(fatd, fat_sector);
            if ret < 0 {
                return -EIO;
            }
            fat_sector = fat_sector.wrapping_add(1);
            sbuf = match read_sector(fatd, fat_sector) {
                Ok(p) => p,
                Err(_) => return -EIO,
            };
            fat_set_cluster_record12_part2(sbuf, value, record_type);
            ret = write_sector(fatd, fat_sector);
            if ret < 0 {
                return -EIO;
            }
        }
        fat_number += 1;
    }
    ret
}

/// Save a value at the FAT16 cluster record (all FAT copies).
unsafe fn fat_save_cluster_record16(
    fatd: *mut FatDriver,
    current_cluster: u32,
    value: u32,
) -> i32 {
    let mut ret: i32 = -1;
    let index_count = nz(sector_size(fatd) / 2);

    let mut fat_number = 0u8;
    while fat_number < (*fatd).part_bpb.fat_count {
        let mut fat_sector = (*fatd)
            .part_bpb
            .part_start
            .wrapping_add((*fatd).part_bpb.res_sectors)
            .wrapping_add((fat_number as u32).wrapping_mul((*fatd).part_bpb.fat_size));
        fat_sector = fat_sector.wrapping_add(current_cluster / index_count);

        let sbuf = match read_sector(fatd, fat_sector) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        let mut i = (current_cluster % index_count) * 2;
        *sbuf.add(i as usize) = (value & 0xFF) as u8;
        i += 1;
        *sbuf.add(i as usize) = ((value & 0xFF00) >> 8) as u8;
        ret = write_sector(fatd, fat_sector);
        if ret < 0 {
            return -EIO;
        }
        fat_number += 1;
    }
    ret
}

/// Save a value at the FAT32 cluster record (all FAT copies).
unsafe fn fat_save_cluster_record32(
    fatd: *mut FatDriver,
    current_cluster: u32,
    value: u32,
) -> i32 {
    let mut ret: i32 = -1;
    let index_count = nz(sector_size(fatd) / 4);

    let mut fat_number = 0u8;
    while fat_number < (*fatd).part_bpb.fat_count {
        let mut fat_sector = (*fatd)
            .part_bpb
            .part_start
            .wrapping_add((*fatd).part_bpb.res_sectors)
            .wrapping_add((fat_number as u32).wrapping_mul((*fatd).part_bpb.fat_size));
        fat_sector = fat_sector.wrapping_add(current_cluster / index_count);

        let sbuf = match read_sector(fatd, fat_sector) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        let mut i = (current_cluster % index_count) * 4;
        *sbuf.add(i as usize) = (value & 0xFF) as u8;
        i += 1;
        *sbuf.add(i as usize) = ((value & 0xFF00) >> 8) as u8;
        i += 1;
        *sbuf.add(i as usize) = ((value & 0xFF_0000) >> 16) as u8;
        i += 1;
        *sbuf.add(i as usize) = (*sbuf.add(i as usize) & 0xF0) + (((value >> 24) & 0x0F) as u8);
        ret = write_sector(fatd, fat_sector);
        if ret < 0 {
            return -EIO;
        }
        fat_number += 1;
    }
    ret
}

/// Append (and write) a cluster chain to the FAT table.
unsafe fn fat_append_cluster_chain(
    fatd: *mut FatDriver,
    current_cluster: u32,
    end_cluster: u32,
) -> i32 {
    match (*fatd).part_bpb.fat_type {
        FAT12 => {
            let ret = fat_save_cluster_record12(fatd, current_cluster, end_cluster);
            if ret < 0 {
                return ret;
            }
            fat_save_cluster_record12(fatd, end_cluster, 0xFFF)
        }
        FAT16 => {
            let ret = fat_save_cluster_record16(fatd, current_cluster, end_cluster);
            if ret < 0 {
                return ret;
            }
            fat_save_cluster_record16(fatd, end_cluster, 0xFFFF)
        }
        FAT32 => {
            let ret = fat_save_cluster_record32(fatd, current_cluster, end_cluster);
            if ret < 0 {
                return ret;
            }
            fat_save_cluster_record32(fatd, end_cluster, 0x0FFF_FFFF)
        }
        _ => -1,
    }
}

/// Create a new cluster chain (single cluster) at `cluster`.
unsafe fn fat_create_cluster_chain(fatd: *mut FatDriver, cluster: u32) -> i32 {
    match (*fatd).part_bpb.fat_type {
        FAT12 => fat_save_cluster_record12(fatd, cluster, 0xFFF),
        FAT16 => fat_save_cluster_record16(fatd, cluster, 0xFFFF),
        FAT32 => fat_save_cluster_record32(fatd, cluster, 0x0FFF_FFFF),
        _ => -EFAULT,
    }
}

/// Modify the cluster record in the FAT table.
unsafe fn fat_modify_cluster_chain(fatd: *mut FatDriver, cluster: u32, value: u32) -> i32 {
    match (*fatd).part_bpb.fat_type {
        FAT12 => fat_save_cluster_record12(fatd, cluster, value),
        FAT16 => fat_save_cluster_record16(fatd, cluster, value),
        FAT32 => fat_save_cluster_record32(fatd, cluster, value),
        _ => -EFAULT,
    }
}

/// Delete the cluster chain starting at `cluster`.
unsafe fn fat_delete_cluster_chain(fatd: *mut FatDriver, mut cluster: u32) -> i32 {
    if cluster < 2 {
        return -EFAULT;
    }

    let cbuf = core::ptr::addr_of_mut!((*fatd).cbuf[0]);

    let mut cont = 1;
    while cont != 0 {
        let size = fat_get_cluster_chain(fatd, cluster, cbuf, MAX_DIR_CLUSTER as u32, 1);
        let end = size - 1; // do not delete the last cluster in the chain buffer

        let mut i = 0;
        while i < end {
            let ret = fat_modify_cluster_chain(fatd, *cbuf.wrapping_offset(i as isize), 0);
            if ret < 0 {
                return ret;
            }
            i += 1;
        }
        if size == MAX_DIR_CLUSTER as i32 {
            cluster = *cbuf.wrapping_offset(end as isize);
        } else {
            let ret = fat_modify_cluster_chain(fatd, *cbuf.wrapping_offset(end as isize), 0);
            if ret < 0 {
                return ret;
            }
            cont = 0;
        }
        fat_invalidate_last_chain_result(fatd);
    }
    1
}

/// Get one empty cluster from the cluster stack and append it to the chain.
unsafe fn fat_get_free_cluster(fatd: *mut FatDriver, current_cluster: u32) -> u32 {
    if (*fatd).cl_stack_index <= 0 {
        (*fatd).cl_stack_index = 0;
        let ret = fat_read_empty_clusters(fatd);
        if ret <= 0 {
            return 0;
        }
        (*fatd).cl_stack_index = ret;
    }

    (*fatd).cl_stack_index -= 1;
    let result = *cl_stack_slot(fatd, (*fatd).cl_stack_index);

    let ret = if current_cluster != 0 {
        fat_append_cluster_chain(fatd, current_cluster, result)
    } else {
        fat_create_cluster_chain(fatd, result)
    };
    if ret < 0 {
        return 0;
    }
    result
}

// --- directory entries --------------------------------------------------

/// Number of direntry positions the long name takes (LFN entries only).
unsafe fn get_direntry_size(lname: *const u8) -> i32 {
    let len = c_strlen(lname);
    let mut result = len / 13;
    if len % 13 > 0 {
        result += 1;
    }
    result as i32
}

/// Compute the checksum of the short filename.
unsafe fn compute_name_checksum(sname: *const u8) -> u8 {
    let mut result: u8 = 0;
    let mut i = 0;
    while i < 11 {
        result = 0x80u8
            .wrapping_mul(result & 1)
            .wrapping_add(result >> 1);
        result = result.wrapping_add(*sname.add(i));
        i += 1;
    }
    result
}

/// Fill one LFN direntry.
unsafe fn set_lfn_entry(
    lname: *const u8,
    name_size: usize,
    chsum: u8,
    dlfn: *mut FatDirentryLfn,
    part: i32,
    max_part: i32,
) {
    let name_start = 13 * (part - 1);
    let mut j = name_size as i32 - name_start;
    if j > 13 {
        j = 13;
    }

    let mut name = [0u8; 26];
    let mut i = 0;
    while i < j {
        name[(i * 2) as usize] = *lname.add((name_start + i) as usize);
        name[(i * 2 + 1) as usize] = 0;
        i += 1;
    }
    while i < 13 {
        if i == j {
            name[(i * 2) as usize] = 0;
            name[(i * 2 + 1) as usize] = 0;
        } else {
            name[(i * 2) as usize] = 0xFF;
            name[(i * 2 + 1) as usize] = 0xFF;
        }
        i += 1;
    }

    (*dlfn).entry_seq = part as u8;
    if max_part == part {
        (*dlfn).entry_seq |= 0x40;
    }
    (*dlfn).checksum = chsum;
    let mut i = 0;
    while i < 10 {
        (*dlfn).name1[i] = name[i];
        i += 1;
    }
    i = 0;
    while i < 12 {
        (*dlfn).name2[i] = name[i + 10];
        i += 1;
    }
    i = 0;
    while i < 4 {
        (*dlfn).name3[i] = name[i + 22];
        i += 1;
    }
    (*dlfn).rshv = 0x0F;
    (*dlfn).reserved1 = 0;
    (*dlfn).reserved2[0] = 0;
    (*dlfn).reserved2[1] = 0;
}

/// Update an SFN direntry with the DATE and TIME fields.
unsafe fn set_sfn_date(dsfn: *mut FatDirentrySfn, mode: i32) {
    let mut cdtime = CdClock::default();
    let (year, month, day, hour, minute, sec) =
        if sceCdReadClock(&mut cdtime) != 0 && cdtime.stat == 0 {
            (
                btoi(cdtime.year) + 2000,
                btoi(cdtime.month & 0x7F), // Ignore the century bit.
                btoi(cdtime.day),
                btoi(cdtime.hour),
                btoi(cdtime.minute),
                btoi(cdtime.second),
            )
        } else {
            (2005, 1, 6, 14, 12, 10)
        };

    if dsfn.is_null() || mode == 0 {
        return;
    }

    let mut tmp_clk = [0u8; 4];
    tmp_clk[0] = ((sec / 2) & 0x1F) as u8;
    tmp_clk[0] = tmp_clk[0].wrapping_add(((minute & 0x07) << 5) as u8);
    tmp_clk[1] = ((minute & 0x38) >> 3) as u8;
    tmp_clk[1] = tmp_clk[1].wrapping_add(((hour & 0x1F) << 3) as u8);

    tmp_clk[2] = (day & 0x1F) as u8;
    tmp_clk[2] = tmp_clk[2].wrapping_add(((month & 0x07) << 5) as u8);
    tmp_clk[3] = ((month & 0x08) >> 3) as u8;
    tmp_clk[3] = tmp_clk[3].wrapping_add((((year - 1980) & 0x7F) << 1) as u8);

    if (mode & DATE_CREATE) != 0 {
        (*dsfn).time_create[0] = tmp_clk[0];
        (*dsfn).time_create[1] = tmp_clk[1];
        (*dsfn).date_create[0] = tmp_clk[2];
        (*dsfn).date_create[1] = tmp_clk[3];
        (*dsfn).date_access[0] = tmp_clk[2];
        (*dsfn).date_access[1] = tmp_clk[3];
    }
    if (mode & DATE_MODIFY) != 0 {
        (*dsfn).time_write[0] = tmp_clk[0];
        (*dsfn).time_write[1] = tmp_clk[1];
        (*dsfn).date_write[0] = tmp_clk[2];
        (*dsfn).date_write[1] = tmp_clk[3];
    }
}

/// Fill an SFN direntry.
unsafe fn set_sfn_entry(
    short_name: *const u8,
    directory: i8,
    dsfn: *mut FatDirentrySfn,
    cluster: u32,
) {
    let mut i = 0;
    while i < 8 {
        (*dsfn).name[i] = *short_name.add(i);
        i += 1;
    }
    i = 0;
    while i < 3 {
        (*dsfn).ext[i] = *short_name.add(i + 8);
        i += 1;
    }

    if directory > 0 {
        (*dsfn).attr = FAT_ATTR_DIRECTORY;
    } else {
        (*dsfn).attr = FAT_ATTR_ARCHIVE;
    }
    (*dsfn).reserved_nt = 0;
    (*dsfn).cluster_h[0] = ((cluster & 0xFF_0000) >> 16) as u8;
    (*dsfn).cluster_h[1] = ((cluster & 0xFF00_0000) >> 24) as u8;
    (*dsfn).cluster_l[0] = (cluster & 0xFF) as u8;
    (*dsfn).cluster_l[1] = ((cluster & 0xFF00) >> 8) as u8;

    i = 0;
    while i < 4 {
        (*dsfn).size[i] = 0;
        i += 1;
    }

    set_sfn_date(dsfn, DATE_CREATE | DATE_MODIFY);
}

/// Fill an SFN direntry from an existing one, changing only the name.
unsafe fn set_sfn_entry_from_old(
    short_name: *const u8,
    dsfn: *mut FatDirentrySfn,
    orig_dsfn: *const FatDirentrySfn,
) {
    core::ptr::copy_nonoverlapping(
        orig_dsfn as *const u8,
        dsfn as *mut u8,
        core::mem::size_of::<FatDirentrySfn>(),
    );
    let mut i = 0;
    while i < 8 {
        (*dsfn).name[i] = *short_name.add(i);
        i += 1;
    }
    i = 0;
    while i < 3 {
        (*dsfn).ext[i] = *short_name.add(i + 8);
        i += 1;
    }
}

/// Squeeze a long name into the 8.3 short-name boundaries.
///
/// Returns 0 if the long name fits, 1 if it has to be sequenced
/// (`INFORM~1.TXT`), or < 0 for an invalid name.
unsafe fn create_short_name_mask(lname: *mut u8, sname: *mut u8) -> i32 {
    if *lname == b'.' && (*lname.add(1) == 0 || (*lname.add(1) == b'.' && *lname.add(2) == 0)) {
        return -EINVAL;
    }

    let mut fit = 0;
    let mut i = 0;
    while i < 11 {
        *sname.add(i) = b' ';
        i += 1;
    }

    // Count dots and spaces in the long name.
    let mut j = 0;
    i = 0;
    while *lname.add(i) != 0 {
        if *lname.add(i) == b'.' {
            j += 1;
        } else if *lname.add(i) == b' ' {
            j += 2;
        }
        i += 1;
    }
    if j <= 1 {
        fit += 1;
    }

    // Store the name.
    i = 0;
    while *lname.add(i) != 0 && *lname.add(i) != b'.' && i < 8 {
        *sname.add(i) = toupper(*lname.add(i));
        if *sname.add(i) == b' ' {
            *sname.add(i) = b'_';
        }
        i += 1;
    }
    if *lname.add(i) == b'.' || *lname.add(i) == 0 {
        fit += 1;
    }

    // Find the last dot (extension).
    let size = c_strlen(lname) as isize - 1;
    let mut k = size;
    while k > 0 && *lname.offset(k) != b'.' {
        k -= 1;
    }
    if k >= 0 && *lname.offset(k) == b'.' {
        k += 1;
        let mut e = 0;
        while *lname.offset(k) != 0 && e < 3 {
            *sname.add(e + 8) = toupper(*lname.offset(k));
            k += 1;
            e += 1;
        }
        if *lname.offset(k) == 0 {
            fit += 1;
        }
    } else {
        fit += 1;
    }

    if fit == 3 {
        return 0;
    }

    i = 0;
    while i < 8 {
        if *sname.add(i) == b' ' {
            *sname.add(i) = b'_';
        }
        i += 1;
    }
    1
}

/// Separate path and filename.
unsafe fn separate_path_and_name(fname: *const u8, path: *mut u8, name: *mut u8) -> i32 {
    let len = c_strlen(fname);

    // Last path separator.
    let mut sep: isize = -1;
    let mut i = len as isize - 1;
    while i >= 0 {
        if *fname.offset(i) == b'/' {
            sep = i;
            break;
        }
        i -= 1;
    }
    let np = if sep < 0 { fname } else { fname.offset(sep + 1) };

    if c_strlen(np) >= FAT_MAX_NAME {
        return -ENAMETOOLONG;
    }
    c_strcpy(name, np);

    let path_len = np as usize - fname as usize;
    if path_len >= FAT_MAX_PATH as usize {
        return -ENAMETOOLONG;
    }
    c_strncpy(path, fname, path_len);
    *path.add(path_len) = 0;
    1
}

/// Get the sequence number from an existing direntry name.
unsafe fn get_short_name_sequence(name: *const u8, ext: *const u8, sname: *const u8) -> i32 {
    // Compare extensions first.
    let tmp = sname.add(8);
    let mut i = 0;
    while i < 3 {
        if *ext.add(i) != *tmp.add(i) {
            return 0;
        }
        i += 1;
    }

    // Find the tilde, searching backward.
    let mut tilde = 7i32;
    while tilde > 0 && *name.add(tilde as usize) != b'~' {
        tilde -= 1;
    }
    if tilde == 0 {
        return 0;
    }

    let mut j = 0i32;
    while j < tilde {
        if *name.add(j as usize) != *sname.add(j as usize) {
            return 0;
        }
        j += 1;
    }

    let mut buf = [0u8; 8];
    j = tilde + 1;
    while j < 8 {
        buf[(j - tilde - 1) as usize] = *name.add(j as usize);
        j += 1;
    }
    buf[(j - tilde - 1) as usize] = 0;

    c_strtol10(buf.as_ptr())
}

/// Set the short-name sequence number (`NAME~1.EXT`).
unsafe fn set_short_name_sequence(fatd: *mut FatDriver, sname: *mut u8) -> i32 {
    // Bit-mask oriented scheme: find the first free sequence bit.
    let mut seq: i32 = SEQ_MASK_SIZE as i32;
    let mut i = 0;
    while i < (SEQ_MASK_SIZE >> 3) {
        let mut mask = (*fatd).seq_mask[i];
        if mask != 0xFF {
            let mut bit = 0;
            while bit < 8 {
                if (mask & 1) == 0 {
                    seq = ((i as i32) << 3) + bit;
                    break;
                }
                mask >>= 1;
                bit += 1;
            }
            break;
        }
        i += 1;
    }

    let mut number = [0u8; 8];
    format_i32(number.as_mut_ptr(), seq);
    let j = c_strlen(number.as_ptr());

    let buf = sname.add(7 - j);
    *buf = b'~';
    let buf = buf.add(1);
    let mut k = 0;
    while k < j {
        *buf.add(k) = number[k];
        k += 1;
    }

    0
}

/// Find the offset where a direntry fits in the directory space.
unsafe fn get_direntry_store_offset(
    fatd: *mut FatDriver,
    entry_count: i32,
    direntry_size: i32,
) -> i32 {
    let mut slot_start = -1;
    let mut slot_size = 0;
    let mut tight_index = -1;
    let mut loose_index = -1;
    let mut cont = 1;

    let mut i = 0;
    while i < entry_count && cont != 0 {
        let mask_ix = i >> 3;
        let mask_sh = i & 7;
        let id = (*fatd).dir_used_mask[mask_ix as usize] & (1u8 << mask_sh);
        if id == 0 {
            if slot_start >= 0 {
                slot_size += 1;
            } else {
                slot_start = i;
                slot_size = 1;
            }
        } else {
            if tight_index < 0 && slot_size == direntry_size {
                tight_index = slot_start;
            }
            if loose_index < 0 && slot_size > direntry_size {
                loose_index = slot_start + slot_size - direntry_size;
            }
            if tight_index >= 0 && loose_index >= 0 {
                cont = 0;
            }
            slot_start = -1;
            slot_size = 0;
        }
        i += 1;
    }

    if tight_index >= 0 {
        return tight_index;
    }
    if loose_index >= 0 {
        return loose_index;
    }

    // Last entry is (most likely) empty - use it.
    let mask_ix = (entry_count - 1) >> 3;
    let mask_sh = (entry_count - 1) & 7;
    let id = (*fatd).dir_used_mask[mask_ix as usize] & (1u8 << mask_sh);
    if id == 0 {
        return entry_count - 1;
    }

    entry_count
}

/// Scan the current directory entries and fill the info records.
///
/// Returns 0 when the file/directory already exists (with
/// `ret_sector`/`ret_offset`/`start_cluster` set), the direntry count
/// otherwise, or a negative error.
#[allow(clippy::too_many_arguments)]
unsafe fn fat_fill_direntry_info(
    fatd: *mut FatDriver,
    lname: *const u8,
    sname: *const u8,
    mut directory: i8,
    start_cluster: *mut u32,
    ret_sector: *mut u32,
    ret_offset: *mut i32,
) -> i32 {
    let mut dir = FatDirentrySummary {
        attr: 0,
        name: [0; FAT_MAX_NAME],
        sname: [0; 13],
        size: 0,
        cluster: 0,
    };

    core::ptr::write_bytes(
        (*fatd).dir_used_mask.as_mut_ptr(),
        0,
        DIR_MASK_SIZE / 8,
    );
    core::ptr::write_bytes((*fatd).seq_mask.as_mut_ptr(), 0, SEQ_MASK_SIZE / 8);

    let mut cont = 1;
    dir.sname[0] = 0;
    dir.name[0] = 0;

    if directory > 0 {
        directory = FAT_ATTR_DIRECTORY as i8;
    }

    let mut start_sector: u32 = 0;
    let mut dir_sector: u32 = 0;
    fat_get_direntry_sector_data(fatd, start_cluster, &mut start_sector, &mut dir_sector);

    let size = nz(sector_size(fatd));
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let cbuf = core::ptr::addr_of!((*fatd).cbuf[0]);

    let mut j: i32 = 0;
    let mut i: u32 = 0;
    while i < dir_sector && cont != 0 {
        // At cluster borders, get the correct sector from the chain buffer.
        if *start_cluster != 0 && (i % cluster_size) == 0 {
            start_sector =
                fat_cluster2sector(&(*fatd).part_bpb, *cbuf.add((i / cluster_size) as usize))
                    .wrapping_sub(i);
        }
        let the_sector = start_sector.wrapping_add(i);
        let sbuf = match read_sector(fatd, the_sector) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };

        let mut dir_pos: u32 = 0;
        while cont != 0 && dir_pos < size && j < DIR_MASK_SIZE as i32 {
            let dir_entry = sbuf.add(dir_pos as usize) as *mut FatDirentry;
            cont = fat_get_direntry((*fatd).part_bpb.fat_type, dir_entry, &mut dir);
            let mask_ix = (j >> 3) as usize;
            let mask_sh = j & 7;
            match cont {
                1 => {
                    // Short name.
                    let mask = core::ptr::addr_of_mut!((*fatd).dir_used_mask[0]);
                    *mask.add(mask_ix) |= 1u8 << mask_sh;
                    if (dir.attr & FAT_ATTR_VOLUME_LABEL) == 0 {
                        if str_equal(dir.sname.as_ptr(), lname) == 0
                            || str_equal(dir.name.as_ptr(), lname) == 0
                        {
                            // The file we want to create already exists.
                            if directory >= 0
                                && (dir.attr & FAT_ATTR_DIRECTORY) != directory as u8
                            {
                                if directory != 0 {
                                    return -ENOTDIR;
                                }
                                return -EISDIR;
                            }
                            *ret_sector = the_sector;
                            *ret_offset = dir_pos as i32;
                            *start_cluster = dir.cluster;
                            let de_sec = core::ptr::addr_of_mut!((*fatd).de_sec[0]);
                            let de_ofs = core::ptr::addr_of_mut!((*fatd).de_ofs[0]);
                            *de_sec.add((*fatd).de_idx as usize) = the_sector;
                            *de_ofs.add((*fatd).de_idx as usize) = dir_pos as i32;
                            (*fatd).de_idx += 1;
                            return 0;
                        }
                        let seq = get_short_name_sequence(
                            (*dir_entry).sfn.name.as_ptr(),
                            (*dir_entry).sfn.ext.as_ptr(),
                            sname,
                        );
                        if seq < SEQ_MASK_SIZE as i32 {
                            let seq_mask = core::ptr::addr_of_mut!((*fatd).seq_mask[0]);
                            *seq_mask.add((seq >> 3) as usize) |= 1u8 << (seq & 7);
                        }
                        (*fatd).de_idx = 0;
                        dir.sname[0] = 0;
                        dir.name[0] = 0;
                    } else {
                        // Volume label.
                        (*fatd).de_idx = 0;
                    }
                }
                2 => {
                    // Long name.
                    let mask = core::ptr::addr_of_mut!((*fatd).dir_used_mask[0]);
                    *mask.add(mask_ix) |= 1u8 << mask_sh;
                    let de_sec = core::ptr::addr_of_mut!((*fatd).de_sec[0]);
                    let de_ofs = core::ptr::addr_of_mut!((*fatd).de_ofs[0]);
                    *de_sec.add((*fatd).de_idx as usize) = the_sector;
                    *de_ofs.add((*fatd).de_idx as usize) = dir_pos as i32;
                    (*fatd).de_idx += 1;
                }
                3 => {
                    // Empty entry.
                    (*fatd).de_idx = 0;
                }
                _ => {}
            }
            dir_pos += core::mem::size_of::<FatDirentry>() as u32;
            j += 1;
        }
        i += 1;
    }

    // Indicate inconsistency.
    if j >= DIR_MASK_SIZE as i32 {
        j += 1;
    }
    j
}

/// Enlarge the directory cluster space when the new direntries do not fit.
unsafe fn enlarge_direntry_cluster_space(
    fatd: *mut FatDriver,
    mut start_cluster: u32,
    entry_count: i32,
    entry_index: i32,
    direntry_size: i32,
) -> i32 {
    let i = entry_index + direntry_size;
    if i <= entry_count {
        return 0;
    }

    // Non-zero guard: keeps LLVM from emitting a division-by-zero
    // panic path (which also breaks srxfixup's HI16/LO16 pairing).
    let entries_per_sector = {
        let v = sector_size(fatd) / 32;
        if v != 0 {
            v
        } else {
            1
        }
    };
    let mut max_sector = (i as u32) / entries_per_sector;
    if (i as u32) % entries_per_sector != 0 {
        max_sector += 1;
    }

    let mut start_sector: u32 = 0;
    let mut dir_sector: u32 = 0;
    let chain_size =
        fat_get_direntry_sector_data(fatd, &mut start_cluster, &mut start_sector, &mut dir_sector);

    if max_sector <= dir_sector {
        return 0;
    }

    // Root directory of FAT12/FAT16 cannot be enlarged.
    if start_cluster == 0 && (*fatd).part_bpb.fat_type < FAT32 {
        return -EMLINK;
    }

    // The chain is in fatd->cbuf.
    let cbuf = core::ptr::addr_of!((*fatd).cbuf[0]);
    let current_cluster = *cbuf.wrapping_offset((chain_size - 1) as isize);

    let new_cluster = fat_get_free_cluster(fatd, current_cluster);
    fat_invalidate_last_chain_result(fatd);
    if new_cluster == 0 {
        return -ENOSPC;
    }

    // Clean the new directory space.
    let start_sector = fat_cluster2sector(&(*fatd).part_bpb, new_cluster);
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let size = nz(sector_size(fatd));
    let mut k = 0;
    while k < cluster_size {
        let sbuf = match read_sector(fatd, start_sector.wrapping_add(k)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        core::ptr::write_bytes(sbuf, 0, size as usize);
        if write_sector(fatd, start_sector.wrapping_add(k)) < 0 {
            return -EIO;
        }
        k += 1;
    }
    1
}

/// Create an empty directory space with the `.` and `..` SFN entries.
unsafe fn create_directory_space(
    fatd: *mut FatDriver,
    dir_cluster: u32,
    parent_dir_cluster: u32,
) -> i32 {
    if dir_cluster < 2 {
        return -EFAULT;
    }

    let start_sector = fat_cluster2sector(&(*fatd).part_bpb, dir_cluster);
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let size = nz(sector_size(fatd));

    let mut i = 0;
    while i < cluster_size {
        let sbuf = match read_sector(fatd, start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        core::ptr::write_bytes(sbuf, 0, size as usize);
        if i == 0 {
            let dsfn = sbuf as *mut FatDirentrySfn;
            let mut name = [0u8; 11];
            let mut j = 1;
            while j < 11 {
                name[j] = b' ';
                j += 1;
            }
            name[0] = b'.';
            set_sfn_entry(name.as_ptr(), 1, dsfn, dir_cluster);
            name[1] = b'.';
            set_sfn_entry(name.as_ptr(), 1, dsfn.add(1), parent_dir_cluster);
        }
        if write_sector(fatd, start_sector.wrapping_add(i)) < 0 {
            return -EIO;
        }
        i += 1;
    }

    0
}

/// Update the `..` entry cluster of an SFN direntry.
unsafe fn update_directory_parent(
    fatd: *mut FatDriver,
    dir_cluster: u32,
    parent_dir_cluster: u32,
) -> i32 {
    if dir_cluster < 2 {
        return -EFAULT;
    }

    let start_sector = fat_cluster2sector(&(*fatd).part_bpb, dir_cluster);
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let size = nz(sector_size(fatd));
    let dotdot = b"..      ";

    let mut i = 0;
    while i < cluster_size {
        let sbuf = match read_sector(fatd, start_sector.wrapping_add(i)) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };
        let mut dsfn = sbuf as *mut FatDirentrySfn;
        let mut j: u32 = 0;
        while j < size {
            if c_memcmp(
                core::ptr::addr_of!((*dsfn).name[0]),
                dotdot.as_ptr(),
                (*dsfn).name.len(),
            ) == 0
            {
                (*dsfn).cluster_h[0] = ((parent_dir_cluster & 0xFF_0000) >> 16) as u8;
                (*dsfn).cluster_h[1] = ((parent_dir_cluster & 0xFF00_0000) >> 24) as u8;
                (*dsfn).cluster_l[0] = (parent_dir_cluster & 0x00FF) as u8;
                (*dsfn).cluster_l[1] = ((parent_dir_cluster & 0xFF00) >> 8) as u8;

                if write_sector(fatd, start_sector.wrapping_add(i)) < 0 {
                    return -EIO;
                }
                return 0;
            }
            dsfn = dsfn.add(1);
            j += core::mem::size_of::<FatDirentrySfn>() as u32;
        }
        i += 1;
    }

    -1
}

/// Save the LFN/SFN direntries into the directory space.
#[allow(clippy::too_many_arguments)]
unsafe fn save_direntry(
    fatd: *mut FatDriver,
    mut start_cluster: u32,
    lname: *const u8,
    sname: *const u8,
    directory: i8,
    cluster: u32,
    entry_size: i32,
    entry_index: i32,
    ret_sector: *mut u32,
    ret_offset: *mut i32,
    orig_dsfn: *const FatDirentrySfn,
) -> i32 {
    let mut part = entry_size - 1;
    let chsum = compute_name_checksum(sname);
    let name_size = c_strlen(lname);

    let mut cont = 1;
    let entry_end_index = entry_index + entry_size;
    let mut j: i32 = 0;

    let mut start_sector: u32 = 0;
    let mut dir_sector: u32 = 0;
    fat_get_direntry_sector_data(fatd, &mut start_cluster, &mut start_sector, &mut dir_sector);

    let size = nz(sector_size(fatd));
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let cbuf = core::ptr::addr_of!((*fatd).cbuf[0]);

    let mut i: u32 = 0;
    while i < dir_sector && cont != 0 {
        // At cluster borders, get the correct sector from the chain buffer.
        if start_cluster != 0 && (i % cluster_size) == 0 {
            start_sector =
                fat_cluster2sector(&(*fatd).part_bpb, *cbuf.add((i / cluster_size) as usize))
                    .wrapping_sub(i);
        }
        let the_sector = start_sector.wrapping_add(i);
        let sbuf = match read_sector(fatd, the_sector) {
            Ok(p) => p,
            Err(_) => return -EIO,
        };

        let mut dir_pos: u32 = 0;
        let mut write_flag = 0;
        while dir_pos < size {
            if j >= entry_index && j < entry_end_index {
                let dir_entry = sbuf.add(dir_pos as usize) as *mut FatDirentry;
                if part == 0 {
                    if orig_dsfn.is_null() {
                        set_sfn_entry(sname, directory, core::ptr::addr_of_mut!((*dir_entry).sfn), cluster);
                    } else {
                        set_sfn_entry_from_old(
                            sname,
                            core::ptr::addr_of_mut!((*dir_entry).sfn),
                            orig_dsfn,
                        );
                    }
                } else {
                    set_lfn_entry(
                        lname,
                        name_size,
                        chsum,
                        core::ptr::addr_of_mut!((*dir_entry).lfn),
                        part,
                        entry_size - 1,
                    );
                }
                part -= 1;
                write_flag += 1;
                if j == entry_end_index - 1 {
                    *ret_sector = the_sector;
                    *ret_offset = dir_pos as i32;
                }
            }
            dir_pos += core::mem::size_of::<FatDirentry>() as u32;
            j += 1;
        }

        if write_flag != 0 && write_sector(fatd, the_sector) < 0 {
            return -EIO;
        }
        if j >= entry_end_index {
            cont = 0;
        }
        i += 1;
    }
    j
}

/// Create/convert a long name, analyse and enlarge the directory space,
/// and save the direntries.
#[allow(clippy::too_many_arguments)]
unsafe fn fat_modify_dir_space(
    fatd: *mut FatDriver,
    lname: *mut u8,
    directory: i8,
    escape_not_exist: i8,
    start_cluster: *mut u32,
    ret_sector: *mut u32,
    ret_offset: *mut i32,
    orig_dsfn: *const FatDirentrySfn,
) -> i32 {
    let mut sname = [0u8; 12];
    sname[11] = 0;

    let ret = create_short_name_mask(lname, sname.as_mut_ptr());
    if ret < 0 {
        return ret;
    }
    let compress_short_name = ret;

    let parent_dir_cluster = *start_cluster;
    let ret = fat_fill_direntry_info(
        fatd,
        lname,
        sname.as_ptr(),
        directory,
        start_cluster,
        ret_sector,
        ret_offset,
    );
    if ret < 0 {
        return ret;
    }
    // 0: exact filename already exists.
    if ret == 0 {
        return ret;
    }
    if escape_not_exist != 0 {
        return -ENOENT;
    }

    let entry_count = if ret > DIR_MASK_SIZE as i32 {
        DIR_MASK_SIZE as i32
    } else {
        ret
    };

    if compress_short_name != 0 {
        set_short_name_sequence(fatd, sname.as_mut_ptr());
    }

    // Long-name entries + one SFN entry.
    let direntry_size = get_direntry_size(lname) + 1;
    let entry_index = get_direntry_store_offset(fatd, entry_count, direntry_size);

    let ret = enlarge_direntry_cluster_space(
        fatd,
        parent_dir_cluster,
        entry_count,
        entry_index,
        direntry_size,
    );
    if ret < 0 {
        return ret;
    }

    let new_cluster;
    if orig_dsfn.is_null() {
        let cluster = fat_get_free_cluster(fatd, 0);
        if cluster == 0 {
            return -ENOSPC;
        }
        new_cluster = cluster;
        *start_cluster = cluster;
    } else {
        *start_cluster = if (*fatd).part_bpb.fat_type == FAT32 {
            get_ui32_2(
                core::ptr::addr_of!((*orig_dsfn).cluster_l[0]),
                core::ptr::addr_of!((*orig_dsfn).cluster_h[0]),
            )
        } else {
            get_ui16(core::ptr::addr_of!((*orig_dsfn).cluster_l[0]))
        };
        new_cluster = 0;
    }

    let ret = save_direntry(
        fatd,
        parent_dir_cluster,
        lname,
        sname.as_ptr(),
        directory,
        new_cluster,
        direntry_size,
        entry_index,
        ret_sector,
        ret_offset,
        orig_dsfn,
    );
    if ret < 0 {
        return ret;
    }

    if orig_dsfn.is_null() && directory != 0 {
        let ret = create_directory_space(fatd, new_cluster, parent_dir_cluster);
        if ret < 0 {
            return ret;
        }
    }

    1
}

/// Check whether a directory space contains any file or directory.
///
/// Returns 0 (not empty), 1 (empty) or a negative error.
unsafe fn check_dirspace_empty(fatd: *mut FatDriver, mut start_cluster: u32) -> i32 {
    if start_cluster < 2 {
        return -EFAULT;
    }

    let mut sname = [0u8; 12];
    sname[0] = 0;

    let mut ret_sector: u32 = 0;
    let mut ret_offset: i32 = 0;
    let ret = fat_fill_direntry_info(
        fatd,
        sname.as_ptr(),
        sname.as_ptr(),
        1,
        &mut start_cluster,
        &mut ret_sector,
        &mut ret_offset,
    );
    let entry_count = if ret > DIR_MASK_SIZE as i32 {
        DIR_MASK_SIZE as i32
    } else {
        ret
    };

    // The first two records should be '.' and '..'.
    let mut non_empty = ((*fatd).dir_used_mask[0] & 0xFC) != 0;
    if !non_empty {
        let mut i = 1;
        while i < entry_count / 8 {
            if (*fatd).dir_used_mask[i as usize] != 0 {
                non_empty = true;
                break;
            }
            i += 1;
        }
    }
    if non_empty {
        0
    } else {
        1
    }
}

/// Mark the direntries collected in `de_sec`/`de_ofs` as deleted.
unsafe fn fat_wipe_dir_entries(fatd: *mut FatDriver) -> i32 {
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let mut the_sector: u32 = 0;
    let mut ret: i32 = 0;

    let de_sec = core::ptr::addr_of_mut!((*fatd).de_sec[0]);
    let de_ofs = core::ptr::addr_of_mut!((*fatd).de_ofs[0]);

    let mut i: u32 = 0;
    while i < (*fatd).de_idx as u32 {
        if *de_sec.add(i as usize) != the_sector {
            if the_sector > 0 {
                ret = write_sector(fatd, the_sector);
                if ret < 0 {
                    ret = -EIO;
                    break;
                }
            }
            the_sector = *de_sec.add(i as usize);
            sbuf = match read_sector(fatd, the_sector) {
                Ok(p) => p,
                Err(_) => {
                    ret = -EIO;
                    break;
                }
            };
        }
        *sbuf.add(*de_ofs.add(i as usize) as usize) = 0xE5; // delete marker
        i += 1;
    }
    if the_sector > 0 {
        ret = write_sector(fatd, the_sector);
        if ret < 0 {
            ret = -EIO;
        }
    }

    ret
}

/// Remove the direntries of a file or directory from the directory space.
unsafe fn fat_clear_dir_space(
    fatd: *mut FatDriver,
    lname: *mut u8,
    directory: i8,
    start_cluster: *mut u32,
) -> i32 {
    let mut sname = [0u8; 12];
    sname[0] = 0;

    let dir_cluster = *start_cluster;
    let mut sfn_sector: u32 = 0;
    let mut sfn_offset: i32 = 0;

    let ret = fat_fill_direntry_info(
        fatd,
        lname,
        sname.as_ptr(),
        directory,
        start_cluster,
        &mut sfn_sector,
        &mut sfn_offset,
    );
    if ret != 0 {
        return -ENOENT;
    }

    if directory != 0 {
        // Check whether the sub-directory is empty.
        let ret = check_dirspace_empty(fatd, *start_cluster);
        if ret == 0 {
            return -ENOTEMPTY;
        }
        // Re-read the direntry info: it was lost during the subdir check.
        *start_cluster = dir_cluster;
        let ret = fat_fill_direntry_info(
            fatd,
            lname,
            sname.as_ptr(),
            directory,
            start_cluster,
            &mut sfn_sector,
            &mut sfn_offset,
        );
        if ret != 0 {
            return -ENOENT;
        }
    }

    let ret = fat_wipe_dir_entries(fatd);
    if ret < 0 {
        return ret;
    }

    let ret = fat_delete_cluster_chain(fatd, *start_cluster);
    if ret < 0 {
        return ret;
    }
    1
}

// --- public API ---------------------------------------------------------

/// `fat_truncateFile`: empty the file's cluster chain and its size field.
pub unsafe fn fat_truncate_file(
    fatd: *mut FatDriver,
    cluster: u32,
    sfn_sector: u32,
    sfn_offset: i32,
) -> i32 {
    if cluster == 0 || sfn_sector == 0 {
        return -EFAULT;
    }

    let ret = fat_delete_cluster_chain(fatd, cluster);
    if ret < 0 {
        return ret;
    }

    // Terminate the cluster chain.
    let ret = fat_create_cluster_chain(fatd, cluster);
    if ret < 0 {
        return ret;
    }

    let sbuf = match read_sector(fatd, sfn_sector) {
        Ok(p) => p,
        Err(_) => return -EIO,
    };
    let dsfn = sbuf.add(sfn_offset as usize) as *mut FatDirentrySfn;
    (*dsfn).size[0] = 0;
    (*dsfn).size[1] = 0;
    (*dsfn).size[2] = 0;
    (*dsfn).size[3] = 0;

    if write_sector(fatd, sfn_sector) < 0 {
        return -EIO;
    }
    1
}

/// `fat_updateSfn`: update the size (and modification date) of an SFN entry.
pub unsafe fn fat_update_sfn(
    fatd: *mut FatDriver,
    size: i32,
    sfn_sector: u32,
    sfn_offset: i32,
) -> i32 {
    if sfn_sector == 0 {
        return -EFAULT;
    }

    let sbuf = match read_sector(fatd, sfn_sector) {
        Ok(p) => p,
        Err(_) => return -EIO,
    };
    let dsfn = sbuf.add(sfn_offset as usize) as *mut FatDirentrySfn;
    let size = size as u32;
    (*dsfn).size[0] = (size & 0xFF) as u8;
    (*dsfn).size[1] = ((size & 0xFF00) >> 8) as u8;
    (*dsfn).size[2] = ((size & 0xFF_0000) >> 16) as u8;
    (*dsfn).size[3] = ((size & 0xFF00_0000) >> 24) as u8;

    set_sfn_date(dsfn, DATE_MODIFY);

    if write_sector(fatd, sfn_sector) < 0 {
        return -EIO;
    }
    1
}

/// `fat_createFile`: create a file or directory.
#[allow(clippy::too_many_arguments)]
pub unsafe fn fat_create_file(
    fatd: *mut FatDriver,
    fname: *const u8,
    directory: i8,
    escape_not_exist: i8,
    cluster: *mut u32,
    sfn_sector: *mut u32,
    sfn_offset: *mut i32,
) -> i32 {
    let mut lname = [0u8; FAT_MAX_NAME];
    let mut path_to_dirent = [0u8; FAT_MAX_PATH as usize];
    let mut fatdir: FatDir = core::mem::zeroed();

    let ret = separate_path_and_name(fname, path_to_dirent.as_mut_ptr(), lname.as_mut_ptr());
    if ret < 0
        || lname[0] == 0
        || (lname[0] == b'.'
            && (lname[1] == 0 || (lname[1] == b'.' && lname[2] == 0)))
    {
        return -ENOENT;
    }

    // Start cluster of the last sub-directory of the path.
    let mut start_cluster: u32 = 0;
    let ret =
        fat_get_file_start_cluster(fatd, path_to_dirent.as_ptr(), &mut start_cluster, &mut fatdir);
    if ret < 0 {
        return ret;
    }

    if (fatdir.attr & FAT_ATTR_DIRECTORY) == 0 {
        return -ENOENT;
    }

    if (fatdir.attr & FAT_ATTR_READONLY) != 0 {
        return -EACCES;
    }

    // Modify the directory space and/or create a new empty directory.
    let directory_cluster = start_cluster;
    let ret = fat_modify_dir_space(
        fatd,
        lname.as_mut_ptr(),
        directory,
        escape_not_exist,
        &mut start_cluster,
        sfn_sector,
        sfn_offset,
        core::ptr::null(),
    );
    if ret < 0 {
        return ret;
    }
    *cluster = start_cluster;

    if ret == 0 || ((directory_cluster != 0 || directory == 0) && start_cluster != directory_cluster)
    {
        return EEXIST;
    }
    0
}

/// `fat_deleteFile`: delete a file or directory.
pub unsafe fn fat_delete_file(fatd: *mut FatDriver, fname: *const u8, directory: i8) -> i32 {
    let mut lname = [0u8; FAT_MAX_NAME];
    let mut path_to_dirent = [0u8; FAT_MAX_PATH as usize];
    let mut fatdir: FatDir = core::mem::zeroed();

    let ret = separate_path_and_name(fname, path_to_dirent.as_mut_ptr(), lname.as_mut_ptr());
    if ret < 0
        || lname[0] == 0
        || (lname[0] == b'.'
            && (lname[1] == 0 || (lname[1] == b'.' && lname[2] == 0)))
    {
        return -ENOENT;
    }

    // Start cluster of the last sub-directory of the path.
    let mut start_cluster: u32 = 0;
    let ret =
        fat_get_file_start_cluster(fatd, path_to_dirent.as_ptr(), &mut start_cluster, &mut fatdir);
    if ret < 0 {
        return ret;
    }

    if (fatdir.attr & FAT_ATTR_DIRECTORY) == 0 {
        return -ENOENT;
    }

    if (fatdir.attr & FAT_ATTR_READONLY) != 0 {
        return -EACCES;
    }

    // Delete the direntries and modify the FAT.
    let directory_cluster = start_cluster;
    let ret = fat_clear_dir_space(fatd, lname.as_mut_ptr(), directory, &mut start_cluster);
    if ret < 0 {
        return ret;
    }
    let _ = directory_cluster;
    0
}

/// `fat_renameFile`: create a new record pointing to the file/directory
/// before deleting the original one.
pub unsafe fn fat_rename_file(
    fatd: *mut FatDriver,
    fatdir: *mut FatDir,
    fname: *const u8,
) -> i32 {
    let mut lname = [0u8; FAT_MAX_NAME];
    let mut path_to_dirent = [0u8; FAT_MAX_PATH as usize];
    let mut sname = [0u8; 12];
    let mut original_sfn: FatDirentrySfn = core::mem::zeroed();

    let ret = separate_path_and_name(fname, path_to_dirent.as_mut_ptr(), lname.as_mut_ptr());
    if ret < 0
        || lname[0] == 0
        || (lname[0] == b'.'
            && (lname[1] == 0 || (lname[1] == b'.' && lname[2] == 0)))
    {
        return -ENOENT;
    }

    // Check that the source file exists and the new name is not in use.
    let mut s_dir_cluster = (*fatdir).parent_dir_cluster;
    let mut d_dir_cluster: u32 = 0;

    let ret = fat_get_file_start_cluster(fatd, path_to_dirent.as_ptr(), &mut d_dir_cluster, core::ptr::null_mut());
    if ret < 0 {
        return ret;
    }
    let d_parent_dir_cluster = d_dir_cluster;

    // Get the SFN sector number and offset so the record can be read.
    sname[0] = 0;
    let mut sfn_sector: u32 = 0;
    let mut sfn_offset: i32 = 0;
    let ret = fat_fill_direntry_info(
        fatd,
        (*fatdir).name.as_ptr(),
        sname.as_ptr(),
        -1,
        &mut s_dir_cluster,
        &mut sfn_sector,
        &mut sfn_offset,
    );
    if ret != 0 {
        return -ENOENT;
    }

    // Preserve the original SFN entry.
    let sbuf = match read_sector(fatd, sfn_sector) {
        Ok(p) => p,
        Err(ret) => return ret,
    };
    core::ptr::copy_nonoverlapping(
        sbuf.add(sfn_offset as usize),
        &mut original_sfn as *mut FatDirentrySfn as *mut u8,
        core::mem::size_of::<FatDirentrySfn>(),
    );
    let src_is_directory =
        (*(sbuf.add(sfn_offset as usize) as *mut FatDirentrySfn)).attr & FAT_ATTR_DIRECTORY;

    let mut new_sfn_sector: u32 = 0;
    let mut new_sfn_offset: i32 = 0;
    let ret = fat_fill_direntry_info(
        fatd,
        lname.as_ptr(),
        sname.as_ptr(),
        src_is_directory as i8,
        &mut d_dir_cluster,
        &mut new_sfn_sector,
        &mut new_sfn_offset,
    );
    if ret == 0 {
        // Entry found with the same type as the original.
        if src_is_directory != 0 {
            // A directory can still be renamed into an empty one.
            d_dir_cluster = d_parent_dir_cluster;
            let ret = fat_clear_dir_space(fatd, lname.as_mut_ptr(), 1, &mut d_dir_cluster);
            if ret < 0 {
                return ret;
            }
        } else {
            // Do not allow a file to be renamed to an existing file.
            return -EEXIST;
        }
    }

    // Insert the new record.
    let mut start_cluster = d_parent_dir_cluster;
    let ret = fat_modify_dir_space(
        fatd,
        lname.as_mut_ptr(),
        src_is_directory as i8,
        0,
        &mut start_cluster,
        &mut sfn_sector,
        &mut sfn_offset,
        &original_sfn,
    );
    if ret < 0 {
        return ret;
    }

    // For a directory, update the parent directory record.
    if src_is_directory != 0 {
        d_dir_cluster = if (*fatd).part_bpb.fat_type == FAT32 {
            get_ui32_2(
                core::ptr::addr_of!(original_sfn.cluster_l[0]),
                core::ptr::addr_of!(original_sfn.cluster_h[0]),
            )
        } else {
            get_ui16(core::ptr::addr_of!(original_sfn.cluster_l[0]))
        };
        let ret = update_directory_parent(fatd, d_dir_cluster, d_parent_dir_cluster);
        if ret != 0 {
            return ret;
        }
    }

    // Wipe the original entry.
    s_dir_cluster = (*fatdir).parent_dir_cluster;
    let ret = fat_fill_direntry_info(
        fatd,
        (*fatdir).name.as_ptr(),
        sname.as_ptr(),
        -1,
        &mut s_dir_cluster,
        &mut sfn_sector,
        &mut sfn_offset,
    );
    if ret != 0 {
        return -ENOENT;
    }

    let ret = fat_wipe_dir_entries(fatd);
    if ret < 0 {
        return ret;
    }

    (*fatdir).parent_dir_cluster = d_parent_dir_cluster;
    c_strcpy((*fatdir).name.as_mut_ptr(), lname.as_ptr());

    0
}

/// `fat_writeFile`: write `size` bytes at `file_pos`.
///
/// `update_cluster_indices` receives the number of newly allocated
/// clusters. Returns the number of bytes written.
pub unsafe fn fat_write_file(
    fatd: *mut FatDriver,
    fat_dir: *mut FatDir,
    update_cluster_indices: *mut i32,
    file_pos: u32,
    buffer: *mut u8,
    mut size: u32,
) -> i32 {
    let cluster_size = nz((*fatd).part_bpb.cluster_size as u32);
    let sector_size = nz(sector_size(fatd));

    // Check whether enough clusters are allocated.
    let cluster_bytes = nz(cluster_size * sector_size);
    let mut j = (*fat_dir).size / cluster_bytes;
    if (*fat_dir).size % cluster_bytes != 0 {
        j += 1;
    }
    if j == 0 {
        j = 1; // The file always has at least one cluster allocated.
    }

    let end_pos_cluster = j * cluster_bytes;
    let end_pos_file = file_pos.wrapping_add(size);

    *update_cluster_indices = 0;

    if end_pos_file > end_pos_cluster {
        let additional = end_pos_file - end_pos_cluster;
        let mut clusters = additional / cluster_bytes;
        if additional % cluster_bytes != 0 {
            clusters += 1;
        }
        let mut last_cluster = (*fat_dir).last_cluster;
        if last_cluster == 0 {
            return -ENOSPC;
        }
        let mut k = 0;
        while k < clusters {
            last_cluster = fat_get_free_cluster(fatd, last_cluster);
            if last_cluster == 0 {
                return -ENOSPC;
            }
            k += 1;
        }
        (*fat_dir).last_cluster = last_cluster;
        *update_cluster_indices = clusters as i32;
        fat_invalidate_last_chain_result(fatd);
    }

    let mut file_cluster: u32 = 0;
    let mut cluster_pos: u32 = 0;
    fat_get_cluster_at_file_pos(fatd, fat_dir, file_pos, &mut file_cluster, &mut cluster_pos);

    let mut sector_skip = file_pos.wrapping_sub(cluster_pos) / sector_size;
    let mut cluster_skip = sector_skip / cluster_size;
    sector_skip %= cluster_size;
    let mut data_skip = file_pos % sector_size;
    let mut buffer_pos: u32 = 0;

    if file_cluster < 2 {
        return -EFAULT;
    }

    let mut buf_size: u32 = sector_size;
    let mut next_chain: u8 = 1;
    let mut cluster_chain_start = 1;

    while next_chain != 0 && size > 0 {
        let cbuf = core::ptr::addr_of_mut!((*fatd).cbuf[0]);
        let mut chain_size =
            fat_get_cluster_chain(fatd, file_cluster, cbuf, MAX_DIR_CLUSTER as u32, cluster_chain_start);
        cluster_chain_start = 0;
        if chain_size >= MAX_DIR_CLUSTER as i32 {
            file_cluster = *cbuf.add(MAX_DIR_CLUSTER - 1);
        } else {
            next_chain = 0;
        }
        while cluster_skip >= MAX_DIR_CLUSTER as u32 {
            chain_size = fat_get_cluster_chain(
                fatd,
                file_cluster,
                cbuf,
                MAX_DIR_CLUSTER as u32,
                cluster_chain_start,
            );
            cluster_chain_start = 0;
            if chain_size >= MAX_DIR_CLUSTER as i32 {
                file_cluster = *cbuf.add(MAX_DIR_CLUSTER - 1);
            } else {
                next_chain = 0;
            }
            cluster_skip -= MAX_DIR_CLUSTER as u32;
        }

        // Process the cluster chain, skipping leading clusters if needed.
        let mut i = cluster_skip as i32;
        while i < chain_size && size > 0 {
            let start_sector = fat_cluster2sector(&(*fatd).part_bpb, *cbuf.add(i as usize));

            let mut s = sector_skip;
            while s < cluster_size && size > 0 {
                let sbuf = match read_sector(fatd, start_sector.wrapping_add(s)) {
                    Ok(p) => p,
                    Err(_) => return buffer_pos as i32,
                };

                if size < buf_size {
                    buf_size = size + data_skip;
                }
                if buf_size > sector_size {
                    buf_size = sector_size;
                }

                core::ptr::copy_nonoverlapping(
                    buffer.add(buffer_pos as usize),
                    sbuf.add(data_skip as usize),
                    (buf_size - data_skip) as usize,
                );
                if write_sector(fatd, start_sector.wrapping_add(s)) < 0 {
                    return buffer_pos as i32;
                }

                size -= buf_size - data_skip;
                buffer_pos += buf_size - data_skip;
                data_skip = 0;
                buf_size = sector_size;
                s += 1;
            }
            sector_skip = 0;
            i += 1;
        }
        cluster_skip = 0;
    }

    buffer_pos as i32
}

/// `fat_flushSectors`: write back every dirty sector.
pub unsafe fn fat_flush_sectors(fatd: *mut FatDriver) -> i32 {
    flush_sectors(fatd);
    0
}
