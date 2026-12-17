//! Partition table driver (`part_driver.c`): finds the FAT partitions of a
//! mounted device and mounts them through the FAT driver.
//!
//! Upstream compiles this file per consumer, with the device type chosen
//! by macros; here the device is an opaque pointer, with its sector cache
//! and LBA count passed in. `XPRINTF`/`printf` diagnostics are omitted.
//!
//! The `part_connect`/`part_disconnect` calls for the `BUILDING_USBHDFSD`
//! flavour are not built (Prussia ports `usbmass_bd` instead; see
//! `prussia_iop_usbhdfsd`).

use core::ffi::c_void;

use crate::common::get_ui32;
use crate::fat_driver::{fat_force_unmount, fat_mount};
use crate::scache::{scache_read_sector, CacheSet};

const EIO: i32 = 5;

/// `part_record`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PartRecord {
    /// System id: 4 = 16-bit FAT, 5 = extended partition, 6 = 16-bit FAT
    /// (32-bit sector numbers).
    pub sid: u8,
    /// Start sector of the partition.
    pub start: u32,
    /// Length of the partition in sectors.
    pub count: u32,
}

const EMPTY_RECORD: PartRecord = PartRecord {
    sid: 0,
    start: 0,
    count: 0,
};

/// `part_table`: up to 4 primary partitions.
#[repr(C)]
pub struct PartTable {
    pub record: [PartRecord; 4],
}

/// `part_raw_record`: one 16-byte MBR entry.
#[repr(C)]
struct PartRawRecord {
    active: u8,
    start_h: u8,
    start_st: [u8; 2],
    sid: u8,
    end_h: u8,
    end_st: [u8; 2],
    start_lba: [u8; 4],
    size: [u8; 4],
}

/// `part_getPartitionRecord`: decode one raw entry.
/// Returns -1 (invalid record), 0 (valid) or 1 (unused entry).
fn part_get_partition_record(
    max_lba: u32,
    raw: *const PartRawRecord,
    rec: *mut PartRecord,
) -> i32 {
    unsafe {
        (*rec).sid = (*raw).sid;
        (*rec).start = get_ui32((*raw).start_lba.as_ptr());
        (*rec).count = get_ui32((*raw).size.as_ptr());

        // Ignore partitions whose system id is 0.
        if (*rec).sid != 0x00 {
            // Windows checks that the start LBA is non-zero and within the
            // disk; this also guards disks without a partition table.
            if (*rec).start == 0 || (*rec).start >= max_lba {
                return -1;
            }
            return 0;
        }
    }

    1
}

/// `part_getPartitionTable`: read and validate the MBR.
/// Returns -EIO, 0 (no usable table) or 4.
unsafe fn part_get_partition_table(
    cache: *mut CacheSet,
    max_lba: u32,
    part: *mut PartTable,
) -> i32 {
    let mut sbuf: *mut u8 = core::ptr::null_mut();
    let ret = scache_read_sector(cache, 0, &mut sbuf);
    if ret < 0 {
        return -EIO;
    }

    // A VBR (diskette-like) shares this signature, so it only proves that
    // a VBR/MBR is present.
    if *sbuf.add(0x1FE) == 0x55 && *sbuf.add(0x1FF) == 0xAA {
        let mut partitions = 0;
        let mut i = 0;
        while i < 4 {
            let part_raw = sbuf.add(0x01BE + i * 16) as *const PartRawRecord;
            let ret = part_get_partition_record(max_lba, part_raw, &mut (*part).record[i]);
            if ret < 0 {
                // Invalid record: the table is probably invalid.
                return 0;
            } else if ret == 0 {
                partitions += 1;
            }
            i += 1;
        }

        // All entries zero could mean this is not an MBR.
        return if partitions == 0 { 0 } else { 4 };
    } else {
        let mut i = 0;
        while i < 4 {
            (*part).record[i].sid = 0;
            i += 1;
        }
        0
    }
}

/// `part_connect`: mount every FAT partition found (or the whole media as
/// a "floppy" when there is no partition table).
pub unsafe fn part_connect(dev: *mut c_void, cache: *mut CacheSet, max_lba: u32) -> i32 {
    let mut part_table = PartTable {
        record: [EMPTY_RECORD; 4],
    };

    let parts = part_get_partition_table(cache, max_lba, &mut part_table);
    if parts < 0 {
        return -1;
    }

    if parts > 0 {
        let mut count = 0;
        let mut i = 0;
        while i < parts as usize {
            let sid = part_table.record[i].sid;
            if sid == 6 || sid == 4 || sid == 1 || sid == 0x0B || sid == 0x0C || sid == 0x0E {
                if fat_mount(
                    dev,
                    cache,
                    part_table.record[i].start,
                    part_table.record[i].count,
                ) >= 0
                {
                    count += 1;
                }
            }
            i += 1;
        }

        if count == 0 {
            return -1;
        }
    } else {
        // No partition table: try the whole media.
        if fat_mount(dev, cache, 0, max_lba) < 0 {
            return -1;
        }
    }

    0
}

/// `part_disconnect`: unmount the partitions of `dev`.
pub unsafe fn part_disconnect(dev: *mut c_void) {
    fat_force_unmount(dev);
}
