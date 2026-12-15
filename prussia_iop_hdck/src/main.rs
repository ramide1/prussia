//! `hdck` IOP module (ps2sdk `iop/hdd/hdck` port, v1.4 with
//! `APA_OSD_VER` and `HDCK_CHECK_CROSSLINK=1` as in the upstream
//! Makefile): APA partition-table checker/repair driver.
//!
//! Registers an iomanX filesystem device `hdck` with `EPERM`
//! stubs for every operation except `devctl`, which scans the
//! APA partition chain (forward, then backward on error),
//! repairs prev/next links, recovers sub-partitions still
//! listed by their main partition, turns unreadable partitions
//! into empty ones (or truncates the chain after them), erases
//! the sector-error record, deletes free partitions, and
//! finally cross-checks main/sub-partition relationships.
//! Built on the `prussia_iop_libapa` rlib (the upstream build
//! links `misc.o cache.o apa.o journal.o` from libapa; the
//! password object is not part of the hdck build) over raw
//! `sceAta*` transfers through the dev9 `atad` driver.
//!
//! Transliterated from ps2sdk `hdck.c` + `misc_hdck.c`
//! (Academic Free License 2.0), including upstream quirks:
//! `RemoveBadPartitions` sets the partition *header* flags
//! instead of the cache flags before flushing (so the flush
//! writes nothing), and the sub-partition membership test in
//! `CheckPartitions` compares the main partition's `nsub`
//! against the loop count over the *sub* partition's subs.
//! Safety deviations (documented): log-map buffers are
//! bounds-checked instead of overflowing IOBuffer, the
//! partition-id print is NUL-bounded, null cache slots from
//! failed allocations return early instead of being
//! dereferenced, and `fd->unit` outside 0..2 yields `-ENXIO`.
//! `APA_PRINTF` (stdio `printf` upstream) is `Kprintf` here,
//! the same IOP debug console channel.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o hdck.irx
//! target/iop/release/prussia_iop_hdck`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, DelDrv, Kprintf};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_libapa::cache::{
    apa_cache_flush_all_dirty, apa_cache_free, apa_cache_get_header,
};
use prussia_iop_libapa::journal::apa_journal_restore;
use prussia_iop_libapa::misc::apa_get_ilink_id;
use prussia_iop_libapa::{
    apa_cache_init, apa_delete, apa_delete_fix_prev, apa_get_format, apa_get_partition_max,
    apa_get_time, apa_remove_partition, ApaCache, ApaHeader, ApaPs2Time, APA_CACHE_FLAG_DIRTY,
    APA_FLAG_SUB, APA_IO_MODE_READ, APA_IO_MODE_WRITE, APA_MAGIC, APA_SECTOR_MBR,
    APA_SECTOR_SECTOR_ERROR,
};
use prussia_iop_rt::imports::{sceAtaDmaTransfer, sceAtaFlushCache, sceAtaInit, sceAtaSecurityUnLock};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("hdck", 1, 4);

const EPERM: i32 = 1;
const EEXIST: i32 = 17;
const ENXIO: i32 = 6;
const ATA_DIR_WRITE: i32 = 1;
const IO_WORDS: usize = 128 * 512 / 4;
const MINSIZE: u32 = 0x3ffff;

/// `ata_devinfo_t` (atad.h), 24 bytes.
#[repr(C)]
struct AtaDevInfo {
    exists: i32,
    has_packet: i32,
    total_sectors: u32,
    security_status: u32,
    lba48: u32,
    total_sectors_lba48: u32,
}

/// `struct HddInfo` (hdck.c).
#[derive(Clone, Copy)]
struct HddInfo {
    sectors: u32,
    max_part_size: u32,
    format: i32,
    status: i32,
}

/// `struct HdckPrivateData` (hdck.c); status counts 3 -> 0 as
/// the unit provesanced/unlocked/formatted (upstream unsigned
/// semantics are identical for the reachable values).
struct HdckPrivateData {
    hdd_info: [HddInfo; 2],
    error_partition_lba: u32,
    error_partition2_lba: u32,
    error_partition_prev_lba: u32,
    error_partition2_prev_lba: u32,
}

static mut PRIVATE_DATA: HdckPrivateData = HdckPrivateData {
    hdd_info: [
        HddInfo { sectors: 0, max_part_size: 0, format: 0, status: 3 },
        HddInfo { sectors: 0, max_part_size: 0, format: 0, status: 3 },
    ],
    error_partition_lba: 0,
    error_partition2_lba: 0,
    error_partition_prev_lba: 0,
    error_partition2_prev_lba: 0,
};

static mut IO_BUFFER: [u8; 128 * 512] = [0; 128 * 512];
static mut IO_BUFFER2: [u8; 128 * 512] = [0; 128 * 512];

#[inline(never)]
fn pd() -> *mut HdckPrivateData {
    core::hint::black_box(core::ptr::addr_of_mut!(PRIVATE_DATA))
}

#[inline(never)]
fn io_buffer(second: bool) -> *mut u8 {
    if second {
        core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(IO_BUFFER2)).as_mut_ptr() })
    } else {
        core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(IO_BUFFER)).as_mut_ptr() })
    }
}

#[inline(never)]
fn map_get(second: bool, idx: usize) -> u32 {
    unsafe { core::ptr::read_unaligned(io_buffer(second).add(idx * 4) as *const u32) }
}

#[inline(never)]
fn map_set(second: bool, idx: usize, val: u32) {
    unsafe { core::ptr::write_unaligned(io_buffer(second).add(idx * 4) as *mut u32, val) }
}

/// Bounds-checked copy of a 32-byte APA partition id for %s prints.
#[inline(never)]
fn id_str(id: &[u8; 32]) -> [u8; 33] {
    let mut out = [0u8; 33];
    let mut i = 0;
    while i < 32 {
        out[i] = id[i];
        i += 1;
    }
    out
}

#[inline(never)]
fn hdr(clink: *mut ApaCache) -> *mut ApaHeader {
    unsafe { (*clink).header }
}

/// `HdckUnlockHdd` (misc_hdck.c).
#[inline(never)]
fn hdck_unlock_hdd(unit: i32) -> i32 {
    let mut id = [0u8; 32];
    let mut result = apa_get_ilink_id(id.as_mut_ptr());
    if result == 0 {
        result = unsafe { sceAtaSecurityUnLock(unit, id.as_ptr() as *const c_void) };
    }
    result
}

extern "C" fn hdck_init(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn hdck_ret0(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn hdck_eperm_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _bd: *const u8,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_open(_f: *mut IopFile, _n: *const u8, _flags: i32, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_close(_f: *mut IopFile) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_read(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_write(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_lseek(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_ioctl(_f: *mut IopFile, _c: i32, _p: *mut c_void) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_str(_f: *mut IopFile, _n: *const u8) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_mkdir(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_dread(_f: *mut IopFile, _b: *mut IoxDirent) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_getstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoxStat) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_chstat(
    _f: *mut IopFile,
    _n: *const u8,
    _s: *mut IoxStat,
    _m: u32,
) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_rename(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_sync(_f: *mut IopFile, _d: *const u8, _flag: i32) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_lseek64(_f: *mut IopFile, _o: i64, _w: i32) -> i64 {
    -EPERM as i64
}

extern "C" fn hdck_eperm_readlink(
    _f: *mut IopFile,
    _p: *const u8,
    _b: *mut u8,
    _l: u32,
) -> i32 {
    -EPERM
}

extern "C" fn hdck_eperm_ioctl2(
    _f: *mut IopFile,
    _c: i32,
    _a: *mut c_void,
    _al: u32,
    _b: *mut c_void,
    _bl: u32,
) -> i32 {
    -EPERM
}

/// `AddPartitionToList` (HDCK_CHECK_CROSSLINK).
#[inline(never)]
fn add_partition_to_list(count: &mut u32, sector: u32) -> i32 {
    let mut i = 0u32;
    while i < *count {
        if map_get(false, i as usize) == sector {
            break;
        }
        i += 1;
    }
    // Single print site (two inlined copies of the literal would
    // emit two `lui` for one symbol and break srxfixup pairing).
    // Safety deviation: upstream writes past IOBuffer once the
    // 16K-entry map fills; report crosslink-style failure.
    if i == *count && (*count as usize) < IO_WORDS {
        map_set(false, *count as usize, sector);
        *count += 1;
        0
    } else {
        unsafe { Kprintf(b"found cross-linked partition: 0x%lx\n\0".as_ptr(), sector as i32) };
        -EEXIST
    }
}

/// Single-site print helpers (see `add_partition_to_list`).
#[inline(never)]
fn print_found_error() {
    unsafe { Kprintf(b"found error partition.\n\0".as_ptr()) };
}

#[inline(never)]
fn print_no_error() {
    unsafe { Kprintf(b"we do not have an error partition.\n\0".as_ptr()) };
}

/// `CheckAPAPartitionLinks`.
#[inline(never)]
fn check_apa_partition_links(device: i32, clink: *mut ApaCache) -> i32 {
    unsafe { Kprintf(b"scan partitions.\n\0".as_ptr()) };
    let mut result: i32 = 0;
    unsafe {
        (*pd()).error_partition2_lba = 0;
        (*pd()).error_partition_lba = 0;
        (*pd()).error_partition2_prev_lba = 0;
        (*pd()).error_partition_prev_lba = 0;
    }
    let mut parent_lba: u32 = 0;
    let mut partitions: u32 = 0;
    let mut current_lba = unsafe { (*hdr(clink)).next };
    loop {
        if current_lba == 0 {
            break;
        }
        result = add_partition_to_list(&mut partitions, current_lba);
        if result < 0 {
            break;
        }
        let clink2 = apa_cache_get_header(device, current_lba, APA_IO_MODE_READ, &mut result);
        if clink2.is_null() {
            break;
        }
        let (prev, start, next) = unsafe {
            ((*hdr(clink2)).prev, (*hdr(clink2)).start, (*hdr(clink2)).next)
        };
        if prev != parent_lba {
            unsafe {
                Kprintf(b"found invalid previous partition address, fix it.\n\0".as_ptr());
                (*hdr(clink2)).prev = parent_lba;
                (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
            }
            apa_cache_flush_all_dirty(device);
        }
        parent_lba = start;
        current_lba = next;
        apa_cache_free(clink2);
    }

    if result == 0 {
        if unsafe { (*hdr(clink)).prev } != parent_lba {
            unsafe {
                Kprintf(b"found invalid last partition address, fix it.\n\0".as_ptr());
                (*hdr(clink)).prev = parent_lba;
                (*clink).flags |= APA_CACHE_FLAG_DIRTY;
            }
            apa_cache_flush_all_dirty(device);
        }
        print_no_error();
    } else {
        print_found_error();
        unsafe {
            (*pd()).error_partition_lba = current_lba;
            (*pd()).error_partition_prev_lba = parent_lba;
        }
        current_lba = unsafe { (*hdr(clink)).prev };
        parent_lba = 0;
        partitions = 0;
        loop {
            if current_lba == 0 {
                break;
            }
            result = add_partition_to_list(&mut partitions, current_lba);
            if result < 0 {
                break;
            }
            let clink2 = apa_cache_get_header(device, current_lba, APA_IO_MODE_READ, &mut result);
            if clink2.is_null() {
                break;
            }
            let (next, start, prev) = unsafe {
                ((*hdr(clink2)).next, (*hdr(clink2)).start, (*hdr(clink2)).prev)
            };
            if next != parent_lba {
                unsafe {
                    Kprintf(b"found invalid next partition address, fix it.\n\0".as_ptr());
                    (*hdr(clink2)).next = parent_lba;
                    (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
                }
                apa_cache_flush_all_dirty(device);
            }
            parent_lba = start;
            current_lba = prev;
            apa_cache_free(clink2);
        }

        if result == 0 {
            if unsafe { (*hdr(clink)).next } != parent_lba {
                unsafe {
                    Kprintf(b"found invalid first partition address, fix it.\n\0".as_ptr());
                    (*hdr(clink)).next = parent_lba;
                    (*clink).flags |= APA_CACHE_FLAG_DIRTY;
                }
                apa_cache_flush_all_dirty(device);
            }
            unsafe {
                Kprintf(b"found inconsistency, but already fixed.\n\0".as_ptr());
                print_no_error();
                (*pd()).error_partition_lba = 0;
            }
        } else {
            unsafe {
                print_found_error();
                (*pd()).error_partition2_lba = current_lba;
                (*pd()).error_partition2_prev_lba = parent_lba;
            }
        }
    }
    unsafe { (*pd()).error_partition_lba as i32 }
}

/// `EraseSector`.
#[inline(never)]
fn erase_sector(unit: i32, buffer: *mut u8, lba: u32) {
    unsafe {
        core::ptr::write_bytes(buffer, 0, 512);
        sceAtaDmaTransfer(unit, buffer as *mut c_void, lba, 1, ATA_DIR_WRITE);
        sceAtaFlushCache(unit);
    }
}

/// `RemoveBadPartitions` (upstream header-flags quirk preserved).
#[inline(never)]
fn remove_bad_partitions(device: i32, clink: *mut ApaCache) {
    unsafe { Kprintf(b"remove all partitions after unreadable one.\n\0".as_ptr()) };
    let mut result: i32 = 0;
    let prev_lba = unsafe { (*pd()).error_partition_prev_lba };
    let clink2 = apa_cache_get_header(device, prev_lba, APA_IO_MODE_READ, &mut result);
    if !clink2.is_null() {
        unsafe {
            (*hdr(clink2)).next = 0;
            (*hdr(clink)).prev = prev_lba;
            (*hdr(clink2)).flags |= APA_CACHE_FLAG_DIRTY;
            (*hdr(clink)).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device);
        apa_cache_free(clink2);
        unsafe {
            (*pd()).error_partition2_lba = 0;
            (*pd()).error_partition_lba = 0;
        }
    }
}

/// `RecoverSubPartition`.
#[inline(never)]
fn recover_sub_partition(
    clink: *mut ApaCache,
    lba: u32,
    previous: u32,
    sublength: u32,
    substart: u32,
    typ: u16,
    sub: i32,
) {
    let mut result: i32 = 0;
    let device = unsafe { (*clink).device };
    let clink2 = apa_cache_get_header(device, lba, APA_IO_MODE_WRITE, &mut result);
    unsafe { Kprintf(b"found this sub partition's main, so I recover it.\n\0".as_ptr()) };
    if clink2.is_null() {
        return;
    }
    unsafe {
        let h = &mut *hdr(clink2);
        core::ptr::write_bytes(h as *mut ApaHeader as *mut u8, 0, 1024);
        h.magic = APA_MAGIC;
        h.start = lba;
        if lba < (*hdr(clink)).prev {
            h.next = lba.wrapping_add(sublength);
        }
        h.prev = previous;
        h.length = sublength;
        h.typ = typ;
        h.flags = APA_FLAG_SUB;
        h.main = substart;
        h.number = sub as u32;
        apa_get_time(&mut h.created);
        (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
    }
    apa_cache_flush_all_dirty(device);
    apa_cache_free(clink2);
}

/// One direction (forward=true) of `RecoverPartitionIfSub`.
/// Returns true when both error slots cleared (upstream `return`).
#[inline(never)]
fn recover_one_direction(device: i32, clink: *mut ApaCache, forward: bool) -> bool {
    unsafe { Kprintf(b"check if error partition is belong to someone as sub partition.\n\0".as_ptr()) };
    let mut result: i32 = 0;
    let mut next_part = if forward {
        unsafe { (*hdr(clink)).next }
    } else {
        unsafe { (*hdr(clink)).prev }
    };
    let skip = if forward {
        next_part == 0 || unsafe { (*pd()).error_partition_lba } == next_part
    } else {
        next_part == 0 || next_part == unsafe { (*pd()).error_partition2_lba }
    };
    if skip {
        return false;
    }
    while {
        let c = apa_cache_get_header(device, next_part, APA_IO_MODE_READ, &mut result);
        if c.is_null() {
            false
        } else {
            let (typ, flags, nsub) = unsafe {
                ((*hdr(c)).typ, (*hdr(c)).flags, (*hdr(c)).nsub)
            };
            if typ != 0 && (flags & APA_FLAG_SUB == 0) {
                let mut sub: u32 = 0;
                while sub < nsub {
                    let (ss, sl) = unsafe {
                        let s = (*hdr(c)).subs.as_ptr().add(sub as usize);
                        ((*s).start, (*s).length)
                    };
                    let count = (sub + 1) as i32;
                    if unsafe { (*pd()).error_partition_lba } != 0
                        && ss == unsafe { (*pd()).error_partition_lba }
                    {
                        let (el, ep, e2) = unsafe {
                            (
                                (*pd()).error_partition_lba,
                                (*pd()).error_partition_prev_lba,
                                (*pd()).error_partition2_lba,
                            )
                        };
                        recover_sub_partition(
                            clink,
                            el,
                            ep,
                            sl,
                            unsafe { (*hdr(c)).start },
                            typ,
                            count,
                        );
                        unsafe {
                            if e2 == el {
                                (*pd()).error_partition2_lba = 0;
                            }
                            (*pd()).error_partition_lba = 0;
                        }
                    }
                    if unsafe { (*pd()).error_partition2_lba } != 0
                        && ss == unsafe { (*pd()).error_partition2_lba }
                    {
                        let e2 = unsafe { (*pd()).error_partition2_lba };
                        let ep = unsafe { (*pd()).error_partition_lba };
                        recover_sub_partition(
                            clink,
                            e2,
                            ep,
                            sl,
                            unsafe { (*hdr(c)).start },
                            typ,
                            count,
                        );
                        unsafe { (*pd()).error_partition2_lba = 0 };
                    }
                    sub += 1;
                }
            }
            next_part = if forward {
                unsafe { (*hdr(c)).next }
            } else {
                unsafe { (*hdr(c)).prev }
            };
            apa_cache_free(c);
            if unsafe { (*pd()).error_partition_lba } == 0
                && unsafe { (*pd()).error_partition2_lba } == 0
            {
                return true;
            }
            !(next_part == 0 || next_part == unsafe { (*pd()).error_partition_lba })
        }
    } {}
    false
}

/// `RecoverPartitionIfSub`.
#[inline(never)]
fn recover_partition_if_sub(device: i32, clink: *mut ApaCache) {
    if recover_one_direction(device, clink, true) {
        return;
    }
    let _ = recover_one_direction(device, clink, false);
}

/// `apaCreateAlignedEmptyPartition`.
#[inline(never)]
fn create_aligned_empty_partition(
    clink: *mut ApaCache,
    lba: u32,
    mut length: u32,
) -> *mut ApaCache {
    let device = unsafe { (*clink).device };
    length >>= 1;
    while MINSIZE < length {
        if lba.wrapping_rem(length) == 0 {
            let result = apa_remove_partition(
                device,
                lba,
                lba.wrapping_add(length),
                unsafe { (*hdr(clink)).start },
                length,
            );
            unsafe {
                (*hdr(clink)).next = lba;
                (*clink).flags |= APA_CACHE_FLAG_DIRTY;
            }
            apa_cache_flush_all_dirty(device);
            apa_cache_free(clink);
            return result;
        }
        length >>= 1;
    }
    core::ptr::null_mut()
}

/// `MarkUnreadablePartionAsEmpty` (upstream spelling kept in docs).
#[inline(never)]
fn mark_unreadable_partition_as_empty(device: i32, lba: u32, parent: u32, mut length: u32) {
    let mut result: i32 = 0;
    let mut clink = apa_cache_get_header(device, parent, APA_IO_MODE_READ, &mut result);
    unsafe { Kprintf(b"make unreadable partition as empty.\n\0".as_ptr()) };
    if !clink.is_null() {
        while length != 0 {
            let mut new_length: u32 = 0;
            let mut i: i32 = 31;
            while i >= 0 {
                new_length = 1u32 << i;
                if new_length & length != 0 {
                    break;
                }
                i -= 1;
            }
            let clink_len;
            if lba.wrapping_rem(new_length) != 0 {
                clink = create_aligned_empty_partition(clink, lba, new_length);
                if clink.is_null() {
                    break;
                }
                clink_len = unsafe { (*hdr(clink)).length };
            } else {
                let parent_start = unsafe { (*hdr(clink)).start };
                let _ = apa_remove_partition(
                    device,
                    lba,
                    lba.wrapping_add(new_length),
                    parent_start,
                    new_length,
                );
                unsafe {
                    (*hdr(clink)).next = lba;
                    (*clink).flags |= APA_CACHE_FLAG_DIRTY;
                }
                apa_cache_flush_all_dirty(device);
                clink_len = unsafe { (*hdr(clink)).length };
                apa_cache_free(clink);
            }
            length = length.wrapping_sub(clink_len);
        }
        if !clink.is_null() {
            apa_cache_free(clink);
        }
        unsafe {
            (*pd()).error_partition2_lba = 0;
            (*pd()).error_partition_lba = 0;
        }
    }
}

/// `DeleteFreePartitions`.
#[inline(never)]
fn delete_free_partitions(device: i32, clink: *mut ApaCache) {
    let mut result: i32 = 0;
    let mut sector = unsafe { (*hdr(clink)).next };
    while sector != 0 {
        let mut clink2 = apa_cache_get_header(device, sector, APA_IO_MODE_READ, &mut result);
        if clink2.is_null() {
            break;
        }
        if unsafe { (*hdr(clink2)).typ } == 0 {
            clink2 = apa_delete_fix_prev(clink2, &mut result);
            if clink2.is_null() {
                break;
            }
        }
        sector = unsafe { (*hdr(clink2)).next };
        apa_cache_free(clink2);
    }
}

/// `ReadPartitionMap`.
#[inline(never)]
fn read_partition_map(
    device: i32,
    clink: *mut ApaCache,
    main_count: &mut i32,
    sub_count: &mut i32,
) -> i32 {
    let mut result: i32 = 0;
    *main_count = 0;
    *sub_count = 0;
    let mut sector = unsafe { (*hdr(clink)).next };
    while sector != 0 {
        let clink2 = apa_cache_get_header(device, sector, APA_IO_MODE_READ, &mut result);
        if clink2.is_null() {
            break;
        }
        let (typ, flags, start, length, nsub, number, main) = unsafe {
            let h = &*hdr(clink2);
            (h.typ, h.flags, h.start, h.length, h.nsub, h.number, h.main)
        };
        if typ != 0 {
            if flags & APA_FLAG_SUB == 0 {
                unsafe {
                    Kprintf(
                        b"main, start %08lx, nsector %08lx, nsub %ld, id %s\n\0".as_ptr(),
                        start as i32,
                        length as i32,
                        nsub as i32,
                        id_str(&hdr(clink2).as_ref().unwrap().id).as_ptr(),
                    )
                };
                if (*main_count as usize) < IO_WORDS {
                    map_set(false, *main_count as usize, start);
                }
                *main_count += 1;
            }
            if flags & APA_FLAG_SUB != 0 {
                unsafe {
                    Kprintf(
                        b"sub , start %08lx, nsector %08lx, num %2ld, main %08lx\n\0".as_ptr(),
                        start as i32,
                        length as i32,
                        number as i32,
                        main as i32,
                    )
                };
                if (*sub_count as usize) < IO_WORDS {
                    map_set(true, *sub_count as usize, start);
                }
                *sub_count += 1;
            }
        }
        sector = unsafe { (*hdr(clink2)).next };
        apa_cache_free(clink2);
    }
    result
}

/// `CheckPartitions`.
#[inline(never)]
fn check_partitions(device: i32, clink: *mut ApaCache) -> i32 {
    let mut main_count: i32 = 0;
    let mut sub_count: i32 = 0;
    let mut result = read_partition_map(device, clink, &mut main_count, &mut sub_count);
    if result == 0 {
        unsafe { Kprintf(b"check main partitions.\n\0".as_ptr()) };
        let mut i: i32 = 0;
        while i < main_count && result == 0 {
            let main_start = map_get(false, i as usize);
            let clink2 = apa_cache_get_header(device, main_start, APA_IO_MODE_READ, &mut result);
            if !clink2.is_null() {
                let mut missing_sub_found = false;
                let mut sub: u32 = 0;
                loop {
                    let nsub = unsafe { (*hdr(clink2)).nsub };
                    if sub >= nsub {
                        break;
                    }
                    let sub_start = unsafe { (*(*hdr(clink2)).subs.as_ptr().add(sub as usize)).start };
                    let mut flag = false;
                    let mut count: i32 = 0;
                    while count < sub_count {
                        if sub_start == map_get(true, count as usize) {
                            flag = true;
                            break;
                        }
                        count += 1;
                    }
                    if !flag {
                        unsafe { Kprintf(b"missing sub partition found.\n\0".as_ptr()) };
                        if !missing_sub_found {
                            unsafe {
                                (*hdr(clink2)).nsub = sub;
                                (*clink2).flags |= APA_CACHE_FLAG_DIRTY;
                            }
                            missing_sub_found = true;
                            apa_cache_flush_all_dirty(device);
                        }
                    } else if missing_sub_found {
                        unsafe {
                            Kprintf(b"remove sub partition follows missing partition.\n\0".as_ptr())
                        };
                        let clink_sub =
                            apa_cache_get_header(device, sub_start, APA_IO_MODE_READ, &mut result);
                        if !clink_sub.is_null() {
                            result = apa_delete(clink_sub);
                        }
                    }
                    sub += 1;
                }
                apa_cache_free(clink2);
            }
            i += 1;
        }

        if result >= 0 {
            result = read_partition_map(device, clink, &mut main_count, &mut sub_count);
            if result == 0 {
                unsafe { Kprintf(b"check sub partitions.\n\0".as_ptr()) };
                let mut sub: i32 = 0;
                while sub < sub_count && result == 0 {
                    let sub_start = map_get(true, sub as usize);
                    let clink2 =
                        apa_cache_get_header(device, sub_start, APA_IO_MODE_READ, &mut result);
                    if clink2.is_null() {
                        break;
                    }
                    let main_of_sub = unsafe { (*hdr(clink2)).main };
                    let mut idx: i32 = 0;
                    while idx < main_count && map_get(false, idx as usize) != main_of_sub {
                        idx += 1;
                    }
                    if main_count == idx {
                        unsafe {
                            Kprintf(
                                b"this sub(start = %08lx)is not belong to anyone, remove it.\n\0"
                                    .as_ptr(),
                                sub_start as i32,
                            )
                        };
                        result = apa_delete(clink2);
                        if result != 0 {
                            unsafe { Kprintf(b"remove partition failed.\n\0".as_ptr()) };
                        }
                    } else {
                        let clink_sub =
                            apa_cache_get_header(device, main_of_sub, APA_IO_MODE_READ, &mut result);
                        if !clink_sub.is_null() {
                            // Upstream compares against the sub's nsub
                            // here (not the main's); preserved.
                            let sub_nsub = unsafe { (*hdr(clink2)).nsub };
                            let mut count: u32 = 0;
                            while count < sub_nsub {
                                let s = unsafe {
                                    (*(*hdr(clink_sub)).subs.as_ptr().add(count as usize)).start
                                };
                                if s == sub_start {
                                    break;
                                }
                                count += 1;
                            }
                            if unsafe { (*hdr(clink_sub)).nsub } == count {
                                unsafe {
                                    Kprintf(b"this subpartition is not belong to sub list.\n\0".as_ptr())
                                };
                                let _ = apa_delete(clink2);
                                apa_cache_free(clink_sub);
                            } else {
                                apa_cache_free(clink_sub);
                                apa_cache_free(clink2);
                            }
                        } else {
                            apa_cache_free(clink2);
                        }
                    }
                    sub += 1;
                }
            }
        }
    }
    result
}

/// `HdckDevctl`.
#[inline(never)]
fn hdck_devctl_impl(fd: *mut IopFile) -> i32 {
    let unit = unsafe { (*fd).unit };
    if unit < 0 || unit > 1 {
        return -ENXIO;
    }
    if unsafe { (*pd()).hdd_info[unit as usize].status } != 0 {
        return -ENXIO;
    }
    let mut result: i32 = 0;
    let clink = apa_cache_get_header(unit, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut result);
    if !clink.is_null() {
        let mut bad_parts: i32 = 0;
        loop {
            if check_apa_partition_links(unit, clink) == 0 {
                break;
            }
            let (el, e2) = unsafe {
                ((*pd()).error_partition_lba, (*pd()).error_partition2_lba)
            };
            if el == e2 {
                unsafe { Kprintf(b"only one partition has problem, try to fix it.\n\0".as_ptr()) };
                recover_partition_if_sub(unit, clink);
                let (el, e2) = unsafe {
                    ((*pd()).error_partition_lba, (*pd()).error_partition2_lba)
                };
                if el != 0 && e2 != 0 {
                    if unsafe { (*hdr(clink)).prev } != el {
                        let (ep, e2p) = unsafe {
                            ((*pd()).error_partition_prev_lba, (*pd()).error_partition2_prev_lba)
                        };
                        mark_unreadable_partition_as_empty(
                            unit,
                            el,
                            ep,
                            e2p.wrapping_sub(el),
                        );
                    } else {
                        remove_bad_partitions(unit, clink);
                    }
                } else {
                    continue;
                }
            } else if el < e2 {
                unsafe {
                    Kprintf(b"two or more partitions have problem, try to fix it.\n\0".as_ptr())
                };
                recover_partition_if_sub(unit, clink);
                let (el, e2) = unsafe {
                    ((*pd()).error_partition_lba, (*pd()).error_partition2_lba)
                };
                if el != 0 && e2 != 0 {
                    let last = unsafe { (*hdr(clink)).prev };
                    if last != el && last != e2 {
                        let (ep, e2p) = unsafe {
                            ((*pd()).error_partition_prev_lba, (*pd()).error_partition2_prev_lba)
                        };
                        mark_unreadable_partition_as_empty(
                            unit,
                            el,
                            ep,
                            e2p.wrapping_sub(el),
                        );
                    } else {
                        remove_bad_partitions(unit, clink);
                    }
                } else {
                    continue;
                }
            } else {
                unsafe { Kprintf(b"partition table completely inconsistent.\n\0".as_ptr()) };
                remove_bad_partitions(unit, clink);
            }
            bad_parts += 1;
            if bad_parts == 9 {
                break;
            }
        }

        erase_sector(unit, io_buffer(false), APA_SECTOR_SECTOR_ERROR);
        delete_free_partitions(unit, clink);
        result = check_partitions(unit, clink);

        apa_cache_free(clink);
        unsafe { Kprintf(b"done\n\0".as_ptr()) };
    } else {
        unsafe { Kprintf(b"cannot read mbr partition, I cannot continue.\n\0".as_ptr()) };
    }
    result
}

extern "C" fn hdck_devctl(
    file: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    hdck_devctl_impl(file)
}

static HDCK_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: hdck_init,
    deinit: hdck_ret0,
    format: hdck_eperm_format,
    open: hdck_eperm_open,
    close: hdck_eperm_close,
    read: hdck_eperm_read,
    write: hdck_eperm_write,
    lseek: hdck_eperm_lseek,
    ioctl: hdck_eperm_ioctl,
    remove: hdck_eperm_str,
    mkdir: hdck_eperm_mkdir,
    rmdir: hdck_eperm_str,
    dopen: hdck_eperm_str,
    dclose: hdck_eperm_close,
    dread: hdck_eperm_dread,
    getstat: hdck_eperm_getstat,
    chstat: hdck_eperm_chstat,
    rename: hdck_eperm_rename,
    chdir: hdck_eperm_str,
    sync: hdck_eperm_sync,
    mount: hdck_eperm_mount,
    umount: hdck_eperm_str,
    lseek64: hdck_eperm_lseek64,
    devctl: hdck_devctl,
    symlink: hdck_eperm_rename,
    readlink: hdck_eperm_readlink,
    ioctl2: hdck_eperm_ioctl2,
};

static mut HDCK_DEVICE: IopDevice = IopDevice {
    name: b"hdck\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"HDCK\0".as_ptr(),
    ops: core::ptr::addr_of!(HDCK_OPS) as *const IopDeviceOpsX as *const IopDeviceOps,
};

/// Single-site print helpers for the entry path (the compiler
/// clones the probe loop body, which would otherwise emit two
/// `lui` per literal and break srxfixup pairing).
#[inline(never)]
fn print_ata_init_failed() {
    unsafe { Kprintf(b"error: ata initialization failed.\n\0".as_ptr()) };
}

#[inline(never)]
fn print_disk(i: i32, sectors: u32, max_part_size: u32) {
    unsafe {
        Kprintf(
            b"disk%d: 0x%08lx sectors, max 0x%08lx\n\0".as_ptr(),
            i,
            sectors as i32,
            max_part_size as i32,
        )
    };
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let mut time = ApaPs2Time::default();
    if apa_get_time(&mut time) != 0 {
        unsafe { Kprintf(b"error: could not get date\n\0".as_ptr()) };
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        Kprintf(
            b"%02d:%02d:%02d %02d/%02d/%d\n\0".as_ptr(),
            time.hour as i32,
            time.min as i32,
            time.sec as i32,
            time.month as i32,
            time.day as i32,
            time.year as i32,
        )
    };

    let mut i: i32 = 0;
    while i < 2 {
        let p = unsafe { sceAtaInit(i) } as *mut AtaDevInfo;
        if p.is_null() {
            print_ata_init_failed();
            return MODULE_NO_RESIDENT_END;
        }
        let (exists, has_packet, total) = unsafe {
            ((*p).exists, (*p).has_packet, (*p).total_sectors)
        };
        if exists != 0 && has_packet == 0 {
            let info = unsafe { &mut (*pd()).hdd_info[i as usize] };
            info.status -= 1;
            info.sectors = total;
            info.max_part_size = apa_get_partition_max(total);
            if hdck_unlock_hdd(i) == 0 {
                info.status -= 1;
            }
            print_disk(i, info.sectors, info.max_part_size);
        }
        i += 1;
    }

    apa_cache_init(0x100);
    let mut i: i32 = 0;
    while i < 2 {
        if unsafe { (*pd()).hdd_info[i as usize].status } < 2 {
            if apa_journal_restore(i) != 0 {
                return MODULE_NO_RESIDENT_END;
            }
            if apa_get_format(i, &mut unsafe { (*pd()).hdd_info[i as usize].format }) != 0 {
                unsafe { (*pd()).hdd_info[i as usize].status -= 1 };
            }
        }
        i += 1;
    }

    let _ = unsafe { DelDrv(b"hdck\0".as_ptr()) };
    if unsafe { AddDrv(core::ptr::addr_of!(HDCK_DEVICE) as *const c_void) } == 0 {
        unsafe { Kprintf(b"driver start.\n\0".as_ptr()) };
        return MODULE_RESIDENT_END;
    }
    MODULE_NO_RESIDENT_END
}
