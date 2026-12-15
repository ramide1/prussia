//! `hdsk` IOP module (ps2sdk `iop/hdd/hdsk` port, v1.4 with
//! `APA_OSD_VER` and `HDSK_SUPPORT_HDLFS=1` as in the upstream
//! Makefile): APA defragmenter driver.
//!
//! Registers an iomanX filesystem device `hdsk` with `EPERM`
//! stubs for every operation except `devctl`, which exposes
//! free-space accounting (`GET_FREE`), a defrag simulation
//! estimate (`GET_HDD_STAT`, over an in-memory bitmap mirror
//! of the partition chain, `sim.c`) and the real defrag job
//! (`START` spawns the worker thread at priority 0x7b that
//! copies partitions into same-sized free blocks at double
//! alignment, `WAIT`/`POLL` join through an eventflag,
//! `GET_STATUS`/`GET_PROGRESS`/`STOP` report/control it).
//! Built on the `prussia_iop_libapa` rlib over raw `sceAta*`
//! transfers through the dev9 `atad` driver, like `hdck`.
//!
//! Transliterated from ps2sdk `hdsk.c` + `sim.c` + `hdl.c` +
//! `misc_hdsk.c` (Academic Free License 2.0), including
//! upstream quirks: the double `apaCacheFree` of the
//! destination header after a successful block move (the
//! BUGBUG the original source notes), the sector double-count
//! in the simulated free-space walk, `hdskGetPartitionPrev`
//! reading through a just-freed cache slot (snapshot here),
//! the infinite loop when the next header cannot be read in
//! `SplitEmptyPartition`, and the `_tmp` staging partition
//! used to swap headers without losing a main partition.
//! Safety deviations (documented): null cache allocations and
//! a full bitmap table stop instead of dereferencing/writing
//! out of bounds, zero divisors in the coalescing modulo
//! checks break the walk, `hdskSimDeleteFixNext` stops after
//! clearing its node (upstream dereferences the cleared
//! node), a null devctl buffer yields `-EINVAL`, and
//! `fd->unit` outside 0..2 yields `-ENXIO`. `APA_PRINTF`
//! (stdio `printf` upstream) is `Kprintf` here. Log strings
//! inside the shared libapa keep its `hdck:` prefix (the
//! numbers are identical; only the tag differs).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o hdsk.irx
//! target/iop/release/prussia_iop_hdsk`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::eventflag::{EventFlag, EventFlagConfig, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{AddDrv, DelDrv, Kprintf, PollEventFlag, StartThread, WaitEventFlag};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_libapa::cache::{
    apa_cache_flush_all_dirty, apa_cache_free, apa_cache_get_header, apa_cache_link,
    apa_cache_unlink,
};
use prussia_iop_libapa::journal::apa_journal_restore;
use prussia_iop_libapa::misc::apa_get_ilink_id;
use prussia_iop_libapa::{
    apa_cache_init, apa_cache_alloc, apa_delete, apa_get_format, apa_get_free_sectors,
    apa_get_next_header, apa_get_partition_max, apa_get_time, apa_remove_partition, ApaCache,
    ApaDeviceInfo, ApaHeader, ApaPs2Time, APA_CACHE_FLAG_DIRTY, APA_FLAG_SUB, APA_IO_MODE_READ,
    APA_MAGIC, APA_MODVER, APA_SECTOR_MBR, APA_TYPE_FREE,
};
use prussia_iop_rt::imports::{sceAtaDmaTransfer, sceAtaInit, sceAtaSecurityUnLock};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("hdsk", 1, 4);

const EPERM: i32 = 1;
const EIO: i32 = 5;
const ENXIO: i32 = 6;
const EINVAL: i32 = 22;
const KE_EVF_COND: i32 = -421;
const ATA_DIR_READ: i32 = 0;
const ATA_DIR_WRITE: i32 = 1;
const HDSK_MIN_PART_SIZE: u32 = 0x0004_0000;
const IOBUFFER_SECTORS: u32 = 256;
const BITMAP_SIZE: usize = 0x4001;
const APA_TYPE_HDLFS: u16 = 0x1337;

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

/// `struct hdskStat` (hdsk-devctl.h), the devctl result.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct HdskStat {
    free_sectors: u32,
    total: u32,
}

/// `struct hdskBitmap` (hdsk.h): the sim list node. The first
/// two fields overlay `ApaCache.next`/`tail`, which is what
/// the upstream cast-based link/unlink uses.
#[repr(C)]
#[derive(Clone, Copy)]
struct HdskBitmap {
    next: *mut HdskBitmap,
    prev: *mut HdskBitmap,
    start: u32,
    length: u32,
    typ: u32,
}

const _: () = assert!(core::mem::size_of::<HdskBitmap>() == 20);

/// Module state (thread/eventflag ids, job status).
struct HdskState {
    ef_id: i32,
    thread_id: i32,
    stop_flag: i32,
    status: i32,
    progress: u32,
    total_copied: u32,
    bitmap_used: i32,
}

static mut STATE: HdskState = HdskState {
    ef_id: 0,
    thread_id: 0,
    stop_flag: 0,
    status: 0,
    progress: 0,
    total_copied: 0,
    bitmap_used: 0,
};

static mut HDD_INFO: [ApaDeviceInfo; 2] = [
    ApaDeviceInfo {
        total_lba: 0,
        partition_max_size: 0,
        format: 0,
        status: 3,
    },
    ApaDeviceInfo {
        total_lba: 0,
        partition_max_size: 0,
        format: 0,
        status: 3,
    },
];

#[repr(align(16))]
struct IoBuf([u8; (IOBUFFER_SECTORS * 512) as usize]);
static mut IO_BUFFER: IoBuf = IoBuf([0; (IOBUFFER_SECTORS * 512) as usize]);

#[repr(align(16))]
struct BitmapBuf([HdskBitmap; BITMAP_SIZE]);
static mut BITMAP: BitmapBuf = BitmapBuf([HdskBitmap {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    start: 0,
    length: 0,
    typ: 0,
}; BITMAP_SIZE]);

#[inline(never)]
fn st() -> *mut HdskState {
    core::hint::black_box(core::ptr::addr_of_mut!(STATE))
}

#[inline(never)]
fn hdd_info() -> *mut ApaDeviceInfo {
    core::hint::black_box(core::ptr::addr_of_mut!(HDD_INFO) as *mut ApaDeviceInfo)
}

#[inline(never)]
fn io_buffer() -> *mut u8 {
    core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(IO_BUFFER)).0.as_mut_ptr() })
}

#[inline(never)]
fn bitmap() -> *mut HdskBitmap {
    core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(BITMAP)).0.as_mut_ptr() })
}

#[inline(never)]
fn get_stop() -> i32 {
    unsafe { (*st()).stop_flag }
}

#[inline(never)]
fn hdr(clink: *mut ApaCache) -> *mut ApaHeader {
    unsafe { (*clink).header }
}

fn bmp_next(p: *mut HdskBitmap) -> *mut HdskBitmap {
    unsafe { (*p).next }
}
fn bmp_prev(p: *mut HdskBitmap) -> *mut HdskBitmap {
    unsafe { (*p).prev }
}

/// `HdskUnlockHdd` (misc_hdsk.c).
#[inline(never)]
fn hdsk_unlock_hdd(unit: i32) -> i32 {
    let mut id = [0u8; 32];
    let mut result = apa_get_ilink_id(id.as_mut_ptr());
    if result == 0 {
        result = unsafe { sceAtaSecurityUnLock(unit, id.as_ptr() as *const c_void) };
    }
    result
}

extern "C" fn hdsk_init(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn hdsk_ret0(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn hdsk_eperm_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _bd: *const u8,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_open(_f: *mut IopFile, _n: *const u8, _flags: i32, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_close(_f: *mut IopFile) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_read(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_write(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_lseek(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_ioctl(_f: *mut IopFile, _c: i32, _p: *mut c_void) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_str(_f: *mut IopFile, _n: *const u8) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_mkdir(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_dread(_f: *mut IopFile, _b: *mut IoxDirent) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_getstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoxStat) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_chstat(
    _f: *mut IopFile,
    _n: *const u8,
    _s: *mut IoxStat,
    _m: u32,
) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_rename(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_sync(_f: *mut IopFile, _d: *const u8, _flag: i32) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_lseek64(_f: *mut IopFile, _o: i64, _w: i32) -> i64 {
    -EPERM as i64
}

extern "C" fn hdsk_eperm_readlink(
    _f: *mut IopFile,
    _p: *const u8,
    _b: *mut u8,
    _l: u32,
) -> i32 {
    -EPERM
}

extern "C" fn hdsk_eperm_ioctl2(
    _f: *mut IopFile,
    _c: i32,
    _a: *mut c_void,
    _al: u32,
    _b: *mut c_void,
    _bl: u32,
) -> i32 {
    -EPERM
}

/// `hdskRemoveTmp`: delete the `_tmp` staging main partition
/// (and its subs), then zero the two sectors at its old data
/// start so no stale header survives there.
#[inline(never)]
fn hdsk_remove_tmp(device: i32) -> i32 {
    let mut result: i32 = 0;
    let mut clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut result);
    while !clink.is_null() {
        let is_sub = unsafe { (*hdr(clink)).flags } & APA_FLAG_SUB != 0;
        if !is_sub {
            let id = unsafe { &(*hdr(clink)).id };
            let mut match_tmp = id[0] == b'_' && id[1] == b't' && id[2] == b'm' && id[3] == b'p';
            let mut i = 4;
            while i < 32 {
                if id[i] != 0 {
                    match_tmp = false;
                }
                i += 1;
            }
            if match_tmp {
                break;
            }
        }
        clink = apa_get_next_header(clink, &mut result);
    }

    if result == 0 && !clink.is_null() {
        unsafe { Kprintf(b"remove _tmp\n\0".as_ptr()) };
        let mut sub = unsafe { (*hdr(clink)).nsub } as i32;
        let start = unsafe { (*hdr(clink)).start }.wrapping_add(0x2000);
        unsafe {
            (*hdr(clink)).nsub = 0;
            (*clink).flags |= APA_CACHE_FLAG_DIRTY;
        }
        apa_cache_flush_all_dirty(device);

        sub -= 1;
        while sub != -1 {
            let sub_start = unsafe {
                (*(*hdr(clink)).subs.as_ptr().add(sub as usize)).start
            };
            let clink_sub =
                apa_cache_get_header(device, sub_start, APA_IO_MODE_READ, &mut result);
            if !clink_sub.is_null() {
                result = apa_delete(clink_sub);
                if result != 0 {
                    break;
                }
            }
            sub -= 1;
        }

        let _ = apa_delete(clink);
        let slot = apa_cache_alloc();
        if !slot.is_null() {
            unsafe {
                core::ptr::write_bytes((*slot).header as *mut u8, 0, 1024);
                sceAtaDmaTransfer(
                    device,
                    (*slot).header as *mut c_void,
                    start,
                    2,
                    ATA_DIR_WRITE,
                );
            }
            apa_cache_free(slot);
        }
    }
    result
}

/// `hdskFindEmptyPartition`.
#[inline(never)]
fn hdsk_find_empty_partition(device: i32, size: u32) -> *mut ApaCache {
    let mut result: i32 = 0;
    let mut clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut result);
    while !clink.is_null() {
        let (len, typ) = unsafe { ((*hdr(clink)).length, (*hdr(clink)).typ) };
        if len != size || typ != APA_TYPE_FREE {
            clink = apa_get_next_header(clink, &mut result);
            if get_stop() != 0 {
                apa_cache_free(clink);
                return core::ptr::null_mut();
            }
        } else {
            break;
        }
    }
    if !clink.is_null() {
        unsafe {
            Kprintf(
                b"found empty partition at %08lx, size %08lx.\n\0".as_ptr(),
                (*hdr(clink)).start as i32,
                (*hdr(clink)).length as i32,
            )
        };
    }
    clink
}

/// `hdskIsPartitionOfSize`.
#[inline(never)]
fn hdsk_is_partition_of_size(device: i32, sector: u32, size: u32) -> i32 {
    let mut result: i32 = 0;
    let mut return_value: i32 = 1;
    let clink = apa_cache_get_header(device, sector, APA_IO_MODE_READ, &mut result);
    if !clink.is_null() {
        if unsafe { (*hdr(clink)).typ } == APA_TYPE_FREE {
            return_value = if unsafe { (*hdr(clink)).length } ^ size != 0 {
                1
            } else {
                0
            };
        }
        apa_cache_free(clink);
    }
    return_value
}

/// `hdskGetPartitionPrev` (upstream reads the slot after
/// freeing it; the value is snapshotted before the free here).
#[inline(never)]
fn hdsk_get_partition_prev(device: i32) -> u32 {
    let mut result: i32 = 0;
    let clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut result);
    if !clink.is_null() {
        let prev = unsafe { (*hdr(clink)).prev };
        apa_cache_free(clink);
        return prev;
    }
    0
}

/// `hdskFindLastUsedPartition`.
#[inline(never)]
fn hdsk_find_last_used_partition(
    device: i32,
    size: u32,
    start: u32,
    mode: i32,
) -> *mut ApaCache {
    let mut result: i32 = 0;
    let mut clink: *mut ApaCache = core::ptr::null_mut();
    let mut previous = hdsk_get_partition_prev(device);
    let double_size = size.wrapping_mul(2);
    while start < previous {
        clink = apa_cache_get_header(device, previous, APA_IO_MODE_READ, &mut result);
        if clink.is_null() {
            break;
        }
        let (len, typ) = unsafe { ((*hdr(clink)).length, (*hdr(clink)).typ) };
        if len == size && typ != APA_TYPE_FREE {
            if mode != 0 {
                let partition = if unsafe { (*hdr(clink)).start } % double_size == 0 {
                    let next = unsafe { (*hdr(clink)).next };
                    if next == 0 {
                        break;
                    }
                    next
                } else {
                    unsafe { (*hdr(clink)).prev }
                };
                if hdsk_is_partition_of_size(device, partition, size) == 0 {
                    break;
                }
            } else {
                break;
            }
        }
        previous = unsafe { (*hdr(clink)).prev };
        apa_cache_free(clink);
        if get_stop() != 0 {
            break;
        }
        clink = core::ptr::null_mut();
    }
    if !clink.is_null() {
        unsafe {
            Kprintf(
                b"found last used partition at %08lx, size %08lx.\n\0".as_ptr(),
                (*hdr(clink)).start as i32,
                (*hdr(clink)).length as i32,
            )
        };
    }
    clink
}

/// `hdskFindPartitionOfSize`.
#[inline(never)]
fn hdsk_find_partition_of_size(
    device: i32,
    start: *mut ApaHeader,
    min_size: u32,
    mode: i32,
) -> i32 {
    let mut next = unsafe { (*start).next };
    let mut block_size = unsafe { (*start).length };
    let mut result: i32 = 0;
    while block_size < min_size && next != 0 {
        let clink = apa_cache_get_header(device, next, APA_IO_MODE_READ, &mut result);
        if clink.is_null() {
            break;
        }
        if unsafe { (*hdr(clink)).typ } == APA_TYPE_FREE {
            break;
        }
        next = unsafe { (*hdr(clink)).next };
        block_size = block_size.wrapping_add(unsafe { (*hdr(clink)).length });
        apa_cache_free(clink);
    }

    if block_size == min_size {
        if mode != 0 {
            if unsafe { (*start).start } % min_size.wrapping_mul(2) != 0 {
                return if hdsk_is_partition_of_size(device, unsafe { (*start).prev }, min_size) != 0 {
                    0
                } else {
                    1
                };
            } else if next != 0 {
                return if hdsk_is_partition_of_size(device, next, min_size) != 0 {
                    0
                } else {
                    1
                };
            }
        } else {
            return 1;
        }
    }
    0
}

/// `hdskFindLastUsedBlock`.
#[inline(never)]
fn hdsk_find_last_used_block(
    device: i32,
    min_size: u32,
    start: u32,
    mode: i32,
) -> *mut ApaCache {
    let mut result: i32 = 0;
    let mut last: *mut ApaCache = core::ptr::null_mut();
    let sector = start;
    let mut next_start = hdsk_get_partition_prev(device);
    if next_start != 0 {
        while sector < next_start {
            last = apa_cache_get_header(device, next_start, APA_IO_MODE_READ, &mut result);
            if last.is_null() {
                return last;
            }
            let (hstart, hlen, htyp) = unsafe {
                ((*hdr(last)).start, (*hdr(last)).length, (*hdr(last)).typ)
            };
            if hstart % min_size != 0 {
                if hlen < min_size && htyp != APA_TYPE_FREE {
                    if hdsk_find_partition_of_size(device, hdr(last), min_size, mode) != 0 {
                        break;
                    }
                }
            }
            next_start = unsafe { (*hdr(last)).prev };
            apa_cache_free(last);
            if get_stop() != 0 {
                break;
            }
            last = core::ptr::null_mut();
        }
    }
    if !last.is_null() {
        unsafe {
            Kprintf(
                b"found last used block of partitions at %08lx, size %08lx.\n\0".as_ptr(),
                (*hdr(last)).start as i32,
                (*hdr(last)).length as i32,
            )
        };
    }
    last
}

/// `CopyPartition` (skips the two-sector APA header on the
/// first chunk exactly like upstream).
#[inline(never)]
fn copy_partition(device: i32, dest: *mut ApaHeader, start: *mut ApaHeader) -> i32 {
    let blocks = unsafe { (*dest).length } / IOBUFFER_SECTORS;
    unsafe { Kprintf(b"copy start...\0".as_ptr()) };
    let buf = io_buffer();
    let mut result: i32 = if unsafe {
        sceAtaDmaTransfer(
            device,
            buf as *mut c_void,
            (*start).start.wrapping_add(2),
            IOBUFFER_SECTORS - 2,
            ATA_DIR_READ,
        )
    } == 0 {
        0
    } else {
        -EIO
    };

    if result == 0 {
        result = if unsafe {
            sceAtaDmaTransfer(
                device,
                buf as *mut c_void,
                (*dest).start.wrapping_add(2),
                IOBUFFER_SECTORS - 2,
                ATA_DIR_WRITE,
            )
        } == 0 {
            0
        } else {
            -EIO
        };

        if result == 0 {
            unsafe { (*st()).progress = (*st()).progress.wrapping_add(IOBUFFER_SECTORS) };
            let mut i: u32 = 1;
            while i < blocks {
                let off = i.wrapping_mul(IOBUFFER_SECTORS);
                result = if unsafe {
                    sceAtaDmaTransfer(
                        device,
                        buf as *mut c_void,
                        (*start).start.wrapping_add(off),
                        IOBUFFER_SECTORS,
                        ATA_DIR_READ,
                    )
                } == 0 {
                    0
                } else {
                    -EIO
                };
                if result == 0 {
                    result = if unsafe {
                        sceAtaDmaTransfer(
                            device,
                            buf as *mut c_void,
                            (*dest).start.wrapping_add(off),
                            IOBUFFER_SECTORS,
                            ATA_DIR_WRITE,
                        )
                    } == 0 {
                        0
                    } else {
                        -EIO
                    };
                    if result == 0 {
                        unsafe {
                            (*st()).progress = (*st()).progress.wrapping_add(IOBUFFER_SECTORS)
                        };
                        if get_stop() != 0 {
                            break;
                        }
                    } else {
                        unsafe {
                            Kprintf(
                                b"error: write failed at %08lx.\n\0".as_ptr(),
                                (*dest).start.wrapping_add(off) as i32,
                            )
                        };
                        break;
                    }
                } else {
                    unsafe {
                        Kprintf(
                            b"error: read failed at %08lx.\n\0".as_ptr(),
                            (*start).start.wrapping_add(off) as i32,
                        )
                    };
                    break;
                }
                i += 1;
            }
            unsafe { Kprintf(b"done\n\0".as_ptr()) };
        }
    }
    result
}

/// `hdlUpdateGameSliceInfo` (hdl.c, HDSK_SUPPORT_HDLFS=1):
/// fix the HDLoader game slice table after a partition move.
#[repr(C)]
struct HdlPartSpec {
    part_offset: u32,
    data_start: u32,
    part_size: u32,
}

#[repr(C)]
struct HdlGameInfo {
    magic: u32,
    reserved: u16,
    version: u16,
    gamename: [u8; 160],
    hdl_compat_flags: u8,
    ops2l_compat_flags: u8,
    dma_type: u8,
    dma_mode: u8,
    startup: [u8; 60],
    layer1_start: u32,
    disc_type: u32,
    num_partitions: i32,
    part_specs: [HdlPartSpec; 65],
}

const _: () = assert!(core::mem::size_of::<HdlGameInfo>() == 1024);

#[inline(never)]
fn hdl_update_game_slice_info(
    device: i32,
    main: u32,
    part: i32,
    old_start: u32,
    new_start: u32,
) -> i32 {
    let info_lba = main.wrapping_add((0x10_0000u32 + 4096) / 512);
    let buf = io_buffer();
    let mut result = unsafe {
        sceAtaDmaTransfer(device, buf as *mut c_void, info_lba, 2, ATA_DIR_READ)
    };
    if result == 0 {
        let info = buf as *mut HdlGameInfo;
        if unsafe { (*info).magic } == 0xDEAD_FEED {
            let spec = unsafe { (*info).part_specs.as_mut_ptr().add(part as usize) };
            let data_offset = unsafe { (*spec).data_start }.wrapping_sub(old_start);
            unsafe { (*spec).data_start = new_start.wrapping_add(data_offset) };
            result = unsafe {
                sceAtaDmaTransfer(device, buf as *mut c_void, info_lba, 2, ATA_DIR_WRITE)
            };
        } else {
            result = -1;
        }
    }
    result
}

/// `SwapPartition`: dest receives start's header (with dest's
/// chain position kept), start becomes the `_tmp` stub.
#[inline(never)]
fn swap_partition(device: i32, dest: *mut ApaCache, start: *mut ApaCache) -> i32 {
    let mut result: i32 = 0;
    let mut clink: [*mut ApaCache; 64] = [core::ptr::null_mut(); 64];
    let (mut start_sector, mut next, mut prev) = unsafe {
        (
            (*hdr(dest)).start,
            (*hdr(dest)).next,
            (*hdr(dest)).prev,
        )
    };

    let sub_word = if unsafe { (*hdr(start)).flags } & APA_FLAG_SUB != 0 {
        b"sub\0".as_ptr()
    } else {
        b"main\0".as_ptr()
    };
    unsafe {
        Kprintf(
            b"swap %s partition start...\0".as_ptr(),
            sub_word,
        )
    };

    unsafe {
        core::ptr::copy_nonoverlapping(
            (*start).header as *const u8,
            (*dest).header as *mut u8,
            1024,
        );
        (*hdr(dest)).start = start_sector;
        (*hdr(dest)).next = next;
        (*hdr(dest)).prev = prev;
        start_sector = (*hdr(start)).start;
        next = (*hdr(start)).next;
        prev = (*hdr(start)).prev;
        core::ptr::write_bytes((*start).header as *mut u8, 0, 1024);
        (*hdr(start)).magic = APA_MAGIC;
        (*hdr(start)).start = start_sector;
        (*hdr(start)).next = next;
        (*hdr(start)).prev = prev;
        (*hdr(start)).length = (*hdr(dest)).length;
        (*hdr(start)).modver = APA_MODVER;
        (*hdr(start)).typ = (*hdr(dest)).typ;
        (*hdr(start)).id[0] = b'_';
        (*hdr(start)).id[1] = b't';
        (*hdr(start)).id[2] = b'm';
        (*hdr(start)).id[3] = b'p';
    }

    if unsafe { (*hdr(dest)).flags } & APA_FLAG_SUB != 0 {
        let main_clink = apa_cache_get_header(
            device,
            unsafe { (*hdr(dest)).main },
            APA_IO_MODE_READ,
            &mut result,
        );
        if main_clink.is_null() {
            return result;
        }
        clink[0] = main_clink;
        let nsub = unsafe { (*hdr(main_clink)).nsub };
        let mut i: u32 = 0;
        let mut found = false;
        while i < nsub {
            let sub_start = unsafe {
                (*(*hdr(main_clink)).subs.as_ptr().add(i as usize)).start
            };
            if unsafe { (*hdr(start)).start } == sub_start {
                unsafe {
                    (*(*hdr(main_clink)).subs.as_mut_ptr().add(i as usize)).start =
                        (*hdr(dest)).start;
                    (*main_clink).flags |= APA_CACHE_FLAG_DIRTY;
                    if (*hdr(dest)).typ == APA_TYPE_HDLFS {
                        let main_lba = (*hdr(dest)).main;
                        let old = (*hdr(start)).start;
                        let new = (*hdr(dest)).start;
                        hdl_update_game_slice_info(device, main_lba, i as i32, old, new);
                    }
                }
                found = true;
                break;
            }
            i += 1;
        }
        if !found {
            apa_cache_free(main_clink);
            return -1;
        }
    } else {
        let nsub = unsafe { (*hdr(dest)).nsub };
        let mut i: u32 = 0;
        while i < nsub {
            let sub_start = unsafe {
                (*(*hdr(dest)).subs.as_ptr().add(i as usize)).start
            };
            clink[i as usize] =
                apa_cache_get_header(device, sub_start, APA_IO_MODE_READ, &mut result);
            if clink[i as usize].is_null() {
                let mut j = i as i32 - 1;
                while j >= 0 {
                    apa_cache_free(clink[j as usize]);
                    j -= 1;
                }
                return result;
            }
            i += 1;
        }
        let mut i: u32 = 0;
        while i < nsub {
            unsafe {
                (*hdr(clink[i as usize])).main = (*hdr(dest)).start;
                (*clink[i as usize]).flags |= APA_CACHE_FLAG_DIRTY;
            }
            i += 1;
        }
        if unsafe { (*hdr(dest)).typ } == APA_TYPE_HDLFS {
            let dl = unsafe { (*hdr(dest)).start };
            let os = unsafe { (*hdr(start)).start };
            hdl_update_game_slice_info(device, dl, 0, os, dl);
        }
    }

    unsafe {
        (*dest).flags |= APA_CACHE_FLAG_DIRTY;
        (*start).flags |= APA_CACHE_FLAG_DIRTY;
    }
    apa_cache_flush_all_dirty(device);
    let mut i = 0;
    while i < 64 {
        if !clink[i].is_null() {
            apa_cache_free(clink[i]);
        }
        i += 1;
    }
    unsafe { Kprintf(b"done\n\0".as_ptr()) };
    result
}

/// `MovePartition`.
#[inline(never)]
fn move_partition(device: i32, dest: *mut ApaCache, start: *mut ApaCache) -> i32 {
    unsafe {
        Kprintf(
            b"MovePartition: %08lx to %08lx. sector count = %08lx.\n\0".as_ptr(),
            (*hdr(start)).start as i32,
            (*hdr(dest)).start as i32,
            (*hdr(start)).length as i32,
        )
    };
    if unsafe { (*hdr(dest)).typ } != APA_TYPE_FREE {
        unsafe { Kprintf(b"error: destination is not empty.\n\0".as_ptr()) };
        return -1;
    }
    if unsafe { (*hdr(dest)).length } != unsafe { (*hdr(start)).length } {
        unsafe { Kprintf(b"error: source and destination size are not same.\n\0".as_ptr()) };
        return -1;
    }
    let mut result = hdsk_remove_tmp(device);
    if result == 0 {
        result = copy_partition(device, hdr(dest), hdr(start));
        if result == 0 && get_stop() == 0 {
            let _ = swap_partition(device, dest, start);
        }
    }
    unsafe { Kprintf(b"MovePartition: done\n\0".as_ptr()) };
    result
}

/// `SplitEmptyPartition` (the upstream infinite loop when the
/// following header cannot be read is preserved).
#[inline(never)]
fn split_empty_partition(device: i32, partition: *mut ApaCache, length: u32) -> i32 {
    let mut result: i32 = 0;
    unsafe { Kprintf(b"split empty partition.\n\0".as_ptr()) };
    while unsafe { (*hdr(partition)).length } != length {
        let next_sector = unsafe { (*hdr(partition)).next };
        let empty = apa_cache_get_header(device, next_sector, APA_IO_MODE_READ, &mut result);
        if !empty.is_null() {
            unsafe { (*hdr(partition)).length /= 2 };
            let half_start = unsafe {
                (*hdr(partition)).start.wrapping_add((*hdr(partition)).length)
            };
            let (p_next, p_start, p_len) = unsafe {
                (
                    (*hdr(partition)).next,
                    (*hdr(partition)).start,
                    (*hdr(partition)).length,
                )
            };
            let clink = apa_remove_partition(device, half_start, p_next, p_start, p_len);
            if clink.is_null() {
                break;
            }
            unsafe {
                (*hdr(partition)).next = (*hdr(clink)).start;
                (*partition).flags |= APA_CACHE_FLAG_DIRTY;
                (*hdr(empty)).prev = (*hdr(clink)).start;
                (*empty).flags |= APA_CACHE_FLAG_DIRTY;
            }
            apa_cache_flush_all_dirty(device);
            apa_cache_free(clink);
            apa_cache_free(empty);
        }
    }
    result
}

/// `MovePartitionsBlock`.
#[inline(never)]
fn move_partitions_block(device: i32, dest_in: *mut ApaCache, start_in: *mut ApaCache) -> i32 {
    let mut dest = dest_in;
    let mut start = start_in;
    let mut remaining = unsafe { (*hdr(dest)).length };
    let mut result: i32;
    let mut stat: i32 = 0;
    unsafe {
        Kprintf(
            b"MovePartitionsBlock: %08lx to %08lx. sector count = %08lx.\n\0".as_ptr(),
            (*hdr(start)).start as i32,
            (*hdr(dest)).start as i32,
            (*hdr(dest)).length as i32,
        )
    };
    loop {
        result = split_empty_partition(device, dest, unsafe { (*hdr(start)).length });
        if result != 0 {
            break;
        }
        result = move_partition(device, dest, start);
        if result != 0 {
            break;
        }
        remaining = remaining.wrapping_sub(unsafe { (*hdr(dest)).length });
        if get_stop() != 0 || remaining == 0 {
            break;
        }
        dest = apa_get_next_header(dest, &mut stat);
        if dest.is_null() {
            break;
        }
        start = apa_get_next_header(start, &mut stat);
        if start.is_null() {
            break;
        }
    }
    apa_cache_free(dest);
    apa_cache_free(start);
    unsafe { Kprintf(b"MovePartitionsBlock: done\n\0".as_ptr()) };
    result
}

/// `HdskThread` (defrag worker; upstream goto flow flattened
/// with an explicit end flag, operation order preserved).
#[inline(never)]
fn hdsk_thread(arg: *mut c_void) {
    let device = arg as usize as i32;
    unsafe {
        (*st()).progress = 0;
        (*st()).status = 0;
        (*st()).stop_flag = 0;
    }
    let mut end_thread = false;
    unsafe { (*st()).status = hdsk_remove_tmp(device) };
    if unsafe { (*st()).status } >= 0 {
        let partition_max = unsafe { (*hdd_info().add(device as usize)).partition_max_size };
        let mut part_size = HDSK_MIN_PART_SIZE;
        while part_size < partition_max && !end_thread {
            loop {
                unsafe { (*st()).status = hdsk_remove_tmp(device) };
                if unsafe { (*st()).status } < 0 {
                    break;
                }
                let clink = hdsk_find_empty_partition(device, part_size);
                if clink.is_null() {
                    break;
                }
                let clink_start = unsafe { (*hdr(clink)).start };
                let mut clink2 = hdsk_find_last_used_partition(device, part_size, clink_start, 1);
                // action: 0 = walk fallback chain, 1 = move one, 2 = move block
                let mut action: i32 = 0;
                if clink2.is_null() {
                    if HDSK_MIN_PART_SIZE < part_size {
                        clink2 =
                            hdsk_find_last_used_block(device, part_size, clink_start, 1);
                        if !clink2.is_null() {
                            action = 2;
                        }
                    }
                    if action == 0 {
                        clink2 = hdsk_find_last_used_partition(device, part_size, clink_start, 0);
                        if clink2.is_null() {
                            if HDSK_MIN_PART_SIZE < part_size {
                                clink2 =
                                    hdsk_find_last_used_block(device, part_size, clink_start, 0);
                                if !clink2.is_null() {
                                    action = 2;
                                }
                            }
                            if action == 0 {
                                unsafe {
                                    Kprintf(
                                        b"there is no copyable partition/partitions block.\n\0"
                                            .as_ptr(),
                                    )
                                };
                                apa_cache_free(clink);
                                break;
                            }
                        } else {
                            action = 1;
                        }
                    }
                } else {
                    action = 1;
                }

                if action == 2 {
                    unsafe { (*st()).status = move_partitions_block(device, clink, clink2) };
                    if unsafe { (*st()).status } != 0 {
                        end_thread = true;
                    } else {
                        // Upstream falls through to the shared
                        // apaCacheFree(clink) here even though
                        // MovePartitionsBlock already freed it
                        // (the BUGBUG noted in the source).
                        apa_cache_free(clink);
                    }
                } else {
                    unsafe { (*st()).status = move_partition(device, clink, clink2) };
                    apa_cache_free(clink2);
                    if unsafe { (*st()).status } != 0 {
                        apa_cache_free(clink);
                        end_thread = true;
                    } else {
                        apa_cache_free(clink);
                    }
                }
                if end_thread {
                    break;
                }
            }
            if unsafe { (*st()).status } != 0 || get_stop() != 0 {
                break;
            }
            part_size = part_size.wrapping_mul(2);
        }
    }

    let _ = hdsk_remove_tmp(device);
    unsafe {
        prussia_iop_kernel::imports::SetEventFlag((*st()).ef_id, 1);
    }
}

extern "C" fn hdsk_thread_entry(arg: *mut c_void) {
    hdsk_thread(arg);
}

// ---- sim.c: bitmap-mirror defrag estimation ----

#[inline(never)]
fn sim_clear_header(header: *mut HdskBitmap) {
    unsafe { core::ptr::write_bytes(header, 0, 1) };
}

#[inline(never)]
fn sim_unlink(part: *mut HdskBitmap) -> *mut HdskBitmap {
    apa_cache_unlink(part as *mut ApaCache) as *mut HdskBitmap
}

#[inline(never)]
fn hdsk_sim_get_free_sectors(device: i32, stat: *mut HdskStat, deviceinfo: *const ApaDeviceInfo) {
    let base = bitmap();
    let mut sectors: u32 = 0;
    unsafe { (*stat).free_sectors = 0 };
    let maxsize: u32 = 0x1F_FFFF;
    let minsize: u32 = 0x3_FFFF;
    let mut i: usize = 0;
    while unsafe { (*base.add(i)).next } != base {
        let (typ, len) = unsafe {
            ((*base.add(i)).typ, (*base.add(i)).length)
        };
        if typ == 0 {
            let free = unsafe { (*stat).free_sectors };
            if maxsize < len || (free & len) == 0 {
                unsafe { (*stat).free_sectors = free.wrapping_add(len) };
            }
            sectors = sectors.wrapping_add(len);
        }
        sectors = sectors.wrapping_add(len);
        i += 1;
    }

    let info = unsafe { &*deviceinfo.add(device as usize) };
    let mut part_max = info.partition_max_size;
    // Upstream loop structure, kept verbatim:
    //   for(partMax = max; minsize < partMax; partMax = max)
    //     for(; minsize < partMax; partMax /= 2)
    //       if (fits) { calc; sectors += partMax; break; }
    //     if minsize >= partMax break;
    while minsize < part_max {
        while minsize < part_max {
            if sectors.wrapping_rem(part_max) == 0
                && (sectors as u64).wrapping_add(part_max as u64) < info.total_lba as u64
            {
                let free = unsafe { (*stat).free_sectors };
                if maxsize < part_max || (free & part_max) == 0 {
                    unsafe { (*stat).free_sectors = free.wrapping_add(part_max) };
                }
                sectors = sectors.wrapping_add(part_max);
                break;
            }
            part_max /= 2;
        }
        if minsize >= part_max {
            break;
        }
        part_max = info.partition_max_size;
    }
    unsafe {
        Kprintf(
            b"hdsk: total = %08lx sectors, installable = %08lx sectors.\n\0".as_ptr(),
            sectors as i32,
            (*stat).free_sectors as i32,
        )
    };
}

#[inline(never)]
fn hdsk_sim_delete_fix_prev(mut part: *mut HdskBitmap) -> *mut HdskBitmap {
    let base = bitmap();
    while bmp_next(base) != part {
        let prev = bmp_prev(part);
        if unsafe { (*prev).typ } != 0 {
            break;
        }
        let length = unsafe { (*prev).length }.wrapping_add(unsafe { (*part).length });
        if length == 0 || unsafe { (*prev).start } % length != 0 {
            break;
        }
        if length & length.wrapping_sub(1) == 0 {
            unsafe { (*prev).length = length };
            sim_clear_header(sim_unlink(part));
        } else {
            break;
        }
        part = prev;
    }
    part
}

#[inline(never)]
fn hdsk_sim_delete_fix_next(part_in: *mut HdskBitmap) -> *mut HdskBitmap {
    let base = bitmap();
    let part = part_in;
    while bmp_prev(base) != part {
        let next = bmp_next(part);
        if next.is_null() || unsafe { (*next).typ } != 0 {
            break;
        }
        let length = unsafe { (*next).length }.wrapping_add(unsafe { (*part).length });
        if length == 0 || unsafe { (*part).start } % length != 0 {
            break;
        }
        if length & length.wrapping_sub(1) == 0 {
            unsafe {
                (*part).length = length;
                (*part).typ = 0;
            };
            sim_clear_header(sim_unlink(part));
            // Upstream loops on the just-cleared node (its
            // `next` is now null); stop coalescing here.
            break;
        } else {
            break;
        }
    }
    part
}

#[inline(never)]
fn hdsk_sim_swap_partition(mut start: *mut HdskBitmap) {
    let base = bitmap();
    let mut part = bmp_prev(base);
    if start == part {
        loop {
            sim_clear_header(sim_unlink(part));
            part = bmp_prev(base);
            if part.is_null() {
                break;
            }
            if unsafe { (*part).typ } == 0 {
                break;
            }
        }
    } else {
        let orig_start = unsafe { (*start).start };
        let orig_len = unsafe { (*start).length };
        let mut n = 0;
        while n < 2 {
            start = hdsk_sim_delete_fix_next(hdsk_sim_delete_fix_prev(start));
            n += 1;
        }
        if unsafe { (*start).start } == orig_start && unsafe { (*start).length } == orig_len {
            unsafe { (*start).typ = 0 };
        }
    }
}

#[inline(never)]
fn hdsk_sim_move_partition(dest: *mut HdskBitmap, start: *mut HdskBitmap) {
    unsafe {
        Kprintf(
            b"MovePartition: %08lx to %08lx. sector count = %08lx.\n\0".as_ptr(),
            (*start).start as i32,
            (*dest).start as i32,
            (*start).length as i32,
        );
        (*st()).total_copied = (*st()).total_copied.wrapping_add((*start).length);
        Kprintf(b"swap partition start...\0".as_ptr());
        (*dest).typ = (*start).typ;
    }
    hdsk_sim_swap_partition(start);
    unsafe {
        Kprintf(b"done\n\0".as_ptr());
        Kprintf(b"MovePartition: done\n\0".as_ptr());
    }
}

#[inline(never)]
fn hdsk_sim_find_empty_partition(size: u32) -> *mut HdskBitmap {
    let base = bitmap();
    let mut part = base;
    while bmp_next(part) != base {
        if unsafe { (*part).length } == size && unsafe { (*part).typ } == 0 {
            unsafe {
                Kprintf(
                    b"sim: found empty partition at %08lx, size %08lx.\n\0".as_ptr(),
                    (*part).start as i32,
                    (*part).length as i32,
                )
            };
            return part;
        }
        part = bmp_next(part);
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn hdsk_check_prev_empty(part: *mut HdskBitmap, size: u32) -> i32 {
    let prev = bmp_prev(part);
    if unsafe { (*prev).length } == size && unsafe { (*prev).typ } == 0 {
        1
    } else {
        0
    }
}

#[inline(never)]
fn hdsk_check_next_empty(part: *mut HdskBitmap, size: u32) -> i32 {
    let next = bmp_next(part);
    if unsafe { (*next).length } == size && unsafe { (*next).typ } == 0 {
        1
    } else {
        0
    }
}

#[inline(never)]
fn hdsk_sim_find_last_used_partition(
    size: u32,
    start_sector: u32,
    mode: i32,
) -> *mut HdskBitmap {
    let base = bitmap();
    let slice = size.wrapping_mul(2);
    let mut part = bmp_prev(base);
    while start_sector < unsafe { (*part).start } && part != base {
        if unsafe { (*part).length } == size && unsafe { (*part).typ } != 0 {
            if mode != 0 {
                if unsafe { (*part).start } % slice != 0 {
                    if hdsk_check_prev_empty(part, size) != 0 {
                        return part;
                    }
                } else if part == bmp_prev(base) || hdsk_check_next_empty(part, size) != 0 {
                    return part;
                }
            } else {
                return part;
            }
        }
        part = bmp_prev(part);
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn hdsk_check_is_last_part(part: *mut HdskBitmap, size: u32, mode: i32) -> i32 {
    let base = bitmap();
    let mut curr = part;
    let mut part_size = unsafe { (*part).length };
    while part_size < size && curr != base {
        curr = bmp_next(curr);
        if unsafe { (*curr).typ } == 0 {
            break;
        }
        part_size = part_size.wrapping_add(unsafe { (*curr).length });
    }
    if part_size == size {
        if mode != 0 {
            if unsafe { (*part).start } % size.wrapping_mul(2) != 0 {
                return if hdsk_check_prev_empty(part, size) == 0 {
                    0
                } else {
                    1
                };
            } else {
                return if curr != bmp_prev(base) {
                    if hdsk_check_next_empty(curr, size) != 0 {
                        1
                    } else {
                        0
                    }
                } else {
                    1
                };
            }
        } else {
            return 1;
        }
    }
    0
}

#[inline(never)]
fn hdsk_sim_find_last_used_block(
    size: u32,
    start_sector: u32,
    mode: i32,
) -> *mut HdskBitmap {
    let base = bitmap();
    let mut part = bmp_prev(base);
    while start_sector < unsafe { (*part).start } && part != base {
        if unsafe { (*part).start } % size == 0
            && unsafe { (*part).length } < size
            && unsafe { (*part).typ } != 0
        {
            if hdsk_check_is_last_part(part, size, mode) != 0 {
                return part;
            }
        }
        part = bmp_prev(part);
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn hdsk_bitmap_alloc() -> *mut HdskBitmap {
    let base = bitmap();
    let mut i = 1usize;
    while i < BITMAP_SIZE {
        let part = unsafe { base.add(i) };
        if unsafe { (*part).length } == 0 {
            return part;
        }
        i += 1;
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn hdsk_sim_split_empty_partition(part: *mut HdskBitmap, length: u32) {
    unsafe { Kprintf(b"split empty partition.\n\0".as_ptr()) };
    while unsafe { (*part).length } != length {
        let end = hdsk_bitmap_alloc();
        if end.is_null() {
            break;
        }
        unsafe {
            (*part).length /= 2;
            (*end).start = (*part).start.wrapping_add((*part).length);
            (*end).typ = 0;
            (*end).length = (*part).length;
        }
        apa_cache_link(part as *mut ApaCache, end as *mut ApaCache);
    }
}

#[inline(never)]
fn hdsk_sim_move_partitions_block(mut dest: *mut HdskBitmap, mut src: *mut HdskBitmap) {
    let base = bitmap();
    let mut size = unsafe { (*dest).length };
    unsafe {
        Kprintf(
            b"MovePartitionsBlock: %08lx to %08lx. sector count = %08lx.\n\0".as_ptr(),
            (*src).start as i32,
            (*dest).start as i32,
            (*dest).length as i32,
        )
    };
    loop {
        hdsk_sim_split_empty_partition(dest, unsafe { (*src).length });
        if bmp_next(src) == base {
            break;
        }
        hdsk_sim_move_partition(dest, src);
        dest = bmp_next(dest);
        size = size.wrapping_sub(unsafe { (*dest).length });
        if size == 0 {
            break;
        }
        src = bmp_next(src);
        if dest == base {
            break;
        }
    }
    unsafe { Kprintf(b"MovePartitionsBlock: done\n\0".as_ptr()) };
}

#[inline(never)]
fn hdsk_bitmap_init(device: i32) -> i32 {
    let mut result: i32 = 0;
    let base = bitmap();
    let mut clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut result);
    unsafe {
        core::ptr::write_bytes(base, 0, BITMAP_SIZE);
        (*base).next = base;
        (*base).prev = base;
    }
    let mut used: i32 = 0;
    while !clink.is_null() {
        // Upstream writes past the table if the chain is longer
        // than BITMAP_SIZE entries; stop there instead.
        if (used as usize) + 1 >= BITMAP_SIZE {
            break;
        }
        let p = unsafe { base.add((used + 1) as usize) };
        unsafe {
            (*p).start = (*hdr(clink)).start;
            (*p).length = (*hdr(clink)).length;
            (*p).typ = (*hdr(clink)).typ as u32;
        }
        apa_cache_link(bmp_prev(base) as *mut ApaCache, p as *mut ApaCache);
        used += 1;
        clink = apa_get_next_header(clink, &mut result);
    }
    unsafe { (*st()).bitmap_used = used };
    result
}

#[inline(never)]
fn hdsk_get_stat(device: i32, buf: *mut HdskStat, deviceinfo: *const ApaDeviceInfo) -> i32 {
    unsafe { (*st()).total_copied = 0 };
    let result = hdsk_bitmap_init(device);
    if result == 0 {
        hdsk_sim_get_free_sectors(device, buf, deviceinfo);
        let device_max = unsafe { (*deviceinfo.add(device as usize)).partition_max_size };
        let mut part_size = HDSK_MIN_PART_SIZE;
        while part_size < device_max {
            let is_valid = HDSK_MIN_PART_SIZE < part_size;
            loop {
                let p_part = hdsk_sim_find_empty_partition(part_size);
                if p_part.is_null() {
                    break;
                }
                let p_start = unsafe { (*p_part).start };
                let mut sel = hdsk_sim_find_last_used_partition(part_size, p_start, 1);
                if sel.is_null() {
                    if is_valid {
                        sel = hdsk_sim_find_last_used_block(part_size, p_start, 1);
                    }
                    if sel.is_null() {
                        sel = hdsk_sim_find_last_used_partition(part_size, p_start, 0);
                    }
                }
                if sel.is_null() {
                    let mut blk: *mut HdskBitmap = core::ptr::null_mut();
                    if is_valid {
                        blk = hdsk_sim_find_last_used_block(part_size, p_start, 0);
                    }
                    if !blk.is_null() {
                        unsafe {
                            Kprintf(
                                b"found last used block of partitions at %08lx, size %08lx.\n\0"
                                    .as_ptr(),
                                (*blk).start as i32,
                                (*blk).length as i32,
                            )
                        };
                        hdsk_sim_move_partitions_block(p_part, blk);
                    } else {
                        unsafe {
                            Kprintf(
                                b"there is no copyable partition/partitions block.\n\0".as_ptr()
                            )
                        };
                        break;
                    }
                } else {
                    unsafe {
                        Kprintf(
                            b"found last used partition at %08lx, size %08lx.\n\0".as_ptr(),
                            (*sel).start as i32,
                            (*sel).length as i32,
                        )
                    };
                    hdsk_sim_move_partition(p_part, sel);
                }
            }
            part_size = part_size.wrapping_mul(2);
        }
        hdsk_sim_get_free_sectors(device, buf, deviceinfo);
        unsafe {
            Kprintf(b"copy total %08lx sectors\n\0".as_ptr(), (*st()).total_copied as i32);
            (*buf).total = (*st()).total_copied;
        }
    }
    result
}

/// `HdskDevctl`.
#[inline(never)]
fn hdsk_devctl_impl(fd: *mut IopFile, cmd: i32, buf: *mut c_void) -> i32 {
    let unit = unsafe { (*fd).unit };
    if unit < 0 || unit > 1 {
        return -ENXIO;
    }
    if unsafe { (*hdd_info().add(unit as usize)).status } != 0 {
        return -ENXIO;
    }
    const CMD_GET_FREE: i32 = 0;
    const CMD_GET_HDD_STAT: i32 = 1;
    const CMD_START: i32 = 2;
    const CMD_WAIT: i32 = 3;
    const CMD_POLL: i32 = 4;
    const CMD_GET_STATUS: i32 = 5;
    const CMD_STOP: i32 = 6;
    const CMD_GET_PROGRESS: i32 = 7;
    match cmd {
        CMD_GET_FREE => {
            if buf.is_null() {
                return -EINVAL;
            }
            apa_get_free_sectors(unit, unsafe { &mut *(buf as *mut u32) }, hdd_info())
        }
        CMD_GET_HDD_STAT => {
            if buf.is_null() {
                return -EINVAL;
            }
            let result = hdsk_remove_tmp(unit);
            if result == 0 {
                hdsk_get_stat(unit, buf as *mut HdskStat, hdd_info())
            } else {
                result
            }
        }
        CMD_START => unsafe {
            StartThread((*st()).thread_id, unit as usize as *mut c_void)
        },
        CMD_WAIT => {
            let mut bits: u32 = 0;
            unsafe {
                WaitEventFlag(
                    (*st()).ef_id,
                    1,
                    WEF_CLEAR | WEF_OR,
                    &mut bits as *mut u32,
                )
            }
        }
        CMD_POLL => {
            let mut bits: u32 = 0;
            let result = unsafe {
                PollEventFlag(
                    (*st()).ef_id,
                    1,
                    WEF_CLEAR | WEF_OR,
                    &mut bits as *mut u32,
                )
            };
            if result == KE_EVF_COND {
                1
            } else {
                result
            }
        }
        CMD_GET_STATUS => unsafe { (*st()).status },
        CMD_STOP => {
            unsafe { (*st()).stop_flag = 1 };
            -EINVAL
        }
        CMD_GET_PROGRESS => unsafe { (*st()).progress as i32 },
        _ => -EINVAL,
    }
}

extern "C" fn hdsk_devctl(
    file: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    hdsk_devctl_impl(file, cmd, buf)
}

static HDSK_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: hdsk_init,
    deinit: hdsk_ret0,
    format: hdsk_eperm_format,
    open: hdsk_eperm_open,
    close: hdsk_eperm_close,
    read: hdsk_eperm_read,
    write: hdsk_eperm_write,
    lseek: hdsk_eperm_lseek,
    ioctl: hdsk_eperm_ioctl,
    remove: hdsk_eperm_str,
    mkdir: hdsk_eperm_mkdir,
    rmdir: hdsk_eperm_str,
    dopen: hdsk_eperm_str,
    dclose: hdsk_eperm_close,
    dread: hdsk_eperm_dread,
    getstat: hdsk_eperm_getstat,
    chstat: hdsk_eperm_chstat,
    rename: hdsk_eperm_rename,
    chdir: hdsk_eperm_str,
    sync: hdsk_eperm_sync,
    mount: hdsk_eperm_mount,
    umount: hdsk_eperm_str,
    lseek64: hdsk_eperm_lseek64,
    devctl: hdsk_devctl,
    symlink: hdsk_eperm_rename,
    readlink: hdsk_eperm_readlink,
    ioctl2: hdsk_eperm_ioctl2,
};

static mut HDSK_DEVICE: IopDevice = IopDevice {
    name: b"hdsk\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"HDSK\0".as_ptr(),
    ops: core::ptr::addr_of!(HDSK_OPS) as *const IopDeviceOpsX as *const IopDeviceOps,
};

/// Single-site print helpers for the entry path (see hdck).
#[inline(never)]
fn print_ata_init_failed() {
    unsafe { Kprintf(b"error: ata initialization failed.\n\0".as_ptr()) };
}

#[inline(never)]
fn print_disk(i: i32, total_lba: u32, max_part_size: u32) {
    unsafe {
        Kprintf(
            b"disk%d: 0x%08lx sectors, max 0x%08lx\n\0".as_ptr(),
            i,
            total_lba as i32,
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
            let info = unsafe { &mut *hdd_info().add(i as usize) };
            info.status -= 1;
            info.total_lba = total;
            info.partition_max_size = apa_get_partition_max(total);
            if hdsk_unlock_hdd(i) == 0 {
                info.status -= 1;
            }
            print_disk(i, info.total_lba, info.partition_max_size);
        }
        i += 1;
    }

    apa_cache_init(128);
    let mut i: i32 = 0;
    while i < 2 {
        if unsafe { (*hdd_info().add(i as usize)).status } < 2 {
            if apa_journal_restore(i) != 0 {
                return MODULE_NO_RESIDENT_END;
            }
            if apa_get_format(i, &mut unsafe { (*hdd_info().add(i as usize)).format }) != 0 {
                unsafe { (*hdd_info().add(i as usize)).status -= 1 };
            }
        }
        i += 1;
    }

    match EventFlag::create(EventFlagConfig::multi()) {
        Ok(ef) => {
            unsafe { (*st()).ef_id = ef.id() };
            core::mem::forget(ef);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    match Thread::spawn_with_stack(hdsk_thread_entry, 0x7b, 0x2080) {
        Ok(th) => {
            unsafe { (*st()).thread_id = th.id() };
            core::mem::forget(th);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }

    let _ = unsafe { DelDrv(b"hdsk\0".as_ptr()) };
    if unsafe { AddDrv(core::ptr::addr_of!(HDSK_DEVICE) as *const c_void) } == 0 {
        unsafe { Kprintf(b"driver start.\n\0".as_ptr()) };
        return MODULE_RESIDENT_END;
    }
    MODULE_NO_RESIDENT_END
}
