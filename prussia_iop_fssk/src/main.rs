//! `fssk` IOP module (ps2sdk `iop/hdd/fssk` port, v1.4 with
//! `PFS_OSD_VER`): PFS space-reclaim (shrink) driver.
//!
//! Registers an iomanX filesystem device `fssk` (all ops
//! return-0 stubs except `open`/`close`/`ioctl2`). Opening
//! mounts the PFS superblock through libpfs; `ioctl2`
//! exposes `GET_ESTIMATE` (probe timing), `SIM` (sectors a
//! shrink would reclaim), `SET_MINFREE`, and `START`, which
//! runs the worker thread that copies every inode off the
//! trailing sub-partitions (`fsskMoveInode`), updates the
//! superblock sub count and deletes the emptied subs with
//! `HIOCDELSUB`. `WAIT`/`POLL` join through an eventflag,
//! `GET_STATUS`/`STOP` report/control.
//!
//! Transliterated from ps2sdk `fssk.c` + `misc_fssk.c`
//! (Academic Free License 2.0) over the shared
//! `prussia_iop_libpfs` rlib, including upstream quirks:
//! the swapped `(inode, sub)` arguments in the post-move
//! refetch in `fsskCheckFile`, the extra `block2.count--`
//! in the copy loop, the use of the start inode's
//! `number_data` for the new segment slot index, and the
//! stale result returned when mounting fails at open.
//! Safety deviations (documented): `fsskCalcLastSub`'s loop
//! condition never changes upstream (infinite walk off the
//! free-zone array); it is bounded by the apparent intent
//! (sub-partitions still kept after the shrink). Null
//! ioctl2 buffers and a null `privdata` yield `-EINVAL`
//! instead of dereferencing. `pfs` log lines use the shared
//! libpfs `pfs:` tag; fssk's own lines use stdio `printf`
//! like upstream's `PFS_PRINTF`.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o fssk.irx
//! target/iop/release/prussia_iop_fssk`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::eventflag::{EventFlag, EventFlagConfig, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{
    AddDrv, CheckThreadStack, DelDrv, GetSystemTime, PollEventFlag, SetEventFlag, StartThread,
    SysClock, SysClock2USec, WaitEventFlag,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_libpfs::bitmap::{
    pfs_bitmap_allocate_additional_zones, pfs_bitmap_alloc_zones, pfs_bitmap_free_block_segment,
    pfs_bitmap_free_inode_blocks, pfs_bitmap_search_free_zone,
};
use prussia_iop_libpfs::cache::{
    inode_of, pfs_cache_close, pfs_cache_free, pfs_cache_flush_all_dirty, pfs_cache_get_data,
    pfs_cache_init, pfs_cache_is_full, pfs_cache_used_add,
};
use prussia_iop_libpfs::inode::{pfs_get_dentries_chunk, pfs_inode_get_data, pfs_inode_sync};
use prussia_iop_libpfs::misc::pfs_get_block_device_table;
use prussia_iop_libpfs::super_block::pfs_get_bitmap_size_blocks;
use prussia_iop_libpfs::super_write::pfs_mount_super_block;
use prussia_iop_libpfs::{
    pfs_fix_index, PfsBlockInfo, PfsBlockPos, PfsCache, PfsDentry,
    PfsMount, PfsSuperBlock, CACHE_DIRTY, CACHE_NOLOAD, CACHE_SEGD, CACHE_SEGI, FIO_S_IFDIR,
    FIO_S_IFMT, IO_MODE_READ, IO_MODE_WRITE, PFS_SEGI_MAGIC, PFS_SUPER_BACKUP_SECTOR,
    PFS_SUPER_SECTOR,
};
use prussia_iop_rt::imports::{
    iomanX_close, iomanX_getstat, iomanX_ioctl2, iomanX_open, printf, putchar, IoxStat as RtIoxStat,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("fssk", 1, 4);

const EIO: i32 = 5;
const ENXIO: i32 = 6;
const ENOMEM: i32 = 12;
const EINVAL: i32 = 22;
const EBUSY: i32 = 16;
const ENOSPC: i32 = 28;
const KE_EVF_COND: i32 = -421;
const APA_TYPE_PFS: u16 = 0x0100;
const HIOCDELSUB: i32 = 0x6802;
const MAX_PATH_LEVELS: usize = 64;
const MAX_PATH_SEG: usize = 256;
const IO_BUFFER_BYTES: usize = 256 * 512;

/// `struct fsskStatus` (fssk-ioctl.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct FsskStatus {
    /// Zones in use.
    pub zone_used: u32,
    /// Inode block count.
    pub inode_block_count: u32,
    /// File count.
    pub files: u32,
    /// Directory count.
    pub directories: u32,
    /// Path depth.
    pub pwd_level: u32,
    /// Has error.
    pub has_error: u32,
    /// Partitions deleted (planned/done).
    pub parts_deleted: u32,
}

/// `struct fsskRuntimeData`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FsskRuntime {
    status: FsskStatus,
    min_free: i32,
    stop_flag: i32,
}

struct FsskState {
    ef_id: i32,
    thread_id: i32,
    verbosity: i32,
}

static mut RUNTIME: FsskRuntime = FsskRuntime {
    status: FsskStatus {
        zone_used: 0,
        inode_block_count: 0,
        files: 0,
        directories: 0,
        pwd_level: 0,
        has_error: 0,
        parts_deleted: 0,
    },
    min_free: 0,
    stop_flag: 0,
};

static mut STATE: FsskState = FsskState {
    ef_id: 0,
    thread_id: 0,
    verbosity: 2,
};

static mut MAIN_MOUNT: PfsMount = PfsMount {
    block_dev: core::ptr::null(),
    fd: 0,
    flags: 0,
    total_zones: 0,
    zfree: 0,
    sector_scale: 0,
    inode_scale: 0,
    zsize: 0,
    num_subs: 0,
    root_dir: PfsBlockInfo {
        number: 0,
        subpart: 0,
        count: 0,
    },
    log: PfsBlockInfo {
        number: 0,
        subpart: 0,
        count: 0,
    },
    current_dir: PfsBlockInfo {
        number: 0,
        subpart: 0,
        count: 0,
    },
    last_error: 0,
    free_zone: [0; 65],
};

#[repr(align(16))]
struct IoBuf([u8; IO_BUFFER_BYTES]);
static mut IO_BUFFER: IoBuf = IoBuf([0; IO_BUFFER_BYTES]);

#[repr(C, align(16))]
struct PathBuf([[u8; MAX_PATH_SEG]; MAX_PATH_LEVELS]);
static mut PATH_BUFFER: PathBuf = PathBuf([[0; MAX_PATH_SEG]; MAX_PATH_LEVELS]);

#[inline(never)]
fn rt() -> *mut FsskRuntime {
    core::hint::black_box(core::ptr::addr_of_mut!(RUNTIME))
}

#[inline(never)]
fn st() -> *mut FsskState {
    core::hint::black_box(core::ptr::addr_of_mut!(STATE))
}

#[inline(never)]
fn main_mount() -> *mut PfsMount {
    core::hint::black_box(core::ptr::addr_of_mut!(MAIN_MOUNT))
}

#[inline(never)]
fn io_buffer() -> *mut u8 {
    core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(IO_BUFFER)).0.as_mut_ptr() })
}

#[inline(never)]
fn path_buffer() -> *mut [[u8; MAX_PATH_SEG]; MAX_PATH_LEVELS] {
    core::hint::black_box(
        core::ptr::addr_of_mut!(PATH_BUFFER) as *mut [[u8; MAX_PATH_SEG]; MAX_PATH_LEVELS],
    )
}

#[inline(never)]
fn status_ptr() -> *mut FsskStatus {
    unsafe { core::ptr::addr_of_mut!((*rt()).status) }
}

#[inline(never)]
fn is_dir_mode(mode: u16) -> bool {
    mode & FIO_S_IFMT == FIO_S_IFDIR
}

/// `fsskPrintPWD`.
#[inline(never)]
fn fssk_print_pwd() {
    let level = unsafe { (*status_ptr()).pwd_level };
    let paths = path_buffer();
    let mut i = 0u32;
    while i < level {
        let name = unsafe { (*paths)[i as usize].as_ptr() };
        unsafe { printf(b"/%s\0".as_ptr(), name) };
        i += 1;
    }
    if i == 0 {
        unsafe { printf(b"/\0".as_ptr()) };
    }
}

/// `fsskHasSpaceToFree`: 1 when any segment lives on a
/// sub-partition scheduled for deletion.
#[inline(never)]
fn fssk_has_space_to_free(clink: *mut PfsCache) -> i32 {
    let mut result: i32 = 0;
    let mount = unsafe { (*clink).mount };
    let num_subs = unsafe { (*mount).num_subs };
    let parts_deleted = unsafe { (*status_ptr()).parts_deleted };
    let mut cinode = pfs_cache_used_add(clink);
    let inode = inode_of(clink);
    let number_data = unsafe { (*inode).number_data };
    let mut i = 0u32;
    while i < number_data {
        if i != 0 && pfs_fix_index(i) == 0 {
            let next = prussia_iop_libpfs::block::pfs_block_get_next_segment(cinode, &mut result);
            if next.is_null() {
                break;
            }
            cinode = next;
        }
        let seg_sub = unsafe { (*inode_of(cinode)).data[pfs_fix_index(i) as usize].subpart } as u32;
        if num_subs.wrapping_sub(parts_deleted) < seg_sub {
            result = 1;
            break;
        }
        i += 1;
    }
    unsafe { (*status_ptr()).inode_block_count += (*inode).number_blocks };
    pfs_cache_free(cinode);
    result
}

/// `fsskCalculateSpaceToRemove`.
#[inline(never)]
fn fssk_calculate_space_to_remove(mount: *mut PfsMount) -> i32 {
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let sector_scale = unsafe { (*mount).sector_scale };
    let mut parts_to_remove: u32 = 0;
    let mut zfree = unsafe { (*mount).zfree };
    let mut total_zones = unsafe { (*mount).total_zones };
    let num_subs = unsafe { (*mount).num_subs };
    let mut i = num_subs;
    while i != 0 {
        let size_of_sub = unsafe { ((*dev).get_size)(fd, i) };
        let size_sub_zones = size_of_sub >> sector_scale;
        total_zones = total_zones.wrapping_sub(size_sub_zones);
        let free = size_sub_zones
            .wrapping_sub(unsafe { (*mount).free_zone[i as usize] })
            .wrapping_sub(pfs_get_bitmap_size_blocks(sector_scale, size_of_sub))
            .wrapping_sub(1);
        let free_i = unsafe { (*mount).free_zone[i as usize] };
        if zfree >= free_i {
            zfree -= free_i;
            if zfree >= free {
                zfree -= free;
                let ratio = if total_zones == 0 {
                    0
                } else {
                    ((zfree as u64 * 100) / total_zones as u64) as u32
                };
                unsafe {
                    printf(
                        b"free ratio=%ld, freezone=%ld.\n\0".as_ptr(),
                        ratio as i32,
                        zfree as i32,
                    )
                };
                if ratio < unsafe { (*rt()).min_free } as u32 {
                    break;
                }
            } else {
                break;
            }
        } else {
            break;
        }
        i -= 1;
        parts_to_remove += 1;
    }
    unsafe { printf(b"%ld partitions will be removed.\n\0".as_ptr(), parts_to_remove as i32) };
    parts_to_remove as i32
}

/// `fsskCalcLastSub` (bounded by the kept sub count; see docs).
#[inline(never)]
fn fssk_calc_last_sub(mount: *mut PfsMount) -> u16 {
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let sector_scale = unsafe { (*mount).sector_scale };
    let num_subs = unsafe { (*mount).num_subs };
    let parts_deleted = unsafe { (*status_ptr()).parts_deleted };
    let kept = num_subs.wrapping_sub(parts_deleted.wrapping_sub(1));
    let mut result: u16 = 0;
    let mut max_ratio: u32 = 0;
    let mut sub = 0u32;
    while sub != kept {
        let size = unsafe { ((*dev).get_size)(fd, sub) } >> sector_scale;
        let ratio = if size == 0 {
            0
        } else {
            ((unsafe { (*mount).free_zone[sub as usize] } as u64 * 100) / size as u64) as u32
        };
        if max_ratio < ratio {
            max_ratio = ratio;
            result = sub as u16;
        }
        sub += 1;
    }
    result
}

/// `fsskCopyBlock` (dest blockinfo first, source second).
#[inline(never)]
fn fssk_copy_block(
    mount: *mut PfsMount,
    block1: *const PfsBlockInfo,
    block2: *const PfsBlockInfo,
    length: u32,
) -> i32 {
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let sector_scale = unsafe { (*mount).sector_scale };
    let mut i = 0u32;
    while i < length {
        let mut result = unsafe {
            ((*dev).transfer)(
                fd,
                io_buffer() as *mut c_void,
                (*block2).subpart as u32,
                ((*block2).number.wrapping_add(i)) << sector_scale,
                1 << sector_scale,
                IO_MODE_READ,
            )
        };
        if result >= 0 {
            result = unsafe {
                ((*dev).transfer)(
                    fd,
                    io_buffer() as *mut c_void,
                    (*block1).subpart as u32,
                    ((*block1).number.wrapping_add(i)) << sector_scale,
                    1 << sector_scale,
                    IO_MODE_WRITE,
                )
            };
        }
        if result < 0 {
            return result;
        }
        i += 1;
    }
    0
}

/// `fsskCreateIndirectSeg`.
#[inline(never)]
fn fssk_create_indirect_seg(
    clink: *mut PfsCache,
    clink2: *mut PfsCache,
    data: *const PfsBlockInfo,
    result: &mut i32,
) -> *mut PfsCache {
    *result = 0;
    if pfs_cache_is_full() == 0 {
        let mount = unsafe { (*clink).mount };
        let mut block = PfsBlockInfo {
            number: unsafe { (*data).number.wrapping_add((*data).count as u32) },
            subpart: unsafe { (*data).subpart },
            count: 1,
        };
        let number_blocks = unsafe { (*inode_of(clink)).number_blocks };
        *result = pfs_bitmap_search_free_zone(mount, &mut block, number_blocks);
        if *result >= 0 {
            let inode_scale = unsafe { (*mount).inode_scale };
            let clinkfree = pfs_cache_get_data(
                mount,
                block.subpart as u32,
                block.number << inode_scale,
                (CACHE_SEGI | CACHE_NOLOAD) as i32,
                result,
            );
            if clinkfree.is_null() {
                return core::ptr::null_mut();
            }
            unsafe {
                let in_free = inode_of(clinkfree);
                core::ptr::write_bytes(in_free as *mut u8, 0, 1024);
                (*in_free).magic = PFS_SEGI_MAGIC;
                let cin = inode_of(clink);
                (*in_free).inode_block = (*cin).inode_block;
                let c2in = inode_of(clink2);
                (*in_free).last_segment = (*c2in).data[0];
                (*in_free).data[0] = block;
                (*clinkfree).flags |= CACHE_DIRTY;
                (*cin).number_blocks += block.count as u32;
                (*cin).number_data += 1;
                (*cin).last_segment = block;
                (*cin).number_segdesg += 1;
                (*clink).flags |= CACHE_DIRTY;
                (*c2in).next_segment = block;
                (*clink2).flags |= CACHE_DIRTY;
            }
            pfs_cache_free(clink2);
            return clinkfree;
        }
    } else {
        *result = -ENOMEM;
    }
    core::ptr::null_mut()
}

/// `fsckBitmapSearchFreeZoneSpecial` (upstream-limited sub range).
#[inline(never)]
fn fssk_bitmap_search_free_zone_special(
    mount: *mut PfsMount,
    bi: *mut PfsBlockInfo,
    max_count: u32,
    deleted_in: u32,
) -> i32 {
    let deleted = deleted_in.wrapping_sub(1);
    let num_subs = unsafe { (*mount).num_subs };
    let mut num = num_subs.wrapping_sub(deleted) as i32;
    if (unsafe { (*bi).subpart } as i32) < num {
        unsafe { (*bi).subpart = 0 };
    }
    if unsafe { (*bi).number } != 0 {
        num += 1;
    }
    let mut count = if max_count < 33 { max_count } else { 32 };
    let bi_count = unsafe { (*bi).count } as u32;
    if count < bi_count {
        count = bi_count;
    }
    num -= 1;
    while num >= 0 {
        let mut i = count;
        while i != 0 {
            let sub = unsafe { (*bi).subpart } as usize;
            if unsafe { (*mount).free_zone[sub] } >= i
                && pfs_bitmap_alloc_zones(mount, bi, i) != 0
            {
                let used = unsafe { (*bi).count } as u32;
                unsafe {
                    (*mount).free_zone[sub] -= used;
                    (*mount).zfree -= used;
                }
                return 0;
            }
            i /= 2;
        }
        unsafe {
            (*bi).subpart += 1;
            (*bi).number = 0;
            if num_subs.wrapping_sub(deleted) == (*bi).subpart as u32 {
                (*bi).subpart = 0;
            }
        }
        num -= 1;
    }
    -ENOSPC
}

/// `fsskMoveInode` (upstream quirks preserved; see header).
#[inline(never)]
fn fssk_move_inode(
    mount: *mut PfsMount,
    dest: *mut PfsCache,
    start: *mut PfsCache,
    dentry: *mut PfsDentry,
) -> i32 {
    unsafe { printf(b"\t========== Move\0".as_ptr()) };
    let start_inode = inode_of(start);
    let mut block: PfsBlockInfo;
    if is_dir_mode(unsafe { (*start_inode).mode }) {
        block = PfsBlockInfo {
            number: 0,
            subpart: fssk_calc_last_sub(mount),
            count: 1,
        };
    } else {
        block = unsafe { (*inode_of(dest)).inode_block };
    }
    block.count = 1;
    let start_blocks = unsafe { (*start_inode).number_blocks };
    let parts_deleted = unsafe { (*status_ptr()).parts_deleted };
    let mut result = fssk_bitmap_search_free_zone_special(mount, &mut block, start_blocks, parts_deleted);
    if result >= 0 {
        let inode_scale = unsafe { (*mount).inode_scale };
        let copy_result = fssk_copy_block(
            mount,
            &block,
            &unsafe { (*start_inode).inode_block },
            1,
        );
        let mut clink: *mut PfsCache = core::ptr::null_mut();
        if copy_result >= 0 {
            result = copy_result;
            clink = pfs_cache_get_data(
                mount,
                block.subpart as u32,
                block.number << inode_scale,
                (CACHE_SEGD | CACHE_NOLOAD) as i32,
                &mut result,
            );
        } else {
            result = copy_result;
        }
        if !clink.is_null() {
            unsafe {
                core::ptr::copy_nonoverlapping(
                    start_inode as *const u8,
                    inode_of(clink) as *mut u8,
                    1024,
                );
                let cin = inode_of(clink);
                (*cin).inode_block = block;
                (*cin).last_segment = block;
                (*cin).data[0] = block;
                (*cin).number_segdesg = 1;
                (*cin).number_data = 1;
                (*cin).number_blocks = 1;
            }
            let mut clink2 = pfs_cache_used_add(start);
            let mut clink3 = pfs_cache_used_add(clink);
            let start_data_count = unsafe { (*start_inode).number_data };
            let mut i: i32 = 1;
            while (i as u32) < start_data_count && result == 0 {
                if pfs_fix_index(i as u32) == 0 {
                    let next =
                        prussia_iop_libpfs::block::pfs_block_get_next_segment(clink2, &mut result);
                    if next.is_null() {
                        break;
                    }
                    clink2 = next;
                } else {
                    let mut block2 =
                        unsafe { (*inode_of(clink2)).data[pfs_fix_index(i as u32) as usize] };
                    let clink_number_data = unsafe { (*inode_of(clink)).number_data };
                    if pfs_fix_index(clink_number_data.wrapping_sub(1)) != 0 {
                        let data0_ptr =
                            unsafe { (*inode_of(clink3)).data.as_mut_ptr() };
                        let value =
                            pfs_bitmap_allocate_additional_zones(mount, data0_ptr, block2.count as u32);
                        if value != 0 {
                            let c3in = inode_of(clink3);
                            block.subpart = unsafe { (*c3in).data[0].subpart };
                            block.number = unsafe {
                                (*c3in).data[0]
                                    .number
                                    .wrapping_add((*c3in).data[0].count as u32)
                            };
                            unsafe { (*c3in).data[0].count += value as u16 };
                            // value zones were handed out at data[0].number+old count;
                            // upstream reconstructs the start from the updated count.
                            block.number = unsafe {
                                (*c3in).data[0]
                                    .number
                                    .wrapping_add((*c3in).data[0].count as u32)
                                    .wrapping_sub(value as u32)
                            };
                            result = fssk_copy_block(mount, &block, &block2, value as u32);
                            if result < 0 {
                                break;
                            }
                            unsafe { (*inode_of(clink)).number_blocks += value as u32 };
                            block2.number = block2.number.wrapping_add(value as u32);
                            block2.count = block2.count.wrapping_sub(value as u16);
                        }
                    }
                    while block2.count != 0 {
                        let cnum = unsafe { (*inode_of(clink)).number_data };
                        if pfs_fix_index(cnum) == 0 {
                            let data0_ptr =
                                unsafe { (*inode_of(clink3)).data.as_ptr() };
                            let created =
                                fssk_create_indirect_seg(clink, clink3, data0_ptr, &mut result);
                            if created.is_null() {
                                break;
                            }
                            clink3 = created;
                        }
                        let c3in = inode_of(clink3);
                        block.subpart = unsafe { (*c3in).data[0].subpart };
                        block.count = block2.count;
                        block.number = unsafe {
                            (*c3in).data[0]
                                .number
                                .wrapping_add((*c3in).data[0].count as u32)
                        };
                        result = fssk_bitmap_search_free_zone_special(
                            mount,
                            &mut block,
                            start_blocks,
                            parts_deleted,
                        );
                        if result < 0 {
                            break;
                        }
                        unsafe {
                            (*inode_of(clink3))
                                .data[pfs_fix_index(start_data_count) as usize] = block;
                            (*inode_of(clink)).number_data += 1;
                        }
                        result = fssk_copy_block(mount, &block, &block2, block.count as u32);
                        if result < 0 {
                            break;
                        }
                        unsafe {
                            (*inode_of(clink)).number_blocks += block.count as u32;
                        }
                        block2.number = block2.number.wrapping_add(block.count as u32);
                        block2.count = block2.count.wrapping_sub(block.count);
                        block2.count = block2.count.wrapping_sub(1);
                    }
                }
                i += 1;
            }

            pfs_cache_free(clink2);
            if result == 0 {
                unsafe {
                    let cin = inode_of(clink);
                    (*dentry).sub = (*cin).inode_block.subpart as u8;
                    (*dentry).inode = (*cin).inode_block.number;
                    (*clink3).flags |= CACHE_DIRTY;
                    (*clink).flags |= CACHE_DIRTY;
                }
                pfs_cache_free(clink3);
                pfs_cache_free(clink);
                pfs_bitmap_free_inode_blocks(start);
            } else {
                pfs_bitmap_free_inode_blocks(clink);
                pfs_cache_free(clink3);
                pfs_cache_free(clink);
            }
        } else {
            pfs_bitmap_free_block_segment(mount, &mut block);
        }
    }
    result
}

/// `fsskCheckSelfEntry`.
#[inline(never)]
fn fssk_check_self_entry(
    self_inode: *mut PfsCache,
    self_dentry_clink: *mut PfsCache,
    dentry: *mut PfsDentry,
) {
    let inode = inode_of(self_inode);
    if unsafe { (*self_inode).sub } != unsafe { (*dentry).sub } as u32
        || unsafe { (*inode).inode_block.number } != unsafe { (*dentry).inode }
    {
        unsafe { printf(b"'.' point not itself.\n\0".as_ptr()) };
        unsafe {
            (*dentry).sub = (*inode).inode_block.subpart as u8;
            (*dentry).inode = (*inode).inode_block.number;
            (*self_dentry_clink).flags |= CACHE_DIRTY;
        }
    }
}

/// `fsskCheckParentEntry`.
#[inline(never)]
fn fssk_check_parent_entry(
    parent_inode: *mut PfsCache,
    self_dentry_clink: *mut PfsCache,
    dentry: *mut PfsDentry,
) {
    let inode = inode_of(parent_inode);
    if unsafe { (*parent_inode).sub } != unsafe { (*dentry).sub } as u32
        || unsafe { (*inode).inode_block.number } != unsafe { (*dentry).inode }
    {
        unsafe { printf(b"'..' point not parent.\n\0".as_ptr()) };
        unsafe {
            (*dentry).sub = (*inode).inode_block.subpart as u8;
            (*dentry).inode = (*inode).inode_block.number;
            (*self_dentry_clink).flags |= CACHE_DIRTY;
        }
    }
}

/// `fsskCheckFile`.
#[inline(never)]
fn fssk_check_file(
    inode_clink: *mut PfsCache,
    dentry_clink: *mut PfsCache,
    dentry: *mut PfsDentry,
) -> i32 {
    let mount = unsafe { (*inode_clink).mount };
    let mut result: i32 = 0;
    let mut file_clink = pfs_inode_get_data(
        mount,
        unsafe { (*dentry).sub } as u32,
        unsafe { (*dentry).inode },
        &mut result,
    );
    if !file_clink.is_null() {
        let level = unsafe { (*status_ptr()).pwd_level };
        if level < (MAX_PATH_LEVELS - 1) as u32 {
            let paths = path_buffer();
            unsafe {
                core::ptr::write_bytes((*paths)[level as usize].as_mut_ptr(), 0, MAX_PATH_SEG);
                let p_len = (*dentry).plen as usize;
                core::ptr::copy_nonoverlapping(
                    (*dentry).path.as_ptr(),
                    (*paths)[level as usize].as_mut_ptr(),
                    if p_len < MAX_PATH_SEG { p_len } else { MAX_PATH_SEG },
                );
                (*status_ptr()).pwd_level += 1;
            }
            if unsafe { (*st()).verbosity } >= 2 {
                fssk_print_pwd();
                if unsafe { (*dentry).alen } & FIO_S_IFMT == FIO_S_IFDIR {
                    unsafe { printf(b": \0".as_ptr()) };
                }
            }
            let has_space = fssk_has_space_to_free(file_clink);
            result = has_space;
            if has_space > 0 {
                result = fssk_move_inode(mount, inode_clink, file_clink, dentry);
                if result == 0 {
                    unsafe { (*dentry_clink).flags |= CACHE_DIRTY };
                    pfs_cache_free(file_clink);
                    // Upstream bug preserved: (inode, sub) swapped here.
                    file_clink = pfs_inode_get_data(
                        mount,
                        unsafe { (*dentry).inode },
                        unsafe { (*dentry).sub } as u32,
                        &mut result,
                    );
                }
            }
            unsafe { putchar(b'\n' as i32) };
            if result == 0 {
                if unsafe { (*dentry).alen } & FIO_S_IFMT == FIO_S_IFDIR {
                    unsafe { (*status_ptr()).directories += 1 };
                    result = fssk_check_files(inode_clink, file_clink);
                } else {
                    unsafe { (*status_ptr()).files += 1 };
                }
            }
            unsafe { (*status_ptr()).pwd_level -= 1 };
            // Upstream never frees the (possibly refetched) file
            // inode slot here; the use count stays held, exactly
            // as in the reference (slot is recycled by cache pressure).
        } else {
            unsafe { printf(b"error: exceed max directory depth.\n\0".as_ptr()) };
            result = -ENOMEM;
        }
    }
    result
}

/// `fsskCheckFiles`.
#[inline(never)]
fn fssk_check_files(parent_inode: *mut PfsCache, inode_clink: *mut PfsCache) -> i32 {
    if unsafe { CheckThreadStack() } < 128 {
        unsafe { printf(b"error: there is no stack, giving up.\n\0".as_ptr()) };
        return -ENOMEM;
    }
    let mut inode_offset: u32 = 0;
    let mut block_pos = PfsBlockPos {
        inode: pfs_cache_used_add(inode_clink),
        block_segment: 1,
        block_offset: 0,
        byte_offset: 0,
    };
    let mut result: i32 = 0;
    let mut dentry_clink = pfs_get_dentries_chunk(&mut block_pos, &mut result);
    if dentry_clink.is_null() {
        pfs_cache_free(block_pos.inode);
        return result;
    }
    let mut p_dentry = unsafe { (*dentry_clink).dentry() };
    let inode_size = unsafe { (*inode_of(inode_clink)).size } as u32;
    let number_data = unsafe { (*inode_of(inode_clink)).number_data };
    let mut end_now = false;

    while inode_offset < inode_size && !end_now {
        let chunk_end = unsafe { (*dentry_clink).data.add(1024) };
        if p_dentry as *mut u8 >= chunk_end {
            pfs_cache_free(dentry_clink);
            result = pfs_inode_sync(&mut block_pos, 1024, number_data);
            if result != 0 {
                end_now = true;
                break;
            }
            dentry_clink = pfs_get_dentries_chunk(&mut block_pos, &mut result);
            if dentry_clink.is_null() {
                end_now = true;
                break;
            }
            p_dentry = unsafe { (*dentry_clink).dentry() };
        }

        // Upstream resets pDEntry to the chunk start each pass.
        p_dentry = unsafe { (*dentry_clink).dentry() };
        let sector_end = unsafe { (p_dentry as *mut u8).add(512) };
        let mut d_entry_size: u32 = 0;
        while (p_dentry as *mut u8) < sector_end {
            if unsafe { (*rt()).stop_flag } != 0 {
                end_now = true;
                break;
            }
            d_entry_size = (unsafe { (*p_dentry).alen } & 0x0FFF) as u32;
            if d_entry_size & 3 != 0 {
                unsafe { printf(b"error: directory entry is not aligned.\n\0".as_ptr()) };
                result = -EINVAL;
                end_now = true;
                break;
            }
            let need = (unsafe { (*p_dentry).plen } as u32 + 11) & !3;
            if d_entry_size < need {
                unsafe { printf(b"error: directory entry is too small.\n\0".as_ptr()) };
                result = -EINVAL;
                end_now = true;
                break;
            }
            if sector_end < unsafe { (p_dentry as *mut u8).add(d_entry_size as usize) } {
                unsafe { printf(b"error: directory entry is too long.\n\0".as_ptr()) };
                result = -EINVAL;
                end_now = true;
                break;
            }
            if unsafe { (*p_dentry).inode } != 0 {
                let p_len = unsafe { (*p_dentry).plen };
                if p_len == 1 && unsafe { (*p_dentry).path[0] } == b'.' {
                    fssk_check_self_entry(inode_clink, dentry_clink, p_dentry);
                } else if p_len == 2 && unsafe { (*p_dentry).path[0] } == b'.' {
                    fssk_check_parent_entry(parent_inode, dentry_clink, p_dentry);
                } else {
                    result = fssk_check_file(inode_clink, dentry_clink, p_dentry);
                    if result < 0 {
                        end_now = true;
                        break;
                    }
                }
            }
            p_dentry = unsafe { (p_dentry as *mut u8).add(d_entry_size as usize) } as *mut PfsDentry;
            inode_offset = inode_offset.wrapping_add(d_entry_size);
        }
        if unsafe { (*rt()).stop_flag } != 0 {
            break;
        }
    }
    pfs_cache_free(dentry_clink);
    pfs_cache_free(block_pos.inode);
    result
}

/// `FsskThread`.
#[inline(never)]
extern "C" fn fssk_thread(arg: *mut c_void) {
    let mount = arg as *mut PfsMount;
    let mut dentry = PfsDentry {
        inode: 0,
        sub: 0,
        plen: 0,
        alen: 0,
        path: [0; 504],
    };
    let parts = fssk_calculate_space_to_remove(mount);
    unsafe { (*status_ptr()).parts_deleted = parts as u32 };
    if parts != 0 {
        let mut result: i32 = 0;
        let mut clink = pfs_inode_get_data(
            mount,
            unsafe { (*mount).root_dir.subpart } as u32,
            unsafe { (*mount).root_dir.number },
            &mut result,
        );
        if clink.is_null() {
            unsafe { printf(b"error: cannot read root directory.\n\0".as_ptr()) };
            unsafe { (*status_ptr()).has_error = 1 };
        } else {
            let has_space = fssk_has_space_to_free(clink);
            result = has_space;
            if has_space > 0 {
                unsafe { printf(b"root directory will be moved.\n\0".as_ptr()) };
                result = fssk_move_inode(mount, clink, clink, &mut dentry);
                if result == 0 {
                    pfs_cache_free(clink);
                    clink = pfs_inode_get_data(mount, dentry.sub as u32, dentry.inode, &mut result);
                    if !clink.is_null() {
                        let dev = unsafe { (*mount).block_dev };
                        let fd = unsafe { (*mount).fd };
                        let sb = io_buffer() as *mut PfsSuperBlock;
                        result = unsafe {
                            ((*dev).transfer)(fd, sb as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_READ)
                        };
                        if result == 0 {
                            unsafe {
                                (*mount).root_dir.subpart = dentry.sub as u16;
                                (*mount).root_dir.number = dentry.inode;
                                (*sb).root = (*mount).root_dir;
                                result = ((*dev).transfer)(
                                    fd,
                                    sb as *mut c_void,
                                    0,
                                    PFS_SUPER_BACKUP_SECTOR,
                                    1,
                                    IO_MODE_WRITE,
                                );
                                if result == 0 {
                                    result = ((*dev).transfer)(
                                        fd,
                                        sb as *mut c_void,
                                        0,
                                        PFS_SUPER_SECTOR,
                                        1,
                                        IO_MODE_WRITE,
                                    );
                                }
                                ((*dev).flush_cache)(fd);
                            }
                        }
                    }
                }
            }
            if result >= 0 {
                unsafe { (*status_ptr()).directories += 1 };
                result = fssk_check_files(clink, clink);
                pfs_cache_free(clink);
                pfs_cache_flush_all_dirty(mount);
                if result == 0 && unsafe { (*rt()).stop_flag } == 0 {
                    let dev = unsafe { (*mount).block_dev };
                    let fd = unsafe { (*mount).fd };
                    let sb = io_buffer() as *mut PfsSuperBlock;
                    result = unsafe {
                        ((*dev).transfer)(fd, sb as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_READ)
                    };
                    if result == 0 {
                        unsafe {
                            (*sb).num_subs = (*sb).num_subs.wrapping_sub(parts as u32);
                            (*mount).num_subs =
                                (*mount).num_subs.wrapping_sub(parts as u32);
                            result = ((*dev).transfer)(
                                fd,
                                sb as *mut c_void,
                                0,
                                PFS_SUPER_BACKUP_SECTOR,
                                1,
                                IO_MODE_WRITE,
                            );
                            if result == 0 {
                                result = ((*dev).transfer)(
                                    fd,
                                    sb as *mut c_void,
                                    0,
                                    PFS_SUPER_SECTOR,
                                    1,
                                    IO_MODE_WRITE,
                                );
                            }
                            ((*dev).flush_cache)(fd);
                        }
                    }
                    let mut i = 0u32;
                    while i < parts as u32 && result == 0 {
                        unsafe {
                            iomanX_ioctl2(fd, HIOCDELSUB, core::ptr::null_mut(), 0, core::ptr::null_mut(), 0);
                        }
                        i += 1;
                    }
                }
                if result < 0 {
                    unsafe { (*status_ptr()).has_error = 1 };
                }
            } else {
                pfs_cache_free(clink);
                unsafe { (*status_ptr()).has_error = 1 };
            }
        }
    } else {
        unsafe { printf(b"error: there is no space to remove.\n\0".as_ptr()) };
    }
    unsafe { SetEventFlag((*st()).ef_id, 1) };
}

/// `FsskOpen`.
#[inline(never)]
extern "C" fn fssk_open(file: *mut IopFile, name: *const u8, _flags: i32, mode: i32) -> i32 {
    unsafe { (*st()).verbosity = (mode & 0xF0) >> 4 };
    let mount = main_mount();
    if unsafe { (*mount).fd } != 0 {
        return -EBUSY;
    }
    let mut stat_data = RtIoxStat {
        mode: 0,
        attr: 0,
        size: 0,
        ctime: [0; 8],
        atime: [0; 8],
        mtime: [0; 8],
        hisize: 0,
        private: [0; 6],
    };
    let mut result = unsafe { iomanX_getstat(name, &mut stat_data) };
    if result < 0 {
        unsafe { printf(b"error: could not get status.\n\0".as_ptr()) };
        return result;
    }
    if stat_data.mode as u16 != APA_TYPE_PFS {
        unsafe { printf(b"error: not PFS.\n\0".as_ptr()) };
        return -EINVAL;
    }
    let block_dev = pfs_get_block_device_table(name);
    if block_dev.is_null() {
        return -ENXIO;
    }
    let blockfd = unsafe { iomanX_open(name, 2, 0) };
    if blockfd < 0 {
        unsafe { printf(b"error: cannot open.\n\0".as_ptr()) };
        return blockfd;
    }
    unsafe {
        *mount = PfsMount::default();
        (*mount).fd = blockfd;
        (*mount).block_dev = block_dev;
    }
    result = pfs_mount_super_block(mount);
    if result >= 0 {
        unsafe {
            *rt() = FsskRuntime::default();
            (*status_ptr()).zone_used = (*mount).total_zones.wrapping_sub((*mount).zfree);
            (*rt()).min_free = 3;
            (*file).privdata = mount as *mut c_void;
        }
        result = 0;
    } else {
        unsafe { (*mount).fd = 0 };
        unsafe { printf(b"error: cannot continue.\n\0".as_ptr()) };
    }
    result
}

/// `FsskClose`.
#[inline(never)]
extern "C" fn fssk_close(file: *mut IopFile) -> i32 {
    let mount = unsafe { (*file).privdata } as *mut PfsMount;
    if mount.is_null() {
        return 0;
    }
    unsafe { iomanX_close((*mount).fd) };
    pfs_cache_close(mount);
    unsafe { core::ptr::write_bytes(mount, 0, 1) };
    0
}

/// `fsskSimGetStat`.
#[inline(never)]
fn fssk_sim_get_stat(mount: *mut PfsMount) -> i32 {
    let parts = fssk_calculate_space_to_remove(mount);
    unsafe { (*status_ptr()).parts_deleted = parts as u32 };
    let mut result: i32 = 0;
    let num_subs = unsafe { (*mount).num_subs };
    if num_subs.wrapping_sub(parts as u32) < num_subs {
        let dev = unsafe { (*mount).block_dev };
        let mut i = num_subs;
        while i != 0 {
            result = result.wrapping_add(unsafe { ((*dev).get_size)((*mount).fd, i) } as i32);
            i -= 1;
        }
    }
    result
}

/// `fsskGetEstimatedTime`.
#[inline(never)]
fn fssk_get_estimated_time(mount: *mut PfsMount, result_out: *mut i32) -> i32 {
    let mut clock: u64 = 1_000_000;
    let sector_scale = unsafe { (*mount).sector_scale };
    let mut i = 0;
    while i < 4 {
        let mut clock1 = SysClock { lo: 0, hi: 0 };
        let mut clock2 = SysClock { lo: 0, hi: 0 };
        unsafe { GetSystemTime(&mut clock1) };
        let dev = unsafe { (*mount).block_dev };
        unsafe {
            ((*dev).transfer)(
                (*mount).fd,
                io_buffer() as *mut c_void,
                0,
                1 << sector_scale,
                1 << sector_scale,
                IO_MODE_READ,
            );
        }
        unsafe { GetSystemTime(&mut clock2) };
        let mut diff = SysClock {
            lo: clock2.lo.wrapping_sub(clock1.lo),
            hi: clock2.hi.wrapping_sub(clock1.hi)
                .wrapping_sub(if clock2.lo < clock1.lo { 1 } else { 0 }),
        };
        let mut sec: u32 = 0;
        let mut usec: u32 = 0;
        unsafe { SysClock2USec(&mut diff, &mut sec, &mut usec) };
        unsafe {
            printf(
                b"%ld system clocks = %ld.%06ld sec\n\0".as_ptr(),
                diff.lo as i32,
                sec as i32,
                usec as i32,
            )
        };
        if (usec as u64) < clock {
            clock = usec as u64;
        }
        i += 1;
    }
    let mut est = (((clock + 400) * unsafe { (*status_ptr()).zone_used } as u64) / 1_000_000) as i32;
    if est == 0 {
        est = 1;
    }
    unsafe { *result_out = est };
    0
}

/// `FsskIoctl2`.
#[inline(never)]
extern "C" fn fssk_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    const GET_ESTIMATE: i32 = 0;
    const START: i32 = 1;
    const WAIT: i32 = 2;
    const POLL: i32 = 3;
    const GET_STATUS: i32 = 4;
    const STOP: i32 = 5;
    const SET_MINFREE: i32 = 6;
    const SIM: i32 = 7;
    let mount = unsafe { (*file).privdata } as *mut PfsMount;
    match cmd {
        GET_ESTIMATE => {
            if buf.is_null() || mount.is_null() {
                return -EINVAL;
            }
            fssk_get_estimated_time(mount, buf as *mut i32)
        }
        START => unsafe { StartThread((*st()).thread_id, mount as *mut c_void) },
        WAIT => {
            let mut bits: u32 = 0;
            unsafe { WaitEventFlag((*st()).ef_id, 1, WEF_OR | WEF_CLEAR, &mut bits as *mut u32) }
        }
        POLL => {
            let mut bits: u32 = 0;
            let result = unsafe {
                PollEventFlag((*st()).ef_id, 1, WEF_OR | WEF_CLEAR, &mut bits as *mut u32)
            };
            if result == KE_EVF_COND {
                1
            } else {
                result
            }
        }
        GET_STATUS => {
            if buf.is_null() {
                return -EINVAL;
            }
            unsafe { core::ptr::copy_nonoverlapping(status_ptr(), buf as *mut FsskStatus, 1) };
            0
        }
        STOP => {
            unsafe { (*rt()).stop_flag = 1 };
            0
        }
        SET_MINFREE => {
            if arg.is_null() {
                return -EINVAL;
            }
            let v = unsafe { *(arg as *const i32) };
            if v >= 4 {
                unsafe { (*rt()).min_free = v };
            }
            0
        }
        SIM => {
            if mount.is_null() {
                return -EINVAL;
            }
            fssk_sim_get_stat(mount)
        }
        _ => 0,
    }
}

extern "C" fn fssk_ret0(_d: *mut IopDevice) -> i32 {
    0
}
extern "C" fn fssk_ret0_file(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn fssk_ret0_read(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
    0
}
extern "C" fn fssk_ret0_write(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
    0
}
extern "C" fn fssk_ret0_lseek(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
    0
}
extern "C" fn fssk_ret0_ioctl(_f: *mut IopFile, _c: i32, _p: *mut c_void) -> i32 {
    0
}
extern "C" fn fssk_ret0_str(_f: *mut IopFile, _n: *const u8) -> i32 {
    0
}
extern "C" fn fssk_ret0_mkdir(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
    0
}
extern "C" fn fssk_ret0_dread(_f: *mut IopFile, _b: *mut prussia_iop_kernel::ioman::IoxDirent) -> i32 {
    0
}
extern "C" fn fssk_ret0_getstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoxStat) -> i32 {
    0
}
extern "C" fn fssk_ret0_chstat(
    _f: *mut IopFile,
    _n: *const u8,
    _s: *mut IoxStat,
    _m: u32,
) -> i32 {
    0
}
extern "C" fn fssk_ret0_rename(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    0
}
extern "C" fn fssk_ret0_sync(_f: *mut IopFile, _d: *const u8, _flag: i32) -> i32 {
    0
}
extern "C" fn fssk_ret0_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _bd: *const u8,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    0
}
extern "C" fn fssk_ret0_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    0
}
extern "C" fn fssk_ret0_lseek64(_f: *mut IopFile, _o: i64, _w: i32) -> i64 {
    0
}
extern "C" fn fssk_ret0_readlink(
    _f: *mut IopFile,
    _p: *const u8,
    _b: *mut u8,
    _l: u32,
) -> i32 {
    0
}
extern "C" fn fssk_ret0_devctl(
    _f: *mut IopFile,
    _n: *const u8,
    _c: i32,
    _a: *mut c_void,
    _al: u32,
    _b: *mut c_void,
    _bl: u32,
) -> i32 {
    0
}

static FSSK_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: fssk_ret0,
    deinit: fssk_ret0,
    format: fssk_ret0_format,
    open: fssk_open,
    close: fssk_close,
    read: fssk_ret0_read,
    write: fssk_ret0_write,
    lseek: fssk_ret0_lseek,
    ioctl: fssk_ret0_ioctl,
    remove: fssk_ret0_str,
    mkdir: fssk_ret0_mkdir,
    rmdir: fssk_ret0_str,
    dopen: fssk_ret0_str,
    dclose: fssk_ret0_file,
    dread: fssk_ret0_dread,
    getstat: fssk_ret0_getstat,
    chstat: fssk_ret0_chstat,
    rename: fssk_ret0_rename,
    chdir: fssk_ret0_str,
    sync: fssk_ret0_sync,
    mount: fssk_ret0_mount,
    umount: fssk_ret0_str,
    lseek64: fssk_ret0_lseek64,
    devctl: fssk_ret0_devctl,
    symlink: fssk_ret0_rename,
    readlink: fssk_ret0_readlink,
    ioctl2: fssk_ioctl2,
};

static mut FSSK_DEVICE: IopDevice = IopDevice {
    name: b"fssk\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"FSSK\0".as_ptr(),
    ops: core::ptr::addr_of!(FSSK_OPS) as *const IopDeviceOpsX as *const IopDeviceOps,
};

#[inline(never)]
fn display_usage_help() -> i32 {
    unsafe { printf(b"error: Usage: fssk [-n <num>]\n\0".as_ptr()) };
    MODULE_NO_RESIDENT_END
}

#[inline(never)]
fn cstr_eq(s: *const u8, lit: &[u8]) -> bool {
    let mut i = 0usize;
    loop {
        let c = unsafe { *s.add(i) };
        if i >= lit.len() {
            return c == 0;
        }
        if c != lit[i] {
            return false;
        }
        i += 1;
    }
}

#[inline(never)]
fn cstrtol(s: *const u8) -> i64 {
    let mut i = 0usize;
    let mut neg = false;
    if unsafe { *s } == b'-' {
        neg = true;
        i += 1;
    }
    let mut val: i64 = 0;
    loop {
        let c = unsafe { *s.add(i) };
        if c.is_ascii_digit() {
            val = val * 10 + (c - b'0') as i64;
            i += 1;
        } else {
            break;
        }
    }
    if neg { -val } else { val }
}

/// Module entry (upstream `_start`): `fssk [-n <num>]`.
#[no_mangle]
pub extern "C" fn iop_main(argc_in: i32, argv_in: *mut u8) -> i32 {
    let argv = argv_in as *mut *mut u8;
    let mut buffers: i32 = 0x7E;
    let mut argc = argc_in;
    let mut argi = 1i32;
    argc -= 1;
    while argc > 0 {
        let arg = unsafe { *argv.add(argi as usize) };
        if arg.is_null() || unsafe { *arg } != b'-' {
            break;
        }
        if cstr_eq(arg, b"-n") {
            argi += 1;
            argc -= 1;
            if argc > 0 {
                let v = cstrtol(unsafe { *argv.add(argi as usize) });
                if v < buffers as i64 {
                    buffers = v as i32;
                }
            } else {
                return display_usage_help();
            }
        } else {
            return display_usage_help();
        }
        argc -= 1;
        argi += 1;
    }

    unsafe {
        printf(
            b"max depth %d, %d buffers.\n\0".as_ptr(),
            (MAX_PATH_LEVELS - 1) as i32,
            buffers,
        )
    };
    if pfs_cache_init(buffers as u32, 1024) < 0 {
        unsafe { printf(b"error: cache initialization failed.\n\0".as_ptr()) };
        return MODULE_NO_RESIDENT_END;
    }
    match EventFlag::create(EventFlagConfig::multi()) {
        Ok(ef) => {
            unsafe { (*st()).ef_id = ef.id() };
            core::mem::forget(ef);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    match Thread::spawn_with_stack(fssk_thread, 0x7b, 0x2080) {
        Ok(th) => {
            unsafe { (*st()).thread_id = th.id() };
            core::mem::forget(th);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }

    let _ = unsafe { DelDrv(b"fssk\0".as_ptr()) };
    if unsafe { AddDrv(core::ptr::addr_of!(FSSK_DEVICE) as *const c_void) } == 0 {
        unsafe { printf(b"version %04x driver start.\n\0".as_ptr(), 0x0104i32) };
        return MODULE_RESIDENT_END;
    }
    MODULE_NO_RESIDENT_END
}
