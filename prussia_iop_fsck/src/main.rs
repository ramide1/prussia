//! `fsck` IOP module (ps2sdk `iop/hdd/fsck` port, v1.4 with
//! `PFS_OSD_VER` and the v1.10 features; the `FSCK100` variant
//! is not built): PFS filesystem checker driver.
//!
//! Registers an iomanX filesystem device `fsck` (all ops
//! return-0 stubs except `open`/`close`/`ioctl2`). Opening a
//! PFS partition path validates the superblock and bitmaps,
//! builds the shadow zone map (`bitmap_fsck`), and `ioctl2`
//! drives the check: `GET_ESTIMATE` times a probe read,
//! `START` runs the worker thread that walks every inode
//! (bad zones, dentry alignment, `.`/`..` links, unreadable
//! blocks, bitmap mismatches), `WAIT`/`POLL` join through an
//! eventflag, `GET_STATUS` reports counters, `STOP` asks the
//! worker to wind down. Repairs go through the libpfs journal
//! cache; prompting follows the open mode bits
//! (`FSCK_MODE_WRITE`/`AUTO`/verbosity), with stdio
//! `printf`/`gets`/`putchar` exactly as upstream.
//!
//! Transliterated from ps2sdk `fsck.c` + `bitmap_fsck.c` +
//! `misc_fsck.c` (Academic Free License 2.0) over the shared
//! `prussia_iop_libpfs` rlib. Upstream goto flows in the
//! inode walker are flattened with explicit flags (operation
//! order and the end-of-walk `hasError` rules preserved,
//! including the double-free of the dentry chunk on the
//! sync-failure path). Safety deviations (documented):
//! a NULL `gets` result answers `n` instead of dereferencing
//! NULL, null ioctl2 buffers yield `-EINVAL`, and
//! `fd->privdata` is validated before use in close/ioctl2.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o fsck.irx
//! target/iop/release/prussia_iop_fsck`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

mod bitmap_fsck;

extern crate panic_halt;

use bitmap_fsck::{
    pfs_bitmap_free, pfs_bitmap_part_init, pfs_bitmap_read, pfs_bitmap_read_partition,
    pfs_get_bitmap_entry, FsckBitmap,
};
use core::ffi::c_void;
use prussia_iop_kernel::eventflag::{EventFlag, EventFlagConfig, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{
    AddDrv, DelDrv, GetSystemTime, SetEventFlag, StartThread, SysClock, SysClock2USec,
    PollEventFlag, WaitEventFlag,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_libpfs::bitmap::pfs_bitmap_calc_free_zones;
use prussia_iop_libpfs::cache::{
    inode_of, pfs_cache_close, pfs_cache_free, pfs_cache_flush_all_dirty, pfs_cache_get_data,
    pfs_cache_init, pfs_cache_used_add,
};
use prussia_iop_libpfs::dir::pfs_get_dentry;
use prussia_iop_libpfs::inode::{pfs_get_dentries_chunk, pfs_inode_get_data, pfs_inode_sync};
use prussia_iop_libpfs::journal::pfs_journal_restore;
use prussia_iop_libpfs::misc::{pfs_get_block_device_table, pfs_get_scale};
use prussia_iop_libpfs::super_block::pfs_get_bitmap_size_blocks;
use prussia_iop_libpfs::{
    pfs_fix_index, PfsBlockInfo, PfsBlockPos, PfsCache, PfsDentry,
    PfsMount, PfsSuperBlock, CACHE_DIRTY, CACHE_NOLOAD, CACHE_NOTHING, CACHE_SEGI, FIO_S_IFDIR, FIO_S_IFMT,
    FIO_S_IFREG, FSCK_STAT_ERRORS_FIXED, FSCK_STAT_WRITE_ERROR, IO_MODE_READ, IO_MODE_WRITE,
    PFS_BLOCK_SCALE, PFS_FORMAT_VERSION, PFS_META_SIZE, PFS_SEGI_MAGIC, PFS_SUPER_BACKUP_SECTOR,
    PFS_SUPER_MAGIC, PFS_SUPER_SECTOR,
};
use prussia_iop_rt::imports::{
    gets, iomanX_close, iomanX_getstat, iomanX_lseek, iomanX_open, iomanX_read, iomanX_write,
    printf, putchar, IoxStat as RtIoxStat,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("fsck", 1, 4);

const EIO: i32 = 5;
const ENXIO: i32 = 6;
const EBUSY: i32 = 16;
const EINVAL: i32 = 22;
const ENOMEM: i32 = 12;
const KE_EVF_COND: i32 = -421;
const APA_TYPE_PFS: u16 = 0x0100;
const HIOCGETPARTERROR: i32 = 0x6835;
const FSCK_MODE_WRITE: i32 = 1;
const FSCK_MODE_AUTO: i32 = 2;
const IO_BUFFER_SIZE: usize = 256;
const IO_BUFFER_BYTES: usize = IO_BUFFER_SIZE * 512;
const MAX_PATH_LEVELS: usize = 64;
const MAX_PATH_SEG: usize = 256;
const NUM_ZONE_ARRAYS: usize = 0x41;

/// `struct fsckStatus` (fsck-ioctl.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct FsckStatus {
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
    /// Errors found.
    pub error_count: u32,
    /// Errors fixed.
    pub fixed_error_count: u32,
}

/// `struct fsckRuntimeData`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FsckRuntime {
    status: FsckStatus,
    has_error: i32,
    stop_flag: i32,
}

struct FsckState {
    ef_id: i32,
    thread_id: i32,
    write_enabled: i32,
    auto_mode: i32,
    verbosity: i32,
}

static mut RUNTIME: FsckRuntime = FsckRuntime {
    status: FsckStatus {
        zone_used: 0,
        inode_block_count: 0,
        files: 0,
        directories: 0,
        pwd_level: 0,
        error_count: 0,
        fixed_error_count: 0,
    },
    has_error: 0,
    stop_flag: 0,
};

static mut STATE: FsckState = FsckState {
    ef_id: 0,
    thread_id: 0,
    write_enabled: 0,
    auto_mode: 0,
    verbosity: 0,
};

#[repr(C)]
struct ZeroMount {
    mount: PfsMount,
}

// SAFETY: PfsMount has no Drop and all fields are valid zeroed.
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

static mut ZONE_SIZES: [u32; NUM_ZONE_ARRAYS] = [0; NUM_ZONE_ARRAYS];
static mut ZONE_MAP: [u32; NUM_ZONE_ARRAYS] = [0; NUM_ZONE_ARRAYS];

#[inline(never)]
fn rt() -> *mut FsckRuntime {
    core::hint::black_box(core::ptr::addr_of_mut!(RUNTIME))
}

#[inline(never)]
fn st() -> *mut FsckState {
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
    core::hint::black_box(core::ptr::addr_of_mut!(PATH_BUFFER) as *mut [[u8; MAX_PATH_SEG]; MAX_PATH_LEVELS])
}

#[inline(never)]
fn zone_sizes() -> *mut u32 {
    core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(ZONE_SIZES)).as_mut_ptr() })
}

#[inline(never)]
fn zone_map() -> *mut u32 {
    core::hint::black_box(unsafe { (*core::ptr::addr_of_mut!(ZONE_MAP)).as_mut_ptr() })
}

#[inline(never)]
fn status_ptr() -> *mut FsckStatus {
    unsafe { core::ptr::addr_of_mut!((*rt()).status) }
}

static mut GETCHAR_BUF: [u8; 80] = [0; 80];

// Single-site string helpers: a literal materialized at two
// sites of one function emits two `lui` for one symbol and
// breaks srxfixup HI16/LO16 pairing (see hdck notes).
#[inline(never)]
fn msg_done() -> *const u8 {
    core::hint::black_box(b"done.\n\0".as_ptr())
}

#[inline(never)]
fn msg_cannot_continue() -> *const u8 {
    core::hint::black_box(b"error: I cannot continue, giving up.\n\0".as_ptr())
}

#[inline(never)]
fn msg_no_superblock() -> *const u8 {
    core::hint::black_box(b"error: could not read any super block.\n\0".as_ptr())
}

#[inline(never)]
fn msg_remove_rest() -> *const u8 {
    core::hint::black_box(b" Remove rest of file\0".as_ptr())
}

/// `fsckGetChar`: read a line via stdio `gets`, return pointer
/// to its first printable character (or the NUL slot).
#[inline(never)]
fn fsck_get_char() -> *const u8 {
    let buffer = unsafe { (*core::ptr::addr_of_mut!(GETCHAR_BUF)).as_mut_ptr() };
    let got = unsafe { gets(buffer) };
    if got.is_null() {
        return core::ptr::null();
    }
    let mut p = buffer;
    loop {
        let c = unsafe { *p };
        if c == 0 {
            break;
        }
        if (0x21..=0x7e).contains(&c) {
            break;
        }
        p = unsafe { p.add(1) };
    }
    p
}

/// `fsckPromptUserAction`.
#[inline(never)]
fn fsck_prompt_user_action(description: *const u8, mode: i32) -> i32 {
    unsafe { (*status_ptr()).error_count += 1 };
    if unsafe { (*st()).write_enabled } != 0 {
        if unsafe { (*st()).auto_mode } != 0 {
            unsafe { printf(b"\n\0".as_ptr()) };
            if mode != 0 {
                unsafe { (*status_ptr()).fixed_error_count += 1 };
            } else {
                unsafe { (*rt()).has_error = 1 };
            }
            return mode;
        }
        unsafe {
            printf(
                b"%s (%s)? \0".as_ptr(),
                description,
                if mode == 0 {
                    b"n/y\0".as_ptr()
                } else {
                    b"y/n\0".as_ptr()
                },
            )
        };
        let choice = loop {
            let p = fsck_get_char();
            // Upstream dereferences the result (crashes on a
            // NULL gets); answering 'n' is the safe default.
            let c = if p.is_null() { b'n' } else { unsafe { *p } };
            if c == b'n' || c == b'y' {
                break c;
            }
        };
        if choice == b'y' {
            unsafe { (*status_ptr()).fixed_error_count += 1 };
            1
        } else {
            unsafe { (*rt()).has_error = 1 };
            0
        }
    } else {
        unsafe { printf(b"\n\0".as_ptr()) };
        unsafe { (*rt()).has_error = 1 };
        0
    }
}

/// `fsckPromptUserAction2` (no counters except hasError).
#[inline(never)]
fn fsck_prompt_user_action2(description: *const u8, mode: i32) -> i32 {
    if unsafe { (*st()).write_enabled } != 0 {
        if unsafe { (*st()).auto_mode } != 0 {
            unsafe { printf(b"\n\0".as_ptr()) };
            if mode == 0 {
                unsafe { (*rt()).has_error = 1 };
            }
            return mode;
        }
        unsafe {
            printf(
                b"%s (%s)? \0".as_ptr(),
                description,
                if mode == 0 {
                    b"n/y\0".as_ptr()
                } else {
                    b"y/n\0".as_ptr()
                },
            )
        };
        let choice = loop {
            let p = fsck_get_char();
            let c = if p.is_null() { b'n' } else { unsafe { *p } };
            if c == b'n' || c == b'y' {
                break c;
            }
        };
        if choice == b'y' {
            1
        } else {
            unsafe { (*rt()).has_error = 1 };
            0
        }
    } else {
        unsafe { printf(b"\n\0".as_ptr()) };
        unsafe { (*rt()).has_error = 1 };
        0
    }
}

/// `DisplayUsageHelp`.
#[inline(never)]
fn display_usage_help() -> i32 {
    unsafe { printf(b"error: Usage: fsck [-n <num>]\n\0".as_ptr()) };
    MODULE_NO_RESIDENT_END
}

/// `fsckCheckExtendedAttribute` (v1.10 path).
#[inline(never)]
fn fsck_check_extended_attribute(mount: *mut PfsMount) -> i32 {
    let fd = unsafe { (*mount).fd };
    let buf = io_buffer();
    let mut result: i32 = 0;
    let mut remaining: i32 = 0x1FF8;
    let mut size: i32;
    unsafe { iomanX_lseek(fd, 0, 0) };
    while remaining != 0 {
        size = if remaining > IO_BUFFER_SIZE as i32 {
            IO_BUFFER_SIZE as i32
        } else {
            remaining
        };
        let nread = unsafe { iomanX_read(fd, buf as *mut c_void, (size * 512) as i32) };
        if nread == -EIO {
            unsafe { printf(b"cannot read extended attribute %d\n\0".as_ptr(), -EIO) };
            if fsck_prompt_user_action(b" nullify extended attribute\0".as_ptr(), 1) == 0 {
                break;
            }
            unsafe { core::ptr::write_bytes(buf, 0, IO_BUFFER_BYTES) };
            unsafe { iomanX_lseek(fd, 0, 0) };
            remaining = 0x1FF8;
            while remaining != 0 {
                size = if remaining > IO_BUFFER_SIZE as i32 {
                    IO_BUFFER_SIZE as i32
                } else {
                    remaining
                };
                result = unsafe {
                    iomanX_write(fd, buf as *const c_void, (size * 512) as i32)
                };
                if result < 0 {
                    unsafe { printf(b"error: could not nullify extended attribute.\n\0".as_ptr()) };
                    break;
                }
                remaining -= size;
            }
            break;
        }
        remaining -= size;
    }
    result
}

/// `pfsPrintPWD`.
#[inline(never)]
fn pfs_print_pwd() {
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

/// `pfsInitDirEnt`: zero a directory block (prompted).
#[inline(never)]
fn pfs_init_dir_ent(
    mount: *mut PfsMount,
    subpart: u16,
    inode_number: u32,
    number: u32,
    is_dir: i32,
) -> i32 {
    let mut result: i32 = -EIO;
    if fsck_prompt_user_action(b" initialize directory entry\0".as_ptr(), 1) != 0 {
        let clink = pfs_cache_get_data(mount, subpart as u32, number, CACHE_NOLOAD as i32, &mut result);
        if !clink.is_null() {
            unsafe {
                core::ptr::write_bytes((*clink).data, 0, PFS_META_SIZE);
                let mut p_dentry = (*clink).dentry();
                if is_dir != 0 {
                    (*p_dentry).inode = inode_number;
                    (*p_dentry).sub = subpart as u8;
                    (*p_dentry).plen = 1;
                    (*p_dentry).alen = FIO_S_IFDIR | 12;
                    (*p_dentry).path[0] = b'.';
                    (*p_dentry).path[1] = 0;
                    p_dentry = (p_dentry as *mut u8).add(12) as *mut PfsDentry;
                    (*p_dentry).inode = inode_number;
                    (*p_dentry).sub = subpart as u8;
                    (*p_dentry).plen = 2;
                    (*p_dentry).alen = FIO_S_IFDIR | 500;
                    (*p_dentry).path[0] = b'.';
                    (*p_dentry).path[1] = b'.';
                    (*p_dentry).path[2] = 0;
                } else {
                    (*p_dentry).alen = core::mem::size_of::<PfsDentry>() as u16;
                }
                let p2 = ((*clink).dentry() as *mut u8).add(core::mem::size_of::<PfsDentry>())
                    as *mut PfsDentry;
                (*p2).alen = core::mem::size_of::<PfsDentry>() as u16;
                (*clink).flags |= CACHE_DIRTY;
            }
            pfs_cache_free(clink);
        }
    }
    result
}

/// `fsckCheckFileBitmap`.
#[inline(never)]
fn fsck_check_file_bitmap(mount: *mut PfsMount, blockinfo: *const PfsBlockInfo) -> i32 {
    let mut bitmapinfo = prussia_iop_libpfs::PfsBitmapInfo::default();
    let (subpart, number, count0) = unsafe {
        ((*blockinfo).subpart, (*blockinfo).number, (*blockinfo).count as u32)
    };
    prussia_iop_libpfs::bitmap::pfs_bitmap_setup_info(mount, &mut bitmapinfo, subpart as u32, number);
    let mut count = count0;
    while count != 0 {
        let chunk = bitmapinfo.chunk;
        bitmapinfo.chunk += 1;
        let clink = pfs_bitmap_read_partition(mount, subpart, chunk);
        if clink.is_null() {
            break;
        }
        let base = unsafe { (*clink).bitmap() };
        let mut word = unsafe { base.add(bitmapinfo.index as usize) };
        let end_word = unsafe { base.add(0x100) };
        while word < end_word && count != 0 {
            let mut bit = bitmapinfo.bit;
            while bit < 32 && count != 0 {
                if unsafe { *word } & (1u32 << bit) == 0 {
                    unsafe { printf(b"not marked as used.\n\0".as_ptr()) };
                    if fsck_prompt_user_action(b" Mark in use\0".as_ptr(), 1) != 0 {
                        unsafe {
                            *word |= 1u32 << bit;
                            (*clink).flags |= CACHE_DIRTY;
                        }
                    } else {
                        pfs_cache_free(clink);
                        return -EINVAL;
                    }
                }
                bit += 1;
                count -= 1;
            }
            bitmapinfo.bit = 0;
            word = unsafe { word.add(1) };
        }
        bitmapinfo.index = 0;
        pfs_cache_free(clink);
    }
    0
}

/// `fsckCheckZones` (two passes: overlap probe, then mark).
#[inline(never)]
fn fsck_check_zones(number: u32, size: u32) -> i32 {
    let mut pass = 0u32;
    while pass < 2 {
        let mut index = number >> 20;
        let mut zone = (number >> 5) & 0x7FFF;
        let mut start_bit = number & 31;
        let mut remaining = size;
        while remaining != 0 {
            let p_bitmap = pfs_bitmap_read(index);
            index += 1;
            if p_bitmap.is_null() {
                return -EIO;
            }
            let base = unsafe { (*p_bitmap).bitmap };
            let end_word = unsafe { base.add(0x8000) };
            let mut word = unsafe { base.add(zone as usize) };
            while word < end_word && remaining != 0 {
                let mut bit = start_bit;
                while bit < 32 && remaining != 0 {
                    if pass == 0 {
                        if unsafe { *word } & (1u32 << bit) != 0 {
                            pfs_bitmap_free(p_bitmap);
                            unsafe { printf(b"error: overlapped zone found.\n\0".as_ptr()) };
                            return 1;
                        }
                    } else {
                        unsafe {
                            *word |= 1u32 << bit;
                            (*p_bitmap).is_dirty = 1;
                        }
                    }
                    bit += 1;
                    remaining -= 1;
                }
                start_bit = 0;
                word = unsafe { word.add(1) };
            }
            pfs_bitmap_free(p_bitmap);
            zone = 0;
        }
        pass += 1;
    }
    0
}

/// `fsckFillInode` ("remove rest of file" cut).
#[inline(never)]
fn fsck_fill_inode(
    inode_clink: *mut PfsCache,
    block_clink: *mut PfsCache,
    blocks: u32,
    entries: u32,
    segdesg: u32,
) {
    if block_clink.is_null() {
        return;
    }
    let inode = inode_of(inode_clink);
    let mount = unsafe { (*inode_clink).mount };
    unsafe {
        let binode = inode_of(block_clink);
        (*binode).next_segment.number = 0;
        (*binode).next_segment.subpart = 0;
        (*binode).next_segment.count = 0;
        let capacity = (blocks.wrapping_sub(segdesg) as u64) * (*mount).zsize as u64;
        if (*inode).size > capacity {
            (*inode).size = capacity;
        }
        (*inode).subpart = 0;
        if (*inode).mode & FIO_S_IFMT != FIO_S_IFDIR {
            (*inode).attr &= !0x0080u16;
        }
        (*inode).number_blocks = blocks;
        (*inode).number_data = entries;
        (*inode).number_segdesg = segdesg;
        (*inode).last_segment.subpart = (*block_clink).sub as u16;
        (*inode).last_segment.number =
            (*block_clink).block >> (*mount).inode_scale;
        (*block_clink).flags |= CACHE_DIRTY;
        (*inode_clink).flags |= CACHE_DIRTY;
    }
}

fn is_dir_mode(mode: u16) -> bool {
    mode & FIO_S_IFMT == FIO_S_IFDIR
}

/// `fsckCheckDirentryInode` (upstream goto flow flattened).
#[inline(never)]
fn fsck_check_direntry_inode(dirent_inode: *mut PfsCache) -> i32 {
    let mount = unsafe { (*dirent_inode).mount };
    let inode_scale = unsafe { (*mount).inode_scale };
    let sector_scale = unsafe { (*mount).sector_scale };
    let mut inode_offset: u32 = 0;
    let mut blocks: u32 = 0;
    let mut segdesg: u32 = 1;
    let mut result: i32 = 0;
    let mut block_clink = pfs_cache_used_add(dirent_inode);
    let mut goto_end2 = false;

    let number_data = unsafe { (*inode_of(dirent_inode)).number_data };
    let mut index: u32 = 0;
    while index < number_data && result == 0 {
        let new_index = pfs_fix_index(index);
        if index != 0 && new_index == 0 {
            let prev_clink = block_clink;
            let p_info = unsafe { (*inode_of(prev_clink)).next_segment };
            let fetched = pfs_cache_get_data(
                mount,
                p_info.subpart as u32,
                p_info.number << inode_scale,
                CACHE_SEGI as i32,
                &mut result,
            );
            if fetched.is_null() {
                block_clink = prev_clink;
                if result == -EIO
                    && fsck_prompt_user_action(msg_remove_rest(), 1) != 0
                {
                    fsck_fill_inode(dirent_inode, block_clink, blocks, index, segdesg);
                }
                break;
            }
            block_clink = fetched;
            pfs_cache_free(prev_clink);
            segdesg += 1;
        }

        let p_info = unsafe { (*inode_of(block_clink)).data[new_index as usize] };
        let bad_zone = unsafe { (*mount).num_subs } < p_info.subpart as u32
            || p_info.count == 0
            || p_info.number < 2
            || unsafe { *zone_sizes().add(p_info.subpart as usize) }
                < ((p_info.number.wrapping_add(p_info.count as u32)) << sector_scale);
        if bad_zone {
            unsafe {
                putchar(b'\n' as i32);
            }
            pfs_print_pwd();
            unsafe { printf(b" contains a bad zone.\0".as_ptr()) };
            if fsck_prompt_user_action(msg_remove_rest(), 1) != 0 {
                fsck_fill_inode(dirent_inode, block_clink, blocks, index, segdesg);
                break;
            }
            result = -EINVAL;
            break;
        }

        if new_index != 0 {
            let dir_inode = inode_of(dirent_inode);
            if is_dir_mode(unsafe { (*dir_inode).mode }) {
                let mut i: u32 = 0;
                let mut broke = false;
                while i < p_info.count as u32 && !broke {
                    let inode_start = p_info
                        .number
                        .wrapping_add(i)
                        << inode_scale;
                    let mut sector: u32 = 0;
                    while sector < (1u32 << inode_scale)
                        && inode_offset < unsafe { (*dir_inode).size } as u32
                    {
                        inode_offset = inode_offset.wrapping_add(PFS_META_SIZE as u32);
                        let child = pfs_cache_get_data(
                            mount,
                            p_info.subpart as u32,
                            inode_start.wrapping_add(sector),
                            CACHE_NOTHING as i32,
                            &mut result,
                        );
                        if !child.is_null() {
                            pfs_cache_free(child);
                        } else {
                            if result == -ENOMEM {
                                broke = true;
                                break;
                            }
                            unsafe { printf(b"could not read directory block.\n\0".as_ptr()) };
                            let is_dir_arg = if index == 1 && i == 0 {
                                if sector < 1 { 1 } else { 0 }
                            } else {
                                0
                            };
                            let r = pfs_init_dir_ent(
                                mount,
                                p_info.subpart,
                                inode_start.wrapping_add(sector),
                                unsafe { (*dir_inode).inode_block.number },
                                is_dir_arg,
                            );
                            if r < 0 {
                                result = r;
                                goto_end2 = true;
                                broke = true;
                                break;
                            }
                        }
                        sector += 1;
                    }
                    if broke {
                        break;
                    }
                    if unsafe { (*st()).verbosity } >= 10 {
                        unsafe { putchar(b'.' as i32) };
                    }
                    i += 1;
                }
                if broke {
                    break;
                }
            } else {
                let mut i: u32 = 0;
                let mut stop_err = false;
                while i < p_info.count as u32 {
                    let dev = unsafe { (*mount).block_dev };
                    let r = unsafe {
                        ((*dev).transfer)(
                            (*mount).fd,
                            io_buffer() as *mut c_void,
                            p_info.subpart as u32,
                            (p_info.number.wrapping_add(i)) << sector_scale,
                            1u32 << sector_scale,
                            IO_MODE_READ,
                        )
                    };
                    if r == 0 {
                        if unsafe { (*st()).verbosity } >= 10 {
                            unsafe { putchar(b'.' as i32) };
                        }
                        if unsafe { (*rt()).stop_flag } != 0 {
                            stop_err = true;
                            break;
                        }
                    } else {
                        unsafe { printf(b"could not read zone.\n\0".as_ptr()) };
                        if fsck_prompt_user_action(msg_remove_rest(), 1) != 0 {
                            fsck_fill_inode(
                                dirent_inode,
                                block_clink,
                                blocks,
                                index,
                                segdesg,
                            );
                        }
                        stop_err = true;
                        break;
                    }
                    i += 1;
                }
                if stop_err {
                    break;
                }
            }
        }

        let bitmap_result = fsck_check_file_bitmap(mount, &p_info);
        if bitmap_result >= 0 {
            result = fsck_check_zones(
                p_info
                    .number
                    .wrapping_add(unsafe { *zone_map().add(p_info.subpart as usize) }),
                p_info.count as u32,
            );
            if result > 0 {
                if fsck_prompt_user_action(msg_remove_rest(), 1) != 0 {
                    fsck_fill_inode(dirent_inode, block_clink, blocks, index, segdesg);
                }
                break;
            } else if result < 0 {
                goto_end2 = true;
                break;
            }
        } else {
            result = bitmap_result;
            goto_end2 = true;
            break;
        }

        unsafe { (*status_ptr()).inode_block_count += p_info.count as u32 };
        blocks = blocks.wrapping_add(p_info.count as u32);
        if unsafe { (*rt()).stop_flag } != 0 {
            break;
        }
        index += 1;
    }

    if result < 0 {
        unsafe { (*rt()).has_error = 1 };
    }
    let _ = goto_end2;
    if unsafe { (*st()).verbosity } >= 2 {
        unsafe { printf(b"\n\0".as_ptr()) };
    }
    pfs_cache_free(block_clink);
    result
}

/// `fsckFixDEntry`.
#[inline(never)]
fn fsck_fix_dentry(clink: *mut PfsCache, dentry: *mut PfsDentry) {
    let base = unsafe { (*clink).dentry() } as *mut u8;
    let mut d_entry_size = unsafe { (dentry as *const u8).offset_from(base) } as u32;
    if base > dentry as *mut u8 {
        d_entry_size = d_entry_size.wrapping_add(0x1FF);
    }
    d_entry_size = (d_entry_size >> 9) << 9;
    let mut p_new = unsafe { base.add(d_entry_size as usize) } as *mut PfsDentry;
    let mut p_prev: *mut PfsDentry = core::ptr::null_mut();
    let mut offset: u32 = 0;
    loop {
        let a_len = (unsafe { (*p_new).alen } & 0x0FFF) as u32;
        if p_new == dentry {
            if !p_prev.is_null() {
                unsafe {
                    (*p_prev).alen = ((*p_prev).alen & FIO_S_IFMT)
                        | (((*p_prev).alen & 0x0FFF) + a_len as u16);
                }
            } else {
                unsafe {
                    (*p_new).inode = 0;
                    (*p_new).plen = 0;
                }
            }
            unsafe { (*clink).flags |= CACHE_DIRTY };
            break;
        }
        offset = offset.wrapping_add(a_len);
        if offset >= core::mem::size_of::<PfsDentry>() as u32 {
            break;
        }
        p_prev = p_new;
        p_new = unsafe { (p_new as *mut u8).add(a_len as usize) } as *mut PfsDentry;
    }
}

/// `fsckCheckSelfEntry`.
#[inline(never)]
fn fsck_check_self_entry(
    self_inode: *mut PfsCache,
    self_dentry_clink: *mut PfsCache,
    dentry: *mut PfsDentry,
) {
    let inode = inode_of(self_inode);
    if unsafe { (*self_inode).sub } != unsafe { (*dentry).sub } as u32
        || unsafe { (*inode).inode_block.number } != unsafe { (*dentry).inode }
    {
        unsafe { printf(b"'.' point not itself.\n\0".as_ptr()) };
        if fsck_prompt_user_action(b" Fix\0".as_ptr(), 1) != 0 {
            unsafe {
                (*dentry).sub = (*inode).inode_block.subpart as u8;
                (*dentry).inode = (*inode).inode_block.number;
                (*self_dentry_clink).flags |= CACHE_DIRTY;
            }
        }
    }
}

/// `fsckCheckParentEntry`.
#[inline(never)]
fn fsck_check_parent_entry(
    parent_inode: *mut PfsCache,
    self_dentry_clink: *mut PfsCache,
    dentry: *mut PfsDentry,
) {
    let inode = inode_of(parent_inode);
    if unsafe { (*parent_inode).sub } != unsafe { (*dentry).sub } as u32
        || unsafe { (*inode).inode_block.number } != unsafe { (*dentry).inode }
    {
        unsafe { printf(b"'..' point not parent.\n\0".as_ptr()) };
        if fsck_prompt_user_action(b" Fix\0".as_ptr(), 1) != 0 {
            unsafe {
                (*dentry).sub = (*inode).inode_block.subpart as u8;
                (*dentry).inode = (*inode).inode_block.number;
                (*self_dentry_clink).flags |= CACHE_DIRTY;
            }
        }
    }
}

/// `fsckCheckFile`.
#[inline(never)]
fn fsck_check_file(
    file_inode_clink: *mut PfsCache,
    file_inode_data: *mut PfsCache,
    dentry: *mut PfsDentry,
) {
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
            pfs_print_pwd();
            if unsafe { (*dentry).alen } & FIO_S_IFMT == FIO_S_IFDIR {
                unsafe { printf(b": \0".as_ptr()) };
            }
        }
        if unsafe { (*dentry).alen } & FIO_S_IFMT == FIO_S_IFREG {
            let mount = unsafe { (*file_inode_data).mount };
            let dev = unsafe { (*mount).block_dev };
            let sector = (unsafe { (*file_inode_data).block } + 1) << PFS_BLOCK_SCALE;
            let r = unsafe {
                ((*dev).transfer)(
                    (*mount).fd,
                    io_buffer() as *mut c_void,
                    unsafe { (*file_inode_data).sub },
                    sector,
                    1 << PFS_BLOCK_SCALE,
                    IO_MODE_READ,
                )
            };
            if r != 0 {
                unsafe { printf(b"could not read extended attribute.\n\0".as_ptr()) };
                if fsck_prompt_user_action(b" initialize attribute\0".as_ptr(), 1) != 0 {
                    let buf = io_buffer();
                    unsafe {
                        core::ptr::write_bytes(buf, 0, 1024);
                        let ae = buf as *mut prussia_iop_libpfs::PfsAEntry;
                        core::ptr::addr_of_mut!((*ae).alen).write(1024);
                        let wr = ((*dev).transfer)(
                            (*mount).fd,
                            buf as *mut c_void,
                            (*file_inode_data).sub,
                            sector,
                            1 << PFS_BLOCK_SCALE,
                            IO_MODE_WRITE,
                        );
                        if wr != 0 {
                            (*rt()).has_error = 1;
                        }
                    }
                } else {
                    unsafe { (*rt()).has_error = 1 };
                }
            }
        }
        let _ = fsck_check_direntry_inode(file_inode_data);
        if unsafe { (*dentry).alen } & FIO_S_IFMT == FIO_S_IFDIR {
            unsafe { (*status_ptr()).directories += 1 };
            fsck_check_files(file_inode_clink, file_inode_data);
        } else {
            unsafe { (*status_ptr()).files += 1 };
        }
        unsafe { (*status_ptr()).pwd_level -= 1 };
    } else {
        unsafe { printf(b"error: exceed max directory depth.\n\0".as_ptr()) };
        unsafe { (*rt()).has_error = 1 };
    }
}

/// `fsckCheckFiles`.
#[inline(never)]
fn fsck_check_files(parent_inode: *mut PfsCache, inode_clink: *mut PfsCache) {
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
        unsafe { (*rt()).has_error = 1 };
        return;
    }
    let mut p_dentry = unsafe { (*dentry_clink).dentry() };
    let inode_size = unsafe { (*inode_of(inode_clink)).size } as u32;
    let number_data = unsafe { (*inode_of(inode_clink)).number_data };
    let mut end_now = false;

    while inode_offset < inode_size && !end_now {
        let chunk_end = unsafe { (*dentry_clink).data.add(1024) };
        if p_dentry as *mut u8 >= chunk_end {
            pfs_cache_free(dentry_clink);
            let synced = pfs_inode_sync(&mut block_pos, 1024, number_data);
            if synced != 0 {
                unsafe { (*rt()).has_error = 1 };
                end_now = true;
                break;
            }
            dentry_clink = pfs_get_dentries_chunk(&mut block_pos, &mut result);
            if dentry_clink.is_null() {
                unsafe { (*rt()).has_error = 1 };
                end_now = true;
                break;
            }
            p_dentry = unsafe { (*dentry_clink).dentry() };
        }

        let sector_end = unsafe { (p_dentry as *mut u8).add(512) };
        let mut d_entry_size: u32;
        while (p_dentry as *mut u8) < sector_end {
            if unsafe { (*rt()).stop_flag } != 0 {
                end_now = true;
                break;
            }
            d_entry_size = (unsafe { (*p_dentry).alen } & 0x0FFF) as u32;

            if d_entry_size & 3 != 0 {
                d_entry_size = unsafe { sector_end.offset_from(p_dentry as *const u8) } as u32;
                unsafe { printf(b"directory entry is not aligned.\n\0".as_ptr()) };
                if fsck_prompt_user_action(b" Fix\0".as_ptr(), 1) != 0 {
                    unsafe {
                        (*p_dentry).alen =
                            ((*p_dentry).alen & 0xF000) | d_entry_size as u16;
                        (*dentry_clink).flags |= CACHE_DIRTY;
                    }
                }
            }

            let need = (unsafe { (*p_dentry).plen } as u32 + 11) & !3;
            if d_entry_size < need {
                d_entry_size = unsafe { sector_end.offset_from(p_dentry as *const u8) } as u32;
                unsafe { printf(b"directory entry is too small.\n\0".as_ptr()) };
                if fsck_prompt_user_action(b" Fix\0".as_ptr(), 1) != 0 {
                    if need < d_entry_size {
                        unsafe {
                            (*p_dentry).alen =
                                ((*p_dentry).alen & 0xF000) | d_entry_size as u16;
                            (*dentry_clink).flags |= CACHE_DIRTY;
                        }
                    } else {
                        fsck_fix_dentry(dentry_clink, p_dentry);
                        unsafe { (*p_dentry).inode = 0 };
                    }
                } else {
                    unsafe { (*p_dentry).inode = 0 };
                }
            }

            if sector_end < unsafe { (p_dentry as *mut u8).add(d_entry_size as usize) } {
                d_entry_size = unsafe { sector_end.offset_from(p_dentry as *const u8) } as u32;
                unsafe { printf(b"directory entry is too long.\n\0".as_ptr()) };
                if fsck_prompt_user_action(b" Fix\0".as_ptr(), 1) != 0 {
                    fsck_fix_dentry(dentry_clink, p_dentry);
                }
                unsafe { (*p_dentry).inode = 0 };
            }

            if unsafe { (*p_dentry).inode } != 0 {
                let p_len = unsafe { (*p_dentry).plen };
                if p_len == 1 && unsafe { (*p_dentry).path[0] } == b'.' {
                    fsck_check_self_entry(inode_clink, dentry_clink, p_dentry);
                } else if p_len == 2 && unsafe { (*p_dentry).path[0] } == b'.' {
                    fsck_check_parent_entry(parent_inode, dentry_clink, p_dentry);
                } else {
                    let mount = unsafe { (*inode_clink).mount };
                    let mut res: i32 = 0;
                    let file_clink = pfs_inode_get_data(
                        mount,
                        unsafe { (*p_dentry).sub } as u32,
                        unsafe { (*p_dentry).inode },
                        &mut res,
                    );
                    if !file_clink.is_null() {
                        fsck_check_file(inode_clink, file_clink, p_dentry);
                        pfs_cache_free(file_clink);
                    } else if res == -EIO {
                        // "%.*s" via a bounded copy (name is not
                        // NUL-terminated in the dentry).
                        let mut name_buf = [0u8; 256];
                        let copy_n = (p_len as usize).min(255);
                        unsafe {
                            core::ptr::copy_nonoverlapping(
                                (*p_dentry).path.as_ptr(),
                                name_buf.as_mut_ptr(),
                                copy_n,
                            );
                            printf(
                                b" contains an unreadable file '%s'.\n\0".as_ptr(),
                                name_buf.as_ptr(),
                            );
                        }
                        if fsck_prompt_user_action(b" Remove\0".as_ptr(), 1) != 0 {
                            fsck_fix_dentry(dentry_clink, p_dentry);
                        }
                    } else {
                        unsafe { (*rt()).has_error = 1 };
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
}

/// `fsckCompareBitmap`.
#[inline(never)]
fn fsck_compare_bitmap(mount: *mut PfsMount) {
    let num_subs = unsafe { (*mount).num_subs };
    let sector_scale = unsafe { (*mount).sector_scale };
    let zsize = unsafe { (*mount).zsize };
    let mut i = 0u32;
    while i < num_subs + 1 {
        let raw_size = unsafe { *zone_sizes().add(i as usize) } >> sector_scale;
        let num_zones = raw_size / (zsize << 3);
        let unaligned = raw_size % (zsize << 3);
        let mut zone = 0u32;
        while (unaligned == 0 && zone < num_zones)
            || (unaligned != 0 && zone < num_zones + 1)
        {
            let length = if zone == num_zones {
                unaligned
            } else {
                zsize << 3
            };
            let mut has_update = false;
            let start_offset = unsafe { *zone_map().add(i as usize) }
                .wrapping_add(zone.wrapping_mul(zsize << 3));
            let p_bitmap = pfs_get_bitmap_entry(start_offset);
            let zone_start_offset = if i == 0 {
                (0x2000u32 >> sector_scale).wrapping_add(1)
            } else {
                1
            };
            let dev = unsafe { (*mount).block_dev };
            let rd = unsafe {
                ((*dev).transfer)(
                    (*mount).fd,
                    io_buffer() as *mut c_void,
                    i,
                    (zone_start_offset.wrapping_add(zone)) << sector_scale,
                    1 << sector_scale,
                    IO_MODE_READ,
                )
            };
            if rd < 0 {
                break;
            }
            let raw_words = io_buffer() as *mut u32;
            let word_count = (length >> 3) as usize;
            let mut k = 0usize;
            while k < word_count {
                let raw_word = unsafe { *raw_words.add(k) };
                let computed = if p_bitmap.is_null() {
                    0
                } else {
                    unsafe { *p_bitmap.add(k) }
                };
                if raw_word != computed {
                    unsafe {
                        printf(
                            b"bitmap unmatch %08lx, %08lx\n\0".as_ptr(),
                            raw_word as i32,
                            computed as i32,
                        )
                    };
                    if fsck_prompt_user_action2(b" Replace\0".as_ptr(), 1) != 0 {
                        unsafe { *raw_words.add(k) = computed };
                        has_update = true;
                    }
                }
                k += 1;
            }
            if has_update {
                unsafe {
                    ((*dev).transfer)(
                        (*mount).fd,
                        io_buffer() as *mut c_void,
                        i,
                        (zone_start_offset.wrapping_add(zone)) << sector_scale,
                        1 << sector_scale,
                        IO_MODE_WRITE,
                    );
                }
            }
            zone += 1;
        }
        i += 1;
    }
}

/// `FsckThread`.
#[inline(never)]
extern "C" fn fsck_thread(arg: *mut c_void) {
    let mount = arg as *mut PfsMount;
    let superblock = io_buffer() as *mut PfsSuperBlock;
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(b"Check Extended attribute...\n\0".as_ptr()) };
    }
    if fsck_check_extended_attribute(mount) < 0 {
        unsafe { printf(msg_cannot_continue()) };
        unsafe { SetEventFlag((*st()).ef_id, 1) };
        return;
    }
    if unsafe { (*st()).verbosity } > 0 {
        unsafe {
            printf(msg_done());
            printf(b"Check Root Directory...\n\0".as_ptr());
        }
    }
    let clink = check_root_directory(mount);
    if clink.is_null() {
        unsafe { printf(msg_cannot_continue()) };
        unsafe { SetEventFlag((*st()).ef_id, 1) };
        return;
    }
    unsafe { (*status_ptr()).directories += 1 };
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(msg_done()) };
    }
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(b"Check all files...\n\0".as_ptr()) };
    }
    fsck_check_files(clink, clink);
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(msg_done()) };
    }
    pfs_cache_flush_all_dirty(mount);
    pfs_cache_free(clink);

    if unsafe { (*rt()).has_error } == 0 {
        if unsafe { (*rt()).stop_flag } == 0 {
            if unsafe { (*st()).verbosity } > 0 {
                unsafe { printf(b"Compare bitmap...\n\0".as_ptr()) };
            }
            fsck_compare_bitmap(mount);
            if unsafe { (*st()).verbosity } > 0 {
                unsafe { printf(msg_done()) };
            }
        }
        if unsafe { (*rt()).has_error } == 0 && unsafe { (*rt()).stop_flag } == 0 {
            let dev = unsafe { (*mount).block_dev };
            let fd = unsafe { (*mount).fd };
            let rd = unsafe {
                ((*dev).transfer)(fd, superblock as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_READ)
            };
            if rd == 0 && unsafe { (*superblock).pfs_fsck_stat } & FSCK_STAT_WRITE_ERROR != 0 {
                unsafe {
                    (*superblock).pfs_fsck_stat &= !FSCK_STAT_WRITE_ERROR;
                    ((*dev).transfer)(fd, superblock as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_WRITE);
                }
            }
            unsafe {
                prussia_iop_rt::imports::iomanX_ioctl2(
                    fd,
                    HIOCGETPARTERROR,
                    core::ptr::null_mut(),
                    0,
                    core::ptr::null_mut(),
                    0,
                );
            }
        }
    }
    if unsafe { (*status_ptr()).fixed_error_count } != 0 {
        let dev = unsafe { (*mount).block_dev };
        let fd = unsafe { (*mount).fd };
        let rd = unsafe {
            ((*dev).transfer)(fd, superblock as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_READ)
        };
        if rd == 0 {
            unsafe {
                (*superblock).pfs_fsck_stat |= FSCK_STAT_ERRORS_FIXED;
                ((*dev).transfer)(fd, superblock as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_WRITE);
            }
        }
    }
    let dev = unsafe { (*mount).block_dev };
    unsafe { ((*dev).flush_cache)((*mount).fd) };
    unsafe { SetEventFlag((*st()).ef_id, 1) };
}

/// `CheckRootDirectory`.
#[inline(never)]
fn check_root_directory(mount: *mut PfsMount) -> *mut PfsCache {
    let mut result: i32 = 0;
    let clink = pfs_inode_get_data(
        mount,
        unsafe { (*mount).root_dir.subpart } as u32,
        unsafe { (*mount).root_dir.number },
        &mut result,
    );
    if clink.is_null() {
        return core::ptr::null_mut();
    }
    if unsafe { (*st()).verbosity } >= 2 {
        unsafe { printf(b"/: \0".as_ptr()) };
    }
    if fsck_check_direntry_inode(clink) == 0 {
        clink
    } else {
        pfs_cache_free(clink);
        core::ptr::null_mut()
    }
}

/// `fsckCheckBitmap`.
#[inline(never)]
fn fsck_check_bitmap(mount: *mut PfsMount, buffer: *mut u8) -> i32 {
    let num_subs = unsafe { (*mount).num_subs };
    let sector_scale = unsafe { (*mount).sector_scale };
    let mut result: i32 = 0;
    let mut i = 0u32;
    while i < num_subs + 1 {
        let zone_size_i = unsafe { *zone_sizes().add(i as usize) };
        let count_blocks = pfs_get_bitmap_size_blocks(sector_scale, zone_size_i);
        let mut block = 0u32;
        while block < count_blocks {
            let mut bitmap_start = block.wrapping_add(1);
            if i == 0 {
                bitmap_start = bitmap_start.wrapping_add(0x2000 >> sector_scale);
            }
            let dev = unsafe { (*mount).block_dev };
            let fd = unsafe { (*mount).fd };
            result = unsafe {
                ((*dev).transfer)(
                    fd,
                    buffer as *mut c_void,
                    i,
                    bitmap_start << sector_scale,
                    1 << sector_scale,
                    IO_MODE_READ,
                )
            };
            if result < 0 {
                unsafe { printf(b"cannot read bitmap\n\0".as_ptr()) };
                if fsck_prompt_user_action(b" Overwrite\0".as_ptr(), 1) == 0 {
                    return result;
                }
                let mut sector = 0u32;
                result = 0;
                while sector < (1u32 << sector_scale) {
                    let s = (bitmap_start << sector_scale).wrapping_add(sector);
                    let rr = unsafe {
                        ((*dev).transfer)(fd, buffer as *mut c_void, i, s, 1, IO_MODE_READ)
                    };
                    if rr < 0 {
                        unsafe { core::ptr::write_bytes(buffer, 0xFF, 512) };
                        result = unsafe {
                            ((*dev).transfer)(fd, buffer as *mut c_void, i, s, 1, IO_MODE_WRITE)
                        };
                        if result < 0 {
                            unsafe { printf(b"error: overwrite bitmap failed.\n\0".as_ptr()) };
                            return result;
                        }
                    }
                    sector += 1;
                }
            }
            block += 1;
        }
        i += 1;
    }
    result
}

/// `CheckSuperBlock`.
#[inline(never)]
fn check_super_block(mount: *mut PfsMount) -> i32 {
    let superblock = io_buffer() as *mut PfsSuperBlock;
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    unsafe { (*mount).num_subs = ((*dev).get_sub_number)(fd) };
    let mut result = unsafe {
        ((*dev).transfer)(fd, superblock as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_READ)
    };
    if result < 0 || unsafe { (*superblock).magic } != PFS_SUPER_MAGIC {
        unsafe { printf(b"Read super block failed, try another.\n\0".as_ptr()) };
        let rb = unsafe {
            ((*dev).transfer)(
                fd,
                io_buffer() as *mut c_void,
                0,
                PFS_SUPER_BACKUP_SECTOR,
                1,
                IO_MODE_READ,
            )
        };
        if rb != 0 {
            unsafe { printf(msg_no_superblock()) };
            return -EIO;
        }
        result = if unsafe { (*superblock).magic } == PFS_SUPER_MAGIC {
            0
        } else {
            -EIO
        };
        if result != 0 {
            unsafe { printf(msg_no_superblock()) };
            return -EIO;
        }
        if fsck_prompt_user_action(b" Overwrite super block\0".as_ptr(), 1) == 0 {
            return -EIO;
        }
        result = unsafe {
            ((*dev).transfer)(fd, io_buffer() as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_WRITE)
        };
        if result < 0 {
            unsafe { printf(b"error: overwrite failed.\n\0".as_ptr()) };
            return result;
        }
    }

    if unsafe { (*superblock).version } > PFS_FORMAT_VERSION {
        unsafe { printf(b"error: unknown version.\n\0".as_ptr()) };
        return -EINVAL;
    }
    let zone_size = unsafe { (*superblock).zone_size };
    if zone_size & zone_size.wrapping_sub(1) != 0 || zone_size < 0x800 || zone_size > 0x20000 {
        unsafe { printf(b"error: invalid zone size.\n\0".as_ptr()) };
        return -EINVAL;
    }
    if unsafe { (*mount).num_subs } < unsafe { (*superblock).num_subs } {
        unsafe { printf(b"filesystem larger than partition size.\n\0".as_ptr()) };
        if fsck_prompt_user_action(b" Fix size\0".as_ptr(), 1) == 0 {
            return -EINVAL;
        }
        unsafe { (*superblock).num_subs = (*mount).num_subs };
        result = unsafe {
            ((*dev).transfer)(fd, io_buffer() as *mut c_void, 0, PFS_SUPER_SECTOR, 1, IO_MODE_WRITE)
        };
        if result < 0 {
            unsafe { printf(b"error: could not fix the filesystem size.\n\0".as_ptr()) };
            return result;
        }
    }

    unsafe {
        (*mount).zsize = (*superblock).zone_size;
        (*mount).sector_scale = pfs_get_scale((*superblock).zone_size, 512);
        (*mount).inode_scale = pfs_get_scale((*superblock).zone_size, 1024);
        (*mount).root_dir = (*superblock).root;
        (*mount).log = (*superblock).log;
        (*mount).current_dir = (*superblock).root;
        (*mount).total_zones = 0;
    }
    if unsafe { (*st()).verbosity } != 0 {
        unsafe { printf(b"\tlog check...\n\0".as_ptr()) };
    }
    result = pfs_journal_restore(mount);
    if result < 0 {
        return result;
    }

    unsafe {
        core::ptr::write_bytes(zone_sizes(), 0, NUM_ZONE_ARRAYS);
        core::ptr::write_bytes(zone_map(), 0, NUM_ZONE_ARRAYS);
    }
    let num_subs = unsafe { (*mount).num_subs };
    let mut i = 0u32;
    while i < num_subs + 1 {
        let size_i = unsafe { ((*dev).get_size)(fd, i) };
        unsafe {
            *zone_sizes().add(i as usize) = size_i;
            if i != 0 {
                let prev_size = *zone_sizes().add((i - 1) as usize);
                let prev_map = *zone_map().add((i - 1) as usize);
                *zone_map().add(i as usize) =
                    (prev_size >> (*mount).sector_scale).wrapping_add(prev_map);
            }
        }
        i += 1;
    }

    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(b"\tCheck Bitmaps...\n\0".as_ptr()) };
    }
    result = fsck_check_bitmap(mount, io_buffer());
    if result >= 0 {
        if unsafe { (*st()).verbosity } > 0 {
            unsafe { printf(b"\tdone.\n\0".as_ptr()) };
        }
        let mut i = 0u32;
        while i < num_subs + 1 {
            let free_now = pfs_bitmap_calc_free_zones(mount, i as i32);
            unsafe {
                (*mount).total_zones += (*zone_sizes().add(i as usize)) >> (*mount).sector_scale;
                (*mount).free_zone[i as usize] = free_now as u32;
                (*mount).zfree += free_now as u32;
            }
            i += 1;
        }
        if unsafe { (*st()).verbosity } > 0 {
            unsafe {
                printf(
                    b"zonesz %ld, %ld zones, %ld free.\n\0".as_ptr(),
                    (*mount).zsize as i32,
                    (*mount).total_zones as i32,
                    (*mount).zfree as i32,
                )
            };
        }
    }
    result
}

/// `FsckOpen`.
#[inline(never)]
extern "C" fn fsck_open(file: *mut IopFile, name: *const u8, _flags: i32, mode: i32) -> i32 {
    unsafe {
        (*st()).write_enabled = mode & FSCK_MODE_WRITE;
        (*st()).auto_mode = mode & FSCK_MODE_AUTO;
        (*st()).verbosity = (mode & 0xF0) >> 4;
    }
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
    let result = unsafe { iomanX_getstat(name, &mut stat_data) };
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
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(b"Check Super Block...\n\0".as_ptr()) };
    }
    let mut result = check_super_block(mount);
    if result < 0 {
        unsafe { (*mount).fd = 0 };
        unsafe { printf(b"error: cannot continue.\n\0".as_ptr()) };
        return result;
    }
    if unsafe { (*st()).verbosity } > 0 {
        unsafe { printf(msg_done()) };
    }
    result = pfs_bitmap_part_init(unsafe { (*mount).total_zones });
    if result >= 0 {
        unsafe {
            *rt() = FsckRuntime::default();
            (*status_ptr()).zone_used =
                (*mount).total_zones.wrapping_sub((*mount).zfree);
        }
        let num_subs = unsafe { (*mount).num_subs };
        let sector_scale = unsafe { (*mount).sector_scale };
        let mut i = 0u32;
        loop {
            let mut count = pfs_get_bitmap_size_blocks(
                sector_scale,
                unsafe { *zone_sizes().add(i as usize) },
            )
            .wrapping_add(1);
            if i == 0 {
                count = count
                    .wrapping_add(0x2000 >> sector_scale)
                    .wrapping_add(unsafe { (*mount).log.count } as u32);
            }
            let zr = fsck_check_zones(unsafe { *zone_map().add(i as usize) }, count);
            unsafe { (*status_ptr()).inode_block_count += count };
            if zr < 0 {
                break;
            }
            i += 1;
            if i >= num_subs + 1 {
                break;
            }
        }
        unsafe { (*file).privdata = mount as *mut c_void };
        result = 0;
    } else {
        unsafe { (*mount).fd = 0 };
    }
    result
}

/// `FsckClose`.
#[inline(never)]
extern "C" fn fsck_close(file: *mut IopFile) -> i32 {
    let mount = unsafe { (*file).privdata } as *mut PfsMount;
    if mount.is_null() {
        return 0;
    }
    unsafe {
        iomanX_close((*mount).fd);
    }
    pfs_cache_close(mount);
    unsafe { core::ptr::write_bytes(mount, 0, 1) };
    0
}

/// `fsckGetEstimatedTime`.
#[inline(never)]
fn fsck_get_estimated_time(mount: *mut PfsMount, result_out: *mut i32) -> i32 {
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

/// `FsckIoctl2`.
#[inline(never)]
extern "C" fn fsck_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    _arg: *mut c_void,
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
    let mount = unsafe { (*file).privdata } as *mut PfsMount;
    match cmd {
        GET_ESTIMATE => {
            if buf.is_null() || mount.is_null() {
                return -EINVAL;
            }
            fsck_get_estimated_time(mount, buf as *mut i32)
        }
        START => unsafe { StartThread((*st()).thread_id, mount as *mut c_void) },
        WAIT => {
            let mut bits: u32 = 0;
            unsafe {
                WaitEventFlag((*st()).ef_id, 1, WEF_OR | WEF_CLEAR, &mut bits as *mut u32)
            }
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
            unsafe {
                core::ptr::copy_nonoverlapping(
                    status_ptr(),
                    buf as *mut FsckStatus,
                    1,
                )
            };
            0
        }
        STOP => {
            unsafe { (*rt()).stop_flag = 1 };
            0
        }
        _ => 0,
    }
}

extern "C" fn fsck_ret0(_d: *mut IopDevice) -> i32 {
    0
}
extern "C" fn fsck_ret0_file(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn fsck_ret0_read(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
    0
}
extern "C" fn fsck_ret0_write(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
    0
}
extern "C" fn fsck_ret0_lseek(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
    0
}
extern "C" fn fsck_ret0_ioctl(_f: *mut IopFile, _c: i32, _p: *mut c_void) -> i32 {
    0
}
extern "C" fn fsck_ret0_str(_f: *mut IopFile, _n: *const u8) -> i32 {
    0
}
extern "C" fn fsck_ret0_mkdir(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
    0
}
extern "C" fn fsck_ret0_dread(_f: *mut IopFile, _b: *mut prussia_iop_kernel::ioman::IoxDirent) -> i32 {
    0
}
extern "C" fn fsck_ret0_getstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoxStat) -> i32 {
    0
}
extern "C" fn fsck_ret0_chstat(
    _f: *mut IopFile,
    _n: *const u8,
    _s: *mut IoxStat,
    _m: u32,
) -> i32 {
    0
}
extern "C" fn fsck_ret0_rename(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    0
}
extern "C" fn fsck_ret0_sync(_f: *mut IopFile, _d: *const u8, _flag: i32) -> i32 {
    0
}
extern "C" fn fsck_ret0_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _bd: *const u8,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    0
}
extern "C" fn fsck_ret0_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _len: i32,
) -> i32 {
    0
}
extern "C" fn fsck_ret0_lseek64(_f: *mut IopFile, _o: i64, _w: i32) -> i64 {
    0
}
extern "C" fn fsck_ret0_readlink(
    _f: *mut IopFile,
    _p: *const u8,
    _b: *mut u8,
    _l: u32,
) -> i32 {
    0
}
extern "C" fn fsck_ret0_ioctl2(
    _f: *mut IopFile,
    _c: i32,
    _a: *mut c_void,
    _al: u32,
    _b: *mut c_void,
    _bl: u32,
) -> i32 {
    0
}
extern "C" fn fsck_ret0_devctl(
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

static FSCK_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: fsck_ret0,
    deinit: fsck_ret0,
    format: fsck_ret0_format,
    open: fsck_open,
    close: fsck_close,
    read: fsck_ret0_read,
    write: fsck_ret0_write,
    lseek: fsck_ret0_lseek,
    ioctl: fsck_ret0_ioctl,
    remove: fsck_ret0_str,
    mkdir: fsck_ret0_mkdir,
    rmdir: fsck_ret0_str,
    dopen: fsck_ret0_str,
    dclose: fsck_ret0_file,
    dread: fsck_ret0_dread,
    getstat: fsck_ret0_getstat,
    chstat: fsck_ret0_chstat,
    rename: fsck_ret0_rename,
    chdir: fsck_ret0_str,
    sync: fsck_ret0_sync,
    mount: fsck_ret0_mount,
    umount: fsck_ret0_str,
    lseek64: fsck_ret0_lseek64,
    devctl: fsck_ret0_devctl,
    symlink: fsck_ret0_rename,
    readlink: fsck_ret0_readlink,
    ioctl2: fsck_ioctl2,
};

static mut FSCK_DEVICE: IopDevice = IopDevice {
    name: b"fsck\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"FSCK\0".as_ptr(),
    ops: core::ptr::addr_of!(FSCK_OPS) as *const IopDeviceOpsX as *const IopDeviceOps,
};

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

/// Module entry (upstream `_start`): `fsck [-n <num>]`.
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
    if bitmap_fsck::pfs_bitmap_init() < 0 {
        unsafe { printf(b"error: bitmap initialization failed.\n\0".as_ptr()) };
        return MODULE_NO_RESIDENT_END;
    }
    match EventFlag::create(EventFlagConfig::multi()) {
        Ok(ef) => {
            unsafe { (*st()).ef_id = ef.id() };
            core::mem::forget(ef);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    match Thread::spawn_with_stack(fsck_thread, 0x7b, 0x2080) {
        Ok(th) => {
            unsafe { (*st()).thread_id = th.id() };
            core::mem::forget(th);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }

    let _ = unsafe { DelDrv(b"fsck\0".as_ptr()) };
    if unsafe { AddDrv(core::ptr::addr_of!(FSCK_DEVICE) as *const c_void) } == 0 {
        unsafe { printf(b"version %04x driver start.\n\0".as_ptr(), 0x0104i32) };
        return MODULE_RESIDENT_END;
    }
    MODULE_NO_RESIDENT_END
}
