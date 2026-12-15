//! `cdfs_driver` IOP module (ps2sdk `iop/cdvd/cdfs` port, v2.2):
//! the `cdfs:` IOMAN filesystem driver — a self-contained
//! ISO9660/Joliet reader over `cdvdman` sector reads, with a
//! single-directory cache (32-sector window), disk-change
//! detection via `sceCdTrayReq(SCECdTrayCheck)`, and the DVD-Video
//! 2064-byte-sector path. Faithful transliteration of `main.c` +
//! `cdfs_iop.c`; only the `DPRINTF` debug prints are dropped.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o cdfs.irx
//! target/iop/release/prussia_iop_cdfs`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, AllocSysMemory, DelDrv, FreeSysMemory};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS};
use prussia_iop_rt::imports::{
    sceCdDiskReady, sceCdGetDiskType, sceCdGetError, sceCdInit, sceCdRead, sceCdReadDVDV, sceCdSync,
    sceCdTrayReq,
    CdRMode,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("cdfs_driver", 2, 2);

/// Max entries cached per open directory.
const MAX_FILES_PER_FOLDER: usize = 256;
/// Max open files.
const MAX_FILES_OPENED: usize = 4;
/// Max open folders.
const MAX_FOLDERS_OPENED: usize = 4;
/// Max bytes per `fio_read` call.
const MAX_BYTES_READ: i32 = 16384;
/// Directory cache window in sectors.
const MAX_DIR_CACHE_SECTORS: u32 = 32;

/// `CDFS_FILEPROPERTY_DIR`.
const PROP_DIR: u8 = 0x02;
/// `FIO_SO_IFREG` (iox_stat.h).
const FIO_SO_IFREG: u32 = 0x0010;
/// `FIO_SO_IFDIR`.
const FIO_SO_IFDIR: u32 = 0x0020;

/// errno values (ps2sdk `errno.h`).
const EPERM: i32 = 1;
/// ENOENT.
const ENOENT: i32 = 2;
/// ESRCH.
const ESRCH: i32 = 3;
/// EIO.
const EIO: i32 = 5;

/// `CHANGED_TOC` index.
const CHANGED_TOC: usize = 0;
/// `CHANGED_FIO` index.
const CHANGED_FIO: usize = 1;
/// `CHANGED_MAX`.
const CHANGED_MAX: usize = 2;

/// `struct TocEntry` (cdfs_iop.h): the export format.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct TocEntry {
    /// File LBA.
    pub file_lba: u32,
    /// File size.
    pub file_size: u32,
    /// File properties (bit 0x02 = directory).
    pub file_properties: u8,
    /// Raw 7-byte ISO date + reserved (upstream copies 8 into stat).
    pub date_stamp: [u8; 8],
    /// File name.
    pub filename: [u8; 129],
}

/// One open file (`struct fdtable`).
struct FdTable {
    used: bool,
    file_size: i32,
    lba: i32,
    file_pos: i32,
}

/// One open directory (`struct fodtable`).
struct FodTable {
    used: bool,
    files: i32,
    files_index: i32,
    entries: [TocEntry; MAX_FILES_PER_FOLDER],
}

impl FodTable {
    const fn new() -> Self {
        Self {
            used: false,
            files: 0,
            files_index: 0,
            entries: [TocEntry {
                file_lba: 0,
                file_size: 0,
                file_properties: 0,
                date_stamp: [0; 8],
                filename: [0; 129],
            }; MAX_FILES_PER_FOLDER],
        }
    }
}

/// Directory cache state (`struct CacheInfoDir`).
struct CacheInfo {
    pathname: [u8; 1024],
    valid: bool,
    path_depth: u32,
    sector_start: u32,
    sector_num: u32,
    cache_offset: u32,
    cache_size: u32,
    cache: *mut u8,
}

struct Inner {
    fd_table: [FdTable; MAX_FILES_OPENED],
    fod_table: [FodTable; MAX_FOLDERS_OPENED],
    lastsector: i32,
    last_bk: i32,
    cache: CacheInfo,
    fs_type: u8,
    root_lba: u32,
    root_size: u32,
    read_mode: CdRMode,
    dvdv_buffer: [u8; 2064],
    read_buf: [u8; 9 * 2048],
    changed_magic: i32,
    changed_magic_last: [i32; CHANGED_MAX],
    work_toc: TocEntry,
    dirname_buf: [u8; 1024],
    pathcopy: [u8; 1025],
    pathname_buf: [u8; 1025],
    filename_buf: [u8; 129],
}

static mut DATA: Inner = Inner {
    fd_table: [
        FdTable {
            used: false,
            file_size: 0,
            lba: 0,
            file_pos: 0,
        },
        FdTable {
            used: false,
            file_size: 0,
            lba: 0,
            file_pos: 0,
        },
        FdTable {
            used: false,
            file_size: 0,
            lba: 0,
            file_pos: 0,
        },
        FdTable {
            used: false,
            file_size: 0,
            lba: 0,
            file_pos: 0,
        },
    ],
    fod_table: [FodTable::new(), FodTable::new(), FodTable::new(), FodTable::new()],
    lastsector: -1,
    last_bk: 0,
    cache: CacheInfo {
        pathname: [0; 1024],
        valid: false,
        path_depth: 0,
        sector_start: 0,
        sector_num: 0,
        cache_offset: 0,
        cache_size: 0,
        cache: core::ptr::null_mut(),
    },
    fs_type: 0,
    root_lba: 0,
    root_size: 0,
    read_mode: CdRMode {
        trycount: 0,
        spindlctrl: 0,
        datapattern: 0,
        pad: 0,
    },
    dvdv_buffer: [0; 2064],
    read_buf: [0; 9 * 2048],
    changed_magic: 0,
    changed_magic_last: [-1; CHANGED_MAX],
    work_toc: TocEntry {
        file_lba: 0,
        file_size: 0,
        file_properties: 0,
        date_stamp: [0; 8],
        filename: [0; 129],
    },
    dirname_buf: [0; 1024],
    pathcopy: [0; 1025],
    pathname_buf: [0; 1025],
    filename_buf: [0; 129],
};

fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn nz32(v: i32) -> i32 {
    if v == 0 {
        1
    } else {
        v
    }
}

#[inline(always)]
fn rd_le16(p: *const u8) -> u16 {
    unsafe { (*p as u16) | ((*p.add(1) as u16) << 8) }
}
#[inline(always)]
fn rd_le32(p: *const u8) -> u32 {
    unsafe {
        (*p as u32)
            | ((*p.add(1) as u32) << 8)
            | ((*p.add(2) as u32) << 16)
            | ((*p.add(3) as u32) << 24)
    }
}

fn is_valid_disc() -> bool {
    matches!(
        unsafe { sceCdGetDiskType() },
        0x01 | 0x02 | 0x03 | 0x04 | 0x05 | 0xFE // PSCD..PS2DVD, DVDV
    )
}

/// C `strcasecmp` (ASCII tolower compare).
#[inline(never)]
fn strcasecmp(a: *const u8, b: *const u8) -> i32 {
    unsafe {
        let mut i = 0usize;
        loop {
            let ca = *a.add(i);
            let cb = *b.add(i);
            let la = (ca as char).to_ascii_lowercase() as u8;
            let lb = (cb as char).to_ascii_lowercase() as u8;
            if ca == 0 || la != lb {
                return la as i32 - lb as i32;
            }
            i += 1;
        }
    }
}

/// Length of a NUL-terminated byte string (bounded).
#[inline(never)]
fn cstr_len(s: *const u8, max: usize) -> usize {
    let mut i = 0;
    while i < max && unsafe { *s.add(i) } != 0 {
        i += 1;
    }
    i
}

/// Copy a C string into a fixed buffer (upstream `strcpy` uses).
#[inline(never)]
fn copy_cstr(dst: *mut u8, src: *const u8, cap: usize) {
    let mut i = 0;
    while i + 1 < cap {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        if c == 0 {
            return;
        }
        i += 1;
    }
    unsafe { *dst.add(cap - 1) = 0 };
}

/// `sceCdTrayReq(SCECdTrayCheck)` disk-change detection.
#[inline(never)]
fn check_disk_changed(index: usize) -> bool {
    unsafe {
        let d = data();
        let mut res: u32 = 0;
        sceCdTrayReq(2, &mut res); // SCECdTrayCheck
        if res != 0 {
            (*d).changed_magic += 1;
        }
        if (*d).changed_magic_last[index] != (*d).changed_magic {
            (*d).changed_magic_last[index] = (*d).changed_magic;
            return true;
        }
    }
    false
}


// --- sector reads (upstream cdfs_readSect) ---

/// `cdfs_readSect`: retrying sector read with the DVD-Video
/// 2064-byte stride handling.
#[inline(never)]
fn read_sect(lsn: u32, sectors: u32, buf: *mut u8) -> bool {
    unsafe {
        let d = data();
        let consecutive = if sectors > 2 {
            (sectors * 2048) / 2064
        } else {
            0
        };
        let mut result: i32 = 0;
        (*d).read_mode.trycount = 32;
        let mut retry = 0;
        while retry < 32 {
            (*d).read_mode.spindlctrl = if retry <= 8 { 1 } else { 0 };
            if !is_valid_disc() {
                return false;
            }
            sceCdDiskReady(0);
            if sceCdGetDiskType() == 0xFE {
                if consecutive > 0 {
                    result = (sceCdReadDVDV(lsn, consecutive, buf as *mut c_void, &mut (*d).read_mode) == 0) as i32;
                    if result == 0 {
                        sceCdSync(0);
                        result = sceCdGetError();
                    }
                    if result != 0 {
                        retry += 1;
                        continue;
                    }
                }
                let mut i = 0;
                while i < consecutive {
                    // memmove(buf + 2048*i, buf + 2064*i + 12, 2048)
                    core::ptr::copy(
                        buf.add((2064 * i) as usize + 12),
                        buf.add((2048 * i) as usize),
                        2048,
                    );
                    i += 1;
                }
                let mut i = consecutive;
                while i < sectors {
                    let dvdv = (*d).dvdv_buffer.as_mut_ptr();
                    result = (sceCdReadDVDV(lsn + i, 1, dvdv as *mut c_void, &mut (*d).read_mode) == 0) as i32;
                    if result == 0 {
                        sceCdSync(0);
                        result = sceCdGetError();
                    }
                    if result != 0 {
                        break;
                    }
                    core::ptr::copy_nonoverlapping(dvdv.add(12), buf.add((2048 * i) as usize), 2048);
                    i += 1;
                }
            } else {
                result = (sceCdRead(lsn, sectors, buf as *mut c_void, &mut (*d).read_mode) == 0) as i32;
                if result == 0 {
                    sceCdSync(0);
                    result = sceCdGetError();
                }
            }
            if result == 0 {
                break;
            }
            retry += 1;
        }
        (*d).read_mode.trycount = 32;
        (*d).read_mode.spindlctrl = 1;
        if result == 0 {
            return true;
        }
        core::ptr::write_bytes(buf, 0, (sectors << 11) as usize);
    }
    false
}

/// Copy a raw dirent (`rec`, packed DirTocEntry) into a TocEntry.
#[inline(never)]
fn copy_to_toc_entry(out: *mut TocEntry, rec: *const u8) {
    unsafe {
        let d = data();
        (*out).file_size = rd_le32(rec.add(10));
        (*out).file_lba = rd_le32(rec.add(2));
        (*out).file_properties = *rec.add(25);
        core::ptr::copy_nonoverlapping(rec.add(18), (*out).date_stamp.as_mut_ptr(), 6);
        let name_len_raw = *rec.add(32) as usize;
        let filenamelen = if (*d).fs_type == 2 {
            name_len_raw / 2
        } else {
            name_len_raw
        };
        if (*d).fs_type == 2 {
            let mut i = 0;
            while i < filenamelen && i < 128 {
                *(*out).filename.as_mut_ptr().add(i) = *rec.add(33 + 2 * i + 1);
                i += 1;
            }
        } else {
            let n = name_len_raw.min(128);
            core::ptr::copy_nonoverlapping(rec.add(33), (*out).filename.as_mut_ptr(), n);
        }
        let fl = filenamelen.min(128);
        *(*out).filename.as_mut_ptr().add(fl) = 0;
        if (*out).file_properties & PROP_DIR == 0 {
            // strtok(filename, ";") upstream
            let mut i = 0;
            while i < 129 && *(*out).filename.as_ptr().add(i) != 0 {
                if *(*out).filename.as_ptr().add(i) == b';' {
                    *(*out).filename.as_mut_ptr().add(i) = 0;
                    break;
                }
                i += 1;
            }
        }
    }
}

/// Read volume descriptors (sectors 16..20); last valid wins.
#[inline(never)]
fn get_volume_descriptor() -> bool {
    unsafe {
        let d = data();
        let mut vol = [0u8; 2048];
        let mut sector = 16u32;
        while sector < 20 {
            read_sect(sector, 1, vol.as_mut_ptr());
            if &vol[1..6] == b"CD001" {
                let t = vol[0];
                if t == 1 || t == 2 {
                    (*d).fs_type = t;
                    (*d).root_lba = rd_le32(vol.as_ptr().add(158));
                    (*d).root_size = rd_le32(vol.as_ptr().add(166));
                }
            } else {
                break;
            }
            sector += 1;
        }
    }
    true
}

/// `enum Cache_getMode`.
const CACHE_START: i32 = 0;
/// CACHE_NEXT.
const CACHE_NEXT: i32 = 1;

/// Path compare result.
const PM_NOT_MATCH: i32 = 0;
/// match.
const PM_MATCH: i32 = 1;
/// subdir.
const PM_SUBDIR: i32 = 2;

#[inline(never)]
fn compare_path(path: *const u8) -> i32 {
    unsafe {
        let d = data();
        let cached = (*d).cache.pathname.as_ptr();
        let length = cstr_len(cached, 1024);
        let mut i = 0;
        while i < length {
            let pc = *path.add(i);
            let cc = *cached.add(i);
            if pc != cc {
                if (pc == b'/' || pc == b'\\') && (cc == b'/' || cc == b'\\') {
                    i += 1;
                    continue;
                }
                return PM_NOT_MATCH;
            }
            i += 1;
        }
        let next = *path.add(length);
        if next == 0 {
            return PM_MATCH;
        }
        if next == b'/' || next == b'\\' {
            return PM_SUBDIR;
        }
        PM_NOT_MATCH
    }
}

/// Cache chunk load helper (upstream inline loads).
#[inline(never)]
fn cache_load_from(start: u32, offset: u32, size: u32) -> bool {
    unsafe {
        let d = data();
        let cache = (*d).cache.cache;
        if cache.is_null() {
            return false;
        }
        read_sect(start + offset, size, cache)
    }
}

/// `findPath`: walk directory components from the cached dir,
/// tokenising `pathname` (modified in place upstream; we work on
/// the caller's scratch copy).
#[inline(never)]
fn find_path(pathname: *mut u8) -> bool {
    unsafe {
        let d = data();
        if !is_valid_disc() {
            return false;
        }
        sceCdDiskReady(0);
        // strtok(pathname, "\\/") emulation
        let mut p = pathname;
        let mut first = true;
        loop {
            // next token
            while *p == b'\\' || *p == b'/' {
                p = p.add(1);
            }
            if *p == 0 {
                break;
            }
            let tok_start = p;
            while *p != 0 && *p != b'\\' && *p != b'/' {
                p = p.add(1);
            }
            let tok_len = (p as usize - tok_start as usize).min(127);
            // upstream dirname points into pathname; we compare by
            // copying the token to a scratch buffer
            let mut tok = [0u8; 128];
            core::ptr::copy_nonoverlapping(tok_start, tok.as_mut_ptr(), tok_len);
            tok[tok_len] = 0;
            let saved_next = *p;
            let _ = saved_next;
            let _ = first;
            first = false;

            // scan cached dir entries for a matching subdir
            let mut found = false;
            let mut local = TocEntry {
                file_lba: 0,
                file_size: 0,
                file_properties: 0,
                date_stamp: [0; 8],
                filename: [0; 129],
            };
            let cache_base = (*d).cache.cache;
            let cache_end = cache_base.add(((*d).cache.cache_size * 2048) as usize);
            let mut rec = cache_base;
            // skip first (self) entry
            {
                let l0 = rd_le16(rec) as usize;
                if l0 == 0 {
                    rec = rec.add((((rec as usize - cache_base as usize) / 2048) + 1) * 2048);
                } else {
                    rec = rec.add(l0);
                }
            }
            let mut dir_entry = 0usize;
            while (rec as usize) < (cache_end as usize) {
                let reclen = rd_le16(rec) as usize;
                if reclen == 0 {
                    rec = cache_base.add(((((rec as usize - cache_base as usize) / 2048) + 1) * 2048));
                    if (rec as usize) >= (cache_end as usize) {
                        if (*d).cache.cache_offset + (*d).cache.cache_size < (*d).cache.sector_num {
                            (*d).cache.cache_offset += (*d).cache.cache_size;
                            let mut sz = (*d).cache.sector_num - (*d).cache.cache_offset;
                            if sz > MAX_DIR_CACHE_SECTORS {
                                sz = MAX_DIR_CACHE_SECTORS;
                            }
                            (*d).cache.cache_size = sz;
                            if !cache_load_from(
                                (*d).cache.sector_start,
                                (*d).cache.cache_offset,
                                sz,
                            ) {
                                (*d).cache.valid = false;
                                return false;
                            }
                            rec = cache_base;
                            dir_entry = 0;
                            continue;
                        } else {
                            (*d).cache.valid = false;
                            return false;
                        }
                    }
                    continue;
                }
                if *rec.add(25) & PROP_DIR != 0 {
                    copy_to_toc_entry(&mut local, rec);
                    if dir_entry == 0 && (*d).cache.path_depth != 0 {
                        // parent link named ".."
                        local.filename = [0; 129];
                        local.filename[0] = b'.';
                        local.filename[1] = b'.';
                    }
                    if strcasecmp(local.filename.as_ptr(), tok.as_ptr()) == 0 {
                        found = true;
                        if dir_entry == 0 {
                            if (*d).cache.path_depth > 0 {
                                (*d).cache.path_depth -= 1;
                            }
                            if (*d).cache.path_depth == 0 {
                                (*d).cache.pathname[0] = 0;
                            } else {
                                // truncate at last '/'
                                let mut k = cstr_len((*d).cache.pathname.as_ptr(), 1024);
                                while k > 0 {
                                    k -= 1;
                                    if (*d).cache.pathname[k] == b'/' {
                                        (*d).cache.pathname[k] = 0;
                                        break;
                                    }
                                }
                            }
                        } else {
                            // append "/" + dirname
                            let mut k = cstr_len((*d).cache.pathname.as_ptr(), 1024);
                            if k < 1023 {
                                (*d).cache.pathname[k] = b'/';
                                k += 1;
                            }
                            let mut j = 0;
                            while j < tok_len && k < 1023 {
                                (*d).cache.pathname[k] = tok[j];
                                k += 1;
                                j += 1;
                            }
                            (*d).cache.pathname[k] = 0;
                            (*d).cache.path_depth += 1;
                        }
                        break;
                    }
                }
                dir_entry += 1;
                rec = rec.add(reclen);
            }
            if !found {
                (*d).cache.valid = false;
                return false;
            }
            // advance to next token (strtok semantics: separator
            // was skipped at loop top)
            (*d).cache.sector_start = local.file_lba;
            (*d).cache.sector_num =
                (local.file_size >> 11) + (((*d).root_size & 2047) != 0) as u32;
            // upstream uses cdVolDesc.rootToc.tocSize for the
            // remainder test; it is the directory's own size test
            // in effect (upstream bug-compatible: root size).
            (*d).cache.cache_offset = 0;
            let mut sz = (*d).cache.sector_num;
            if sz > MAX_DIR_CACHE_SECTORS {
                sz = MAX_DIR_CACHE_SECTORS;
            }
            (*d).cache.cache_size = sz;
            if !cache_load_from((*d).cache.sector_start, 0, sz) {
                (*d).cache.valid = false;
                return false;
            }
        }
    }
    unsafe {
        (*data()).cache.valid = true;
    }
    true
}


// --- directory cache (upstream cdfs_cacheDir) ---

#[inline(never)]
fn cache_dir(pathname: *const u8, get_mode: i32) -> i32 {
    unsafe {
        let d = data();
        let cache = &mut (*d).cache;
        if check_disk_changed(CHANGED_TOC) {
            cache.valid = false;
        }
        if cache.valid {
            match compare_path(pathname) {
                PM_MATCH => {
                    if get_mode == CACHE_START {
                        if cache.cache_offset == 0 {
                            return 1;
                        }
                        cache.cache_offset = 0;
                        let mut sz = cache.sector_num;
                        if sz > MAX_DIR_CACHE_SECTORS {
                            sz = MAX_DIR_CACHE_SECTORS;
                        }
                        cache.cache_size = sz;
                        if !cache_load_from(cache.sector_start, 0, sz) {
                            cache.valid = false;
                            return 0;
                        }
                        return 1;
                    } else {
                        cache.cache_offset += cache.cache_size;
                        let mut sz = cache.sector_num - cache.cache_offset;
                        if sz > MAX_DIR_CACHE_SECTORS {
                            sz = MAX_DIR_CACHE_SECTORS;
                        }
                        cache.cache_size = sz;
                        if !cache_load_from(cache.sector_start, cache.cache_offset, sz) {
                            cache.valid = false;
                            return 0;
                        }
                        return 1;
                    }
                }
                PM_SUBDIR => {
                    if cache.cache_offset != 0 {
                        cache.cache_offset = 0;
                        let mut sz = cache.sector_num;
                        if sz > MAX_DIR_CACHE_SECTORS {
                            sz = MAX_DIR_CACHE_SECTORS;
                        }
                        cache.cache_size = sz;
                        if !cache_load_from(cache.sector_start, 0, sz) {
                            cache.valid = false;
                            return 0;
                        }
                    }
                    let path_len = cstr_len(cache.pathname.as_ptr(), 1024);
                    let dirname = (*d).dirname_buf.as_mut_ptr();
                    copy_cstr(dirname, pathname.add(path_len), 1024);
                    return find_path(dirname) as i32;
                }
                _ => {}
            }
        }
        if !is_valid_disc() {
            return -1; // upstream quirk: -1 is truthy to callers
        }
        sceCdDiskReady(0);
        if !get_volume_descriptor() {
            return -1;
        }
        cache.path_depth = 0;
        cache.pathname[0] = 0;
        cache.cache_offset = 0;
        cache.sector_start = (*d).root_lba;
        cache.sector_num = ((*d).root_size >> 11) + (((*d).root_size & 2047) != 0) as u32;
        let mut sz = cache.sector_num;
        if sz > MAX_DIR_CACHE_SECTORS {
            sz = MAX_DIR_CACHE_SECTORS;
        }
        cache.cache_size = sz;
        if !cache_load_from(cache.sector_start, 0, sz) {
            cache.valid = false;
            return 0;
        }
        let dirname = (*d).dirname_buf.as_mut_ptr();
        copy_cstr(dirname, pathname, 1024);
        find_path(dirname) as i32
    }
}

/// `splitPath`: split into directory + file components.
#[inline(never)]
fn split_path(path: *const u8, dir: *mut u8, fname: *mut u8) {
    unsafe {
        let d = data();
        let work = (*d).pathcopy.as_mut_ptr();
        let mut i = 0;
        while i < 1024 {
            let c = *path.add(i);
            *work.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
        let total = cstr_len(work, 1025);
        let mut slash: Option<usize> = None;
        let mut k = total;
        while k > 0 {
            k -= 1;
            if *work.add(k) == b'/' {
                slash = Some(k);
                break;
            }
        }
        if slash.is_none() {
            let mut k = total;
            while k > 0 {
                k -= 1;
                if *work.add(k) == b'\\' {
                    slash = Some(k);
                    break;
                }
            }
        }
        match slash {
            Some(s) => {
                let n = s.min(1024);
                core::ptr::copy_nonoverlapping(work, dir, n);
                *dir.add(n.min(1023)) = 0;
                if n > 255 {
                    *dir.add(255) = 0;
                }
                let fn_start = s + 1;
                let fn_len = (total - fn_start).min(128);
                core::ptr::copy_nonoverlapping(work.add(fn_start), fname, fn_len);
                *fname.add(fn_len.min(127)) = 0;
                if fn_len > 128 {
                    *fname.add(128) = 0;
                }
            }
            None => {
                *dir = 0;
                let n = total.min(128);
                core::ptr::copy_nonoverlapping(work, fname, n);
                *fname.add(n.min(127)) = 0;
            }
        }
    }
}

/// `cdfs_findfile`: locate a file entry (upstream cache-walk).
#[inline(never)]
fn findfile(fname: *const u8, toc_entry: *mut TocEntry) -> bool {
    unsafe {
        let d = data();
        let pathname = (*d).pathname_buf.as_mut_ptr();
        let filename = (*d).filename_buf.as_mut_ptr();
        split_path(fname, pathname, filename);
        if check_disk_changed(CHANGED_TOC) {
            (*d).cache.valid = false;
        }
        let cache = &mut (*d).cache;
        if cache.valid && compare_path(pathname) == PM_MATCH {
            // scan current cached block first
            let mut rec = cache.cache;
            loop {
                if (rec as usize) >= (cache.cache.add((cache.cache_size * 2048) as usize) as usize) {
                    break;
                }
                let reclen = rd_le16(rec) as usize;
                if reclen == 0 {
                    rec = cache.cache.add(((((rec as usize - cache.cache as usize) / 2048) + 1) * 2048));
                    continue;
                }
                copy_to_toc_entry(toc_entry, rec);
                if strcasecmp((*toc_entry).filename.as_ptr(), filename) == 0 {
                    return true;
                }
                rec = rec.add(reclen);
            }
            if cache.cache_size == cache.sector_num {
                return false;
            }
            if cache.cache_offset == 0 {
                if cache_dir(pathname, CACHE_NEXT) == 0 {
                    return false;
                }
            } else if cache_dir(pathname, CACHE_START) == 0 {
                return false;
            }
        } else if cache_dir(pathname, CACHE_START) == 0 {
            return false;
        }
        // walk remaining blocks
        while (*d).cache.cache_size > 0 {
            let mut rec = (*d).cache.cache;
            if (*d).cache.cache_offset == 0 {
                let l0 = rd_le16(rec) as usize;
                if l0 != 0 {
                    rec = rec.add(l0);
                } else {
                    rec = rec.add(2048);
                }
            }
            loop {
                let end =
                    (*d).cache.cache.add(((*d).cache.cache_size * 2048) as usize);
                if (rec as usize) >= (end as usize) {
                    break;
                }
                let reclen = rd_le16(rec) as usize;
                if reclen == 0 {
                    rec = (*d).cache.cache.add(
                        ((((rec as usize - (*d).cache.cache as usize) / 2048) + 1) * 2048),
                    );
                    continue;
                }
                copy_to_toc_entry(toc_entry, rec);
                if strcasecmp((*toc_entry).filename.as_ptr(), filename) == 0 {
                    return true;
                }
                rec = rec.add(reclen);
            }
            cache_dir(pathname, CACHE_NEXT);
        }
    }
    false
}

/// `cdfs_getDir`: dirs first (upstream two passes), then files.
#[inline(never)]
fn get_dir(pathname: *const u8, out: *mut TocEntry, req_entries: u32) -> i32 {
    unsafe {
        let d = data();
        if cache_dir(pathname, CACHE_START) == 0 {
            return -1;
        }
        if cache_dir((*d).cache.pathname.as_ptr(), CACHE_START) == 0 {
            return -1;
        }
        let mut matched: i32 = 0;
        for pass in 0..2 {
            let want_dir = pass == 0;
            // (re)cache from start for each pass
            if cache_dir((*d).cache.pathname.as_ptr(), CACHE_START) == 0 {
                return -1;
            }
            let mut rec = (*d).cache.cache;
            {
                let l0 = rd_le16(rec) as usize;
                rec = if l0 == 0 { rec.add(2048) } else { rec.add(l0) };
            }
            if (*d).cache.path_depth == 0 {
                let l1 = rd_le16(rec) as usize;
                if l1 != 0 {
                    rec = rec.add(l1);
                }
            }
            let mut dir_entry = 0usize;
            loop {
                let end = (*d).cache.cache.add(((*d).cache.cache_size * 2048) as usize);
                while (rec as usize) < (end as usize) {
                    let reclen = rd_le16(rec) as usize;
                    if reclen == 0 {
                        rec = (*d).cache.cache.add(
                            ((((rec as usize - (*d).cache.cache as usize) / 2048) + 1) * 2048),
                        );
                        continue;
                    }
                    let is_dir = *rec.add(25) & PROP_DIR != 0;
                    if is_dir == want_dir {
                        let mut local = TocEntry {
                            file_lba: 0,
                            file_size: 0,
                            file_properties: 0,
                            date_stamp: [0; 8],
                            filename: [0; 129],
                        };
                        copy_to_toc_entry(&mut local, rec);
                        if want_dir && dir_entry == 0 && (*d).cache.path_depth != 0 {
                            local.filename = [0; 129];
                            local.filename[0] = b'.';
                            local.filename[1] = b'.';
                        }
                        *out.add(matched as usize) = local;
                        matched += 1;
                        if (matched as u32) >= req_entries {
                            return matched;
                        }
                    }
                    dir_entry += 1;
                    rec = rec.add(reclen);
                }
                if (*d).cache.cache_offset + (*d).cache.cache_size >= (*d).cache.sector_num {
                    break;
                }
                if cache_dir((*d).cache.pathname.as_ptr(), CACHE_NEXT) == 0 {
                    return -1;
                }
                rec = (*d).cache.cache;
            }
        }
        matched
    }
}

// --- lifecycle ---

#[inline(never)]
fn cdfs_prepare() {
    unsafe {
        let d = data();
        (*d).cache.pathname[0] = 0;
        (*d).cache.valid = false;
        (*d).cache.path_depth = 0;
        (*d).cache.sector_start = 0;
        (*d).cache.sector_num = 0;
        (*d).cache.cache_offset = 0;
        (*d).cache.cache_size = 0;
        if (*d).cache.cache.is_null() {
            (*d).cache.cache =
                AllocSysMemory(0, (MAX_DIR_CACHE_SECTORS * 2048) as i32, core::ptr::null_mut())
                    as *mut u8;
        }
        (*d).read_mode = CdRMode {
            trycount: 0,
            spindlctrl: 0,
            datapattern: 0,
            pad: 0,
        };
    }
}

#[inline(never)]
fn cdfs_start() -> i32 {
    unsafe { sceCdInit(1) } // SCECdINoD
}

#[inline(never)]
fn cdfs_finish() -> i32 {
    unsafe {
        let cache = (*data()).cache.cache;
        if !cache.is_null() {
            FreeSysMemory(cache as *mut c_void);
            (*data()).cache.cache = core::ptr::null_mut();
        }
    }
    0
}

// --- IOMAN device ops (upstream main.c) ---

extern "C" fn fio_init(_dev: *mut IopDevice) -> i32 {
    cdfs_start();
    0
}

extern "C" fn fio_deinit(_dev: *mut IopDevice) -> i32 {
    cdfs_finish()
}

extern "C" fn fio_open(file: *mut IopFile, name: *const u8, mode: i32) -> i32 {
    unsafe {
        let d = data();
        if check_disk_changed(CHANGED_FIO) {
            (*d).lastsector = -1;
            (*d).last_bk = 0;
        }
        let toc = core::ptr::addr_of_mut!((*d).work_toc);
        if !findfile(name, toc) {
            return -EPERM;
        }
        if mode != 1 {
            // O_RDONLY
            return -ENOENT;
        }
        let mut j = 0usize;
        while j < MAX_FILES_OPENED {
            if !(*d).fd_table[j].used {
                break;
            }
            j += 1;
        }
        if j >= MAX_FILES_OPENED {
            return -ESRCH;
        }
        (*d).fd_table[j].used = true;
        (*d).fd_table[j].file_size = (*toc).file_size as i32;
        (*d).fd_table[j].lba = (*toc).file_lba as i32;
        (*d).fd_table[j].file_pos = 0;
        (*file).privdata = j as *mut c_void;
        j as i32
    }
}

extern "C" fn fio_close(file: *mut IopFile) -> i32 {
    unsafe {
        let d = data();
        let i = (*file).privdata as usize;
        if i >= MAX_FILES_OPENED {
            return -EPERM;
        }
        (*d).fd_table[i].used = false;
    }
    0
}

extern "C" fn fio_read(file: *mut IopFile, buffer: *mut u8, size_in: i32) -> i32 {
    unsafe {
        let d = data();
        let i = (*file).privdata as usize;
        if i >= MAX_FILES_OPENED {
            return -EPERM;
        }
        let mut size = size_in;
        if (*d).fd_table[i].file_pos > (*d).fd_table[i].file_size {
            return 0;
        }
        if (*d).fd_table[i].file_pos + size > (*d).fd_table[i].file_size {
            size = (*d).fd_table[i].file_size - (*d).fd_table[i].file_pos;
        }
        if size <= 0 {
            return 0;
        }
        if size > MAX_BYTES_READ {
            size = MAX_BYTES_READ;
        }
        let start_sector = (*d).fd_table[i].lba + ((*d).fd_table[i].file_pos >> 11);
        let off_sector = (*d).fd_table[i].file_pos & 0x7FF;
        let n_after = off_sector + size;
        let num_sectors = (n_after >> 11) + ((n_after & 2047) != 0) as i32;
        let local = (*d).read_buf.as_mut_ptr();
        let mut read = 0i32;
        if start_sector == (*d).lastsector {
            read = 1;
            if (*d).last_bk > 0 {
                core::ptr::copy_nonoverlapping(
                    local.add((2048 * (*d).last_bk) as usize),
                    local,
                    2048,
                );
            }
            (*d).last_bk = 0;
        }
        (*d).lastsector = start_sector + num_sectors - 1;
        if read == 0 || (read == 1 && num_sectors > 1) {
            read_sect(
                (start_sector + read) as u32,
                (num_sectors - read) as u32,
                local.add((read << 11) as usize),
            );
            (*d).last_bk = num_sectors - 1;
        }
        core::ptr::copy_nonoverlapping(local.add(off_sector as usize), buffer, size as usize);
        (*d).fd_table[i].file_pos += size;
        size
    }
}

extern "C" fn fio_write(_file: *mut IopFile, _buf: *const u8, size: i32) -> i32 {
    if size == 0 {
        0
    } else {
        -EPERM
    }
}

extern "C" fn fio_lseek(file: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let d = data();
        let i = (*file).privdata as usize;
        if i >= 16 {
            return -EPERM;
        }
        match whence {
            0 => (*d).fd_table[i].file_pos = offset,
            1 => (*d).fd_table[i].file_pos += offset,
            2 => (*d).fd_table[i].file_pos = (*d).fd_table[i].file_size + offset,
            _ => return -1,
        }
        if (*d).fd_table[i].file_pos < 0 {
            (*d).fd_table[i].file_pos = 0;
        }
        if (*d).fd_table[i].file_pos > (*d).fd_table[i].file_size {
            (*d).fd_table[i].file_pos = (*d).fd_table[i].file_size;
        }
        (*d).fd_table[i].file_pos
    }
}

extern "C" fn fio_open_dir(file: *mut IopFile, path: *const u8) -> i32 {
    unsafe {
        let d = data();
        let mut j = 0usize;
        while j < MAX_FOLDERS_OPENED {
            if !(*d).fod_table[j].used {
                break;
            }
            j += 1;
        }
        if j >= MAX_FOLDERS_OPENED {
            return -ESRCH;
        }
        let entries_ptr = (*d).fod_table[j].entries.as_mut_ptr();
        let files = get_dir(path, entries_ptr, MAX_FILES_PER_FOLDER as u32);
        if files < 0 {
            return -ENOENT;
        }
        (*d).fod_table[j].files = files;
        (*d).fod_table[j].files_index = 0;
        (*d).fod_table[j].used = true;
        (*file).privdata = j as *mut c_void;
        j as i32
    }
}

extern "C" fn fio_close_dir(file: *mut IopFile) -> i32 {
    unsafe {
        let d = data();
        let i = (*file).privdata as usize;
        if i >= MAX_FOLDERS_OPENED {
            return -EPERM;
        }
        (*d).fod_table[i].used = false;
    }
    0
}

extern "C" fn fio_dread(file: *mut IopFile, dirent: *mut IoDirent) -> i32 {
    unsafe {
        let d = data();
        let i = (*file).privdata as usize;
        if i >= MAX_FOLDERS_OPENED {
            return -EPERM;
        }
        let idx = (*d).fod_table[i].files_index;
        if idx >= (*d).fod_table[i].files {
            return -EPERM;
        }
        let entry = (*d).fod_table[i]
            .entries
            .as_ptr()
            .add(idx as usize);
        let de = &mut *dirent;
        de.stat.mode = if (*entry).file_properties == PROP_DIR {
            FIO_SO_IFDIR
        } else {
            FIO_SO_IFREG
        };
        de.stat.attr = (*entry).file_properties as u32;
        de.stat.size = (*entry).file_size;
        de.stat.hisize = 0;
        de.stat.ctime = (*entry).date_stamp;
        de.stat.atime = (*entry).date_stamp;
        de.stat.mtime = (*entry).date_stamp;
        let mut k = 0;
        while k < 255 {
            let c = (*entry).filename[k];
            de.name[k] = c;
            if c == 0 {
                break;
            }
            k += 1;
        }
        de.name[255] = 0;
        de.privdata = core::ptr::null_mut();
        (*d).fod_table[i].files_index += 1;
        (*d).fod_table[i].files_index
    }
}

extern "C" fn fio_getstat(_file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32 {
    unsafe {
        let d = data();
        let toc = core::ptr::addr_of_mut!((*d).work_toc);
        let ret = findfile(name, toc);
        let s = &mut *stat;
        s.mode = if (*toc).file_properties == PROP_DIR {
            FIO_SO_IFDIR
        } else {
            FIO_SO_IFREG
        };
        s.attr = (*toc).file_properties as u32;
        s.size = (*toc).file_size;
        s.hisize = 0;
        s.ctime = (*toc).date_stamp;
        s.atime = (*toc).date_stamp;
        s.mtime = (*toc).date_stamp;
        if ret {
            0
        } else {
            -EPERM
        }
    }
}

/// Unsupported-op stub returning -EIO (upstream IOMAN_RETURN_VALUE).
extern "C" fn fio_unsup(_file: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn fio_unsup_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn fio_unsup_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn fio_unsup_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    -EIO
}

static FIO_OPS: IopDeviceOps = IopDeviceOps {
    init: fio_init,
    deinit: fio_deinit,
    format: fio_unsup,
    open: fio_open,
    close: fio_close,
    read: fio_read,
    write: fio_write,
    lseek: fio_lseek,
    ioctl: fio_unsup_ioctl,
    remove: fio_unsup_str,
    mkdir: fio_unsup_str,
    rmdir: fio_unsup_str,
    dopen: fio_open_dir,
    dclose: fio_close_dir,
    dread: fio_dread,
    getstat: fio_getstat,
    chstat: fio_unsup_chstat,
};

static mut FIO_DRIVER: IopDevice = IopDevice {
    name: b"cdfs\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 2,
    desc: b"cdfs Filedriver v2.2\0".as_ptr(),
    ops: core::ptr::addr_of!(FIO_OPS),
};

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    cdfs_prepare();
    unsafe {
        let _ = DelDrv(b"cdfs\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(FIO_DRIVER) as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}
