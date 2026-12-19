//! `bdmff` IOP module (ps2sdk `iop/fs/bdmfs_fatfs` port, v1.4):
//! the FAT filesystem driver for the Block Device Manager.
//! Registers the `mass:` device (plus per-path typed devices
//! `usb:`/`ata:`/... from `bd->path`) and mounts block devices
//! with a self-contained FAT12/16/32 engine.
//!
//! PORT NOTES / deviations from upstream (which links the
//! external FatFs library): the FatFs subset below implements
//! mount (BPB), open/read/write/seek/close, unlink, mkdir,
//! rename (same-volume), stat, and directory listing with LFN
//! read support. exFAT volumes mount read/write when the root
//! allocation bitmap is valid (see spec/SPEC-exfat-write-v4.md):
//! listing/stat/open/read/seek work (named entries narrowed
//! lossily to ASCII, non-ASCII chars become `?`), and
//! create/write/append/truncate/remove/mkdir/rename are wired
//! through the bitmap allocator and entry-set updates. Without a
//! bitmap the volume stays read-only and mutating ops return
//! `-EIO`. Times use the raw FAT date/time words; exFAT
//! timestamps are written as 0 (no RTC in this driver). `ioctl2` extras (cluster/LBA/fraglist/
//! drivername) and the (bug-compatible) devctl STOP mapping
//! are transliterated.
//!
//! The device registers as `IOP_DT_FS | IOP_DT_FSEXT` with a
//! full iomanX ops table (`IopDeviceOpsX`, 27 slots): the
//! extended slots upstream exposes (`rename`, `lseek64`,
//! `devctl`, `ioctl2`) are wired to real handlers, the rest
//! are `-EIO` fillers exactly like upstream's
//! `IOMANX_RETURN_VALUE(EIO)` entries, and `dread`/`getstat`
//! convert between the plain and extended stat layouts.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! bdmfs_fatfs.irx target/iop/release/prussia_iop_bdmfs_fatfs`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, CreateSema, DelDrv, DeleteSema,
    FreeSysMemory, SignalSema, WaitSema,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoDirent, IoStat, IoxDirent, IoxStat,
    IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::{bdm_connect_fs, bdm_disconnect_fs, BlockDevice, FileSystem};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

#[cfg(not(feature = "vfat"))]
irx_id!("bdmff", 1, 4);
#[cfg(feature = "vfat")]
irx_id!("bdmvfat", 1, 1);

/// Registered BDM filesystem name ("fatfs", or "vfat" for the
/// bdmfs_vfat flavor).
#[cfg(not(feature = "vfat"))]
const FS_NAME: &[u8] = b"fatfs\0";
#[cfg(feature = "vfat")]
const FS_NAME: &[u8] = b"vfat\0";

/// FatFs volumes (`FF_VOLUMES` upstream config).
const FF_VOLUMES: usize = 4;
/// Max open files (`MAX_FILES` upstream).
const MAX_FILES: usize = 128;
/// Max open dirs (`MAX_DIRS` upstream).
const MAX_DIRS: usize = 16;
/// Typed-driver pool (`FS_MAX_TYPED_DRIVERS` upstream).
const FS_MAX_TYPED_DRIVERS: usize = 8;

/// errno values.
const ENOENT: i32 = 2;
/// EIO.
const EIO: i32 = 5;
/// ENXIO.
const ENXIO: i32 = 6;
/// EINVAL.
const EINVAL: i32 = 22;
/// EMFILE.
const EMFILE: i32 = 24;
/// EEXIST.
const EEXIST: i32 = 17;

/// Open flags (io_common bits on the IOP side).
const O_RDONLY: i32 = 0x0001;
/// O_WRONLY.
const O_WRONLY: i32 = 0x0002;
/// O_RDWR.
const O_RDWR: i32 = 0x0003;
/// O_CREAT (plain-ioman spelling; fs_driver sees iomanX flags).
const O_CREAT: i32 = 0x0200;
/// O_TRUNC.
const O_TRUNC: i32 = 0x0400;
/// O_APPEND.
const O_APPEND: i32 = 0x0100;

/// FAT dirent attribute bits.
const AM_RDO: u8 = 0x01;
/// AM_HID.
const AM_HID: u8 = 0x02;
/// AM_SYS.
const AM_SYS: u8 = 0x04;
/// AM_VOL.
const AM_VOL: u8 = 0x08;
/// AM_DIR.
const AM_DIR: u8 = 0x10;
/// AM_ARC.
const AM_ARC: u8 = 0x20;
/// AM_LFN mask.
const AM_LFN: u8 = 0x0F;

/// `USBMASS_IOCTL_*` (usbhdfsd-common.h).
const USBMASS_IOCTL_RENAME: i32 = 0x0000;
/// GET_CLUSTER.
const USBMASS_IOCTL_GET_CLUSTER: i32 = 0x0001;
/// GET_LBA.
const USBMASS_IOCTL_GET_LBA: i32 = 0x0002;
/// GET_DRIVERNAME.
const USBMASS_IOCTL_GET_DRIVERNAME: i32 = 0x0003;
/// CHECK_CHAIN.
const USBMASS_IOCTL_CHECK_CHAIN: i32 = 0x0004;
/// GET_FRAGLIST.
const USBMASS_IOCTL_GET_FRAGLIST: i32 = 0x0005;
/// GET_DEVICE_NUMBER.
const USBMASS_IOCTL_GET_DEVICE_NUMBER: i32 = 0x0006;
/// DEVCTL_STOP_UNIT.
const USBMASS_DEVCTL_STOP_UNIT: i32 = 0x0000;
/// DEVCTL_STOP_ALL.
const USBMASS_DEVCTL_STOP_ALL: i32 = 0x0001;

// --- FAT volume state ---

/// exFAT directory entry types (FatFs `ff.c`: ET_*).
const ET_FILEDIR: u8 = 0x85;
/// Stream extension entry.
const ET_STREAM: u8 = 0xC0;
/// File name entry.
const ET_FILENAME: u8 = 0xC1;

/// Mounted volume (BPB-derived layout).
struct Vol {
    mounted: bool,
    is_exfat: bool,
    /// exFAT allocation bitmap (root entry 0x81); 0 = read-only.
    bitmap_cluster: u32,
    bitmap_len: u64,
    /// exFAT upcase table (root entry 0x82); 0 = default algorithm.
    upcase_cluster: u32,
    upcase_len: u32,
    bd: *mut BlockDevice,
    bps: u32,
    spc: u32,
    reserved: u32,
    nfats: u32,
    root_entries: u32,
    fat_size: u32,
    fat_start: u64,
    root_start: u64,
    data_start: u64,
    fat_type: u8,
    root_cluster: u32,
    cluster_count: u32,
    cache_lba: u64,
    cache: *mut u8,
    cache_cap: u32,
}

impl Vol {
    const fn new() -> Self {
        Self {
            mounted: false,
            is_exfat: false,
            bitmap_cluster: 0,
            bitmap_len: 0,
            upcase_cluster: 0,
            upcase_len: 0,
            bd: core::ptr::null_mut(),
            bps: 0,
            spc: 1,
            reserved: 1,
            nfats: 1,
            root_entries: 0,
            fat_size: 0,
            fat_start: 0,
            root_start: 0,
            data_start: 0,
            fat_type: 0,
            root_cluster: 0,
            cluster_count: 0,
            cache_lba: u64::MAX,
            cache: core::ptr::null_mut(),
            cache_cap: 0,
        }
    }
    /// Bytes per cluster.
    fn cluster_bytes(&self) -> u32 {
        self.bps * self.spc
    }
    /// First sector of a cluster (relative to volume start).
    fn clst2sect(&self, cl: u32) -> u64 {
        self.data_start + ((cl - 2) as u64) * (self.spc as u64)
    }
    /// End-of-chain test.
    fn is_eoc(&self, cl: u32) -> bool {
        match self.fat_type {
            12 => cl >= 0xFF8,
            16 => cl >= 0xFFF8,
            _ => cl >= 0x0FFF_FFF8,
        }
    }
}

/// One open file (`FIL` subset).
#[derive(Clone, Copy)]
struct FatFile {
    used: bool,
    vol: u8,
    flag_write: bool,
    contiguous: bool,
    first_cluster: u32,
    cur_cluster: u32,
    fptr: u32,
    size: u32,
    /// exFAT valid data length (bytes actually written).
    valid_size: u32,
    dir_sector: u64,
    dir_index: u32,
    dir_cluster: u32,
    attr: u8,
}

/// One open directory (`DIR` subset).
#[derive(Clone, Copy)]
struct FatDir {
    used: bool,
    vol: u8,
    sector: u64,
    index: u32,
    cluster: u32,
    is_root: bool,
}

struct TypedDriver {
    registered: bool,
    name: [u8; 16],
    dev: IopDevice,
}

/// Module state.
struct Inner {
    vols: [Vol; FF_VOLUMES],
    files: [FatFile; MAX_FILES],
    dirs: [FatDir; MAX_DIRS],
    lock_sema: i32,
    typed: [TypedDriver; FS_MAX_TYPED_DRIVERS],
    typed_count: usize,
}

const FILE_EMPTY: FatFile = FatFile {
    used: false,
    vol: 0,
    flag_write: false,
    contiguous: false,
    first_cluster: 0,
    cur_cluster: 0,
    fptr: 0,
    size: 0,
    valid_size: 0,
    dir_sector: 0,
    dir_index: 0,
    dir_cluster: 0,
    attr: 0,
};
const DIR_EMPTY: FatDir = FatDir {
    used: false,
    vol: 0,
    sector: 0,
    index: 0,
    cluster: 0,
    is_root: false,
};

static mut DATA: Inner = Inner {
    vols: [Vol::new(), Vol::new(), Vol::new(), Vol::new()],
    files: [FILE_EMPTY; MAX_FILES],
    dirs: [DIR_EMPTY; MAX_DIRS],
    lock_sema: -1,
    typed: [
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
        TypedDriver {
            registered: false,
            name: [0; 16],
            dev: IopDevice {
                name: core::ptr::null(),
                device_type: 0,
                version: 0,
                desc: core::ptr::null(),
                ops: core::ptr::null(),
            },
        },
    ],
    typed_count: 0,
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn rd16(p: *const u8) -> u16 {
    unsafe { (*p as u16) | ((*p.add(1) as u16) << 8) }
}
#[inline(always)]
fn rd32(p: *const u8) -> u32 {
    unsafe {
        (*p as u32)
            | ((*p.add(1) as u32) << 8)
            | ((*p.add(2) as u32) << 16)
            | ((*p.add(3) as u32) << 24)
    }
}
#[inline(always)]
fn wr16(p: *mut u8, v: u16) {
    unsafe {
        *p = v as u8;
        *p.add(1) = (v >> 8) as u8;
    }
}
#[inline(always)]
fn wr32(p: *mut u8, v: u32) {
    unsafe {
        *p = v as u8;
        *p.add(1) = (v >> 8) as u8;
        *p.add(2) = (v >> 16) as u8;
        *p.add(3) = (v >> 24) as u8;
    }
}

#[inline(never)]
fn bd_read(bd: *mut BlockDevice, sector: u64, buf: *mut u8, count: u16) -> i32 {
    unsafe {
        match (*bd).read {
            Some(f) => f(bd, sector, buf as *mut c_void, count),
            None => -1,
        }
    }
}
#[inline(never)]
fn bd_write(bd: *mut BlockDevice, sector: u64, buf: *const u8, count: u16) -> i32 {
    unsafe {
        match (*bd).write {
            Some(f) => f(bd, sector, buf as *const c_void, count),
            None => -1,
        }
    }
}

/// Read one sector through the volume cache (raw sector number
/// relative to the volume's first sector, i.e. bd coords minus
/// bd->sector_offset handled by caller via absolute sector).
#[inline(never)]
fn vol_read_sector(vol: *mut Vol, abs_sector: u64) -> *const u8 {
    unsafe {
        if (*vol).cache.is_null() {
            let need = (*vol).bps.max(512) + 2;
            (*vol).cache = AllocSysMemory(1, need as i32, core::ptr::null_mut()) as *mut u8;
            (*vol).cache_cap = need;
            if (*vol).cache.is_null() {
                return core::ptr::null();
            }
        }
        if (*vol).cache_lba != abs_sector {
            let bd = (*vol).bd;
            let rel = abs_sector;
            if bd_read(bd, rel, (*vol).cache, 1) < 1 {
                return core::ptr::null();
            }
            (*vol).cache_lba = abs_sector;
        }
        (*vol).cache
    }
}

/// Invalidate the volume sector cache.
#[inline(never)]
fn vol_flush_cache(vol: *mut Vol) {
    unsafe {
        (*vol).cache_lba = u64::MAX;
    }
}

/// Read a raw volume sector into `buf` (bypassing cache).
#[inline(never)]
fn vol_read_raw(vol: *mut Vol, abs_sector: u64, buf: *mut u8) -> i32 {
    unsafe {
        let bd = (*vol).bd;
        bd_read(bd, abs_sector, buf, 1)
    }
}

/// Write a raw volume sector.
#[inline(never)]
fn vol_write_raw(vol: *mut Vol, abs_sector: u64, buf: *const u8) -> i32 {
    unsafe {
        let bd = (*vol).bd;
        bd_write(bd, abs_sector, buf, 1)
    }
}


// --- BPB mount (FatFs f_mount subset) ---

/// Parse the BPB at sector 0; 0 on success (FAT12/16/32 only).
#[inline(never)]
fn vol_mount(vol: *mut Vol, bd: *mut BlockDevice) -> i32 {
    unsafe {
        let mut boot = AllocSysMemory(1, 512, core::ptr::null_mut()) as *mut u8;
        if boot.is_null() {
            boot = (*vol).cache;
            if boot.is_null() {
                return -1;
            }
        }
        let saved_cache = (*vol).cache;
        if bd_read(bd, 0, boot, 1) < 1 {
            if boot != saved_cache {
                FreeSysMemory(boot as *mut c_void);
            }
            return -1;
        }
        // exFAT branch (read-only; see crate docs): OEM name check,
        // BPB fields per FatFs BPB_*Ex offsets. Reuses the FAT32
        // machinery: 32-bit FAT entries, cluster-chained root dir.
        let is_exfat = *boot.add(3) == b'E' && *boot.add(4) == b'X' && *boot.add(5) == b'F'
            && *boot.add(6) == b'A' && *boot.add(7) == b'T' && *boot.add(8) == b' '
            && *boot.add(9) == b' ' && *boot.add(10) == b' ';
        if is_exfat {
            let bps_shift = *boot.add(108) as u32;
            let spc_shift = *boot.add(109) as u32;
            let nfats_x = *boot.add(110) as u32;
            let fat_off = rd32(boot.add(80));
            let fat_len = rd32(boot.add(84));
            let heap_off = rd32(boot.add(88));
            let nclus = rd32(boot.add(92));
            let root_clus = rd32(boot.add(96));
            let bps_x = if bps_shift < 32 { 1u32 << bps_shift } else { 0 };
            let spc_x = if spc_shift < 32 { 1u32 << spc_shift } else { 0 };
            let clus_bytes = bps_x as u64 * spc_x as u64;
            let ok = (9..=12).contains(&bps_shift)
                && spc_shift <= 25
                && (nfats_x == 1 || nfats_x == 2)
                && fat_off != 0
                && fat_len != 0
                && nclus != 0
                && nclus < 0x1000_0000
                && root_clus >= 2
                && clus_bytes != 0
                && clus_bytes <= 32 * 1024 * 1024;
            if boot != saved_cache {
                FreeSysMemory(boot as *mut c_void);
            }
            if !ok {
                return -1;
            }
            (*vol).bd = bd;
            (*vol).bps = bps_x;
            (*vol).spc = spc_x;
            (*vol).reserved = fat_off;
            (*vol).nfats = nfats_x;
            (*vol).root_entries = 0;
            (*vol).fat_size = fat_len;
            (*vol).fat_start = fat_off as u64;
            (*vol).root_start = heap_off as u64;
            (*vol).data_start = heap_off as u64;
            (*vol).fat_type = 32;
            (*vol).root_cluster = root_clus;
            (*vol).cluster_count = nclus;
            (*vol).cache_lba = u64::MAX;
            (*vol).is_exfat = true;
            (*vol).mounted = true;
            exfat_load_root(vol);
            return 0;
        }
        let bps = rd16(boot.add(11)) as u32;
        let spc = *boot.add(13) as u32;
        let reserved = rd16(boot.add(14)) as u32;
        let nfats = *boot.add(16) as u32;
        let root_entries = rd16(boot.add(17)) as u32;
        let tot16 = rd16(boot.add(19)) as u32;
        let fatsz16 = rd16(boot.add(22)) as u32;
        let tot32 = rd32(boot.add(32));
        let fatsz32 = rd32(boot.add(36));
        let root_cluster = if fatsz16 == 0 {
            rd32(boot.add(44))
        } else {
            0
        };
        if boot != saved_cache {
            FreeSysMemory(boot as *mut c_void);
        }
        let is_bps_ok = matches!(bps, 512 | 1024 | 2048 | 4096) && spc != 0 && reserved != 0 && nfats != 0;
        if !is_bps_ok {
            return -1;
        }
        let fat_size = if fatsz16 != 0 { fatsz16 } else { fatsz32 };
        if fat_size == 0 {
            return -1;
        }
        let total = if tot16 != 0 { tot16 } else { tot32 };
        if total == 0 {
            return -1;
        }
        let root_dir_sectors = ((root_entries * 32) + (bps - 1)) / bps;
        let fat_start = reserved as u64;
        let root_start = fat_start + nfats as u64 * fat_size as u64;
        let data_start = root_start + root_dir_sectors as u64;
        let data_sectors = total as u64 - data_start;
        let clusters = (data_sectors / spc as u64) as u32;
        let fat_type = if clusters < 4085 {
            12
        } else if clusters < 65525 {
            16
        } else {
            32
        };
        if fat_type == 32 && root_cluster < 2 {
            return -1;
        }
        (*vol).bd = bd;
        (*vol).bps = bps;
        (*vol).spc = spc;
        (*vol).reserved = reserved;
        (*vol).nfats = nfats;
        (*vol).root_entries = root_entries;
        (*vol).fat_size = fat_size;
        (*vol).fat_start = fat_start;
        (*vol).root_start = root_start;
        (*vol).data_start = data_start;
        (*vol).fat_type = fat_type;
        (*vol).root_cluster = root_cluster;
        (*vol).cluster_count = clusters;
        (*vol).cache_lba = u64::MAX;
        (*vol).is_exfat = false;
        (*vol).mounted = true;
    }
    0
}

// --- FAT chain access ---

/// Read a FAT entry (first FAT).
#[inline(never)]
fn fat_get(vol: *mut Vol, cl: u32) -> u32 {
    unsafe {
        let ft = (*vol).fat_type;
        let off = match ft {
            12 => (cl as u64 * 3) / 2,
            16 => cl as u64 * 2,
            _ => cl as u64 * 4,
        };
        let sec = (*vol).fat_start + off / (*vol).bps as u64;
        let base = vol_read_sector(vol, sec);
        if base.is_null() {
            return 0;
        }
        let b = base.add((off % (*vol).bps as u64) as usize);
        match ft {
            12 => {
                let pair = rd16(b);
                if cl & 1 != 0 {
                    (((pair >> 4) & 0xFFF) as u32)
                } else {
                    ((pair & 0xFFF) as u32)
                }
            }
            16 => rd16(b) as u32,
            _ => {
                let v = rd32(b);
                if (*vol).is_exfat {
                    v
                } else {
                    v & 0x0FFF_FFFF
                }
            }
        }
    }
}

/// Write a FAT entry (all FAT copies).
#[inline(never)]
fn fat_put(vol: *mut Vol, cl: u32, val: u32) -> i32 {
    unsafe {
        let ft = (*vol).fat_type;
        let mask: u32 = if (*vol).is_exfat {
            0xFFFF_FFFF
        } else {
            match ft {
                12 => 0xFFF,
                16 => 0xFFFF,
                _ => 0x0FFF_FFFF,
            }
        };
        let val = val & mask;
        let mut fatno = 0;
        while fatno < (*vol).nfats {
            let off = match ft {
                12 => (cl as u64 * 3) / 2,
                16 => cl as u64 * 2,
                _ => cl as u64 * 4,
            };
            let sec = (*vol).fat_start + fatno as u64 * (*vol).fat_size as u64
                + off / (*vol).bps as u64;
            let in_sec = (off % (*vol).bps as u64) as usize;
            let mut buf = AllocSysMemory(1, (*vol).bps as i32 + 2, core::ptr::null_mut()) as *mut u8;
            if buf.is_null() {
                return -1;
            }
            if vol_read_raw(vol, sec, buf) < 1 {
                FreeSysMemory(buf as *mut c_void);
                return -1;
            }
            let at = buf.add(in_sec);
            match ft {
                12 => {
                    let cur = rd16(at);
                    let newv = if cl & 1 != 0 {
                        (cur & 0x000F) | ((val << 4) as u16)
                    } else {
                        (cur & 0xF000) | (val as u16)
                    };
                    wr16(at, newv);
                    // straddling next sector edge case ignored
                    // (FatFs handles it; clusters are 1.5-byte aligned
                    // and the pair may cross a sector boundary when
                    // in_sec == bps-1 for odd entries).
                    if in_sec + 2 > (*vol).bps as usize {
                        let at2 = buf.add((*vol).bps as usize);
                        let _ = at2;
                    }
                }
                16 => wr16(at, val as u16),
                _ => {
                    if (*vol).is_exfat {
                        wr32(at, val);
                    } else {
                        let cur = rd32(at);
                        wr32(at, (cur & 0xF000_0000) | val);
                    }
                }
            }
            if vol_write_raw(vol, sec, buf) < 1 {
                FreeSysMemory(buf as *mut c_void);
                return -1;
            }
            FreeSysMemory(buf as *mut c_void);
            fatno += 1;
        }
    }
    0
}

/// Find the next cluster in a chain starting at `cl` after `n`
/// steps (0 = cl itself).
#[inline(never)]
fn chain_nth(vol: *mut Vol, cl: u32, n: u32) -> u32 {
    let mut c = cl;
    let mut i = 0;
    while i < n {
        c = fat_get(vol, c);
        if c < 2 || unsafe { (*vol).is_eoc(c) } {
            break;
        }
        i += 1;
    }
    c
}

/// Allocate a free cluster; returns 0 on failure.
#[inline(never)]
fn alloc_cluster(vol: *mut Vol) -> u32 {
    unsafe {
        let max_cl = (*vol).cluster_count + 2;
        let end_val: u32 = match (*vol).fat_type {
            12 => 0xFFF,
            16 => 0xFFFF,
            _ => 0x0FFF_FFFF,
        };
        let mut cl = 2u32;
        while cl < max_cl {
            if fat_get(vol, cl) == 0 {
                // reserve with EOC
                if fat_put(vol, cl, end_val) == 0 {
                    return cl;
                }
                return 0;
            }
            cl += 1;
        }
    }
    0
}

/// Free a whole chain.
#[inline(never)]
fn free_chain(vol: *mut Vol, first: u32) {
    let mut cl = first;
    let mut guard = 0u32;
    while cl >= 2 && !unsafe { (*vol).is_eoc(cl) } && guard < 1_000_000 {
        let nxt = fat_get(vol, cl);
        let _ = fat_put(vol, cl, 0);
        cl = nxt;
        guard += 1;
    }
}

// --- exFAT allocation bitmap ---
//
// exFAT has no cluster-0/1 FAT entries: free space lives in the allocation
// bitmap (root directory entry 0x81), a FAT-chained file of one bit per
// cluster (cluster 2 = bit 0, 1 = used). The helpers here are the base for
// the read-write support (see spec/SPEC-exfat-write-v4.md); the ioman ops
// still reject writes while they are being wired.

/// Scan the exFAT root directory for the allocation bitmap (0x81) and
/// upcase table (0x82) entries.
fn exfat_load_root(vol: *mut Vol) {
    unsafe {
        let total = dir_entry_count(vol, (*vol).root_cluster);
        let mut raw = [0u8; 32];
        let mut i = 0;
        while i < total {
            if read_dir_entry_at(vol, (*vol).root_cluster, i, raw.as_mut_ptr()) < 0 {
                break;
            }
            match raw[0] {
                0x00 => break,
                0x81 => {
                    (*vol).bitmap_cluster = rd32(raw.as_ptr().add(20));
                    (*vol).bitmap_len = rd32(raw.as_ptr().add(24)) as u64;
                }
                0x82 => {
                    (*vol).upcase_cluster = rd32(raw.as_ptr().add(20));
                    (*vol).upcase_len = rd32(raw.as_ptr().add(24));
                }
                _ => {}
            }
            i += 1;
        }
        if (*vol).bitmap_cluster < 2 || (*vol).bitmap_len == 0 {
            // No usable bitmap: keep the volume read-only.
            (*vol).bitmap_cluster = 0;
            (*vol).bitmap_len = 0;
        }
    }
}

/// Read (set = None) or update (set = Some) the bitmap bit of cluster
/// `cl`. Returns the previous bit value (0/1) or -1 on error.
fn exfat_bitmap_bit(vol: *mut Vol, cl: u32, set: Option<bool>) -> i32 {
    unsafe {
        if (*vol).bitmap_cluster < 2 || cl < 2 {
            return -1;
        }
        let off = (cl - 2) as u64 / 8;
        if off >= (*vol).bitmap_len {
            return -1;
        }
        let cbytes = (*vol).cluster_bytes() as u64;
        let bclus = chain_nth(vol, (*vol).bitmap_cluster, (off / cbytes) as u32);
        if bclus < 2 || (*vol).is_eoc(bclus) {
            return -1;
        }
        let in_cluster = off % cbytes;
        let abs = (*vol).clst2sect(bclus) + in_cluster / (*vol).bps as u64;
        let in_sec = (in_cluster % (*vol).bps as u64) as usize;
        let bps = (*vol).bps as usize;
        let buf = AllocSysMemory(1, bps as i32, core::ptr::null_mut()) as *mut u8;
        if buf.is_null() {
            return -1;
        }
        if vol_read_raw(vol, abs, buf) < 1 {
            FreeSysMemory(buf as *mut c_void);
            return -1;
        }
        (*vol).cache_lba = u64::MAX;
        let byte = buf.add(in_sec);
        let bit = 1u8 << ((cl - 2) & 7);
        let used = (*byte & bit) != 0;
        if let Some(v) = set {
            if v {
                *byte |= bit;
            } else {
                *byte &= !bit;
            }
            if vol_write_raw(vol, abs, buf) < 1 {
                FreeSysMemory(buf as *mut c_void);
                return -1;
            }
            (*vol).cache_lba = u64::MAX;
        }
        FreeSysMemory(buf as *mut c_void);
        used as i32
    }
}

/// Allocate one exFAT cluster from the bitmap; 0 on failure.
fn exfat_alloc_cluster(vol: *mut Vol) -> u32 {
    unsafe {
        if (*vol).bitmap_cluster < 2 {
            return 0;
        }
        let max_cl = (*vol).cluster_count + 2;
        let mut cl = 2u32;
        while cl < max_cl {
            if exfat_bitmap_bit(vol, cl, None) == 0 && exfat_bitmap_bit(vol, cl, Some(true)) == 0 {
                return cl;
            }
            cl += 1;
        }
    }
    0
}

/// Release one exFAT cluster in the bitmap.
fn exfat_free_cluster(vol: *mut Vol, cl: u32) {
    let _ = exfat_bitmap_bit(vol, cl, Some(false));
}

/// Free the clusters of an exFAT file: `size` bytes starting at
/// `first`. Contiguous (NoFatChain) files are freed by index; FAT
/// chains are walked and their FAT entries cleared.
#[inline(never)]
fn exfat_free_file_chain(vol: *mut Vol, first: u32, size: u32, contiguous: bool) {
    unsafe {
        if first < 2 {
            return;
        }
        if contiguous {
            let cb = (*vol).cluster_bytes();
            let mut n = (size + cb - 1) / cb;
            if n == 0 {
                n = 1;
            }
            let mut k = 0;
            while k < n {
                exfat_free_cluster(vol, first + k);
                k += 1;
            }
            return;
        }
        let mut cl = first;
        let mut guard = 0u32;
        while cl >= 2 && !(*vol).is_eoc(cl) && guard < 1_000_000 {
            let nxt = fat_get(vol, cl);
            exfat_free_cluster(vol, cl);
            let _ = fat_put(vol, cl, 0);
            cl = nxt;
            guard += 1;
        }
    }
}

/// UTF-16 upcase of `c` through the volume upcase table (0x82);
/// ASCII folds when the table is absent or out of range.
#[inline(never)]
fn exfat_upcase(vol: *mut Vol, c: u16) -> u16 {
    unsafe {
        if c < 0x80 {
            if c >= b'a' as u16 && c <= b'z' as u16 {
                return c - 32;
            }
            return c;
        }
        if (*vol).upcase_cluster < 2 || (*vol).upcase_len < 2 {
            return c;
        }
        let idx = (c as u32) * 2;
        if idx + 1 >= (*vol).upcase_len {
            return c;
        }
        let cbytes = (*vol).cluster_bytes() as u64;
        let bclus = chain_nth(vol, (*vol).upcase_cluster, (idx as u64 / cbytes) as u32);
        if bclus < 2 || (*vol).is_eoc(bclus) {
            return c;
        }
        let in_cluster = idx as u64 % cbytes;
        let abs = (*vol).clst2sect(bclus) + in_cluster / (*vol).bps as u64;
        let in_sec = (in_cluster % (*vol).bps as u64) as usize;
        let base = vol_read_sector(vol, abs);
        if base.is_null() {
            return c;
        }
        rd16(base.add(in_sec))
    }
}

/// exFAT name hash (File Name Hash in the stream entry): rotated
/// sum over the upcased UTF-16 name. Input names are byte strings;
/// each byte is one UTF-16 code unit (documented ASCII/Latin-1
/// deviation matching the lossy read path).
#[inline(never)]
fn exfat_hash_name(vol: *mut Vol, name: *const u8, len: usize) -> u16 {
    let mut hash: u16 = 0;
    let mut i = 0;
    while i < len {
        let c = exfat_upcase(vol, unsafe { *name.add(i) } as u16);
        hash = (hash >> 1) | ((hash & 1) << 15);
        hash = hash.wrapping_add(c & 0xFF);
        hash = (hash >> 1) | ((hash & 1) << 15);
        hash = hash.wrapping_add(c >> 8);
        i += 1;
    }
    hash
}

/// exFAT entry-set checksum: rotate-right-1-and-add over every
/// byte of the set, skipping the checksum field itself (bytes 2/3
/// of the primary entry).
#[inline(never)]
fn exfat_set_checksum(set: *const u8, entries: u32) -> u16 {
    let mut sum: u16 = 0;
    let mut i = 0;
    let total = entries as usize * 32;
    while i < total {
        if i != 2 && i != 3 {
            sum = (sum >> 1) | ((sum & 1) << 15);
            sum = sum.wrapping_add(unsafe { *set.add(i) } as u16);
        }
        i += 1;
    }
    sum
}

/// Maximum name entries we emit: `exfat_find_in_dir` accepts at
/// most 18 secondary entries (2 + 16 name entries = 240 chars).
const EXFAT_MAX_NAME: usize = 240;

/// Build an exFAT entry set (0x85 primary, 0xC0 stream, 0xC1
/// names) for `name` (NUL-terminated, <= 240 bytes). `out` must
/// hold at least 19*32 bytes. Returns the total entry count, or 0
/// when the name does not fit.
#[inline(never)]
fn exfat_build_set(
    vol: *mut Vol,
    name: *const u8,
    attr: u16,
    first_cluster: u32,
    data_len: u64,
    valid_len: u64,
    no_fat_chain: bool,
    out: *mut u8,
) -> u32 {
    unsafe {
        let mut len = 0usize;
        while len < 256 && *name.add(len) != 0 {
            len += 1;
        }
        if len == 0 || len > EXFAT_MAX_NAME {
            return 0;
        }
        let name_entries = (len + 14) / 15;
        let nsec = 1 + name_entries; // stream + name entries
        let total = 1 + nsec;
        core::ptr::write_bytes(out, 0, total * 32);
        // Primary directory entry (0x85).
        *out = ET_FILEDIR;
        *out.add(1) = nsec as u8;
        wr16(out.add(4), attr);
        // Stream extension (0xC0).
        let s = out.add(32);
        *s = ET_STREAM;
        *s.add(1) = 1 | if no_fat_chain { 2 } else { 0 };
        *s.add(3) = len as u8;
        wr16(s.add(4), exfat_hash_name(vol, name, len));
        wr32(s.add(8), valid_len as u32);
        wr32(s.add(12), (valid_len >> 32) as u32);
        wr32(s.add(20), first_cluster);
        wr32(s.add(24), data_len as u32);
        wr32(s.add(28), (data_len >> 32) as u32);
        // Name entries (0xC1), UTF-16LE, NUL padded.
        let mut k = 0;
        while k < name_entries {
            let base = out.add(64 + k * 32);
            *base = ET_FILENAME;
            *base.add(1) = 0;
            let mut j = 0;
            while j < 15 {
                let idx = k * 15 + j;
                let unit = if idx < len { *name.add(idx) as u16 } else { 0 };
                wr16(base.add(2 + j * 2), unit);
                j += 1;
            }
            k += 1;
        }
        wr16(out.add(2), exfat_set_checksum(out, total as u32));
        total as u32
    }
}

/// Write a built entry set starting at flat directory `index`.
#[inline(never)]
fn exfat_write_set(vol: *mut Vol, dir_cluster: u32, index: u32, set: *const u8, entries: u32) -> i32 {
    let mut i = 0;
    while i < entries {
        if write_dir_entry_at(vol, dir_cluster, index + i, unsafe { set.add(i as usize * 32) }) < 0 {
            return -1;
        }
        i += 1;
    }
    0
}

/// Append a zeroed cluster to a directory chain.
#[inline(never)]
fn exfat_dir_extend(vol: *mut Vol, dir_cluster: u32) -> i32 {
    unsafe {
        let mut cl = dir_cluster;
        let mut guard = 0u32;
        loop {
            let nxt = fat_get(vol, cl);
            if nxt < 2 || (*vol).is_eoc(nxt) {
                break;
            }
            cl = nxt;
            guard += 1;
            if guard > 1_000_000 {
                return -1;
            }
        }
        let nc = exfat_alloc_cluster(vol);
        if nc == 0 {
            return -1;
        }
        if fat_put(vol, cl, nc) < 0 {
            exfat_free_cluster(vol, nc);
            return -1;
        }
        let _ = fat_put(vol, nc, 0xFFFF_FFFF);
        if zero_cluster(vol, nc) < 0 {
            return -1;
        }
    }
    0
}

/// Find `n` consecutive free entries in a directory (extending it
/// by one cluster when the tail is too short). Fills `loc.index`.
#[inline(never)]
fn exfat_find_free_run(vol: *mut Vol, dir_cluster: u32, n: u32, loc: *mut DirLoc) -> i32 {
    unsafe {
        let mut extended = false;
        loop {
            let total = dir_entry_count(vol, dir_cluster);
            let per = ((*vol).bps / 32) as u32;
            let mut run = 0u32;
            let mut i = 0u32;
            while i < total {
                let sector = dir_next_sector(vol, dir_cluster, i / per);
                let mut raw = [0u8; 32];
                if dir_read_entry(vol, sector, i % per, raw.as_mut_ptr()) < 0 {
                    return -1;
                }
                if raw[0] == 0 {
                    // Terminator: the rest of the directory is free.
                    if total - i >= n {
                        (*loc).sector = sector;
                        (*loc).offset = (i % per) * 32;
                        (*loc).index = i;
                        (*loc).dir_cluster = dir_cluster;
                        (*loc).raw = [0; 32];
                        return 0;
                    }
                    break;
                }
                if raw[0] == 0xE5 {
                    run += 1;
                    if run >= n {
                        let start = i + 1 - n;
                        (*loc).sector = dir_next_sector(vol, dir_cluster, start / per);
                        (*loc).offset = (start % per) * 32;
                        (*loc).index = start;
                        (*loc).dir_cluster = dir_cluster;
                        (*loc).raw = [0; 32];
                        return 0;
                    }
                } else {
                    run = 0;
                }
                i += 1;
            }
            if extended || exfat_dir_extend(vol, dir_cluster) < 0 {
                return -1;
            }
            extended = true;
        }
    }
}

/// Recompute and store the set checksum of the entry set whose
/// primary entry is at flat `index`.
#[inline(never)]
fn exfat_rechecksum(vol: *mut Vol, dir_cluster: u32, index: u32) -> i32 {
    unsafe {
        let mut prim = [0u8; 32];
        if read_dir_entry_at(vol, dir_cluster, index, prim.as_mut_ptr()) < 0 || prim[0] != ET_FILEDIR {
            return -1;
        }
        let nsec = prim[1] as u32;
        if nsec >= 19 {
            return -1;
        }
        let mut set = [0u8; 19 * 32];
        let mut i = 0u32;
        while i <= nsec && i < 19 {
            if read_dir_entry_at(vol, dir_cluster, index + i, set.as_mut_ptr().add(i as usize * 32)) < 0 {
                return -1;
            }
            i += 1;
        }
        let sum = exfat_set_checksum(set.as_ptr(), i);
        wr16(set.as_mut_ptr().add(2), sum);
        write_dir_entry_at(vol, dir_cluster, index, set.as_ptr())
    }
}

// --- directory walking ---

/// A located dirent.
struct DirLoc {
    /// Absolute sector of the entry.
    sector: u64,
    /// Byte offset within the sector.
    offset: u32,
    /// Raw entry copy (32 bytes).
    raw: [u8; 32],
    /// Cluster containing the directory (0 for FAT12/16 root).
    dir_cluster: u32,
    /// Index within directory (for readdir continuation).
    index: u32,
}

/// Read the entry at (`sector`, `index_in_sector`) into `raw`.
#[inline(never)]
fn dir_read_entry(vol: *mut Vol, sector: u64, idx: u32, raw: *mut u8) -> i32 {
    unsafe {
        let base = vol_read_sector(vol, sector);
        if base.is_null() {
            return -1;
        }
        core::ptr::copy_nonoverlapping(base.add((idx * 32) as usize), raw, 32);
    }
    0
}

/// Next sector in a directory chain walk. For FAT12/16 root,
/// sectors are linear; for subdirs/FAT32-root, follow clusters.
#[inline(never)]
fn dir_next_sector(vol: *mut Vol, dir_cluster: u32, sector_in_dir: u32) -> u64 {
    unsafe {
        if (*vol).fat_type != 32 && dir_cluster == 0 {
            return (*vol).root_start + sector_in_dir as u64;
        }
        let cl = chain_nth(vol, dir_cluster, sector_in_dir / (*vol).spc);
        let within = sector_in_dir % (*vol).spc;
        (*vol).clst2sect(cl) + within as u64
    }
}

/// Directory entry count (entries) for a dir start cluster (0 = root12/16).
#[inline(never)]
fn dir_entry_count(vol: *mut Vol, dir_cluster: u32) -> u32 {
    unsafe {
        if (*vol).fat_type != 32 && dir_cluster == 0 {
            return (*vol).root_entries;
        }
        let mut count: u32 = 0;
        let mut cl = dir_cluster;
        let mut guard = 0;
        while cl >= 2 && !(*vol).is_eoc(cl) && guard < 100000 {
            count += (*vol).spc * ((*vol).bps / 32);
            cl = fat_get(vol, cl);
            guard += 1;
        }
        if cl >= 2 {
            count += (*vol).spc * ((*vol).bps / 32);
        }
        count
    }
}

/// Format an 8.3 name from a raw dirent.
#[inline(never)]
fn fmt83(raw: *const u8, out: *mut u8) -> usize {
    unsafe {
        let mut n = 0;
        let mut i = 0;
        while i < 8 && *raw.add(i) != b' ' {
            if *raw.add(i) == 0x05 {
                *out.add(n) = 0xE5;
            } else {
                *out.add(n) = *raw.add(i);
            }
            n += 1;
            i += 1;
        }
        let mut j = 8;
        let mut has_ext = false;
        while j < 11 {
            if *raw.add(j) != b' ' {
                has_ext = true;
                break;
            }
            j += 1;
        }
        if has_ext {
            *out.add(n) = b'.';
            n += 1;
            let mut j = 8;
            while j < 11 && *raw.add(j) != b' ' {
                *out.add(n) = *raw.add(j);
                n += 1;
                j += 1;
            }
        }
        *out.add(n) = 0;
        n
    }
}

/// Case-insensitive ASCII compare of NUL-terminated strings.
#[inline(never)]
fn eq_ci(a: *const u8, b: *const u8) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            let cb = *b.add(i);
            let la = if ca >= b'A' && ca <= b'Z' { ca + 32 } else { ca };
            let lb = if cb >= b'A' && cb <= b'Z' { cb + 32 } else { cb };
            if la != lb {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}

/// Assemble an LFN from preceding LFN entries ending at raw index
/// `end_idx` within the directory. Simplified: scans backwards
/// from the entry before `plain` collecting up to 20 LFN parts.
#[inline(never)]
fn assemble_lfn(
    vol: *mut Vol,
    dir_cluster: u32,
    plain_sector: u64,
    plain_idx: u32,
    out: *mut u8,
) -> usize {
    unsafe {
        // Check the entry just before plain for LFN sequence.
        let mut name = [0u8; 256];
        let mut parts: [[u8; 13]; 20] = [[0; 13]; 20];
        let mut part_count = 0usize;
        let mut sector = plain_sector;
        let mut idx = plain_idx;
        let per_sector = ((*vol).bps / 32) as u32;
        loop {
            if idx == 0 {
                // previous sector/entry handled by caller signal:
                // (root linear or chain step)
                if (*vol).fat_type != 32 && dir_cluster == 0 {
                    if sector == (*vol).root_start {
                        break;
                    }
                    sector -= 1;
                    idx = per_sector - 1;
                } else {
                    // previous sector within same cluster stepping is
                    // complex; only handle same-cluster sequences and
                    // stop at cluster boundaries (common case: LFN and
                    // its 8.3 entry share a sector).
                    break;
                }
            } else {
                idx -= 1;
            }
            let mut raw = [0u8; 32];
            if dir_read_entry(vol, sector, idx, raw.as_mut_ptr()) < 0 {
                break;
            }
            if raw[11] != 0x0F || raw[0] == 0xE5 || raw[0] == 0 {
                break;
            }
            let seq = raw[0] & 0x1F;
            if seq == 0 || seq as usize > 20 {
                break;
            }
            let slot = (seq - 1) as usize;
            if slot >= 20 {
                break;
            }
            let mut k = 0;
            for &off in &[1usize, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30] {
                parts[slot][k] = raw[off];
                k += 1;
            }
            part_count = part_count.max(slot + 1);
            if raw[0] & 0x40 != 0 {
                // last-part marker reached when walking backwards;
                // continue collecting earlier parts
            }
            if idx == 0 && sector == plain_sector && plain_idx > 0 {
                break;
            }
            if plain_idx == 0 {
                break;
            }
        }
        if part_count == 0 {
            return 0;
        }
        let mut n = 0;
        let mut s = 0;
        while s < part_count {
            let mut k = 0;
            while k < 13 {
                let c = parts[s][k];
                if c == 0 || c == 0xFF {
                    name[n] = 0;
                    core::ptr::copy_nonoverlapping(name.as_ptr(), out, n + 1);
                    return n;
                }
                name[n] = c;
                n += 1;
                k += 1;
            }
            s += 1;
        }
        name[n] = 0;
        core::ptr::copy_nonoverlapping(name.as_ptr(), out, n + 1);
        n
    }
}

/// Read the directory entry at flat `index` within a directory.
#[inline(never)]
fn read_dir_entry_at(vol: *mut Vol, dir_cluster: u32, index: u32, raw: *mut u8) -> i32 {
    unsafe {
        let per = ((*vol).bps / 32) as u32;
        if per == 0 {
            return -1;
        }
        let sector = dir_next_sector(vol, dir_cluster, index / per);
        dir_read_entry(vol, sector, index % per, raw)
    }
}

/// Gather an exFAT file name from the `ET_FILENAME` entries
/// starting at `name_index`, narrowing UTF-16LE lossily to
/// ASCII (non-ASCII codepoints become `?` — documented read
/// deviation). Returns the character count; `out` is
/// NUL-terminated (caller buffer is 256 bytes).
#[inline(never)]
fn exfat_gather_name(
    vol: *mut Vol,
    dir_cluster: u32,
    name_index: u32,
    num_name: u8,
    out: *mut u8,
) -> usize {
    unsafe {
        let mut n = 0usize;
        let mut remaining = num_name as usize;
        let mut idx = name_index;
        while remaining > 0 {
            let mut raw = [0u8; 32];
            if read_dir_entry_at(vol, dir_cluster, idx, raw.as_mut_ptr()) < 0 || raw[0] != ET_FILENAME {
                break;
            }
            idx += 1;
            let mut k = 0;
            while k < 15 && remaining > 0 && n < 255 {
                let lo = raw[2 + k * 2];
                let hi = raw[3 + k * 2];
                if lo == 0 && hi == 0 {
                    remaining = 0;
                    break;
                }
                *out.add(n) = if hi == 0 && lo < 0x80 { lo } else { b'?' };
                n += 1;
                remaining -= 1;
                k += 1;
            }
        }
        *out.add(n) = 0;
        n
    }
}

/// Synthesize a FAT-style dirent (in `synth`) from an exFAT
/// file+stream pair so the stat/open machinery works unchanged:
/// attr byte at 11, first cluster at 20/26, size at 28, FAT
/// date/time words at 16/14 (exFAT timestamp packs date in the
/// high half). Byte 12 (FAT NTRes, unused by `fill_stat`)
/// carries the stream GeneralSecondaryFlags for `fs_open`.
#[inline(never)]
fn exfat_synth_raw(file_raw: *const u8, stream_raw: *const u8, synth: *mut u8) {
    unsafe {
        core::ptr::write_bytes(synth, 0, 32);
        *synth.add(11) = (rd16(file_raw.add(4)) & 0x37) as u8;
        *synth.add(12) = *stream_raw.add(1);
        let fc = rd32(stream_raw.add(20));
        wr16(synth.add(20), (fc >> 16) as u16);
        wr16(synth.add(26), fc as u16);
        wr32(synth.add(28), rd32(stream_raw.add(24)));
        // Valid data length in an unused FAT dirent slot.
        wr32(synth.add(24), rd32(stream_raw.add(8)));
        let mtime = rd32(file_raw.add(12));
        wr16(synth.add(14), mtime as u16);
        wr16(synth.add(16), (mtime >> 16) as u16);
    }
}

/// exFAT `find_in_dir`: walks entry sets (0x85 file primary +
/// 0xC0 stream + 0xC1 name secondaries), skipping bitmap/
/// upcase/label primaries and deleted entries. Fills `loc`
/// with a synthesized FAT-style dirent on hit.
#[inline(never)]
fn exfat_find_in_dir(vol: *mut Vol, dir_cluster: u32, name: *const u8, loc: *mut DirLoc) -> i32 {
    unsafe {
        let total = dir_entry_count(vol, dir_cluster);
        let per = ((*vol).bps / 32) as u32;
        if per == 0 {
            return -1;
        }
        let mut i = 0u32;
        while i < total {
            let mut raw = [0u8; 32];
            if read_dir_entry_at(vol, dir_cluster, i, raw.as_mut_ptr()) < 0 {
                return -1;
            }
            let t = raw[0];
            if t == 0 {
                break;
            }
            if t != ET_FILEDIR {
                i += 1;
                continue;
            }
            let numsec = raw[1] as u32;
            if numsec < 2 || numsec > 18 {
                i += 1;
                continue;
            }
            let mut sraw = [0u8; 32];
            if read_dir_entry_at(vol, dir_cluster, i + 1, sraw.as_mut_ptr()) < 0 || sraw[0] != ET_STREAM {
                i += 1;
                continue;
            }
            let mut namebuf = [0u8; 256];
            exfat_gather_name(vol, dir_cluster, i + 2, sraw[3], namebuf.as_mut_ptr());
            if eq_ci(namebuf.as_ptr(), name) {
                let sector = dir_next_sector(vol, dir_cluster, i / per);
                (*loc).sector = sector;
                (*loc).offset = (i % per) * 32;
                (*loc).index = i;
                (*loc).dir_cluster = dir_cluster;
                exfat_synth_raw(raw.as_ptr(), sraw.as_ptr(), (*loc).raw.as_mut_ptr());
                return 0;
            }
            i += 1 + numsec;
        }
    }
    -1
}

/// Find `name` (single component) in directory `dir_cluster`
/// (0 = root for FAT12/16). Fills `loc` on hit.
#[inline(never)]
fn find_in_dir(vol: *mut Vol, dir_cluster: u32, name: *const u8, loc: *mut DirLoc) -> i32 {
    unsafe {
        if (*vol).is_exfat {
            return exfat_find_in_dir(vol, dir_cluster, name, loc);
        }
        let total = dir_entry_count(vol, dir_cluster);
        let per_sector = ((*vol).bps / 32) as u32;
        let mut name83 = [0u8; 32];
        fmt83_from_component(name, name83.as_mut_ptr());
        let mut i = 0u32;
        while i < total {
            let sector = dir_next_sector(vol, dir_cluster, i / per_sector);
            let idx = i % per_sector;
            let mut raw = [0u8; 32];
            if dir_read_entry(vol, sector, idx, raw.as_mut_ptr()) < 0 {
                return -1;
            }
            let first = raw[0];
            if first == 0 {
                break;
            }
            if first == 0xE5 || raw[11] == AM_VOL || raw[11] == 0x0F {
                i += 1;
                continue;
            }
            let mut cand = [0u8; 64];
            fmt83(raw.as_ptr(), cand.as_mut_ptr());
            let mut matched = eq_ci(cand.as_ptr(), name);
            if !matched {
                // LFN compare
                let mut lfn = [0u8; 256];
                let ln = assemble_lfn(vol, dir_cluster, sector, idx, lfn.as_mut_ptr());
                if ln > 0 && eq_ci(lfn.as_ptr(), name) {
                    matched = true;
                }
            }
            if matched {
                (*loc).sector = sector;
                (*loc).offset = idx * 32;
                (*loc).raw = raw;
                (*loc).dir_cluster = dir_cluster;
                (*loc).index = i;
                return 0;
            }
            let _ = name83;
            i += 1;
        }
    }
    -1
}

/// Build the uppercase 8.3 comparison form of a path component.
#[inline(never)]
fn fmt83_from_component(name: *const u8, out: *mut u8) {
    unsafe {
        // split on last '.' (extension), uppercase, strip spaces
        let mut base_len = 0usize;
        let mut dot = 0usize;
        let mut i = 0;
        let mut has_dot = false;
        while *name.add(i) != 0 {
            if *name.add(i) == b'.' {
                dot = i;
                has_dot = true;
            }
            i += 1;
        }
        let base_end = if has_dot { dot } else { i };
        let mut n = 0;
        let mut k = 0;
        while k < base_end && n < 8 {
            let c = *name.add(k);
            *out.add(n) = if c >= b'a' && c <= b'z' { c - 32 } else { c };
            n += 1;
            k += 1;
        }
        while n < 8 {
            *out.add(n) = b' ';
            n += 1;
        }
        let mut e = 0;
        if has_dot {
            let mut k = dot + 1;
            while *name.add(k) != 0 && e < 3 {
                let c = *name.add(k);
                *out.add(8 + e) = if c >= b'a' && c <= b'z' { c - 32 } else { c };
                e += 1;
                k += 1;
            }
        }
        while 8 + e < 11 {
            *out.add(8 + e) = b' ';
            e += 1;
        }
        *out = *out;
    }
    let _ = out;
}


// --- path resolution + file engine ---

/// Split the next path component; returns component length.
#[inline(never)]
fn next_component(path: *const u8, out: *mut u8, cap: usize) -> usize {
    unsafe {
        let mut i = 0;
        let mut n = 0;
        while i < cap - 1 {
            let c = *path.add(i);
            if c == 0 || c == b'/' || c == b'\\' {
                break;
            }
            *out.add(n) = c;
            n += 1;
            i += 1;
        }
        *out.add(n) = 0;
        i
    }
}

/// Resolve a full path to a dirent. Returns 0 and fills `loc` on
/// hit, -1 otherwise. `dir_cluster_out` receives the parent dir
/// cluster (0 = FAT12/16 root, root_cluster for FAT32).
#[inline(never)]
fn resolve_path(vol: *mut Vol, path: *const u8, loc: *mut DirLoc) -> i32 {
    unsafe {
        let mut dir_cluster = if (*vol).fat_type == 32 {
            (*vol).root_cluster
        } else {
            0
        };
        let mut p = path;
        // skip volume prefix "N:" and leading separators
        if *p != 0 && *p.add(1) == b':' {
            p = p.add(2);
        }
        while *p == b'/' || *p == b'\\' {
            p = p.add(1);
        }
        let mut comp = [0u8; 256];
        loop {
            let used = next_component(p, comp.as_mut_ptr(), 256);
            if used == 0 {
                return -1;
            }
            let rest = p.add(used);
            let is_last = {
                let mut q = rest;
                while *q == b'/' || *q == b'\\' {
                    q = q.add(1);
                }
                *q == 0
            };
            if find_in_dir(vol, dir_cluster, comp.as_ptr(), loc) < 0 {
                return -1;
            }
            if is_last {
                return 0;
            }
            // descend
            if (*loc).raw[11] & AM_DIR == 0 {
                return -1;
            }
            let cl = entry_cluster((*loc).raw.as_ptr());
            dir_cluster = cl;
            p = rest;
            while *p == b'/' || *p == b'\\' {
                p = p.add(1);
            }
            if *p == 0 {
                return -1;
            }
        }
    }
}

/// First cluster of a dirent (32-bit field at offset 20<<16 | 26).
#[inline(always)]
fn entry_cluster(raw: *const u8) -> u32 {
    unsafe { ((rd16(raw.add(20)) as u32) << 16) | rd16(raw.add(26)) as u32 }
}
#[inline(always)]
fn entry_size(raw: *const u8) -> u32 {
    unsafe { rd32(raw.add(28)) }
}

/// Parent directory of `path` (component-wise): fills `parent_out`
/// with the dir cluster and `name_out` with the last component.
/// Returns 0 on success.
#[inline(never)]
fn split_parent(vol: *mut Vol, path: *const u8, name_out: *mut u8) -> (i32, u32) {
    unsafe {
        let mut dir_cluster = if (*vol).fat_type == 32 {
            (*vol).root_cluster
        } else {
            0
        };
        let mut p = path;
        if *p != 0 && *p.add(1) == b':' {
            p = p.add(2);
        }
        while *p == b'/' || *p == b'\\' {
            p = p.add(1);
        }
        let mut comp = [0u8; 256];
        loop {
            let used = next_component(p, comp.as_mut_ptr(), 256);
            if used == 0 {
                return (-1, 0);
            }
            let rest = p.add(used);
            let mut q = rest;
            while *q == b'/' || *q == b'\\' {
                q = q.add(1);
            }
            if *q == 0 {
                let mut k = 0;
                while comp[k] != 0 {
                    *name_out.add(k) = comp[k];
                    k += 1;
                }
                *name_out.add(k) = 0;
                return (0, dir_cluster);
            }
            let mut loc = DirLoc {
                sector: 0,
                offset: 0,
                raw: [0; 32],
                dir_cluster: 0,
                index: 0,
            };
            if find_in_dir(vol, dir_cluster, comp.as_ptr(), &mut loc) < 0 {
                return (-1, 0);
            }
            if loc.raw[11] & AM_DIR == 0 {
                return (-1, 0);
            }
            dir_cluster = entry_cluster(loc.raw.as_ptr());
            p = q;
        }
    }
}

/// Find a free dirent slot in a directory; returns loc or -1.
#[inline(never)]
fn find_free_slot(vol: *mut Vol, dir_cluster: u32, loc: *mut DirLoc) -> i32 {
    unsafe {
        let total = dir_entry_count(vol, dir_cluster);
        let per_sector = ((*vol).bps / 32) as u32;
        let mut i = 0u32;
        while i < total {
            let sector = dir_next_sector(vol, dir_cluster, i / per_sector);
            let idx = i % per_sector;
            let mut raw = [0u8; 32];
            if dir_read_entry(vol, sector, idx, raw.as_mut_ptr()) < 0 {
                return -1;
            }
            if raw[0] == 0xE5 || raw[0] == 0 {
                (*loc).sector = sector;
                (*loc).offset = idx * 32;
                (*loc).raw = raw;
                (*loc).dir_cluster = dir_cluster;
                (*loc).index = i;
                return 0;
            }
            i += 1;
        }
        // extend directory by one cluster if subdir/FAT32-root
        if (*vol).fat_type == 32 || dir_cluster != 0 {
            let last_cl = chain_nth(vol, dir_cluster, u32::MAX / 2);
            if last_cl >= 2 && (*vol).is_eoc(fat_get(vol, last_cl)) {
                let nc = alloc_cluster(vol);
                if nc == 0 {
                    return -1;
                }
                if fat_put(vol, last_cl, nc) < 0 {
                    return -1;
                }
                // zero the new cluster
                let mut zeros = AllocSysMemory(1, (*vol).cluster_bytes() as i32, core::ptr::null_mut()) as *mut u8;
                if zeros.is_null() {
                    zeros = (*vol).cache;
                    if zeros.is_null() {
                        return -1;
                    }
                    core::ptr::write_bytes(zeros, 0, (*vol).bps as usize);
                    let s0 = (*vol).clst2sect(nc);
                    let mut si = 0;
                    while si < (*vol).spc {
                        if vol_write_raw(vol, s0 + si as u64, zeros) < 1 {
                            return -1;
                        }
                        si += 1;
                    }
                } else {
                    core::ptr::write_bytes(zeros, 0, (*vol).cluster_bytes() as usize);
                    let mut si = 0;
                    while si < (*vol).spc {
                        if vol_write_raw(vol, (*vol).clst2sect(nc) + si as u64, zeros.add(si as usize * (*vol).bps as usize)) < 1 {
                            FreeSysMemory(zeros as *mut c_void);
                            return -1;
                        }
                        si += 1;
                    }
                    FreeSysMemory(zeros as *mut c_void);
                }
                (*loc).sector = (*vol).clst2sect(nc);
                (*loc).offset = 0;
                (*loc).raw = [0; 32];
                (*loc).dir_cluster = dir_cluster;
                (*loc).index = total;
                return 0;
            }
        }
    }
    -1
}

/// Write a 32-byte dirent back at `loc`.
#[inline(never)]
fn write_dirent(vol: *mut Vol, loc: *const DirLoc, raw: *const u8) -> i32 {
    unsafe {
        let mut buf = AllocSysMemory(1, (*vol).bps as i32, core::ptr::null_mut()) as *mut u8;
        if buf.is_null() {
            return -1;
        }
        if vol_read_raw(vol, (*loc).sector, buf) < 1 {
            FreeSysMemory(buf as *mut c_void);
            return -1;
        }
        core::ptr::copy_nonoverlapping(raw, buf.add((*loc).offset as usize), 32);
        let r = vol_write_raw(vol, (*loc).sector, buf);
        FreeSysMemory(buf as *mut c_void);
        if r < 1 {
            return -1;
        }
    }
    0
}

/// Write a 32-byte dirent at flat `index` within a directory.
#[inline(never)]
fn write_dir_entry_at(vol: *mut Vol, dir_cluster: u32, index: u32, raw: *const u8) -> i32 {
    unsafe {
        let per = ((*vol).bps / 32) as u32;
        if per == 0 {
            return -1;
        }
        let sector = dir_next_sector(vol, dir_cluster, index / per);
        let mut buf = AllocSysMemory(1, (*vol).bps as i32, core::ptr::null_mut()) as *mut u8;
        if buf.is_null() {
            return -1;
        }
        if vol_read_raw(vol, sector, buf) < 1 {
            FreeSysMemory(buf as *mut c_void);
            return -1;
        }
        core::ptr::copy_nonoverlapping(raw, buf.add(((index % per) * 32) as usize), 32);
        let r = vol_write_raw(vol, sector, buf);
        FreeSysMemory(buf as *mut c_void);
        if r < 1 {
            return -1;
        }
    }
    0
}

/// Build an 8.3 dirent name from a component (uppercase).
#[inline(never)]
fn make83(name: *const u8, out: *mut u8) {
    unsafe {
        let mut raw = [b' '; 11];
        let mut base_end = 0usize;
        let mut dot: Option<usize> = None;
        let mut i = 0;
        while *name.add(i) != 0 {
            if *name.add(i) == b'.' {
                dot = Some(i);
            }
            i += 1;
        }
        base_end = dot.unwrap_or(i);
        let mut n = 0;
        let mut k = 0;
        while k < base_end && n < 8 {
            let c = *name.add(k);
            raw[n] = if c >= b'a' && c <= b'z' { c - 32 } else { c };
            n += 1;
            k += 1;
        }
        if let Some(d) = dot {
            let mut e = 0;
            let mut k = d + 1;
            while *name.add(k) != 0 && e < 3 {
                let c = *name.add(k);
                raw[8 + e] = if c >= b'a' && c <= b'z' { c - 32 } else { c };
                e += 1;
                k += 1;
            }
        }
        core::ptr::copy_nonoverlapping(raw.as_ptr(), out, 11);
    }
}

/// Zero a cluster on the device.
#[inline(never)]
fn zero_cluster(vol: *mut Vol, cl: u32) -> i32 {
    unsafe {
        let mut zeros = AllocSysMemory(1, (*vol).cluster_bytes() as i32, core::ptr::null_mut()) as *mut u8;
        if zeros.is_null() {
            return -1;
        }
        core::ptr::write_bytes(zeros, 0, (*vol).cluster_bytes() as usize);
        let s0 = (*vol).clst2sect(cl);
        let mut si = 0;
        let mut r = 0;
        while si < (*vol).spc {
            r = vol_write_raw(vol, s0 + si as u64, zeros.add(si as usize * (*vol).bps as usize));
            if r < 1 {
                break;
            }
            si += 1;
        }
        FreeSysMemory(zeros as *mut c_void);
        if r < 1 {
            return -1;
        }
    }
    0
}

// --- file object operations ---

/// exFAT dirent flush: update the stream extension entry
/// (flags, valid data length, first cluster, data length) and
/// recompute the entry-set checksum.
#[inline(never)]
fn exfat_flush_dirent(vol: *mut Vol, f: *mut FatFile) {
    unsafe {
        let mut stream = [0u8; 32];
        if read_dir_entry_at(vol, (*f).dir_cluster, (*f).dir_index + 1, stream.as_mut_ptr()) < 0
            || stream[0] != ET_STREAM
        {
            return;
        }
        stream[1] = (stream[1] & 1) | if (*f).contiguous { 2 } else { 0 };
        wr32(stream.as_mut_ptr().add(8), (*f).valid_size);
        wr32(stream.as_mut_ptr().add(12), 0);
        wr32(stream.as_mut_ptr().add(20), (*f).first_cluster);
        wr32(stream.as_mut_ptr().add(24), (*f).size);
        wr32(stream.as_mut_ptr().add(28), 0);
        if write_dir_entry_at(vol, (*f).dir_cluster, (*f).dir_index + 1, stream.as_ptr()) < 0 {
            return;
        }
        let _ = exfat_rechecksum(vol, (*f).dir_cluster, (*f).dir_index);
    }
}

#[inline(never)]
fn file_flush_dirent(vol: *mut Vol, f: *mut FatFile) {
    unsafe {
        if (*vol).is_exfat {
            exfat_flush_dirent(vol, f);
            return;
        }
        let mut loc = DirLoc {
            sector: (*f).dir_sector,
            offset: (*f).dir_index * 32,
            raw: [0; 32],
            dir_cluster: (*f).dir_cluster,
            index: (*f).dir_index,
        };
        if dir_read_entry(vol, loc.sector, (*f).dir_index, loc.raw.as_mut_ptr()) < 0 {
            return;
        }
        wr32(loc.raw.as_mut_ptr().add(28), (*f).size);
        let cl = (*f).first_cluster;
        wr16(loc.raw.as_mut_ptr().add(20), (cl >> 16) as u16);
        wr16(loc.raw.as_mut_ptr().add(26), cl as u16);
        let _ = write_dirent(vol, &loc, loc.raw.as_ptr());
    }
}

/// Seek supporting helper: move fptr to `pos`, updating cur_cluster.
#[inline(never)]
fn file_seek_to(vol: *mut Vol, f: *mut FatFile, pos: u32) {
    unsafe {
        let cb = (*vol).cluster_bytes();
        let target_cl_idx = pos / cb;
        (*f).fptr = pos;
        if (*f).contiguous {
            // exFAT NoFatChain: cluster = first + index, no FAT walk.
            (*f).cur_cluster = (*f).first_cluster + target_cl_idx;
            return;
        }
        if target_cl_idx == 0 {
            (*f).cur_cluster = (*f).first_cluster;
            return;
        }
        let cur_idx = if (*f).first_cluster == 0 {
            0
        } else {
            // approximate current index from fptr before seek is
            // unreliable; walk from first cluster
            0
        };
        let _ = cur_idx;
        (*f).cur_cluster = chain_nth(vol, (*f).first_cluster, target_cl_idx);
    }
}

#[inline(never)]
fn file_read(vol: *mut Vol, f: *mut FatFile, buf: *mut u8, size: i32) -> i32 {
    unsafe {
        if size <= 0 {
            return 0;
        }
        let mut remain = size as u32;
        if (*f).fptr >= (*f).size {
            return 0;
        }
        if (remain) > (*f).size - (*f).fptr {
            remain = (*f).size - (*f).fptr;
        }
        let cb = (*vol).cluster_bytes();
        let mut done = 0u32;
        while remain > 0 {
            let cl_off = (*f).fptr % cb;
            let cl = if (*f).contiguous {
                (*f).first_cluster + (*f).fptr / cb
            } else {
                (*f).cur_cluster
            };
            if cl < 2 {
                break;
            }
            let sect = (*vol).clst2sect(cl) + (cl_off / (*vol).bps) as u64;
            let sect_base = (cl_off % (*vol).bps) as usize;
            let base = vol_read_sector(vol, sect);
            if base.is_null() {
                break;
            }
            let mut n = ((*vol).bps as usize - sect_base).min(remain as usize);
            core::ptr::copy_nonoverlapping(base.add(sect_base), buf.add(done as usize), n);
            done += n as u32;
            (*f).fptr += n as u32;
            remain -= n as u32;
            if !(*f).contiguous && cl_off + n as u32 >= cb && remain > 0 {
                (*f).cur_cluster = fat_get(vol, cl);
            }
        }
        done as i32
    }
}

/// exFAT write path: extend the cluster chain through the
/// allocation bitmap (keeping NoFatChain contiguous when the next
/// cluster is free, converting to a FAT chain otherwise), write the
/// data and grow the file size.
#[inline(never)]
fn file_write_exfat(vol: *mut Vol, f: *mut FatFile, buf: *const u8, size: i32) -> i32 {
    unsafe {
        if size <= 0 || !(*f).flag_write {
            return 0;
        }
        let cb = (*vol).cluster_bytes();
        let mut remain = size as u32;
        let mut done = 0u32;
        let max_cl = (*vol).cluster_count + 2;
        // Allocated extent.
        let mut have: u32 = 0;
        let mut last: u32 = 0;
        if (*f).first_cluster >= 2 {
            if (*f).contiguous {
                have = ((*f).size + cb - 1) / cb;
                if have == 0 {
                    have = 1;
                }
                last = (*f).first_cluster + have - 1;
            } else {
                let mut cl = (*f).first_cluster;
                have = 1;
                let mut guard = 0u32;
                loop {
                    let nxt = fat_get(vol, cl);
                    if nxt < 2 || (*vol).is_eoc(nxt) || guard > 1_000_000 {
                        break;
                    }
                    cl = nxt;
                    have += 1;
                    guard += 1;
                }
                last = cl;
            }
        }
        let need = ((*f).fptr + remain + cb - 1) / cb;
        while have < need {
            if (*f).first_cluster < 2 {
                let nc = exfat_alloc_cluster(vol);
                if nc == 0 {
                    break;
                }
                (*f).first_cluster = nc;
                (*f).cur_cluster = nc;
                have = 1;
                last = nc;
            } else if (*f).contiguous {
                let nxt = last + 1;
                if nxt < max_cl
                    && exfat_bitmap_bit(vol, nxt, None) == 0
                    && exfat_bitmap_bit(vol, nxt, Some(true)) == 0
                {
                    last = nxt;
                    have += 1;
                } else {
                    // Convert the contiguous run to a FAT chain.
                    let mut k = 0u32;
                    while k + 1 < have {
                        let _ = fat_put(vol, (*f).first_cluster + k, (*f).first_cluster + k + 1);
                        k += 1;
                    }
                    let _ = fat_put(vol, last, 0xFFFF_FFFF);
                    (*f).contiguous = false;
                    let nc = exfat_alloc_cluster(vol);
                    if nc == 0 {
                        break;
                    }
                    let _ = fat_put(vol, last, nc);
                    let _ = fat_put(vol, nc, 0xFFFF_FFFF);
                    last = nc;
                    have += 1;
                }
            } else {
                let nc = exfat_alloc_cluster(vol);
                if nc == 0 {
                    break;
                }
                let _ = fat_put(vol, last, nc);
                let _ = fat_put(vol, nc, 0xFFFF_FFFF);
                last = nc;
                have += 1;
            }
        }
        if (*f).first_cluster < 2 {
            return 0;
        }
        if (*f).contiguous {
            (*f).cur_cluster = (*f).first_cluster + (*f).fptr / cb;
        } else {
            (*f).cur_cluster = chain_nth(vol, (*f).first_cluster, (*f).fptr / cb);
        }
        let max_bytes = have as u64 * cb as u64;
        while remain > 0 {
            if (*f).fptr as u64 >= max_bytes {
                break;
            }
            let cl = if (*f).contiguous {
                (*f).first_cluster + (*f).fptr / cb
            } else {
                (*f).cur_cluster
            };
            if cl < 2 {
                break;
            }
            let cl_off = (*f).fptr % cb;
            let sect = (*vol).clst2sect(cl) + (cl_off / (*vol).bps) as u64;
            let sect_base = (cl_off % (*vol).bps) as usize;
            let mut sbuf = AllocSysMemory(1, (*vol).bps as i32, core::ptr::null_mut()) as *mut u8;
            if sbuf.is_null() {
                break;
            }
            if vol_read_raw(vol, sect, sbuf) < 1 {
                FreeSysMemory(sbuf as *mut c_void);
                break;
            }
            let mut n = ((*vol).bps as usize - sect_base).min(remain as usize);
            core::ptr::copy_nonoverlapping(buf.add(done as usize), sbuf.add(sect_base), n);
            if vol_write_raw(vol, sect, sbuf) < 1 {
                FreeSysMemory(sbuf as *mut c_void);
                break;
            }
            FreeSysMemory(sbuf as *mut c_void);
            done += n as u32;
            (*f).fptr += n as u32;
            remain -= n as u32;
            if (*f).fptr > (*f).size {
                (*f).size = (*f).fptr;
            }
            if (*f).fptr > (*f).valid_size {
                (*f).valid_size = (*f).fptr;
            }
            if !(*f).contiguous && (*f).fptr % cb == 0 && remain > 0 {
                (*f).cur_cluster = fat_get(vol, cl);
            }
        }
        done as i32
    }
}

#[inline(never)]
fn file_write(vol: *mut Vol, f: *mut FatFile, buf: *const u8, size: i32) -> i32 {
    unsafe {
        if (*vol).is_exfat {
            return file_write_exfat(vol, f, buf, size);
        }
        if size <= 0 || !(*f).flag_write {
            return 0;
        }
        let cb = (*vol).cluster_bytes();
        let mut remain = size as u32;
        let mut done = 0u32;
        // Ensure chain covers fptr+remain
        let need_clusters = ((*f).fptr + remain + cb - 1) / cb;
        // count existing chain length from first
        let mut have = 0u32;
        if (*f).first_cluster >= 2 {
            let mut cl = (*f).first_cluster;
            have = 1;
            let mut guard = 0;
            while cl >= 2 && !(*vol).is_eoc(cl) && guard < 1_000_000 {
                cl = fat_get(vol, cl);
                if cl >= 2 && !(*vol).is_eoc(cl) {
                    have += 1;
                } else if cl >= 2 {
                    have += 1;
                }
                guard += 1;
            }
        }
        let mut last_cl = if (*f).first_cluster >= 2 {
            chain_nth(vol, (*f).first_cluster, have.saturating_sub(1))
        } else {
            0
        };
        while have < need_clusters {
            let nc = alloc_cluster(vol);
            if nc == 0 {
                break;
            }
            if (*f).first_cluster == 0 {
                (*f).first_cluster = nc;
                (*f).cur_cluster = nc;
            } else {
                let _ = fat_put(vol, last_cl, nc);
            }
            last_cl = nc;
            have += 1;
        }
        if (*f).first_cluster == 0 {
            return 0;
        }
        // position cur_cluster at fptr
        let target_idx = (*f).fptr / cb;
        (*f).cur_cluster = chain_nth(vol, (*f).first_cluster, target_idx);
        while remain > 0 {
            let cl = (*f).cur_cluster;
            if cl < 2 {
                break;
            }
            let cl_off = (*f).fptr % cb;
            let sect = (*vol).clst2sect(cl) + (cl_off / (*vol).bps) as u64;
            let sect_base = (cl_off % (*vol).bps) as usize;
            // read-modify-write the sector for partial overlap
            let mut sbuf = AllocSysMemory(1, (*vol).bps as i32, core::ptr::null_mut()) as *mut u8;
            if sbuf.is_null() {
                break;
            }
            if vol_read_raw(vol, sect, sbuf) < 1 {
                FreeSysMemory(sbuf as *mut c_void);
                break;
            }
            let mut n = ((*vol).bps as usize - sect_base).min(remain as usize);
            core::ptr::copy_nonoverlapping(buf.add(done as usize), sbuf.add(sect_base), n);
            if vol_write_raw(vol, sect, sbuf) < 1 {
                FreeSysMemory(sbuf as *mut c_void);
                break;
            }
            FreeSysMemory(sbuf as *mut c_void);
            done += n as u32;
            (*f).fptr += n as u32;
            remain -= n as u32;
            if (*f).fptr > (*f).size {
                (*f).size = (*f).fptr;
            }
            if (*f).fptr % cb == 0 && remain > 0 {
                (*f).cur_cluster = fat_get(vol, cl);
            }
        }
        done as i32
    }
}


// --- fs_driver layer (upstream fs_driver.c) ---

#[inline(never)]
fn fs_lock_init() -> i32 {
    unsafe {
        let d = inner();
        let sp = IopSema {
            attr: 0,
            initial: 1,
            max: 1,
            option: 0,
        };
        (*d).lock_sema = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        if (*d).lock_sema < 0 {
            return -1;
        }
    }
    0
}
#[inline(never)]
fn fs_lock() {
    unsafe {
        let d = inner();
        if (*d).lock_sema >= 0 {
            WaitSema((*d).lock_sema);
        }
    }
}
#[inline(never)]
fn fs_unlock() {
    unsafe {
        let d = inner();
        if (*d).lock_sema >= 0 {
            SignalSema((*d).lock_sema);
        }
    }
}

#[inline(never)]
fn vol_index_from_bd(bd: *const BlockDevice) -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < FF_VOLUMES {
            if (*d).vols[i].mounted && (*d).vols[i].bd == bd as *mut BlockDevice {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn vol_index_free() -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < FF_VOLUMES {
            if !(*d).vols[i].mounted {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn mount_vol(idx: usize, bd: *mut BlockDevice) -> i32 {
    unsafe {
        let d = inner();
        if vol_mount((*d).vols.as_mut_ptr().add(idx), bd) == 0 {
            0
        } else {
            (*d).vols[idx].mounted = false;
            (*d).vols[idx].bd = core::ptr::null_mut();
            -1
        }
    }
}

extern "C" fn connect_bd(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let d = inner();
        if !(*bd).path.is_null() {
            ensure_typed_driver((*bd).path);
        }
        fs_lock();
        let idx = vol_index_free();
        let r = if idx >= 0 {
            mount_vol(idx as usize, bd)
        } else {
            -1
        };
        fs_unlock();
        r
    }
}

extern "C" fn disconnect_bd(bd: *mut BlockDevice) {
    unsafe {
        let d = inner();
        fs_lock();
        let idx = vol_index_from_bd(bd);
        if idx >= 0 {
            let v = (*d).vols.as_mut_ptr().add(idx as usize);
            (*v).mounted = false;
            (*v).bd = core::ptr::null_mut();
        }
        fs_unlock();
    }
}

#[inline(never)]
fn stop_vol(idx: i32) {
    unsafe {
        let d = inner();
        if idx < 0 || idx as usize >= FF_VOLUMES {
            return;
        }
        let v = (*d).vols.as_mut_ptr().add(idx as usize);
        if (*v).mounted {
            let bd = (*v).bd;
            (*v).mounted = false;
            (*v).bd = core::ptr::null_mut();
            if let Some(f) = (*bd).stop {
                f(bd);
            }
        }
    }
}

#[inline(never)]
fn stop_all_vols() {
    let mut i = 0;
    while i < FF_VOLUMES as i32 {
        stop_vol(i);
        i += 1;
    }
}

/// Ensure a typed iop device for `path` (upstream pool).
#[inline(never)]
fn ensure_typed_driver(path: *const u8) {
    unsafe {
        let d = inner();
        if path.is_null() || str_eq(path, b"mass") {
            return;
        }
        let mut i = 0;
        while i < (*d).typed_count {
            if str_eq_cstr((*d).typed[i].name.as_ptr(), path) {
                return;
            }
            i += 1;
        }
        if (*d).typed_count >= FS_MAX_TYPED_DRIVERS {
            return;
        }
        let slot = (*d).typed.as_mut_ptr().add((*d).typed_count);
        copy_str((*slot).name.as_mut_ptr(), path, 16);
        (*slot).dev.name = (*slot).name.as_ptr();
        (*slot).dev.device_type = IOP_DT_FS | IOP_DT_FSEXT;
        (*slot).dev.version = 2;
        (*slot).dev.desc = b"FATFS driver\0".as_ptr();
        // Extended table behind the plain ops pointer: iomanX reads
        // all 27 slots because IOP_DT_FSEXT is set.
        (*slot).dev.ops = core::ptr::addr_of!(FS_OPS_X) as *const IopDeviceOps;
        let _ = DelDrv((*slot).name.as_ptr());
        if AddDrv(core::ptr::addr_of!((*slot).dev) as *const c_void) == 0 {
            (*slot).registered = true;
            (*d).typed_count += 1;
        }
    }
}

#[inline(always)]
fn str_eq(a: *const u8, b: &[u8]) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            let cb = if i < b.len() { b[i] } else { 0 };
            if ca != cb {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}
#[inline(always)]
fn str_eq_cstr(a: *const u8, b: *const u8) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            if ca != *b.add(i) {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}
#[inline(always)]
fn copy_str(dst: *mut u8, src: *const u8, cap: usize) {
    unsafe {
        let mut i = 0;
        while i + 1 < cap {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 {
                return;
            }
            i += 1;
        }
        *dst.add(cap - 1) = 0;
    }
}

/// Map (driver name, unit) to a volume index (upstream
/// `fs_driver_resolve_volume`).
#[inline(never)]
fn resolve_volume(file: *const IopFile) -> i32 {
    unsafe {
        let d = inner();
        let dev_name = (*file).device;
        let name = if dev_name.is_null() {
            core::ptr::null()
        } else {
            (*dev_name).name
        };
        let unit = (*file).unit;
        if !name.is_null() && str_eq(name, b"mass") {
            if unit >= 0 && (unit as usize) < FF_VOLUMES {
                return unit;
            }
            return -1;
        }
        if name.is_null() {
            return -1;
        }
        let mut count = 0;
        let mut i = 0;
        while i < FF_VOLUMES {
            let v = (*d).vols.as_ptr().add(i);
            if (*v).mounted && !(*v).bd.is_null() && !(*(*v).bd).path.is_null() {
                if str_eq_cstr((*(*v).bd).path, name) {
                    if count == unit {
                        return i as i32;
                    }
                    count += 1;
                }
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn find_free_file() -> *mut FatFile {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_FILES {
            if !(*d).files[i].used {
                return (*d).files.as_mut_ptr().add(i);
            }
            i += 1;
        }
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn find_free_dir() -> *mut FatDir {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_DIRS {
            if !(*d).dirs[i].used {
                return (*d).dirs.as_mut_ptr().add(i);
            }
            i += 1;
        }
    }
    core::ptr::null_mut()
}

// --- ioman ops ---

extern "C" fn fs_open(file: *mut IopFile, name: *const u8, flags: i32) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        fs_lock();
        if (*vol).is_exfat
            && (*vol).bitmap_cluster < 2
            && (flags & O_WRONLY != 0
                || flags & O_CREAT != 0
                || flags & O_TRUNC != 0
                || flags & O_APPEND != 0)
        {
            // No usable allocation bitmap: exFAT stays read-only.
            fs_unlock();
            return -EIO;
        }
        let fslot = find_free_file();
        if fslot.is_null() {
            fs_unlock();
            return -EMFILE;
        }
        let mut loc = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        let mut found = resolve_path(vol, name, &mut loc) == 0;
        let create = flags & O_CREAT != 0;
        let trunc = flags & O_TRUNC != 0;
        let append = flags & O_APPEND != 0;
        let want_write = flags & O_WRONLY != 0 || flags & O_RDWR == O_RDWR || create;
        if !found && create {
            // create new entry in parent dir
            let mut nm = [0u8; 256];
            let (r, parent) = split_parent(vol, name, nm.as_mut_ptr());
            if r == 0 && (*vol).is_exfat {
                let mut set = [0u8; 19 * 32];
                let n = exfat_build_set(vol, nm.as_ptr(), AM_ARC as u16, 0, 0, 0, true, set.as_mut_ptr());
                if n > 0
                    && exfat_find_free_run(vol, parent, n, &mut loc) == 0
                    && exfat_write_set(vol, parent, loc.index, set.as_ptr(), n) == 0
                {
                    exfat_synth_raw(set.as_ptr(), set.as_ptr().add(32), loc.raw.as_mut_ptr());
                    found = true;
                }
            } else if r == 0 && find_free_slot(vol, parent, &mut loc) == 0 {
                let mut raw = [0u8; 32];
                make83(nm.as_ptr(), raw.as_mut_ptr());
                raw[11] = AM_ARC;
                let nc = alloc_cluster(vol);
                if nc != 0 {
                    wr16(raw.as_mut_ptr().add(20), (nc >> 16) as u16);
                    wr16(raw.as_mut_ptr().add(26), nc as u16);
                    if write_dirent(vol, &loc, raw.as_ptr()) == 0 {
                        loc.raw = raw;
                        found = true;
                    } else {
                        free_chain(vol, nc);
                    }
                }
            }
        }
        if !found {
            fs_unlock();
            return -ENOENT;
        }
        if loc.raw[11] & AM_DIR != 0 {
            fs_unlock();
            return -EIO;
        }
        if trunc && want_write {
            if (*vol).is_exfat {
                let old_cl = entry_cluster(loc.raw.as_ptr());
                let old_size = entry_size(loc.raw.as_ptr());
                let old_contig = loc.raw[12] & 2 != 0;
                exfat_free_file_chain(vol, old_cl, old_size, old_contig);
                wr16(loc.raw.as_mut_ptr().add(20), 0);
                wr16(loc.raw.as_mut_ptr().add(26), 0);
                wr32(loc.raw.as_mut_ptr().add(28), 0);
                loc.raw[12] |= 2;
                // The stream entry is rewritten on close.
            } else {
                let old_cl = entry_cluster(loc.raw.as_ptr());
                if old_cl >= 2 {
                    free_chain(vol, old_cl);
                }
                let nc = alloc_cluster(vol);
                wr16(loc.raw.as_mut_ptr().add(20), (nc >> 16) as u16);
                wr16(loc.raw.as_mut_ptr().add(26), nc as u16);
                wr32(loc.raw.as_mut_ptr().add(28), 0);
                let _ = write_dirent(vol, &loc, loc.raw.as_ptr());
            }
        }
        *fslot = FatFile {
            used: true,
            vol: vol_idx as u8,
            flag_write: want_write,
            contiguous: (*vol).is_exfat && (loc.raw[12] & 2 != 0),
            first_cluster: entry_cluster(loc.raw.as_ptr()),
            cur_cluster: entry_cluster(loc.raw.as_ptr()),
            fptr: if append { entry_size(loc.raw.as_ptr()) } else { 0 },
            size: if trunc && want_write {
                0
            } else {
                entry_size(loc.raw.as_ptr())
            },
            valid_size: if trunc && want_write || !(*vol).is_exfat {
                0
            } else {
                rd32(loc.raw.as_ptr().add(24))
            },
            dir_sector: loc.sector,
            dir_index: loc.index,
            dir_cluster: loc.dir_cluster,
            attr: loc.raw[11],
        };
        if append && !(*fslot).contiguous {
            (*fslot).cur_cluster = chain_nth(vol, (*fslot).first_cluster, (*fslot).fptr / (*vol).cluster_bytes());
        }
        (*file).privdata = fslot as *mut c_void;
        fs_unlock();
        1 // upstream returns 1 on success
    }
}

extern "C" fn fs_close(file: *mut IopFile) -> i32 {
    unsafe {
        let d = inner();
        let f = (*file).privdata as *mut FatFile;
        if f.is_null() {
            return 0;
        }
        fs_lock();
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        if (*f).flag_write {
            file_flush_dirent(vol, f);
        }
        (*f).used = false;
        (*file).privdata = core::ptr::null_mut();
        fs_unlock();
    }
    0
}

extern "C" fn fs_read(file: *mut IopFile, buffer: *mut u8, size: i32) -> i32 {
    unsafe {
        let d = inner();
        let f = (*file).privdata as *mut FatFile;
        if f.is_null() {
            return -ENOENT;
        }
        fs_lock();
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        let r = file_read(vol, f, buffer, size);
        fs_unlock();
        r
    }
}

extern "C" fn fs_write(file: *mut IopFile, buffer: *const u8, size: i32) -> i32 {
    unsafe {
        let d = inner();
        let f = (*file).privdata as *mut FatFile;
        if f.is_null() {
            return -ENOENT;
        }
        fs_lock();
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        let r = file_write(vol, f, buffer, size);
        fs_unlock();
        r
    }
}

/// `fs_lseek64` (upstream): 64-bit seek; the result is clamped
/// to `[0, size]` like the plain `fs_lseek` below (this absent
/// FatFs `f_lseek` growth semantics is a pre-existing port
/// choice, kept identical for both entry points).
extern "C" fn fs_lseek64(file: *mut IopFile, offset: i64, whence: i32) -> i64 {
    unsafe {
        let d = inner();
        let f = (*file).privdata as *mut FatFile;
        if f.is_null() {
            return -ENOENT as i64;
        }
        fs_lock();
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        let off: i64 = match whence {
            1 => (*f).fptr as i64,   // SEEK_CUR
            2 => (*f).size as i64,   // SEEK_END
            _ => 0,                  // SEEK_SET
        };
        let target = off.saturating_add(offset);
        let pos: u32 = if target < 0 {
            0
        } else if target as u64 > (*f).size as u64 {
            (*f).size
        } else {
            target as u32
        };
        file_seek_to(vol, f, pos);
        fs_unlock();
        pos as i64
    }
}

extern "C" fn fs_lseek(file: *mut IopFile, offset: i32, whence: i32) -> i32 {
    fs_lseek64(file, offset as i64, whence) as i32
}

extern "C" fn fs_remove(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        fs_lock();
        if (*vol).is_exfat {
            let mut loc = DirLoc {
                sector: 0,
                offset: 0,
                raw: [0; 32],
                dir_cluster: 0,
                index: 0,
            };
            let r = if resolve_path(vol, name, &mut loc) == 0 {
                let cl = entry_cluster(loc.raw.as_ptr());
                let size = entry_size(loc.raw.as_ptr());
                let contig = loc.raw[12] & 2 != 0;
                exfat_free_file_chain(vol, cl, size, contig);
                let mut prim = [0u8; 32];
                if read_dir_entry_at(vol, loc.dir_cluster, loc.index, prim.as_mut_ptr()) >= 0 {
                    prim[0] &= 0x7F;
                    if write_dir_entry_at(vol, loc.dir_cluster, loc.index, prim.as_ptr()) == 0 {
                        0
                    } else {
                        -EIO
                    }
                } else {
                    -EIO
                }
            } else {
                -ENOENT
            };
            fs_unlock();
            return r;
        }
        let mut loc = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        let r = if resolve_path(vol, name, &mut loc) == 0 {
            let cl = entry_cluster(loc.raw.as_ptr());
            if cl >= 2 {
                free_chain(vol, cl);
            }
            let mut raw = loc.raw;
            raw[0] = 0xE5;
            if write_dirent(vol, &loc, raw.as_ptr()) == 0 {
                0
            } else {
                -EIO
            }
        } else {
            -ENOENT
        };
        fs_unlock();
        r
    }
}

extern "C" fn fs_mkdir(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        fs_lock();
        if (*vol).is_exfat {
            let mut nm = [0u8; 256];
            let (r, parent) = split_parent(vol, name, nm.as_mut_ptr());
            let mut result = -EIO;
            if r == 0 {
                let nc = exfat_alloc_cluster(vol);
                if nc != 0 && zero_cluster(vol, nc) == 0 {
                    let mut set = [0u8; 19 * 32];
                    let cb = (*vol).cluster_bytes();
                    let n = exfat_build_set(
                        vol,
                        nm.as_ptr(),
                        AM_DIR as u16,
                        nc,
                        cb as u64,
                        cb as u64,
                        true,
                        set.as_mut_ptr(),
                    );
                    let mut loc = DirLoc {
                        sector: 0,
                        offset: 0,
                        raw: [0; 32],
                        dir_cluster: 0,
                        index: 0,
                    };
                    if n > 0
                        && exfat_find_free_run(vol, parent, n, &mut loc) == 0
                        && exfat_write_set(vol, parent, loc.index, set.as_ptr(), n) == 0
                    {
                        result = 0;
                    } else {
                        exfat_free_cluster(vol, nc);
                    }
                }
            }
            fs_unlock();
            return result;
        }
        let mut nm = [0u8; 256];
        let (r, parent) = split_parent(vol, name, nm.as_mut_ptr());
        let mut result = -EIO;
        if r == 0 {
            let mut loc = DirLoc {
                sector: 0,
                offset: 0,
                raw: [0; 32],
                dir_cluster: 0,
                index: 0,
            };
            if find_free_slot(vol, parent, &mut loc) == 0 {
                let nc = alloc_cluster(vol);
                if nc != 0 && zero_cluster(vol, nc) == 0 {
                    let mut raw = [0u8; 32];
                    make83(nm.as_ptr(), raw.as_mut_ptr());
                    raw[11] = AM_DIR;
                    wr16(raw.as_mut_ptr().add(20), (nc >> 16) as u16);
                    wr16(raw.as_mut_ptr().add(26), nc as u16);
                    if write_dirent(vol, &loc, raw.as_ptr()) == 0 {
                        // "." and ".." entries
                        let s0 = (*vol).clst2sect(nc);
                        let mut dot = [0u8; 32];
                        dot[0] = b'.';
                        dot[11] = AM_DIR;
                        wr16(dot.as_mut_ptr().add(20), (nc >> 16) as u16);
                        wr16(dot.as_mut_ptr().add(26), nc as u16);
                        let loc_dot = DirLoc {
                            sector: s0,
                            offset: 0,
                            raw: dot,
                            dir_cluster: parent,
                            index: 0,
                        };
                        let _ = write_dirent(vol, &loc_dot, dot.as_ptr());
                        let mut dotdot = [0u8; 32];
                        dotdot[0] = b'.';
                        dotdot[1] = b'.';
                        dotdot[11] = AM_DIR;
                        let parent_cl = if (*vol).fat_type == 32 || parent != 0 {
                            parent
                        } else {
                            0
                        };
                        wr16(dotdot.as_mut_ptr().add(20), (parent_cl >> 16) as u16);
                        wr16(dotdot.as_mut_ptr().add(26), parent_cl as u16);
                        let loc_dd = DirLoc {
                            sector: s0,
                            offset: 32,
                            raw: dotdot,
                            dir_cluster: parent,
                            index: 1,
                        };
                        let _ = write_dirent(vol, &loc_dd, dotdot.as_ptr());
                        result = 0;
                    } else {
                        free_chain(vol, nc);
                    }
                }
            }
        }
        fs_unlock();
        result
    }
}

extern "C" fn fs_dopen(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        fs_lock();
        let slot = find_free_dir();
        if slot.is_null() {
            fs_unlock();
            return -EMFILE;
        }
        // root?
        let mut p = name;
        if *p != 0 && *p.add(1) == b':' {
            p = p.add(2);
        }
        while *p == b'/' || *p == b'\\' {
            p = p.add(1);
        }
        if *p == 0 {
            *slot = FatDir {
                used: true,
                vol: vol_idx as u8,
                sector: if (*vol).fat_type == 32 {
                    (*vol).clst2sect((*vol).root_cluster)
                } else {
                    (*vol).root_start
                },
                index: 0,
                cluster: if (*vol).fat_type == 32 {
                    (*vol).root_cluster
                } else {
                    0
                },
                is_root: true,
            };
            (*file).privdata = slot as *mut c_void;
            fs_unlock();
            return 0;
        }
        let mut loc = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        if resolve_path(vol, name, &mut loc) < 0 || loc.raw[11] & AM_DIR == 0 {
            fs_unlock();
            return -ENOENT;
        }
        let cl = entry_cluster(loc.raw.as_ptr());
        *slot = FatDir {
            used: true,
            vol: vol_idx as u8,
            sector: (*vol).clst2sect(cl),
            index: 0,
            cluster: cl,
            is_root: false,
        };
        (*file).privdata = slot as *mut c_void;
        fs_unlock();
    }
    0
}

extern "C" fn fs_dclose(file: *mut IopFile) -> i32 {
    unsafe {
        let slot = (*file).privdata as *mut FatDir;
        if !slot.is_null() {
            (*slot).used = false;
            (*file).privdata = core::ptr::null_mut();
        }
    }
    0
}

/// `fileInfoToStat` transliteration onto the plain IoStat.
#[inline(never)]
fn fill_stat(dirent_size: u32, attr: u8, fdate: u16, ftime: u16, stat: *mut IoStat) {
    unsafe {
        let s = &mut *stat;
        *s = IoStat::default();
        s.attr = 0o777;
        s.size = dirent_size;
        s.hisize = 0;
        let mut mode: u32 = 0x0004 | 0x0001; // IROTH | IXOTH (iox values)
        if attr & AM_DIR != 0 {
            mode |= 0x1000;
        } else {
            mode |= 0x2000;
        }
        if attr & AM_RDO == 0 {
            mode |= 0x0002;
        }
        s.mode = mode;
        let mut stime = [0u8; 8];
        stime[4] = (fdate & 31) as u8;
        stime[5] = ((fdate >> 5) & 15) as u8;
        let year = (fdate >> 9) + 1980;
        stime[6] = (year & 0xFF) as u8;
        stime[7] = (year >> 8) as u8;
        stime[3] = (ftime >> 11) as u8;
        stime[2] = ((ftime >> 5) & 63) as u8;
        stime[1] = ((ftime << 1) & 31) as u8;
        s.ctime = stime;
        s.atime = stime;
        s.mtime = stime;
    }
}

extern "C" fn fs_dread(file: *mut IopFile, buf: *mut IoDirent) -> i32 {
    unsafe {
        let d = inner();
        let dir = (*file).privdata as *mut FatDir;
        if dir.is_null() {
            return -ENOENT;
        }
        fs_lock();
        let vol = (*d).vols.as_mut_ptr().add((*dir).vol as usize);
        if (*vol).is_exfat {
            // exFAT dread: walk entry sets, synthesize the stat
            // exactly like find does; index advances past the set.
            let total = dir_entry_count(vol, (*dir).cluster);
            let mut result = 0;
            loop {
                let idx = (*dir).index;
                if idx >= total {
                    break;
                }
                let mut raw = [0u8; 32];
                if read_dir_entry_at(vol, (*dir).cluster, idx, raw.as_mut_ptr()) < 0 {
                    break;
                }
                if raw[0] == 0 {
                    break;
                }
                if raw[0] != ET_FILEDIR {
                    (*dir).index += 1;
                    continue;
                }
                let numsec = raw[1] as u32;
                if numsec < 2 || numsec > 18 {
                    (*dir).index += 1;
                    continue;
                }
                let mut sraw = [0u8; 32];
                if read_dir_entry_at(vol, (*dir).cluster, idx + 1, sraw.as_mut_ptr()) < 0
                    || sraw[0] != ET_STREAM
                {
                    (*dir).index += 1;
                    continue;
                }
                let mut namebuf = [0u8; 256];
                let nl = exfat_gather_name(
                    vol,
                    (*dir).cluster,
                    idx + 2,
                    sraw[3],
                    namebuf.as_mut_ptr(),
                );
                let mut synth = [0u8; 32];
                exfat_synth_raw(raw.as_ptr(), sraw.as_ptr(), synth.as_mut_ptr());
                let de = &mut *buf;
                let n = nl.min(255);
                core::ptr::copy_nonoverlapping(namebuf.as_ptr(), de.name.as_mut_ptr(), n + 1);
                fill_stat(
                    entry_size(synth.as_ptr()),
                    synth[11],
                    rd16(synth.as_ptr().add(16)),
                    rd16(synth.as_ptr().add(14)),
                    core::ptr::addr_of_mut!(de.stat),
                );
                de.privdata = core::ptr::null_mut();
                (*dir).index = idx + 1 + numsec;
                result = 1;
                break;
            }
            fs_unlock();
            return result;
        }
        let total = dir_entry_count(vol, (*dir).cluster);
        let per_sector = ((*vol).bps / 32) as u32;
        let mut result = 0;
        loop {
            if (*dir).index >= total {
                break;
            }
            let sector = dir_next_sector(vol, (*dir).cluster, (*dir).index / per_sector);
            let idx = (*dir).index % per_sector;
            let mut raw = [0u8; 32];
            if dir_read_entry(vol, sector, idx, raw.as_mut_ptr()) < 0 {
                break;
            }
            (*dir).index += 1;
            if raw[0] == 0 {
                break;
            }
            if raw[0] == 0xE5 || raw[11] == AM_VOL || raw[11] == 0x0F {
                continue;
            }
            let de = &mut *buf;
            // LFN if present, else 8.3
            let mut lfn = [0u8; 256];
            let ln = assemble_lfn(vol, (*dir).cluster, sector, idx, lfn.as_mut_ptr());
            if ln > 0 {
                let n = ln.min(255);
                core::ptr::copy_nonoverlapping(lfn.as_ptr(), de.name.as_mut_ptr(), n);
                de.name[n] = 0;
            } else {
                fmt83(raw.as_ptr(), de.name.as_mut_ptr());
            }
            fill_stat(
                entry_size(raw.as_ptr()),
                raw[11],
                rd16(raw.as_ptr().add(16)),
                rd16(raw.as_ptr().add(14)),
                core::ptr::addr_of_mut!(de.stat),
            );
            de.privdata = core::ptr::null_mut();
            result = 1;
            break;
        }
        fs_unlock();
        result
    }
}

extern "C" fn fs_getstat(file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        // root special case (upstream)
        {
            let mut p = name;
            while *p == b'/' {
                p = p.add(1);
            }
            let is_root = *p == 0 || (*p == b'.' && *p.add(1) == 0);
            if is_root {
                if !(*vol).mounted {
                    return -ENXIO;
                }
                let s = &mut *stat;
                *s = IoStat::default();
                s.mode = 0x0004 | 0x0002 | 0x0001 | 0x1000;
                return 0;
            }
        }
        fs_lock();
        let mut loc = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        let r = if resolve_path(vol, name, &mut loc) == 0 {
            fill_stat(
                entry_size(loc.raw.as_ptr()),
                loc.raw[11],
                rd16(loc.raw.as_ptr().add(16)),
                rd16(loc.raw.as_ptr().add(14)),
                stat,
            );
            0
        } else {
            -ENOENT
        };
        fs_unlock();
        r
    }
}

/// Skip an optional `N:` volume prefix and leading separators.
#[inline(never)]
fn skip_vol_prefix(p: *const u8) -> *const u8 {
    unsafe {
        let mut q = p;
        while *q == b'/' || *q == b'\\' {
            q = q.add(1);
        }
        if *q != 0 && *q.add(1) == b':' {
            q = q.add(2);
            while *q == b'/' || *q == b'\\' {
                q = q.add(1);
            }
        }
        q
    }
}

/// `fs_rename` (upstream `f_rename` subset): same-volume move.
/// Creates the new 8.3 dirent in the target directory (copying
/// cluster/size/dates from the old entry), updates `..` when a
/// directory changes parent, then deletes the old entry and
/// its preceding LFN entries. Existing target => `-EEXIST`;
/// moving a directory into its own subtree => `-EINVAL`.
extern "C" fn fs_rename(file: *mut IopFile, old_path: *const u8, new_path: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let vol_idx = resolve_volume(file);
        if vol_idx < 0 {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add(vol_idx as usize);
        fs_lock();
        if !(*vol).mounted {
            fs_unlock();
            return -ENXIO;
        }
        let mut loc_old = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        if resolve_path(vol, old_path, &mut loc_old) < 0 {
            fs_unlock();
            return -ENOENT;
        }
        let mut nm = [0u8; 256];
        let (r, new_parent) = split_parent(vol, new_path, nm.as_mut_ptr());
        if r < 0 {
            fs_unlock();
            return -ENOENT;
        }
        // Target already exists: same entry (different spelling
        // of the same path) is a no-op success, anything else
        // is EEXIST, both matching f_rename's contract.
        let mut loc_tmp = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        if resolve_path(vol, new_path, &mut loc_tmp) == 0 {
            fs_unlock();
            return if loc_tmp.sector == loc_old.sector && loc_tmp.offset == loc_old.offset {
                0
            } else {
                -EEXIST
            };
        }
        let is_dir = loc_old.raw[11] & AM_DIR != 0;
        if is_dir {
            // Refuse moving a directory into its own subtree.
            let o = skip_vol_prefix(old_path);
            let n = skip_vol_prefix(new_path);
            let mut i = 0usize;
            let mut prefix = true;
            while *o.add(i) != 0 {
                let a = *o.add(i);
                let b = *n.add(i);
                let al = if a >= b'A' && a <= b'Z' { a + 32 } else { a };
                let bl = if b >= b'A' && b <= b'Z' { b + 32 } else { b };
                if al != bl {
                    prefix = false;
                    break;
                }
                i += 1;
            }
            if prefix && (*n.add(i) == b'/' || *n.add(i) == b'\\') {
                fs_unlock();
                return -EINVAL;
            }
        }
        let mut loc_new = DirLoc {
            sector: 0,
            offset: 0,
            raw: [0; 32],
            dir_cluster: 0,
            index: 0,
        };
        if (*vol).is_exfat {
            // exFAT rename: build a fresh entry set with the new name
            // (same stream, attribute and timestamps), then mark the
            // old primary entry deleted. No dot entries in exFAT.
            let mut prim = [0u8; 32];
            let mut stream = [0u8; 32];
            if read_dir_entry_at(vol, loc_old.dir_cluster, loc_old.index, prim.as_mut_ptr()) < 0
                || prim[0] != ET_FILEDIR
                || read_dir_entry_at(vol, loc_old.dir_cluster, loc_old.index + 1, stream.as_mut_ptr()) < 0
                || stream[0] != ET_STREAM
            {
                fs_unlock();
                return -EIO;
            }
            let attr = rd16(prim.as_ptr().add(4));
            let fc = rd32(stream.as_ptr().add(20));
            let dl = (rd32(stream.as_ptr().add(24)) as u64) | ((rd32(stream.as_ptr().add(28)) as u64) << 32);
            let vl = (rd32(stream.as_ptr().add(8)) as u64) | ((rd32(stream.as_ptr().add(12)) as u64) << 32);
            let nfc = stream[1] & 2 != 0;
            let mut set = [0u8; 19 * 32];
            let n = exfat_build_set(vol, nm.as_ptr(), attr, fc, dl, vl, nfc, set.as_mut_ptr());
            if n == 0 {
                fs_unlock();
                return -EINVAL;
            }
            // Keep timestamps (primary bytes 8..25) and re-checksum.
            let mut k = 8;
            while k < 25 {
                set[k] = prim[k];
                k += 1;
            }
            wr16(set.as_mut_ptr().add(2), exfat_set_checksum(set.as_ptr(), n));
            if exfat_find_free_run(vol, new_parent, n, &mut loc_new) < 0
                || exfat_write_set(vol, new_parent, loc_new.index, set.as_ptr(), n) < 0
            {
                fs_unlock();
                return -EIO;
            }
            let mut old_raw = prim;
            old_raw[0] &= 0x7F;
            let r = if write_dir_entry_at(vol, loc_old.dir_cluster, loc_old.index, old_raw.as_ptr()) == 0 {
                0
            } else {
                -EIO
            };
            fs_unlock();
            return r;
        }
        if find_free_slot(vol, new_parent, &mut loc_new) < 0 {
            fs_unlock();
            return -EIO;
        }
        let mut raw = loc_old.raw;
        make83(nm.as_ptr(), raw.as_mut_ptr());
        if write_dirent(vol, &loc_new, raw.as_ptr()) < 0 {
            fs_unlock();
            return -EIO;
        }
        if is_dir && new_parent != loc_old.dir_cluster {
            let cl_old = entry_cluster(loc_old.raw.as_ptr());
            if cl_old >= 2 {
                let s0 = (*vol).clst2sect(cl_old);
                let mut raw2 = [0u8; 32];
                if dir_read_entry(vol, s0, 1, raw2.as_mut_ptr()) == 0
                    && raw2[0] == b'.'
                    && raw2[1] == b'.'
                {
                    wr16(raw2.as_mut_ptr().add(20), (new_parent >> 16) as u16);
                    wr16(raw2.as_mut_ptr().add(26), new_parent as u16);
                    let loc_dd = DirLoc {
                        sector: s0,
                        offset: 32,
                        raw: raw2,
                        dir_cluster: new_parent,
                        index: 1,
                    };
                    let _ = write_dirent(vol, &loc_dd, raw2.as_ptr());
                }
            }
        }
        // Delete the LFN entries that belonged to the old entry
        // (they sit immediately before it) so they cannot attach
        // to a future entry reusing the slot.
        let per = ((*vol).bps / 32) as u32;
        if per != 0 {
            let mut i = loc_old.index;
            while i > 0 {
                i -= 1;
                let sector = dir_next_sector(vol, loc_old.dir_cluster, i / per);
                let idx = i % per;
                let mut lraw = [0u8; 32];
                if dir_read_entry(vol, sector, idx, lraw.as_mut_ptr()) < 0 || lraw[11] != 0x0F {
                    break;
                }
                lraw[0] = 0xE5;
                let ll = DirLoc {
                    sector,
                    offset: idx * 32,
                    raw: lraw,
                    dir_cluster: loc_old.dir_cluster,
                    index: i,
                };
                if write_dirent(vol, &ll, lraw.as_ptr()) < 0 {
                    break;
                }
            }
        }
        let mut old_raw = loc_old.raw;
        old_raw[0] = 0xE5;
        let r = if write_dirent(vol, &loc_old, old_raw.as_ptr()) == 0 {
            0
        } else {
            -EIO
        };
        fs_unlock();
        r
    }
}

/// `fs_devctl` (upstream): STOP_UNIT/STOP_ALL commands. NOTE
/// the upstream bug-compatible swap: `STOP_UNIT` (0) stops
/// *all* block devices and `STOP_ALL` (1) stops only the
/// volume resolved from the calling fd; both return 0.
/// Anything else is `-ENXIO`.
extern "C" fn fs_devctl(
    file: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    fs_lock();
    let ret = match cmd {
        USBMASS_DEVCTL_STOP_UNIT => {
            stop_all_vols();
            0
        }
        USBMASS_DEVCTL_STOP_ALL => {
            let vol = resolve_volume(file);
            if vol >= 0 {
                stop_vol(vol);
            }
            0
        }
        _ => -ENXIO,
    };
    fs_unlock();
    ret
}

/// Fragment list (upstream `get_frag_list`).
#[inline(never)]
fn get_frag_list(f: *const FatFile, rdata: *mut u8, rdatalen: u32) -> i32 {
    unsafe {
        let d = inner();
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        let bd = (*vol).bd;
        let max_frags = (rdatalen / 12) as i32;
        let mut count = 0i32;
        let mut start = (*f).first_cluster;
        let mut cur = start;
        if cur < 2 {
            return 0;
        }
        loop {
            let nxt = fat_get(vol, cur);
            if nxt != cur + 1 {
                if count < max_frags && !rdata.is_null() {
                    let ent = rdata.add(count as usize * 12);
                    let sect = (*vol).clst2sect(start) + (*bd).sector_offset;
                    wr32(ent, sect as u32);
                    wr32(ent.add(4), (sect >> 32) as u32);
                    let cnt = ((*vol).clst2sect(cur) - (*vol).clst2sect(start)) as u32
                        + (*vol).spc;
                    wr32(ent.add(8), cnt);
                }
                count += 1;
                start = nxt;
            }
            cur = nxt;
            if cur < 2 || (*vol).is_eoc(cur) {
                break;
            }
        }
        count
    }
}

extern "C" fn fs_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    _data: *mut c_void,
    _datalen: u32,
    rdata: *mut c_void,
    rdatalen: u32,
) -> i32 {
    unsafe {
        let d = inner();
        let f = (*file).privdata as *mut FatFile;
        if f.is_null() {
            return -ENXIO;
        }
        let vol = (*d).vols.as_mut_ptr().add((*f).vol as usize);
        fs_lock();
        let ret = match cmd {
            USBMASS_IOCTL_RENAME => -ENOENT, // upstream TODO stub
            USBMASS_IOCTL_GET_CLUSTER => (*f).first_cluster as i32,
            USBMASS_IOCTL_GET_LBA => {
                if rdata.is_null() || rdatalen < 8 {
                    -EINVAL
                } else {
                    let lba = (*vol).clst2sect((*f).first_cluster) + (*(*vol).bd).sector_offset;
                    core::ptr::copy_nonoverlapping(
                        &lba as *const u64 as *const u8,
                        rdata as *mut u8,
                        8,
                    );
                    0
                }
            }
            USBMASS_IOCTL_GET_DRIVERNAME => {
                let bd = (*vol).bd;
                if bd.is_null() {
                    -ENXIO
                } else {
                    if !rdata.is_null() {
                        let src = (*bd).name;
                        let mut k = 0usize;
                        while k < rdatalen as usize {
                            let c = *src.add(k);
                            *(rdata as *mut u8).add(k) = c;
                            if c == 0 {
                                break;
                            }
                            k += 1;
                        }
                    }
                    rd32((*bd).name) as i32
                }
            }
            USBMASS_IOCTL_CHECK_CHAIN => {
                if get_frag_list(f, core::ptr::null_mut(), 0) == 1 {
                    1
                } else {
                    0
                }
            }
            USBMASS_IOCTL_GET_FRAGLIST => get_frag_list(f, rdata as *mut u8, rdatalen),
            USBMASS_IOCTL_GET_DEVICE_NUMBER => {
                if rdata.is_null() || rdatalen < 4 {
                    -EINVAL
                } else {
                    let n = (*(*vol).bd).dev_nr;
                    core::ptr::copy_nonoverlapping(
                        &n as *const u32 as *const u8,
                        rdata as *mut u8,
                        4,
                    );
                    0
                }
            }
            _ => 0,
        };
        fs_unlock();
        ret
    }
}

extern "C" fn fs_ioctl(file: *mut IopFile, cmd: i32, data: *mut c_void) -> i32 {
    fs_ioctl2(file, cmd, data, 1024, core::ptr::null_mut(), 0)
}

extern "C" fn fs_ret0_dev(_dev: *mut IopDevice) -> i32 {
    0
}

/// iomanX `format` wrapper (upstream table: `EIO`).
extern "C" fn fs_format_x(
    _file: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}

/// iomanX `open` wrapper: drops the creation-mode argument
/// (upstream `(void)mode`).
extern "C" fn fs_open_x(file: *mut IopFile, name: *const u8, flags: i32, _mode: i32) -> i32 {
    fs_open(file, name, flags)
}

/// iomanX `mkdir` wrapper: drops the mode argument
/// (upstream `(void)mode`).
extern "C" fn fs_mkdir_x(file: *mut IopFile, path: *const u8, _mode: i32) -> i32 {
    fs_mkdir(file, path)
}

/// iomanX `dread` wrapper: the plain handler fills a temporary
/// plain dirent (name at offset 40); convert to the extended
/// layout (name at offset 64) only on success. Extended stat
/// privates are zeroed (upstream leaves them untouched).
extern "C" fn fs_dread_x(file: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    unsafe {
        let mut tmp = IoDirent {
            stat: IoStat::default(),
            name: [0; 256],
            privdata: core::ptr::null_mut(),
        };
        let ret = fs_dread(file, &mut tmp as *mut IoDirent);
        if ret > 0 && !buf.is_null() {
            (*buf).stat = IoxStat::from_plain(&tmp.stat);
            core::ptr::copy_nonoverlapping(tmp.name.as_ptr(), (*buf).name.as_mut_ptr(), 256);
            (*buf).privdata = tmp.privdata;
        }
        ret
    }
}

/// iomanX `getstat` wrapper: plain handler fills the 40-byte
/// prefix; privates are zeroed on success.
extern "C" fn fs_getstat_x(file: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    unsafe {
        if stat.is_null() {
            return -ENOENT;
        }
        let mut tmp = (*stat).plain();
        let ret = fs_getstat(file, name, &mut tmp as *mut IoStat);
        if ret == 0 {
            (*stat).copy_plain_from(&tmp);
            (*stat).private_0 = 0;
            (*stat).private_1 = 0;
            (*stat).private_2 = 0;
            (*stat).private_3 = 0;
            (*stat).private_4 = 0;
            (*stat).private_5 = 0;
        }
        ret
    }
}

/// iomanX `chstat` wrapper (upstream table: `EIO`).
extern "C" fn fs_chstat_x(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _mask: u32,
) -> i32 {
    -EIO
}

/// `EIO` filler for `chdir`/`umount` (upstream table entries).
extern "C" fn fs_eio_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
/// `EIO` filler for `sync`.
extern "C" fn fs_eio_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO
}
/// `EIO` filler for `mount`.
extern "C" fn fs_eio_mount(
    _file: *mut IopFile,
    _fsname: *const u8,
    _devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}
/// `EIO` filler for `symlink`.
extern "C" fn fs_eio_str_str(
    _file: *mut IopFile,
    _old: *const u8,
    _new: *const u8,
) -> i32 {
    -EIO
}
/// `EIO` filler for `readlink`.
extern "C" fn fs_eio_readlink(
    _file: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EIO
}

static FS_OPS_X: IopDeviceOpsX = IopDeviceOpsX {
    init: fs_ret0_dev,
    deinit: fs_ret0_dev,
    format: fs_format_x,
    open: fs_open_x,
    close: fs_close,
    read: fs_read,
    write: fs_write,
    lseek: fs_lseek,
    ioctl: fs_ioctl,
    remove: fs_remove,
    mkdir: fs_mkdir_x,
    rmdir: fs_remove,
    dopen: fs_dopen,
    dclose: fs_dclose,
    dread: fs_dread_x,
    getstat: fs_getstat_x,
    chstat: fs_chstat_x,
    rename: fs_rename,
    chdir: fs_eio_str,
    sync: fs_eio_sync,
    mount: fs_eio_mount,
    umount: fs_eio_str,
    lseek64: fs_lseek64,
    devctl: fs_devctl,
    symlink: fs_eio_str_str,
    readlink: fs_eio_readlink,
    ioctl2: fs_ioctl2,
};

static mut MASS_DEV: IopDevice = IopDevice {
    name: b"mass\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 2,
    desc: b"FATFS driver\0".as_ptr(),
    // Extended table behind the plain ops pointer (see above).
    ops: core::ptr::addr_of!(FS_OPS_X) as *const IopDeviceOps,
};

static mut G_FS: FileSystem = FileSystem {
    priv_: core::ptr::null_mut(),
    name: FS_NAME.as_ptr(),
    connect_bd: connect_bd,
    disconnect_bd: disconnect_bd,
};

/// `InitFS` (upstream): sema + mount table + `mass:` device.
#[inline(never)]
fn init_fs() -> i32 {
    unsafe {
        let d = inner();
        if fs_lock_init() < 0 {
            // upstream fs_reset() deletes + recreates; creation
            // failure is nonfatal there (lock id stays -1 and
            // lock/unlock no-op in ours, matching the guard).
        }
        let mut i = 0;
        while i < FF_VOLUMES {
            (*d).vols[i].mounted = false;
            (*d).vols[i].bd = core::ptr::null_mut();
            i += 1;
        }
        (*d).typed_count = 0;
        let _ = DelDrv(b"mass\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(MASS_DEV) as *const c_void) != 0 {
            return -1;
        }
    }
    0
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if init_fs() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        bdm_connect_fs(core::ptr::addr_of_mut!(G_FS));
    }
    MODULE_RESIDENT_END
}
