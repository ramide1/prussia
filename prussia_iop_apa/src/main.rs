//! `hdd_driver` IOP module (ps2sdk `iop/hdd/apa` port):
//! the APA partition layer. Registers the iomanX block device
//! `hdd:` through which partitions are enumerated
//! (`dopen`/`dread`/`getstat`), opened by name, and read
//! sector-wise (the surface an IOP PFS driver or the EE
//! `libhdd` client consumes).
//!
//! Flavors (upstream Makefile defines), all from this source:
//! - default `ps2hdd.irx`: ATA transport (`APA_USE_ATAD`),
//!   `BLKIO_MAX_VOLUMES = 2`, no BDM registration;
//! - `bdm`/`posix` → `ps2hdd-bdm.irx`: BDM filesystem
//!   (`APA_USE_BDM` + `APA_POSIX_VER`), 10 volume slots;
//! - `iomanx` → `ps2hdd-iomanx.irx`: vhdd image files;
//! - `gpt` → `ps2hdd-gpt.irx` (protective-GPT journals);
//! - `osd` → `ps2hdd-osd.irx` (`APA_OSD_VER`: stat `private_5`
//!   returns the partition start LBA, format locks the MBR);
//! - `xosd` → `ps2hdd-xosd.irx` (OSD + `bhdd` alias device +
//!   `__common`-only format wipe).
//!
//! Scope (this port):
//! - partition-table walk (MBR header at sector 0, `next` chain,
//!   1024-byte headers with u32-sum checksum), sub-partition
//!   tables copied from the main header;
//! - `open`/`dopen`: existing partitions, or creation with
//!   `O_CREAT` using the upstream name syntax
//!   `id[,fpwd[,rpwd[,size[,fstype]]]]`; sequential
//!   `read`/`write`/`lseek` mirroring upstream's `fioDataTransfer`
//!   (4 MiB-ish first-chunk window — bulk cross-sub access goes
//!   through `HIOCTRANSFER` ioctl2, in both directions);
//! - `devctl` HDIOC_TOTALSECTOR/MAXSECTOR/STATUS/FORMATVER/
//!   FREESECTOR/FLUSH/IDLE/IDLEIMM/SMARTSTAT/SCEIDENTIFY/SWAPTMP/
//!   GETTIME (IDLE*/SMARTSTAT/SCEIDENTIFY reach the ATA commands on the
//!   atad flavors and are the upstream no-ops on BDM); `ioctl2`
//!   HIOCGETSIZE/HIOCNSUB/HIOCTRANSFER/HIOCFLUSH/HIOCADDSUB/HIOCDELSUB;
//! - header mutations: `rename` (unofficial upstream `apaRename`),
//!   `HDIOC_SWAPTMP` (`devctlSwapTemp`), `HDIOC_SETOSDMBR`, the
//!   error-sector record (`HDIOC_GETSECTORERROR`/`GETERRORPARTNAME`,
//!   `HIOCSETPARTERROR`/`HIOCGETPARTERROR`), raw partition transfer
//!   (`HDIOC_READSECTOR`/`WRITESECTOR`), `remove`/`rmdir`
//!   (`hddRemove`: delete the partition and its subs, merging freed
//!   space with empty blocks) and `format` (`hddFormat`: wipe,
//!   rebuild the MBR and create the default partitions) — all
//!   written through the in-memory APA journal
//!   (`apaJournalWrite`/`Flush`/`Reset`).
//! Deviations from upstream (all documented behavior changes,
//! no silent divergences): journal replay at connect is replaced
//! by validation-only (no writes to replay).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! apa.irx target/iop/release/prussia_iop_apa`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, CreateSema, DelayThread, DelDrv, SignalSema, WaitSema,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_BLOCK,
    IOP_DT_FSEXT,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_libapa::apa_encrypt_password;
#[cfg(feature = "bdm")]
use prussia_iop_rt::imports::{bdm_connect_fs, BlockDevice, FileSystem};
#[cfg(feature = "atad")]
use prussia_iop_rt::imports::{
    sceAtaDmaTransfer, sceAtaFlushCache, sceAtaGetSceId, sceAtaIdle, sceAtaIdleImmediate, sceAtaInit,
    sceAtaSmartReturnStatus, sceAtaSmartSaveAttr,
};
use prussia_iop_rt::imports::{sceCdReadClock, CdClock};
/// Mirror of upstream `ata_devinfo_t` (atad.h) — the rt import
/// table returns it opaque, consumers mirror the layout.
#[cfg(feature = "atad")]
#[repr(C)]
#[derive(Clone, Copy)]
struct AtaDevInfo {
    /// Was successfully probed.
    exists: i32,
    /// Supports the PACKET command set.
    has_packet: i32,
    /// Total number of user sectors.
    total_sectors: u32,
    /// Word 0x100 of the identify info.
    security_status: u32,
    /// Supports the 48-bit LBA command set (unofficial).
    lba48: u32,
    /// Total number of 48-bit LBA user sectors (unofficial).
    total_sectors_lba48: u32,
}
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("hdd_driver", 2, 5);

/// Max block-device volumes: upstream `BLKIO_MAX_VOLUMES` is 2
/// for the ATA/iomanX flavors and 10 for the BDM flavor.
#[cfg(feature = "bdm")]
const MAX_VOLUMES: usize = 10;
#[cfg(not(feature = "bdm"))]
const MAX_VOLUMES: usize = 2;
/// Open file slots (upstream `apaMaxOpen`, default-sized here).
const MAX_OPEN: usize = 8;
/// APA constants (`libapa.h` / `hdd-ioctl.h`).
const APA_MAGIC: u32 = 0x0041_5041;
/// `APAL_MAGIC` ('APAL').
const APAL_MAGIC: u32 = 0x4150_414C;
/// `APA_SECTOR_APAL` (journal).
const APA_SECTOR_APAL: u32 = 8;
/// `APA_SECTOR_APAL_HEADERS` (journal payload area).
const APA_SECTOR_APAL_HEADERS: u32 = 10;
/// APA header size in bytes (2 sectors).
const APA_HDR_BYTES: usize = 1024;
/// `APA_SECTOR_SECTOR_ERROR`: last sector that had an error.
const APA_SECTOR_SECTOR_ERROR: u32 = 6;
/// `APA_SECTOR_PART_ERROR`: last partition that had an error.
const APA_SECTOR_PART_ERROR: u32 = 7;
/// `APA_TYPE_FREE`: free partition header type.
const APA_TYPE_FREE: u16 = 0x0000;
/// APA header size in sectors (1024 bytes: header + subs[]).
const APA_HDR_SECTORS: u16 = 2;

/// `APA_SECTOR_MBR`: master boot record header sector.
const APA_SECTOR_MBR: u32 = 0;

/// `APA_TYPE_MBR`: MBR partition type.
const APA_TYPE_MBR: u16 = 0x0001;

/// `APA_TYPE_PFS`: PFS partition type used by `hddFormat`.
const APA_TYPE_PFS: u16 = 0x0100;

/// `APA_MBR_VERSION`.
const APA_MBR_VERSION: u32 = 2;

/// `APA_MODVER` (2.5, `apa-opt.h`).
const APA_MODVER: u32 = (2 << 8) | 5;

/// First chunk wiped by `hddFormat`, in 1024-sector units
/// (`APA_WIPE_CHUNK_START`; the XOSD flavor keeps the first
/// `8 + 256` chunks).
const APA_WIPE_CHUNK_START: u32 = 8;

/// Initial partition size created by `hddFormat` (128 MB).
const APA_FORMAT_PART_SIZE: u32 = 1024 * 256;

/// `apa_header_t` field offsets used for direct header mutation.
const H_NEXT: usize = 8;
/// PREV offset.
const H_PREV: usize = 12;
/// ID offset.
const H_ID: usize = 16;
/// START offset.
const H_START: usize = 64;
/// LENGTH offset.
const H_LENGTH: usize = 68;
/// TYPE offset.
const H_TYPE: usize = 72;
/// FLAGS offset.
const H_FLAGS: usize = 74;
/// NSUB offset.
const H_NSUB: usize = 76;
/// CREATED offset.
const H_CREATED: usize = 80;
/// MAIN offset.
const H_MAIN: usize = 88;
/// NUMBER offset.
const H_NUMBER: usize = 92;
/// MODVER offset.
const H_MODVER: usize = 96;
/// MBR payload offset.
const H_MBR: usize = 256;
/// Sub-partition table offset.
const H_SUBS: usize = 512;
/// APA_IDMAX.
const APA_IDMAX: usize = 32;

/// APA_PASSMAX.
const APA_PASSMAX: usize = 8;
/// APA_MAXSUB.
const APA_MAXSUB: usize = 64;
/// APA_FLAG_SUB.
const APA_FLAG_SUB: u16 = 0x0001;
/// `apaMBRMagic` (32 bytes at header offset 256).
const APA_MBR_MAGIC: &[u8; 32] = b"Sony Computer Entertainment Inc.";

/// errno values.
const EPERM: i32 = 1;
/// ENOENT.
const ENOENT: i32 = 2;
/// EIO.
const EIO: i32 = 5;
/// ENXIO.
const ENXIO: i32 = 6;
/// EACCES.
const EACCES: i32 = 13;
/// EBUSY.
const EBUSY: i32 = 16;
/// EEXIST.
const EEXIST: i32 = 17;

/// EFBIG.
const EFBIG: i32 = 27;
/// EINVAL.
const EINVAL: i32 = 22;
/// EMFILE.
const EMFILE: i32 = 24;
/// ENODEV.
const ENODEV: i32 = 19;
/// ENOTDIR.
const ENOTDIR: i32 = 20;

/// ENOSPC.
const ENOSPC: i32 = 28;

/// Open flags (io_common bits on the IOP side).
const O_WRONLY: i32 = 0x0002;
/// O_CREAT.
const O_CREAT: i32 = 0x0200;

/// `HDIOC_*` devctl commands (`hdd-ioctl.h`).
const HDIOC_MAXSECTOR: i32 = 0x4801;
/// TOTALSECTOR.
const HDIOC_TOTALSECTOR: i32 = 0x4802;
/// IDLE.
const HDIOC_IDLE: i32 = 0x4803;
/// FLUSH.
const HDIOC_FLUSH: i32 = 0x4804;
/// SWAPTMP.
const HDIOC_SWAPTMP: i32 = 0x4805;
/// DEV9OFF.
const HDIOC_DEV9OFF: i32 = 0x4806;
/// STATUS.
const HDIOC_STATUS: i32 = 0x4807;
/// FORMATVER.
const HDIOC_FORMATVER: i32 = 0x4808;
/// SMARTSTAT.
const HDIOC_SMARTSTAT: i32 = 0x4809;
/// FREESECTOR.
const HDIOC_FREESECTOR: i32 = 0x480A;
/// IDLEIMM.
const HDIOC_IDLEIMM: i32 = 0x480B;
/// GETTIME (`apa_ps2time_t`).
const HDIOC_GETTIME: i32 = 0x6832;
/// SETOSDMBR (`hddSetOsdMBR_t`).
const HDIOC_SETOSDMBR: i32 = 0x6833;
/// GETSECTORERROR.
const HDIOC_GETSECTORERROR: i32 = 0x6834;
/// GETERRORPARTNAME.
const HDIOC_GETERRORPARTNAME: i32 = 0x6835;
/// READSECTOR (`hddAtaTransfer_t`).
const HDIOC_READSECTOR: i32 = 0x6836;
/// SCEIDENTIFY (drive identify data).
const HDIOC_SCEIDENTIFY: i32 = 0x6838;
/// WRITESECTOR (`hddAtaTransfer_t`).
const HDIOC_WRITESECTOR: i32 = 0x6837;

/// `HIOC*` ioctl2 commands (`hdd-ioctl.h`).
const HIOCADDSUB: i32 = 0x6801;
/// DELSUB.
const HIOCDELSUB: i32 = 0x6802;
/// NSUB.
const HIOCNSUB: i32 = 0x6803;
/// FLUSH.
const HIOCFLUSH: i32 = 0x6804;
/// TRANSFER.
const HIOCTRANSFER: i32 = 0x6832;
/// GETSIZE.
const HIOCGETSIZE: i32 = 0x6833;
/// SETPARTERROR.
const HIOCSETPARTERROR: i32 = 0x6834;
/// GETPARTERROR.
const HIOCGETPARTERROR: i32 = 0x6835;

// --- state ---

/// One claimed block device (upstream mount-info slot).
struct Vol {
    mounted: bool,
    /// volume index = ATA/BDM unit (upstream `hddDevices[i]`).
    unit: i32,
    #[cfg(feature = "bdm")]
    bd: *mut BlockDevice,
    /// vhdd file descriptor (iomanx flavor; -1 = BDM backend).
    fd: i32,
    total: u32,
    part_max: u32,
    format_ver: u32,
}

const VOL_EMPTY: Vol = Vol {
    mounted: false,
    unit: 0,
    #[cfg(feature = "bdm")]
    bd: core::ptr::null_mut(),
    fd: -1,
    total: 0,
    part_max: 0,
    format_ver: 0,
};

/// One open partition (upstream `hdd_file_slot_t` subset).
struct Slot {
    used: bool,
    unit: u8,
    is_dir: bool,
    /// Byte position in sectors (upstream `post`).
    post: u32,
    nsub: u16,
    ptype: u16,
    id: [u8; APA_IDMAX],
    /// parts[0] = main, parts[1..] = subs (start/length pairs).
    parts_start: [u32; APA_MAXSUB + 1],
    parts_len: [u32; APA_MAXSUB + 1],
    /// dread cursor: next header sector, u32::MAX = end.
    next_sector: u32,
}

const SLOT_EMPTY: Slot = Slot {
    used: false,
    unit: 0,
    is_dir: false,
    post: 0,
    nsub: 0,
    ptype: 0,
    id: [0; APA_IDMAX],
    parts_start: [0; APA_MAXSUB + 1],
    parts_len: [0; APA_MAXSUB + 1],
    next_sector: 0,
};

#[repr(align(64))]
struct AlignBuf([u8; 1024]);

/// Module state.
struct Inner {
    vols: [Vol; MAX_VOLUMES],
    slots: [Slot; MAX_OPEN],
    lock_sema: i32,
    hdr: AlignBuf,
    hdr2: AlignBuf,
    hdr3: AlignBuf,
    journal: AlignBuf,
    /// Last RTC value (`apaGetTime`'s static buffer): year 2000 fallback.
    time: [u8; 8],
}

static mut DATA: Inner = Inner {
    vols: [VOL_EMPTY; MAX_VOLUMES],
    slots: [SLOT_EMPTY; MAX_OPEN],
    lock_sema: -1,
    hdr: AlignBuf([0; 1024]),
    hdr2: AlignBuf([0; 1024]),
    hdr3: AlignBuf([0; 1024]),
    journal: AlignBuf([0; 1024]),
    time: [0, 7, 6, 5, 4, 3, 0xD0, 0x07],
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
fn wd16(p: *mut u8, v: u16) {
    unsafe {
        *p = v as u8;
        *p.add(1) = (v >> 8) as u8;
    }
}
#[inline(always)]
fn wd32(p: *mut u8, v: u32) {
    unsafe {
        *p = v as u8;
        *p.add(1) = (v >> 8) as u8;
        *p.add(2) = (v >> 16) as u8;
        *p.add(3) = (v >> 24) as u8;
    }
}

#[cfg(feature = "bdm")]
#[inline(never)]
fn bd_read_sectors(bd: *mut BlockDevice, lba: u64, buf: *mut u8, count: u16) -> i32 {
    unsafe {
        match (*bd).read {
            Some(f) => f(bd, lba, buf as *mut c_void, count),
            None => -1,
        }
    }
}

#[cfg(feature = "bdm")]
#[inline(never)]
fn bd_write_sectors(bd: *mut BlockDevice, lba: u64, buf: *const u8, count: u16) -> i32 {
    unsafe {
        match (*bd).write {
            Some(f) => f(bd, lba, buf as *const c_void, count),
            None => -1,
        }
    }
}

/// Sector read for a volume: vhdd file backend when the
/// `iomanx` flavor mounted an image (`fd >= 0`), BDM
/// otherwise (upstream `blkIoDmaTransfer` split).
#[inline(never)]
fn vol_read_sectors(v: *const Vol, lba: u64, buf: *mut u8, count: u16) -> i32 {
    #[cfg(feature = "iomanx")]
    unsafe {
        let fd = (*v).fd;
        if fd >= 0 {
            use prussia_iop_rt::imports::{iomanX_lseek64, iomanX_read};
            if iomanX_lseek64(fd, (lba as i64) << 9, 0) < 0 {
                return -1;
            }
            let mut done = 0usize;
            let total = count as usize * 512;
            while done < total {
                let r = iomanX_read(fd, buf.add(done) as *mut c_void, (total - done) as i32);
                if r <= 0 {
                    return -1;
                }
                done += r as usize;
            }
            return count as i32;
        }
    }
    #[cfg(any(feature = "atad", feature = "bdm"))]
    unsafe {
        #[cfg(feature = "atad")]
        {
            // upstream blkIoDmaTransfer() -> sceAtaDmaTransfer(),
            // with the volume index as the ATA device.
            let n = sceAtaDmaTransfer((*v).unit, buf as *mut c_void, lba as u32, count as u32, 0);
            if n != 0 {
                return -1;
            }
            return count as i32;
        }
        #[cfg(all(feature = "bdm", not(feature = "atad")))]
        {
            bd_read_sectors((*v).bd, lba, buf, count)
        }
    }
    #[cfg(not(any(feature = "atad", feature = "bdm")))]
    unsafe {
        let _ = v;
        let _ = lba;
        let _ = buf;
        let _ = count;
        -1
    }
}

/// Sector write for a volume (mirror of [`vol_read_sectors`]).
#[inline(never)]
fn vol_write_sectors(v: *const Vol, lba: u64, buf: *const u8, count: u16) -> i32 {
    #[cfg(feature = "iomanx")]
    unsafe {
        let fd = (*v).fd;
        if fd >= 0 {
            use prussia_iop_rt::imports::{iomanX_lseek64, iomanX_write};
            if iomanX_lseek64(fd, (lba as i64) << 9, 0) < 0 {
                return -1;
            }
            let mut done = 0usize;
            let total = count as usize * 512;
            while done < total {
                let r = iomanX_write(fd, buf.add(done) as *const c_void, (total - done) as i32);
                if r <= 0 {
                    return -1;
                }
                done += r as usize;
            }
            return count as i32;
        }
    }
    #[cfg(any(feature = "atad", feature = "bdm"))]
    unsafe {
        #[cfg(feature = "atad")]
        {
            // dir 1 = write (see sceAtaDmaTransfer).
            let n = sceAtaDmaTransfer((*v).unit, buf as *mut c_void, lba as u32, count as u32, 1);
            if n != 0 {
                return -1;
            }
            return count as i32;
        }
        #[cfg(all(feature = "bdm", not(feature = "atad")))]
        {
            bd_write_sectors((*v).bd, lba, buf, count)
        }
    }
    #[cfg(not(any(feature = "atad", feature = "bdm")))]
    unsafe {
        let _ = v;
        let _ = lba;
        let _ = buf;
        let _ = count;
        -1
    }
}

/// Recompute the APA header checksum (sum of words 1..256) into word 0.
#[inline(never)]
fn header_update_checksum(buf: *mut u8) {
    unsafe {
        let mut sum: u32 = 0;
        let mut i = 1usize;
        while i < 256 {
            sum = sum.wrapping_add(rd32(buf.add(i * 4)));
            i += 1;
        }
        wd32(buf, sum);
    }
}

/// Zero the in-memory APA journal and stamp its magic
/// (`apaJournalInit`/`apaJournalReset` payload).
#[inline(never)]
fn journal_init() {
    unsafe {
        let d = inner();
        let j = (*d).journal.0.as_mut_ptr();
        core::ptr::write_bytes(j, 0, 512);
        wd32(j, APAL_MAGIC);
    }
}

/// Stage one header in the on-disk journal (`apaJournalWrite`): checksum
/// it in place, copy it to the journal area and record its target lba.
#[inline(never)]
fn journal_stage(vol: *const Vol, lba: u32, hdr: *mut u8) -> bool {
    unsafe {
        header_update_checksum(hdr);
        let d = inner();
        let j = (*d).journal.0.as_mut_ptr();
        let num = rd32(j.add(4)) as usize;
        if num >= 126 {
            return false;
        }
        if vol_write_sectors(vol, APA_SECTOR_APAL_HEADERS as u64 + 2 * num as u64, hdr, 2) != 2 {
            return false;
        }
        wd32(j.add(8 + num * 4), lba);
        wd32(j.add(4), (num + 1) as u32);
        true
    }
}

/// Write the staged journal to disk (`apaJournalFlush`).
#[inline(never)]
fn journal_commit(vol: *const Vol) -> bool {
    unsafe {
        let d = inner();
        let j = (*d).journal.0.as_ptr();
        vol_write_sectors(vol, APA_SECTOR_APAL as u64, j, 1) == 1
    }
}

/// Erase the on-disk journal (`apaJournalReset`).
#[inline(never)]
fn journal_erase(vol: *const Vol) -> bool {
    unsafe {
        let d = inner();
        let j = (*d).journal.0.as_mut_ptr();
        core::ptr::write_bytes(j, 0, 512);
        wd32(j, APAL_MAGIC);
        vol_write_sectors(vol, APA_SECTOR_APAL as u64, j, 1) == 1
    }
}

/// Write one already-staged header to its final location.
#[inline(never)]
fn header_write(vol: *const Vol, lba: u32, hdr: *const u8) -> bool {
    vol_write_sectors(vol, lba as u64, hdr, 2) == 2
}

/// BCD to binary (`btoi` in `misc.c`).
#[inline(always)]
fn btoi(v: u8) -> u8 {
    (v & 0x0F) + ((v >> 4) * 10)
}

/// `apaGetTime` (`misc.c`): read the RTC through cdvdman, retrying while
/// the drive reports it is not ready. Keeps the last value (initially
/// 2000-01-01 07:06:05) when the clock cannot be read.
#[inline(never)]
fn apa_get_time(tm: *mut u8) {
    unsafe {
        let d = inner();
        let t = (*d).time.as_mut_ptr();
        let mut cd = CdClock::default();
        let mut i = 0;
        while i < 20 {
            let ret = sceCdReadClock(&mut cd);
            if ret != 0 && cd.stat == 0 {
                *t.add(1) = btoi(cd.second);
                *t.add(2) = btoi(cd.minute);
                *t.add(3) = btoi(cd.hour);
                *t.add(4) = btoi(cd.day);
                *t.add(5) = btoi(cd.month & 0x7F);
                let year = btoi(cd.year) as u16 + 2000;
                *t.add(6) = year as u8;
                *t.add(7) = (year >> 8) as u8;
                break;
            } else if cd.stat & 0x80 == 0 {
                break;
            }
            DelayThread(100000);
            i += 1;
        }
        core::ptr::copy_nonoverlapping(t, tm, 8);
    }
}

/// Parsed fields of one APA header (offsets per `apa_header_t`).
#[derive(Clone, Copy)]
struct HdrInfo {
    next: u32,
    id: [u8; APA_IDMAX],
    start: u32,
    length: u32,
    ptype: u16,
    flags: u16,
    nsub: u16,
    created: [u8; 8],
    main: u32,
    number: u32,
}

const HDR_EMPTY: HdrInfo = HdrInfo {
    next: 0,
    id: [0; APA_IDMAX],
    start: 0,
    length: 0,
    ptype: 0,
    flags: 0,
    nsub: 0,
    created: [0; 8],
    main: 0,
    number: 0,
};

#[inline(never)]
fn parse_header(buf: *const u8) -> HdrInfo {
    unsafe {
        let mut id = [0u8; APA_IDMAX];
        core::ptr::copy_nonoverlapping(buf.add(16), id.as_mut_ptr(), APA_IDMAX);
        let mut created = [0u8; 8];
        core::ptr::copy_nonoverlapping(buf.add(80), created.as_mut_ptr(), 8);
        HdrInfo {
            next: rd32(buf.add(8)),
            id,
            start: rd32(buf.add(64)),
            length: rd32(buf.add(68)),
            ptype: rd16(buf.add(72)),
            flags: rd16(buf.add(74)),
            nsub: rd16(buf.add(76)) as u16,
            created,
            main: rd32(buf.add(88)),
            number: rd32(buf.add(92)),
        }
    }
}

/// `apaCheckSum(header, full)`: wrapping u32 sum of words
/// 1..256. GPT flavor (`APA_SUPPORT_GPT` in `apaReadHeader`):
/// at the MBR sector only, a full-checksum failure falls back
/// to the first-128-words sum.
#[inline(never)]
fn header_checksum_ok(buf: *const u8, lba: u32) -> bool {
    unsafe {
        let stored = rd32(buf);
        let mut sum: u32 = 0;
        let mut i = 1;
        while i < 256 {
            sum = sum.wrapping_add(rd32(buf.add(i * 4)));
            i += 1;
        }
        if sum == stored {
            return true;
        }
        #[cfg(feature = "gpt")]
        if lba == 0 {
            let mut half: u32 = 0;
            let mut j = 1;
            while j < 128 {
                half = half.wrapping_add(rd32(buf.add(j * 4)));
                j += 1;
            }
            return half == stored;
        }
        let _ = lba;
        false
    }
}

/// Read+validate one header (2 sectors) into `buf`.
#[inline(never)]
fn read_header(vol: *const Vol, lba: u32, buf: *mut u8) -> bool {
    unsafe {
        if vol_read_sectors(vol, lba as u64, buf, APA_HDR_SECTORS) != APA_HDR_SECTORS as i32 {
            return false;
        }
        if rd32(buf.add(4)) != APA_MAGIC {
            return false;
        }
        header_checksum_ok(buf, lba)
    }
}

// --- APA partition-table mutation (hdd_fio.c / apa.c / hdd.c) ---

/// Flush the volume's write cache (`blkIoFlushCache`).
#[inline(never)]
fn vol_flush(v: *const Vol) {
    #[cfg(feature = "atad")]
    unsafe {
        sceAtaFlushCache((*v).unit);
    }
    #[cfg(all(feature = "bdm", not(feature = "atad")))]
    unsafe {
        if let Some(f) = (*(*v).bd).flush {
            f((*v).bd);
        }
    }
    #[cfg(not(any(feature = "atad", feature = "bdm")))]
    unsafe {
        let _ = v;
    }
}

/// Write `n` headers through the APA journal: stage them all, commit
/// the journal, write the final locations, then erase the journal
/// (upstream `apaCacheFlushAllDirty`).
#[inline(never)]
fn journal_write_n(vol: *const Vol, lbas: *const u32, hdrs: *const *mut u8, n: usize) -> bool {
    unsafe {
        let mut i = 0;
        while i < n {
            if !journal_stage(vol, *lbas.add(i), *hdrs.add(i)) {
                return false;
            }
            i += 1;
        }
        if !journal_commit(vol) {
            return false;
        }
        let mut ok = true;
        let mut j = 0;
        while j < n {
            if !header_write(vol, *lbas.add(j), *hdrs.add(j)) {
                ok = false;
            }
            j += 1;
        }
        let erased = journal_erase(vol);
        ok && erased
    }
}

/// Write one journaled header.
#[inline(never)]
fn journal_write1(vol: *const Vol, lba: u32, hdr: *mut u8) -> bool {
    let lbas = [lba];
    let hdrs = [hdr];
    journal_write_n(vol, lbas.as_ptr(), hdrs.as_ptr(), 1)
}

/// Write two journaled headers.
#[inline(never)]
fn journal_write2(vol: *const Vol, lba1: u32, h1: *mut u8, lba2: u32, h2: *mut u8) -> bool {
    let lbas = [lba1, lba2];
    let hdrs = [h1, h2];
    journal_write_n(vol, lbas.as_ptr(), hdrs.as_ptr(), 2)
}

/// `apaRemovePartition`: turn a header into an empty block.
#[inline(never)]
fn header_set_empty(buf: *mut u8, start: u32, next: u32, prev: u32, length: u32) {
    unsafe {
        core::ptr::write_bytes(buf, 0, APA_HDR_BYTES);
        wd32(buf.add(4), APA_MAGIC);
        wd32(buf.add(H_NEXT), next);
        wd32(buf.add(H_PREV), prev);
        wd32(buf.add(H_START), start);
        wd32(buf.add(H_LENGTH), length);
        let id = b"__empty\0";
        core::ptr::copy_nonoverlapping(id.as_ptr(), buf.add(H_ID), 8);
    }
}

/// Copy a NUL-terminated id into a 32-byte header id field. Kept out of
/// line so LLVM cannot turn the constant string copy into an unpaired
/// `lwl`/`lwr` address sequence (srxfixup rejects that).
#[inline(never)]
fn copy_id(dst: *mut u8, src: *const u8) {
    unsafe {
        let mut i = 0usize;
        loop {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 || i + 1 >= APA_IDMAX {
                break;
            }
            i += 1;
        }
    }
}

/// `apaMakeEmpty`: keep the links and length, clear everything else.
#[inline(never)]
fn make_empty(buf: *mut u8) {
    unsafe {
        let start = rd32(buf.add(H_START));
        let next = rd32(buf.add(H_NEXT));
        let prev = rd32(buf.add(H_PREV));
        let length = rd32(buf.add(H_LENGTH));
        header_set_empty(buf, start, next, prev, length);
        apa_get_time(buf.add(H_CREATED));
    }
}

/// Sentinel for a failed header-chain helper (a real header lba never
/// reaches it).
const APA_LBA_INVALID: u32 = u32::MAX;

/// `apaDeleteFixPrev`: merge the deleted block with preceding empty
/// blocks. Returns the (possibly moved) header lba, or
/// [`APA_LBA_INVALID`].
#[inline(never)]
fn delete_fix_prev(vol: *mut Vol, start_lba: u32) -> u32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let buf2 = (*d).hdr2.0.as_mut_ptr();
        if !read_header(vol, start_lba, buf) {
            return APA_LBA_INVALID;
        }
        let saved_length = rd32(buf.add(H_LENGTH));
        let saved_next = rd32(buf.add(H_NEXT));
        let mut length = saved_length;
        let mut cur_start = rd32(buf.add(H_START));
        loop {
            if cur_start == 0 {
                break;
            }
            let prev = rd32(buf.add(H_PREV));
            if !read_header(vol, prev, buf2) {
                return APA_LBA_INVALID;
            }
            let tmp = rd32(buf2.add(H_LENGTH)).wrapping_add(length);
            if tmp == 0 || tmp > 0x1F_FFFF {
                break;
            }
            if rd16(buf2.add(H_TYPE)) != 0 {
                break;
            }
            if rd32(buf2.add(H_START)) % tmp != 0 || (tmp & (tmp - 1)) != 0 {
                break;
            }
            length = tmp;
            core::ptr::copy_nonoverlapping(buf2, buf, APA_HDR_BYTES);
            cur_start = rd32(buf.add(H_START));
        }
        if length != saved_length {
            if !read_header(vol, saved_next, buf2) {
                return APA_LBA_INVALID;
            }
            wd32(buf.add(H_LENGTH), length);
            wd32(buf.add(H_NEXT), cur_start.wrapping_add(length));
            wd32(buf2.add(H_PREV), cur_start);
            let ok = if saved_next == cur_start {
                journal_write1(vol, cur_start, buf)
            } else {
                journal_write2(vol, cur_start, buf, saved_next, buf2)
            };
            if !ok {
                return APA_LBA_INVALID;
            }
        }
        cur_start
    }
}

/// `apaDeleteFixNext`: merge the deleted block with following empty
/// blocks. Returns the (possibly moved) header lba, or
/// [`APA_LBA_INVALID`].
#[inline(never)]
fn delete_fix_next(vol: *mut Vol, start_lba: u32) -> u32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let buf2 = (*d).hdr2.0.as_mut_ptr();
        if !read_header(vol, start_lba, buf) {
            return APA_LBA_INVALID;
        }
        let saved_length = rd32(buf.add(H_LENGTH));
        let mut length = saved_length;
        let mut lnext = rd32(buf.add(H_NEXT));
        let this_start = rd32(buf.add(H_START));
        loop {
            if lnext == 0 {
                break;
            }
            if !read_header(vol, lnext, buf2) {
                return APA_LBA_INVALID;
            }
            let tmp = rd32(buf2.add(H_LENGTH)).wrapping_add(length);
            if tmp == 0 || tmp > 0x1F_FFFF {
                break;
            }
            if rd16(buf2.add(H_TYPE)) != 0 {
                break;
            }
            if this_start % tmp != 0 || (tmp & (tmp - 1)) != 0 {
                break;
            }
            length = tmp;
            lnext = rd32(buf2.add(H_NEXT));
        }
        if length != saved_length {
            if !read_header(vol, lnext, buf2) {
                return APA_LBA_INVALID;
            }
            wd32(buf.add(H_LENGTH), length);
            wd32(buf.add(H_NEXT), lnext);
            make_empty(buf);
            wd32(buf2.add(H_PREV), this_start);
            let ok = if lnext == this_start {
                journal_write1(vol, this_start, buf)
            } else {
                journal_write2(vol, this_start, buf, lnext, buf2)
            };
            if !ok {
                return APA_LBA_INVALID;
            }
        }
        this_start
    }
}

/// `apaDelete`: unlink a partition header and merge the freed space
/// with neighbouring empty blocks. Returns 0 or a negative errno.
#[inline(never)]
fn apa_delete(vol: *mut Vol, start_lba: u32) -> i32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let buf2 = (*d).hdr2.0.as_mut_ptr();
        if start_lba == 0 {
            return -EACCES;
        }
        if !read_header(vol, start_lba, buf) {
            return -EIO;
        }
        if rd32(buf.add(H_NEXT)) == 0 {
            // Last partition: walk back to the first non-empty header
            // and truncate the chain there.
            if !read_header(vol, APA_SECTOR_MBR, buf2) {
                return -EIO;
            }
            let mut guard = 0u32;
            loop {
                let prev = rd32(buf.add(H_PREV));
                if !read_header(vol, prev, buf) {
                    return 0;
                }
                wd32(buf.add(H_NEXT), 0);
                wd32(buf2.add(H_PREV), rd32(buf.add(H_START)));
                // At the MBR, prev and the MBR are the same header.
                let ok = if prev == APA_SECTOR_MBR {
                    journal_write1(vol, prev, buf)
                } else {
                    journal_write2(vol, prev, buf, APA_SECTOR_MBR, buf2)
                };
                if !ok {
                    return -EIO;
                }
                guard += 1;
                if rd16(buf.add(H_TYPE)) != 0 || guard > 300 {
                    break;
                }
            }
            0
        } else {
            let length0 = rd32(buf.add(H_LENGTH));
            let mut cur = start_lba;
            let mut i = 0;
            while i < 2 {
                let r = delete_fix_prev(vol, cur);
                if r == APA_LBA_INVALID {
                    return 0;
                }
                cur = r;
                let r = delete_fix_next(vol, cur);
                if r == APA_LBA_INVALID {
                    return 0;
                }
                cur = r;
                i += 1;
            }
            if !read_header(vol, cur, buf) {
                return -EIO;
            }
            if rd32(buf.add(H_START)) == start_lba && rd32(buf.add(H_LENGTH)) == length0 {
                make_empty(buf);
                if !journal_write1(vol, cur, buf) {
                    return -EIO;
                }
            }
            0
        }
    }
}

/// `apaFillHeader`: initialise a partition header for `id`.
#[inline(never)]
fn fill_partition_header(
    buf: *mut u8,
    id: *const u8,
    start: u32,
    next: u32,
    prev: u32,
    length: u32,
    ptype: u16,
    flags: u16,
    main_start: u32,
    number: u32,
) {
    unsafe {
        core::ptr::write_bytes(buf, 0, APA_HDR_BYTES);
        wd32(buf.add(4), APA_MAGIC);
        wd32(buf.add(H_NEXT), next);
        wd32(buf.add(H_PREV), prev);
        wd32(buf.add(H_START), start);
        wd32(buf.add(H_LENGTH), length);
        wd16(buf.add(H_TYPE), ptype);
        wd16(buf.add(H_FLAGS), flags);
        wd32(buf.add(H_MODVER), APA_MODVER);
        let mut i = 0;
        while i < APA_IDMAX && *id.add(i) != 0 {
            *buf.add(H_ID + i) = *id.add(i);
            i += 1;
        }
        if flags & APA_FLAG_SUB != 0 {
            wd32(buf.add(H_MAIN), main_start);
            wd32(buf.add(H_NUMBER), number);
        }
        // rpwd/fpwd stay zero: passwords are not handled (crate docs).
        apa_get_time(buf.add(H_CREATED));
    }
}

/// Write the link updates of `hddAddPartitionHere` (this/next/new).
/// When `this` and `next` are the same header (the MBR at the start of
/// a fresh disk) both link fields live in one buffer, so it is written
/// once instead of letting the second copy clobber the first.
#[inline(never)]
fn write_partition_links(vol: *const Vol, this: *mut u8, nxt: *mut u8, new: *mut u8) -> bool {
    unsafe {
        let this_lba = rd32(this.add(H_START));
        let next_lba = rd32(nxt.add(H_START));
        if this_lba == next_lba {
            wd32(this.add(H_PREV), rd32(nxt.add(H_PREV)));
            let lbas = [this_lba, rd32(new.add(H_START))];
            let hdrs = [this, new];
            journal_write_n(vol, lbas.as_ptr(), hdrs.as_ptr(), 2)
        } else {
            let lbas = [this_lba, next_lba, rd32(new.add(H_START))];
            let hdrs = [this, nxt, new];
            journal_write_n(vol, lbas.as_ptr(), hdrs.as_ptr(), 3)
        }
    }
}

/// `hddAddPartitionHere`: append a partition of `size` sectors after
/// the header at `sector`, aligning the start and splitting off empty
/// blocks when needed. Returns the new partition start or an errno.
#[inline(never)]
fn hdd_add_partition_here(
    vol: *mut Vol,
    id: *const u8,
    size: u32,
    sector: u32,
    ptype: u16,
    flags: u16,
    main_start: u32,
    number: u32,
    empty_blocks: *const u32,
) -> i32 {
    unsafe {
        if size == 0 {
            return -EINVAL;
        }
        // Reuse a suitable empty block when one was recorded.
        let mut e = 0usize;
        while e < 32 {
            if (1u32 << e) >= size && *empty_blocks.add(e) != 0 {
                return insert_partition(
                    vol,
                    id,
                    size,
                    *empty_blocks.add(e),
                    ptype,
                    flags,
                    main_start,
                    number,
                );
            }
            e += 1;
        }
        let d = inner();
        let this = (*d).hdr.0.as_mut_ptr();
        let nxt = (*d).hdr2.0.as_mut_ptr();
        let new = (*d).hdr3.0.as_mut_ptr();
        if !read_header(vol, sector, this) {
            return -EIO;
        }
        let mut part_end = rd32(this.add(H_START)).wrapping_add(rd32(this.add(H_LENGTH)));
        let some_size = part_end % size;
        let tmp = if some_size != 0 { size - some_size } else { 0 };
        if (*vol).total < part_end.wrapping_add(size).wrapping_add(tmp) || part_end < sector {
            return -ENOSPC;
        }
        if !read_header(vol, APA_SECTOR_MBR, nxt) {
            return -EIO;
        }
        #[cfg(feature = "posix")]
        let minsize: u32 = 0x3FFF;
        #[cfg(not(feature = "posix"))]
        let minsize: u32 = 0x3FFFF;
        while part_end % size != 0 {
            let mut temp_size = size >> 1;
            if part_end % (minsize + 1) != 0 {
                return -EINVAL;
            }
            while minsize < temp_size {
                if part_end % temp_size == 0 {
                    header_set_empty(new, part_end, 0, rd32(this.add(H_START)), temp_size);
                    apa_get_time(new.add(H_CREATED));
                    wd32(this.add(H_NEXT), part_end);
                    wd32(nxt.add(H_PREV), part_end);
                    if !write_partition_links(vol, this, nxt, new) {
                        return -EIO;
                    }
                    core::ptr::copy_nonoverlapping(new, this, APA_HDR_BYTES);
                    part_end += temp_size;
                    break;
                }
                temp_size >>= 1;
            }
        }
        fill_partition_header(
            new,
            id,
            part_end,
            0,
            rd32(this.add(H_START)),
            size,
            ptype,
            flags,
            main_start,
            number,
        );
        wd32(this.add(H_NEXT), part_end);
        wd32(nxt.add(H_PREV), part_end);
        if !write_partition_links(vol, this, nxt, new) {
            return -EIO;
        }
        part_end as i32
    }
}

/// `apaInsertPartition`: place a partition inside an existing empty
/// block, halving it until the size matches. Returns the new start or
/// an errno.
#[inline(never)]
fn insert_partition(
    vol: *mut Vol,
    id: *const u8,
    size: u32,
    sector: u32,
    ptype: u16,
    flags: u16,
    main_start: u32,
    number: u32,
) -> i32 {
    unsafe {
        let d = inner();
        let this = (*d).hdr.0.as_mut_ptr();
        let nxt = (*d).hdr2.0.as_mut_ptr();
        let empty = (*d).hdr3.0.as_mut_ptr();
        if !read_header(vol, sector, this) {
            return -EIO;
        }
        while rd32(this.add(H_LENGTH)) != size {
            let next_lba = rd32(this.add(H_NEXT));
            if !read_header(vol, next_lba, nxt) {
                return -EIO;
            }
            let half = rd32(this.add(H_LENGTH)) >> 1;
            wd32(this.add(H_LENGTH), half);
            header_set_empty(
                empty,
                rd32(this.add(H_START)) + half,
                next_lba,
                rd32(this.add(H_START)),
                half,
            );
            apa_get_time(empty.add(H_CREATED));
            wd32(this.add(H_NEXT), rd32(this.add(H_START)) + half);
            wd32(nxt.add(H_PREV), rd32(this.add(H_START)) + half);
            if !write_partition_links(vol, this, nxt, empty) {
                return -EIO;
            }
        }
        fill_partition_header(
            this,
            id,
            rd32(this.add(H_START)),
            rd32(this.add(H_NEXT)),
            rd32(this.add(H_PREV)),
            size,
            ptype,
            flags,
            main_start,
            number,
        );
        let start = rd32(this.add(H_START));
        if !journal_write1(vol, start, this) {
            return -EIO;
        }
        start as i32
    }
}

/// `hddFormat`: wipe the partition table and rebuild the MBR plus the
/// default partitions (or the XOSD `__common`-only variant).
#[inline(never)]
fn hdd_format(vol: *mut Vol) -> i32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        core::ptr::write_bytes(buf, 0, APA_HDR_BYTES);
        // Clear the error records.
        if vol_write_sectors(vol, APA_SECTOR_SECTOR_ERROR as u64, buf, 1) != 1 {
            return -EIO;
        }
        if vol_write_sectors(vol, APA_SECTOR_PART_ERROR as u64, buf, 1) != 1 {
            return -EIO;
        }
        // Wipe the headers in 128 MB chunks.
        #[cfg(feature = "xosd")]
        let wipe_start = 1024 * (APA_WIPE_CHUNK_START + 256);
        #[cfg(not(feature = "xosd"))]
        let wipe_start = 1024 * APA_WIPE_CHUNK_START;
        let total = (*vol).total;
        let mut i = wipe_start;
        while i < total {
            if vol_write_sectors(vol, i as u64, buf, APA_HDR_SECTORS) != APA_HDR_SECTORS as i32 {
                return -EIO;
            }
            i += 1024 * 256;
        }
        if !journal_erase(vol) {
            return -EIO;
        }

        #[cfg(not(feature = "xosd"))]
        {
            // Set up the MBR.
            core::ptr::write_bytes(buf, 0, APA_HDR_BYTES);
            wd32(buf.add(4), APA_MAGIC);
            wd32(buf.add(H_LENGTH), 1024 * 256); // 128MB
            wd16(buf.add(H_TYPE), APA_TYPE_MBR);
            let id = b"__mbr\0";
            copy_id(buf.add(H_ID), id.as_ptr());
            // APA_FORMAT_LOCK_MBR: the OSD/POSIX flavors lock the MBR
            // with the official "sce_mbr" passwords.
            #[cfg(any(feature = "posix", feature = "osd"))]
            {
                let mbr_pw = *b"sce_mbr\0";
                apa_encrypt_password(buf.add(H_ID), buf.add(48), mbr_pw.as_ptr());
                apa_encrypt_password(buf.add(H_ID), buf.add(56), mbr_pw.as_ptr());
            }
            let magic = core::hint::black_box(APA_MBR_MAGIC.as_ptr());
            core::ptr::copy_nonoverlapping(magic, buf.add(H_MBR), 32);
            wd32(buf.add(H_MBR + 32), APA_MBR_VERSION);
            wd32(buf.add(H_MBR + 36), 0);
            apa_get_time(buf.add(H_CREATED));
            apa_get_time(buf.add(H_MBR + 40));
            #[cfg(feature = "gpt")]
            {
                // protective MBR (apa_header_t.mbr.protective_mbr)
                let pm = H_MBR + 184;
                wd32(buf.add(pm), 0); // UniqueMbrSignature
                wd16(buf.add(pm + 4), 0); // Unknown
                *buf.add(pm + 6) = 0; // BootIndicator
                *buf.add(pm + 7) = 0; // StartHead
                *buf.add(pm + 8) = 2; // StartSector
                *buf.add(pm + 9) = 0; // StartTrack
                *buf.add(pm + 10) = 0xEE; // OSIndicator
                *buf.add(pm + 11) = 0xFF; // EndHead
                *buf.add(pm + 12) = 0xFF; // EndSector
                *buf.add(pm + 13) = 0xFF; // EndTrack
                wd32(buf.add(pm + 14), 1); // StartingLBA
                wd32(buf.add(pm + 18), (*vol).total - 1); // SizeInLBA
                wd16(buf.add(pm + 22), 0xAA55); // Signature
            }
            header_update_checksum(buf);
            if !header_write(vol, APA_SECTOR_MBR, buf) {
                return -EIO;
            }
            vol_flush(vol);
            (*vol).format_ver = APA_MBR_VERSION;
        }

        #[cfg(feature = "xosd")]
        {
            // Wipe-common-only variant: recreate __common after __sysconf.
            let mut sysconf = [0u8; APA_IDMAX];
            copy_id(sysconf.as_mut_ptr(), b"__sysconf\0".as_ptr());
            let mut info = HDR_EMPTY;
            if !find_main_partition(vol, &sysconf, &mut info) {
                return -ENOENT;
            }
            let common = b"__common\0";
            let empty = [0u32; 32];
            let r = hdd_add_partition_here(
                vol,
                common.as_ptr(),
                APA_FORMAT_PART_SIZE,
                info.start,
                APA_TYPE_PFS,
                0,
                0,
                0,
                empty.as_ptr(),
            );
            if r < 0 {
                return r;
            }
        }

        #[cfg(not(feature = "xosd"))]
        {
            let names: [*const u8; 4] = [
                b"__net\0".as_ptr(),
                b"__system\0".as_ptr(),
                b"__sysconf\0".as_ptr(),
                b"__common\0".as_ptr(),
            ];
            let names_ptr = names.as_ptr();
            let empty = [0u32; 32];
            let mut size = APA_FORMAT_PART_SIZE;
            let mut sector = 0u32;
            let mut k = 0;
            while k < 4 {
                let r = hdd_add_partition_here(
                    vol,
                    *names_ptr.add(k),
                    size,
                    sector,
                    APA_TYPE_PFS,
                    0,
                    0,
                    0,
                    empty.as_ptr(),
                );
                if r < 0 {
                    return r;
                }
                sector = r as u32;
                size <<= 1;
                if (*vol).part_max < size {
                    size = (*vol).part_max;
                }
                k += 1;
            }
        }
        0
    }
}

/// `hddRemove`: delete a partition (and its sub-partitions).
#[inline(never)]
fn hdd_remove(vol: *mut Vol, id: &[u8; APA_IDMAX], fpwd: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let unit = (*vol).unit;
        let mut i = 0;
        while i < MAX_OPEN {
            let s = (*d).slots.as_mut_ptr().add(i);
            if (*s).used && !(*s).is_dir && (*s).unit as i32 == unit && &(*s).id == id {
                return -EBUSY;
            }
            i += 1;
        }
        #[cfg(not(feature = "posix"))]
        {
            if id[0] == b'_' && id[1] == b'_' {
                return -EACCES;
            }
        }
        let mut info = HDR_EMPTY;
        if !find_main_partition(vol, id, &mut info) {
            return -ENOENT;
        }
        if apa_pass_cmp((*d).hdr.0.as_ptr().add(48), fpwd) != 0 {
            return -EACCES;
        }
        let main_start = info.start;
        let nsub = info.nsub as u32;
        let buf = (*d).hdr.0.as_mut_ptr();
        if !read_header(vol, main_start, buf) {
            return -EIO;
        }
        let mut subs = [0u32; APA_MAXSUB];
        let mut si = 0;
        while si < APA_MAXSUB && (si as u32) < nsub {
            subs[si] = rd32(buf.add(H_SUBS + si * 8));
            si += 1;
        }
        wd32(buf.add(H_NSUB), 0);
        if !journal_write1(vol, main_start, buf) {
            return -EIO;
        }
        let mut rv = 0;
        let mut j = nsub;
        while j > 0 {
            j -= 1;
            let sub_start = subs[j as usize];
            if !read_header(vol, sub_start, buf) {
                rv = -EIO;
                continue;
            }
            rv = apa_delete(vol, sub_start);
            if rv != 0 {
                return rv;
            }
        }
        if rv == 0 {
            apa_delete(vol, main_start)
        } else {
            rv
        }
    }
}

/// `apaAddEmptyBlock`: remember the first empty block of each power-of-two
/// length.
#[inline(always)]
fn add_empty_block(header: *const u8, empty: *mut u32) {
    unsafe {
        if rd16(header.add(H_TYPE)) != APA_TYPE_FREE {
            return;
        }
        let len = rd32(header.add(H_LENGTH));
        let mut i = 0usize;
        while i < 32 {
            if len == (1u32 << i) {
                if *empty.add(i) == APA_TYPE_FREE as u32 {
                    *empty.add(i) = rd32(header.add(H_START));
                }
                return;
            }
            i += 1;
        }
    }
}

/// Walk the header chain from the MBR collecting empty blocks
/// (`apaAddEmptyBlock` + `apaGetNextHeader`'s `prev` repair). Returns the
/// last header lba, or `u32::MAX` on a read error.
#[inline(never)]
fn walk_empty_blocks(vol: *mut Vol, empty: *mut u32) -> u32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let buf2 = (*d).hdr2.0.as_mut_ptr();
        let mut cur = APA_SECTOR_MBR;
        let mut guard = 0u32;
        if !read_header(vol, cur, buf) {
            return u32::MAX;
        }
        loop {
            add_empty_block(buf, empty);
            let next = rd32(buf.add(H_NEXT));
            if next == 0 {
                return cur;
            }
            if !read_header(vol, next, buf2) {
                return u32::MAX;
            }
            if rd32(buf2.add(H_PREV)) != cur {
                wd32(buf2.add(H_PREV), cur);
                if !journal_write1(vol, next, buf2) {
                    return u32::MAX;
                }
            }
            core::ptr::copy_nonoverlapping(buf2, buf, APA_HDR_BYTES);
            cur = next;
            guard += 1;
            if guard > 300 {
                return u32::MAX;
            }
        }
    }
}

/// NUL-terminated string equality.
#[inline(never)]
fn cstr_eq(a: *const u8, b: *const u8) -> bool {
    unsafe {
        let mut i = 0usize;
        loop {
            let x = *a.add(i);
            let y = *b.add(i);
            if x != y || x == 0 {
                return x == y;
            }
            i += 1;
        }
    }
}

/// Match `name` against a size table and return `base << index` sectors.
#[inline(never)]
fn lookup_size(name: *const u8, names: *const *const u8, n: usize, base: u32) -> i32 {
    unsafe {
        let mut i = 0usize;
        while i < n {
            if cstr_eq(name, *names.add(i)) {
                return (base << i) as i32;
            }
            i += 1;
        }
    }
    -EINVAL
}

/// `fioPartitionSizeLookUp`: "128M".."32G" (the POSIX flavor uses the
/// 8MB-based 13-entry table).
#[inline(never)]
fn partition_size_lookup(name: *const u8) -> i32 {
    #[cfg(feature = "posix")]
    {
        let names: [*const u8; 13] = [
            b"8M\0".as_ptr(),
            b"16M\0".as_ptr(),
            b"32M\0".as_ptr(),
            b"64M\0".as_ptr(),
            b"128M\0".as_ptr(),
            b"256M\0".as_ptr(),
            b"512M\0".as_ptr(),
            b"1G\0".as_ptr(),
            b"2G\0".as_ptr(),
            b"4G\0".as_ptr(),
            b"8G\0".as_ptr(),
            b"16G\0".as_ptr(),
            b"32G\0".as_ptr(),
        ];
        lookup_size(name, names.as_ptr(), 13, 2 * 8 * 1024)
    }
    #[cfg(not(feature = "posix"))]
    {
        let names: [*const u8; 9] = [
            b"128M\0".as_ptr(),
            b"256M\0".as_ptr(),
            b"512M\0".as_ptr(),
            b"1G\0".as_ptr(),
            b"2G\0".as_ptr(),
            b"4G\0".as_ptr(),
            b"8G\0".as_ptr(),
            b"16G\0".as_ptr(),
            b"32G\0".as_ptr(),
        ];
        lookup_size(name, names.as_ptr(), 9, 2 * 128 * 1024)
    }
}

/// `ioctl2AddSub`: append a sub-partition to the open partition.
#[inline(never)]
fn add_sub(file: *mut IopFile, size_name: *const u8) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -ENOENT;
        }
        if (*file).mode & O_WRONLY == 0 {
            return -EACCES;
        }
        if (*slot).nsub as usize >= APA_MAXSUB {
            return -EFBIG;
        }
        let size = partition_size_lookup(size_name);
        if size < 0 {
            return size;
        }
        let size = size as u32;
        let vol = vol_at((*slot).unit as i32);
        if vol.is_null() {
            return -ENODEV;
        }
        if (*vol).part_max < size {
            return -EINVAL;
        }
        let mut empty = [0u32; 32];
        let sector = walk_empty_blocks(vol, empty.as_mut_ptr());
        if sector == u32::MAX {
            return -EIO;
        }
        let main_start = (*slot).parts_start[0];
        let number = (*slot).nsub as u32 + 1;
        let zero_id = [0u8; APA_IDMAX];
        let r = hdd_add_partition_here(
            vol,
            zero_id.as_ptr(),
            size,
            sector,
            (*slot).ptype,
            APA_FLAG_SUB,
            main_start,
            number,
            empty.as_ptr(),
        );
        if r < 0 {
            return r;
        }
        let new_start = r as u32;
        let d = inner();
        let main = (*d).hdr.0.as_mut_ptr();
        if !read_header(vol, main_start, main) {
            return -EIO;
        }
        let idx = rd32(main.add(H_NSUB)) as usize;
        if idx >= APA_MAXSUB {
            return -EFBIG;
        }
        wd32(main.add(H_SUBS + idx * 8), new_start);
        wd32(main.add(H_SUBS + idx * 8 + 4), size);
        wd32(main.add(H_NSUB), idx as u32 + 1);
        if !journal_write1(vol, main_start, main) {
            return -EIO;
        }
        let sidx = (*slot).nsub as usize + 1;
        (*slot).nsub += 1;
        if sidx <= APA_MAXSUB {
            (*slot).parts_start[sidx] = new_start;
            (*slot).parts_len[sidx] = size;
        }
        0
    }
}

/// `ioctl2DeleteLastSub`: remove the last sub-partition.
#[inline(never)]
fn del_sub(file: *mut IopFile) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -ENOENT;
        }
        if (*file).mode & O_WRONLY == 0 {
            return -EACCES;
        }
        if (*slot).nsub == 0 {
            return -ENOENT;
        }
        let vol = vol_at((*slot).unit as i32);
        if vol.is_null() {
            return -ENODEV;
        }
        let d = inner();
        let main = (*d).hdr.0.as_mut_ptr();
        let main_start = (*slot).parts_start[0];
        if !read_header(vol, main_start, main) {
            return -EIO;
        }
        let nsub = rd32(main.add(H_NSUB));
        if nsub == 0 {
            return -ENOENT;
        }
        let sub_start = rd32(main.add(H_SUBS + (nsub as usize - 1) * 8));
        wd32(main.add(H_NSUB), nsub - 1);
        (*slot).nsub -= 1;
        if !journal_write1(vol, main_start, main) {
            return -EIO;
        }
        apa_delete(vol, sub_start)
    }
}

/// `apaGetPartitionMax` transliteration.
#[inline(never)]
fn apa_partition_max(total_lba: u32) -> u32 {
    // APA_WORKAROUND_LESS_THAN_40GB_CAPACITY (POSIX flavor).
    #[cfg(feature = "posix")]
    let total_lba = if total_lba < 0x04FF_FFFF {
        0x04FF_FFFF
    } else {
        total_lba
    };
    let t = total_lba >> 6;
    let mut i: u32 = 31;
    while i > 0 && ((1u32 << i) & t) == 0 {
        i -= 1;
    }
    let size = 1u32 << i;
    if size < t {
        i += 1;
    }
    if i > 31 {
        i = 31;
    }
    1u32 << i
}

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

/// Find the free volume slot index (or -1).
#[inline(never)]
fn vol_free_slot() -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_VOLUMES {
            if !(*d).vols[i].mounted {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

/// Volume pointer for `unit`, or null when not mounted.
#[inline(never)]
fn vol_at(unit: i32) -> *mut Vol {
    unsafe {
        if unit < 0 || unit as usize >= MAX_VOLUMES {
            return core::ptr::null_mut();
        }
        let d = inner();
        let v = (*d).vols.as_mut_ptr().add(unit as usize);
        if (*v).mounted {
            v
        } else {
            core::ptr::null_mut()
        }
    }
}

#[cfg(feature = "bdm")]
extern "C" fn connect_bd(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let d = inner();
        if (*bd).sector_size != 512 {
            return -1;
        }
        fs_lock();
        let idx = vol_free_slot();
        let mut r = -1;
        if idx >= 0 {
            let buf = (*d).hdr.0.as_mut_ptr();
            let tmp_vol = Vol {
                mounted: false,
                unit: idx,
                #[cfg(feature = "bdm")]
                bd,
                fd: -1,
                total: 0,
                part_max: 0,
                format_ver: 0,
            };
            if read_header(core::ptr::addr_of!(tmp_vol), 0, buf) {
                // black_box: keep each magic load on its own
                // lui (shared lui = dual LO16, srxfixup rejects).
                let magic = core::hint::black_box(APA_MBR_MAGIC.as_ptr());
                let mut mbr_ok = true;
                let mut k = 0;
                while k < 32 {
                    if *buf.add(256 + k) != unsafe { *magic.add(k) } {
                        mbr_ok = false;
                        break;
                    }
                    k += 1;
                }
                if mbr_ok {
                    let v = (*d).vols.as_mut_ptr().add(idx as usize);
                    (*v).unit = idx;
                    #[cfg(feature = "bdm")]
                    {
                        (*v).bd = bd;
                        (*v).total = (*bd).sector_count as u32;
                    }
                    (*v).part_max = apa_partition_max((*v).total);
                    (*v).format_ver = rd32(buf.add(288));
                    (*v).mounted = true;
                    r = 0;
                }
            }
        }
        fs_unlock();
        r
    }
}

/// Clear a volume slot field-wise (a whole-struct
/// `VOL_EMPTY` copy becomes shared-lui inline loads from
/// `.rodata` — dual LO16, which srxfixup rejects).
#[inline(never)]
fn vol_clear(v: *mut Vol) {
    unsafe {
        core::ptr::write_bytes(v as *mut u8, 0, core::mem::size_of::<Vol>());
        (*v).fd = -1;
    }
}

#[cfg(feature = "bdm")]
extern "C" fn disconnect_bd(bd: *mut BlockDevice) {
    unsafe {
        let d = inner();
        fs_lock();
        let mut i = 0;
        while i < MAX_VOLUMES {
            let v = (*d).vols.as_mut_ptr().add(i);
            if (*v).mounted && (*v).bd == bd {
                vol_clear(v);
                break;
            }
            i += 1;
        }
        fs_unlock();
    }
}

#[cfg(feature = "bdm")]
static mut G_FS: FileSystem = FileSystem {
    priv_: core::ptr::null_mut(),
    name: b"ps2hdd\0".as_ptr(),
    connect_bd: connect_bd,
    disconnect_bd: disconnect_bd,
};

// --- partition walking ---

/// Walk the header chain from sector 0; on the first header
/// matching `pred_id` over a non-SUB header, fill `info_out`
/// (caller holds the lock; scratch is `hdr`, left positioned
/// at the found header). Returns found.
#[inline(never)]
fn find_main_partition(vol: *mut Vol, want_id: &[u8; APA_IDMAX], info_out: *mut HdrInfo) -> bool {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let mut sector: u32 = 0;
        let mut guard = 0u32;
        loop {
            if !read_header(vol, sector, buf) {
                return false;
            }
            let info = parse_header(buf);
            if info.flags & APA_FLAG_SUB == 0 && &info.id == want_id {
                *info_out = info;
                return true;
            }
            if info.next == 0 || info.next == sector {
                return false;
            }
            sector = info.next;
            guard += 1;
            if guard > 300 {
                return false;
            }
        }
    }
}

/// Copy an id token (up to `,` or NUL, leading `/` stripped)
/// into a zero-padded 32-byte buffer. Returns token length,
/// or -1 when the token exceeds APA_IDMAX (upstream EINVAL).
#[inline(never)]
fn parse_id(name: *const u8, out: *mut u8) -> i32 {
    unsafe {
        core::ptr::write_bytes(out, 0, APA_IDMAX);
        let mut p = name;
        while *p == b'/' || *p == b'\\' {
            p = p.add(1);
        }
        let mut n = 0usize;
        while *p != 0 && *p != b',' {
            if n >= APA_IDMAX {
                return -1;
            }
            *out.add(n) = *p;
            n += 1;
            p = p.add(1);
        }
        n as i32
    }
}

#[inline(never)]
fn slot_of(file: *mut IopFile) -> *mut Slot {
    unsafe {
        let s = (*file).privdata as *mut Slot;
        if s.is_null() || !(*s).used {
            core::ptr::null_mut()
        } else {
            s
        }
    }
}

/// Consume the next comma-separated field of an open name, copying it
/// (bounded, NUL-terminated) into `out`. Returns false when it does not
/// fit in `cap` bytes.
#[inline(never)]
fn next_field(p: &mut *const u8, out: *mut u8, cap: usize) -> bool {
    unsafe {
        let mut q = *p;
        while *q == b' ' {
            q = q.add(1);
        }
        let mut n = 0usize;
        while *q != 0 && *q != b',' {
            if n + 1 >= cap {
                return false;
            }
            *out.add(n) = *q;
            n += 1;
            q = q.add(1);
        }
        *out.add(n) = 0;
        if *q == b',' {
            q = q.add(1);
        }
        *p = q;
        true
    }
}

/// `fioGetInput`'s filesystem-type table.
#[inline(never)]
fn parse_fs_type(name: *const u8) -> Option<u16> {
    if cstr_eq(name, b"EXT2SWAP\0".as_ptr()) {
        return Some(0x0082);
    }
    if cstr_eq(name, b"EXT2\0".as_ptr()) {
        return Some(0x0083);
    }
    if cstr_eq(name, b"REISER\0".as_ptr()) {
        return Some(0x0088);
    }
    if cstr_eq(name, b"PFS\0".as_ptr()) {
        return Some(APA_TYPE_PFS);
    }
    if cstr_eq(name, b"CFS\0".as_ptr()) {
        return Some(0x0101);
    }
    #[cfg(feature = "posix")]
    {
        if cstr_eq(name, b"MBR\0".as_ptr()) {
            return Some(APA_TYPE_MBR);
        }
        if cstr_eq(name, b"HDL\0".as_ptr()) {
            return Some(0x1337);
        }
    }
    None
}

/// Parsed open name (`apa_params_t` subset, `fioGetInput`).
struct NameParams {
    id: [u8; APA_IDMAX],
    fpwd: [u8; APA_PASSMAX],
    rpwd: [u8; APA_PASSMAX],
    size: u32,
    ptype: u16,
}

const NAME_EMPTY: NameParams = NameParams {
    id: [0; APA_IDMAX],
    fpwd: [0; APA_PASSMAX],
    rpwd: [0; APA_PASSMAX],
    size: 0,
    ptype: 0,
};

/// Parse `id[,fpwd[,rpwd[,size[,fstype]]]]` (`fioGetInput`). Passwords are
/// DES-encrypted with the id; empty password fields stay zero.
#[inline(never)]
fn parse_name(name: *const u8, out: *mut NameParams) -> i32 {
    unsafe {
        core::ptr::write_bytes(out as *mut u8, 0, core::mem::size_of::<NameParams>());
        if parse_id(name, (*out).id.as_mut_ptr()) < 0 {
            return -EINVAL;
        }
        let mut p = name;
        while *p == b'/' || *p == b'\\' {
            p = p.add(1);
        }
        while *p != 0 && *p != b',' {
            p = p.add(1);
        }
        let mut tok = [0u8; 32];
        if *p != 0 {
            p = p.add(1);
            // fpwd
            core::ptr::write_bytes(tok.as_mut_ptr(), 0, 32);
            if !next_field(&mut p, tok.as_mut_ptr(), APA_PASSMAX + 1) {
                return -EINVAL;
            }
            core::ptr::copy_nonoverlapping(tok.as_ptr(), (*out).fpwd.as_mut_ptr(), APA_PASSMAX);
            if (*out).fpwd[0] != 0 {
                apa_encrypt_password((*out).id.as_ptr(), (*out).fpwd.as_mut_ptr(), (*out).fpwd.as_ptr());
            }
            if *p != 0 {
                // rpwd
                core::ptr::write_bytes(tok.as_mut_ptr(), 0, 32);
                if !next_field(&mut p, tok.as_mut_ptr(), APA_PASSMAX + 1) {
                    return -EINVAL;
                }
                core::ptr::copy_nonoverlapping(tok.as_ptr(), (*out).rpwd.as_mut_ptr(), APA_PASSMAX);
                if (*out).rpwd[0] != 0 {
                    apa_encrypt_password((*out).id.as_ptr(), (*out).rpwd.as_mut_ptr(), (*out).rpwd.as_ptr());
                }
                if *p != 0 {
                    // size
                    core::ptr::write_bytes(tok.as_mut_ptr(), 0, 32);
                    if !next_field(&mut p, tok.as_mut_ptr(), 32) {
                        return -EINVAL;
                    }
                    let sz = partition_size_lookup(tok.as_ptr());
                    if sz < 0 {
                        return sz;
                    }
                    (*out).size = sz as u32;
                    if *p != 0 {
                        // fstype
                        core::ptr::write_bytes(tok.as_mut_ptr(), 0, 32);
                        if !next_field(&mut p, tok.as_mut_ptr(), 32) {
                            return -EINVAL;
                        }
                        match parse_fs_type(tok.as_ptr()) {
                            Some(t) => (*out).ptype = t,
                            None => return -EINVAL,
                        }
                    }
                }
            }
        }
        0
    }
}

/// `apaPassCmp`: compare two 8-byte encrypted passwords. The OSD/POSIX
/// flavors are built without `APA_ENABLE_PASSWORDS` upstream, so there it
/// always passes.
#[inline(never)]
fn apa_pass_cmp(pw1: *const u8, pw2: *const u8) -> i32 {
    #[cfg(any(feature = "posix", feature = "osd"))]
    {
        let _ = (pw1, pw2);
        0
    }
    #[cfg(not(any(feature = "posix", feature = "osd")))]
    unsafe {
        let mut i = 0;
        while i < APA_PASSMAX {
            if *pw1.add(i) != *pw2.add(i) {
                return -EACCES;
            }
            i += 1;
        }
        0
    }
}

/// `hddOpen`: open (or create) a main partition by id. The name syntax is
/// `id[,fpwd[,rpwd[,size[,fstype]]]]`.
fn apa_open(file: *mut IopFile, name: *const u8, flags: i32, is_dir: bool) -> i32 {
    unsafe {
        let unit = (*file).unit;
        let vol = vol_at(unit);
        if vol.is_null() {
            return -ENODEV;
        }
        if flags & O_CREAT != 0 && is_bhdd(file) {
            return -EACCES;
        }
        let d = inner();
        fs_lock();
        let mut np = NAME_EMPTY;
        let mut slot: *mut Slot = core::ptr::null_mut();
        if !is_dir {
            let r = parse_name(name, &mut np);
            if r < 0 {
                fs_unlock();
                return r;
            }
            // EBUSY on the same unit+id, EMFILE when full.
            let mut i = 0;
            while i < MAX_OPEN {
                let s = (*d).slots.as_mut_ptr().add(i);
                if (*s).used && (*s).unit as i32 == unit && !(*s).is_dir && &(*s).id == &np.id {
                    fs_unlock();
                    return -EBUSY;
                }
                i += 1;
            }
        }
        let mut i = 0;
        while i < MAX_OPEN {
            let s = (*d).slots.as_mut_ptr().add(i);
            if !(*s).used {
                slot = s;
                break;
            }
            i += 1;
        }
        if slot.is_null() {
            fs_unlock();
            return -EMFILE;
        }
        if is_dir {
            *slot = SLOT_EMPTY;
            (*slot).used = true;
            (*slot).unit = unit as u8;
            (*slot).is_dir = true;
            (*slot).next_sector = 0;
            (*file).privdata = slot as *mut c_void;
            fs_unlock();
            return 0;
        }
        let mut info = HDR_EMPTY;
        if !find_main_partition(vol, &np.id, &mut info) {
            if flags & O_CREAT == 0 {
                fs_unlock();
                return -ENOENT;
            }
            if np.size == 0 {
                fs_unlock();
                return -EINVAL;
            }
            if (*vol).part_max < np.size {
                fs_unlock();
                return -EINVAL;
            }
            let mut empty = [0u32; 32];
            let sector = walk_empty_blocks(vol, empty.as_mut_ptr());
            if sector == u32::MAX {
                fs_unlock();
                return -EIO;
            }
            let r = hdd_add_partition_here(
                vol,
                np.id.as_ptr(),
                np.size,
                sector,
                np.ptype,
                0,
                0,
                0,
                empty.as_ptr(),
            );
            if r < 0 {
                fs_unlock();
                return r;
            }
            // Zero the head of the inode and data areas (upstream apaOpen).
            let zbuf = (*d).hdr3.0.as_mut_ptr();
            core::ptr::write_bytes(zbuf, 0, APA_HDR_BYTES);
            let start = r as u64;
            if vol_write_sectors(vol, start + 8, zbuf, 2) != 2
                || vol_write_sectors(vol, start + 0x2000, zbuf, 2) != 2
            {
                fs_unlock();
                return -EIO;
            }
            if !find_main_partition(vol, &np.id, &mut info) {
                fs_unlock();
                return -EIO;
            }
        }
        // apaOpen: forward password first, then the read password for
        // read-only opens.
        let hbuf = (*d).hdr.0.as_ptr();
        let mut rv = apa_pass_cmp(hbuf.add(48), np.fpwd.as_ptr());
        if rv != 0 {
            rv = if flags & O_WRONLY != 0 {
                -EACCES
            } else {
                apa_pass_cmp(hbuf.add(56), np.rpwd.as_ptr())
            };
        }
        if rv != 0 {
            fs_unlock();
            return rv;
        }
        *slot = SLOT_EMPTY;
        (*slot).used = true;
        (*slot).unit = unit as u8;
        (*slot).id = np.id;
        (*slot).ptype = info.ptype;
        (*slot).nsub = info.nsub;
        (*slot).parts_start[0] = info.start;
        (*slot).parts_len[0] = info.length;
        // subs live in the second sector of the found header
        // (still in the hdr scratch buffer).
        let buf = (*d).hdr.0.as_ptr();
        let mut si = 0usize;
        while si < APA_MAXSUB && (si as u32) < info.nsub as u32 {
            (*slot).parts_start[1 + si] = rd32(buf.add(H_SUBS + si * 8));
            (*slot).parts_len[1 + si] = rd32(buf.add(H_SUBS + si * 8 + 4));
            si += 1;
        }
        (*file).privdata = slot as *mut c_void;
        fs_unlock();
        0
    }
}

extern "C" fn apa_close(file: *mut IopFile) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if !slot.is_null() {
            *slot = SLOT_EMPTY;
        }
        (*file).privdata = core::ptr::null_mut();
    }
    0
}

/// `fioDataTransfer`: sequential sector transfer from/to the main
/// partition (starting 8 sectors in), in `mode` (0 read, 1 write).
#[inline(never)]
fn fio_data_transfer(file: *mut IopFile, buf: *mut u8, size: i32, mode: u32) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -ENOENT;
        }
        if size < 0 || (size as u32) & 0x1FF != 0 {
            return -EINVAL;
        }
        let mut nsec = (size as u32) >> 9;
        // upstream window: post+size >= 0x1FF9 clamps to 0x1FF8-post
        let post = (*slot).post as u64;
        if post + nsec as u64 >= 0x1FF9 {
            let cap = 0x1FF8u64;
            nsec = if cap > post { (cap - post) as u32 } else { 0 };
        }
        if nsec == 0 {
            return 0;
        }
        let vol = vol_at((*slot).unit as i32);
        if vol.is_null() {
            return -ENODEV;
        }
        let lba = (*slot).parts_start[0] as u64 + (*slot).post as u64 + 8;
        let mut done: u32 = 0;
        let mut left = nsec;
        while left > 0 {
            let chunk = core::cmp::min(left, 0xFFFF) as u16;
            let r = if mode == 0 {
                vol_read_sectors(vol, lba + done as u64, buf.add(done as usize * 512), chunk)
            } else {
                vol_write_sectors(vol, lba + done as u64, buf.add(done as usize * 512), chunk)
            };
            if r != chunk as i32 {
                return -EIO;
            }
            done += chunk as u32;
            left -= chunk as u32;
        }
        (*slot).post += done;
        (done << 9) as i32
    }
}

extern "C" fn apa_read(file: *mut IopFile, buf: *mut u8, size: i32) -> i32 {
    fio_data_transfer(file, buf, size, 0)
}

extern "C" fn apa_write(file: *mut IopFile, buf: *const u8, size: i32) -> i32 {
    unsafe {
        if (*file).mode & O_WRONLY == 0 {
            return -EACCES;
        }
        if is_bhdd(file) {
            return -EACCES;
        }
    }
    fio_data_transfer(file, buf as *mut u8, size, 1)
}

extern "C" fn apa_lseek(file: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -ENOENT;
        }
        if whence == 2 {
            return -EINVAL; // SEEK_END, upstream rejects
        }
        if offset & 0x1FF != 0 {
            return -EINVAL;
        }
        let post = (offset >> 9) as i64;
        let cur = (*slot).post as i64;
        let new = if whence == 1 {
            cur + post
        } else {
            post
        };
        if new < 0 || new >= 0x1FF9 {
            return -EINVAL;
        }
        (*slot).post = new as u32;
        (new << 9) as i32
    }
}

/// `fioGetStatFiller` transliteration onto `IoxStat`.
#[inline(never)]
fn fill_stat(info: &HdrInfo, subs_total: u64, stat: *mut IoxStat) {
    unsafe {
        let s = &mut *stat;
        *s = IoxStat::default();
        s.mode = info.ptype as u32;
        s.attr = info.flags as u32;
        s.size = info.length;
        s.hisize = 0;
        s.ctime = info.created;
        s.atime = info.created;
        s.mtime = info.created;
        if info.flags & APA_FLAG_SUB != 0 {
            s.private_0 = info.number;
            s.private_1 = 0;
            s.private_2 = 0;
        } else {
            s.private_0 = info.nsub as u32;
            s.private_1 = (subs_total & 0xFFFF_FFFF) as u32;
            s.private_2 = (subs_total >> 32) as u32;
        }
        // APA_STAT_RETURN_PART_LBA (OSD/XOSD/POSIX flavors):
        // private_5 carries the partition start LBA instead of 0.
        #[cfg(any(feature = "osd", feature = "posix"))]
        {
            s.private_5 = info.start;
        }
    }
}

extern "C" fn apa_dread(file: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() || !(*slot).is_dir {
            return -ENOTDIR;
        }
        if (*slot).next_sector == u32::MAX {
            return 0;
        }
        let vol = vol_at((*slot).unit as i32);
        if vol.is_null() {
            return -ENODEV;
        }
        let d = inner();
        fs_lock();
        let sector = (*slot).next_sector;
        let hbuf = (*d).hdr.0.as_mut_ptr();
        if !read_header(vol, sector, hbuf) || rd32(hbuf.add(68)) == 0 {
            fs_unlock();
            return 0;
        }
        let info = parse_header(hbuf);
        // name: own id, or the main header's id for subs.
        let mut name_src = info.id;
        if info.flags & APA_FLAG_SUB != 0 {
            let mbuf = (*d).hdr2.0.as_mut_ptr();
            if read_header(vol, info.main, mbuf) {
                let mi = parse_header(mbuf);
                name_src = mi.id;
            }
        }
        let de = &mut *buf;
        de.name = [0; 256];
        let mut nl = 0usize;
        while nl < APA_IDMAX && name_src[nl] != 0 {
            de.name[nl] = name_src[nl];
            nl += 1;
        }
        // totalsize for non-subs: length + subs[] lengths (hdr
        // still holds the current header with its subs sector).
        let mut subs_total: u64 = info.length as u64;
        if info.flags & APA_FLAG_SUB == 0 {
            let mut si = 0usize;
            while si < APA_MAXSUB && (si as u32) < info.nsub as u32 {
                subs_total += rd32(hbuf.add(512 + si * 8 + 4)) as u64;
                si += 1;
            }
        }
        fill_stat(&info, subs_total, core::ptr::addr_of_mut!(de.stat));
        de.privdata = core::ptr::null_mut();
        (*slot).next_sector = if info.next == 0 {
            u32::MAX
        } else {
            info.next
        };
        fs_unlock();
        nl as i32
    }
}

extern "C" fn apa_getstat(file: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    unsafe {
        let vol = vol_at((*file).unit);
        if vol.is_null() {
            return -ENODEV;
        }
        let mut np = NAME_EMPTY;
        let pr = parse_name(name, &mut np);
        if pr < 0 {
            return pr;
        }
        let d = inner();
        fs_lock();
        let mut info = HdrInfo {
            next: 0,
            id: [0; APA_IDMAX],
            start: 0,
            length: 0,
            ptype: 0,
            flags: 0,
            nsub: 0,
            created: [0; 8],
            main: 0,
            number: 0,
        };
        if !find_main_partition(vol, &np.id, &mut info) {
            fs_unlock();
            return -ENOENT;
        }
        let buf = (*d).hdr.0.as_ptr();
        let mut rv = apa_pass_cmp(buf.add(48), np.fpwd.as_ptr());
        if rv != 0 {
            rv = apa_pass_cmp(buf.add(56), np.rpwd.as_ptr());
        }
        if rv != 0 {
            fs_unlock();
            return rv;
        }
        let mut subs_total: u64 = info.length as u64;
        let mut si = 0usize;
        while si < APA_MAXSUB && (si as u32) < info.nsub as u32 {
            subs_total += rd32(buf.add(512 + si * 8 + 4)) as u64;
            si += 1;
        }
        fill_stat(&info, subs_total, stat);
        fs_unlock();
        0
    }
}

/// `apaCalculateFreeSpace` transliteration.
#[inline(never)]
fn calc_free_space(free: *mut u32, sectors_in: u32) {
    unsafe {
        let maxsize: u32 = 0x1F_FFFF;
        let minsize: u32 = 0x3_FFFF;
        if maxsize < sectors_in {
            *free = free.read().wrapping_add(sectors_in);
            return;
        }
        if free.read() & sectors_in == 0 {
            *free = free.read() | sectors_in;
            return;
        }
        let mut s = sectors_in / 2;
        while minsize < s {
            *free = free.read() | s;
            s /= 2;
        }
    }
}

/// `apaGetFreeSectors` transliteration (read-only walk).
#[inline(never)]
fn apa_free_sectors(vol: *mut Vol) -> i32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let mut free: u32 = 0;
        let mut sectors: u32 = 0;
        let mut sector: u32 = 0;
        let mut walk_ok = false;
        let mut guard = 0u32;
        loop {
            if !read_header(vol, sector, buf) {
                break;
            }
            let info = parse_header(buf);
            if info.ptype == 0 {
                calc_free_space(&mut free, info.length);
            }
            sectors = sectors.wrapping_add(info.length);
            if info.next == 0 || info.next == sector {
                walk_ok = true;
                break;
            }
            sector = info.next;
            guard += 1;
            if guard > 300 {
                break;
            }
        }
        if walk_ok {
            let minsize: u32 = 0x3_FFFF;
            let mut part_max = (*vol).part_max;
            let mut outer_guard = 0u32;
            while minsize < part_max {
                let mut pm = part_max;
                loop {
                    if pm <= minsize {
                        break;
                    }
                    if sectors % pm == 0 && (sectors as u64) + pm as u64 <= (*vol).total as u64 {
                        // upstream: strictly < totalLBA after adding;
                        // transliterated with <= on the pre-add sum.
                        calc_free_space(&mut free, pm);
                        sectors = sectors.wrapping_add(pm);
                        break;
                    }
                    pm /= 2;
                }
                part_max /= 2;
                outer_guard += 1;
                if outer_guard > 40 {
                    break;
                }
            }
        }
        free as i32
    }
}

extern "C" fn apa_devctl(
    file: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        if is_bhdd(file) {
            return -ENODEV;
        }
        let unit = (*file).unit;
        let vol = vol_at(unit);
        match cmd {
            HDIOC_TOTALSECTOR => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    (*vol).total as i32
                }
            }
            HDIOC_MAXSECTOR => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    (*vol).part_max as i32
                }
            }
            HDIOC_STATUS => {
                if vol.is_null() {
                    3
                } else {
                    0
                }
            }
            HDIOC_FORMATVER => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    (*vol).format_ver as i32
                }
            }
            HDIOC_FLUSH => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    let mut r = 0;
                    #[cfg(feature = "atad")]
                    {
                        r = sceAtaFlushCache((*vol).unit);
                    }
                    #[cfg(all(feature = "bdm", not(feature = "atad")))]
                    {
                        let bd = (*vol).bd;
                        if !bd.is_null() {
                            if let Some(f) = (*bd).flush {
                                r = f(bd);
                            }
                        }
                    }
                    if r != 0 {
                        -EIO
                    } else {
                        0
                    }
                }
            }
            HDIOC_IDLE => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    #[cfg(feature = "atad")]
                    {
                        return sceAtaIdle((*vol).unit, *(arg as *const i8) as i32);
                    }
                    0
                }
            }
            HDIOC_IDLEIMM => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    #[cfg(feature = "atad")]
                    {
                        return sceAtaIdleImmediate((*vol).unit);
                    }
                    0
                }
            }
            HDIOC_SMARTSTAT => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    #[cfg(feature = "atad")]
                    {
                        return sceAtaSmartReturnStatus((*vol).unit);
                    }
                    0
                }
            }
            HDIOC_SCEIDENTIFY => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    #[cfg(feature = "atad")]
                    {
                        return sceAtaGetSceId((*vol).unit, buf);
                    }
                    0
                }
            }
            HDIOC_FREESECTOR => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    fs_lock();
                    let r = apa_free_sectors(vol);
                    fs_unlock();
                    r
                }
            }
            HDIOC_SWAPTMP => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    devctl_swap_temp(vol, arg as *const u8)
                }
            }
            HDIOC_GETSECTORERROR => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    get_part_error_sector(vol, APA_SECTOR_SECTOR_ERROR, core::ptr::null_mut())
                }
            }
            HDIOC_GETERRORPARTNAME => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    get_part_error_name(vol, buf as *mut u8)
                }
            }
            HDIOC_READSECTOR | HDIOC_WRITESECTOR => {
                if vol.is_null() {
                    -ENODEV
                } else if arg.is_null() {
                    -EINVAL
                } else {
                    let lba = *(arg as *const u32);
                    let size = *((arg as *const u32).add(1));
                    let mut done = 0u32;
                    let mut rv = 0;
                    while done < size {
                        let chunk = core::cmp::min(size - done, 0xFFFF) as u16;
                        let r = if cmd == HDIOC_READSECTOR {
                            vol_read_sectors(vol, (lba + done) as u64, (buf as *mut u8).add(done as usize * 512), chunk)
                        } else {
                            vol_write_sectors(vol, (lba + done) as u64, ((arg as *const u8).add(8)).add(done as usize * 512), chunk)
                        };
                        if r != chunk as i32 {
                            rv = -EIO;
                            break;
                        }
                        done += chunk as u32;
                    }
                    rv
                }
            }
            HDIOC_GETTIME => {
                if buf.is_null() {
                    -EINVAL
                } else {
                    apa_get_time(buf as *mut u8);
                    0
                }
            }
            HDIOC_SETOSDMBR => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    devctl_set_osd_mbr(vol, arg as *const u32)
                }
            }
            HDIOC_DEV9OFF => {
                if vol.is_null() {
                    -ENODEV
                } else {
                    #[cfg(feature = "atad")]
                    unsafe {
                        sceAtaSmartSaveAttr((*vol).unit);
                    }
                    #[cfg(all(feature = "bdm", not(feature = "atad")))]
                    unsafe {
                        let bd = (*vol).bd;
                        if !bd.is_null() {
                            if let Some(stop) = (*bd).stop {
                                stop(bd);
                            }
                        }
                    }
                    0
                }
            }
            _ => -EINVAL,
        }
    }
}

extern "C" fn apa_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    argp: *mut c_void,
    _arglen: u32,
    _bufp: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        if is_bhdd(file) {
            match cmd {
                HIOCADDSUB | HIOCDELSUB | HIOCFLUSH | HIOCSETPARTERROR | HIOCGETPARTERROR => {
                    return -EACCES;
                }
                _ => {}
            }
        }
        let slot = slot_of(file);
        match cmd {
            HIOCGETSIZE => {
                if slot.is_null() || argp.is_null() {
                    return -ENXIO;
                }
                let idx = rd32(argp as *const u8);
                if idx > (*slot).nsub as u32 {
                    return -EINVAL;
                }
                (*slot).parts_len[idx as usize] as i32
            }
            HIOCNSUB => {
                if slot.is_null() {
                    return -ENXIO;
                }
                (*slot).nsub as i32
            }
            HIOCFLUSH => {
                if slot.is_null() {
                    return -ENXIO;
                }
                let vol = vol_at((*slot).unit as i32);
                if vol.is_null() {
                    return -ENXIO;
                }
                vol_flush(vol);
                0
            }
            HIOCTRANSFER => {
                if slot.is_null() || argp.is_null() {
                    return -ENXIO;
                }
                let a = argp as *const u8;
                let sub = rd32(a);
                let sector = rd32(a.add(4));
                let size = rd32(a.add(8));
                let mode = rd32(a.add(12));
                let buffer = rd32(a.add(16)) as *mut u8;
                if sub > (*slot).nsub as u32 {
                    return -ENODEV;
                }
                if sub == 0 && sector < 0x2000 {
                    return -EINVAL;
                }
                if sub != 0 && sector < 2 {
                    return -EINVAL;
                }
                let base = (*slot).parts_start[sub as usize] as u64;
                let plen = (*slot).parts_len[sub as usize] as u64;
                if sector as u64 + size as u64 > plen {
                    return -ENXIO;
                }
                let vol = vol_at((*slot).unit as i32);
                if vol.is_null() {
                    return -ENODEV;
                }
                let mut done: u32 = 0;
                while done < size {
                    let chunk = core::cmp::min(size - done, 0xFFFF) as u16;
                    let r = if mode == 0 {
                        vol_read_sectors(vol, base + sector as u64 + done as u64, buffer.add(done as usize * 512), chunk)
                    } else {
                        vol_write_sectors(vol, base + sector as u64 + done as u64, buffer.add(done as usize * 512), chunk)
                    };
                    if r != chunk as i32 {
                        return -EIO;
                    }
                    done += chunk as u32;
                }
                0
            }
            HIOCADDSUB => {
                if slot.is_null() || argp.is_null() {
                    -ENXIO
                } else {
                    add_sub(file, argp as *const u8)
                }
            }
            HIOCDELSUB => {
                if slot.is_null() {
                    -ENXIO
                } else {
                    del_sub(file)
                }
            }
            HIOCSETPARTERROR => {
                let vol = vol_at((*file).unit);
                if vol.is_null() {
                    -ENODEV
                } else {
                    set_part_error_sector(vol, (*slot).parts_start[0]);
                    0
                }
            }
            HIOCGETPARTERROR => {
                let vol = vol_at((*file).unit);
                if vol.is_null() {
                    -ENODEV
                } else {
                    let mut err_lba: u32 = 0;
                    let mut rv = get_part_error_sector(vol, APA_SECTOR_PART_ERROR, &mut err_lba);
                    if rv > 0 && err_lba == (*slot).parts_start[0] {
                        rv = 0;
                        set_part_error_sector(vol, 0);
                    }
                    rv
                }
            }
            _ => -EINVAL,
        }
    }
}

// --- iomanX wrappers / stubs ---

extern "C" fn apa_ret0_dev(_dev: *mut IopDevice) -> i32 {
    0
}
/// `format` (`hddFormat`): wipes the APA partition table and rebuilds
/// the MBR and default partitions.
extern "C" fn apa_format_x(
    file: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    unsafe {
        if is_bhdd(file) {
            return -ENODEV;
        }
        let unit = (*file).unit;
        if unit < 0 || unit as usize >= MAX_VOLUMES {
            return -ENXIO;
        }
        let vol = vol_at(unit);
        if vol.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let r = hdd_format(vol);
        fs_unlock();
        r
    }
}

/// Whether the open file belongs to the `bhdd` alias device
/// (upstream `APA_SUPPORT_BHDD` checks).
#[inline(never)]
fn is_bhdd(file: *mut IopFile) -> bool {
    unsafe {
        let dev = (*file).device;
        if dev.is_null() {
            return false;
        }
        let name = (*dev).name;
        *name == b'b' && *name.add(1) == b'h' && *name.add(2) == b'd' && *name.add(3) == b'd'
    }
}

/// `remove`/`rmdir` (`hddRemove`): delete a partition and its
/// sub-partitions.
extern "C" fn apa_remove(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let vol = vol_at((*file).unit);
        if vol.is_null() {
            return -ENODEV;
        }
        let mut np = NAME_EMPTY;
        let pr = parse_name(name, &mut np);
        if pr < 0 {
            return pr;
        }
        if is_bhdd(file) {
            return -EACCES;
        }
        fs_lock();
        let r = hdd_remove(vol, &np.id, np.fpwd.as_ptr());
        fs_unlock();
        r
    }
}
/// iomanX `open` wrapper: drops the creation-mode argument.
extern "C" fn apa_open_x(file: *mut IopFile, name: *const u8, flags: i32, _mode: i32) -> i32 {
    apa_open(file, name, flags, false)
}
/// iomanX `mkdir` (upstream table: `EPERM`).
extern "C" fn apa_eperm_mkdir(_file: *mut IopFile, _path: *const u8, _mode: i32) -> i32 {
    -EPERM
}
/// iomanX `chstat` wrapper (upstream table: `EPERM`).
extern "C" fn apa_chstat_x(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _mask: u32,
) -> i32 {
    -EPERM
}
/// `EPERM` plain ioctl (upstream table entry).
extern "C" fn apa_eperm_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EPERM
}
/// `EPERM` remove/rmdir (Phase A: read-only).
extern "C" fn apa_eperm_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EPERM
}
/// `EPERM` symlink (upstream table).
extern "C" fn apa_eperm_str_str(_file: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EPERM
}
/// `apaRename` (unofficial upstream helper): rename a partition.
extern "C" fn apa_rename(file: *mut IopFile, old: *const u8, new_: *const u8) -> i32 {
    unsafe {
        let vol = vol_at((*file).unit);
        if vol.is_null() {
            return -ENODEV;
        }
        let mut old_id = [0u8; APA_IDMAX];
        let mut new_id = [0u8; APA_IDMAX];
        if parse_id(old, old_id.as_mut_ptr()) < 0 || parse_id(new_, new_id.as_mut_ptr()) < 0 {
            return -EINVAL;
        }
        if old_id[0] == b'_' && old_id[1] == b'_' {
            return -EACCES;
        }
        fs_lock();
        let mut info = HDR_EMPTY;
        if find_main_partition(vol, &new_id, &mut info) {
            fs_unlock();
            return -EEXIST;
        }
        let d = inner();
        let mut i = 0usize;
        while i < MAX_OPEN {
            let sl = (*d).slots.as_ptr().add(i);
            if (*sl).used && (*sl).id == old_id {
                fs_unlock();
                return -EBUSY;
            }
            i += 1;
        }
        if !find_main_partition(vol, &old_id, &mut info) {
            fs_unlock();
            return -ENOENT;
        }
        let hdr = (*d).hdr.0.as_mut_ptr();
        if !read_header(vol, info.start, hdr) {
            fs_unlock();
            return -EIO;
        }
        core::ptr::write_bytes(hdr.add(16), 0, APA_IDMAX);
        core::ptr::copy_nonoverlapping(new_id.as_ptr(), hdr.add(16), APA_IDMAX - 1);
        apa_get_time(hdr.add(H_CREATED));
        if !journal_stage(vol, info.start, hdr) || !journal_commit(vol) {
            fs_unlock();
            return -EIO;
        }
        let ok = header_write(vol, info.start, hdr);
        journal_erase(vol);
        fs_unlock();
        if ok {
            0
        } else {
            -EIO
        }
    }
}

/// `apaSaveError` (`apa.c`): zero a sector, store `err_lba` and write it
/// at `lba`.
#[inline(never)]
fn save_error_sector(vol: *const Vol, lba: u32, err_lba: u32) -> bool {
    unsafe {
        let d = inner();
        let buf = (*d).hdr2.0.as_mut_ptr();
        core::ptr::write_bytes(buf, 0, 512);
        wd32(buf, err_lba);
        if vol_write_sectors(vol, lba as u64, buf, 1) != 1 {
            return false;
        }
        #[cfg(feature = "bdm")]
        {
            if let Some(f) = (*(*vol).bd).flush {
                f((*vol).bd);
            }
        }
        true
    }
}

/// `apaSetPartErrorSector` (`apa.c`).
#[inline(never)]
fn set_part_error_sector(vol: *const Vol, lba: u32) {
    save_error_sector(vol, APA_SECTOR_PART_ERROR, lba);
}

/// `apaGetPartErrorSector` (`apa.c`): 1 when an error lba is recorded.
#[inline(never)]
fn get_part_error_sector(vol: *const Vol, lba: u32, lba_out: *mut u32) -> i32 {
    unsafe {
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        if vol_read_sectors(vol, lba as u64, buf, 1) != 1 {
            return -EIO;
        }
        let v = rd32(buf);
        if !lba_out.is_null() {
            *lba_out = v;
        }
        if v != 0 {
            1
        } else {
            0
        }
    }
}

/// `apaGetPartErrorName` (`apa.c`): name of the partition recorded as
/// having an error; clears the record when it no longer matches.
#[inline(never)]
fn get_part_error_name(vol: *mut Vol, name: *mut u8) -> i32 {
    unsafe {
        let mut lba: u32 = 0;
        let rv = get_part_error_sector(vol, APA_SECTOR_PART_ERROR, &mut lba);
        if rv <= 0 {
            return rv;
        }
        let d = inner();
        let buf = (*d).hdr.0.as_mut_ptr();
        let mut sector: u32 = 0;
        let mut guard = 0u32;
        loop {
            if !read_header(vol, sector, buf) {
                return -EIO;
            }
            let info = parse_header(buf);
            if info.ptype != APA_TYPE_FREE && info.start == lba {
                if !name.is_null() {
                    core::ptr::copy_nonoverlapping(buf.add(16), name, APA_IDMAX - 1);
                    *name.add(APA_IDMAX - 1) = 0;
                }
                return 1;
            }
            if info.next == 0 || info.next == sector {
                break;
            }
            sector = info.next;
            guard += 1;
            if guard > 300 {
                break;
            }
        }
        set_part_error_sector(vol, 0);
        0
    }
}

/// `devctlSetOsdMBR` (`hdd_fio.c`): record the OSD program area in the
/// MBR header.
#[inline(never)]
fn devctl_set_osd_mbr(vol: *mut Vol, arg: *const u32) -> i32 {
    unsafe {
        if arg.is_null() {
            return -EINVAL;
        }
        let start = *arg;
        let size = *arg.add(1);
        let d = inner();
        let hdr = (*d).hdr.0.as_mut_ptr();
        if !read_header(vol, 0, hdr) {
            return -EIO;
        }
        // apa_header_t.mbr.osdStart/osdSize: mbr at 256, +48/+52
        wd32(hdr.add(H_MBR + 48), start);
        wd32(hdr.add(H_MBR + 52), size);
        if !journal_stage(vol, 0, hdr) || !journal_commit(vol) {
            return -EIO;
        }
        let ok = header_write(vol, 0, hdr);
        journal_erase(vol);
        if ok {
            0
        } else {
            -EIO
        }
    }
}

/// `devctlSwapTemp` (`hdd_fio.c`): swap `_tmp` with a partition's
/// identity (passwords are not checked in this port).
#[inline(never)]
fn devctl_swap_temp(vol: *mut Vol, argp: *const u8) -> i32 {
    unsafe {
        if argp.is_null() {
            return -EINVAL;
        }
        let mut np = NAME_EMPTY;
        let pr = parse_name(argp, &mut np);
        if pr < 0 {
            return pr;
        }
        if np.id[0] == b'_' && np.id[1] == b'_' {
            return -EINVAL;
        }
        let mut tmp_id = [0u8; APA_IDMAX];
        tmp_id[0] = b'_';
        tmp_id[1] = b't';
        tmp_id[2] = b'm';
        tmp_id[3] = b'p';
        fs_lock();
        let mut tmp_info = HDR_EMPTY;
        let mut new_info = HDR_EMPTY;
        let rv;
        if !find_main_partition(vol, &tmp_id, &mut tmp_info) {
            rv = -ENOENT;
        } else if !find_main_partition(vol, &np.id, &mut new_info) {
            rv = -ENOENT;
        } else {
            let d = inner();
            let a = (*d).hdr.0.as_mut_ptr();
            let b = (*d).hdr2.0.as_mut_ptr();
            if !read_header(vol, tmp_info.start, a) || !read_header(vol, new_info.start, b) {
                rv = -EIO;
            } else if apa_pass_cmp(b.add(48), np.fpwd.as_ptr()) != 0 {
                rv = -EACCES;
            } else {
                core::ptr::copy_nonoverlapping(b.add(16), a.add(16), APA_IDMAX);
                core::ptr::copy_nonoverlapping(b.add(48), a.add(48), 16);
                core::ptr::write_bytes(b.add(16), 0, APA_IDMAX);
                core::ptr::copy_nonoverlapping(tmp_id.as_ptr(), b.add(16), APA_IDMAX);
                core::ptr::write_bytes(b.add(48), 0, 16);
                if !journal_stage(vol, tmp_info.start, a)
                    || !journal_stage(vol, new_info.start, b)
                    || !journal_commit(vol)
                {
                    rv = -EIO;
                } else {
                    if header_write(vol, tmp_info.start, a)
                        && header_write(vol, new_info.start, b)
                    {
                        rv = 0;
                    } else {
                        rv = -EIO;
                    }
                    journal_erase(vol);
                }
            }
        }
        fs_unlock();
        rv
    }
}
/// `EPERM` sync (upstream table entry).
extern "C" fn apa_eperm_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EPERM
}
/// `EPERM` mount/umount (BDM variant: upstream EPERM entries).
extern "C" fn apa_eperm_mount(
    _file: *mut IopFile,
    _fsname: *const u8,
    _devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EPERM
}
extern "C" fn apa_eperm_umount(_file: *mut IopFile, _fsname: *const u8) -> i32 {
    -EPERM
}

/// iomanx flavor mount (`hdd_blkio_vhdd_mount`): open the
/// vhdd image named by `devname` into the caller's unit slot
/// and validate its APA MBR. Journal replay of upstream is
/// validation-only here (read-only port).
#[cfg(feature = "iomanx")]
extern "C" fn apa_mount_x(
    file: *mut IopFile,
    _fsname: *const u8,
    devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    use prussia_iop_rt::imports::{iomanX_close, iomanX_lseek64, iomanX_open};
    unsafe {
        let slot = (*file).unit;
        if slot < 0 || slot as usize >= MAX_VOLUMES {
            return -ENODEV;
        }
        fs_lock();
        let d = inner();
        let v = (*d).vols.as_mut_ptr().add(slot as usize);
        if (*v).mounted {
            fs_unlock();
            return -EBUSY;
        }
        // FIO_O_RDWR (2), as upstream vhdd_mount.
        let fd = iomanX_open(devname, 2, 0);
        if fd < 0 {
            fs_unlock();
            return fd;
        }
        (*v).fd = fd;
        let size = iomanX_lseek64(fd, 0, 2); // SEEK_END
        (*v).total = (size >> 9) as u32;
        (*v).part_max = apa_partition_max((*v).total);
        let buf = (*d).hdr.0.as_mut_ptr();
        let mut ok = read_header(v, 0, buf);
        if ok {
            let magic = core::hint::black_box(APA_MBR_MAGIC.as_ptr());
            let mut k = 0;
            while k < 32 {
                if *buf.add(256 + k) != unsafe { *magic.add(k) } {
                    ok = false;
                    break;
                }
                k += 1;
            }
        }
        let r = if ok {
            (*v).format_ver = rd32(buf.add(288));
            (*v).mounted = true;
            let _ = iomanX_lseek64(fd, 0, 0);
            0
        } else {
            iomanX_close(fd);
            vol_clear(v);
            -EIO
        };
        fs_unlock();
        r
    }
}

/// iomanx flavor umount (`hdd_blkio_vhdd_umount`).
#[cfg(feature = "iomanx")]
extern "C" fn apa_umount_x(file: *mut IopFile, _fsname: *const u8) -> i32 {
    use prussia_iop_rt::imports::iomanX_close;
    unsafe {
        let slot = (*file).unit;
        if slot < 0 || slot as usize >= MAX_VOLUMES {
            return -ENODEV;
        }
        fs_lock();
        let d = inner();
        let v = (*d).vols.as_mut_ptr().add(slot as usize);
        if !(*v).mounted {
            fs_unlock();
            return -ENXIO;
        }
        if (*v).fd >= 0 {
            iomanX_close((*v).fd);
        }
        vol_clear(v);
        fs_unlock();
        0
    }
}
/// `EPERM` lseek64 (upstream table entry).
extern "C" fn apa_eperm_lseek64(_file: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EPERM as i64
}

static APA_OPS_X: IopDeviceOpsX = IopDeviceOpsX {
    init: apa_ret0_dev,
    deinit: apa_ret0_dev,
    format: apa_format_x,
    open: apa_open_x,
    close: apa_close,
    read: apa_read,
    write: apa_write,
    lseek: apa_lseek,
    ioctl: apa_eperm_ioctl,
    remove: apa_remove,
    mkdir: apa_eperm_mkdir,
    rmdir: apa_remove,
    dopen: apa_dopen,
    dclose: apa_close,
    dread: apa_dread,
    getstat: apa_getstat,
    chstat: apa_chstat_x,
    rename: apa_rename,
    chdir: apa_eperm_str,
    sync: apa_eperm_sync,
    #[cfg(not(feature = "iomanx"))]
    mount: apa_eperm_mount,
    #[cfg(feature = "iomanx")]
    mount: apa_mount_x,
    #[cfg(not(feature = "iomanx"))]
    umount: apa_eperm_umount,
    #[cfg(feature = "iomanx")]
    umount: apa_umount_x,
    lseek64: apa_eperm_lseek64,
    devctl: apa_devctl,
    symlink: apa_eperm_str_str,
    readlink: apa_eperm_readlink,
    ioctl2: apa_ioctl2,
};

extern "C" fn apa_eperm_readlink(
    _file: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EPERM
}

extern "C" fn apa_dopen(file: *mut IopFile, _name: *const u8) -> i32 {
    apa_open(file, _name, 0, true)
}

static mut HDD_DEVICE: IopDevice = IopDevice {
    name: b"hdd\0".as_ptr(),
    device_type: IOP_DT_BLOCK | IOP_DT_FSEXT,
    version: 1,
    desc: b"HDD\0".as_ptr(),
    ops: core::ptr::addr_of!(APA_OPS_X) as *const IopDeviceOps,
};

#[inline(never)]
fn init_apa() -> i32 {
    journal_init();
    if fs_lock_init() < 0 {
        // lock creation failure is nonfatal (guards no-op),
        // matching the bdmfs pattern.
    }
    let _ = unsafe { DelDrv(b"hdd\0".as_ptr()) };
    if unsafe { AddDrv(core::ptr::addr_of!(HDD_DEVICE) as *const c_void) } != 0 {
        return -1;
    }
    0
}

/// ATA flavor volume probe (upstream `hdd.c` `_start` loop):
/// `sceAtaInit(i)` per unit, then totalLBA/partitionMaxSize for
/// existing non-packet devices.
#[cfg(feature = "atad")]
#[inline(never)]
fn init_volumes_atad() {
    unsafe {
        let d = inner();
        let mut i = 0i32;
        while (i as usize) < MAX_VOLUMES {
            let v = (*d).vols.as_mut_ptr().add(i as usize);
            let info = sceAtaInit(i);
            if !info.is_null() {
                let di = &*(info as *const AtaDevInfo);
                if di.exists != 0 && di.has_packet == 0 {
                    (*v).mounted = true;
                    (*v).unit = i;
                    (*v).total = di.total_sectors;
                    (*v).part_max = apa_partition_max((*v).total);
                }
            }
            i += 1;
        }
    }
}

#[cfg(feature = "bhdd")]
static mut BHDD_DEVICE: IopDevice = IopDevice {
    name: b"bhdd\0".as_ptr(),
    device_type: IOP_DT_BLOCK | IOP_DT_FSEXT,
    version: 1,
    desc: b"HDD\0".as_ptr(),
    ops: core::ptr::addr_of!(APA_OPS_X) as *const IopDeviceOps,
};

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if init_apa() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    #[cfg(feature = "atad")]
    init_volumes_atad();
    #[cfg(feature = "bdm")]
    unsafe {
        bdm_connect_fs(core::ptr::addr_of_mut!(G_FS));
    }
    #[cfg(feature = "bhdd")]
    unsafe {
        let _ = DelDrv(b"bhdd\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(BHDD_DEVICE) as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}
