//! `pfs_driver` IOP module (ps2sdk `iop/hdd/pfs` port):
//! the PFS filesystem driver over APA partitions. Registers
//! the iomanX device `pfs:` (units `pfs0:`, `pfs1:`); EE mounts
//! a partition with `fileXioMount("pfs0:", "hdd0:__common", ..)`
//! (the `hdd:` device comes from `prussia_iop_apa`), then uses
//! `pfs0:/path` like any filesystem.
//!
//! Phase B scope (this port) — read plus the write path below:
//! - superblock at sector 8192 (magic/version/zone-size
//!   validation like `pfsMountSuperBlock`), zone addressing
//!   (zone_size is in *bytes*, 8 KiB default): inode #n lives
//!   in zone n, file data in zone runs listed by segment
//!   inodes (SEGD first, SEGI chained, `pfsFixIndex` mapping);
//! - path resolution (absolute from root, relative from the
//!   mount's current dir, `.`/`..` via real dentries with the
//!   root-`..` special case, symlink following up to 4 links
//!   like upstream);
//! - open/read/write/lseek/lseek64 (zone-mapped through the APA
//!   `HIOCTRANSFER` ioctl2), dopen/dread/getstat, `chdir`,
//!   `readlink`, devctl PDIOC_ZONESZ/ZONEFREE/GETFSCKSTAT/
//!   CLRFSCKSTAT/CLOSEALL, ioctl2 PIOCATTRLOOKUP/PIOCATTRREAD;
//! - write path: bitmap allocation/free (`pfsBitmap*`), inode
//!   serialization with checksum and write-back, data-segment
//!   extension and `fileTransfer`-style zone writes;
//! - inode creation/removal and directory mutation: `open` with
//!   O_CREAT/O_EXCL/O_TRUNC, `remove`, `mkdir`, `rmdir`, `rename`
//!   (dentry move with the ".." fixup and the move-into-itself check),
//!   `chstat` and `symlink` (dentry insert/merge/remove in the parent,
//!   "." / ".." for new dirs, zone free on delete). Metadata is
//!   written straight to disc (no journal record of these writes);
//!   SEGI descriptors are created as the SEGD fills (`extend_zones`),
//!   and the attr add/delete and `PIOCALLOC`/`PIOCFREE` ioctls plus
//!   `format` are implemented.
//! Timestamps come from the RTC (`pfsGetTime` over cdvdman
//! `sceCdReadClock`, same retry loop as upstream): inode creation,
//! write-open close, directory updates and rename; `PIOCINVINODE`
//! (OSD/XOSD) bumps the inode checksum and writes the block back.
//! Deviations from upstream (documented, no silent change):
//! journal replay at mount is
//! done (upstream `pfsJournalRestore`: magic/checksum validated,
//! logged blocks replayed and the journal reset) and
//! `PDIOC_CLRFSCKSTAT` rewrites the superblock fsck word; the
//! superblock fsck write-error stat does not block mounting; slot
//! counts are 2 mounts / 8 files (upstream defaults are 1/2,
//! raised here like OPL builds); the `bhdd` block-device flavor is
//! unsupported (`-ENXIO` at mount, like an unknown device).
//!
//! Flavors (upstream Makefile defines):
//! - default: upstream `ps2fs.irx`;
//! - `osd` (upstream `ps2fs-osd.irx`, PFS_OSD_VER): stat
//!   `private_4`/`private_5` return the inode's sub number and
//!   block address, and ioctl2 `PIOCINVINODE` (0x7032) is
//!   handled;
//! - `xosd` (upstream `ps2fs-xosd.irx`, PFS_XOSD_VER): the OSD
//!   behaviour plus the `bhdd` read-only device checks (upstream
//!   refuses create/write/rename/remove/devctl/sync on `bhdd`
//!   mounts — this port already refuses every mutating
//!   operation, so the observable set is identical).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! pfs.irx target/iop/release/prussia_iop_pfs`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, CreateSema, DelayThread, DelDrv, SignalSema, WaitSema};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::{iomanX_close, iomanX_ioctl2, iomanX_open};
use prussia_iop_rt::imports::{sceCdReadClock, CdClock};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("pfs_driver", 1, 2);

/// Mounts (upstream `pfsConfig.maxMount` default 1; raised here).
const MAX_MOUNT: usize = 2;
/// Open files (upstream default 2; raised here).
const MAX_OPEN: usize = 8;
/// Metadata unit size (`pfsMetaSize`).
const META: usize = 1024;
/// Superblock sector (`PFS_SUPER_SECTOR`).
const SUPER_SECTOR: u32 = 8192;
/// `PFS_SUPER_MAGIC`.
const SUPER_MAGIC: u32 = 0x5046_5300;
/// `PFS_FORMAT_VERSION`.
const FORMAT_VERSION: u32 = 3;
/// `PFS_SEGD_MAGIC`.
const SEGD_MAGIC: u32 = 0x5345_4744;
/// `PFS_JOUNRNAL_MAGIC` ("PFSL").
const JOURNAL_MAGIC: u32 = 0x5046_534C;
/// `PFS_FSCK_STAT_ERRORS_FIXED`.
const FSCK_STAT_ERRORS_FIXED: u32 = 0x02;
/// `PFS_SEGI_MAGIC`.
const SEGI_MAGIC: u32 = 0x5345_4749;
/// `PFS_INODE_MAX_BLOCKS`.
const MAX_BLOCKS: u32 = 114;
/// FIO mode type bits (`FIO_S_IFMT` mask and values, iox_stat.h).
const S_IFMT: u16 = 0xF000;
/// Directory type bit.
const S_IFDIR: u16 = 0x1000;
/// Regular type bit.
const S_IFREG: u16 = 0x2000;
/// Symlink type bit.
const S_IFLNK: u16 = 0xA000;
/// `FIO_MT_RDONLY` mount flag.
const MOUNT_RDONLY: i32 = 0x01;
/// Open flags.
const O_WRONLY: i32 = 0x0002;
/// O_CREAT.
const O_CREAT: i32 = 0x0200;
/// O_TRUNC.
const O_TRUNC: i32 = 0x0400;
/// O_APPEND.
const O_APPEND: i32 = 0x0100;
/// O_EXCL.
const O_EXCL: i32 = 0x0800;

/// `HDIOC`/`HIOC` ioctl2 codes on the `hdd:` device.
const HIOCNSUB: i32 = 0x6803;
/// TRANSFER.
const HIOCTRANSFER: i32 = 0x6832;
/// GETSIZE.
const HIOCGETSIZE: i32 = 0x6833;
/// `PDIOC_*` devctl commands (`hdd-ioctl.h`).
const PDIOC_ZONESZ: i32 = 0x5001;
/// ZONEFREE.
const PDIOC_ZONEFREE: i32 = 0x5002;
/// CLOSEALL.
const PDIOC_CLOSEALL: i32 = 0x5003;
/// GETFSCKSTAT.
const PDIOC_GETFSCKSTAT: i32 = 0x5004;
/// CLRFSCKSTAT.
const PDIOC_CLRFSCKSTAT: i32 = 0x5005;
/// SHOWBITMAP.
const PDIOC_SHOWBITMAP: i32 = 0x00FF;
/// `PIOC*` ioctl2 commands.
const PIOCALLOC: i32 = 0x7001;
/// FREE.
const PIOCFREE: i32 = 0x7002;
/// ATTRADD.
const PIOCATTRADD: i32 = 0x7003;
/// ATTRDEL.
const PIOCATTRDEL: i32 = 0x7004;
/// ATTRLOOKUP.
const PIOCATTRLOOKUP: i32 = 0x7005;
/// ATTRREAD.
const PIOCATTRREAD: i32 = 0x7006;
/// INVINODE (OSD/XOSD flavor only): bump the inode checksum so the
/// on-disk copy is deliberately invalid.
const PIOCINVINODE: i32 = 0x7032;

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
/// EEXIST.
const EEXIST: i32 = 17;
/// ENODEV.
const ENODEV: i32 = 19;
/// ENOTDIR.
const ENOTDIR: i32 = 20;
/// EISDIR.
const EISDIR: i32 = 21;
/// EINVAL.
const EINVAL: i32 = 22;
/// EMFILE.
const EMFILE: i32 = 24;
/// EROFS.
const EROFS: i32 = 30;
/// ELOOP.
const ELOOP: i32 = 40;
/// EBUSY.
const EBUSY: i32 = 16;
/// EBADF.
const EBADF: i32 = 9;
/// ENOSPC.
const ENOSPC: i32 = 28;
/// ENOTEMPTY.
const ENOTEMPTY: i32 = 90;
/// PFS file attribute: closed bit (`PFS_FIO_ATTR_CLOSED`).
const FIO_ATTR_CLOSED: u16 = 0x0080;
// `chstat` mask bits (`iox_stat.h`).
const FIO_CST_MODE: u32 = 0x0001;
const FIO_CST_ATTR: u32 = 0x0002;
const FIO_CST_SIZE: u32 = 0x0004;
const FIO_CST_CT: u32 = 0x0008;
const FIO_CST_AT: u32 = 0x0010;
const FIO_CST_MT: u32 = 0x0020;
/// O_RDWR.
const O_RDWR: i32 = 0x0003;

// --- on-disk structures (owned, parsed) ---

/// `pfs_blockinfo_t`: zone run within one sub-partition.
#[derive(Clone, Copy)]
struct BlockInfo {
    number: u32,
    subpart: u16,
    count: u16,
}

const BI_EMPTY: BlockInfo = BlockInfo {
    number: 0,
    subpart: 0,
    count: 0,
};

/// Parsed `pfs_inode_t` (1024-byte meta block).
#[derive(Clone, Copy)]
struct Inode {
    magic: u32,
    inode_block: BlockInfo,
    next_segment: BlockInfo,
    last_segment: BlockInfo,
    mode: u16,
    attr: u16,
    uid: u16,
    gid: u16,
    atime: [u8; 8],
    ctime: [u8; 8],
    mtime: [u8; 8],
    size: u64,
    number_blocks: u32,
    number_data: u32,
    number_segdesg: u32,
    subpart: u32,
    data: [BlockInfo; MAX_BLOCKS as usize],
    /// Symlink target (only when mode is S_IFLNK), NUL-terminated copy.
    link: [u8; 256],
    link_len: usize,
}

const INODE_EMPTY: Inode = Inode {
    magic: 0,
    inode_block: BI_EMPTY,
    next_segment: BI_EMPTY,
    last_segment: BI_EMPTY,
    mode: 0,
    attr: 0,
    uid: 0,
    gid: 0,
    atime: [0; 8],
    ctime: [0; 8],
    mtime: [0; 8],
    size: 0,
    number_blocks: 0,
    number_data: 0,
    number_segdesg: 0,
    subpart: 0,
    data: [BI_EMPTY; MAX_BLOCKS as usize],
    link: [0; 256],
    link_len: 0,
};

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
fn rd64(p: *const u8) -> u64 {
    unsafe { (rd32(p) as u64) | ((rd32(p.add(4)) as u64) << 32) }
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

#[inline(never)]
fn parse_blockinfo(p: *const u8) -> BlockInfo {
    unsafe {
        BlockInfo {
            number: rd32(p),
            subpart: rd16(p.add(4)),
            count: rd16(p.add(6)),
        }
    }
}

#[inline(never)]
fn inode_checksum_ok(buf: *const u8) -> bool {
    unsafe {
        let mut sum: u32 = 0;
        let mut i = 1;
        while i < 256 {
            sum = sum.wrapping_add(rd32(buf.add(i * 4)));
            i += 1;
        }
        sum == rd32(buf)
    }
}

#[inline(never)]
fn parse_inode(buf: *const u8) -> Inode {
    unsafe {
        let mut ino = INODE_EMPTY;
        ino.magic = rd32(buf.add(4));
        ino.inode_block = parse_blockinfo(buf.add(8));
        ino.next_segment = parse_blockinfo(buf.add(16));
        ino.last_segment = parse_blockinfo(buf.add(24));
        let mut i = 0usize;
        while i < MAX_BLOCKS as usize {
            ino.data[i] = parse_blockinfo(buf.add(40 + i * 8));
            i += 1;
        }
        ino.mode = rd16(buf.add(952));
        ino.attr = rd16(buf.add(954));
        ino.uid = rd16(buf.add(956));
        ino.gid = rd16(buf.add(958));
        core::ptr::copy_nonoverlapping(buf.add(960), ino.atime.as_mut_ptr(), 8);
        core::ptr::copy_nonoverlapping(buf.add(968), ino.ctime.as_mut_ptr(), 8);
        core::ptr::copy_nonoverlapping(buf.add(976), ino.mtime.as_mut_ptr(), 8);
        ino.size = rd64(buf.add(984));
        ino.number_blocks = rd32(buf.add(992));
        ino.number_data = rd32(buf.add(996));
        ino.number_segdesg = rd32(buf.add(1000));
        ino.subpart = rd32(buf.add(1004));
        if ino.mode & S_IFMT == S_IFLNK {
            // target string lives at data[1] (meta offset 48)
            let mut n = 0usize;
            while n < 255 && *buf.add(48 + n) != 0 {
                ino.link[n] = *buf.add(48 + n);
                n += 1;
            }
            ino.link_len = n;
        }
        ino
    }
}

/// `pfsFixIndex` transliteration.
#[inline(never)]
fn fix_index(index: u32) -> u32 {
    if index < MAX_BLOCKS {
        index
    } else {
        (index - MAX_BLOCKS) % 123
    }
}

/// `pfsGetScale(num, size)`: log2(num/size) for powers of two.
#[inline(never)]
fn get_scale(num: u32, size: u32) -> u32 {
    let mut scale = 0u32;
    while (size << scale) != num {
        scale += 1;
        if scale > 31 {
            break;
        }
    }
    scale
}

// --- module state ---

#[repr(align(64))]
struct AlignBuf([u8; 8192]);

/// One mounted PFS filesystem (upstream `pfs_mount_t` subset).
struct Mount {
    busy: bool,
    fd: i32,
    flags: i32,
    zsize: u32,
    zsec: u32,
    sector_scale: u32,
    inode_scale: u32,
    num_subs: u32,
    root: BlockInfo,
    /// Metadata journal area (`pfs_super_block_t.log`).
    log: BlockInfo,
    cur_dir: BlockInfo,
    fsck_stat: u32,
    zfree: u32,
    total_zones: u32,
}

const MOUNT_EMPTY: Mount = Mount {
    busy: false,
    fd: -1,
    flags: 0,
    zsize: 0,
    zsec: 0,
    sector_scale: 0,
    inode_scale: 0,
    num_subs: 0,
    root: BI_EMPTY,
    log: BI_EMPTY,
    cur_dir: BI_EMPTY,
    fsck_stat: 0,
    zfree: 0,
    total_zones: 0,
};

/// One open file/dir (upstream `pfs_file_slot_t` subset).
struct Slot {
    used: bool,
    mount_unit: u8,
    is_dir: bool,
    inode: Inode,
    inode_bi: BlockInfo,
    pos: u64,
    aentry_off: u32,
}

const SLOT_EMPTY: Slot = Slot {
    used: false,
    mount_unit: 0,
    is_dir: false,
    inode: INODE_EMPTY,
    inode_bi: BI_EMPTY,
    pos: 0,
    aentry_off: 0,
};

/// Module state.
struct Inner {
    mounts: [Mount; MAX_MOUNT],
    slots: [Slot; MAX_OPEN],
    lock_sema: i32,
    meta: AlignBuf,
    scratch: AlignBuf,
    /// Last RTC value (`pfsGetTime`'s static buffer), PFS layout.
    time: [u8; 8],
}

static mut DATA: Inner = Inner {
    mounts: [MOUNT_EMPTY; MAX_MOUNT],
    slots: [SLOT_EMPTY; MAX_OPEN],
    lock_sema: -1,
    meta: AlignBuf([0; 8192]),
    scratch: AlignBuf([0; 8192]),
    time: [7, 6, 5, 4, 3, 0xD0, 0x07, 0],
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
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

/// Field-wise mount clear (avoid `const` template copies,
/// which codegen turns into unpaired .rodata LO16 loads).
#[inline(never)]
fn mount_clear(m: *mut Mount) {
    unsafe {
        (*m).busy = false;
        (*m).fd = -1;
        (*m).flags = 0;
        (*m).zsize = 0;
        (*m).zsec = 0;
        (*m).sector_scale = 0;
        (*m).inode_scale = 0;
        (*m).num_subs = 0;
        (*m).root = BI_EMPTY;
        (*m).log = BI_EMPTY;
        (*m).cur_dir = BI_EMPTY;
        (*m).fsck_stat = 0;
        (*m).zfree = 0;
        (*m).total_zones = 0;
    }
}

/// Whole-slot zeroing without a const template copy.
#[inline(never)]
fn slot_clear(s: *mut Slot) {
    unsafe {
        core::ptr::write_bytes(s as *mut u8, 0, core::mem::size_of::<Slot>());
    }
}

#[inline(never)]
fn mount_at(unit: i32) -> *mut Mount {
    unsafe {
        if unit < 0 || unit as usize >= MAX_MOUNT {
            return core::ptr::null_mut();
        }
        let d = inner();
        let m = (*d).mounts.as_mut_ptr().add(unit as usize);
        if (*m).busy {
            m
        } else {
            core::ptr::null_mut()
        }
    }
}

// --- block transfer over the hdd: device (HIOCTRANSFER) ---

#[repr(C)]
struct HioTransfer {
    sub: u32,
    sector: u32,
    size: u32,
    mode: u32,
    buffer: u32,
}

/// Read `nsec` sectors of sub `sub` starting at `sector` (in
/// sub-partition sectors) into `buf` via HIOCTRANSFER.
#[inline(never)]
fn xfer_read(mnt: *mut Mount, sub: u32, sector: u32, buf: *mut u8, nsec: u32) -> Result<(), i32> {
    unsafe {
        let mut t = HioTransfer {
            sub,
            sector,
            size: nsec,
            mode: 0,
            buffer: buf as u32,
        };
        let r = iomanX_ioctl2(
            (*mnt).fd,
            HIOCTRANSFER,
            &mut t as *mut HioTransfer as *mut c_void,
            20,
            core::ptr::null_mut(),
            0,
        );
        if r != 0 {
            Err(EIO)
        } else {
            Ok(())
        }
    }
}

/// Write `nsec` sectors of sub `sub` starting at `sector` from
/// `buf` via HIOCTRANSFER (mode 1 = write).
#[inline(never)]
fn xfer_write(mnt: *mut Mount, sub: u32, sector: u32, buf: *const u8, nsec: u32) -> Result<(), i32> {
    unsafe {
        let mut t = HioTransfer {
            sub,
            sector,
            size: nsec,
            mode: 1,
            buffer: buf as u32,
        };
        let r = iomanX_ioctl2(
            (*mnt).fd,
            HIOCTRANSFER,
            &mut t as *mut HioTransfer as *mut c_void,
            20,
            core::ptr::null_mut(),
            0,
        );
        if r != 0 {
            Err(EIO)
        } else {
            Ok(())
        }
    }
}

#[inline(never)]
fn xfer_getsize(mnt: *mut Mount, sub: u32) -> Result<u32, i32> {
    unsafe {
        let arg = sub;
        let r = iomanX_ioctl2(
            (*mnt).fd,
            HIOCGETSIZE,
            &arg as *const u32 as *mut c_void,
            4,
            core::ptr::null_mut(),
            0,
        );
        if r < 0 {
            Err(r)
        } else {
            Ok(r as u32)
        }
    }
}

#[inline(never)]
fn xfer_getsubcount(mnt: *mut Mount) -> Result<u32, i32> {
    unsafe {
        let r = iomanX_ioctl2(
            (*mnt).fd,
            HIOCNSUB,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
            0,
        );
        if r < 0 {
            Err(r)
        } else {
            Ok(r as u32)
        }
    }
}

// --- inode / zone addressing ---

/// Read+validate the inode at `bi` (1024-byte meta block at
/// zone `bi.number` of sub `bi.subpart`). `want_magic` is
/// SEGD_MAGIC for first inodes, SEGI_MAGIC for segment inodes.
#[inline(never)]
fn read_inode(mnt: *mut Mount, bi: BlockInfo, want_magic: u32) -> Result<Inode, i32> {
    unsafe {
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        let sector = (bi.number as u64) * ((*mnt).zsec as u64);
        if sector > u32::MAX as u64 {
            return Err(EIO);
        }
        xfer_read(mnt, bi.subpart as u32, sector as u32, buf, 2)?;
        if rd32(buf.add(4)) != want_magic {
            return Err(EIO);
        }
        if !inode_checksum_ok(buf) {
            return Err(EIO);
        }
        Ok(parse_inode(buf))
    }
}

/// Map a byte position in `inode` to (sub, sector_in_sub,
/// byte_offset_in_zone), walking segment descriptors like
/// `pfsInodeSync`. Caller guarantees pos < inode.size.
#[inline(never)]
fn locate(mnt: *mut Mount, inode: &Inode, pos: u64) -> Result<(u32, u32, u32), i32> {
    unsafe {
        let zb = (*mnt).zsize as u64;
        if zb == 0 {
            return Err(EIO);
        }
        let mut remaining = pos / zb;
        let byte_off = (pos % zb) as u32;
        let mut seg: u32 = if inode.size > 0 { 1 } else { 0 };
        let mut cur: Inode = *inode;
        let mut guard = 0u32;
        loop {
            let ent = *cur.data.as_ptr().add(fix_index(seg) as usize);
            if remaining < ent.count as u64 {
                let zone = ent.number as u64 + remaining;
                let sector = zone * (*mnt).zsec as u64;
                if sector > u32::MAX as u64 {
                    return Err(EIO);
                }
                return Ok((ent.subpart as u32, sector as u32, byte_off));
            }
            remaining -= ent.count as u64;
            seg += 1;
            if fix_index(seg) == 0 {
                let ns = cur.next_segment;
                if ns.number == 0 {
                    return Err(EIO);
                }
                cur = read_inode(mnt, ns, SEGI_MAGIC)?;
                // the new descriptor's entry 0 is its own block
                seg += 1;
            }
            guard += 1;
            if guard > 100000 {
                return Err(EIO);
            }
        }
    }
}

/// Stream-read `len` bytes of `inode` at `pos` into `out`
/// (zone-mapped, via the scratch buffer; short at EOF).
#[inline(never)]
fn stream_read(mnt: *mut Mount, inode: &Inode, mut pos: u64, out: *mut u8, len: usize) -> Result<usize, i32> {
    unsafe {
        let d = inner();
        let scratch = (*d).scratch.0.as_mut_ptr();
        let mut done = 0usize;
        while done < len {
            if pos >= inode.size {
                break;
            }
            let (sub, sector, byte_off) = locate(mnt, inode, pos)?;
            let zb = (*mnt).zsize as usize;
            let in_zone = byte_off as usize;
            let chunk = core::cmp::min(
                core::cmp::min(len - done, zb - in_zone),
                core::cmp::min((inode.size - pos) as usize, 8192),
            );
            let first_sec = sector + (byte_off / 512);
            let nsec = ((byte_off % 512) as usize + chunk + 511) / 512;
            xfer_read(mnt, sub, first_sec, scratch, nsec as u32)?;
            let skip = (byte_off % 512) as usize;
            core::ptr::copy_nonoverlapping(scratch.add(skip), out.add(done), chunk);
            done += chunk;
            pos += chunk as u64;
        }
        Ok(done)
    }
}

// --- directory walking / path resolution ---

/// `pfsCheckAccess` transliteration: mode bits 6 (rw-) for
/// non-dirs without any execute bit, else 7 (rwx).
#[inline(never)]
fn access_ok(inode: &Inode, want: u32) -> bool {
    let mode_bits: u32 = if inode.mode & S_IFMT != S_IFDIR && (inode.mode & 0o111) == 0 {
        6
    } else {
        7
    };
    (mode_bits & want) == want
}

/// One dentry as scanned from a directory stream.
#[derive(Clone, Copy)]
struct Dentry {
    inode: u32,
    sub: u8,
    plen: u8,
    alen: u32,
    mode_bits: u16,
    name: [u8; 256],
}

/// Read the dentry at byte `pos` of the dir inode (if any).
#[inline(never)]
fn read_dentry(mnt: *mut Mount, dir: &Inode, pos: u64, out: *mut Dentry) -> Result<bool, i32> {
    unsafe {
        let mut hdr = [0u8; 8];
        let n = stream_read(mnt, dir, pos, hdr.as_mut_ptr(), 8)?;
        if n < 8 {
            return Ok(false);
        }
        let plen = hdr[5];
        let alen_full = rd16(hdr.as_ptr().add(6));
        let alen = (alen_full & 0xFFF) as u32;
        if alen == 0 {
            return Ok(false);
        }
        let mut name = [0u8; 256];
        let want = core::cmp::min(plen as usize, 255);
        if want > 0 {
            let got = stream_read(mnt, dir, pos + 8, name.as_mut_ptr(), want)?;
            if got < want {
                return Err(EIO);
            }
        }
        *out = Dentry {
            inode: rd32(hdr.as_ptr()),
            sub: hdr[4],
            plen,
            alen,
            mode_bits: alen_full & S_IFMT,
            name,
        };
        Ok(true)
    }
}

/// Look up `comp` in directory `dir`; returns the target's
/// blockinfo + parsed target inode.
#[inline(never)]
fn lookup_in_dir(
    mnt: *mut Mount,
    dir: &Inode,
    dir_bi: BlockInfo,
    comp: &[u8],
) -> Result<(BlockInfo, Inode), i32> {
    unsafe {
        // root ".." special case (upstream GetFileInDir)
        if comp == b".." && dir_bi.number == (*mnt).root.number && dir_bi.subpart == (*mnt).root.subpart {
            let bi = (*mnt).root;
            let ino = read_inode(mnt, bi, SEGD_MAGIC)?;
            return Ok((bi, ino));
        }
        if !access_ok(dir, 1) {
            return Err(EACCES);
        }
        let mut pos: u64 = 0;
        let mut de = Dentry {
            inode: 0,
            sub: 0,
            plen: 0,
            alen: 0,
            mode_bits: 0,
            name: [0; 256],
        };
        while pos < dir.size {
            if !read_dentry(mnt, dir, pos, &mut de)? {
                break;
            }
            let adv = de.alen as u64;
            if de.plen as usize == comp.len() && de.plen > 0 {
                let mut eq = true;
                let mut k = 0usize;
                while k < comp.len() {
                    if *de.name.as_ptr().add(k) != *comp.as_ptr().add(k) {
                        eq = false;
                        break;
                    }
                    k += 1;
                }
                if eq {
                    let bi = BlockInfo {
                        number: de.inode,
                        subpart: de.sub as u16,
                        count: 0,
                    };
                    let ino = read_inode(mnt, bi, SEGD_MAGIC)?;
                    return Ok((bi, ino));
                }
            }
            pos += adv;
        }
        Err(ENOENT)
    }
}

/// Resolve `path` against the mount (absolute from root,
/// relative from current dir). Returns (inode, its blockinfo).
#[inline(never)]
fn resolve_path(mnt: *mut Mount, path: *const u8) -> Result<(Inode, BlockInfo), i32> {
    unsafe {
        if path.is_null() || *path == 0 {
            return Err(ENOENT);
        }
        // working path buffer (symlink restarts rewrite it)
        let mut pb = [0u8; 512];
        let mut plen = 0usize;
        let mut p = path;
        while *p != 0 && plen < 511 {
            pb[plen] = *p;
            plen += 1;
            p = p.add(1);
        }
        pb[plen] = 0;
        let mut start_bi: BlockInfo = if pb[0] == b'/' {
            (*mnt).root
        } else {
            (*mnt).cur_dir
        };
        let mut links = 0u32;
        loop {
            let mut cur_bi = start_bi;
            let mut cur = read_inode(mnt, cur_bi, SEGD_MAGIC)?;
            if cur.mode & S_IFMT != S_IFDIR {
                return Err(ENOTDIR);
            }
            // iterate components in place (cursor over pb;
            // raw accesses keep srxfixup's reloc pairing happy)
            let pbp = pb.as_mut_ptr();
            let mut i = 0usize;
            let mut restarted = false;
            let mut any_comp = false;
            loop {
                while i < plen && *pbp.add(i) == b'/' {
                    i += 1;
                }
                if i >= plen {
                    break;
                }
                any_comp = true;
                let cs = i;
                while i < plen && *pbp.add(i) != b'/' {
                    i += 1;
                }
                let ce = i;
                let comp = core::slice::from_raw_parts(pbp.add(cs), ce - cs);
                let mut j = ce;
                while j < plen && *pbp.add(j) == b'/' {
                    j += 1;
                }
                let is_last = j >= plen;
                let (tbi, tino) = lookup_in_dir(mnt, &cur, cur_bi, comp)?;
                if tino.mode & S_IFMT == S_IFLNK {
                    links += 1;
                    if links > 4 {
                        return Err(ELOOP);
                    }
                    // rebuild path: target + unconsumed remainder
                    let mut np = [0u8; 512];
                    let npp = np.as_mut_ptr();
                    let mut nl = 0usize;
                    let tlen = tino.link_len;
                    let mut k = 0usize;
                    while k < tlen && nl < 500 {
                        *npp.add(nl) = *tino.link.as_ptr().add(k);
                        k += 1;
                        nl += 1;
                    }
                    let mut m = ce;
                    while m < plen && nl < 511 {
                        *npp.add(nl) = *pbp.add(m);
                        nl += 1;
                        m += 1;
                    }
                    *npp.add(nl) = 0;
                    pb = np;
                    plen = nl;
                    start_bi = if tlen > 0 && tino.link[0] == b'/' {
                        (*mnt).root
                    } else {
                        cur_bi
                    };
                    restarted = true;
                    break;
                }
                if is_last {
                    return Ok((tino, tbi));
                }
                if tino.mode & S_IFMT != S_IFDIR {
                    return Err(ENOTDIR);
                }
                cur = tino;
                cur_bi = tbi;
            }
            if !any_comp || !restarted {
                return Ok((cur, cur_bi));
            }
        }
    }
}

/// `strlen` (`sysclib`).
unsafe fn c_strlen(p: *const u8) -> usize {
    let mut n = 0usize;
    while *p.add(n) != 0 {
        n += 1;
    }
    n
}

/// `memcmp` equality (`sysclib`).
unsafe fn c_memcmp(a: *const u8, b: *const u8, n: usize) -> bool {
    let mut i = 0usize;
    while i < n {
        if *a.add(i) != *b.add(i) {
            return false;
        }
        i += 1;
    }
    true
}

/// Resolve `path` without following a symlink in the final component
/// (upstream `pfsInodeGetFile`, used by getstat/chdir/readlink/chstat/
/// remove/rename). Simple paths keep the full resolver's behaviour.
#[inline(never)]
fn resolve_path_nf(mnt: *mut Mount, path: *const u8) -> Result<(Inode, BlockInfo), i32> {
    unsafe {
        let mut len = 0usize;
        let mut p = path;
        while *p != 0 {
            len += 1;
            p = p.add(1);
        }
        let simple = len == 0
            || (len == 1 && (*path == b'/' || *path == b'.'))
            || (len == 2 && *path == b'.' && *path.add(1) == b'.');
        if simple {
            return resolve_path(mnt, path);
        }
        let (parent, parent_bi, name, nlen) = split_parent(mnt, path)?;
        let (bi, ino) = lookup_in_dir(
            mnt,
            &parent,
            parent_bi,
            core::slice::from_raw_parts(name.as_ptr(), nlen),
        )?;
        Ok((ino, bi))
    }
}

/// `fioStatFiller` transliteration.
#[inline(never)]
fn fill_stat(ino: &Inode, stat: *mut IoxStat) {
    unsafe {
        let s = &mut *stat;
        *s = IoxStat::default();
        s.mode = ino.mode as u32;
        s.attr = ino.attr as u32;
        s.size = ino.size as u32;
        s.hisize = (ino.size >> 32) as u32;
        s.ctime = ino.ctime;
        s.atime = ino.atime;
        s.mtime = ino.mtime;
        s.private_0 = ino.uid as u32;
        s.private_1 = ino.gid as u32;
        s.private_2 = ino.number_blocks;
        s.private_3 = ino.number_data;
        // PFS_STAT_RETURN_INODE_LBA (OSD/XOSD flavors): private_4
        // is the inode's sub number and private_5 its block
        // address in bytes (upstream `clink->sub` /
        // `clink->block << pfsBlockSize` with pfsBlockSize = 1).
        #[cfg(feature = "osd")]
        {
            s.private_4 = ino.inode_block.subpart as u32;
            s.private_5 = ino.inode_block.number << 1;
        }
    }
}

// --- journal replay ---

/// `pfsJournalChecksum` (`journal.c`): 16-bit sum of words 2..256.
#[inline(never)]
fn journal_checksum(header: *const u8) -> u16 {
    let mut sum: u32 = 0;
    let mut i = 2usize;
    while i < 256 {
        sum = sum.wrapping_add(unsafe { rd32(header.add(i * 4)) });
        i += 1;
    }
    sum as u16
}

/// `pfsJournalReset` (`journal.c`): zero the journal and stamp it.
#[inline(never)]
fn journal_reset(mnt: *mut Mount) -> i32 {
    unsafe {
        let d = inner();
        let jbuf = (*d).meta.0.as_mut_ptr();
        core::ptr::write_bytes(jbuf, 0, 1024);
        wd32(jbuf, JOURNAL_MAGIC);
        match xfer_write(
            mnt,
            (*mnt).log.subpart as u32,
            (*mnt).log.number << (*mnt).sector_scale,
            jbuf,
            2,
        ) {
            Ok(()) => 0,
            Err(e) => e,
        }
    }
}

/// `pfsJournalRestore` (`journal.c`): replay a dirty journal.
/// Upstream ignores the result at mount; failures here are
/// likewise non-fatal for the caller.
#[inline(never)]
fn journal_restore(mnt: *mut Mount) -> i32 {
    unsafe {
        let d = inner();
        let jbuf = (*d).meta.0.as_mut_ptr();
        let log_sector = (*mnt).log.number << (*mnt).sector_scale;
        if xfer_read(mnt, (*mnt).log.subpart as u32, log_sector, jbuf, 2).is_err() {
            return -EIO;
        }
        if rd32(jbuf) != JOURNAL_MAGIC || rd16(jbuf.add(6)) != journal_checksum(jbuf) {
            return journal_reset(mnt);
        }
        let num = rd16(jbuf.add(4)) as usize;
        if num == 0 {
            return journal_reset(mnt);
        }
        let tmp = (*d).scratch.0.as_mut_ptr();
        let mut i = 0usize;
        while i < num && i < 127 {
            let e = jbuf.add(8 + i * 8);
            let sector = rd32(e);
            let sub = rd16(e.add(4)) as u32;
            let log_off = rd16(e.add(6)) as u32;
            if xfer_read(mnt, (*mnt).log.subpart as u32, log_sector + log_off, tmp, 2).is_ok() {
                let _ = xfer_write(mnt, sub, sector, tmp, 2);
            }
            i += 1;
        }
        journal_reset(mnt)
    }
}

// --- write path: inode write-back, bitmap allocation, file data ---

/// Store one blockinfo at `p` (`number`, `subpart`, `count`).
#[inline(always)]
fn write_blockinfo(p: *mut u8, bi: &BlockInfo) {
    unsafe {
        wd32(p, bi.number);
        wd16(p.add(4), bi.subpart);
        wd16(p.add(6), bi.count);
    }
}

/// Serialize `ino` with its checksum and write it back at `bi`
/// (`pfsInodeCheckSum` + cache flush).
#[inline(never)]
fn write_inode(mnt: *mut Mount, bi: BlockInfo, ino: &Inode) -> Result<(), i32> {
    unsafe {
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        core::ptr::write_bytes(buf, 0, META);
        wd32(buf.add(4), ino.magic);
        write_blockinfo(buf.add(8), &ino.inode_block);
        write_blockinfo(buf.add(16), &ino.next_segment);
        write_blockinfo(buf.add(24), &ino.last_segment);
        let mut i = 0usize;
        while i < MAX_BLOCKS as usize {
            write_blockinfo(buf.add(40 + i * 8), &ino.data[i]);
            i += 1;
        }
        wd16(buf.add(952), ino.mode);
        wd16(buf.add(954), ino.attr);
        wd16(buf.add(956), ino.uid);
        wd16(buf.add(958), ino.gid);
        core::ptr::copy_nonoverlapping(ino.atime.as_ptr(), buf.add(960), 8);
        core::ptr::copy_nonoverlapping(ino.ctime.as_ptr(), buf.add(968), 8);
        core::ptr::copy_nonoverlapping(ino.mtime.as_ptr(), buf.add(976), 8);
        wd32(buf.add(984), ino.size as u32);
        wd32(buf.add(988), (ino.size >> 32) as u32);
        wd32(buf.add(992), ino.number_blocks);
        wd32(buf.add(996), ino.number_data);
        wd32(buf.add(1000), ino.number_segdesg);
        wd32(buf.add(1004), ino.subpart);
        if ino.mode & S_IFMT == S_IFLNK {
            // target string lives at data[1] (meta offset 48)
            let n = core::cmp::min(ino.link_len, 255);
            core::ptr::copy_nonoverlapping(ino.link.as_ptr(), buf.add(48), n);
            *buf.add(48 + n) = 0;
        }
        let mut sum: u32 = 0;
        let mut k = 1usize;
        while k < 256 {
            sum = sum.wrapping_add(rd32(buf.add(k * 4)));
            k += 1;
        }
        wd32(buf, sum);
        let sector = bi.number.wrapping_mul((*mnt).zsec);
        xfer_write(mnt, bi.subpart as u32, sector, buf, 2)
    }
}

/// BCD to binary (`btoi` in `misc.c`).
#[inline(always)]
fn btoi(v: u8) -> u8 {
    (v & 0x0F) + ((v >> 4) * 10)
}

/// `pfsGetTime` (`misc.c`): read the RTC through cdvdman, retrying while
/// the drive reports it is not ready. Keeps the last value (initially
/// 2000-01-01 07:06:05) when the clock cannot be read.
#[inline(never)]
fn pfs_get_time(tm: *mut u8) {
    unsafe {
        let d = inner();
        let t = (*d).time.as_mut_ptr();
        let mut cd = CdClock::default();
        let mut i = 0;
        while i < 20 {
            let ret = sceCdReadClock(&mut cd);
            if ret != 0 && cd.stat == 0 {
                *t = btoi(cd.second);
                *t.add(1) = btoi(cd.minute);
                *t.add(2) = btoi(cd.hour);
                *t.add(3) = btoi(cd.day);
                *t.add(4) = btoi(cd.month & 0x7F);
                let year = btoi(cd.year) as u16 + 2000;
                *t.add(5) = year as u8;
                *t.add(6) = (year >> 8) as u8;
                *t.add(7) = 0;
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

/// `pfsInodeSetTime`: stamp mtime/ctime/atime with the current time.
#[inline(never)]
fn set_inode_time(ino: &mut Inode) {
    let mut now = [0u8; 8];
    pfs_get_time(now.as_mut_ptr());
    ino.mtime = now;
    ino.ctime = now;
    ino.atime = now;
}

/// Bitmap chunk location (meta block -> sector), `pfsBitmapSetupInfo`
/// plus the fixed main-partition offset.
#[inline(never)]
fn bitmap_chunk_sector(mnt: *mut Mount, sub: u32, chunk: u32) -> u32 {
    unsafe {
        let mut mb = (1u32 << (*mnt).inode_scale).wrapping_add(chunk);
        if sub == 0 {
            mb += 4096;
        }
        mb << 1
    }
}

/// Zones (sectors >> sector_scale) of one sub-partition.
#[inline(never)]
fn part_zones(mnt: *mut Mount, sub: u32) -> u32 {
    unsafe { xfer_getsize(mnt, sub).unwrap_or(0) >> (*mnt).sector_scale }
}

/// Find `count` contiguous free zones at/after `hint` and mark them
/// used (`pfsBitmapAllocZones`).
#[inline(never)]
fn bitmap_alloc(mnt: *mut Mount, sub: u32, hint: u32, count: u32) -> Result<u32, i32> {
    unsafe {
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        let zones = part_zones(mnt, sub);
        if count == 0 || count > zones {
            return Err(ENOSPC);
        }
        // Pass 1: locate a run of count free bits.
        let mut z = if hint < zones { hint } else { 0 };
        let mut run = 0u32;
        let mut run_start = 0u32;
        let mut found: Option<u32> = None;
        while z < zones && found.is_none() {
            let chunk = z / 8192;
            let chunk_zones = core::cmp::min(8192, zones - chunk * 8192);
            let sector = bitmap_chunk_sector(mnt, sub, chunk);
            if xfer_read(mnt, sub, sector, buf, 2).is_err() {
                return Err(EIO);
            }
            let mut bit = z % 8192;
            while bit < chunk_zones {
                let byte = *buf.add((bit / 8) as usize);
                if (byte >> (bit % 8)) & 1 == 0 {
                    if run == 0 {
                        run_start = z;
                    }
                    run += 1;
                    if run == count {
                        found = Some(run_start);
                        break;
                    }
                } else {
                    run = 0;
                }
                bit += 1;
                z += 1;
            }
        }
        let start = match found {
            Some(v) => v,
            None => return Err(ENOSPC),
        };
        // Pass 2: set the bits, writing each touched chunk back.
        let mut z = start;
        let mut left = count;
        while left > 0 {
            let chunk = z / 8192;
            let bit = z % 8192;
            let chunk_zones = core::cmp::min(8192, zones - chunk * 8192);
            let sector = bitmap_chunk_sector(mnt, sub, chunk);
            if xfer_read(mnt, sub, sector, buf, 2).is_err() {
                return Err(EIO);
            }
            let n = core::cmp::min(left, core::cmp::min(8192 - bit, chunk_zones - bit));
            let mut k = 0u32;
            while k < n {
                let b = bit + k;
                *buf.add((b / 8) as usize) |= 1 << (b % 8);
                k += 1;
            }
            if xfer_write(mnt, sub, sector, buf, 2).is_err() {
                return Err(EIO);
            }
            z += n;
            left -= n;
        }
        (*mnt).zfree = (*mnt).zfree.saturating_sub(count);
        Ok(start)
    }
}

/// Free `bi`'s zones in the bitmap (`pfsBitmapFreeBlockSegment`).
#[inline(never)]
fn bitmap_free(mnt: *mut Mount, bi: &BlockInfo) -> Result<(), i32> {
    unsafe {
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        let mut z = bi.number;
        let mut left = bi.count as u32;
        while left > 0 {
            let chunk = z / 8192;
            let bit = z % 8192;
            let sector = bitmap_chunk_sector(mnt, bi.subpart as u32, chunk);
            if xfer_read(mnt, bi.subpart as u32, sector, buf, 2).is_err() {
                return Err(EIO);
            }
            let n = core::cmp::min(left, 8192 - bit);
            let mut k = 0u32;
            while k < n {
                let b = bit + k;
                *buf.add((b / 8) as usize) &= !(1 << (b % 8));
                k += 1;
            }
            if xfer_write(mnt, bi.subpart as u32, sector, buf, 2).is_err() {
                return Err(EIO);
            }
            z += n;
            left -= n;
        }
        (*mnt).zfree = (*mnt).zfree.saturating_add(bi.count as u32);
        Ok(())
    }
}

/// Allocate up to `want` contiguous zones, searching sub-partitions
/// round-robin from `sub_hint` (`pfsBitmapSearchFreeZone` subset;
/// tries halving sizes like upstream).
#[inline(never)]
fn alloc_zones(mnt: *mut Mount, sub_hint: u32, hint: u32, want: u32) -> Result<BlockInfo, i32> {
    unsafe {
        let num_subs = (*mnt).num_subs + 1;
        let mut sub = if sub_hint < num_subs { sub_hint } else { 0 };
        let mut n = core::cmp::min(if want == 0 { 1 } else { want }, 32);
        let mut tries = 0;
        while tries < num_subs {
            let mut m = n;
            while m > 0 {
                if let Ok(start) = bitmap_alloc(mnt, sub, hint, m) {
                    return Ok(BlockInfo {
                        number: start,
                        subpart: sub as u16,
                        count: m as u16,
                    });
                }
                m /= 2;
            }
            sub = (sub + 1) % num_subs;
            tries += 1;
        }
        n = 0;
        let _ = n;
        Err(ENOSPC)
    }
}

/// Total data capacity of `ino`'s segment chain, in bytes.
#[inline(never)]
fn inode_capacity(mnt: *mut Mount, ino: &Inode) -> Result<u64, i32> {
    unsafe {
        let zb = (*mnt).zsize as u64;
        if zb == 0 {
            return Err(EIO);
        }
        let mut cap = 0u64;
        let mut seg = 1u32;
        let mut cur = *ino;
        while seg < ino.number_data {
            let idx = fix_index(seg);
            if idx == 0 {
                if cur.next_segment.number == 0 {
                    break;
                }
                cur = read_inode(mnt, cur.next_segment, SEGI_MAGIC)?;
                seg += 1; // skip the descriptor's self entry
                continue;
            }
            cap += cur.data[idx as usize].count as u64 * zb;
            seg += 1;
        }
        Ok(cap)
    }
}

/// Allocate `need` more data zones for `ino`, creating SEGI
/// descriptor inodes when the SEGD array fills
/// (`pfsBlockAllocNewSegment` + `pfsBlockExpandSegment`).
#[inline(never)]
fn extend_zones(mnt: *mut Mount, ino: *mut Inode, mut need: u32) -> Result<(), i32> {
    unsafe {
        if need == 0 {
            return Ok(());
        }
        // walk to the last descriptor of the chain
        let mut cur = *ino;
        let mut cur_bi = (*ino).inode_block;
        loop {
            if cur.next_segment.number == 0 {
                break;
            }
            cur_bi = cur.next_segment;
            cur = read_inode(mnt, cur_bi, SEGI_MAGIC)?;
        }
        let mut cur_dirty = false;
        while need > 0 {
            let nd = (*ino).number_data;
            let last_idx = fix_index(nd - 1);
            // 1) try to grow the last data segment contiguously
            if nd > 1 && last_idx != 0 {
                let dp = cur.data.as_mut_ptr().add(last_idx as usize);
                let last = *dp;
                if last.count < u16::MAX {
                    let hint = last.number.wrapping_add(last.count as u32);
                    let max = core::cmp::min(need, u16::MAX as u32 - last.count as u32);
                    if let Ok(bi) = alloc_zones(mnt, last.subpart as u32, hint, max) {
                        (*dp).count = (*dp).count.wrapping_add(bi.count);
                        (*ino).number_blocks = (*ino).number_blocks.wrapping_add(bi.count as u32);
                        cur_dirty = true;
                        need -= bi.count as u32;
                        continue;
                    }
                }
            }
            // 2) the array is full: create an indirect descriptor
            if fix_index(nd) == 0 {
                if cur_dirty {
                    write_inode(mnt, cur_bi, &cur)?;
                    cur_dirty = false;
                }
                let hint = cur.data[0].number;
                let z = alloc_zones(mnt, cur.subpart as u32, hint, 1)?;
                let mut segi = INODE_EMPTY;
                segi.magic = SEGI_MAGIC;
                segi.inode_block = (*ino).inode_block;
                segi.last_segment = cur.data[0];
                segi.data[0] = z;
                write_inode(mnt, z, &segi)?;
                cur.next_segment = z;
                cur.last_segment = z;
                write_inode(mnt, cur_bi, &cur)?;
                (*ino).number_blocks = (*ino).number_blocks.wrapping_add(z.count as u32);
                (*ino).number_data += 1;
                (*ino).number_segdesg += 1;
                (*ino).last_segment = z;
                cur = segi;
                cur_bi = z;
                continue;
            }
            // 3) new data segment in the current descriptor
            let hint = (*ino).inode_block.number;
            let bi = alloc_zones(mnt, cur.subpart as u32, hint, need)?;
            let idx = fix_index((*ino).number_data) as usize;
            *cur.data.as_mut_ptr().add(idx) = bi;
            (*ino).number_data += 1;
            (*ino).number_blocks = (*ino).number_blocks.wrapping_add(bi.count as u32);
            cur_dirty = true;
            need -= bi.count as u32;
        }
        if cur_dirty {
            write_inode(mnt, cur_bi, &cur)?;
        }
        Ok(())
    }
}

/// Grow `ino` until it can hold `want_size` bytes.
#[inline(never)]
fn file_extend(mnt: *mut Mount, ino: *mut Inode, want_size: u64) -> Result<(), i32> {
    unsafe {
        let zb = (*mnt).zsize as u64;
        if zb == 0 {
            return Err(EIO);
        }
        let cap = inode_capacity(mnt, &*ino)?;
        if cap >= want_size {
            return Ok(());
        }
        let need = ((want_size - cap + zb - 1) / zb) as u32;
        extend_zones(mnt, ino, need)
    }
}

/// Write `len` bytes at `byte_off` of zone starting at `sector`
/// (sector-granular read-modify-write for partial sectors).
#[inline(never)]
fn write_at(
    mnt: *mut Mount,
    sub: u32,
    sector: u32,
    byte_off: u32,
    src: *const u8,
    len: usize,
) -> Result<(), i32> {
    unsafe {
        let d = inner();
        let scratch = (*d).scratch.0.as_mut_ptr();
        let mut done = 0usize;
        while done < len {
            let abs = byte_off as usize + done;
            let sec = abs / 512;
            let in_sec = abs % 512;
            let n = core::cmp::min(len - done, 512 - in_sec);
            if in_sec == 0 && n == 512 {
                let mut full = (len - done) / 512;
                if full > 0xFFFF {
                    full = 0xFFFF;
                }
                xfer_write(mnt, sub, sector + sec as u32, src.add(done), full as u32)?;
                done += full * 512;
            } else {
                xfer_read(mnt, sub, sector + sec as u32, scratch, 1)?;
                core::ptr::copy_nonoverlapping(src.add(done), scratch.add(in_sec), n);
                xfer_write(mnt, sub, sector + sec as u32, scratch, 1)?;
                done += n;
            }
        }
        Ok(())
    }
}

/// Write `len` bytes of `ino` at `pos` (inside allocated capacity).
#[inline(never)]
fn write_data(mnt: *mut Mount, ino: &Inode, mut pos: u64, src: *const u8, len: usize) -> Result<usize, i32> {
    unsafe {
        let zb = (*mnt).zsize as usize;
        if zb == 0 {
            return Err(EIO);
        }
        let mut done = 0usize;
        while done < len {
            let (sub, sector, byte_off) = locate(mnt, ino, pos)?;
            let in_zone = byte_off as usize;
            let chunk = core::cmp::min(len - done, zb - in_zone);
            write_at(mnt, sub, sector, byte_off, src.add(done), chunk)?;
            done += chunk;
            pos += chunk as u64;
        }
        Ok(done)
    }
}

// --- inode creation / removal, directory mutation ---

/// Split `path` into (parent inode, parent blockinfo, final name).
#[inline(never)]
fn split_parent(
    mnt: *mut Mount,
    path: *const u8,
) -> Result<(Inode, BlockInfo, [u8; 256], usize), i32> {
    unsafe {
        let mut pb = [0u8; 512];
        let mut plen = 0usize;
        let mut p = path;
        while *p != 0 && plen < 510 {
            pb[plen] = *p;
            plen += 1;
            p = p.add(1);
        }
        // strip trailing slashes
        while plen > 0 && pb[plen - 1] == b'/' {
            plen -= 1;
        }
        if plen == 0 {
            return Err(ENOENT);
        }
        pb[plen] = 0;
        // last component
        let mut slash = plen;
        while slash > 0 && pb[slash - 1] != b'/' {
            slash -= 1;
        }
        let name_start = slash;
        let mut name_len = plen - name_start;
        if name_len == 0 || name_len > 255 {
            return Err(EINVAL);
        }
        if (name_len == 1 && pb[name_start] == b'.')
            || (name_len == 2 && pb[name_start] == b'.' && pb[name_start + 1] == b'.')
        {
            return Err(EINVAL);
        }
        let mut name = [0u8; 256];
        core::ptr::copy_nonoverlapping(pb.as_ptr().add(name_start), name.as_mut_ptr(), name_len);
        name[name_len] = 0;
        let (parent, parent_bi) = if slash == 0 {
            // "name" (relative to current dir) or "/name" (root)
            if plen > name_len {
                let ri = read_inode(mnt, (*mnt).root, SEGD_MAGIC)?;
                (ri, (*mnt).root)
            } else {
                let ci = read_inode(mnt, (*mnt).cur_dir, SEGD_MAGIC)?;
                (ci, (*mnt).cur_dir)
            }
        } else {
            pb[slash] = 0;
            resolve_path(mnt, pb.as_ptr())?
        };
        if parent.mode & S_IFMT != S_IFDIR {
            return Err(ENOTDIR);
        }
        let _ = &mut name_len;
        Ok((parent, parent_bi, name, name_len))
    }
}

/// `pfsInodeCreate` (`dir.c`): allocate and initialize a new inode.
/// For directories a second zone is allocated for the "." / ".."
/// dentries. Timestamps are left zero (no clock import in this port).
#[inline(never)]
fn inode_create(
    mnt: *mut Mount,
    parent: &Inode,
    mode: u16,
    uid: u16,
    gid: u16,
) -> Result<(Inode, BlockInfo), i32> {
    unsafe {
        let is_dir = mode & S_IFMT == S_IFDIR;
        let hint = parent.inode_block.number;
        let sub_hint = parent.inode_block.subpart as u32;
        let a = alloc_zones(mnt, sub_hint, hint, 1)?;
        let mut ino = INODE_EMPTY;
        ino.magic = SEGD_MAGIC;
        ino.inode_block = a;
        ino.last_segment = a;
        ino.mode = mode;
        ino.uid = uid;
        ino.gid = gid;
        ino.subpart = a.subpart as u32;
        ino.data[0] = a;
        if is_dir {
            ino.attr = 0xA0;
            ino.size = 512;
            ino.number_data = 2;
            ino.number_blocks = 2;
        } else {
            ino.number_data = 1;
            ino.number_blocks = 1;
        }
        ino.number_segdesg = 1;
        if is_dir {
            let b = alloc_zones(mnt, sub_hint, a.number.wrapping_add(1), 1)?;
            ino.data[1] = b;
            ino.number_blocks = ino.number_blocks.wrapping_add(b.count as u32);
        }
        // pfsInodeFill: ctime = now, atime/mtime = ctime.
        pfs_get_time(ino.ctime.as_mut_ptr());
        ino.atime = ino.ctime;
        ino.mtime = ino.ctime;
        write_inode(mnt, a, &ino)?;
        if is_dir {
            // pfsFillSelfAndParentDentries
            let mut buf = [0u8; 512];
            let dp = buf.as_mut_ptr();
            wd32(dp, a.number);
            *dp.add(4) = a.subpart as u8;
            *dp.add(5) = 1;
            wd16(dp.add(6), 12 | S_IFDIR);
            *dp.add(8) = b'.';
            let q = dp.add(12);
            wd32(q, parent.inode_block.number);
            *q.add(4) = parent.inode_block.subpart as u8;
            *q.add(5) = 2;
            wd16(q.add(6), 500 | S_IFDIR);
            *q.add(8) = b'.';
            *q.add(9) = b'.';
            write_data(mnt, &ino, 0, buf.as_ptr(), 512)?;
        }
        Ok((ino, a))
    }
}

/// Store a single dentry header/name at byte `pos` of `dir`.
#[inline(never)]
fn dir_write_dentry(
    mnt: *mut Mount,
    dir: &Inode,
    pos: u64,
    inode: u32,
    sub: u8,
    plen: u8,
    alen: u16,
    name: *const u8,
) -> Result<(), i32> {
    unsafe {
        let mut buf = [0u8; 264];
        let bp = buf.as_mut_ptr();
        wd32(bp, inode);
        *bp.add(4) = sub;
        *bp.add(5) = plen;
        wd16(bp.add(6), alen);
        let n = plen as usize;
        if n > 0 {
            core::ptr::copy_nonoverlapping(name, bp.add(8), n);
        }
        write_data(mnt, dir, pos, buf.as_ptr(), 8 + n)?;
        Ok(())
    }
}

/// Rewrite only the aLen word of the dentry at `pos`.
#[inline(never)]
fn dir_write_alen(mnt: *mut Mount, dir: &Inode, pos: u64, alen: u16) -> Result<(), i32> {
    let b = alen.to_le_bytes();
    write_data(mnt, dir, pos + 6, b.as_ptr(), 2).map(|_| ())
}

/// Find a dentry by name (option 0) or one with room for a
/// `new_len`-byte dentry (`pfsGetDentry` option 1).
#[inline(never)]
fn dir_find(
    mnt: *mut Mount,
    dir: &Inode,
    name: *const u8,
    name_len: usize,
    want_space: bool,
    new_len: u32,
) -> Result<(u64, Dentry), i32> {
    unsafe {
        let mut pos = 0u64;
        let mut de = Dentry {
            inode: 0,
            sub: 0,
            plen: 0,
            alen: 0,
            mode_bits: 0,
            name: [0; 256],
        };
        while pos < dir.size {
            if !read_dentry(mnt, dir, pos, &mut de)? {
                break;
            }
            if de.alen & 3 != 0 {
                return Err(EIO);
            }
            let dentry_len = ((de.plen as u32 + 8 + 3) & 0x1FC) as u32;
            let ok = if !want_space {
                if de.plen as usize == name_len && name_len > 0 {
                    let mut eq = true;
                    let mut k = 0usize;
                    while k < name_len {
                        if *de.name.as_ptr().add(k) != *name.add(k) {
                            eq = false;
                            break;
                        }
                        k += 1;
                    }
                    eq
                } else {
                    false
                }
            } else if de.inode != 0 || de.alen < new_len {
                de.alen >= dentry_len && de.alen - dentry_len >= new_len
            } else {
                true
            };
            if ok {
                return Ok((pos, de));
            }
            pos += de.alen as u64;
        }
        Err(ENOENT)
    }
}

/// `pfsDirAddEntry` (`dir.c`): insert a dentry, growing the directory
/// by one sector when there is no room.
#[inline(never)]
fn dir_add_entry(
    mnt: *mut Mount,
    dir: *mut Inode,
    dir_bi: BlockInfo,
    name: *const u8,
    name_len: usize,
    bi: BlockInfo,
    mode: u16,
) -> Result<(), i32> {
    unsafe {
        let new_len = ((name_len as u32 + 8 + 3) & !3) as u32;
        match dir_find(mnt, &*dir, name, name_len, true, new_len) {
            Ok((pos, de)) => {
                let mut len = de.alen;
                if de.plen != 0 {
                    len -= ((de.plen as u32 + 11) & 0x1FC) as u32;
                }
                let prev_alen = de.alen - len;
                dir_write_alen(mnt, &*dir, pos, (de.mode_bits) | prev_alen as u16)?;
                let ins = pos + prev_alen as u64;
                dir_write_dentry(mnt, &*dir, ins, bi.number, bi.subpart as u8, name_len as u8, len as u16 | mode, name)?;
            }
            Err(ENOENT) => {
                let pos = (*dir).size;
                file_extend(mnt, dir, pos + 512)?;
                dir_write_dentry(mnt, &*dir, pos, bi.number, bi.subpart as u8, name_len as u8, 512 | mode, name)?;
                (*dir).size = pos + 512;
            }
            Err(e) => return Err(e),
        }
        // pfsInodeSetTimeParent: touch the directory.
        set_inode_time(&mut *dir);
        write_inode(mnt, dir_bi, &*dir)
    }
}

/// `pfsDirRemoveEntry` (`dir.c`): merge the removed dentry into its
/// predecessor (or empty it when it is first in the sector).
#[inline(never)]
fn dir_remove_entry(
    mnt: *mut Mount,
    dir: *mut Inode,
    dir_bi: BlockInfo,
    name: *const u8,
    name_len: usize,
) -> Result<(), i32> {
    unsafe {
        let (target, _de) = dir_find(mnt, &*dir, name, name_len, false, 0)?;
        let base = target & !511u64;
        let mut pos = base;
        let mut dlast: Option<(u64, u32, u16)> = None; // (pos, aLen, mode)
        while pos < base + 512 && pos < (*dir).size {
            let mut de = Dentry {
                inode: 0,
                sub: 0,
                plen: 0,
                alen: 0,
                mode_bits: 0,
                name: [0; 256],
            };
            if !read_dentry(mnt, &*dir, pos, &mut de)? {
                break;
            }
            let a_len = de.alen;
            if pos == target {
                match dlast {
                    Some((dpos, dalen, dmode)) => {
                        dir_write_alen(mnt, &*dir, dpos, dmode | (dalen.wrapping_add(a_len) as u16))?;
                    }
                    None => {
                        let zeros = [0u8; 5];
                        write_data(mnt, &*dir, pos, zeros.as_ptr(), 5)?;
                        if pos + a_len as u64 >= (*dir).size {
                            (*dir).size -= a_len as u64;
                        }
                    }
                }
                return write_inode(mnt, dir_bi, &*dir);
            }
            dlast = Some((pos, a_len, de.mode_bits));
            pos += a_len as u64;
        }
        Err(ENOENT)
    }
}

/// Free the data zones past `keep_size` and shrink the segment list
/// (`pfsFreeZones`, walking SEGI descriptors).
#[inline(never)]
fn free_file_data(mnt: *mut Mount, ino: *mut Inode, keep_size: u64) -> Result<(), i32> {
    unsafe {
        let zb = (*mnt).zsize as u64;
        if zb == 0 {
            return Err(EIO);
        }
        let zones = ((keep_size / zb) + ((keep_size % zb != 0) as u64)) as u32;
        let limit = (*ino).number_data;
        if (*ino).number_segdesg.wrapping_add(zones) == (*ino).number_blocks {
            return Ok(());
        }
        let mut cur = *ino;
        let mut cur_bi = (*ino).inode_block;
        let mut cur_dirty = false;
        let mut nextsegdesc: u32 = 1;
        let mut b = BI_EMPTY;
        let mut i: u32 = 1;
        let mut j = zones;
        while i < limit && j != 0 {
            let idx = fix_index(i);
            if idx == 0 {
                if cur_dirty {
                    write_inode(mnt, cur_bi, &cur)?;
                    cur_dirty = false;
                }
                let nb = cur.next_segment;
                if nb.number == 0 {
                    break;
                }
                cur_bi = nb;
                cur = read_inode(mnt, nb, SEGI_MAGIC)?;
                nextsegdesc += 1;
            } else {
                let idxu = idx as usize;
                let cnt = cur.data[idxu].count as u32;
                if j < cnt {
                    cur.data[idxu].count = (cnt - j) as u16;
                    b.subpart = cur.data[idxu].subpart;
                    b.count = j as u16;
                    b.number = cur.data[idxu].number.wrapping_add(cur.data[idxu].count as u32);
                    j = 0;
                    cur_dirty = true;
                } else {
                    j -= cnt;
                }
            }
            i += 1;
        }
        (*ino).number_data = i;
        (*ino).number_blocks = zones.wrapping_add(nextsegdesc);
        (*ino).number_segdesg = nextsegdesc;
        (*ino).last_segment = cur.data[0];
        if cur_dirty {
            write_inode(mnt, cur_bi, &cur)?;
        }
        if b.number != 0 {
            bitmap_free(mnt, &b)?;
        }
        // free the remaining segments (descriptor self entries included)
        while i < limit {
            let idx = fix_index(i) as usize;
            if idx == 0 {
                let nb = cur.next_segment;
                if nb.number == 0 {
                    break;
                }
                cur_bi = nb;
                cur = read_inode(mnt, nb, SEGI_MAGIC)?;
            }
            let bi = cur.data[idx];
            if bi.count != 0 {
                bitmap_free(mnt, &bi)?;
            }
            i += 1;
        }
        Ok(())
    }
}

/// Free every zone of `ino` (including the inode zone and the SEGI
/// chain) and zero its meta block (`pfsBitmapFreeInodeBlocks`).
#[inline(never)]
fn delete_inode(mnt: *mut Mount, ino: &Inode, bi: BlockInfo) -> Result<(), i32> {
    unsafe {
        let mut cur = *ino;
        let mut cur_bi = bi;
        loop {
            let mut k: u32 = 0;
            while k < cur.number_data {
                let b = cur.data[fix_index(k) as usize];
                if b.count != 0 {
                    bitmap_free(mnt, &b)?;
                }
                k += 1;
            }
            if cur.next_segment.number == 0 {
                break;
            }
            cur_bi = cur.next_segment;
            cur = read_inode(mnt, cur_bi, SEGI_MAGIC)?;
        }
        // zero the inode block
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        core::ptr::write_bytes(buf, 0, META);
        let sector = bi.number.wrapping_mul((*mnt).zsec);
        xfer_write(mnt, bi.subpart as u32, sector, buf, 2)
    }
}

// --- mount / umount ---

/// `pfsBitmapCalcFreeZones` transliteration (read-only scan).
#[inline(never)]
fn calc_free_zones(mnt: *mut Mount, sub: u32) -> u32 {
    unsafe {
        let zones = match xfer_getsize(mnt, sub) {
            Ok(v) => v >> (*mnt).sector_scale,
            Err(_) => return 0,
        };
        let bits_per_chunk: u32 = 8192;
        let chunks = zones / bits_per_chunk;
        let rem = zones % bits_per_chunk;
        let d = inner();
        let buf = (*d).scratch.0.as_mut_ptr();
        let mut free: u32 = 0;
        let mut chunk: u32 = 0;
        loop {
            let has_more = (rem != 0 && chunk < chunks + 1) || (rem == 0 && chunk < chunks);
            if !has_more {
                break;
            }
            let nbytes = if chunk == chunks {
                (rem / 8) as usize
            } else {
                META
            };
            let meta_block = (1u32 << (*mnt).inode_scale) + chunk + if sub == 0 { 4096 } else { 0 };
            let sector = meta_block << 1;
            if xfer_read(mnt, sub, sector, buf, 2).is_ok() {
                let mut i = 0usize;
                while i < nbytes {
                    free += 8 - (*buf.add(i)).count_ones();
                    i += 1;
                }
            }
            chunk += 1;
        }
        free
    }
}

extern "C" fn pfs_mount(
    file: *mut IopFile,
    _fsname: *const u8,
    devname: *const u8,
    flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    unsafe {
        // block-device table check: alphabetic prefix must be "hdd"
        if devname.is_null() {
            return -ENXIO;
        }
        let mut dn = [0u8; 32];
        let dnp = dn.as_mut_ptr();
        let mut di = 0usize;
        let mut p = devname;
        while *p == b' ' {
            p = p.add(1);
        }
        while *p != 0 && *p != b':' && !(*p >= b'0' && *p <= b'9') && di < 31 {
            *dnp.add(di) = *p;
            di += 1;
            p = p.add(1);
        }
        let is_hdd = di == 3 && *dnp == b'h' && *dnp.add(1) == b'd' && *dnp.add(2) == b'd';
        if !is_hdd {
            return -ENXIO;
        }
        let unit = (*file).unit;
        if unit < 0 || unit as usize >= MAX_MOUNT {
            return -EMFILE;
        }
        fs_lock();
        let d = inner();
        let mnt = (*d).mounts.as_mut_ptr().add(unit as usize);
        if (*mnt).busy {
            fs_unlock();
            return -EBUSY;
        }
        let oflags = if flag & MOUNT_RDONLY != 0 { 1 } else { 3 };
        let fd = iomanX_open(devname, oflags, 0);
        if fd < 0 {
            fs_unlock();
            return fd;
        }
        mount_clear(mnt);
        (*mnt).fd = fd;
        (*mnt).flags = flag;
        // superblock at sector 8192 of sub 0 (1 sector)
        let buf = (*d).meta.0.as_mut_ptr();
        let rd = xfer_read(mnt, 0, SUPER_SECTOR, buf, 1);
        if rd.is_err() || rd32(buf) != SUPER_MAGIC || rd32(buf.add(4)) > FORMAT_VERSION {
            iomanX_close(fd);
            mount_clear(mnt);
            fs_unlock();
            return -EIO;
        }
        let zone_size = rd32(buf.add(16));
        let num_subs = rd32(buf.add(20));
        let fsck_stat = rd32(buf.add(12));
        let pow2 = zone_size != 0 && (zone_size & (zone_size - 1)) == 0;
        if !pow2 || zone_size < 2048 || zone_size > 131072 {
            iomanX_close(fd);
            mount_clear(mnt);
            fs_unlock();
            return -EIO;
        }
        // sub-count sanity (upstream: sub < superblock->num_subs)
        let attached = xfer_getsubcount(mnt).unwrap_or(0);
        if attached < num_subs {
            iomanX_close(fd);
            mount_clear(mnt);
            fs_unlock();
            return -EIO;
        }
        (*mnt).zsize = zone_size;
        (*mnt).zsec = zone_size / 512;
        (*mnt).sector_scale = get_scale(zone_size, 512);
        (*mnt).inode_scale = get_scale(zone_size, META as u32);
        (*mnt).num_subs = num_subs;
        (*mnt).fsck_stat = fsck_stat;
        (*mnt).root = parse_blockinfo(buf.add(32));
        (*mnt).log = parse_blockinfo(buf.add(24));
        (*mnt).cur_dir = (*mnt).root;
        // Do a journal restore (in case of un-clean unmount); the
        // result is ignored at mount, like upstream.
        journal_restore(mnt);
        (*mnt).zfree = 0;
        (*mnt).total_zones = 0;
        let mut sub = 0u32;
        while sub <= num_subs {
            let sz = xfer_getsize(mnt, sub).unwrap_or(0);
            (*mnt).total_zones += sz >> (*mnt).sector_scale;
            (*mnt).zfree += calc_free_zones(mnt, sub);
            sub += 1;
        }
        (*mnt).busy = true;
        fs_unlock();
        0
    }
}

extern "C" fn pfs_umount(file: *mut IopFile, _fsname: *const u8) -> i32 {
    unsafe {
        fs_lock();
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            fs_unlock();
            return -ENODEV;
        }
        // busy check: any slot on this mount?
        let d = inner();
        let mut i = 0;
        let mut busy = false;
        while i < MAX_OPEN {
            let s = (*d).slots.as_ptr().add(i);
            if (*s).used && (*s).mount_unit as i32 == (*file).unit {
                busy = true;
                break;
            }
            i += 1;
        }
        if busy {
            fs_unlock();
            return -EBUSY;
        }
        let fd = (*mnt).fd;
        mount_clear(mnt);
        iomanX_close(fd);
        fs_unlock();
        0
    }
}

// --- file slots / ops ---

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

#[inline(never)]
fn alloc_slot() -> *mut Slot {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_OPEN {
            let s = (*d).slots.as_mut_ptr().add(i);
            if !(*s).used {
                return s;
            }
            i += 1;
        }
        core::ptr::null_mut()
    }
}

#[inline(never)]
fn open_common(file: *mut IopFile, name: *const u8, flags: i32, mode: i32, is_dir: bool) -> i32 {
    unsafe {
        let unit = (*file).unit;
        let mnt = mount_at(unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        let rw = flags & 3;
        let is_write = rw == O_WRONLY || rw == O_RDWR;
        if is_write && (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let slot = alloc_slot();
        if slot.is_null() {
            fs_unlock();
            return -EMFILE;
        }
        let mut resolved = resolve_path(mnt, name);
        let mut created = false;
        if let Err(e) = resolved {
            if e == ENOENT && !is_dir && flags & O_CREAT != 0 {
                match split_parent(mnt, name) {
                    Err(e2) => {
                        fs_unlock();
                        return e2;
                    }
                    Ok((mut parent, parent_bi, mut fname, nlen)) => {
                        if !access_ok(&parent, 2) {
                            fs_unlock();
                            return -EACCES;
                        }
                        let imode = mode as u16;
                        match inode_create(mnt, &parent, imode, 0xFFFF, 0xFFFF) {
                            Err(e2) => {
                                fs_unlock();
                                return e2;
                            }
                            Ok((child, child_bi)) => {
                                match dir_add_entry(
                                    mnt,
                                    &mut parent,
                                    parent_bi,
                                    fname.as_mut_ptr(),
                                    nlen,
                                    child_bi,
                                    imode,
                                ) {
                                    Err(e2) => {
                                        let _ = delete_inode(mnt, &child, child_bi);
                                        fs_unlock();
                                        return e2;
                                    }
                                    Ok(()) => {
                                        resolved = Ok((child, child_bi));
                                        created = true;
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                fs_unlock();
                return e;
            }
        }
        let (mut ino, bi) = match resolved {
            Ok(v) => v,
            Err(e) => {
                fs_unlock();
                return e;
            }
        };
        if !created {
            if flags & O_CREAT != 0 && flags & O_EXCL != 0 {
                fs_unlock();
                return -EEXIST;
            }
            if is_dir && ino.mode & S_IFMT != S_IFDIR {
                fs_unlock();
                return -ENOTDIR;
            }
            if !is_dir && ino.mode & S_IFMT == S_IFDIR {
                fs_unlock();
                return -EISDIR;
            }
            let want = match rw {
                x if x == O_WRONLY => 2,
                x if x == O_RDWR => 6,
                _ => 4,
            };
            if !is_dir && !access_ok(&ino, want) {
                fs_unlock();
                return -EACCES;
            }
            if flags & O_TRUNC != 0 {
                if is_dir {
                    fs_unlock();
                    return -EISDIR;
                }
                if let Err(e) = free_file_data(mnt, &mut ino, 0) {
                    fs_unlock();
                    return e;
                }
                ino.size = 0;
                if let Err(e) = write_inode(mnt, bi, &ino) {
                    fs_unlock();
                    return e;
                }
            }
        }
        slot_clear(slot);
        (*slot).used = true;
        (*slot).mount_unit = unit as u8;
        (*slot).is_dir = is_dir;
        (*slot).inode = ino;
        (*slot).inode_bi = bi;
        if flags & O_APPEND != 0 {
            (*slot).pos = ino.size;
        }
        (*file).privdata = slot as *mut c_void;
        fs_unlock();
        0
    }
}

extern "C" fn pfs_open_x(file: *mut IopFile, name: *const u8, flags: i32, mode: i32) -> i32 {
    open_common(file, name, flags, mode, false)
}

extern "C" fn pfs_dopen(file: *mut IopFile, name: *const u8) -> i32 {
    open_common(file, name, 0, 0, true)
}

extern "C" fn pfs_close(file: *mut IopFile) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        // pfsFioCloseFileSlot: a write-open stamps the inode on close.
        if !(*slot).is_dir && (*file).mode & O_WRONLY != 0 {
            let mnt = mount_at((*slot).mount_unit as i32);
            if !mnt.is_null() && (*mnt).flags & MOUNT_RDONLY == 0 {
                fs_lock();
                let mut ino = (*slot).inode;
                set_inode_time(&mut ino);
                let _ = write_inode(mnt, (*slot).inode_bi, &ino);
                fs_unlock();
            }
        }
        slot_clear(slot);
        (*file).privdata = core::ptr::null_mut();
    }
    0
}

extern "C" fn pfs_read(file: *mut IopFile, buf: *mut u8, size: i32) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        if (*slot).is_dir || (*slot).inode.mode & S_IFMT == S_IFDIR {
            return -EISDIR;
        }
        if size < 0 {
            return -EINVAL;
        }
        let mnt = mount_at((*slot).mount_unit as i32);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let want = core::cmp::min(size as u64, (*slot).inode.size.saturating_sub((*slot).pos));
        let ino = (*slot).inode;
        let r = stream_read(mnt, &ino, (*slot).pos, buf, want as usize);
        fs_unlock();
        match r {
            Ok(n) => {
                (*slot).pos += n as u64;
                n as i32
            }
            Err(e) => e,
        }
    }
}

extern "C" fn pfs_write(file: *mut IopFile, buf: *const u8, size: i32) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        if (*slot).is_dir || (*slot).inode.mode & S_IFMT == S_IFDIR {
            return -EISDIR;
        }
        if size < 0 {
            return -EINVAL;
        }
        if size == 0 {
            return 0;
        }
        let mnt = mount_at((*slot).mount_unit as i32);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let mut ino = (*slot).inode;
        let pos = (*slot).pos;
        let end = pos.saturating_add(size as u64);
        let out = match file_extend(mnt, &mut ino, end) {
            Err(e) => e,
            Ok(()) => match write_data(mnt, &ino, pos, buf, size as usize) {
                Err(e) => e,
                Ok(n) => {
                    if end > ino.size {
                        ino.size = end;
                    }
                    match write_inode(mnt, (*slot).inode_bi, &ino) {
                        Err(e) => e,
                        Ok(()) => {
                            (*slot).inode = ino;
                            (*slot).pos = pos + n as u64;
                            n as i32
                        }
                    }
                }
            },
        };
        fs_unlock();
        out
    }
}

#[inline(never)]
fn seek_impl(slot: *mut Slot, offset: i64, whence: i32) -> i64 {
    unsafe {
        let size = (*slot).inode.size as i64;
        let base: i64 = match whence {
            1 => (*slot).pos as i64,
            2 => size,
            _ => 0,
        };
        let target = base.saturating_add(offset);
        let pos = if target < 0 {
            0
        } else if target > size {
            size
        } else {
            target
        };
        (*slot).pos = pos as u64;
        pos
    }
}

extern "C" fn pfs_lseek(file: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        fs_lock();
        let r = seek_impl(slot, offset as i64, whence);
        fs_unlock();
        r as i32
    }
}

extern "C" fn pfs_lseek64(file: *mut IopFile, offset: i64, whence: i32) -> i64 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF as i64;
        }
        fs_lock();
        let r = seek_impl(slot, offset, whence);
        fs_unlock();
        r
    }
}

extern "C" fn pfs_dread(file: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    unsafe {
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        if !(*slot).is_dir {
            return -ENOTDIR;
        }
        let mnt = mount_at((*slot).mount_unit as i32);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let dir_ino = (*slot).inode;
        let mut pos = (*slot).pos;
        let mut de = Dentry {
            inode: 0,
            sub: 0,
            plen: 0,
            alen: 0,
            mode_bits: 0,
            name: [0; 256],
        };
        let mut result: Result<i32, i32> = Ok(0);
        loop {
            if pos >= dir_ino.size {
                break;
            }
            match read_dentry(mnt, &dir_ino, pos, &mut de) {
                Ok(false) => break,
                Ok(true) => {
                    let adv = de.alen as u64;
                    if de.plen == 0 {
                        if adv == 0 {
                            break;
                        }
                        pos += adv;
                        continue;
                    }
                    let bi = BlockInfo {
                        number: de.inode,
                        subpart: de.sub as u16,
                        count: 0,
                    };
                    match read_inode(mnt, bi, SEGD_MAGIC) {
                        Ok(tino) => {
                            let dent = &mut *buf;
                            dent.name = [0; 256];
                            let nl = core::cmp::min(de.plen as usize, 255);
                            core::ptr::copy_nonoverlapping(de.name.as_ptr(), dent.name.as_mut_ptr(), nl);
                            fill_stat(&tino, core::ptr::addr_of_mut!(dent.stat));
                            dent.privdata = core::ptr::null_mut();
                            (*slot).pos = pos + adv;
                            result = Ok(nl as i32);
                        }
                        Err(e) => result = Err(e),
                    }
                    break;
                }
                Err(e) => {
                    result = Err(e);
                    break;
                }
            }
        }
        fs_unlock();
        match result {
            Ok(v) => v,
            Err(e) => e,
        }
    }
}

extern "C" fn pfs_getstat(file: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let r = resolve_path_nf(mnt, name);
        let out = match r {
            Ok((ino, _bi)) => {
                fill_stat(&ino, stat);
                0
            }
            Err(e) => e,
        };
        fs_unlock();
        out
    }
}

extern "C" fn pfs_chdir(file: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let r = resolve_path_nf(mnt, name);
        let out = match r {
            Ok((ino, bi)) => {
                if ino.mode & S_IFMT == S_IFDIR {
                    (*mnt).cur_dir = bi;
                    0
                } else {
                    -ENOTDIR
                }
            }
            Err(e) => e,
        };
        fs_unlock();
        out
    }
}

extern "C" fn pfs_readlink(
    file: *mut IopFile,
    path: *const u8,
    buf: *mut u8,
    buflen: u32,
) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let r = resolve_path_nf(mnt, path);
        let out = match r {
            Ok((ino, _bi)) => {
                if ino.mode & S_IFMT == S_IFLNK {
                    let n = core::cmp::min(ino.link_len, buflen as usize);
                    core::ptr::copy_nonoverlapping(ino.link.as_ptr(), buf, n);
                    n as i32
                } else {
                    -EINVAL
                }
            }
            Err(e) => e,
        };
        fs_unlock();
        out
    }
}

extern "C" fn pfs_devctl(
    file: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        match cmd {
            PDIOC_ZONESZ => (*mnt).zsize as i32,
            PDIOC_ZONEFREE => (*mnt).zfree as i32,
            PDIOC_GETFSCKSTAT => (*mnt).fsck_stat as i32,
            PDIOC_CLOSEALL => {
                let d = inner();
                fs_lock();
                let mut i = 0;
                while i < MAX_OPEN {
                    let s = (*d).slots.as_mut_ptr().add(i);
                    if (*s).used && (*s).mount_unit as i32 == (*file).unit {
                        slot_clear(s);
                    }
                    i += 1;
                }
                fs_unlock();
                0
            }
            PDIOC_CLRFSCKSTAT => {
                let d = inner();
                let buf = (*d).meta.0.as_mut_ptr();
                if xfer_read(mnt, 0, SUPER_SECTOR, buf, 1).is_err() {
                    -EIO
                } else {
                    let stat = rd32(buf.add(12)) & !FSCK_STAT_ERRORS_FIXED;
                    wd32(buf.add(12), stat);
                    if xfer_write(mnt, 0, SUPER_SECTOR, buf, 1).is_err() {
                        -EIO
                    } else {
                        (*mnt).fsck_stat = stat;
                        0
                    }
                }
            }
            PDIOC_SHOWBITMAP => -EPERM,
            _ => -EINVAL,
        }
    }
}

/// Attribute block (meta block right after the inode's zone
/// start meta block), read-only LOOKUP/READ transliteration.
#[inline(never)]
fn attr_block(mnt: *mut Mount, ino_bi: BlockInfo, buf: *mut u8) -> Result<(), i32> {
    unsafe {
        // inode meta block index is ino_bi.number << inode_scale;
        // attr block is the next meta block.
        let meta = (ino_bi.number << (*mnt).inode_scale) + 1;
        let sector = meta << 1;
        xfer_read(mnt, ino_bi.subpart as u32, sector, buf, 2)
    }
}

/// Write the attribute block back (meta block after the inode's zone start).
#[inline(never)]
fn attr_block_write(mnt: *mut Mount, ino_bi: BlockInfo, buf: *const u8) -> Result<(), i32> {
    unsafe {
        let meta = (ino_bi.number << (*mnt).inode_scale) + 1;
        let sector = meta << 1;
        xfer_write(mnt, ino_bi.subpart as u32, sector, buf, 2)
    }
}

// `getAentry` search modes.
const AENTRY_LOOKUP: u32 = 1;
const AENTRY_ADD: u32 = 2;
const AENTRY_DELETE: u32 = 3;

/// `getAentry` (`pfs_fioctl.c`): find an attribute entry by key (lookup /
/// delete) or one with room for `value` (add).
#[inline(never)]
unsafe fn aentry_find(buf: *mut u8, key: *const u8, value: *const u8, mode: u32) -> *mut u8 {
    let klen = c_strlen(key);
    let fullsize: usize = if value.is_null() {
        0
    } else {
        (klen + c_strlen(value) + 7) & !3
    };
    let end = buf.add(1024);
    let mut e = buf;
    let mut last: *mut u8 = core::ptr::null_mut();
    while e < end {
        let k = *e as usize;
        let v = *e.add(1) as usize;
        let al = rd16(e.add(2)) as usize;
        if al < ((k + v + 7) & !3) {
            return core::ptr::null_mut();
        }
        match mode {
            AENTRY_LOOKUP => {
                if k == klen && c_memcmp(e.add(4), key, klen) {
                    return e;
                }
            }
            AENTRY_ADD => {
                if k == 0 && al >= fullsize {
                    return e;
                }
                if al - ((k + v + 7) & !3) >= fullsize {
                    return e;
                }
            }
            _ => {
                if k == klen && c_memcmp(e.add(4), key, klen) {
                    if !last.is_null() {
                        let la = rd16(last.add(2)) as usize;
                        wd16(last.add(2), (la + al) as u16);
                        return e;
                    }
                    *e = 0;
                    *e.add(1) = 0;
                    return e;
                }
                last = e;
            }
        }
        if al == 0 {
            break;
        }
        e = e.add(al);
    }
    core::ptr::null_mut()
}

/// `ioctl2AttrAdd` (`pfs_fioctl.c`).
#[inline(never)]
fn attr_add(mnt: *mut Mount, ino_bi: BlockInfo, key: *const u8, value: *const u8) -> i32 {
    unsafe {
        let klen = c_strlen(key);
        let vlen = c_strlen(value);
        if klen >= 256 || vlen >= 256 || klen == 0 || vlen == 0 {
            return -EINVAL;
        }
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        if attr_block(mnt, ino_bi, buf).is_err() {
            return -EIO;
        }
        if !aentry_find(buf, key, core::ptr::null(), AENTRY_LOOKUP).is_null() {
            return -EEXIST;
        }
        let e = aentry_find(buf, key, value, AENTRY_ADD);
        if e.is_null() {
            return -ENOSPC;
        }
        let al = rd16(e.add(2)) as usize;
        let tmp = if *e == 0 {
            al
        } else {
            let k = *e as usize;
            let v = *e.add(1) as usize;
            al - ((k + (v + 7)) & 0x3FC)
        };
        wd16(e.add(2), (al - tmp) as u16);
        let ne = e.add(al - tmp);
        *ne = klen as u8;
        *ne.add(1) = vlen as u8;
        wd16(ne.add(2), tmp as u16);
        core::ptr::copy_nonoverlapping(key, ne.add(4), klen);
        core::ptr::copy_nonoverlapping(value, ne.add(4 + klen), vlen);
        match attr_block_write(mnt, ino_bi, buf) {
            Ok(()) => 0,
            Err(e) => e,
        }
    }
}

/// `ioctl2AttrDelete` (`pfs_fioctl.c`).
#[inline(never)]
fn attr_delete(mnt: *mut Mount, ino_bi: BlockInfo, key: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let buf = (*d).meta.0.as_mut_ptr();
        if attr_block(mnt, ino_bi, buf).is_err() {
            return -EIO;
        }
        if aentry_find(buf, key, core::ptr::null(), AENTRY_DELETE).is_null() {
            return -ENOENT;
        }
        match attr_block_write(mnt, ino_bi, buf) {
            Ok(()) => 0,
            Err(e) => e,
        }
    }
}

extern "C" fn pfs_ioctl2(
    file: *mut IopFile,
    cmd: i32,
    argp: *mut c_void,
    _arglen: u32,
    bufp: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        if (*file).mode & 0x0008 != 0 && cmd == PIOCATTRREAD {
            return -EISDIR;
        }
        if (*file).mode & O_WRONLY == 0
            && !(cmd == PIOCATTRLOOKUP || cmd == PIOCATTRREAD || cmd == PIOCINVINODE)
        {
            return -EACCES;
        }
        let slot = slot_of(file);
        if slot.is_null() {
            return -EBADF;
        }
        let mnt = mount_at((*slot).mount_unit as i32);
        if mnt.is_null() {
            return -ENODEV;
        }
        fs_lock();
        let d = inner();
        let abuf = (*d).meta.0.as_mut_ptr();
        let out = match cmd {
            PIOCATTRLOOKUP => {
                if argp.is_null() || bufp.is_null() {
                    -EINVAL
                } else if attr_block(mnt, (*slot).inode_bi, abuf).is_err() {
                    -EIO
                } else {
                    // walk chain for key (argp = NUL-terminated key)
                    let key = argp as *const u8;
                    let mut klen = 0usize;
                    while *key.add(klen) != 0 && klen < 256 {
                        klen += 1;
                    }
                    let mut off = 0usize;
                    let mut found: i32 = -ENOENT;
                    while off + 4 <= META {
                        let e = abuf.add(off);
                        let ek = *e as usize;
                        let ev = *e.add(1) as usize;
                        let ea = rd16(e.add(2)) as usize;
                        if ea == 0 {
                            break;
                        }
                        if ek == klen && ek > 0 {
                            let mut eq = true;
                            let mut k = 0;
                            while k < klen {
                                if *e.add(4 + k) != *key.add(k) {
                                    eq = false;
                                    break;
                                }
                                k += 1;
                            }
                            if eq {
                                core::ptr::copy_nonoverlapping(
                                    e.add(4 + ek),
                                    bufp as *mut u8,
                                    ev,
                                );
                                *(bufp as *mut u8).add(ev) = 0;
                                found = ev as i32;
                                break;
                            }
                        }
                        off += ea;
                    }
                    found
                }
            }
            PIOCATTRREAD => {
                if bufp.is_null() {
                    -EINVAL
                } else if attr_block(mnt, (*slot).inode_bi, abuf).is_err() {
                    -EIO
                } else {
                    let mut off = (*slot).aentry_off as usize;
                    let mut ret = 0i32;
                    loop {
                        if off >= META {
                            ret = 0;
                            break;
                        }
                        let e = abuf.add(off);
                        let ek = *e as usize;
                        let ev = *e.add(1) as usize;
                        let ea = rd16(e.add(2)) as usize;
                        let keyp = bufp as *mut u8;
                        let valp = keyp.add(256);
                        let kc = core::cmp::min(ek, 255);
                        core::ptr::copy_nonoverlapping(e.add(4), keyp, kc);
                        *keyp.add(kc) = 0;
                        let vc = core::cmp::min(ev, 255);
                        core::ptr::copy_nonoverlapping(e.add(4 + ek), valp, vc);
                        *valp.add(vc) = 0;
                        off += ea;
                        ret = ek as i32;
                        if ek != 0 || ea == 0 {
                            break;
                        }
                    }
                    (*slot).aentry_off = off as u32;
                    ret
                }
            }
            PIOCALLOC => {
                if argp.is_null() {
                    -EINVAL
                } else {
                    let msize = *(argp as *const i32);
                    let zs = (*mnt).zsize as i32;
                    let val = if msize <= 0 || zs <= 0 {
                        0
                    } else {
                        // zs > 0 here: no div-by-zero panic path
                        (((msize - 1 + zs) & (-zs)) / zs) as u32
                    };
                    let mut ino = (*slot).inode;
                    match extend_zones(mnt, &mut ino, val) {
                        Err(e) => e,
                        Ok(()) => match write_inode(mnt, (*slot).inode_bi, &ino) {
                            Err(e) => e,
                            Ok(()) => {
                                (*slot).inode = ino;
                                0
                            }
                        },
                    }
                }
            }
            PIOCFREE => {
                let mut ino = (*slot).inode;
                let size = ino.size;
                match free_file_data(mnt, &mut ino, size) {
                    Err(e) => e,
                    Ok(()) => match write_inode(mnt, (*slot).inode_bi, &ino) {
                        Err(e) => e,
                        Ok(()) => {
                            (*slot).inode = ino;
                            0
                        }
                    },
                }
            }
            PIOCATTRADD => {
                if argp.is_null() {
                    -EINVAL
                } else {
                    let ap = argp as *const u8;
                    attr_add(mnt, (*slot).inode_bi, ap, ap.add(256))
                }
            }
            PIOCATTRDEL => {
                if argp.is_null() {
                    -EINVAL
                } else {
                    attr_delete(mnt, (*slot).inode_bi, argp as *const u8)
                }
            }
            // PIOCINVINODE (PFS_IOCTL2_INC_CHECKSUM, OSD/XOSD only):
            // bump the inode checksum (deliberately invalidating it)
            // and write the block back.
            #[cfg(feature = "osd")]
            PIOCINVINODE => {
                let bi = (*slot).inode_bi;
                let sector = (bi.number as u64) * ((*mnt).zsec as u64);
                if sector > u32::MAX as u64 {
                    -EIO
                } else {
                    let p = (*d).meta.0.as_mut_ptr();
                    match xfer_read(mnt, bi.subpart as u32, sector as u32, p, 2) {
                        Err(e) => e,
                        Ok(()) => {
                            wd32(p, rd32(p).wrapping_add(1));
                            match xfer_write(mnt, bi.subpart as u32, sector as u32, p, 2) {
                                Ok(()) => 0,
                                Err(e) => e,
                            }
                        }
                    }
                }
            }
            _ => -EINVAL,
        };
        fs_unlock();
        out
    }
}

// --- rename / chstat / symlink ---

/// Is any open slot using the inode at `bi`? (upstream `clink->nused`
/// reference counts).
#[inline(never)]
fn inode_slot_busy(bi: BlockInfo) -> bool {
    unsafe {
        let d = inner();
        let mut i = 0usize;
        while i < MAX_OPEN {
            let sl = (*d).slots.as_ptr().add(i);
            if (*sl).used && (*sl).inode_bi.number == bi.number && (*sl).inode_bi.subpart == bi.subpart {
                return true;
            }
            i += 1;
        }
        false
    }
}

/// Parent blockinfo from a directory's ".." dentry.
#[inline(never)]
fn dir_parent(mnt: *mut Mount, bi: BlockInfo) -> Result<BlockInfo, i32> {
    unsafe {
        let ino = read_inode(mnt, bi, SEGD_MAGIC)?;
        let mut hdr = [0u8; 8];
        if stream_read(mnt, &ino, 12, hdr.as_mut_ptr(), 8)? != 8 {
            return Err(EIO);
        }
        Ok(BlockInfo {
            number: rd32(hdr.as_ptr()),
            subpart: hdr[4] as u16,
            count: 1,
        })
    }
}

/// Is `target` an ancestor of `start` (or `start` itself)? Used to refuse
/// moving a directory into itself during rename.
#[inline(never)]
fn is_ancestor(mnt: *mut Mount, start: BlockInfo, target: BlockInfo) -> bool {
    unsafe {
        let mut bi = start;
        let mut guard = 0u32;
        loop {
            if bi.number == target.number && bi.subpart == target.subpart {
                return true;
            }
            if bi.number == (*mnt).root.number && bi.subpart == (*mnt).root.subpart {
                return false;
            }
            bi = match dir_parent(mnt, bi) {
                Ok(v) => v,
                Err(_) => return false,
            };
            guard += 1;
            if guard > 1000 {
                return false;
            }
        }
    }
}

/// `pfsFioRename` (`pfs_fio.c`).
#[inline(never)]
fn rename_impl(mnt: *mut Mount, old: *const u8, new_: *const u8) -> i32 {
    unsafe {
        let (mut pold, pold_bi, mut n1, l1) = match split_parent(mnt, old) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let (iold, iold_bi) = match resolve_path_nf(mnt, old) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let (mut pnew, pnew_bi, mut n2, l2) = match split_parent(mnt, new_) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let inew = resolve_path_nf(mnt, new_).ok();
        let f = iold.mode & S_IFMT == S_IFDIR;
        let same = pold_bi.number == pnew_bi.number && pold_bi.subpart == pnew_bi.subpart;
        if let Some((inew_ino, inew_bi)) = inew {
            if f {
                if inew_ino.mode & S_IFMT != S_IFDIR {
                    return -ENOTDIR;
                }
                match dir_is_empty(mnt, &inew_ino) {
                    Err(e) => return e,
                    Ok(false) => return -ENOTEMPTY,
                    Ok(true) => {}
                }
            } else if inew_ino.mode & S_IFMT == S_IFDIR {
                return -EISDIR;
            }
            if inew_bi.number == iold_bi.number && inew_bi.subpart == iold_bi.subpart {
                return 0;
            }
            if inode_slot_busy(inew_bi) {
                return -EBUSY;
            }
        }
        if f && !same && is_ancestor(mnt, pnew_bi, iold_bi) {
            return -EINVAL;
        }
        if !access_ok(&pold, 3) || !access_ok(&pnew, 3) {
            return -EACCES;
        }
        if inew.is_some() {
            if let Err(e) = dir_remove_entry(mnt, &mut pnew, pnew_bi, n2.as_ptr(), l2) {
                return e;
            }
        }
        if !same {
            set_inode_time(&mut pold);
        }
        if let Err(e) = dir_remove_entry(mnt, &mut pold, pold_bi, n1.as_ptr(), l1) {
            return e;
        }
        if let Err(e) = dir_add_entry(mnt, &mut pnew, pnew_bi, n2.as_ptr(), l2, iold_bi, iold.mode) {
            return e;
        }
        if f && !same {
            let mut patch = [0u8; 5];
            wd32(patch.as_mut_ptr(), pnew_bi.number);
            patch[4] = pnew_bi.subpart as u8;
            if let Err(e) = write_data(mnt, &iold, 12, patch.as_ptr(), 5) {
                return e;
            }
        }
        if let Some((inew_ino, inew_bi)) = inew {
            if let Err(e) = delete_inode(mnt, &inew_ino, inew_bi) {
                return e;
            }
        }
        let _ = &mut n1;
        let _ = &mut n2;
        0
    }
}

extern "C" fn pfs_rename(file: *mut IopFile, old: *const u8, new_: *const u8) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        if (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let rv = rename_impl(mnt, old, new_);
        fs_unlock();
        rv
    }
}

/// `pfsFioChstat` (`pfs_fio.c`).
extern "C" fn pfs_chstat(file: *mut IopFile, name: *const u8, stat: *mut IoxStat, mask: u32) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        if (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let mut rv = 0;
        match resolve_path_nf(mnt, name) {
            Err(e) => rv = e,
            Ok((mut ino, bi)) => {
                if !access_ok(&ino, 2) {
                    rv = -EACCES;
                } else {
                    let st = &*stat;
                    if mask & FIO_CST_MODE != 0 && ino.mode & S_IFMT != S_IFLNK {
                        ino.mode = (ino.mode & S_IFMT) | (st.mode as u16 & 0xFFF);
                    }
                    if mask & FIO_CST_ATTR != 0 {
                        ino.attr = (ino.attr & 0xA0) | (st.attr as u16 & 0xFF5F);
                    }
                    if mask & FIO_CST_SIZE != 0 {
                        rv = -EACCES;
                    }
                    if mask & FIO_CST_CT != 0 {
                        ino.ctime = st.ctime;
                    }
                    if mask & FIO_CST_AT != 0 {
                        ino.atime = st.atime;
                    }
                    if mask & FIO_CST_MT != 0 {
                        ino.mtime = st.mtime;
                    }
                    if rv == 0 {
                        if let Err(e) = write_inode(mnt, bi, &ino) {
                            rv = e;
                        }
                    }
                }
            }
        }
        fs_unlock();
        rv
    }
}

/// `pfsFioSymlink` (`pfs_fio.c`): create a symlink whose target is
/// stored like upstream in `data[1]`.
extern "C" fn pfs_symlink(file: *mut IopFile, old: *const u8, new_: *const u8) -> i32 {
    unsafe {
        if old.is_null() || new_.is_null() {
            return -ENOENT;
        }
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        if (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let mut rv = 0;
        match resolve_path_nf(mnt, new_) {
            Ok(_) => rv = -EEXIST,
            Err(e) if e != ENOENT => rv = e,
            Err(_) => match split_parent(mnt, new_) {
                Err(e) => rv = e,
                Ok((mut parent, parent_bi, mut fname, nlen)) => {
                    let smode = S_IFLNK | 0x1FF;
                    match inode_create(mnt, &parent, smode, 0xFFFF, 0xFFFF) {
                        Err(e) => rv = e,
                        Ok((mut child, child_bi)) => {
                            let mut tl = 0usize;
                            while tl < 255 && *old.add(tl) != 0 {
                                child.link[tl] = *old.add(tl);
                                tl += 1;
                            }
                            child.link[tl] = 0;
                            child.link_len = tl;
                            let w = write_inode(mnt, child_bi, &child);
                            match w {
                                Err(e) => {
                                    let _ = delete_inode(mnt, &child, child_bi);
                                    rv = e;
                                }
                                Ok(()) => match dir_add_entry(
                                    mnt,
                                    &mut parent,
                                    parent_bi,
                                    fname.as_mut_ptr(),
                                    nlen,
                                    child_bi,
                                    smode,
                                ) {
                                    Err(e) => {
                                        let _ = delete_inode(mnt, &child, child_bi);
                                        rv = e;
                                    }
                                    Ok(()) => rv = 0,
                                },
                            }
                        }
                    }
                }
            },
        }
        fs_unlock();
        rv
    }
}

// --- format (pfsFormat / pfsFormatSub) ---

/// `pfsGetBitmapSizeSectors` (`super.c`).
#[inline(never)]
fn bitmap_size_sectors(zone_scale: u32, part_size: u32) -> u32 {
    let mut zones = part_size / (1 << zone_scale);
    let mut w = zones & 7;
    zones = zones / 8 + w;
    w = zones & 511;
    zones / 512 + w
}

/// `pfsGetBitmapSizeBlocks` (`super.c`).
#[inline(never)]
fn bitmap_size_blocks(scale: u32, mainsize: u32) -> u32 {
    let a = bitmap_size_sectors(scale, mainsize);
    a / (1 << scale) + (((a % (1 << scale)) > 0) as u32)
}

/// `pfsFormatSub` (`superWrite.c`): fill one partition's bitmap with the
/// fragment pattern and mark the reserved zones.
#[inline(never)]
fn format_sub(mnt: *mut Mount, sub: u32, mut reserved: u32, scale: u32, fragment: u32) -> Result<(), i32> {
    unsafe {
        let size = xfer_getsize(mnt, sub)?;
        let mut sector: u32 = 1 << scale;
        let mut count = bitmap_size_sectors(scale, size);
        if reserved >= 2 {
            sector += 0x2000;
        }
        reserved += bitmap_size_blocks(scale, size);
        let mut cache = [0u32; 128];
        let mut first: u32 = 0;
        while count > 0 {
            count -= 1;
            let mut j = 0usize;
            while j < 128 {
                cache[j] = fragment;
                j += 1;
            }
            let mut z = first;
            while z < reserved && z < first + 4096 {
                cache[((z - first) >> 5) as usize] |= 1 << (z & 0x1F);
                z += 1;
            }
            xfer_write(mnt, sub, sector, cache.as_ptr() as *const u8, 1)?;
            sector += 1;
            first += 4096;
        }
        Ok(())
    }
}

/// `pfsFormat` (`superWrite.c`): superblock + journal + root dir/inode +
/// per-partition bitmaps.
#[inline(never)]
fn format_impl(mnt: *mut Mount, zonesize: i32, fragment: u32) -> i32 {
    unsafe {
        let d = inner();
        let zs = zonesize as u32;
        if zs < 2048 || zs > 131072 || zs & (zs - 1) != 0 {
            return -EINVAL;
        }
        let scale = get_scale(zs, 512);
        let iscale = get_scale(zs, META as u32);
        (*mnt).zsize = zs;
        (*mnt).zsec = zs >> 9;
        (*mnt).sector_scale = scale;
        (*mnt).inode_scale = iscale;
        let subnumber = match xfer_getsubcount(mnt) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let mainsize = match xfer_getsize(mnt, 0) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let sb = (*d).meta.0.as_mut_ptr();
        core::ptr::write_bytes(sb, 0, META);
        wd32(sb, SUPER_MAGIC);
        wd32(sb.add(4), FORMAT_VERSION);
        wd32(sb.add(8), (1 << 8) | 2); // PFS_MAJOR << 8 | PFS_MINOR
        wd32(sb.add(16), zs);
        wd32(sb.add(20), subnumber);
        let bitmap_blocks = bitmap_size_blocks(scale, mainsize);
        let log_number = bitmap_blocks + (0x2000 >> scale) + 1;
        let log_count = {
            let v = 0x20000 / zs;
            if v != 0 {
                v
            } else {
                1
            }
        };
        write_blockinfo(
            sb.add(24),
            &BlockInfo {
                number: log_number,
                subpart: 0,
                count: log_count as u16,
            },
        );
        let root_number = log_number + log_count;
        write_blockinfo(
            sb.add(32),
            &BlockInfo {
                number: root_number,
                subpart: 0,
                count: 1,
            },
        );
        // superblock + backup (before the meta buffer is reused)
        if let Err(e) = xfer_write(mnt, 0, SUPER_SECTOR, sb, 1) {
            return e;
        }
        if let Err(e) = xfer_write(mnt, 0, SUPER_SECTOR + 1, sb, 1) {
            return e;
        }
        // journal reset
        let jbuf = (*d).scratch.0.as_mut_ptr();
        core::ptr::write_bytes(jbuf, 0, 1024);
        wd32(jbuf, JOURNAL_MAGIC);
        if let Err(e) = xfer_write(mnt, 0, log_number << scale, jbuf, 2) {
            return e;
        }
        // root directory dentries ("." self, ".." self)
        core::ptr::write_bytes(jbuf, 0, 512);
        wd32(jbuf, root_number);
        *jbuf.add(5) = 1;
        wd16(jbuf.add(6), 12 | S_IFDIR);
        *jbuf.add(8) = b'.';
        let q = jbuf.add(12);
        wd32(q, root_number);
        *q.add(5) = 2;
        wd16(q.add(6), 500 | S_IFDIR);
        *q.add(8) = b'.';
        *q.add(9) = b'.';
        if let Err(e) = xfer_write(mnt, 0, (root_number + 1) << scale, jbuf, 1) {
            return e;
        }
        // root inode
        let mut root = INODE_EMPTY;
        root.magic = SEGD_MAGIC;
        root.inode_block = BlockInfo {
            number: root_number,
            subpart: 0,
            count: 1,
        };
        root.last_segment = root.inode_block;
        root.mode = 0x11FF;
        root.attr = 0xA0;
        root.size = 512;
        root.number_data = 2;
        root.number_blocks = 2;
        root.number_segdesg = 1;
        root.data[0] = root.inode_block;
        root.data[1] = BlockInfo {
            number: root_number + 1,
            subpart: 0,
            count: 1,
        };
        if let Err(e) = write_inode(mnt, root.inode_block, &root) {
            return e;
        }
        // bitmaps
        let mut i = 0u32;
        while i <= subnumber {
            let reserved = if i != 0 {
                1
            } else {
                (0x2000 >> scale) + log_count + 3
            };
            if let Err(e) = format_sub(mnt, i, reserved, scale, fragment) {
                return e;
            }
            i += 1;
        }
        0
    }
}

// --- iomanX wrappers / stubs ---

extern "C" fn pfs_ret0_dev(_dev: *mut IopDevice) -> i32 {
    0
}
/// Upstream plain `ioctl` returns -1 literally.
extern "C" fn pfs_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -1
}
/// Is there any dentry other than "." / ".." in `dir`
/// (`pfsCheckDirForFiles`)? Returns true when the dir is empty.
#[inline(never)]
fn dir_is_empty(mnt: *mut Mount, dir: &Inode) -> Result<bool, i32> {
    unsafe {
        let mut pos = 0u64;
        let mut de = Dentry {
            inode: 0,
            sub: 0,
            plen: 0,
            alen: 0,
            mode_bits: 0,
            name: [0; 256],
        };
        while pos < dir.size {
            if !read_dentry(mnt, dir, pos, &mut de)? {
                break;
            }
            if de.plen != 0 {
                let is_dot = de.plen == 1 && de.name[0] == b'.';
                let is_dotdot = de.plen == 2 && de.name[0] == b'.' && de.name[1] == b'.';
                if !is_dot && !is_dotdot {
                    return Ok(false);
                }
            }
            pos += de.alen as u64;
        }
        Ok(true)
    }
}

/// Shared `remove`/`rmdir` body (upstream `_remove`).
#[inline(never)]
fn remove_common(file: *mut IopFile, path: *const u8, is_dir: bool) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        if (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let out = match resolve_path_nf(mnt, path) {
            Err(e) => e,
            Ok((ino, bi)) => {
                let mut rv = 0;
                if is_dir {
                    if ino.mode & S_IFMT != S_IFDIR {
                        rv = -ENOTDIR;
                    } else {
                        match dir_is_empty(mnt, &ino) {
                            Err(e) => rv = e,
                            Ok(false) => rv = -ENOTEMPTY,
                            Ok(true) => {
                                if (bi.number == (*mnt).root.number && bi.subpart == (*mnt).root.subpart)
                                    || (bi.number == (*mnt).cur_dir.number
                                        && bi.subpart == (*mnt).cur_dir.subpart)
                                {
                                    rv = -EBUSY;
                                }
                            }
                        }
                    }
                } else if ino.mode & S_IFMT == S_IFDIR {
                    rv = -EISDIR;
                }
                if rv == 0 {
                    match split_parent(mnt, path) {
                        Err(e) => rv = e,
                        Ok((mut parent, parent_bi, mut fname, nlen)) => {
                            if ino.uid != 0 && !access_ok(&ino, 2) {
                                rv = -EACCES;
                            }
                            // an open slot on the inode blocks removal
                            let d = inner();
                            let mut i = 0usize;
                            while i < MAX_OPEN {
                                let sl = (*d).slots.as_ptr().add(i);
                                if (*sl).used
                                    && (*sl).inode_bi.number == bi.number
                                    && (*sl).inode_bi.subpart == bi.subpart
                                {
                                    rv = -EBUSY;
                                    break;
                                }
                                i += 1;
                            }
                            if rv == 0 {
                                match dir_remove_entry(mnt, &mut parent, parent_bi, fname.as_mut_ptr(), nlen) {
                                    Err(e) => rv = e,
                                    Ok(()) => match delete_inode(mnt, &ino, bi) {
                                        Err(e) => rv = e,
                                        Ok(()) => rv = 0,
                                    },
                                }
                            }
                        }
                    }
                }
                rv
            }
        };
        fs_unlock();
        out
    }
}

extern "C" fn pfs_remove(file: *mut IopFile, name: *const u8) -> i32 {
    remove_common(file, name, false)
}
extern "C" fn pfs_rmdir(file: *mut IopFile, name: *const u8) -> i32 {
    remove_common(file, name, true)
}

/// `pfsFioMkdir` (`pfs_fio.c`): create a directory through the same
/// inode-create + dir-entry path as `open(O_CREAT)`.
extern "C" fn pfs_mkdir(file: *mut IopFile, path: *const u8, mode: i32) -> i32 {
    unsafe {
        let mnt = mount_at((*file).unit);
        if mnt.is_null() {
            return -ENODEV;
        }
        if (*mnt).flags & MOUNT_RDONLY != 0 {
            return -EROFS;
        }
        fs_lock();
        let mut rv = 0;
        match resolve_path_nf(mnt, path) {
            Ok(_) => rv = -EEXIST,
            Err(e) if e != ENOENT => rv = e,
            Err(_) => match split_parent(mnt, path) {
                Err(e) => rv = e,
                Ok((mut parent, parent_bi, mut fname, nlen)) => {
                    if !access_ok(&parent, 2) {
                        rv = -EACCES;
                    } else {
                        let dmode = ((mode as u16) & 0xFFF) | S_IFDIR;
                        match inode_create(mnt, &parent, dmode, 0xFFFF, 0xFFFF) {
                            Err(e) => rv = e,
                            Ok((child, child_bi)) => {
                                match dir_add_entry(
                                    mnt,
                                    &mut parent,
                                    parent_bi,
                                    fname.as_mut_ptr(),
                                    nlen,
                                    child_bi,
                                    dmode,
                                ) {
                                    Err(e) => {
                                        let _ = delete_inode(mnt, &child, child_bi);
                                        rv = e;
                                    }
                                    Ok(()) => rv = 0,
                                }
                            }
                        }
                    }
                }
            },
        }
        fs_unlock();
        rv
    }
}
extern "C" fn pfs_format_x(
    _file: *mut IopFile,
    _dev: *const u8,
    blockdev: *const u8,
    arg: *mut c_void,
    arglen: i32,
) -> i32 {
    unsafe {
        if arg.is_null() || blockdev.is_null() {
            return -EINVAL;
        }
        let a = arg as *const i32;
        let zonesize = *a;
        let fragment = if arglen == 12 && *a.add(1) == 0x2D66 {
            *a.add(2) as u32
        } else {
            0
        };
        let fd = iomanX_open(blockdev, O_RDWR, 0);
        if fd < 0 {
            return fd;
        }
        let mut mnt = MOUNT_EMPTY;
        mnt.fd = fd;
        let rv = format_impl(&mut mnt, zonesize, fragment);
        iomanX_close(fd);
        rv
    }
}
extern "C" fn pfs_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    // nothing to flush in the read-only port
    0
}

static PFS_OPS_X: IopDeviceOpsX = IopDeviceOpsX {
    init: pfs_ret0_dev,
    deinit: pfs_ret0_dev,
    format: pfs_format_x,
    open: pfs_open_x,
    close: pfs_close,
    read: pfs_read,
    write: pfs_write,
    lseek: pfs_lseek,
    ioctl: pfs_ioctl,
    remove: pfs_remove,
    mkdir: pfs_mkdir,
    rmdir: pfs_rmdir,
    dopen: pfs_dopen,
    dclose: pfs_close,
    dread: pfs_dread,
    getstat: pfs_getstat,
    chstat: pfs_chstat,
    rename: pfs_rename,
    chdir: pfs_chdir,
    sync: pfs_sync,
    mount: pfs_mount,
    umount: pfs_umount,
    lseek64: pfs_lseek64,
    devctl: pfs_devctl,
    symlink: pfs_symlink,
    readlink: pfs_readlink,
    ioctl2: pfs_ioctl2,
};

static mut PFS_DEVICE: IopDevice = IopDevice {
    name: b"pfs\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 1,
    desc: b"PFS\0".as_ptr(),
    ops: core::ptr::addr_of!(PFS_OPS_X) as *const IopDeviceOps,
};

#[inline(never)]
fn init_pfs() -> i32 {
    unsafe {
        let d = inner();
        let sp = IopSema {
            attr: 0,
            initial: 1,
            max: 1,
            option: 0,
        };
        (*d).lock_sema = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        let _ = DelDrv(b"pfs\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(PFS_DEVICE) as *const c_void) != 0 {
            return -1;
        }
    }
    0
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if init_pfs() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}
