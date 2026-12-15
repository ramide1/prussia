//! `bdm` IOP module (ps2sdk `iop/fs/bdm` port, v1.1): the Block
//! Device Manager. Block-device drivers (ATA, USB mass, ...) call
//! `bdm_connect_bd`; filesystem drivers (partition parsers here,
//! FAT in `bdmfs_fatfs`) call `bdm_connect_fs`. A worker thread
//! matches devices to filesystems, whole devices get a cached
//! mirror (`bd_cache`, libbdm), and the internal MBR/GPT
//! partition drivers expose each partition as its own block
//! device. `bd_defrag` (fragmented read/write over
//! `bd_fragment` lists, used by usbhdfsd) is included from
//! libbdm.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o bdm.irx
//! target/iop/release/prussia_iop_bdm`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateEventFlag, CreateThread, DeleteEventFlag, DeleteThread, FreeSysMemory,
    RegisterLibraryEntries, SetEventFlag, StartThread, WaitEventFlag,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{BdmCb, BlockDevice, FileSystem};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("bdm", 1, 1);

/// Max simultaneous bd/fs connections.
const MAX_CONNECTIONS: usize = 20;
/// Event bits.
const BDM_EVENT_CB_MOUNT: u32 = 0x01;
/// CB unmount bit.
const BDM_EVENT_CB_UMOUNT: u32 = 0x02;
/// Mount-attempt bit.
const BDM_EVENT_MOUNT: u32 = 0x04;
/// WEF_OR.
const WEF_OR: i32 = 1;
/// WEF_CLEAR.
const WEF_CLEAR: i32 = 0x10;

/// One mount slot (`struct bdm_mounts`).
#[repr(C)]
#[derive(Clone, Copy)]
struct Mounts {
    bd: *mut BlockDevice,
    cbd: *mut BlockDevice,
    fs: *mut FileSystem,
}

const MOUNT_EMPTY: Mounts = Mounts {
    bd: core::ptr::null_mut(),
    cbd: core::ptr::null_mut(),
    fs: core::ptr::null_mut(),
};

struct Inner {
    mount: [Mounts; MAX_CONNECTIONS],
    fs: [*mut FileSystem; MAX_CONNECTIONS],
    cb: Option<BdmCb>,
    event: i32,
    thread_id: i32,
}

static mut DATA: Inner = Inner {
    mount: [MOUNT_EMPTY; MAX_CONNECTIONS],
    fs: [core::ptr::null_mut(); MAX_CONNECTIONS],
    cb: None,
    event: -1,
    thread_id: -1,
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

// --- bd_cache (libbdm) ---

/// Cache window: 8 sectors per block.
const SECTORS_PER_BLOCK: usize = 8;
/// Cache blocks (32 * 4KiB = 128KiB).
const BLOCK_COUNT: usize = 32;
/// Weight factor (24.8 fixed point).
const BLOCK_WEIGHT_FACTOR: i32 = 256;

/// Cache private data (`struct bd_cache`).
struct BdCache {
    bd: *mut BlockDevice,
    weight: [i32; BLOCK_COUNT],
    sector: [u64; BLOCK_COUNT],
    count: [u16; BLOCK_COUNT],
    cache: [[u8; SECTORS_PER_BLOCK * 512]; BLOCK_COUNT],
}

#[inline(always)]
fn overlaps(csector: u64, ccount: u16, sector: u64, count: u16) -> bool {
    ccount != 0 && sector < csector + ccount as u64 && sector + count as u64 > csector
}
#[inline(always)]
fn contains(csector: u64, ccount: u16, sector: u64, count: u16) -> bool {
    ccount != 0 && sector >= csector && sector + count as u64 <= csector + ccount as u64
}

#[inline(never)]
fn cache_invalidate(c: *mut BdCache, sector: u64, count: u16) {
    unsafe {
        let mut i = 0;
        while i < BLOCK_COUNT {
            if overlaps((*c).sector[i], (*c).count[i], sector, count) {
                (*c).sector[i] = u64::MAX;
                (*c).count[i] = 0;
            }
            i += 1;
        }
    }
}

type BdReadFn = extern "C" fn(*mut BlockDevice, u64, *mut c_void, u16) -> i32;
type BdWriteFn = extern "C" fn(*mut BlockDevice, u64, *const c_void, u16) -> i32;
type BdFlushFn = extern "C" fn(*mut BlockDevice);
type BdStopFn = extern "C" fn(*mut BlockDevice) -> i32;

#[inline(never)]
fn bd_read_of(bd: *mut BlockDevice) -> Option<BdReadFn> {
    unsafe { (*bd).read }
}
#[inline(never)]
fn bd_write_of(bd: *mut BlockDevice) -> Option<BdWriteFn> {
    unsafe { (*bd).write }
}

extern "C" fn cache_read(bd: *mut BlockDevice, sector: u64, buffer: *mut c_void, count: u16) -> i32 {
    unsafe {
        let c = (*bd).priv_ as *mut BdCache;
        if (count as usize) >= SECTORS_PER_BLOCK {
            return match bd_read_of((*c).bd) {
                Some(f) => f((*c).bd, sector, buffer, count),
                None => -1,
            };
        }
        let mut blkidx = 0;
        while blkidx < BLOCK_COUNT {
            if contains((*c).sector[blkidx], (*c).count[blkidx], sector, count) {
                if (*c).weight[blkidx] < 0 {
                    (*c).weight[blkidx] = 0;
                }
                (*c).weight[blkidx] += count as i32 * BLOCK_WEIGHT_FACTOR;
                let offset = ((sector - (*c).sector[blkidx]) * 512) as usize;
                core::ptr::copy_nonoverlapping(
                    (*c).cache[blkidx].as_ptr().add(offset),
                    buffer as *mut u8,
                    count as usize * 512,
                );
                return count as i32;
            }
            blkidx += 1;
        }
        // evict lowest-weight block with dynamic aging
        let mut best_weight: i32 = 0x7FFF_FFFF;
        let mut best = 0usize;
        let mut i = 0;
        while i < BLOCK_COUNT {
            (*c).weight[i] -=
                (SECTORS_PER_BLOCK as i32 * BLOCK_WEIGHT_FACTOR / BLOCK_COUNT as i32)
                    + (*c).weight[i] / 32;
            if (*c).weight[i] < best_weight {
                best_weight = (*c).weight[i];
                best = i;
            }
            i += 1;
        }
        let read_fn = bd_read_of((*c).bd);
        let mut fill_count = SECTORS_PER_BLOCK as u16;
        let mut result = match read_fn {
            Some(f) => f((*c).bd, sector, (*c).cache[best].as_mut_ptr() as *mut c_void, fill_count),
            None => -1,
        };
        if result != fill_count as i32 {
            fill_count = count;
            result = match read_fn {
                Some(f) => f(
                    (*c).bd,
                    sector,
                    (*c).cache[best].as_mut_ptr() as *mut c_void,
                    fill_count,
                ),
                None => -1,
            };
            if result != fill_count as i32 {
                (*c).sector[best] = u64::MAX;
                (*c).count[best] = 0;
                return if result < 0 { result } else { -1 };
            }
        }
        (*c).sector[best] = sector;
        (*c).count[best] = fill_count;
        let offset = ((sector - (*c).sector[best]) * 512) as usize;
        (*c).weight[best] = count as i32 * BLOCK_WEIGHT_FACTOR;
        core::ptr::copy_nonoverlapping(
            (*c).cache[best].as_ptr().add(offset),
            buffer as *mut u8,
            count as usize * 512,
        );
        count as i32
    }
}

extern "C" fn cache_write(bd: *mut BlockDevice, sector: u64, buffer: *const c_void, count: u16) -> i32 {
    unsafe {
        let c = (*bd).priv_ as *mut BdCache;
        cache_invalidate(c, sector, count);
        match bd_write_of((*c).bd) {
            Some(f) => f((*c).bd, sector, buffer, count),
            None => -1,
        }
    }
}

extern "C" fn cache_flush(bd: *mut BlockDevice) {
    unsafe {
        let c = (*bd).priv_ as *mut BdCache;
        if let Some(f) = (*(*c).bd).flush {
            f((*c).bd);
        }
    }
}

extern "C" fn cache_stop(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let c = (*bd).priv_ as *mut BdCache;
        match (*(*c).bd).stop {
            Some(f) => f((*c).bd),
            None => -1,
        }
    }
}

/// `bd_cache_create` (libbdm): cached mirror of a whole device.
#[inline(never)]
fn bd_cache_create(bd: *mut BlockDevice) -> *mut BlockDevice {
    unsafe {
        let cbd = AllocSysMemory(
            1,
            core::mem::size_of::<BlockDevice>() as i32,
            core::ptr::null_mut(),
        ) as *mut BlockDevice;
        let c = AllocSysMemory(
            1,
            core::mem::size_of::<BdCache>() as i32,
            core::ptr::null_mut(),
        ) as *mut BdCache;
        if cbd.is_null() || c.is_null() {
            return core::ptr::null_mut();
        }
        (*c).bd = bd;
        let mut i = 0;
        while i < BLOCK_COUNT {
            (*c).weight[i] = 0;
            (*c).sector[i] = u64::MAX;
            (*c).count[i] = 0;
            i += 1;
        }
        (*cbd) = core::ptr::read(bd);
        (*cbd).priv_ = c as *mut c_void;
        (*cbd).read = Some(cache_read);
        (*cbd).write = Some(cache_write);
        (*cbd).flush = Some(cache_flush);
        (*cbd).stop = Some(cache_stop);
        cbd
    }
}

#[inline(never)]
fn bd_cache_destroy(cbd: *mut BlockDevice) {
    unsafe {
        if cbd.is_null() {
            return;
        }
        FreeSysMemory((*cbd).priv_);
        FreeSysMemory(cbd as *mut c_void);
    }
}

// --- bd_defrag (libbdm) ---

/// `bd_fragment_t` (usbhdfsd-common.h), packed.
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct BdFragment {
    /// Start sector.
    pub sector: u64,
    /// Sector count.
    pub count: u32,
}

#[inline(never)]
fn defrag_rw(
    bd: *mut BlockDevice,
    fragcount: u32,
    fraglist: *const BdFragment,
    sector: u64,
    mut buffer: *mut u8,
    count: u16,
    is_write: bool,
) -> i32 {
    unsafe {
        let mut sector_start = sector;
        let mut left = count;
        while left > 0 {
            let mut offset: u64 = 0;
            let mut f: *const BdFragment = core::ptr::null();
            let mut i = 0u32;
            while i < fragcount {
                let cand = fraglist.add(i as usize);
                let fcount = core::ptr::read_unaligned(core::ptr::addr_of!((*cand).count)) as u64;
                if offset <= sector_start && offset + fcount > sector_start {
                    f = cand;
                    break;
                }
                offset += fcount;
                i += 1;
            }
            if i == fragcount {
                return -1;
            }
            let fcount = core::ptr::read_unaligned(core::ptr::addr_of!((*f).count)) as u64;
            let fsector = core::ptr::read_unaligned(core::ptr::addr_of!((*f).sector));
            let mut n = left;
            if sector_start + n as u64 > offset + fcount {
                n = (offset + fcount - sector_start) as u16;
            }
            let phys = fsector + (sector_start - offset);
            let r = if is_write {
                match bd_write_of(bd) {
                    Some(wf) => wf(bd, phys, buffer as *const c_void, n),
                    None => -1,
                }
            } else {
                match bd_read_of(bd) {
                    Some(rf) => rf(bd, phys, buffer as *mut c_void, n),
                    None => -1,
                }
            };
            if r != n as i32 {
                return -1;
            }
            sector_start += n as u64;
            left -= n;
            buffer = buffer.add(n as usize * (*bd).sector_size as usize);
        }
        count as i32
    }
}

/// `bd_defrag_read` (libbdm).
#[no_mangle]
pub extern "C" fn bd_defrag_read(
    bd: *mut BlockDevice,
    fragcount: u32,
    fraglist: *const BdFragment,
    sector: u64,
    buffer: *mut c_void,
    count: u16,
) -> i32 {
    defrag_rw(bd, fragcount, fraglist, sector, buffer as *mut u8, count, false)
}

/// `bd_defrag_write` (libbdm).
#[no_mangle]
pub extern "C" fn bd_defrag_write(
    bd: *mut BlockDevice,
    fragcount: u32,
    fraglist: *const BdFragment,
    sector: u64,
    buffer: *const c_void,
    count: u16,
) -> i32 {
    defrag_rw(bd, fragcount, fraglist, sector, buffer as *mut u8, count, true)
}


// --- BDM core (upstream bdm.c) ---

#[inline(never)]
fn set_event(bits: u32) {
    unsafe {
        let d = inner();
        SetEventFlag((*d).event, bits);
    }
}

/// `bdm_RegisterCallback` (bdm ordinal 9).
#[no_mangle]
pub extern "C" fn bdm_RegisterCallback(cb: Option<BdmCb>) {
    unsafe {
        let d = inner();
        (*d).cb = cb;
        if cb.is_none() {
            return;
        }
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if !(*d).mount[i].bd.is_null() && !(*d).mount[i].fs.is_null() {
                let ev = (*d).event;
                SetEventFlag(ev, BDM_EVENT_CB_MOUNT);
                break;
            }
            i += 1;
        }
    }
}

/// `bdm_connect_bd` (bdm ordinal 4).
#[no_mangle]
pub extern "C" fn bdm_connect_bd(bd: *mut BlockDevice) {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if (*d).mount[i].bd.is_null() {
                (*d).mount[i].bd = bd;
                (*d).mount[i].cbd = if (*bd).par_nr == 0 {
                    bd_cache_create(bd)
                } else {
                    core::ptr::null_mut()
                };
                let ev = (*d).event;
                SetEventFlag(ev, BDM_EVENT_MOUNT);
                break;
            }
            i += 1;
        }
    }
}

/// `bdm_disconnect_bd` (bdm ordinal 5).
#[no_mangle]
pub extern "C" fn bdm_disconnect_bd(bd: *mut BlockDevice) {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if (*d).mount[i].bd == bd {
                if !(*d).mount[i].fs.is_null() {
                    let fs = (*d).mount[i].fs;
                    let target = if (*d).mount[i].cbd.is_null() {
                        (*d).mount[i].bd
                    } else {
                        (*d).mount[i].cbd
                    };
                    ((*fs).disconnect_bd)(target);
                    (*d).mount[i].fs = core::ptr::null_mut();
                }
                if !(*d).mount[i].cbd.is_null() {
                    bd_cache_destroy((*d).mount[i].cbd);
                    (*d).mount[i].cbd = core::ptr::null_mut();
                }
                (*d).mount[i].bd = core::ptr::null_mut();
                if (*d).cb.is_some() {
                    let ev = (*d).event;
                    SetEventFlag(ev, BDM_EVENT_CB_UMOUNT);
                }
            }
            i += 1;
        }
    }
}

/// `bdm_connect_fs` (bdm ordinal 6).
#[no_mangle]
pub extern "C" fn bdm_connect_fs(fs: *mut FileSystem) {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if (*d).fs[i].is_null() {
                (*d).fs[i] = fs;
                break;
            }
            i += 1;
        }
        let ev = (*d).event;
        SetEventFlag(ev, BDM_EVENT_MOUNT);
    }
}

/// `bdm_disconnect_fs` (bdm ordinal 7).
#[no_mangle]
pub extern "C" fn bdm_disconnect_fs(fs: *mut FileSystem) {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if (*d).mount[i].fs == fs {
                (*d).mount[i].fs = core::ptr::null_mut();
                if (*d).cb.is_some() {
                    let ev = (*d).event;
                    SetEventFlag(ev, BDM_EVENT_CB_UMOUNT);
                }
            }
            i += 1;
        }
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            if (*d).fs[i] == fs {
                (*d).fs[i] = core::ptr::null_mut();
                break;
            }
            i += 1;
        }
    }
}

/// `bdm_get_bd` (bdm ordinal 8).
#[no_mangle]
pub extern "C" fn bdm_get_bd(pbd: *mut *mut BlockDevice, count: u32) {
    unsafe {
        let d = inner();
        let mut i = 0u32;
        while i < count && (i as usize) < MAX_CONNECTIONS {
            *pbd.add(i as usize) = (*d).mount[i as usize].bd;
            i += 1;
        }
    }
}

#[inline(never)]
fn try_mount(mount: *mut Mounts) {
    unsafe {
        let d = inner();
        let target = if (*mount).cbd.is_null() {
            (*mount).bd
        } else {
            (*mount).cbd
        };
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            let fs = (*d).fs[i];
            if !fs.is_null() {
                if ((*fs).connect_bd)(target) == 0 {
                    (*mount).fs = fs;
                    if (*d).cb.is_some() {
                        let ev = (*d).event;
                        SetEventFlag(ev, BDM_EVENT_CB_MOUNT);
                    }
                    break;
                }
            }
            i += 1;
        }
    }
}

extern "C" fn bdm_thread(_arg: *mut c_void) {
    unsafe {
        let d = inner();
        loop {
            let mut efbits: u32 = 0;
            WaitEventFlag(
                (*d).event,
                BDM_EVENT_CB_MOUNT | BDM_EVENT_CB_UMOUNT | BDM_EVENT_MOUNT,
                WEF_OR | WEF_CLEAR,
                &mut efbits,
            );
            if efbits & BDM_EVENT_MOUNT != 0 {
                let mut i = 0;
                while i < MAX_CONNECTIONS {
                    if !(*d).mount[i].bd.is_null() && (*d).mount[i].fs.is_null() {
                        let m = (*d).mount.as_mut_ptr().add(i);
                        try_mount(m);
                    }
                    i += 1;
                }
            }
            if efbits & BDM_EVENT_CB_MOUNT != 0 {
                if let Some(cb) = (*d).cb {
                    cb(1);
                }
            }
            if efbits & BDM_EVENT_CB_UMOUNT != 0 {
                if let Some(cb) = (*d).cb {
                    cb(0);
                }
            }
        }
    }
}

#[inline(never)]
fn bdm_init() -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_CONNECTIONS {
            (*d).mount[i] = MOUNT_EMPTY;
            (*d).fs[i] = core::ptr::null_mut();
            i += 1;
        }
        let ev = IopEvent {
            attr: 0,
            option: 0,
            bits: 0,
        };
        (*d).event = CreateEventFlag(core::ptr::addr_of!(ev) as *const c_void);
        if (*d).event < 0 {
            return (*d).event;
        }
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: bdm_thread as *const c_void,
            stack_size: 0x1000,
            priority: 0x30,
        };
        (*d).thread_id = CreateThread(&param as *const IopThread as *mut c_void);
        if (*d).thread_id < 0 {
            DeleteEventFlag((*d).event);
            return (*d).thread_id;
        }
        let r = StartThread((*d).thread_id, core::ptr::null_mut());
        if r < 0 {
            DeleteThread((*d).thread_id);
            DeleteEventFlag((*d).event);
            return r;
        }
    }
    0
}

// --- partition drivers (upstream part_driver*.c) ---

/// Max partitions tracked.
const MAX_PARTITIONS: usize = 10;

/// Partition record (`struct partition`).
#[repr(C)]
#[derive(Clone, Copy)]
struct Partition {
    bd: *mut BlockDevice,
}

/// Partition pool state.
struct PartState {
    part: [Partition; MAX_PARTITIONS],
    part_bd: [BlockDevice; MAX_PARTITIONS],
    mbr_fs: FileSystem,
    gpt_fs: FileSystem,
    mbr_buf: [u8; 512],
    gpt_buf: [u8; 1024],
}

const EMPTY_PART_BD: BlockDevice = BlockDevice {
    priv_: core::ptr::null_mut(),
    name: core::ptr::null(),
    dev_nr: 0,
    par_nr: 0,
    par_id: 0,
    sector_size: 0,
    sector_offset: 0,
    sector_count: 0,
    read: None,
    write: None,
    flush: None,
    stop: None,
    path: core::ptr::null(),
};

static mut PARTS: PartState = PartState {
    part: [Partition {
        bd: core::ptr::null_mut(),
    }; MAX_PARTITIONS],
    part_bd: [EMPTY_PART_BD; MAX_PARTITIONS],
    mbr_fs: FileSystem {
        priv_: core::ptr::null_mut(),
        name: b"MBR\0".as_ptr(),
        connect_bd: part_connect_mbr,
        disconnect_bd: part_disconnect,
    },
    gpt_fs: FileSystem {
        priv_: core::ptr::null_mut(),
        name: b"GPT\0".as_ptr(),
        connect_bd: part_connect_gpt,
        disconnect_bd: part_disconnect,
    },
    mbr_buf: [0; 512],
    gpt_buf: [0; 1024],
};

fn parts() -> *mut PartState {
    core::hint::black_box(core::ptr::addr_of_mut!(PARTS))
}

#[inline(never)]
fn next_free_partition() -> i32 {
    unsafe {
        let p = parts();
        let mut i = 0;
        while i < MAX_PARTITIONS {
            if (*p).part[i].bd.is_null() {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
extern "C" fn part_disconnect(bd: *mut BlockDevice) {
    unsafe {
        let p = parts();
        let mut i = 0;
        while i < MAX_PARTITIONS {
            if (*p).part[i].bd == bd {
                bdm_disconnect_bd((*p).part_bd.as_mut_ptr().add(i));
                (*p).part[i].bd = core::ptr::null_mut();
            }
            i += 1;
        }
    }
}

extern "C" fn part_read(bd: *mut BlockDevice, sector: u64, buffer: *mut c_void, count: u16) -> i32 {
    unsafe {
        let p = parts();
        let part = (*bd).priv_ as *const Partition;
        if part.is_null() || (*part).bd.is_null() {
            return -1;
        }
        let _ = p;
        match bd_read_of((*part).bd) {
            Some(f) => f((*part).bd, sector + (*bd).sector_offset, buffer, count),
            None => -1,
        }
    }
}

extern "C" fn part_write(bd: *mut BlockDevice, sector: u64, buffer: *const c_void, count: u16) -> i32 {
    unsafe {
        let part = (*bd).priv_ as *const Partition;
        if part.is_null() || (*part).bd.is_null() {
            return -1;
        }
        match bd_write_of((*part).bd) {
            Some(f) => f((*part).bd, sector + (*bd).sector_offset, buffer, count),
            None => -1,
        }
    }
}

extern "C" fn part_flush(bd: *mut BlockDevice) {
    unsafe {
        let part = (*bd).priv_ as *const Partition;
        if part.is_null() || (*part).bd.is_null() {
            return;
        }
        if let Some(f) = (*(*part).bd).flush {
            f((*part).bd);
        }
    }
}

extern "C" fn part_stop(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let part = (*bd).priv_ as *const Partition;
        if part.is_null() || (*part).bd.is_null() {
            return -1;
        }
        match (*(*part).bd).stop {
            Some(f) => f((*part).bd),
            None => -1,
        }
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
#[inline(always)]
fn rd_le64(p: *const u8) -> u64 {
    unsafe {
        (rd_le32(p) as u64) | ((rd_le32(p.add(4)) as u64) << 32)
    }
}

extern "C" fn part_connect_mbr(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let p = parts();
        if (*bd).sector_offset != 0 {
            return -1;
        }
        let buf = (*p).mbr_buf.as_mut_ptr();
        let ret = match bd_read_of(bd) {
            Some(f) => f(bd, 0, buf as *mut c_void, 1),
            None => -1,
        };
        if ret < 0 {
            return -1;
        }
        if rd_le16(buf.add(510)) != 0xAA55 {
            return -1;
        }
        if *buf.add(0x1BE + 4) == 0xEE {
            return -1; // GPT protective MBR
        }
        // sanity: every entry considered valid; at least one active,
        // none out of bounds (upstream rules)
        let mut active = 0;
        let mut i = 0;
        while i < 4 {
            let e = buf.add(0x1BE + i * 16);
            if *e.add(4) != 0 {
                let first = rd_le32(e.add(8)) as u64;
                if first == 0 || first >= (*bd).sector_count {
                    return -1;
                }
                active += 1;
            }
            i += 1;
        }
        if active == 0 {
            return -1;
        }
        let mut mounts = 0;
        let mut i = 0;
        while i < 4 {
            let e = buf.add(0x1BE + i * 16);
            let ptype = *e.add(4);
            let scount = rd_le32(e.add(12)) as u64;
            if scount != 0 && ptype != 0 {
                let idx = next_free_partition();
                if idx >= 0 {
                    let ip = idx as usize;
                    (*p).part[ip].bd = bd;
                    let pbd = (*p).part_bd.as_mut_ptr().add(ip);
                    (*pbd).name = (*bd).name;
                    (*pbd).path = (*bd).path;
                    (*pbd).dev_nr = (*bd).dev_nr;
                    (*pbd).par_nr = (i + 1) as u32;
                    (*pbd).par_id = ptype;
                    (*pbd).sector_size = (*bd).sector_size;
                    (*pbd).sector_offset =
                        (*bd).sector_offset + rd_le32(e.add(8)) as u64;
                    (*pbd).sector_count = scount;
                    bdm_connect_bd(pbd);
                    mounts += 1;
                }
            }
            i += 1;
        }
        if mounts > 0 {
            0
        } else {
            -1
        }
    }
}

extern "C" fn part_connect_gpt(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let p = parts();
        let buf = (*p).gpt_buf.as_mut_ptr();
        let hdr = buf;
        let entries = buf.add(512);
        let ret = match bd_read_of(bd) {
            Some(f) => f(bd, 1, hdr as *mut c_void, 1),
            None => -1,
        };
        if ret < 0 {
            return -1;
        }
        if core::slice::from_raw_parts(hdr, 8) != b"EFI PART" {
            return -1;
        }
        let first_usable = rd_le64(hdr.add(0x28));
        let last_usable = rd_le64(hdr.add(0x30));
        let table_lba = rd_le64(hdr.add(0x48));
        let part_count = rd_le32(hdr.add(0x50));
        let entry_size = rd_le32(hdr.add(0x54));
        if entry_size == 0 {
            return -1;
        }
        let entries_per_sector = ((*bd).sector_size / entry_size.max(1)) as u32;
        if entries_per_sector == 0 {
            return -1;
        }
        const MS_RESERVED: [u8; 16] = [
            0x16, 0xE3, 0xC9, 0xE3, 0x5C, 0x0B, 0xB8, 0x4D, 0x81, 0x7D, 0xF9, 0x2D, 0xF0, 0x02,
            0x15, 0xAE,
        ];
        const EFI_SYSTEM: [u8; 16] = [
            0x28, 0x73, 0x2A, 0xC1, 0x1F, 0xF8, 0xD2, 0x11, 0xBA, 0x4B, 0x00, 0xA0, 0xC9, 0x3E,
            0xC9, 0x3B,
        ];
        let mut mounts = 0;
        let mut i: u32 = 0;
        while i < part_count {
            if i % entries_per_sector == 0 {
                let lba = table_lba + (i / entries_per_sector) as u64;
                let r = match bd_read_of(bd) {
                    Some(f) => f(bd, lba, entries as *mut c_void, 1),
                    None => -1,
                };
                if r < 0 {
                    return -1;
                }
            }
            let e = entries.add((i % entries_per_sector) as usize * entry_size as usize);
            let type_guid = core::slice::from_raw_parts(e, 16);
            let all_zero = type_guid.iter().all(|&b| b == 0);
            if !all_zero {
                let first_lba = rd_le64(e.add(0x20));
                let last_lba = rd_le64(e.add(0x28));
                let attrs = rd_le64(e.add(0x30));
                let sane = !(first_lba < first_usable || last_lba > last_usable);
                let ignored = type_guid == MS_RESERVED.as_slice()
                    || type_guid == EFI_SYSTEM.as_slice()
                    || attrs & 0x2 != 0; // GPT_PART_ATTR_IGNORE
                if sane && !ignored {
                    let idx = next_free_partition();
                    if idx >= 0 {
                        let ip = idx as usize;
                        (*p).part[ip].bd = bd;
                        let pbd = (*p).part_bd.as_mut_ptr().add(ip);
                        (*pbd).name = (*bd).name;
                        (*pbd).path = (*bd).path;
                        (*pbd).dev_nr = (*bd).dev_nr;
                        (*pbd).par_nr = i + 1;
                        (*pbd).par_id = 0;
                        (*pbd).sector_size = (*bd).sector_size;
                        (*pbd).sector_offset = (*bd).sector_offset + first_lba;
                        (*pbd).sector_count = last_lba - first_lba;
                        bdm_connect_bd(pbd);
                        mounts += 1;
                    }
                }
            }
            i += 1;
        }
        if mounts > 0 {
            0
        } else {
            -1
        }
    }
}

#[inline(never)]
fn part_init() {
    unsafe {
        let p = parts();
        let mut i = 0;
        while i < MAX_PARTITIONS {
            (*p).part[i].bd = core::ptr::null_mut();
            let pbd = (*p).part_bd.as_mut_ptr().add(i);
            (*pbd).priv_ = (*p).part.as_mut_ptr().add(i) as *mut c_void;
            (*pbd).read = Some(part_read);
            (*pbd).write = Some(part_write);
            (*pbd).flush = Some(part_flush);
            (*pbd).stop = Some(part_stop);
            i += 1;
        }
        bdm_connect_fs(core::ptr::addr_of_mut!((*p).mbr_fs));
        bdm_connect_fs(core::ptr::addr_of_mut!((*p).gpt_fs));
    }
}

extern "C" {
    /// `bdm` v1.1 export table (defined in asm below).
    static _exp_bdm: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_bdm))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if bdm_init() < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        part_init();
    }
    MODULE_RESIDENT_END
}

// bdm v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_bdm\n",
    "_exp_bdm:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"bdm\\0\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word bdm_connect_bd\n",
    ".word bdm_disconnect_bd\n",
    ".word bdm_connect_fs\n",
    ".word bdm_disconnect_fs\n",
    ".word bdm_get_bd\n",
    ".word bdm_RegisterCallback\n",
    ".word 0\n",
);
