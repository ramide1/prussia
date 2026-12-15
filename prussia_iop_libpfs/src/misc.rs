//! Miscellaneous libpfs routines (`misc.c`): memory wrappers,
//! RTC time, fsck-stat flag in the superblock, bitmap printer,
//! scale helpers and the `hdd:` block-device vtable.

use crate::{
    PfsBlockDevice, PfsDateTime, PfsMount, PfsSuperBlock, HIOCFLUSH, HIOCGETSIZE, HIOCNSUB,
    HIOCSETPARTERROR, HIOCTRANSFER, IO_MODE_READ, PFS_SUPER_SECTOR,
};
use core::ffi::c_void;
use prussia_iop_kernel::imports::{CpuResumeIntr, CpuSuspendIntr, DelayThread, Kprintf};
use prussia_iop_rt::imports::{iomanX_ioctl2, sceCdReadClock, CdClock};

/// `pfsAllocMem`: intr-guarded `AllocSysMemory(ALLOC_FIRST)`.
#[inline(never)]
pub fn pfs_alloc_mem(size: i32) -> *mut c_void {
    let mut intr_stat: i32 = 0;
    let mem = unsafe {
        CpuSuspendIntr(&mut intr_stat);
        let p = prussia_iop_kernel::mem::alloc(size as usize);
        CpuResumeIntr(intr_stat);
        p
    };
    mem as *mut c_void
}

/// `pfsFreeMem`: intr-guarded `FreeSysMemory`.
#[inline(never)]
pub fn pfs_free_mem(ptr: *mut c_void) {
    let mut intr_stat: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut intr_stat);
        let _ = prussia_iop_kernel::mem::free(ptr as *mut u8);
        CpuResumeIntr(intr_stat);
    }
}

const fn btoi(x: u8) -> u8 {
    ((x >> 4) * 10) + (x & 0x0f)
}

static mut TIME_BUF: PfsDateTime = PfsDateTime {
    unused: 0,
    sec: 7,
    min: 6,
    hour: 5,
    day: 4,
    month: 3,
    year: 2000,
};

/// Single address-materialization site for the static fallback.
#[inline(never)]
fn time_buf() -> *mut PfsDateTime {
    core::hint::black_box(core::ptr::addr_of_mut!(TIME_BUF))
}

/// `pfsGetTime`: RTC via `sceCdReadClock` with the upstream
/// static fallback buffer (updated only on a good read).
#[inline(never)]
pub fn pfs_get_time(tm: *mut PfsDateTime) -> i32 {
    let mut cdtime = CdClock::default();
    let mut i = 0;
    while i < 20 {
        let ret = unsafe { sceCdReadClock(&mut cdtime) };
        if ret != 0 && cdtime.stat == 0 {
            unsafe {
                let tb = &mut *time_buf();
                tb.sec = btoi(cdtime.second);
                tb.min = btoi(cdtime.minute);
                tb.hour = btoi(cdtime.hour);
                tb.day = btoi(cdtime.day);
                tb.month = btoi(cdtime.month & 0x7f);
                tb.year = btoi(cdtime.year) as u16 + 2000;
            }
            break;
        } else if cdtime.stat & 0x80 == 0 {
            break;
        }
        unsafe { DelayThread(100000) };
        i += 1;
    }
    unsafe { core::ptr::copy_nonoverlapping(time_buf(), tm, 1) };
    0
}

/// `pfsFsckStat`: set/remove/check a flag in the on-disk
/// superblock `pfsFsckStat` word (mode 0/1/2 as upstream).
#[inline(never)]
pub fn pfs_fsck_stat(
    mount: *mut PfsMount,
    superblock: *mut PfsSuperBlock,
    stat: u32,
    mode: i32,
) -> i32 {
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let transfer = unsafe { (*dev).transfer };
    let read_ok = unsafe {
        transfer(
            fd,
            superblock as *mut c_void,
            0,
            PFS_SUPER_SECTOR,
            1,
            IO_MODE_READ,
        )
    } == 0;
    if read_ok {
        match mode {
            crate::MODE_SET_FLAG => unsafe { (*superblock).pfs_fsck_stat |= stat },
            crate::MODE_REMOVE_FLAG => unsafe { (*superblock).pfs_fsck_stat &= !stat },
            _ => {
                return if unsafe { (*superblock).pfs_fsck_stat } & stat != 0 {
                    1
                } else {
                    0
                }
            }
        }
        unsafe {
            transfer(
                fd,
                superblock as *mut c_void,
                0,
                PFS_SUPER_SECTOR,
                1,
                crate::IO_MODE_WRITE,
            );
            ((*dev).flush_cache)(fd);
        }
    }
    0
}

fn is_graph(b: u8) -> bool {
    (0x21..=0x7e).contains(&b)
}

/// `pfsPrintBitmap` (debug dump; `sprintf` shapes kept).
#[inline(never)]
pub fn pfs_print_bitmap(bitmap: *const u32) {
    let mut a = [0u8; 49];
    let mut b = [0u8; 17];
    b[16] = 0;
    let mut i = 0u32;
    while i < 32 {
        a.fill(0);
        let mut j = 0u32;
        while j < 16 {
            // Upstream reads bytes via a char* cast of the word array.
            let byte = unsafe {
                *(bitmap as *const u8)
                    .add((j + i * 16) as usize)
            };
            let hex = b"0123456789abcdef";
            a[(j * 3) as usize] = hex[(byte >> 4) as usize];
            a[(j * 3 + 1) as usize] = hex[(byte & 0xf) as usize];
            a[(j * 3 + 2) as usize] = b' ';
            b[j as usize] = if is_graph(byte) { byte } else { b'.' };
            j += 1;
        }
        unsafe {
            Kprintf(
                b"%s%s\n\0".as_ptr(),
                a.as_ptr(),
                b.as_ptr(),
            )
        };
        i += 1;
    }
}

/// `pfsGetScale`: log2 of num/size (exact powers assumed upstream).
#[inline(never)]
pub fn pfs_get_scale(num: u32, size: u32) -> u32 {
    let mut scale: u32 = 0;
    while size.wrapping_shl(scale) != num {
        scale += 1;
    }
    scale
}

// ---- hdd: block device (iomanX ioctl2) ----

/// `hddIoctl2Transfer_t` (hdd-ioctl.h).
#[repr(C)]
struct HddIoctl2Transfer {
    sub: u32,
    sector: u32,
    size: u32,
    mode: u32,
    buffer: *mut c_void,
}

#[inline(never)]
extern "C" fn pfs_hdd_transfer(
    fd: i32,
    buffer: *mut c_void,
    sub: u32,
    sector: u32,
    size: u32,
    mode: u32,
) -> i32 {
    let mut t = HddIoctl2Transfer {
        sub,
        sector,
        size,
        mode,
        buffer,
    };
    unsafe {
        iomanX_ioctl2(
            fd,
            HIOCTRANSFER,
            &mut t as *mut HddIoctl2Transfer as *mut c_void,
            0,
            core::ptr::null_mut(),
            0,
        )
    }
}

#[inline(never)]
extern "C" fn pfs_hdd_get_sub_count(fd: i32) -> u32 {
    (unsafe { iomanX_ioctl2(fd, HIOCNSUB, core::ptr::null_mut(), 0, core::ptr::null_mut(), 0) })
        as u32
}

#[inline(never)]
extern "C" fn pfs_hdd_get_part_size(fd: i32, sub: u32) -> u32 {
    let mut s = sub;
    (unsafe {
        iomanX_ioctl2(
            fd,
            HIOCGETSIZE,
            &mut s as *mut u32 as *mut c_void,
            0,
            core::ptr::null_mut(),
            0,
        )
    }) as u32
}

#[inline(never)]
extern "C" fn pfs_hdd_set_part_error(fd: i32) {
    unsafe {
        iomanX_ioctl2(
            fd,
            HIOCSETPARTERROR,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
            0,
        );
    }
}

#[inline(never)]
extern "C" fn pfs_hdd_flush_cache(fd: i32) -> i32 {
    unsafe { iomanX_ioctl2(fd, HIOCFLUSH, core::ptr::null_mut(), 0, core::ptr::null_mut(), 0) }
}

static HDD_BLOCK_DEVICE: PfsBlockDevice = PfsBlockDevice {
    dev_name: b"hdd\0".as_ptr(),
    transfer: pfs_hdd_transfer,
    get_sub_number: pfs_hdd_get_sub_count,
    get_size: pfs_hdd_get_part_size,
    set_partition_error: pfs_hdd_set_part_error,
    flush_cache: pfs_hdd_flush_cache,
};

/// `pfsGetBlockDeviceTable`: resolve a device path ("hdd0:..."
/// or " hdd:...") to its vtable; only `hdd` exists in this
/// build (no bhdd). Bounded copies replace upstream's
/// unbounded walks (documented deviation).
#[inline(never)]
pub fn pfs_get_block_device_table(name: *const u8) -> *const PfsBlockDevice {
    let mut p = name;
    while unsafe { *p } == b' ' {
        p = unsafe { p.add(1) };
    }
    // Find ':'.
    let mut colon: *const u8 = core::ptr::null();
    let mut q = p;
    loop {
        let c = unsafe { *q };
        if c == b':' {
            colon = q;
            break;
        }
        if c == 0 {
            break;
        }
        q = unsafe { q.add(1) };
    }
    if colon.is_null() {
        unsafe {
            Kprintf(
                b"pfs: Error: Unknown block device '%s'\n\0".as_ptr(),
                p,
            )
        };
        return core::ptr::null();
    }
    let len = unsafe { colon.offset_from(p) } as usize;
    let mut devname = [0u8; 32];
    let copy_len = if len < 31 { len } else { 31 };
    let mut i = 0;
    while i < copy_len {
        devname[i] = unsafe { *p.add(i) };
        i += 1;
    }
    devname[copy_len] = 0;
    // Cut at the first digit (unit number), as upstream.
    let mut cut = copy_len;
    let mut i = 0;
    while i < copy_len {
        if devname[i].is_ascii_digit() {
            cut = i;
            break;
        }
        i += 1;
    }
    devname[cut] = 0;
    if devname[..cut] == *b"hdd" {
        core::hint::black_box(core::ptr::addr_of!(HDD_BLOCK_DEVICE))
    } else {
        core::ptr::null()
    }
}
