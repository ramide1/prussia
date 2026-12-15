//! Miscellaneous libapa routines (`misc.c`): memory wrappers,
//! RTC time (`apaGetTime`) and iLink ID fetch.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CpuResumeIntr, CpuSuspendIntr, Kprintf};
use prussia_iop_rt::imports::{sceCdReadClock, sceCdRI};

use crate::ApaPs2Time;

const EIO: i32 = 5;

/// `apaAllocMem`: intr-guarded `AllocSysMemory(ALLOC_FIRST)`.
#[inline(never)]
pub fn apa_alloc_mem(size: i32) -> *mut c_void {
    let mut intr_stat: i32 = 0;
    let mem = unsafe {
        CpuSuspendIntr(&mut intr_stat);
        let p = prussia_iop_kernel::mem::alloc(size as usize);
        if p.is_null() {
            Kprintf(b"hdck: error: out of memory\n\0".as_ptr());
        }
        CpuResumeIntr(intr_stat);
        p
    };
    mem as *mut c_void
}

/// `apaFreeMem`: intr-guarded `FreeSysMemory`.
#[inline(never)]
pub fn apa_free_mem(ptr: *mut c_void) {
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

static mut TIME_BUF: ApaPs2Time = ApaPs2Time {
    unused: 0,
    sec: 7,
    min: 6,
    hour: 5,
    day: 4,
    month: 3,
    year: 2000,
};

/// Single address-materialization site for `TIME_BUF` (reusing
/// one `lui` for two `LO16` uses breaks srxfixup pairing).
#[inline(never)]
fn time_buf() -> *mut ApaPs2Time {
    core::hint::black_box(core::ptr::addr_of_mut!(TIME_BUF))
}

/// `apaGetTime`: RTC via `sceCdReadClock` with the upstream
/// static fallback buffer (updated only on a good read).
pub fn apa_get_time(tm: *mut ApaPs2Time) -> i32 {
    let mut cdtime = prussia_iop_rt::imports::CdClock::default();
    for _ in 0..20 {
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
        unsafe {
            prussia_iop_kernel::imports::DelayThread(100000);
        }
    }
    unsafe {
        core::ptr::copy_nonoverlapping(time_buf(), tm, 1);
    }
    0
}

/// `apaGetIlinkID`: 32-byte console iLink ID via `sceCdRI`.
pub fn apa_get_ilink_id(idbuf: *mut u8) -> i32 {
    let mut i = 0;
    loop {
        let mut stat: u32 = 0;
        unsafe {
            core::ptr::write_bytes(idbuf, 0, 32);
            if sceCdRI(idbuf, &mut stat) != 0 && stat == 0 {
                return 0;
            }
        }
        if i >= 20 {
            break;
        }
        unsafe {
            prussia_iop_kernel::imports::DelayThread(100000);
        }
        i += 1;
    }
    unsafe {
        Kprintf(b"hdck: Error: cannot get id\n\0".as_ptr());
    }
    -EIO
}
