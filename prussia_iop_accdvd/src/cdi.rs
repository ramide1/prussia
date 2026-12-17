//! `cdi.c`: the public `sceCd*` CDVD API, forwarding to the cdc layer.

use core::ffi::c_void;
use prussia_iop_kernel::imports::DelayThread;
use prussia_iop_rt::imports::{CdlFile, CdRMode};

use crate::cdc::{
    cdc_error, cdc_getpos, cdc_inits, cdc_lookup, cdc_medium, cdc_module_start, cdc_module_status,
    cdc_module_stop, cdc_pause, cdc_pauses, cdc_read, cdc_reads, cdc_readtoc, cdc_ready, cdc_resumes,
    cdc_seek, cdc_seeks, cdc_seterrno, cdc_standby, cdc_stat, cdc_stats, cdc_starts, cdc_stop,
    cdc_stops, cdc_sync, cdc_tray,
};
use crate::types::{CdcDone, CdcXfer, CdiSoftc};

/// `Cdic`: callback state.
static mut CDIC: CdiSoftc = CdiSoftc::zeroed();

#[inline(never)]
fn cdic() -> *mut CdiSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(CDIC))
}

/// `sceCdCallback`: install the read/callback function.
#[no_mangle]
pub extern "C" fn sceCdCallback(func: Option<CdcDone>) -> Option<CdcDone> {
    unsafe {
        let cdic = cdic();
        let result = (*cdic).done;
        (*cdic).done = func;
        result
    }
}

/// `sceCdBreak`.
#[no_mangle]
pub extern "C" fn sceCdBreak() -> i32 {
    0
}

/// `sceCdDiskReady`.
#[no_mangle]
pub extern "C" fn sceCdDiskReady(mode: i32) -> i32 {
    cdc_ready(mode)
}

/// `sceCdGetDiskType`.
#[no_mangle]
pub extern "C" fn sceCdGetDiskType() -> i32 {
    cdc_medium()
}

/// `sceCdGetError`.
#[no_mangle]
pub extern "C" fn sceCdGetError() -> i32 {
    cdc_error()
}

/// `sceCdGetReadPos`.
#[no_mangle]
pub extern "C" fn sceCdGetReadPos() -> u32 {
    cdc_getpos() as u32 / 16
}

/// `cdi_xfer`: copy for the IN direction, otherwise just account.
extern "C" fn cdi_xfer(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32 {
    if dir != 0 {
        unsafe {
            let d = dst as *mut u8;
            let s = src as *const u8;
            let mut i = 0;
            while i < len as usize {
                *d.add(i) = *s.add(i);
                i += 1;
            }
        }
    }
    len
}

/// `sceCdGetToc`.
#[no_mangle]
pub extern "C" fn sceCdGetToc(toc: *mut u8) -> i32 {
    if toc.is_null() {
        return cdc_seterrno(34);
    }
    cdc_readtoc(toc, Some(cdi_xfer))
}

/// `sceCdInit`.
#[no_mangle]
pub extern "C" fn sceCdInit(mode: i32) -> i32 {
    if mode < 0 {
        return 0;
    }
    if mode >= 2 {
        return (mode == 5 && cdc_module_stop() >= 0) as i32;
    }
    if cdc_module_status() > 0 && cdc_module_stop() < 0 {
        return 0;
    }
    let mut argv_20: [*mut u8; 2] = [b"sceCdInit\0".as_ptr() as *mut u8, core::ptr::null_mut()];
    if cdc_module_start(1, argv_20.as_mut_ptr()) < 0 {
        return 0;
    }
    unsafe {
        let cdic = cdic();
        core::ptr::write_bytes(cdic as *mut u8, 0, core::mem::size_of::<CdiSoftc>());
    }
    if mode == 0 {
        cdc_ready(0);
    }
    1
}

/// `sceCdMmode`.
#[no_mangle]
pub extern "C" fn sceCdMmode(_media: i32) -> i32 {
    1
}

/// `sceCdPause`.
#[no_mangle]
pub extern "C" fn sceCdPause() -> i32 {
    unsafe { cdc_pause((*cdic()).done) }
}

/// `sceCdRead`.
#[no_mangle]
pub extern "C" fn sceCdRead(
    lbn: u32,
    sectors: u32,
    buffer: *mut c_void,
    mode: *mut CdRMode,
) -> i32 {
    if mode.is_null() || buffer.is_null() || (buffer as usize & 3) != 0 {
        return cdc_seterrno(34);
    }
    if sectors == 0 {
        return cdc_seterrno(0);
    }
    unsafe {
        cdc_read(
            lbn,
            buffer,
            sectors as i32,
            &*mode,
            None,
            (*cdic()).done,
        )
    }
}

/// `sceCdSync`.
#[no_mangle]
pub extern "C" fn sceCdSync(mode: i32) -> i32 {
    cdc_sync((mode != 0) as i32)
}

/// `sceCdSearchFile`.
#[no_mangle]
pub extern "C" fn sceCdSearchFile(file: *mut CdlFile, name: *const u8) -> i32 {
    unsafe {
        let mut namlen = 0i32;
        if !file.is_null() && !name.is_null() {
            loop {
                if *name.add(namlen as usize) == 0 {
                    break;
                }
                namlen += 1;
                if namlen >= 1024 {
                    break;
                }
            }
            if namlen >= 1024 {
                namlen = 0;
            }
        }
        if namlen == 0 {
            return cdc_seterrno(34);
        }
        cdc_lookup(file, name, namlen, Some(cdi_xfer))
    }
}

/// `sceCdSeek`.
#[no_mangle]
pub extern "C" fn sceCdSeek(lbn: u32) -> i32 {
    unsafe { cdc_seek(lbn, (*cdic()).done) }
}

/// `sceCdStandby`.
#[no_mangle]
pub extern "C" fn sceCdStandby() -> i32 {
    unsafe { cdc_standby((*cdic()).done) }
}

/// `sceCdStatus`.
#[no_mangle]
pub extern "C" fn sceCdStatus() -> i32 {
    cdc_stat()
}

/// `sceCdStop`.
#[no_mangle]
pub extern "C" fn sceCdStop() -> i32 {
    unsafe { cdc_stop((*cdic()).done) }
}

/// `sceCdTrayReq`.
#[no_mangle]
pub extern "C" fn sceCdTrayReq(param: i32, traychk: *mut u32) -> i32 {
    cdc_tray(param, traychk)
}

/// `sceCdStInit`.
#[no_mangle]
pub extern "C" fn sceCdStInit(bufmax: u32, bankmax: u32, buffer: *mut c_void) -> i32 {
    if bufmax == 0 || bankmax == 0 || buffer.is_null() || (buffer as usize & 3) != 0 {
        return cdc_seterrno(34);
    }
    let mut v4 = bufmax / bankmax;
    if bufmax / bankmax == 0 {
        v4 = 1;
    }
    cdc_inits(buffer, bufmax, v4)
}

/// `sceCdStRead`.
#[no_mangle]
pub extern "C" fn sceCdStRead(sectors: u32, buffer: *mut u32, mode: u32, error: *mut u32) -> i32 {
    let mut buffer = buffer;
    if mode >= 2 {
        buffer = core::ptr::null_mut();
    }
    if buffer.is_null() || (buffer as usize & 3) != 0 || error.is_null() {
        if !error.is_null() {
            unsafe {
                *error = 34;
            }
        }
        return cdc_seterrno(34);
    }
    if sectors == 0 {
        unsafe {
            *error = 0;
        }
        return 0;
    }
    cdc_reads(
        buffer as *mut c_void,
        sectors as i32,
        mode as i32,
        error as *mut i32,
        Some(crate::cdc::cdc_xfer),
    )
}

/// `sceCdStSeek`.
#[no_mangle]
pub extern "C" fn sceCdStSeek(lbn: u32) -> i32 {
    cdc_seeks(lbn)
}

/// `sceCdStStart`.
#[no_mangle]
pub extern "C" fn sceCdStStart(lbn: u32, mode: *mut CdRMode) -> i32 {
    if mode.is_null() {
        return cdc_seterrno(34);
    }
    unsafe { cdc_starts(lbn, &*mode) }
}

/// `sceCdStStat`.
#[no_mangle]
pub extern "C" fn sceCdStStat() -> i32 {
    cdc_stats()
}

/// `sceCdStStop`.
#[no_mangle]
pub extern "C" fn sceCdStStop() -> i32 {
    cdc_stops()
}

/// `sceCdStPause`.
#[no_mangle]
pub extern "C" fn sceCdStPause() -> i32 {
    cdc_pauses()
}

/// `sceCdStResume`.
#[no_mangle]
pub extern "C" fn sceCdStResume() -> i32 {
    cdc_resumes()
}

/// Unused import guard: `CdcXfer` is part of this module's API above.
const _: Option<CdcXfer> = None;
/// `DelayThread` is referenced by the entry sequence in `main`.
const _: unsafe extern "C" fn(u32) -> i32 = DelayThread;
