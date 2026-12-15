//! APA header cache (`cache.c`): doubly-linked LRU-ish pool,
//! dirty flush through the APAL journal, header fetch/free.
//!
//! Deviation: on allocation failure in `apa_cache_init` the
//! header pool is freed (upstream leaks it and leaves the cache
//! unusable); observable only on ENOMEM.

use crate::misc::{apa_alloc_mem, apa_free_mem};
use crate::{ApaCache, ApaHeader, APA_CACHE_FLAG_DIRTY, APA_SECTOR_SECTOR_ERROR};
use prussia_iop_kernel::imports::Kprintf;

const ENOMEM: i32 = 12;

static mut CACHE_BUF: *mut ApaCache = core::ptr::null_mut();
static mut CACHE_SIZE: i32 = 0;

#[inline(never)]
fn cache_buf() -> *mut ApaCache {
    unsafe { *core::ptr::addr_of!(CACHE_BUF) }
}

#[inline(never)]
fn cache_size() -> i32 {
    unsafe { *core::ptr::addr_of!(CACHE_SIZE) }
}

/// `apaCacheInit`.
pub fn apa_cache_init(size: u32) -> i32 {
    unsafe { *core::ptr::addr_of_mut!(CACHE_SIZE) = size as i32 };
    let headers = apa_alloc_mem((size as usize * core::mem::size_of::<ApaHeader>()) as i32) as *mut ApaHeader;
    if headers.is_null() {
        return -ENOMEM;
    }
    let nodes = apa_alloc_mem(((size as usize + 1) * core::mem::size_of::<ApaCache>()) as i32) as *mut ApaCache;
    if nodes.is_null() {
        apa_free_mem(headers as *mut core::ffi::c_void);
        return -ENOMEM;
    }
    unsafe { *core::ptr::addr_of_mut!(CACHE_BUF) = nodes };
    unsafe {
        core::ptr::write_bytes(nodes, 0, size as usize + 1);
        (*nodes).next = nodes;
        (*nodes).tail = nodes;
        let mut h = headers;
        let mut i = 1u32;
        while i < size + 1 {
            let node = nodes.add(i as usize);
            (*node).header = h;
            (*node).device = -1;
            apa_cache_link((*nodes).tail, node);
            h = h.add(1);
            i += 1;
        }
    }
    0
}

/// `apaCacheDeinit`.
pub fn apa_cache_deinit() -> i32 {
    if cache_size() > 1 {
        let head = unsafe { (*cache_buf().add(1)).header };
        apa_free_mem(head as *mut core::ffi::c_void);
    }
    apa_free_mem(cache_buf() as *mut core::ffi::c_void);
    0
}

/// `apaCacheLink`.
pub fn apa_cache_link(clink: *mut ApaCache, cnew: *mut ApaCache) {
    unsafe {
        (*cnew).tail = clink;
        (*cnew).next = (*clink).next;
        (*(*clink).next).tail = cnew;
        (*clink).next = cnew;
    }
}

/// `apaCacheUnLink`.
pub fn apa_cache_unlink(clink: *mut ApaCache) -> *mut ApaCache {
    unsafe {
        (*(*clink).tail).next = (*clink).next;
        (*(*clink).next).tail = (*clink).tail;
    }
    clink
}

/// `apaCacheTransfer` (type: 0 = read, nonzero = write).
pub fn apa_cache_transfer(clink: *mut ApaCache, typ: i32) -> i32 {
    let err = if typ != 0 {
        crate::apa::apa_write_header(unsafe { (*clink).device }, unsafe { &mut *(*clink).header }, unsafe { (*clink).sector })
    } else {
        crate::apa::apa_read_header(unsafe { (*clink).device }, unsafe { &mut *(*clink).header }, unsafe { (*clink).sector })
    };
    if err != 0 {
        unsafe {
            Kprintf(
                b"hdck: error: disk err %d on device %ld, sector %ld, type %d\n\0".as_ptr(),
                err,
                (*clink).device,
                (*clink).sector as i32,
                typ,
            );
        }
        if typ == 0 {
            crate::apa::apa_save_error(
                unsafe { (*clink).device },
                unsafe { (*clink).header } as *mut core::ffi::c_void,
                APA_SECTOR_SECTOR_ERROR,
                unsafe { (*clink).sector },
            );
        }
    }
    unsafe { (*clink).flags &= !APA_CACHE_FLAG_DIRTY };
    err
}

/// `apaCacheFlushDirty`.
pub fn apa_cache_flush_dirty(clink: *mut ApaCache) {
    if unsafe { (*clink).flags } & APA_CACHE_FLAG_DIRTY != 0 {
        apa_cache_transfer(clink, crate::APA_IO_MODE_WRITE as i32);
    }
}

/// `apaCacheFlushAllDirty`: journal dirty headers, flush the
/// journal, write the headers, reset the journal (upstream order).
pub fn apa_cache_flush_all_dirty(device: i32) -> i32 {
    let buf = cache_buf();
    let size = cache_size();
    let mut i = 1;
    while i < size + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).flags } & APA_CACHE_FLAG_DIRTY != 0 && unsafe { (*c).device } == device {
            let _ = crate::journal::apa_journal_write(c);
        }
        i += 1;
    }
    let _ = crate::journal::apa_journal_flush(device);
    let mut i = 1;
    while i < size + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).flags } & APA_CACHE_FLAG_DIRTY != 0 && unsafe { (*c).device } == device {
            apa_cache_transfer(c, crate::APA_IO_MODE_WRITE as i32);
        }
        i += 1;
    }
    crate::journal::apa_journal_reset(device)
}

/// `apaCacheGetHeader` (mode 0 = read through, nonzero = allocate
/// the slot without reading).
pub fn apa_cache_get_header(device: i32, sector: u32, mode: u32, result: &mut i32) -> *mut ApaCache {
    *result = 0;
    let buf = cache_buf();
    let size = cache_size();
    let mut clink: *mut ApaCache = core::ptr::null_mut();
    let mut i = 1;
    while i < size + 1 {
        let c = unsafe { buf.add(i as usize) };
        if unsafe { (*c).sector } == sector && unsafe { (*c).device } == device {
            clink = c;
            break;
        }
        i += 1;
    }
    if !clink.is_null() {
        if unsafe { (*clink).nused } == 0 {
            clink = apa_cache_unlink(clink);
        }
        unsafe { (*clink).nused += 1 };
        return clink;
    }
    let tail = unsafe { (*buf).tail };
    if tail == buf && unsafe { (*tail).next } == buf {
        unsafe {
            Kprintf(b"hdck: error: free buffer empty\n\0".as_ptr());
        }
    } else {
        clink = unsafe { (*buf).next };
        if unsafe { (*clink).flags } & APA_CACHE_FLAG_DIRTY != 0 {
            unsafe {
                Kprintf(b"hdck: error: dirty buffer allocated\n\0".as_ptr());
            }
        }
        unsafe {
            (*clink).flags = 0;
            (*clink).nused = 1;
            (*clink).device = device;
            (*clink).sector = sector;
        }
        clink = apa_cache_unlink(clink);
    }
    if clink.is_null() {
        *result = -ENOMEM;
        return core::ptr::null_mut();
    }
    if mode == 0 {
        let r = apa_cache_transfer(clink, crate::APA_IO_MODE_READ as i32);
        *result = r;
        if r < 0 {
            unsafe {
                (*clink).nused = 0;
                (*clink).device = -1;
            }
            apa_cache_link(cache_buf(), clink);
            return core::ptr::null_mut();
        }
    }
    clink
}

/// `apaCacheFree`.
///
/// `#[inline(never)]`: confining the body keeps its three
/// diagnostic literals single-sited (inlining it into every
/// `apa*` caller repeats the `lui` per literal and breaks
/// srxfixup HI16/LO16 pairing).
#[inline(never)]
pub fn apa_cache_free(clink: *mut ApaCache) {
    if clink.is_null() {
        unsafe {
            Kprintf(b"hdck: error: null buffer returned\n\0".as_ptr());
        }
        return;
    }
    if unsafe { (*clink).nused } == 0 {
        unsafe {
            Kprintf(b"hdck: error: unused cache returned\n\0".as_ptr());
        }
        return;
    }
    if unsafe { (*clink).flags } & APA_CACHE_FLAG_DIRTY != 0 {
        unsafe {
            Kprintf(b"hdck: error: dirty buffer returned\n\0".as_ptr());
        }
    }
    unsafe {
        (*clink).nused -= 1;
        if (*clink).nused == 0 {
            let tail = (*cache_buf()).tail;
            apa_cache_link(tail, clink);
        }
    }
}

/// `apaCacheAlloc` (slot without transfer; device/sector reset).
pub fn apa_cache_alloc() -> *mut ApaCache {
    let buf = cache_buf();
    let tail = unsafe { (*buf).tail };
    if tail == buf && unsafe { (*tail).next } == buf {
        unsafe {
            Kprintf(b"hdck: error: free buffer empty\n\0".as_ptr());
        }
        return core::ptr::null_mut();
    }
    let cnext = unsafe { (*buf).next };
    if unsafe { (*cnext).flags } & APA_CACHE_FLAG_DIRTY != 0 {
        unsafe {
            Kprintf(b"hdck: error: dirty buffer allocated\n\0".as_ptr());
        }
    }
    unsafe {
        (*cnext).nused = 1;
        (*cnext).flags = 0;
        (*cnext).device = -1;
        (*cnext).sector = u32::MAX;
    }
    apa_cache_unlink(cnext)
}
