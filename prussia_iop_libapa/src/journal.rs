//! APA journal (`journal.c`): header-update journaling at
//! `APA_SECTOR_APAL` with per-header copies at
//! `APA_SECTOR_APAL_HEADERS`.
//!
//! Deviation: `apa_journal_write` stops recording once the
//! 126-slot journal is full (upstream increments `num`
//! unchecked into adjacent memory).

use crate::apa::apa_check_sum;
use crate::cache::{apa_cache_alloc, apa_cache_free};
use crate::{
    blkio_dma_transfer, blkio_flush_cache, ApaCache, ApaJournal, APA_SECTOR_APAL,
    APA_SECTOR_APAL_HEADERS, APAL_MAGIC, BLKIO_DIR_READ, BLKIO_DIR_WRITE,
};
use prussia_iop_kernel::imports::Kprintf;

const EIO: i32 = 5;

static mut JOURNAL_BUF: ApaJournal = ApaJournal { magic: 0, num: 0, sectors: [0; 126] };

#[inline(never)]
fn journal() -> *mut ApaJournal {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(JOURNAL_BUF) })
}

/// `apaJournalFlush`.
pub fn apa_journal_flush(device: i32) -> i32 {
    if blkio_flush_cache(device) != 0 {
        return -EIO;
    }
    if blkio_dma_transfer(device, journal() as *mut core::ffi::c_void, APA_SECTOR_APAL, 1, BLKIO_DIR_WRITE) != 0 {
        return -EIO;
    }
    if blkio_flush_cache(device) != 0 {
        return -EIO;
    }
    0
}

/// `apaJournalReset`.
pub fn apa_journal_reset(device: i32) -> i32 {
    unsafe {
        core::ptr::write_bytes(journal(), 0, 1);
        (*journal()).magic = APAL_MAGIC;
    }
    apa_journal_flush(device)
}

/// `apaJournalInit` (memory only).
pub fn apa_journal_init() {
    unsafe {
        core::ptr::write_bytes(journal(), 0, 1);
        (*journal()).magic = APAL_MAGIC;
    }
}

/// `apaJournalWrite`: checksum + journal-copy one dirty header.
pub fn apa_journal_write(clink: *mut ApaCache) -> i32 {
    let j = journal();
    let num = unsafe { (*j).num };
    if num < 0 || num >= 126 {
        return 0;
    }
    unsafe {
        (*(*clink).header).checksum = apa_check_sum((*clink).header) as u32;
    }
    let sector = ((num as u32) << 1) + APA_SECTOR_APAL_HEADERS;
    if blkio_dma_transfer(
        unsafe { (*clink).device },
        unsafe { (*clink).header } as *mut core::ffi::c_void,
        sector,
        2,
        BLKIO_DIR_WRITE,
    ) != 0
    {
        return -EIO;
    }
    unsafe {
        (*j).sectors[num as usize] = (*clink).sector;
        (*j).num += 1;
    }
    0
}

/// `apaJournalRestore`: replay journaled headers, then reset.
pub fn apa_journal_restore(device: i32) -> i32 {
    unsafe {
        Kprintf(b"hdck: checking log...\n\0".as_ptr());
    }
    let j = journal();
    let mut ret = if blkio_dma_transfer(device, j as *mut core::ffi::c_void, APA_SECTOR_APAL, 1, BLKIO_DIR_READ) != 0 {
        -EIO
    } else {
        0
    };
    if ret == 0 && unsafe { (*j).magic } == APAL_MAGIC {
        if unsafe { (*j).num } == 0 {
            // Upstream returns 0 here without touching the disk journal.
            return 0;
        }
        let clink = apa_cache_alloc();
        if clink.is_null() {
            return apa_journal_reset(device);
        }
        let mut sector = APA_SECTOR_APAL_HEADERS;
        let mut i = 0;
        while i < unsafe { (*j).num } {
            ret = if blkio_dma_transfer(device, unsafe { (*clink).header } as *mut core::ffi::c_void, sector, 2, BLKIO_DIR_READ) != 0 {
                -EIO
            } else {
                0
            };
            if ret != 0 {
                break;
            }
            let dest = unsafe { (*j).sectors[i as usize] };
            ret = if blkio_dma_transfer(device, unsafe { (*clink).header } as *mut core::ffi::c_void, dest, 2, BLKIO_DIR_WRITE) != 0 {
                -EIO
            } else {
                0
            };
            if ret != 0 {
                break;
            }
            sector += 2;
            i += 1;
        }
        apa_cache_free(clink);
    }
    apa_journal_reset(device)
}
