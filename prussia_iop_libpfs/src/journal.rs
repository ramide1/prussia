//! PFS metadata journal (`journal.c`): write-ahead log of
//! dirty cache buffers replayed at mount.

use crate::cache::{inode_of, pfs_cache_alloc_clean, pfs_cache_free};
use crate::{
    PfsBlockDevice, PfsCache, PfsJournal, PfsMount, CACHE_DIRTY, CACHE_SEGD, CACHE_SEGI,
    IO_MODE_READ, IO_MODE_WRITE, PFS_BLOCK_SCALE, PFS_JOURNAL_MAGIC,
};
use core::ffi::c_void;
use prussia_iop_kernel::imports::Kprintf;

static mut JOURNAL_BUF: PfsJournal = PfsJournal {
    magic: 0,
    num: 0,
    checksum: 0,
    log: [crate::PfsJournalEntry {
        sector: 0,
        sub: 0,
        log_sector: 0,
    }; 127],
};

#[inline(never)]
pub fn journal_buf() -> *mut PfsJournal {
    core::hint::black_box(core::ptr::addr_of_mut!(JOURNAL_BUF))
}

/// `pfsJournalChecksum`: sum of words 2..256, low 16 bits.
#[inline(never)]
pub fn pfs_journal_checksum(header: *const c_void) -> i32 {
    let ptr = header as *const u32;
    let mut sum: u32 = 0;
    let mut i = 2;
    while i < 256 {
        sum = sum.wrapping_add(unsafe { *ptr.add(i) });
        i += 1;
    }
    (sum & 0xFFFF) as i32
}

/// `pfsJournalWrite`: stage every dirty buffer of the mount
/// into the log area, then flush the journal header. The
/// staging copy comes from the first cache buffer's data
/// area layout upstream (`clink->u.inode` of the first slot
/// is the raw staging pointer passed by `pfsCacheFlushAllDirty`
/// as `pfsCacheBuf+1` with `u.inode` of slot 0... in practice
/// the transfer source is the first slot's data pointer).
#[inline(never)]
pub fn pfs_journal_write(mount: *mut PfsMount, clink: *mut PfsCache, num_buffers: u32) {
    let jb = journal_buf();
    let mut log_sector: u32 = 2;
    let mut i = 0u32;
    while i < num_buffers {
        let c = unsafe { clink.add(i as usize) };
        let flags = unsafe { (*c).flags };
        if flags & CACHE_DIRTY != 0 && unsafe { (*c).mount } == mount {
            if flags & (CACHE_SEGD | CACHE_SEGI) != 0 {
                let inode = inode_of(c);
                let sum = crate::inode::pfs_inode_check_sum(inode);
                unsafe { (*inode).checksum = sum };
            }
            let idx = unsafe { (*jb).num } as usize;
            unsafe {
                (*jb).log[idx].sector = (*c).block << PFS_BLOCK_SCALE;
                (*jb).log[idx].sub = (*c).sub as u16;
                (*jb).log[idx].log_sector = log_sector as u16;
                (*jb).num += 1;
            }
        }
        log_sector += 2;
        i += 1;
    }

    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let log_sector_base = unsafe { (*mount).log.number << (*mount).sector_scale };
    let first_data = unsafe { (*clink).data };
    let ok = unsafe {
        ((*dev).transfer)(
            fd,
            first_data as *mut c_void,
            0,
            log_sector_base.wrapping_add(2),
            num_buffers.wrapping_mul(2),
            IO_MODE_WRITE,
        )
    } >= 0;
    if ok {
        let _ = pfs_journal_flush(mount);
    }
}

/// `pfsJournalReset`.
#[inline(never)]
pub fn pfs_journal_reset(mount: *mut PfsMount) -> i32 {
    let jb = journal_buf();
    unsafe {
        core::ptr::write_bytes(jb, 0, 1);
        (*jb).magic = PFS_JOURNAL_MAGIC;
        let dev = (*mount).block_dev;
        ((*dev).flush_cache)((*mount).fd);
        let sector = (*mount).log.number << (*mount).sector_scale;
        let rv = ((*dev).transfer)(
            (*mount).fd,
            jb as *mut c_void,
            0,
            sector,
            2,
            IO_MODE_WRITE,
        );
        ((*dev).flush_cache)((*mount).fd);
        rv
    }
}

/// `pfsJournalResetThis` (device/sector form, used by format).
#[inline(never)]
pub fn pfs_journal_reset_this(dev: *const PfsBlockDevice, fd: i32, sector: u32) -> i32 {
    let jb = journal_buf();
    unsafe {
        core::ptr::write_bytes(jb, 0, 1);
        (*jb).magic = PFS_JOURNAL_MAGIC;
        ((*dev).transfer)(fd, jb as *mut c_void, 0, sector, 2, IO_MODE_WRITE)
    }
}

/// `pfsJournalFlush`.
#[inline(never)]
pub fn pfs_journal_flush(mount: *mut PfsMount) -> i32 {
    let jb = journal_buf();
    unsafe {
        let dev = (*mount).block_dev;
        ((*dev).flush_cache)((*mount).fd);
        (*jb).checksum = pfs_journal_checksum(jb as *const c_void) as u16;
        let sector = (*mount).log.number << (*mount).sector_scale;
        let rv = ((*dev).transfer)(
            (*mount).fd,
            jb as *mut c_void,
            0,
            sector,
            2,
            IO_MODE_WRITE,
        );
        ((*dev).flush_cache)((*mount).fd);
        rv
    }
}

/// `pfsJournalRestore`: replay valid journal entries.
#[inline(never)]
pub fn pfs_journal_restore(mount: *mut PfsMount) -> i32 {
    let jb = journal_buf();
    let dev = unsafe { (*mount).block_dev };
    let fd = unsafe { (*mount).fd };
    let base_sector = unsafe { (*mount).log.number << (*mount).sector_scale };
    let mut rv = unsafe {
        ((*dev).transfer)(
            fd,
            jb as *mut c_void,
            0,
            base_sector,
            2,
            IO_MODE_READ,
        )
    };
    let valid = rv == 0
        && unsafe { (*jb).magic } == PFS_JOURNAL_MAGIC
        && unsafe { (*jb).checksum }
            == pfs_journal_checksum(jb as *const c_void) as u16;
    if !valid {
        unsafe {
            Kprintf(b"pfs: Error: cannot read log/invalid log\n\0".as_ptr())
        };
        return pfs_journal_reset(mount);
    }
    if unsafe { (*jb).num } == 0 {
        return pfs_journal_reset(mount);
    }

    let mut result: i32 = 0;
    let clink = pfs_cache_alloc_clean(&mut result);
    if clink.is_null() {
        return result;
    }
    let data = unsafe { (*clink).data };
    let num = unsafe { (*jb).num } as u32;
    let mut i = 0u32;
    while i < num {
        let entry = unsafe { (*jb).log[i as usize] };
        unsafe {
            Kprintf(
                b"pfs: Log overwrite %d:%08lx\n\0".as_ptr(),
                entry.sub as i32,
                entry.sector as i32,
            );
            rv = ((*dev).transfer)(
                fd,
                data as *mut c_void,
                0,
                base_sector.wrapping_add(entry.log_sector as u32),
                2,
                IO_MODE_READ,
            );
            if rv == 0 {
                ((*dev).transfer)(
                    fd,
                    data as *mut c_void,
                    entry.sub as u32,
                    entry.sector,
                    2,
                    IO_MODE_WRITE,
                );
            }
        }
        i += 1;
    }
    pfs_cache_free(clink);
    pfs_journal_reset(mount)
}
