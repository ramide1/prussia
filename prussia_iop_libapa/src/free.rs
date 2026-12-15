//! Free-space accounting (`free.c`), loop-for-loop translation.

use crate::apa::apa_get_next_header;
use crate::cache::apa_cache_get_header;
use crate::{ApaDeviceInfo, APA_IO_MODE_READ, APA_SECTOR_MBR};
use prussia_iop_kernel::imports::Kprintf;

const MINSIZE: u32 = 0x3ffff;
const MAXSIZE: u32 = 0x1fffff;

fn calculate_free_space(free: &mut u32, mut sectors: u32) {
    if MAXSIZE < sectors {
        *free += sectors;
        return;
    }
    if *free & sectors == 0 {
        *free |= sectors;
        return;
    }
    sectors /= 2;
    while MINSIZE < sectors {
        *free |= sectors;
        sectors /= 2;
    }
}

/// `apaGetFreeSectors`.
pub fn apa_get_free_sectors(device: i32, free: &mut u32, deviceinfo: *const ApaDeviceInfo) -> i32 {
    let mut sectors: u32 = 0;
    *free = 0;
    let mut rv: i32 = 0;
    let mut clink = apa_cache_get_header(device, APA_SECTOR_MBR, APA_IO_MODE_READ, &mut rv);
    while !clink.is_null() {
        let (typ, len) = unsafe { ((*(*clink).header).typ, (*(*clink).header).length) };
        if typ == 0 {
            calculate_free_space(free, len);
        }
        sectors = sectors.wrapping_add(len);
        clink = apa_get_next_header(clink, &mut rv);
    }
    if rv == 0 {
        let info = unsafe { &*deviceinfo.add(device as usize) };
        let mut part_max = info.partition_max_size;
        // Upstream loop structure, kept verbatim:
        //   for(partMax = max; minsize < partMax; partMax = max)
        //     for(; minsize < partMax; partMax /= 2)
        //       if (fits) { calc; sectors += partMax; break; }
        //     if minsize >= partMax break;
        'outer: while MINSIZE < part_max {
            while MINSIZE < part_max {
                if sectors.wrapping_rem(part_max) == 0
                    && (sectors as u64).wrapping_add(part_max as u64) < info.total_lba as u64
                {
                    calculate_free_space(free, part_max);
                    sectors = sectors.wrapping_add(part_max);
                    break;
                }
                part_max /= 2;
            }
            if MINSIZE >= part_max {
                break 'outer;
            }
            part_max = info.partition_max_size;
        }
        unsafe {
            Kprintf(
                b"hdck: total = %08lx sectors, installable = %08lx sectors.\n\0".as_ptr(),
                sectors,
                *free,
            );
        }
    }
    rv
}
