//! PFS superblock size helpers (`super.c`): zone-size
//! validation and bitmap sizing.

use prussia_iop_kernel::imports::Kprintf;

/// `pfsCheckZoneSize`: power of two within [2 KiB, 128 KiB].
#[inline(never)]
pub fn pfs_check_zone_size(zone_size: u32) -> i32 {
    if zone_size & zone_size.wrapping_sub(1) != 0
        || zone_size < 2 * 1024
        || zone_size > 128 * 1024
    {
        unsafe { Kprintf(b"pfs: Error: Invalid zone size\n\0".as_ptr()) };
        return 0;
    }
    1
}

/// `pfsGetBitmapSizeSectors`: sectors used by bitmaps for a
/// zone scale and partition size (upstream wordplay kept).
#[inline(never)]
pub fn pfs_get_bitmap_size_sectors(zone_scale: i32, part_size: u32) -> u32 {
    let mut zones = part_size >> zone_scale;
    let w = zones & 7;
    zones = (zones >> 3).wrapping_add(w);
    let w = zones & 511;
    (zones >> 9).wrapping_add(w)
}

/// `pfsGetBitmapSizeBlocks`: bitmap size in blocks/zones.
#[inline(never)]
pub fn pfs_get_bitmap_size_blocks(scale: u32, mainsize: u32) -> u32 {
    let a = pfs_get_bitmap_size_sectors(scale as i32, mainsize);
    let shifted = a >> scale;
    if a % (1u32 << scale) > 0 {
        shifted + 1
    } else {
        shifted
    }
}
