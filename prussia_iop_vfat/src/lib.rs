//! vfat filesystem library (ps2sdk `iop/fs/vfat` port): the FAT12/16/32
//! driver used by the USB mass-storage and IEEE 1394 disk drivers, over a
//! caller-supplied sector read/write interface.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev; FAT driver by
//! Marek Olejnik and Hermes). Port status:
//!
//! - `common` - shared definitions (`usbhd_common.h`).
//! - `scache` - the sector cache (`scache.c`).
//!
//! Still pending: `fat_driver` (`fat_driver.c`), `fs_driver`
//! (`fs_driver.c`), `fat_write` (`fat_write.c`) and `part_driver`
//! (`part_driver.c`). The upstream `BUILDING_USBHDFSD`-specific
//! compile-time flavour is out of scope (Prussia ports `usbmass_bd`
//! instead; see `prussia_iop_usbhdfsd`), as is the
//! `BUILDING_IEEE1394_DISK`-only `BLOCK_SIZE` of 16384 - consumers pass
//! their flavour's block size to [`scache::scache_init`].

#![no_std]
#![feature(asm_experimental_arch)]

pub mod common;
pub mod scache;
