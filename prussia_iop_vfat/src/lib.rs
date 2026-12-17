//! vfat filesystem library (ps2sdk `iop/fs/vfat` port): the FAT12/16/32
//! driver used by the USB mass-storage and IEEE 1394 disk drivers, over a
//! caller-supplied sector read/write interface.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev; FAT driver by
//! Marek Olejnik and Hermes). Port status:
//!
//! - `common` - shared definitions (`usbhd_common.h`).
//! - `scache` - the sector cache (`scache.c`).
//! - `fat` - FAT structures (`fat.h`).
//! - `fat_driver` - mount, cluster chains, directory parsing/iteration
//!   and file reads (`fat_driver.c`).
//! - `fat_write` - cluster allocation, FAT record updates,
//!   directory-space management and file writes (`fat_write.c`).
//! - `part_driver` - MBR parsing and partition mounting
//!   (`part_driver.c`).
//! - `fs_driver` - the iomanX filesystem device (`fs_driver.c`,
//!   IEEE1394_disk flavour: `devctl`/`ioctl2` are `EIO` stubs and the
//!   device name is supplied by the consumer).
//!
//! Every upstream vfat source file is now ported. The upstream
//! `BUILDING_USBHDFSD`-specific
//! compile-time flavour is out of scope (Prussia ports `usbmass_bd`
//! instead; see `prussia_iop_usbhdfsd`), as is the
//! `BUILDING_IEEE1394_DISK`-only `BLOCK_SIZE` of 16384 - consumers pass
//! their flavour's block size to [`scache::scache_init`].

#![no_std]

pub mod common;
pub mod fat;
pub mod fat_driver;
pub mod fat_write;
pub mod fs_driver;
pub mod part_driver;
pub mod scache;
