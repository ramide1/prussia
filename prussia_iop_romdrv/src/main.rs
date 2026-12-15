//! `ROM_file_driver` IOP module (ps2sdk `iop/fs/romdrv` port,
//! v2.1): the `rom:` IOMAN device over the console ROM
//! filesystem (DEV2 boot ROM at `0xBFC00000` as unit 0, plus
//! up to 3 addable images), and the `romdrv`/`romdrvX` library
//! exports (`romAddDevice`/`romDelDevice`/`romGetDevice`).
//! Faithful transliteration; the BSS layout of
//! `RomdrvInternalData` matches upstream (sbv romdrv patch
//! compatibility).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o romdrv.irx
//! target/iop/release/prussia_iop_romdrv`.
//!
//! NOTE on statics access: via the `black_box` accessor below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{AddDrv, CpuResumeIntr, CpuSuspendIntr, DelDrv, RegisterLibraryEntries};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("ROM_file_driver", 2, 1);

/// Max ROM images.
const ROMDRV_MAX_IMAGES: usize = 4;
/// Max open files.
const ROMDRV_MAX_FILES: usize = 8;
/// `ROMDRV_ADD_FAILED`.
const ROMDRV_ADD_FAILED: i32 = -160;
/// `ROMDRV_DEL_FAILED`.
const ROMDRV_DEL_FAILED: i32 = -161;
/// `ROMDRV_ADD_BAD_IMAGE`.
const ROMDRV_ADD_BAD_IMAGE: i32 = -162;

/// errno values.
const ENOENT: i32 = 2;
/// EIO.
const EIO: i32 = 5;
/// ENXIO.
const ENXIO: i32 = 6;
/// EBADF.
const EBADF: i32 = 9;
/// ENOMEM.
const ENOMEM: i32 = 12;
/// EACCES.
const EACCES: i32 = 13;
/// EINVAL.
const EINVAL: i32 = 22;

/// `O_RDONLY`.
const O_RDONLY: i32 = 1;

/// `struct RomImg` (romdrv.h), 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RomImg {
    /// Image base.
    pub image_start: *const c_void,
    /// ROMDIR section start.
    pub romdir_start: *const c_void,
    /// ROMDIR section end.
    pub romdir_end: *const c_void,
}

const ROMIMG_EMPTY: RomImg = RomImg {
    image_start: core::ptr::null(),
    romdir_start: core::ptr::null(),
    romdir_end: core::ptr::null(),
};

/// `struct RomdirFileStat`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RomdirFileStat {
    /// ROMDIR entry pointer.
    pub romdirent: *const c_void,
    /// File data pointer.
    pub data: *const c_void,
    /// EXTINFO pointer.
    pub extinfo: *const c_void,
}

const STAT_EMPTY: RomdirFileStat = RomdirFileStat {
    romdirent: core::ptr::null(),
    data: core::ptr::null(),
    extinfo: core::ptr::null(),
};

/// `struct RomFileSlot`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RomFileSlot {
    /// Slot number.
    pub slot_num: i32,
    /// Read offset.
    pub offset: i32,
}

/// Internal state; field order matches upstream `RomdrvInternalData`.
#[repr(C)]
struct RomdrvInternalData {
    file_slots: [RomFileSlot; ROMDRV_MAX_FILES],
    images: [RomImg; ROMDRV_MAX_IMAGES],
    file_stats: [RomdirFileStat; ROMDRV_MAX_FILES],
}

static mut ROMDRV_DATA: RomdrvInternalData = RomdrvInternalData {
    file_slots: [RomFileSlot {
        slot_num: 0,
        offset: 0,
    }; ROMDRV_MAX_FILES],
    images: [ROMIMG_EMPTY; ROMDRV_MAX_IMAGES],
    file_stats: [STAT_EMPTY; ROMDRV_MAX_FILES],
};

fn data() -> *mut RomdrvInternalData {
    core::hint::black_box(core::ptr::addr_of_mut!(ROMDRV_DATA))
}

#[inline(always)]
fn rd_le16(p: *const u8) -> u16 {
    unsafe { (*p as u16) | ((*p.add(1) as u16) << 8) }
}
#[inline(always)]
fn rd_le32(p: *const u8) -> u32 {
    unsafe {
        (*p as u32)
            | ((*p.add(1) as u32) << 8)
            | ((*p.add(2) as u32) << 16)
            | ((*p.add(3) as u32) << 24)
    }
}

/// `RomDirEntry.size` at byte offset 12.
#[inline(always)]
fn entry_size(rec: *const u8) -> u32 {
    unsafe { rd_le32(rec.add(12)) }
}
/// `RomDirEntry.ExtInfoEntrySize` at byte offset 10.
#[inline(always)]
fn entry_ext_size(rec: *const u8) -> u16 {
    unsafe { rd_le16(rec.add(10)) }
}

/// Scan for a valid ROM filesystem image (upstream
/// `romGetImageStat`): magic `RESET\0\0` + bootstrap-size rule.
#[inline(never)]
fn rom_get_image_stat(start: *const u8, end: *const u8, out: *mut RomImg) -> *mut RomImg {
    unsafe {
        let mut offset: u32 = 0;
        let mut file = start;
        while (file as usize) < (end as usize) {
            let name0 = rd_le32(file);
            let name1 = rd_le32(file.add(4));
            let name2 = rd_le16(file.add(8));
            let size = entry_size(file);
            if name0 == 0x4553_4552
                && (name1 & 0xFF) == 0x54
                && (name1 >> 8) == 0 && (name1 >> 16) == 0 && (name1 >> 24) == 0
                && name2 == 0
                && ((size + 15) & !15) == offset
            {
                (*out).image_start = start as *const c_void;
                (*out).romdir_start = file as *const c_void;
                let romdir_size = entry_size(file.add(16));
                (*out).romdir_end = file.add(romdir_size as usize) as *const c_void;
                return out;
            }
            file = file.add(16);
            offset += 16;
        }
        (*out).image_start = core::ptr::null();
    }
    core::ptr::null_mut()
}

/// Locate a file in an image (upstream `GetFileStatFromImage`).
#[inline(never)]
fn get_file_stat_from_image(
    image: *const RomImg,
    filename: *const u8,
    stat: *mut RomdirFileStat,
) -> *mut RomdirFileStat {
    unsafe {
        // 12-byte name compare buffer (zero-padded)
        let mut name_temp = [0u8; 12];
        let mut i = 0usize;
        while i < 12 {
            let c = *filename.add(i);
            if c < 0x21 {
                break;
            }
            name_temp[i] = c;
            i += 1;
        }
        if (*image).romdir_start.is_null() {
            return core::ptr::null_mut();
        }
        let mut offset: u32 = 0;
        let mut ext_offset: u32 = 0;
        let mut entry = (*image).romdir_start as *const u8;
        loop {
            let n0 = rd_le32(entry);
            let n1 = rd_le32(entry.add(4));
            let n2 = rd_le16(entry.add(8));
            let t0 = rd_le32(name_temp.as_ptr());
            let t1 = rd_le32(name_temp.as_ptr().add(4));
            let t2 = rd_le16(name_temp.as_ptr().add(8));
            if n0 == t0 && n1 == t1 && n2 == t2 {
                (*stat).romdirent = entry as *const c_void;
                (*stat).data = (*image).image_start.add(offset as usize) as *const c_void;
                (*stat).extinfo = core::ptr::null();
                if entry_ext_size(entry) != 0 {
                    (*stat).extinfo = ((*image).romdir_end as *const u8).add(ext_offset as usize)
                        as *const c_void;
                }
                return stat;
            }
            offset += (entry_size(entry) + 15) & !15;
            ext_offset += entry_ext_size(entry) as u32;
            entry = entry.add(16);
            if rd_le32(entry) == 0 {
                break;
            }
        }
    }
    core::ptr::null_mut()
}

// --- library exports ---

/// `romAddDevice` (romdrv ordinal 4).
#[no_mangle]
pub extern "C" fn romAddDevice(unit: i32, image: *const c_void) -> i32 {
    unsafe {
        let d = data();
        if unit < 0 || unit as usize >= ROMDRV_MAX_IMAGES {
            return ROMDRV_ADD_FAILED;
        }
        let u = unit as usize;
        let mut oldstate: i32 = 0;
        CpuSuspendIntr(&mut oldstate);
        if (*d).images[u].image_start.is_null() {
            let start = image as *const u8;
            let end = start.add(0x8000);
            let out = (*d).images.as_mut_ptr().add(u);
            let r = rom_get_image_stat(start, end, out);
            CpuResumeIntr(oldstate);
            return if r.is_null() {
                ROMDRV_ADD_BAD_IMAGE
            } else {
                0
            };
        }
        CpuResumeIntr(oldstate);
    }
    ROMDRV_ADD_FAILED
}

/// `romDelDevice` (romdrv ordinal 5).
#[no_mangle]
pub extern "C" fn romDelDevice(unit: i32) -> i32 {
    unsafe {
        let d = data();
        if unit < 0 || unit as usize >= ROMDRV_MAX_IMAGES {
            return ROMDRV_DEL_FAILED;
        }
        let u = unit as usize;
        let mut oldstate: i32 = 0;
        CpuSuspendIntr(&mut oldstate);
        if !(*d).images[u].image_start.is_null() {
            (*d).images[u].image_start = core::ptr::null();
            CpuResumeIntr(oldstate);
            return 0;
        }
        CpuResumeIntr(oldstate);
    }
    ROMDRV_DEL_FAILED
}

/// `romGetDevice` (romdrvX; romdrv ordinal 6 with EXPORT_DEVICES).
#[no_mangle]
pub extern "C" fn romGetDevice(unit: i32) -> *const RomImg {
    unsafe {
        let d = data();
        if unit < 0 || unit as usize >= ROMDRV_MAX_IMAGES {
            return core::ptr::null();
        }
        let u = unit as usize;
        let mut oldstate: i32 = 0;
        CpuSuspendIntr(&mut oldstate);
        if !(*d).images[u].image_start.is_null() {
            let r = (*d).images.as_ptr().add(u);
            CpuResumeIntr(oldstate);
            return r;
        }
        CpuResumeIntr(oldstate);
    }
    core::ptr::null()
}

// --- device ops ---

extern "C" fn rom_open(fd: *mut IopFile, path: *const u8, mode: i32) -> i32 {
    unsafe {
        let d = data();
        let unit = (*fd).unit;
        if unit < 0 || unit as usize >= ROMDRV_MAX_IMAGES {
            return -ENXIO;
        }
        let image = (*d).images.as_ptr().add(unit as usize);
        if (*image).image_start.is_null() {
            return -ENXIO;
        }
        if mode != O_RDONLY {
            return -EACCES;
        }
        let mut oldstate: i32 = 0;
        CpuSuspendIntr(&mut oldstate);
        let mut slot_num = 0usize;
        while slot_num < ROMDRV_MAX_FILES {
            if (*d).file_stats.as_ptr().add(slot_num).read().data.is_null() {
                break;
            }
            slot_num += 1;
        }
        if slot_num >= ROMDRV_MAX_FILES {
            CpuResumeIntr(oldstate);
            return -ENOMEM;
        }
        let stat = (*d).file_stats.as_mut_ptr().add(slot_num);
        let found = get_file_stat_from_image(image, path, stat);
        CpuResumeIntr(oldstate);
        if !found.is_null() {
            (*d).file_slots.as_mut_ptr().add(slot_num).write(RomFileSlot {
                slot_num: slot_num as i32,
                offset: 0,
            });
            (*fd).privdata = (*d).file_slots.as_mut_ptr().add(slot_num) as *mut c_void;
            return 0;
        }
    }
    -ENOENT
}

extern "C" fn rom_close(fd: *mut IopFile) -> i32 {
    unsafe {
        let d = data();
        let slot = (*fd).privdata as *const RomFileSlot;
        let sn = (*slot).slot_num;
        if sn < 0 || sn as usize >= ROMDRV_MAX_FILES {
            return -EBADF;
        }
        let stat = (*d).file_stats.as_mut_ptr().add(sn as usize);
        if !(*stat).data.is_null() {
            (*stat).data = core::ptr::null();
            return 0;
        }
    }
    -EBADF
}

extern "C" fn rom_read(fd: *mut IopFile, buffer: *mut u8, size_in: i32) -> i32 {
    unsafe {
        let d = data();
        let slot = (*fd).privdata as *mut RomFileSlot;
        let stat = (*d).file_stats.as_ptr().add((*slot).slot_num as usize);
        let fsize = entry_size((*stat).romdirent as *const u8) as i32;
        let mut size = size_in;
        if fsize < (*slot).offset + size {
            size = fsize - (*slot).offset;
        }
        if size <= 0 {
            return 0;
        }
        core::ptr::copy_nonoverlapping(
            ((*stat).data as *const u8).add((*slot).offset as usize),
            buffer,
            size as usize,
        );
        (*slot).offset += size;
        size
    }
}

extern "C" fn rom_lseek(fd: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let d = data();
        let slot = (*fd).privdata as *mut RomFileSlot;
        let stat = (*d).file_stats.as_ptr().add((*slot).slot_num as usize);
        let size = entry_size((*stat).romdirent as *const u8) as i32;
        let new_offset = match whence {
            0 => offset,
            1 => (*slot).offset + offset,
            2 => size + offset,
            _ => return -EINVAL,
        };
        (*slot).offset = if size < new_offset { size } else { new_offset };
        (*slot).offset
    }
}

/// Zero-returning stub (`IOMAN_RETURN_VALUE(0)` upstream).
extern "C" fn rom_ret0_file(_fd: *mut IopFile) -> i32 {
    0
}
extern "C" fn rom_ret0_str(_fd: *mut IopFile, _name: *const u8) -> i32 {
    0
}
extern "C" fn rom_ret0_ioctl(_fd: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    0
}
extern "C" fn rom_ret0_dread(_fd: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    0
}
extern "C" fn rom_ret0_getstat(_fd: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    0
}
extern "C" fn rom_ret0_chstat(
    _fd: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    0
}
/// -EIO write stub.
extern "C" fn rom_write_eio(_fd: *mut IopFile, _buf: *const u8, _size: i32) -> i32 {
    -EIO
}

extern "C" fn rom_ret0_dev(_dev: *mut IopDevice) -> i32 {
    0
}

static ROM_OPS: IopDeviceOps = IopDeviceOps {
    init: rom_ret0_dev,
    deinit: rom_ret0_dev,
    format: rom_ret0_file,
    open: rom_open,
    close: rom_close,
    read: rom_read,
    write: rom_write_eio,
    lseek: rom_lseek,
    ioctl: rom_ret0_ioctl,
    remove: rom_ret0_str,
    mkdir: rom_ret0_str,
    rmdir: rom_ret0_str,
    dopen: rom_ret0_str,
    dclose: rom_ret0_file,
    dread: rom_ret0_dread,
    getstat: rom_ret0_getstat,
    chstat: rom_ret0_chstat,
};

static mut ROM_DEV: IopDevice = IopDevice {
    name: b"rom\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"ROM/Flash\0".as_ptr(),
    ops: core::ptr::addr_of!(ROM_OPS),
};

#[inline(never)]
fn romdrv_init() {
    unsafe {
        let d = data();
        let mut i = 0;
        while i < ROMDRV_MAX_IMAGES {
            *(*d).images.as_mut_ptr().add(i) = ROMIMG_EMPTY;
            i += 1;
        }
        let mut i = 0;
        while i < ROMDRV_MAX_FILES {
            *(*d).file_stats.as_mut_ptr().add(i) = STAT_EMPTY;
            *(*d).file_slots.as_mut_ptr().add(i) = RomFileSlot {
                slot_num: 0,
                offset: 0,
            };
            i += 1;
        }
        let out = (*d).images.as_mut_ptr();
        rom_get_image_stat(0xBFC0_0000 as *const u8, 0xBFC4_0000 as *const u8, out);
    }
}

extern "C" {
    /// `romdrv` v2.1 export table (asm below).
    static _exp_romdrv: IrxExportTable;
    /// `romdrvX` v1.1 export table (asm below).
    static _exp_romdrvX: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_romdrv))
}
#[inline(never)]
fn expx_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_romdrvX))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(expx_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        romdrv_init();
        let _ = DelDrv(b"rom\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(ROM_DEV) as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

// romdrv v2.1 + romdrvX v1.1 export tables (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_romdrv\n",
    "_exp_romdrv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0201\n",
    ".short 0\n",
    ".ascii \"romdrv\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word romAddDevice\n",
    ".word romDelDevice\n",
    ".word romGetDevice\n",
    ".word 0\n",
    ".globl _exp_romdrvX\n",
    "_exp_romdrvX:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"romdrvX\\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word romGetDevice\n",
    ".word 0\n",
);
