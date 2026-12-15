//! `erom_file_driver` IOP module (ps2sdk `iop/fs/eromdrv`
//! port, based on the module from DVD Player 3.11, Academic
//! Free License 2.0 upstream): registers the plain ioman
//! device `erom:` over the expansion ROM (EROM) reached
//! through SSBUSC device 1. At load it reprograms the dev1
//! base/delay registers (direct MMIO at `0xBF801400` /
//! `0xBF80100C`, as upstream), probes the EROM header window
//! `0xBE080000..0xBE080400` for a known directory hash, and
//! only then registers; on probe failure it restores the
//! saved registers and refuses residency.
//!
//! File lookup is by upstream's 6-character name hash over a
//! linked list of hashed directory entries; reads de-obfuscate
//! by XORing the file bytes with the preceding XOR-data region
//! (upstream `erom_op_read` transliterated, including its
//! return-value quirk: when the current offset is past the XOR
//! region the initial negative `filesize_tmp` is still added
//! into the return value).
//!
//! Upstream table quirks preserved: `write` returns `-EIO`;
//! format/ioctl/remove/mkdir/rmdir/dopen/dclose/dread/
//! getstat/chstat return 0 stubs; only one file may be open
//! at a time (second open -> `-ENOMEM`); open requires unit 0
//! and a probed EROM (`-ENXIO` otherwise), strips leading
//! `@`/`&` name chars (toggling the internal magic flag);
//! `lseek` with a negative target wraps and clamps to the
//! file size. No bounds checks on the directory chain
//! (upstream trusts the probed header), as upstream.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! eromdrv.irx target/iop/release/prussia_iop_eromdrv`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, DelDrv, FreeSysMemory,
};
use prussia_iop_kernel::ioman::{
    EINVAL, EIO, IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("erom_file_driver", 1, 1);

/// `ENOENT` (errno.h).
const ENOENT: i32 = 2;
/// `ENXIO` (errno.h).
const ENXIO: i32 = 6;
/// `EBADF` (errno.h).
const EBADF: i32 = 9;
/// `ENOMEM` (errno.h).
const ENOMEM: i32 = 12;
/// SSBUSC dev1 base-address register (`0xBF801400`).
const DEV1_BASE_REG: u32 = 0xBF80_1400;
/// SSBUSC dev1 delay register (`0xBF80100C`).
const DEV1_DELAY_REG: u32 = 0xBF80_100C;
/// EROM probe window start (mapped once dev1 base = 0xBE000000).
const EROM_PROBE_START: u32 = 0xBE08_0000;
/// EROM probe window size in words (`0xBE080400 - 0xBE080000`).
const EROM_PROBE_WORDS: usize = 0x100;
/// `ALLOC_FIRST` (sysmem.h).
const ALLOC_FIRST: i32 = 0;
/// `FIO_SEEK_SET`.
const SEEK_SET: i32 = 0;
/// `FIO_SEEK_CUR`.
const SEEK_CUR: i32 = 1;
/// `FIO_SEEK_END`.
const SEEK_END: i32 = 2;

/// `erom_dentry_t` (upstream): one hashed directory entry.
#[repr(C)]
#[derive(Clone, Copy)]
struct EromDentry {
    m_filename_hash: u32,
    m_fileoffset_hash: u32,
    m_filesize_hash: u32,
    m_next_fileoffset_hash: u32,
    m_xordata_size_hash: u32,
}

/// `erom_info_t` (upstream): probe result.
#[repr(C)]
#[derive(Clone, Copy)]
struct EromInfo {
    m_erom_start: *const u8,
    m_erom_dentry_start: *const EromDentry,
}

/// `erom_fdpriv_t` (upstream): single-open file state.
#[repr(C)]
struct EromFdpriv {
    m_unused0: i32,
    m_cur_offset: i32,
    m_magic8: i32,
    m_file_offset: *const u8,
    m_file_size: u32,
    m_xordata_offset: *const u8,
    m_xordata_size: u32,
}

struct Inner {
    info: EromInfo,
    dentry: *const EromDentry,
    fdpriv: EromFdpriv,
}

static mut DATA: Inner = Inner {
    info: EromInfo {
        m_erom_start: core::ptr::null(),
        m_erom_dentry_start: core::ptr::null(),
    },
    dentry: core::ptr::null(),
    fdpriv: EromFdpriv {
        m_unused0: 0,
        m_cur_offset: 0,
        m_magic8: 0,
        m_file_offset: core::ptr::null(),
        m_file_size: 0,
        m_xordata_offset: core::ptr::null(),
        m_xordata_size: 0,
    },
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}
#[inline(never)]
fn fdpriv_ptr() -> *mut EromFdpriv {
    unsafe { core::ptr::addr_of_mut!((*data()).fdpriv) }
}

/// `get_string_hash` (upstream): hash of the first 6 name bytes
/// (NUL-terminated short names are zero-padded, as `strncpy`).
#[inline(never)]
fn get_string_hash(name: *const u8) -> u32 {
    unsafe {
        let mut nametmp = [0u8; 6];
        let mut stopped = false;
        let mut k = 0usize;
        while k < 6 {
            if stopped {
                *nametmp.as_mut_ptr().add(k) = 0;
            } else {
                let c = *name.add(k);
                *nametmp.as_mut_ptr().add(k) = c;
                if c == 0 {
                    stopped = true;
                }
            }
            k += 1;
        }
        let mut ret: i32 = 0;
        let mut i = 0usize;
        while i < 6 {
            let tmpval1 = *nametmp.as_ptr().add(i) as i32;
            let mut tmpval2 = tmpval1 - 64;
            if (tmpval1 - 65) as u32 >= 0xD {
                tmpval2 = 14;
                if tmpval1 != 0 {
                    tmpval2 = tmpval1 - 63;
                    if (*nametmp.as_ptr().add(i) as u8) < 0x4E {
                        tmpval2 = 28;
                        if tmpval1 != 32 {
                            tmpval2 = tmpval1 - 19;
                        }
                    }
                }
            }
            ret = ret.wrapping_mul(40).wrapping_add(tmpval2);
            i += 1;
        }
        ret as u32
    }
}

/// `get_val_from_hash0` (upstream): base-0x12 nibble decode.
#[inline(never)]
fn get_val_from_hash0(mut obfval: u32) -> i32 {
    let mut ret: u32 = 0;
    let mut i: u32 = 0;
    while i < 32 {
        let tmpval1 = obfval % 0x12;
        let tmpval2 = if tmpval1.wrapping_sub(1) >= 0xA {
            tmpval1.wrapping_sub(2) << i
        } else {
            tmpval1.wrapping_sub(1) << i
        };
        ret |= tmpval2;
        obfval /= 0x12;
        i += 4;
    }
    ret as i32
}

/// `get_val_from_hash1` (upstream): base-0x13 nibble decode.
#[inline(never)]
fn get_val_from_hash1(mut obfval: u32) -> i32 {
    let mut ret: u32 = 0;
    let mut i: u32 = 0;
    while i < 28 {
        let m = obfval % 0x13;
        let mut tmpval1 = m.wrapping_add(9);
        if m.wrapping_sub(1) >= 6 {
            tmpval1 = m.wrapping_sub(8);
        }
        ret |= tmpval1 << i;
        obfval /= 0x13;
        i += 4;
    }
    ret as i32
}

/// Pointer offset with upstream wrapping semantics.
#[inline(never)]
fn ptr_add(base: *const u8, off: i32) -> *const u8 {
    (base as usize).wrapping_add(off as usize) as *const u8
}

/// `get_erom_info` (upstream): scan the probe window copy for
/// a known directory hash (" @ A B" mutated through " C".." Z").
#[inline(never)]
fn get_erom_info(erom_start: *const u32, bufcount: usize) -> bool {
    unsafe {
        let d = data();
        let buf = AllocSysMemory(
            ALLOC_FIRST,
            (bufcount * 4) as i32,
            core::ptr::null_mut(),
        ) as *mut u32;
        if buf.is_null() {
            return false;
        }
        core::ptr::copy_nonoverlapping(erom_start, buf, bufcount);
        let mut tmpname = [b' ', b'@', b' ', b'A', b' ', b'B'];
        (*d).info.m_erom_start = core::ptr::null();
        (*d).info.m_erom_dentry_start = core::ptr::null();
        let mut c = b'C';
        while c < b'[' {
            let tp = tmpname.as_mut_ptr();
            *tp.add(1) = *tp.add(3);
            *tp.add(3) = *tp.add(5);
            *tp.add(5) = c;
            let string_hash = get_string_hash(tp);
            let mut i = 0usize;
            while i < bufcount && *buf.add(i) != string_hash {
                i += 1;
            }
            if i < bufcount {
                (*d).info.m_erom_start = erom_start as *const u8;
                (*d).info.m_erom_dentry_start = erom_start.add(i) as *const EromDentry;
                FreeSysMemory(buf as *mut c_void);
                return true;
            }
            c += 1;
        }
        FreeSysMemory(buf as *mut c_void);
        false
    }
}

/// `get_direntry_by_name` (upstream): walk the hashed chain.
#[inline(never)]
fn get_direntry_by_name(info: *const EromInfo, name: *const u8) -> *const EromDentry {
    unsafe {
        let mut res = (*info).m_erom_dentry_start;
        let string_hash = get_string_hash(name);
        while !res.is_null() && (*res).m_filename_hash != string_hash {
            let v = get_val_from_hash0((*res).m_next_fileoffset_hash);
            res = if v != 0 {
                ptr_add((*info).m_erom_start, v) as *const EromDentry
            } else {
                core::ptr::null()
            };
        }
        res
    }
}

/// `erom_op_close` (upstream): releases the single-open slot.
extern "C" fn erom_op_close(_f: *mut IopFile) -> i32 {
    unsafe {
        let d = data();
        if (*d).dentry.is_null() {
            return -EBADF;
        }
        (*d).dentry = core::ptr::null();
    }
    0
}

/// `erom_op_lseek` (upstream): wrapping/clamping seek.
extern "C" fn erom_op_lseek(f: *mut IopFile, pos: i32, mode: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut EromFdpriv;
        let offs_relative: i32 = match mode {
            SEEK_SET => 0,
            SEEK_CUR => (*privdata).m_cur_offset,
            SEEK_END => (*privdata).m_file_size as i32,
            _ => return -EINVAL,
        };
        let pos_plus_curpos = (pos as u32).wrapping_add(offs_relative as u32);
        (*privdata).m_cur_offset = if (*privdata).m_file_size >= pos_plus_curpos {
            pos_plus_curpos as i32
        } else {
            (*privdata).m_file_size as i32
        };
        (*privdata).m_cur_offset
    }
}

/// `erom_op_open` (upstream).
extern "C" fn erom_op_open(f: *mut IopFile, name: *const u8, _mode: i32) -> i32 {
    unsafe {
        if (*f).unit != 0 || (*data()).info.m_erom_start.is_null() {
            return -ENXIO;
        }
        let mut nm = name;
        let fp = fdpriv_ptr();
        while *nm == b'@' || *nm == b'&' {
            (*fp).m_magic8 ^= 1;
            nm = nm.add(1);
        }
        let d = data();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        if !(*d).dentry.is_null() {
            CpuResumeIntr(state);
            return -ENOMEM;
        }
        let info_ptr = core::ptr::addr_of!((*d).info);
        (*d).dentry = get_direntry_by_name(info_ptr, nm);
        CpuResumeIntr(state);
        if (*d).dentry.is_null() {
            return -ENOENT;
        }
        let entry = (*d).dentry;
        (*fp).m_unused0 = 0;
        (*fp).m_cur_offset = 0;
        (*fp).m_file_offset = ptr_add(
            (*info_ptr).m_erom_start,
            get_val_from_hash0((*entry).m_fileoffset_hash),
        );
        (*fp).m_xordata_size =
            (get_val_from_hash0((*entry).m_xordata_size_hash) as u32).wrapping_mul(4);
        (*fp).m_xordata_offset = ((*fp).m_file_offset as usize)
            .wrapping_sub((*fp).m_xordata_size as usize) as *const u8;
        (*fp).m_file_size = (get_val_from_hash1((*entry).m_filesize_hash) as u32) & 0x00FF_FFFF;
        (*f).privdata = fp as *mut c_void;
    }
    0
}

/// `erom_op_read` (upstream): XOR de-obfuscation read.
extern "C" fn erom_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let privdata = (*f).privdata as *mut EromFdpriv;
        if size < 0 {
            return -EINVAL;
        }
        let mut dstptr = ptr;
        let m_cur_offset = (*privdata).m_cur_offset;
        let m_file_size = (*privdata).m_file_size as i32;
        let mut size_tmp = if m_file_size - m_cur_offset < size {
            m_file_size - m_cur_offset
        } else {
            size
        };
        if size_tmp <= 0 {
            return size_tmp;
        }
        let m_xordata_size = (*privdata).m_xordata_size as i32;
        let mut filesize_tmp = m_xordata_size - m_cur_offset;
        if filesize_tmp > 0 {
            if filesize_tmp > size_tmp {
                filesize_tmp = size_tmp;
            }
            core::ptr::copy_nonoverlapping(
                (*privdata).m_xordata_offset.add(m_cur_offset as usize),
                dstptr,
                filesize_tmp as usize,
            );
            let mut srcptr = (*privdata).m_file_offset.add(m_cur_offset as usize);
            let srcptr_end = srcptr.add(filesize_tmp as usize);
            if (dstptr as u32) & 3 == (srcptr as u32) & 3 {
                while (srcptr as u32) & 3 != 0 {
                    *dstptr ^= *srcptr;
                    dstptr = dstptr.add(1);
                    srcptr = srcptr.add(1);
                }
                while (srcptr as usize) < ((srcptr_end as usize) & !3usize) {
                    let d = dstptr as *mut u32;
                    let s = srcptr as *const u32;
                    *d ^= *s;
                    srcptr = srcptr.add(4);
                    dstptr = dstptr.add(4);
                }
            }
            while (srcptr as usize) < (srcptr_end as usize) {
                *dstptr ^= *srcptr;
                dstptr = dstptr.add(1);
                srcptr = srcptr.add(1);
            }
            size_tmp -= filesize_tmp;
            (*privdata).m_cur_offset += filesize_tmp;
        }
        if size_tmp > 0 {
            core::ptr::copy_nonoverlapping(
                (*privdata).m_file_offset.add((*privdata).m_cur_offset as usize),
                dstptr,
                size_tmp as usize,
            );
            (*privdata).m_cur_offset += size_tmp;
        }
        size_tmp + filesize_tmp
    }
}

// Upstream `IOMAN_RETURN_VALUE` stubs.
extern "C" fn er_ret0_device(_device: *mut IopDevice) -> i32 {
    0
}
extern "C" fn er_ret0_file(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn er_ret_eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn er_ret0_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    0
}
extern "C" fn er_ret0_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    0
}
extern "C" fn er_ret0_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    0
}
extern "C" fn er_ret0_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    0
}
extern "C" fn er_ret0_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _statmask: u32,
) -> i32 {
    0
}

/// Upstream `erom_devops` table (plain ioman, 17 slots).
static ER_OPS: IopDeviceOps = IopDeviceOps {
    init: er_ret0_device,
    deinit: er_ret0_device,
    format: er_ret0_file,
    open: erom_op_open,
    close: erom_op_close,
    read: erom_op_read,
    write: er_ret_eio_write,
    lseek: erom_op_lseek,
    ioctl: er_ret0_ioctl,
    remove: er_ret0_str,
    mkdir: er_ret0_str,
    rmdir: er_ret0_str,
    dopen: er_ret0_str,
    dclose: er_ret0_file,
    dread: er_ret0_dread,
    getstat: er_ret0_getstat,
    chstat: er_ret0_chstat,
};

/// Upstream `erom_dev` (desc is the empty string).
static mut ER_DEVICE: IopDevice = IopDevice {
    name: b"erom\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"\0".as_ptr(),
    ops: core::ptr::addr_of!(ER_OPS),
};

#[inline(never)]
fn er_device_ptr() -> *const IopDevice {
    core::hint::black_box(core::ptr::addr_of!(ER_DEVICE))
}

/// Module entry (upstream `_start`): probe, else restore+quit.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let base_reg = DEV1_BASE_REG as *mut u32;
        let delay_reg = DEV1_DELAY_REG as *mut u32;
        let dev1_address = base_reg.read_volatile();
        let dev1_delay = delay_reg.read_volatile();
        base_reg.write_volatile(0xBE00_0000);
        delay_reg.write_volatile(0x18344F);
        let probe = EROM_PROBE_START as *const u32;
        let mut has_erom = get_erom_info(probe, EROM_PROBE_WORDS);
        if !has_erom {
            delay_reg.write_volatile(0x18244F);
            has_erom = get_erom_info(probe, EROM_PROBE_WORDS);
        }
        if !has_erom {
            delay_reg.write_volatile(dev1_delay);
            base_reg.write_volatile(dev1_address);
            return MODULE_NO_RESIDENT_END;
        }
        DelDrv(b"erom\0".as_ptr());
    }
    if unsafe { AddDrv(er_device_ptr() as *const c_void) } < 0 {
        MODULE_NO_RESIDENT_END
    } else {
        MODULE_RESIDENT_END
    }
}
