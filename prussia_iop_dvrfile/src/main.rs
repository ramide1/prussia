//! `DVRFILE` IOP module (ps2sdk `iop/dvrp/dvrfile` port, v1.1): the
//! file-system front end of the Digital Video Recorder. It registers five
//! translator devices (`dvr_pfs`, `dvr_hdd`, and in `fschk` mode
//! `dvr_hdck`, `dvr_fssk`, `dvr_fsck`) that rewrite `name` to
//! `<device><unit>:<name>` and forward every operation to the DVRP
//! through pvrdrv command/ack exchanges (0x1101-0x1119), using the
//! `SBUF`/`RBUF` bounce buffers for DMA.
//!
//! Transliteration of `dvrfile.c` (AFL 2.0, ps2dev). DVR hardware does
//! not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime (the `mi->newflags` updates after `MODULE_REMOVABLE_END`
//! are unreachable upstream anyway); the command block is
//! zero-initialised instead of left uninitialised on the stack; `sprintf`
//! of the translator names is a small local formatter for the two formats
//! upstream uses (`%s%d:%s` and `%s:%s`), and the C string routines are
//! local Rust helpers instead of sysclib imports; `DPRINTF`
//! diagnostics are omitted.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{
    add_ext_driver, IopDevice, IopDeviceOpsX, IopFile, IoxDirent, IoxStat,
};
use prussia_iop_kernel::imports::{CreateSema, DeleteSema, DelDrv, DelayThread, SignalSema, WaitSema};
use prussia_iop_rt::imports::{
    DvrdrvExecCmdAckComp, DvrdrvExecCmdAckDma2Comp, DvrdrvExecCmdAckDmaRecvComp,
    DvrdrvExecCmdAckDmaSendComp,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END};

irx_id!("DVRFILE", 1, 1);

/// `IOP_DT_FS`.
const IOP_DT_FS: u32 = 0x10;
/// `IOP_DT_FSEXT`.
const IOP_DT_FSEXT: u32 = 0x1000_0000;
/// `EUNSUP` (iomanX).
const EUNSUP: i32 = 134;
/// `EINVAL`.
const EINVAL: i32 = 22;
/// `EIO`.
const EIO: i32 = 5;
/// `EDOM`.
const EDOM: i32 = 33;

/// `drvdrv_exec_cmd_ack` (pvrdrv.h), 432 bytes.
#[repr(C, align(4))]
pub struct DrvdrvExecCmdAck {
    pub command: u16,
    pub input_word: [u16; 64],
    pub input_word_count: u32,
    pub status_4220_ack: u16,
    pub ack_status_ack: u16,
    pub output_word: [u16; 64],
    pub status_4228_ack: u32,
    pub status_4220_comp: u16,
    pub comp_status: u16,
    pub return_result_word: [u16; 64],
    pub status_4228_comp: u32,
    pub timeout: u32,
    pub input_buffer: *mut c_void,
    pub input_buffer_length: u32,
    pub output_buffer: *mut c_void,
    pub ack_status_ack2: i32,
    pub phase: i32,
}

impl DrvdrvExecCmdAck {
    const fn zeroed() -> Self {
        Self {
            command: 0,
            input_word: [0; 64],
            input_word_count: 0,
            status_4220_ack: 0,
            ack_status_ack: 0,
            output_word: [0; 64],
            status_4228_ack: 0,
            status_4220_comp: 0,
            comp_status: 0,
            return_result_word: [0; 64],
            status_4228_comp: 0,
            timeout: 0,
            input_buffer: core::ptr::null_mut(),
            input_buffer_length: 0,
            output_buffer: core::ptr::null_mut(),
            ack_status_ack2: 0,
            phase: 0,
        }
    }
}

// ---- state -------------------------------------------------------------

/// `SBUF`/`RBUF` are `int[32768]` upstream (128 KiB each, in BSS).
static mut SBUF: [u32; 32768] = [0; 32768];
static mut RBUF: [u32; 32768] = [0; 32768];
static mut SEMA_ID: i32 = -1;
static mut CURRENT_CHUNK_SIZE: i32 = 0x4000;

#[inline(never)]
unsafe fn sbufw() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(SBUF)) as *mut u32
}

#[inline(never)]
unsafe fn rbufw() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(RBUF)) as *mut u32
}

#[inline(never)]
unsafe fn sbufb() -> *mut u8 {
    sbufw() as *mut u8
}

#[inline(never)]
unsafe fn rbufb() -> *mut u8 {
    rbufw() as *mut u8
}

#[inline(never)]
unsafe fn sema() -> i32 {
    *core::hint::black_box(core::ptr::addr_of!(SEMA_ID))
}

#[inline(never)]
unsafe fn set_sema(v: i32) {
    *core::hint::black_box(core::ptr::addr_of_mut!(SEMA_ID)) = v;
}

#[inline(never)]
unsafe fn chunk_size() -> i32 {
    *core::hint::black_box(core::ptr::addr_of!(CURRENT_CHUNK_SIZE))
}

#[inline(never)]
unsafe fn set_chunk_size(v: i32) {
    *core::hint::black_box(core::ptr::addr_of_mut!(CURRENT_CHUNK_SIZE)) = v;
}

// ---- small C library helpers ------------------------------------------

#[inline(never)]
unsafe fn c_strlen(p: *const u8) -> usize {
    let mut n = 0;
    while *p.add(n) != 0 {
        n += 1;
    }
    n
}

#[inline(never)]
unsafe fn c_strcpy(dst: *mut u8, src: *const u8) -> *mut u8 {
    let mut i = 0;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
    dst
}

#[inline(never)]
unsafe fn c_strcmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0;
    loop {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return ca as i32 - cb as i32;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
}

#[inline(never)]
unsafe fn memcpy8(dst: *mut u8, src: *const u8, n: usize) {
    core::ptr::copy_nonoverlapping(src, dst, n);
}

#[inline(never)]
fn bswap32(val: u32) -> u32 {
    val.swap_bytes()
}

/// Write the decimal representation of `v`, return the end pointer.
#[inline(never)]
unsafe fn write_int(mut o: *mut u8, v: i32) -> *mut u8 {
    let mut digits = [0u8; 12];
    let mut n = 0;
    let mut neg = false;
    let mut x = v;
    if x < 0 {
        neg = true;
        x = -x;
    }
    loop {
        digits[n] = b'0' + (x % 10) as u8;
        n += 1;
        x /= 10;
        if x == 0 {
            break;
        }
    }
    if neg {
        *o = b'-';
        o = o.add(1);
    }
    while n > 0 {
        n -= 1;
        *o = digits[n];
        o = o.add(1);
    }
    o
}

/// `sprintf(out, "%s%d:%s", dev, unit, name)`.
#[inline(never)]
unsafe fn fmt_dev_unit_name(out: *mut u8, dev: *const u8, unit: i32, name: *const u8) {
    let mut o = c_strcpy(out, dev);
    o = o.add(c_strlen(dev));
    o = write_int(o, unit);
    *o = b':';
    o = o.add(1);
    c_strcpy(o, name);
}

/// `sprintf(out, "%s:%s", dev, name)`.
#[inline(never)]
unsafe fn fmt_dev_name(out: *mut u8, dev: *const u8, name: *const u8) {
    let mut o = c_strcpy(out, dev);
    o = o.add(c_strlen(dev));
    *o = b':';
    o = o.add(1);
    c_strcpy(o, name);
}

// ---- command exchange --------------------------------------------------

const CMD_COMP: u8 = 0;
const CMD_DMA_SEND: u8 = 1;
const CMD_DMA_RECV: u8 = 2;
const CMD_DMA2: u8 = 3;

#[inline(never)]
unsafe fn exec_cmd(kind: u8, cmdack: *mut DrvdrvExecCmdAck) -> i32 {
    let p = cmdack as *mut c_void;
    match kind {
        CMD_DMA_SEND => DvrdrvExecCmdAckDmaSendComp(p),
        CMD_DMA_RECV => DvrdrvExecCmdAckDmaRecvComp(p),
        CMD_DMA2 => DvrdrvExecCmdAckDma2Comp(p),
        _ => DvrdrvExecCmdAckComp(p),
    }
}

/// `check_cmdack_err`: returns `true` on error.
#[inline(never)]
unsafe fn check_err(kind: u8, cmdack: *mut DrvdrvExecCmdAck, retval: *mut i32) -> bool {
    if exec_cmd(kind, cmdack) != 0 {
        *retval = -EIO;
        return true;
    }
    if (*cmdack).comp_status != 0 {
        *retval = -EIO;
        return true;
    }
    *retval = (((*cmdack).return_result_word[0] as i32) << 16)
        + ((*cmdack).return_result_word[1] as i32);
    false
}

/// `CopySceStat`: big-endian DVRP stat block to `iox_stat_t`.
unsafe fn copy_sce_stat(stat: *mut IoxStat, dvrp: *const u8) {
    let w = dvrp as *const u32;
    (*stat).mode = bswap32(*w);
    (*stat).attr = bswap32(*w.add(1));
    (*stat).size = bswap32(*w.add(2));
    memcpy8((*stat).ctime.as_mut_ptr(), dvrp.add(12), 6);
    (*stat).ctime[6] = *dvrp.add(19);
    (*stat).ctime[7] = *dvrp.add(18);
    memcpy8((*stat).atime.as_mut_ptr(), dvrp.add(20), 6);
    (*stat).atime[6] = *dvrp.add(27);
    (*stat).atime[7] = *dvrp.add(26);
    memcpy8((*stat).mtime.as_mut_ptr(), dvrp.add(28), 6);
    (*stat).mtime[6] = *dvrp.add(35);
    (*stat).mtime[7] = *dvrp.add(34);
    (*stat).hisize = bswap32(*w.add(9));
    (*stat).private_0 = bswap32(*w.add(10));
    (*stat).private_1 = bswap32(*w.add(11));
    (*stat).private_2 = bswap32(*w.add(12));
    (*stat).private_3 = bswap32(*w.add(13));
    (*stat).private_4 = bswap32(*w.add(14));
    (*stat).private_5 = bswap32(*w.add(15));
}

// ---- translator helpers ------------------------------------------------

/// `sprintf(out, "%s%d:%s", f->device->name, f->unit, name)`.
unsafe fn translate(f: *mut IopFile, name: *const u8, out: *mut u8) {
    fmt_dev_unit_name(out, (*(*f).device).name, (*f).unit, name);
}

// ---- translator wrappers ----------------------------------------------

extern "C" fn tr_chdir(f: *mut IopFile, name: *const u8) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, name, buf.as_mut_ptr());
        dvrf_df_chdir(f, buf.as_ptr())
    }
}

extern "C" fn tr_chstat(f: *mut IopFile, name: *const u8, stat: *mut IoxStat, mask: u32) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, name, buf.as_mut_ptr());
        dvrf_df_chstat(f, buf.as_ptr(), stat, mask)
    }
}

extern "C" fn tr_devctl(
    f: *mut IopFile,
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    let mut nb = [0u8; 1040];
    unsafe {
        translate(f, name, nb.as_mut_ptr());
        dvrf_df_devctl(f, nb.as_ptr(), cmd, arg, arglen, buf, buflen)
    }
}

extern "C" fn tr_dopen(f: *mut IopFile, path: *const u8) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, path, buf.as_mut_ptr());
        dvrf_df_dopen(f, buf.as_ptr())
    }
}

extern "C" fn tr_format(
    f: *mut IopFile,
    dev: *const u8,
    blockdev: *const u8,
    arg: *mut c_void,
    arglen: i32,
) -> i32 {
    let mut db = [0u8; 1040];
    unsafe {
        if c_strcmp((*(*f).device).name, b"dvr_hdd\0".as_ptr()) != 0 {
            fmt_dev_name(db.as_mut_ptr(), (*(*f).device).name, dev);
            *(arg as *mut u32) = bswap32(*(arg as *mut u32));
        } else {
            fmt_dev_unit_name(db.as_mut_ptr(), (*(*f).device).name, (*f).unit, dev);
        }
        dvrf_df_format(f, db.as_ptr(), blockdev, arg, arglen)
    }
}

extern "C" fn tr_getstat(f: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, name, buf.as_mut_ptr());
        dvrf_df_getstat(f, buf.as_ptr(), stat)
    }
}

extern "C" fn tr_mkdir(f: *mut IopFile, path: *const u8, mode: i32) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, path, buf.as_mut_ptr());
        dvrf_df_mkdir(f, buf.as_ptr(), mode)
    }
}

extern "C" fn tr_mount(
    f: *mut IopFile,
    fsname: *const u8,
    devname: *const u8,
    flag: i32,
    arg: *mut c_void,
    arglen: i32,
) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, fsname, buf.as_mut_ptr());
        dvrf_df_mount(f, buf.as_ptr(), devname, flag, arg, arglen)
    }
}

extern "C" fn tr_open(f: *mut IopFile, name: *const u8, flags: i32, mode: i32) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, name, buf.as_mut_ptr());
        dvrf_df_open(f, buf.as_ptr(), flags, mode)
    }
}

extern "C" fn tr_readlink(f: *mut IopFile, path: *const u8, buf: *mut u8, buflen: u32) -> i32 {
    let mut nb = [0u8; 1040];
    unsafe {
        translate(f, path, nb.as_mut_ptr());
        dvrf_df_readlink(f, nb.as_ptr(), buf, buflen)
    }
}

extern "C" fn tr_remove(f: *mut IopFile, name: *const u8) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, name, buf.as_mut_ptr());
        dvrf_df_remove(f, buf.as_ptr())
    }
}

extern "C" fn tr_rename(f: *mut IopFile, old: *const u8, new_1: *const u8) -> i32 {
    let mut ob = [0u8; 1040];
    let mut nb = [0u8; 1040];
    unsafe {
        translate(f, old, ob.as_mut_ptr());
        translate(f, new_1, nb.as_mut_ptr());
        dvrf_df_rename(f, ob.as_ptr(), nb.as_ptr())
    }
}

extern "C" fn tr_rmdir(f: *mut IopFile, path: *const u8) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, path, buf.as_mut_ptr());
        dvrf_df_rmdir(f, buf.as_ptr())
    }
}

extern "C" fn tr_symlink(f: *mut IopFile, old: *const u8, new_1: *const u8) -> i32 {
    let mut ob = [0u8; 1040];
    let mut nb = [0u8; 1040];
    unsafe {
        translate(f, old, ob.as_mut_ptr());
        translate(f, new_1, nb.as_mut_ptr());
        dvrf_df_symlink(f, ob.as_ptr(), nb.as_ptr())
    }
}

extern "C" fn tr_sync(f: *mut IopFile, dev: *const u8, flag: i32) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, dev, buf.as_mut_ptr());
        dvrf_df_sync(f, buf.as_ptr(), flag)
    }
}

extern "C" fn tr_umount(f: *mut IopFile, fsname: *const u8) -> i32 {
    let mut buf = [0u8; 1040];
    unsafe {
        translate(f, fsname, buf.as_mut_ptr());
        dvrf_df_umount(f, buf.as_ptr())
    }
}

// ---- device operations -------------------------------------------------

extern "C" fn dvrf_df_init(_f: *mut IopDevice) -> i32 {
    unsafe {
        if sema() >= 0 {
            return 0;
        }
        let mut param = prussia_iop_kernel::sema::IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        let id = CreateSema(&mut param as *mut _ as *const c_void);
        if id < 0 {
            return -1;
        }
        set_sema(id);
    }
    0
}

extern "C" fn dvrf_df_exit(_f: *mut IopDevice) -> i32 {
    unsafe {
        if sema() < 0 {
            return 0;
        }
        if DeleteSema(sema()) != 0 {
            return -1;
        }
        set_sema(-1);
    }
    0
}

extern "C" fn dvrf_df_chdir(_f: *mut IopFile, name: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, name);
        cmdack.command = 0x1101;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(name) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_chstat(
    _f: *mut IopFile,
    name: *const u8,
    stat: *mut IoxStat,
    statmask: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = statmask;
        c_strcpy(sb8.add(4), name);
        cmdack.command = 0x1102;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_word_count = 2;
        cmdack.input_buffer_length = (c_strlen(name) + 5) as u32;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA2, &mut cmdack, &mut retval) {
            copy_sce_stat(stat, rbufb());
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_close(f: *mut IopFile) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        cmdack.command = 0x1103;
        let fd = (*f).privdata as i32;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word_count = 2;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_COMP, &mut cmdack, &mut retval) {
            retval = 0;
            (*f).privdata = core::ptr::null_mut();
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_dclose(f: *mut IopFile) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        cmdack.command = 0x1104;
        let fd = (*f).privdata as i32;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word_count = 2;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_COMP, &mut cmdack, &mut retval) {
            retval = 0;
            (*f).privdata = core::ptr::null_mut();
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_devctl(
    _f: *mut IopFile,
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        if cmd == 0x5065 {
            if (*(arg as *const u32) & 0x7F) != 0 {
                retval = -EINVAL;
            } else if *(arg as *const i32) <= 0x20000 {
                set_chunk_size(*(arg as *const u32) as i32);
            } else {
                retval = -EDOM;
            }
            SignalSema(sema());
            return retval;
        }
        let argoffset = arglen + 16;
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = bswap32(argoffset);
        *sb.add(1) = bswap32(cmd as u32);
        *sb.add(2) = bswap32(buflen);
        *sb.add(3) = bswap32(arglen);
        memcpy8(sb8.add(16), arg as *const u8, arglen as usize);
        let nameoff = argoffset as usize;
        c_strcpy(sb8.add(nameoff), name);
        cmdack.input_buffer_length = (argoffset + c_strlen(name) as u32) + 1;
        cmdack.command = 0x1105;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 30_000_000;
        if !check_err(CMD_DMA2, &mut cmdack, &mut retval) {
            if retval == 0 && !buf.is_null() {
                memcpy8(buf as *mut u8, cmdack.output_buffer as *const u8, buflen as usize);
            }
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_dopen(f: *mut IopFile, path: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, path);
        cmdack.command = 0x1106;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(path) + 1) as u32;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA_SEND, &mut cmdack, &mut retval) {
            if retval >= 0 {
                (*f).privdata = retval as *mut c_void;
            }
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_dread(f: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        cmdack.command = 0x1107;
        let fd = (*f).privdata as i32;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word_count = 2;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA_RECV, &mut cmdack, &mut retval) {
            memcpy8(
                buf as *mut u8,
                rbufb(),
                core::mem::size_of::<IoxDirent>(),
            );
            let s = core::ptr::addr_of_mut!((*buf).stat);
            (*s).mode = bswap32((*s).mode);
            (*s).attr = bswap32((*s).attr);
            (*s).size = bswap32((*s).size);
            (*s).hisize = bswap32((*s).hisize);
            (*s).private_0 = bswap32((*s).private_0);
            (*s).private_1 = bswap32((*s).private_1);
            (*s).private_2 = bswap32((*s).private_2);
            (*s).private_3 = bswap32((*s).private_3);
            (*s).private_4 = bswap32((*s).private_4);
            (*s).private_5 = bswap32((*s).private_5);
            for t in [
                core::ptr::addr_of_mut!((*s).ctime) as *mut u8,
                core::ptr::addr_of_mut!((*s).atime) as *mut u8,
                core::ptr::addr_of_mut!((*s).mtime) as *mut u8,
            ] {
                let tmp = *t.add(6);
                *t.add(6) = *t.add(7);
                *t.add(7) = tmp;
            }
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_format(
    _f: *mut IopFile,
    dev: *const u8,
    blockdev: *const u8,
    arg: *mut c_void,
    arglen: i32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let dev_len = (c_strlen(dev) + 13) as u32;
        let blockdev_len = c_strlen(blockdev) as u32;
        let arg_offset = dev_len + blockdev_len + 1;
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb.add(1) = bswap32(arg_offset);
        *sb = bswap32(dev_len);
        *sb.add(2) = bswap32(arglen as u32);
        c_strcpy(sb8.add(12), dev);
        c_strcpy(sb8.add(dev_len as usize), blockdev);
        memcpy8(
            sb8.add(arg_offset as usize),
            arg as *const u8,
            arglen as usize,
        );
        cmdack.command = 0x1108;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = arg_offset + arglen as u32;
        cmdack.timeout = 3_600_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_getstat(_f: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, name);
        cmdack.command = 0x1109;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(name) + 1) as u32;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA2, &mut cmdack, &mut retval) {
            copy_sce_stat(stat, rbufb());
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_ioctl(f: *mut IopFile, cmd: i32, param: *mut c_void) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let fd = (*f).privdata as i32;
        cmdack.command = 0x110A;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word[2] = ((cmd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[3] = cmd as u16;
        cmdack.input_word[4] = (((param as u32) >> 16) & 0xFFFF) as u16;
        cmdack.input_word[5] = (param as u32) as u16;
        cmdack.input_word_count = 6;
        cmdack.timeout = 10_000_000;
        check_err(CMD_COMP, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_ioctl2(
    f: *mut IopFile,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let fd = (*f).privdata as i32;
        let sb = sbufw();
        *sb.add(1) = bswap32(cmd as u32);
        *sb.add(2) = bswap32(buflen);
        *sb = bswap32(fd as u32);
        *sb.add(3) = bswap32(arglen);
        memcpy8((sb as *mut u8).add(0x10), arg as *const u8, arglen as usize);
        cmdack.command = 0x110B;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = arglen + 16;
        cmdack.input_word_count = 0;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA2, &mut cmdack, &mut retval) {
            memcpy8(buf as *mut u8, rbufb(), buflen as usize);
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_lseek(f: *mut IopFile, offset: i32, mode: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let fd = (*f).privdata as i32;
        cmdack.command = 0x110C;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word[2] = ((offset >> 16) & 0xFFFF) as u16;
        cmdack.input_word[3] = offset as u16;
        cmdack.input_word[4] = ((mode >> 16) & 0xFFFF) as u16;
        cmdack.input_word[5] = mode as u16;
        cmdack.input_word_count = 6;
        cmdack.timeout = 10_000_000;
        check_err(CMD_COMP, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_lseek64(f: *mut IopFile, offset: i64, whence: i32) -> i64 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval: i64 = 0;
    unsafe {
        WaitSema(sema());
        let fd = (*f).privdata as i32;
        cmdack.command = 0x110D;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word[2] = ((offset >> 48) & 0xFFFF) as u16;
        cmdack.input_word[3] = ((offset >> 32) & 0xFFFF) as u16;
        cmdack.input_word[4] = ((offset >> 16) & 0xFFFF) as u16;
        cmdack.input_word[5] = offset as u16;
        cmdack.input_word[6] = ((whence >> 16) & 0xFFFF) as u16;
        cmdack.input_word[7] = whence as u16;
        cmdack.input_word_count = 8;
        cmdack.timeout = 10_000_000;
        let mut rretval = 0;
        if check_err(CMD_COMP, &mut cmdack, &mut rretval) {
            retval = rretval as i64;
        } else {
            retval = ((cmdack.return_result_word[0] as i64) << 48)
                | ((cmdack.return_result_word[1] as i64) << 32)
                | ((cmdack.return_result_word[2] as i64) << 16)
                | (cmdack.return_result_word[3] as i64);
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_mkdir(_f: *mut IopFile, path: *const u8, mode: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        *sb = bswap32(mode as u32);
        c_strcpy((sb as *mut u8).add(4), path);
        cmdack.command = 0x110E;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(path) + 5) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_mount(
    _f: *mut IopFile,
    fsname: *const u8,
    devname: *const u8,
    flag: i32,
    arg: *mut c_void,
    arglen: i32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = bswap32(flag as u32);
        let fsname_len = (c_strlen(fsname) + 17) as u32;
        let devname_len = c_strlen(devname) as u32;
        let arg_offs = fsname_len + devname_len + 1;
        *sb.add(2) = bswap32(arg_offs);
        *sb.add(1) = bswap32(fsname_len);
        *sb.add(3) = bswap32(arglen as u32);
        c_strcpy(sb8.add(16), fsname);
        c_strcpy(sb8.add(fsname_len as usize), devname);
        memcpy8(
            sb8.add(arg_offs as usize),
            arg as *const u8,
            arglen as usize,
        );
        cmdack.command = 0x110F;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_word_count = 0;
        cmdack.input_buffer_length = arg_offs + arglen as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_open(f: *mut IopFile, name: *const u8, flags: i32, mode: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = bswap32(flags as u32);
        let mode_ = (mode as u16).swap_bytes();
        memcpy8(sb8.add(4), &mode_ as *const u16 as *const u8, 2);
        c_strcpy(sb8.add(6), name);
        cmdack.command = 0x1110;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(name) + 7) as u32;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA_SEND, &mut cmdack, &mut retval) {
            if retval >= 0 {
                (*f).privdata = retval as *mut c_void;
            }
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval;
    unsafe {
        let mut total_read: i32 = 0;
        let mut unaligned_size = 0;
        if (ptr as u32 & 3) != 0 {
            unaligned_size = (4 - (ptr as u32 & 3)) as i32;
        }
        WaitSema(sema());
        let mut out_buf = ptr as *mut u8;
        let fd = (*f).privdata as i32;
        let mut remain_size = size;
        cmdack.command = 0x1111;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word_count = 4;
        cmdack.timeout = 10_000_000;
        loop {
            if remain_size <= 0 {
                break;
            }
            let mut chunk = chunk_size();
            if remain_size < chunk_size() {
                chunk = remain_size;
            }
            if unaligned_size != 0 {
                chunk = unaligned_size;
            }
            cmdack.input_word[2] = ((chunk >> 16) & 0xFFFF) as u16;
            cmdack.input_word[3] = chunk as u16;
            if (chunk & 0x7F) != 0 || unaligned_size != 0 {
                cmdack.output_buffer = rbufb() as *mut c_void;
            } else {
                cmdack.output_buffer = out_buf as *mut c_void;
            }
            let mut read_size = 0;
            if check_err(CMD_DMA_RECV, &mut cmdack, &mut read_size) {
                retval = read_size;
                SignalSema(sema());
                return retval;
            }
            if (chunk & 0x7F) != 0 || unaligned_size != 0 {
                memcpy8(out_buf, rbufb(), chunk as usize);
                unaligned_size = 0;
            }
            if read_size <= 0 {
                break;
            }
            remain_size -= read_size;
            out_buf = out_buf.add(read_size as usize);
            total_read += read_size;
        }
        retval = total_read;
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_readlink(
    _f: *mut IopFile,
    path: *const u8,
    buf: *mut u8,
    buflen: u32,
) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        *sb = bswap32(buflen);
        c_strcpy((sb as *mut u8).add(4), path);
        cmdack.input_buffer_length = (c_strlen(path) + 5) as u32;
        cmdack.command = 0x1112;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.output_buffer = rbufb() as *mut c_void;
        cmdack.timeout = 10_000_000;
        if !check_err(CMD_DMA2, &mut cmdack, &mut retval) {
            memcpy8(buf, rbufb(), buflen as usize);
        }
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_remove(_f: *mut IopFile, name: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, name);
        cmdack.command = 0x1113;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(name) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_rename(_f: *mut IopFile, old: *const u8, new_1: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let old_len = c_strlen(old);
        let new_offs = old_len + 5;
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = bswap32(new_offs as u32);
        c_strcpy(sb8.add(4), old);
        c_strcpy(sb8.add(new_offs), new_1);
        cmdack.command = 0x1114;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (new_offs + c_strlen(new_1) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_rmdir(_f: *mut IopFile, path: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, path);
        cmdack.command = 0x1115;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(path) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_symlink(_f: *mut IopFile, old: *const u8, new_1: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let old_len = c_strlen(old);
        let new_offs = old_len + 5;
        let sb = sbufw();
        let sb8 = sb as *mut u8;
        *sb = bswap32(new_offs as u32);
        c_strcpy(sb8.add(4), old);
        c_strcpy(sb8.add(new_offs), new_1);
        cmdack.command = 0x1116;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (new_offs + c_strlen(new_1) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_sync(_f: *mut IopFile, dev: *const u8, flag: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufw();
        *sb = bswap32(flag as u32);
        c_strcpy((sb as *mut u8).add(4), dev);
        cmdack.command = 0x1117;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(dev) + 5) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_umount(_f: *mut IopFile, fsname: *const u8) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        WaitSema(sema());
        let sb = sbufb();
        c_strcpy(sb, fsname);
        cmdack.command = 0x1118;
        cmdack.input_word_count = 0;
        cmdack.input_buffer = sb as *mut c_void;
        cmdack.input_buffer_length = (c_strlen(fsname) + 1) as u32;
        cmdack.timeout = 10_000_000;
        check_err(CMD_DMA_SEND, &mut cmdack, &mut retval);
        SignalSema(sema());
    }
    retval
}

extern "C" fn dvrf_df_write(f: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    let mut cmdack = DrvdrvExecCmdAck::zeroed();
    let mut retval = 0;
    unsafe {
        let mut total_write: i32 = 0;
        let mut in_buffer = ptr as *mut u8;
        let mut unaligned_size = 0;
        if (ptr as u32 & 3) != 0 {
            unaligned_size = (4 - (ptr as u32 & 3)) as i32;
            memcpy8(rbufb(), ptr, unaligned_size as usize);
        }
        WaitSema(sema());
        let fd = (*f).privdata as i32;
        let mut remain_size = size;
        cmdack.command = 0x1119;
        cmdack.input_word[0] = ((fd >> 16) & 0xFFFF) as u16;
        cmdack.input_word[1] = fd as u16;
        cmdack.input_word_count = 4;
        cmdack.timeout = 10_000_000;
        while remain_size > 0 {
            let mut chunk = chunk_size() as u32;
            if remain_size < chunk_size() {
                chunk = remain_size as u32;
            }
            if unaligned_size != 0 {
                chunk = unaligned_size as u32;
            }
            cmdack.input_word[2] = ((chunk >> 16) & 0xFFFF) as u16;
            cmdack.input_word[3] = chunk as u16;
            if unaligned_size != 0 {
                cmdack.input_buffer = rbufb() as *mut c_void;
                unaligned_size = 0;
            } else {
                cmdack.input_buffer = in_buffer as *mut c_void;
            }
            cmdack.input_buffer_length = chunk;
            if check_err(CMD_DMA_SEND, &mut cmdack, &mut retval) {
                SignalSema(sema());
                return retval;
            }
            if retval <= 0 {
                SignalSema(sema());
                return retval;
            }
            remain_size -= retval;
            in_buffer = in_buffer.add(retval as usize);
            total_write += retval;
        }
        retval = total_write;
        SignalSema(sema());
    }
    retval
}

// ---- translator ops table ---------------------------------------------

static TRANSLATOR_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: dvrf_df_init,
    deinit: dvrf_df_exit,
    format: tr_format,
    open: tr_open,
    close: dvrf_df_close,
    read: dvrf_df_read,
    write: dvrf_df_write,
    lseek: dvrf_df_lseek,
    ioctl: dvrf_df_ioctl,
    remove: tr_remove,
    mkdir: tr_mkdir,
    rmdir: tr_rmdir,
    dopen: tr_dopen,
    dclose: dvrf_df_dclose,
    dread: dvrf_df_dread,
    getstat: tr_getstat,
    chstat: tr_chstat,
    rename: tr_rename,
    chdir: tr_chdir,
    sync: tr_sync,
    mount: tr_mount,
    umount: tr_umount,
    lseek64: dvrf_df_lseek64,
    devctl: tr_devctl,
    symlink: tr_symlink,
    readlink: tr_readlink,
    ioctl2: dvrf_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor over 'static literals and the immutable
// ops table.
unsafe impl Sync for DevWrapper {}

macro_rules! translator_dev {
    ($item:ident, $name:expr, $desc:expr) => {
        static $item: DevWrapper = DevWrapper(IopDevice {
            name: $name.as_ptr(),
            device_type: IOP_DT_FS | IOP_DT_FSEXT,
            version: 1,
            desc: $desc.as_ptr(),
            ops: &TRANSLATOR_OPS as *const IopDeviceOpsX
                as *const prussia_iop_kernel::ioman::IopDeviceOps,
        });
    };
}

translator_dev!(DVRPFS, b"dvr_pfs\0", b"PFS Driver for DVR\0");
translator_dev!(DVRHDD, b"dvr_hdd\0", b"HDD Driver for DVR\0");
translator_dev!(DVRHDCK, b"dvr_hdck\0", b"HDCK Driver for DVR\0");
translator_dev!(DVRFSSK, b"dvr_fssk\0", b"FSSK Driver for DVR\0");
translator_dev!(DVRFSCK, b"dvr_fsck\0", b"FSCK Driver for DVR\0");

// One accessor per device: the static address is materialised inside the
// function body so the lui/addiu pair stays adjacent (srxfixup IRX1).
#[inline(never)]
fn pfs_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRPFS.0) })
}

#[inline(never)]
fn hdd_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRHDD.0) })
}

#[inline(never)]
fn hdck_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRHDCK.0) })
}

#[inline(never)]
fn fssk_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRFSSK.0) })
}

#[inline(never)]
fn fsck_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(DVRFSCK.0) })
}

// ---- module entry ------------------------------------------------------

fn module_start(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let mut i = 0;
        while i < 30000 {
            if (core::ptr::read_volatile(0xB000_4230 as *const u16) & 0x20) != 0 {
                break;
            }
            DelayThread(1000);
            i += 1;
        }
        if i == 30000 {
            return MODULE_NO_RESIDENT_END;
        }
        set_sema(-1);
        set_chunk_size(0x4000);
        if !add_ext_driver(pfs_dev()).is_ok() || !add_ext_driver(hdd_dev()).is_ok() {
            DelDrv((*pfs_dev()).name);
            DelDrv((*hdd_dev()).name);
            DelDrv((*hdck_dev()).name);
            DelDrv((*fssk_dev()).name);
            DelDrv((*fsck_dev()).name);
            return MODULE_NO_RESIDENT_END;
        }
        for i in 0..argc {
            let a = *argv.add(i as usize);
            if !a.is_null() && c_strcmp(a, b"fschk\0".as_ptr()) == 0 {
                if !add_ext_driver(hdck_dev()).is_ok() {
                    DelDrv((*pfs_dev()).name);
                    DelDrv((*hdd_dev()).name);
                    DelDrv((*hdck_dev()).name);
                    DelDrv((*fssk_dev()).name);
                    DelDrv((*fsck_dev()).name);
                    return MODULE_NO_RESIDENT_END;
                }
                if !add_ext_driver(fssk_dev()).is_ok() {
                    DelDrv((*pfs_dev()).name);
                    DelDrv((*hdd_dev()).name);
                    DelDrv((*hdck_dev()).name);
                    DelDrv((*fssk_dev()).name);
                    DelDrv((*fsck_dev()).name);
                    return MODULE_NO_RESIDENT_END;
                }
                if !add_ext_driver(fsck_dev()).is_ok() {
                    DelDrv((*pfs_dev()).name);
                    DelDrv((*hdd_dev()).name);
                    DelDrv((*hdck_dev()).name);
                    DelDrv((*fssk_dev()).name);
                    DelDrv((*fsck_dev()).name);
                    return MODULE_NO_RESIDENT_END;
                }
                break;
            }
        }
    }
    MODULE_REMOVABLE_END
}

fn module_stop() -> i32 {
    unsafe {
        if DelDrv((*pfs_dev()).name) != 0 || DelDrv((*hdd_dev()).name) != 0 {
            return MODULE_REMOVABLE_END;
        }
    }
    MODULE_NO_RESIDENT_END
}

/// `int _start(int argc, char *argv[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    if argc >= 0 {
        module_start(argc, argv)
    } else {
        module_stop()
    }
}
