//! `XATAPI` IOP module (ps2sdk `iop/cdvd/xatapi` port, module
//! `cdvd_xatapi_driver` 2.3): the DEV5 SPEED ATAPI driver.
//!
//! Transliteration of `xatapi.c` (AFL 2.0, ps2dev; based on DESR / PSX
//! DVR system software 2.11). It registers the `xatapi` iomanX device
//! and drives the ATAPI CD/DVD drive behind the SPEED chip on DEV5:
//! ATA/ATAPI command engine, PIO and DMA transfers, FPGA and SPEED
//! register setup, and the DVD/MPEG stream helpers.
//!
//! No DEV5 hardware is available in this environment (and PCSX2 has no
//! SPEED emulation): evidence is build + PCSX2 load (`modres`), not
//! runtime behaviour.
//!
//! Deviations: sysclib helpers (`memset`, `memcpy`, `strncmp`, the
//! `isgraph` ctype lookup) are implemented locally with the same
//! semantics instead of being imported; `VERBOSE_KPRINTF` is rendered
//! through the fmt-based console writer (`IopConsole` over `Kprintf`),
//! guarded so arguments are only evaluated when the level passes, as in
//! the C macro.

#![no_std]
#![no_main]
#![allow(non_snake_case)]
#![allow(non_upper_case_globals)]
#![allow(dead_code)]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

/// Volatile read of a SPEED register field.
macro_rules! srd {
    ($f:ident) => {
        unsafe {
            core::ptr::read_volatile(core::ptr::addr_of!((*$crate::regs::DEV5_SPEED_REGS).$f))
        }
    };
}
/// Volatile write of a SPEED register field.
macro_rules! swr {
    ($f:ident, $v:expr) => {
        unsafe {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!((*$crate::regs::DEV5_SPEED_REGS).$f),
                $v,
            )
        }
    };
}
/// Volatile read of an FPGA register field.
macro_rules! frd {
    ($f:ident) => {
        unsafe {
            core::ptr::read_volatile(core::ptr::addr_of!((*$crate::regs::DEV5_FPGA_REGS).$f))
        }
    };
}
/// Volatile write of an FPGA register field.
macro_rules! fwr {
    ($f:ident, $v:expr) => {
        unsafe {
            core::ptr::write_volatile(
                core::ptr::addr_of_mut!((*$crate::regs::DEV5_FPGA_REGS).$f),
                $v,
            )
        }
    };
}
/// `Kprintf(...)`.
macro_rules! kprint {
    ($($arg:tt)*) => {
        $crate::log_kprintf(format_args!($($arg)*))
    };
}
/// `VERBOSE_KPRINTF(level, ...)`: the arguments are evaluated only when
/// the level passes, like the C macro.
macro_rules! vkprint {
    ($lvl:expr, $($arg:tt)*) => {
        if $crate::state::st().g_verbose_level >= $lvl {
            $crate::log_kprintf(format_args!($($arg)*))
        }
    };
}

mod ata;
mod atapi;
mod regs;
mod speed;
mod state;

use core::ffi::c_void;
use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;
use prussia_iop_kernel::eventflag::{WEF_AND, WEF_CLEAR};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS,
    IOP_DT_FSEXT,
};
use prussia_iop_kernel::imports::{
    AddDrv, DelayThread, DelDrv, PollEventFlag, RegisterLibraryEntries, SetEventFlag, WaitEventFlag,
};
use prussia_iop_rt::imports::{
    sceCdBuzzerCtl, sceCdChgSys, sceCdGetMediumRemoval, sceCdSC, sceCdSetAtapiEjectCallback,
    sceCdSetMediumRemoval,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

use crate::regs::{DEV9_REG_1460, DEV9_REG_POWER};
use crate::state::st;

irx_id!("cdvd_xatapi_driver", 2, 3);

/// `EIO` (`errno.h`).
const EIO: i32 = 5;
/// `EINVAL` (`errno.h`).
const EINVAL: i32 = 22;
/// `KE_EVF_COND` (`kerr.h`).
const KE_EVF_COND: i32 = -421;

/// Write formatted output to the IOP console (`Kprintf`).
pub(crate) fn log_kprintf(args: core::fmt::Arguments) {
    let mut c = IopConsole::new();

    let _ = c.write_fmt(args);
    c.flush();
}

/// `isgraph` from ps2sdk's `ctype.h` (`look_ctype_table(c) & (_P|_U|_L|_N)`):
/// true for `0x20..=0x7E` (space has `_P` set in ps2sdk's table).
pub(crate) fn isgraph(c: u8) -> bool {
    (0x20..=0x7E).contains(&c)
}

/// NUL-terminated byte buffer as `&str` (ASCII data only).
pub(crate) fn bytes_as_str(buf: &[u8]) -> &str {
    let mut n = 0;

    while n < buf.len() && buf[n] != 0 {
        n += 1;
    }
    unsafe { core::str::from_utf8_unchecked(&buf[..n]) }
}

/// `memset` (sysclib).
pub(crate) unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    core::ptr::write_bytes(dst, value, count)
}

/// `memcpy` (sysclib).
pub(crate) unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    core::ptr::copy_nonoverlapping(src, dst, count)
}

/// `strncmp` (sysclib).
pub(crate) unsafe fn strncmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;

    while i < n {
        let ca = *a.add(i);
        let cb = *b.add(i);

        if ca != cb || ca == 0 {
            return ca as i32 - cb as i32;
        }
        i += 1;
    }
    0
}

/// `do_hex_dump` (`xatapi.c`): byte dump at `g_verbose_level != 0`.
pub(crate) unsafe fn do_hex_dump(ptr: *mut c_void, len: i32) {
    let mut charbuf: [u8; 17] = [0; 17];
    let mut j: i32 = 0;

    if st().g_verbose_level == 0 {
        return;
    }
    kprint!("Hex dump 00 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f");
    let mut i: i32 = 0;
    while i < len {
        let inner = if (len - i) > 256 { 256 } else { len - i };

        j = 0;
        while j < inner {
            let charbuf_offs = j & 0xF;

            if charbuf_offs == 0 && j != 0 {
                charbuf[16] = 0;
                kprint!(" {}\n{:08x}", bytes_as_str(&charbuf), i + j);
            }
            let c = *((ptr as *const u8).offset((i + j) as isize));

            kprint!(" {:02x}", c);
            charbuf[charbuf_offs as usize] = if c < 0x80 && isgraph(c) { c } else { b'.' };
            j += 1;
        }
        i += 256;
    }
    let charbuf_offs = j & 0xF;
    let mut i2: i32 = 0;
    while (i2 as u32) < ((16 - charbuf_offs) as u32) {
        kprint!("\t  ");
        i2 += 1;
    }
    charbuf[charbuf_offs as usize] = 0;
    kprint!("{}\n", bytes_as_str(&charbuf));
}

/// `Mpeg2CheckPadding` (`xatapi.c`).
pub(crate) unsafe fn Mpeg2CheckPadding(
    buf: *mut u8,
    bufsize: u32,
    retptr: *mut i32,
    pesscramblingpackptr: *mut i32,
) -> i32 {
    let mut bufchk: i32 = 0;
    let mut bufoffs1: *mut u8;
    let mut bufoffs2: *const u8;
    let mut i: i32;

    vkprint!(1, "{}():in\n", "Mpeg2CheckPadding");
    if bufsize & 0x7FF != 0 {
        vkprint!(1, "{}():Buffer size not aligne !!\n", "Mpeg2CheckPadding");
        return -1;
    }
    if *buf == 0 && *buf.add(1) == 0 && *buf.add(2) == 1 && *buf.add(3) == 0xBA {
        bufchk = 1;
    }
    i = 0;
    while (i as u32) < (bufsize >> 11) {
        bufoffs1 = buf.offset((i << 11) as isize);
        if *bufoffs1 != 0
            || *bufoffs1.add(1) != 0
            || *bufoffs1.add(2) != 1
            || *bufoffs1.add(3) != 0xBA
        {
            if bufchk != 0 {
                break;
            }
        } else {
            if bufchk == 0 {
                break;
            }
            bufoffs2 = bufoffs1.add(14);
            if *bufoffs1.add(14) == 0 {
                if *bufoffs1.add(15) == 0 && *bufoffs1.add(16) == 1 && *bufoffs1.add(17) == 0xBB
                {
                    bufoffs2 = bufoffs1.add(38);
                }
                if *bufoffs2 == 0
                    && *bufoffs2.add(1) == 0
                    && *bufoffs2.add(2) == 1
                    && *bufoffs2.add(3) != 0xBF
                    && (*bufoffs2.add(6) & 0x60) != 0
                {
                    *pesscramblingpackptr += 1;
                }
            }
        }
        i += 1;
    }
    vkprint!(
        1,
        "{}():out {} {} Pack\n",
        "Mpeg2CheckPadding",
        i,
        if bufchk != 0 { "RDI" } else { "NULL" }
    );
    *retptr = i;
    bufchk
}

/// `Mpeg2CheckScramble` (`xatapi.c`).
pub(crate) unsafe fn Mpeg2CheckScramble(buf: *mut u8, bufsize: u32) -> i32 {
    let mut restmp: i32 = 0;
    let mut i: i32;
    let mut bufcur: *mut u8;
    let mut bufbuf: *const u8;
    let mut buf3: i32;

    vkprint!(1, "{}():in\n", "Mpeg2CheckScramble");
    if bufsize & 0x7FF != 0 {
        vkprint!(1, "{}():Buffer size not aligne !!\n", "Mpeg2CheckScramble");
        return 0;
    }
    i = 0;
    while i < (bufsize >> 11) as i32 {
        bufcur = buf.offset((i << 11) as isize);
        if *bufcur == 0 && *bufcur.add(1) == 0 && *bufcur.add(2) == 1 && *bufcur.add(3) == 0xBA {
            bufbuf = bufcur.add(14);
            if *bufcur.add(14) == 0 {
                if *bufcur.add(15) == 0 && *bufcur.add(16) == 1 && *bufcur.add(17) == 0xBB {
                    bufbuf = bufcur.add(38);
                }
                if *bufbuf == 0 && *bufbuf.add(1) == 0 && *bufbuf.add(2) == 1 {
                    buf3 = *bufbuf.add(3) as i32;
                    if (buf3 == 0xE0 || buf3 == 0xBD || buf3 == 0xC0 || buf3 == 0xD0)
                        && (*bufbuf.add(6) & 0x30) != 0
                    {
                        restmp = -1;
                        break;
                    }
                }
            }
        }
        i += 1;
    }
    vkprint!(1, "{}():out\n", "Mpeg2CheckScramble");
    restmp
}

/// `expbay_device_reset` (`xatapi.c`).
unsafe fn expbay_device_reset() {
    if core::ptr::read_volatile(DEV9_REG_POWER) & 4 != 0 {
        kprint!("xatapi already Power On\n");
        let v = core::ptr::read_volatile(DEV9_REG_1460);

        core::ptr::write_volatile(DEV9_REG_1460, v | 2);
        return;
    }
    kprint!("xatapi Power On Start\n");
    let power = core::ptr::read_volatile(DEV9_REG_POWER);

    core::ptr::write_volatile(DEV9_REG_POWER, (power & !5) | 4);
    DelayThread(500000);
    let v = core::ptr::read_volatile(DEV9_REG_1460);

    core::ptr::write_volatile(DEV9_REG_1460, v | 2);
    let power = core::ptr::read_volatile(DEV9_REG_POWER);

    core::ptr::write_volatile(DEV9_REG_POWER, power | 1);
    DelayThread(500000);
}

/// `expbay_get_has_power` (`xatapi.c`).
pub(crate) unsafe fn expbay_get_has_power() -> i32 {
    (core::ptr::read_volatile(DEV9_REG_POWER) & 4) as i32
}

/// `cd_atapi_intr_callback_cb` (`xatapi.c`).
extern "C" fn cd_atapi_intr_callback_cb(cbarg: i32) -> i32 {
    vkprint!(1, "dev5 interrupt\n");
    unsafe {
        if let Some(cb) = st().p_dev5_intr_cb {
            cb(cbarg);
        }
    }
    vkprint!(1, "dev5 interrupt end\n");
    1
}

/// `speedRegisterIntrDispatchCb` (`xatapi.c`).
fn speedRegisterIntrDispatchCb(callback: *mut c_void) {
    st().p_dev5_intr_cb = if callback.is_null() {
        None
    } else {
        Some(unsafe { core::mem::transmute::<*mut c_void, extern "C" fn(i32) -> i32>(callback) })
    };
}

/// `sceDev5Init` (`xatapi.c`).
unsafe fn sceDev5Init() {
    vkprint!(1, "dev5 atapi Init start\n");
    sceCdSC(
        0xFFFFFFE5u32 as i32,
        cd_atapi_intr_callback_cb as *const () as *mut i32,
    );
    speed::speed_device_init();
    speed::speed_init();
    vkprint!(1, "dev5 atapi Init end\n");
}

/// `atapi_eject_interrupt_handler` (`xatapi.c`).
extern "C" fn atapi_eject_interrupt_handler(is_eject: i32, _userdata: *mut c_void) -> i32 {
    let mut buzzerres: u32 = 0;

    if is_eject != 1 {
        return 1;
    }
    vkprint!(1, "Eject intr : media removal\n");
    unsafe { sceCdBuzzerCtl(&mut buzzerres) }
}

/// `xatapi_do_init` (`xatapi.c`).
unsafe fn xatapi_do_init() -> i32 {
    let mut oldcb: Option<extern "C" fn(i32, *mut c_void) -> i32>;
    let mut sc_tmp: *mut u32 = core::ptr::null_mut();
    let mut trylocktmp: u32 = 0;
    let mut traylock_ret: u32 = 0;

    if atapi::create_event_flags() == 0 {
        return 0;
    }
    sceCdSC(
        0xFFFFFFD9u32 as i32,
        &mut sc_tmp as *mut *mut u32 as *mut i32,
    );
    st().g_cd_sc_ffffffd9_ptr = sc_tmp;
    sceCdSC(
        0xFFFFFFD7u32 as i32,
        &mut sc_tmp as *mut *mut u32 as *mut i32,
    );
    st().g_bf40200a_is_set_ptr = sc_tmp as i32;
    oldcb = core::mem::transmute::<*mut c_void, Option<extern "C" fn(i32, *mut c_void) -> i32>>(
        sceCdSetAtapiEjectCallback(
            Some(atapi_eject_interrupt_handler),
            core::ptr::null_mut(),
        ),
    );
    if sceCdGetMediumRemoval(&mut trylocktmp, &mut traylock_ret) == 0 {
        kprint!("xatapi:sceCdGetMediumRemoval NG({:x}) !!\n", traylock_ret);
        trylocktmp = 0;
    }
    if trylocktmp != 0 {
        kprint!("xatapi:Tray locked !!\n");
    } else if sceCdSetMediumRemoval(1, &mut traylock_ret) != 0 {
        kprint!("xatapi:Tray lock\n");
    } else {
        kprint!("xatapi:Tray lock NG({:x}) !!\n", traylock_ret);
        trylocktmp = 0;
    }
    expbay_device_reset();
    kprint!("xatapi Dev5->Rainbow\n");
    sceCdChgSys(1);
    vkprint!(1, "xatapi Dev5->Rainbow end\n");
    vkprint!(1, "sceDev5Init Call\n");
    sceDev5Init();
    vkprint!(1, "sceAtInterInit Call\n");
    ata::sceAtInterInit();
    vkprint!(1, "sceAtapiInit Call\n");
    ata::sceAtapiInit(0);
    vkprint!(1, "sceAtapiInit end\n");
    sceCdSC(
        0xFFFFFFE1u32 as i32,
        atapi::chgsys_callback_cb as *const () as *mut i32,
    );
    DelayThread(10000);
    if trylocktmp == 0 {
        if sceCdSetMediumRemoval(0, &mut traylock_ret) == 0 {
            kprint!("xatapi:Tray unlock NG({:x}) !!\n", traylock_ret);
        } else {
            kprint!("xatapi:Tray unlock\n");
        }
    }
    sceCdSetAtapiEjectCallback(oldcb, core::ptr::null_mut());
    1
}

/// `xatapi_2_terminate` (`xatapi.c`).
#[no_mangle]
pub unsafe extern "C" fn xatapi_2_terminate(_with_quit: i32) -> i32 {
    let mut sc_tmp: i32 = 0;

    sceCdSC(0xFFFFFFE1u32 as i32, &mut sc_tmp);
    sceCdSC(0xFFFFFFE5u32 as i32, &mut sc_tmp);
    sceCdSC(0xFFFFFFE0u32 as i32, &mut sc_tmp);
    sceCdSC(0xFFFFFFDFu32 as i32, &mut sc_tmp);
    sceCdSC(0xFFFFFFE4u32 as i32, &mut sc_tmp);
    kprint!("libxatapi_terminate\n");
    0
}

// ---- device table ------------------------------------------------------

/// `IOMANX_RETURN_VALUE_IMPL(0)` (init/deinit).
extern "C" fn ret0_device(_device: *mut IopDevice) -> i32 {
    0
}

extern "C" fn eio_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}
extern "C" fn eio_open(_f: *mut IopFile, _name: *const u8, _flags: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_close(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn eio_read(_f: *mut IopFile, _ptr: *mut u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn eio_lseek(_f: *mut IopFile, _off: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn eio_file_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_mkdir(_f: *mut IopFile, _path: *const u8, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn eio_dread(_f: *mut IopFile, _buf: *mut IoxDirent) -> i32 {
    -EIO
}
extern "C" fn eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoxStat) -> i32 {
    -EIO
}
extern "C" fn eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _statmask: u32,
) -> i32 {
    -EIO
}
extern "C" fn eio_str_str(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_sync(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO
}
extern "C" fn eio_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}
extern "C" fn eio_umount(_f: *mut IopFile, _fs: *const u8) -> i32 {
    -EIO
}
extern "C" fn eio_lseek64(_f: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EIO as i64
}
extern "C" fn eio_readlink(_f: *mut IopFile, _path: *const u8, _buf: *mut u8, _len: u32) -> i32 {
    -EIO
}
extern "C" fn eio_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EIO
}

static mut ATA_IOMAN_DEVOPS: IopDeviceOpsX = IopDeviceOpsX {
    init: ret0_device,
    deinit: ret0_device,
    format: eio_format,
    open: eio_open,
    close: eio_close,
    read: eio_read,
    write: eio_write,
    lseek: eio_lseek,
    ioctl: eio_ioctl,
    remove: eio_file_str,
    mkdir: eio_mkdir,
    rmdir: eio_file_str,
    dopen: eio_file_str,
    dclose: eio_close,
    dread: eio_dread,
    getstat: eio_getstat,
    chstat: eio_chstat,
    rename: eio_str_str,
    chdir: eio_file_str,
    sync: eio_sync,
    mount: eio_mount,
    umount: eio_umount,
    lseek64: eio_lseek64,
    devctl: xatapi_dev_devctl,
    symlink: eio_str_str,
    readlink: eio_readlink,
    ioctl2: eio_ioctl2,
};

static mut ATA_IOMAN_DEVICE: IopDevice = IopDevice {
    name: b"xatapi\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 1,
    desc: b"CD-ROM_ATAPI\0".as_ptr(),
    ops: core::ptr::addr_of!(ATA_IOMAN_DEVOPS) as *const IopDeviceOps,
};

/// Address of the `xatapi` device registration block, out of line so the
/// `%hi`/`%lo` pair for the `.data` address is emitted once.
#[inline(never)]
fn device_ptr() -> *mut IopDevice {
    core::hint::black_box(core::ptr::addr_of_mut!(ATA_IOMAN_DEVICE))
}

/// `sceFsDevctlBlkIO` (`blkio-ioctl.h`).
#[repr(C)]
struct SceFsDevctlBlkIO {
    lbn: u32,
    nblk: u32,
    addr: *mut u8,
    blksiz: u32,
    typ: u32,
    mode: u32,
}

/// `FDIOC_BLKIO` (`blkio-ioctl.h`).
const FDIOC_BLKIO: i32 = 0x4601;

/// `xatapi_dev_devctl` (`xatapi.c`).
extern "C" fn xatapi_dev_devctl(
    f: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    args: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        let mut retres1: i32 = 0;
        let mut efbits: u32 = 0;

        vkprint!(
            1,
            "xatapi devctl: cmd:{:08x} arg:{}\n",
            cmd,
            *(args as *mut u32)
        );
        if cmd == 0x439B
            && PollEventFlag(st().g_io_event_flag, 1, WEF_AND, &mut efbits) == KE_EVF_COND
            && *(args as *mut u32) == 1
        {
            *(buf as *mut u32) = 6;
            return 0;
        }
        WaitEventFlag(st().g_io_event_flag, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        if st().g_devctl_retonly_unset != 0 {
            SetEventFlag(st().g_io_event_flag, 1);
            return -EIO;
        }
        match cmd {
            0x4332 => {
                retres1 = -EINVAL;
                if *(args as *mut u32) != 0 {
                    match *((args as *mut u32).add(1)) {
                        2 | 5 => {
                            if buflen == 0 {
                                retres1 = -EINVAL;
                            } else {
                                retres1 = atapi::xatapi_7_sceCdAtapiExecCmd(
                                    (*f).unit as i16,
                                    buf,
                                    1,
                                    buflen as i32,
                                    (args as *mut u8).add(8) as *mut c_void,
                                    *(args as *mut u32) as i32,
                                    *((args as *mut u32).add(1)) as i32,
                                );
                            }
                        }
                        3 | 6 => {
                            if *((args as *mut u32).add(250)) != 0 {
                                retres1 = atapi::xatapi_7_sceCdAtapiExecCmd(
                                    (*f).unit as i16,
                                    (args as *mut u8).add(40) as *mut c_void,
                                    1,
                                    *((args as *mut u32).add(250)) as i32,
                                    (args as *mut u8).add(8) as *mut c_void,
                                    *(args as *mut u32) as i32,
                                    *((args as *mut u32).add(1)) as i32,
                                );
                            } else {
                                retres1 = -EINVAL;
                            }
                        }
                        _ => {
                            retres1 = atapi::xatapi_7_sceCdAtapiExecCmd(
                                (*f).unit as i16,
                                core::ptr::null_mut(),
                                0,
                                0,
                                (args as *mut u8).add(8) as *mut c_void,
                                *(args as *mut u32) as i32,
                                *((args as *mut u32).add(1)) as i32,
                            );
                        }
                    }
                    if retres1 == 0 {
                        retres1 = atapi::xatapi_8_sceCdAtapiWaitResult();
                    }
                }
            }
            0x4333 => {
                *(buf as *mut u32) = speed::xatapi_11_sceAtaGetError() as u8 as u32;
            }
            0x4334 => {
                *(buf as *mut u32) = speed::xatapi_12_get_ata_control() as u8 as u32;
            }
            0x4335 => {
                retres1 = atapi::sceCdAtapi_BC();
                if retres1 == 1 {
                    retres1 = 0;
                }
            }
            0x4336 => {
                retres1 = atapi::sceCdAtapi_SC();
            }
            0x4337 => {
                st().g_verbose_level = *(args as *mut u32) as i32;
            }
            0x4338 => {
                st().g_reset_scrambling_pack = *(args as *mut u32) as i32;
                if st().g_reset_scrambling_pack != 0 {
                    st().g_pes_scrambling_control_pack = 0;
                } else {
                    vkprint!(
                        1,
                        "pes scrambling control pack = {}\n",
                        st().g_pes_scrambling_control_pack
                    );
                }
            }
            0x4339 => {
                speed::DmaRun_spck(args as *mut u8, arglen);
            }
            0x433A => {
                st().g_dma_mode_value = if (*(args as *mut u32) & 0x40) != 0 { 1 } else { 0 };
                st().g_dma_speed_value = (*(args as *mut u32) & 7) as i32;
                ata::atapi_device_set_transfer_mode_outer(0);
            }
            0x433B => {
                if !buf.is_null() && buflen >= 2 {
                    *(buf as *mut u16) = speed::FpgaGetRevision() as u16;
                } else {
                    kprint!("CDIOC_ATAPI_GETFPGAREV:buffer NG\n");
                }
            }
            0x433C => {
                if !buf.is_null() && buflen >= 4 {
                    *(buf as *mut u32) = 0x4121300;
                } else {
                    kprint!("CDIOC_ATAPI_VERSION:buffer NG\n");
                }
            }
            0x433D => {
                if !buf.is_null() && buflen >= 4 {
                    *(buf as *mut u32) = st().g_pes_scrambling_control_pack as u32;
                } else {
                    kprint!("CDIOC_ATAPI_GETPSCNT:buffer NG\n");
                }
            }
            0x439B => {
                *(buf as *mut u32) = atapi::atapi_check_if_drive_ready(*(args as *mut u32) as i32)
                    as u32;
            }
            FDIOC_BLKIO => {
                let bio_param = args as *mut SceFsDevctlBlkIO;

                if (*bio_param).blksiz != 2048 {
                    retres1 = -EINVAL;
                } else {
                    vkprint!(
                        1,
                        "sceFsDevctlBlkIO Lsn:{} nsec:{} buffer:{:08x} Type:{}\n",
                        (*bio_param).lbn,
                        (*bio_param).nblk,
                        (*bio_param).addr as u32,
                        (*bio_param).typ
                    );
                    retres1 = atapi::atapi_sceFsDevctlBlkIO(
                        (*f).unit as i16,
                        (*bio_param).addr as *mut c_void,
                        (*bio_param).lbn,
                        (*bio_param).nblk,
                        (*bio_param).blksiz,
                        (*bio_param).typ,
                    );
                }
            }
            _ => {
                kprint!("Un-support devctl {:08x}\n", cmd);
                retres1 = -EIO;
            }
        }
        SetEventFlag(st().g_io_event_flag, 1);
        vkprint!(1, "xatapi devctl: cmd:{:08x} End.\n", cmd);
        retres1
    }
}

// ---- export table and module entry -------------------------------------

extern "C" {
    static _exp_xatapi: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_xatapi))
}

/// Empty export slot (`_retonly` in `imports.lst`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub unsafe extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    kprint!("xatapi_init Call\n");
    st().g_dma_mode_value = 1;
    st().g_dma_speed_value = 2;
    if RegisterLibraryEntries(exp_ptr()) != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    DelDrv(b"xatapi\0".as_ptr());
    if AddDrv(device_ptr() as *const c_void) != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if xatapi_do_init() == 0 {
        MODULE_NO_RESIDENT_END
    } else {
        MODULE_RESIDENT_END
    }
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_xatapi\n",
    "_exp_xatapi:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"xatapi\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word xatapi_2_terminate\n",
    ".word _retonly\n",
    ".word xatapi_4_sceAtaSoftReset\n",
    ".word xatapi_5_sceAtaExecCmd\n",
    ".word xatapi_6_sceAtaWaitResult\n",
    ".word xatapi_7_sceCdAtapiExecCmd\n",
    ".word xatapi_8_sceCdAtapiWaitResult\n",
    ".word xatapi_9_sceCdSpdAtaDmaStart\n",
    ".word xatapi_10_sceCdSpdAtaDmaEnd\n",
    ".word xatapi_11_sceAtaGetError\n",
    ".word xatapi_12_get_ata_control\n",
    ".word xatapi_13_get_speed_reg\n",
    ".word xatapi_14_set_speed_reg\n",
    ".word xatapi_15_exec_f6_f9_scsi\n",
);
