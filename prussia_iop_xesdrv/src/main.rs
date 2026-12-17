//! `XESDRV` IOP module (ps2sdk `iop/cdvd/xesdrv` port, v1.1): PSX ES
//! (encryption/decryption) driver exposing the `es_drv` iomanX device
//! with devctl commands 0x5464-0x5473. Drives the ES register window at
//! 0xBF415000 (serial number, SDE transfer, random/NN/UU/TT key
//! processing, BB/AA stream control). No export table (upstream has
//! none); `_start` registers the device.
//!
//! Transliteration of `xesdrv.c` (AFL 2.0, ps2dev). PSX ES hardware
//! does not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: ES registers are accessed as volatile bytes at the
//! documented offsets instead of a packed struct; the `#if 0` blocks are
//! omitted as upstream ships them compiled out; `ModuleInfo_t` flags are
//! not available from the Prussia IOP runtime, so module_start only
//! registers the driver (the `mi->newflags` bit update is documented as
//! not applicable).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{
    add_ext_driver, ext_eunsup_devctl, ext_eunsup_file_str, ext_eunsup_ioctl2,
    ext_eunsup_lseek64, ext_eunsup_mount, ext_eunsup_readlink, ext_eunsup_str_str,
    ext_eunsup_sync, IopDevice, IopDeviceOpsX, IopFile, IoxDirent, IoxStat,
};
use prussia_iop_kernel::imports::{AddDrv, CreateSema, DeleteSema, DelDrv, SignalSema, WaitSema, DelayThread};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("XESDRV", 1, 1);

/// `IOP_DT_FS`.
const IOP_DT_FS: u32 = 0x10;
/// `IOP_DT_FSEXT`.
const IOP_DT_FSEXT: u32 = 0x1000_0000;
/// `ENOTSUP`.
const ENOTSUP: i32 = 134;
/// `EINVAL`.
const EINVAL: i32 = 22;
/// `EPERM`.
const EPERM: i32 = 1;
/// `ENOENT`.
const ENOENT: i32 = 2;
/// `ESRCH`.
const ESRCH: i32 = 3;
/// `EINTR`.
const EINTR: i32 = 4;
/// `EIO`.
const EIO: i32 = 5;
/// `EAGAIN`.
const EAGAIN: i32 = 11;
/// `ENXIO`.
const ENXIO: i32 = 6;
/// `E2BIG`.
const E2BIG: i32 = 7;
/// `ENOEXEC`.
const ENOEXEC: i32 = 8;
/// `EBADF`.
const EBADF: i32 = 9;
/// `ECHILD`.
const ECHILD: i32 = 10;

/// `es_regs` window base.
const ES_REGS: u32 = 0xBF41_5000;

#[inline]
fn es_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((ES_REGS + offs) as *const u8) }
}

#[inline]
fn es_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((ES_REGS + offs) as *mut u8, value) }
}

#[inline]
fn es_set(offs: u32, mask: u8) {
    es_wr(offs, es_rd(offs) | mask);
}

#[inline]
fn es_clr(offs: u32, mask: u8) {
    es_wr(offs, es_rd(offs) & !mask);
}

// ---- ES register helpers (active subset of xesdrv.c) -------------------

fn es_acs_set_aaryptor_io_mode() {
    es_wr(0x0C, 0);
}

fn es_acs_aaryptor_io_enable() {
    es_set(0x0C, 1);
}

fn es_acs_set_bbryptor_io_mode() {
    es_wr(0x0E, 0x58);
}

fn es_acs_bbryptor_io_enable() {
    es_set(0x0E, 1);
}

fn es_acs_aa_stream_on() {
    es_wr(0x28, 2);
}

fn es_acs_aa_treminate() {
    es_wr(0x2C, 2);
}

fn es_acs_get_status_aa_empty() -> u8 {
    es_rd(0x1C) & 2
}

fn es_acs_is_aa_complete() -> u8 {
    es_rd(0x1A) & 2
}

fn es_acs_set_aa_complete_intr_clear() {
    es_wr(0x1A, es_rd(0x1A) & 2);
}

fn es_acs_is_aa_pck_error() -> u8 {
    es_rd(0x18) & 2
}

fn es_acs_set_aa_pck_error_intr_clear() {
    es_wr(0x18, es_rd(0x18) & 2);
}

fn es_acs_bb_stream_on() {
    es_wr(0x28, 1);
}

fn es_acs_bb_treminate() {
    es_wr(0x2C, 1);
}

fn es_acs_is_bb_complete() -> u8 {
    es_rd(0x1A) & 1
}

fn es_acs_set_bb_complete_intr_clear() {
    es_wr(0x1A, es_rd(0x1A) & 1);
}

fn es_acs_is_bb_pck_error() -> u8 {
    es_rd(0x18) & 1
}

fn es_acs_set_bb_pck_error_intr_clear() {
    es_wr(0x18, es_rd(0x18) & 1);
}

fn es_acs_bb_through_disable() {
    es_clr(0x08, 8);
}

fn es_acs_is_bb_block_through() -> u8 {
    es_rd(0x08) & 8
}

fn es_acs_get_status_bb_empty() -> u8 {
    es_rd(0x1C) & 1
}

fn es_acs_set_serial_number_reg1(v: u8) {
    es_wr(0x38, v);
}

fn es_acs_set_serial_number_reg2(v: u8) {
    es_wr(0x3A, v);
}

fn es_acs_set_serial_number_reg3(v: u8) {
    es_wr(0x3C, v);
}

fn es_acs_set_serial_number_reg4(v: u8) {
    es_wr(0x3E, v);
}

fn es_acs_is_bb_status_idle() -> u8 {
    ((es_rd(0x20) & 0xF) == 1) as u8
}

fn es_acs_is_bb_status_uu_tt() -> u8 {
    ((es_rd(0x20) & 0xF) == 3) as u8
}

fn es_acs_set_sde_data(v: u8) {
    es_wr(0x34, v);
}

fn es_acs_all_int_disable_a() {
    es_wr(0x10, 0);
}

fn es_acs_all_int_disable_b() {
    es_wr(0x12, 0);
}

fn es_acs_all_int_disable_c() {
    es_wr(0x14, 0);
}

fn es_acs_all_int_disable() {
    es_acs_all_int_disable_a();
    es_acs_all_int_disable_b();
    es_acs_all_int_disable_c();
}

fn es_acs_all_int_stat_clear_a() {
    es_wr(0x18, 0x9F);
}

fn es_acs_all_int_stat_clear_b() {
    es_wr(0x1A, 0xDF);
}

fn es_acs_all_int_stat_clear_c() {
    es_wr(0x1C, 0x83);
}

fn es_acs_all_int_stat_clear() {
    es_acs_all_int_stat_clear_a();
    es_acs_all_int_stat_clear_b();
    es_acs_all_int_stat_clear_c();
}

fn es_acs_soft_reset() {
    es_wr(0x00, 0x80);
}

fn es_acs_init_terminate() {
    es_wr(0x2C, 0x40);
}

fn es_acs_set_init_complete() {
    es_wr(0x1A, es_rd(0x1A) & 0x40);
}

fn es_acs_rand_seed_sn() {
    es_set(0x08, 0x10);
}

fn es_acs_is_access_prohibit() -> u8 {
    es_rd(0x22) & 0x80
}

fn es_acs_is_inidec_error() -> u8 {
    es_rd(0x18) & 0x80
}

fn es_acs_set_inidec_error_intr_clear() {
    es_wr(0x18, es_rd(0x18) & 0x80);
}

fn es_acs_is_lrs_complete() -> u8 {
    es_rd(0x1A) & 0x80
}

fn es_acs_set_lrs_complete() {
    es_wr(0x1A, es_rd(0x1A) & 0x80);
}

fn es_acs_is_init_complete() -> u8 {
    es_rd(0x1A) & 0x40
}

fn es_acs_start_random() {
    es_wr(0x2A, 0x80);
}

fn es_acs_is_random_complete() -> u8 {
    es_rd(0x1C) & 0x80
}

fn es_acs_set_random_complete() {
    es_wr(0x1C, es_rd(0x1C) & 0x80);
}

fn es_acs_start_nn() {
    es_wr(0x28, 0x10);
}

fn es_acs_terminate_nn() {
    es_wr(0x2C, 0x10);
}

fn es_acs_is_nn_invalid() -> u8 {
    es_rd(0x18) & 0x10
}

fn es_acs_is_nn_revoked() -> u8 {
    es_rd(0x18) & 8
}

fn es_acs_is_nn_replaced() -> u8 {
    es_rd(0x18) & 4
}

fn es_acs_is_nn_complete() -> u8 {
    es_rd(0x1A) & 0x10
}

fn es_acs_set_nn_invalid() {
    es_wr(0x18, es_rd(0x18) & 0x10);
}

fn es_acs_set_nn_revoked() {
    es_wr(0x18, es_rd(0x18) & 8);
}

fn es_acs_set_nn_replaced() {
    es_wr(0x18, es_rd(0x18) & 4);
}

fn es_acs_set_nn_complete() {
    es_wr(0x1A, es_rd(0x1A) & 0x10);
}

fn es_acs_set_nn_intr_all_clear() {
    es_acs_set_nn_invalid();
    es_acs_set_nn_revoked();
    es_acs_set_nn_replaced();
    es_acs_set_nn_complete();
}

fn es_acs_set_nn_packs_used(v: u8) {
    es_wr(0x36, v);
}

fn es_acs_set_nn_validation_data(v: *const u8) {
    unsafe {
        es_wr(0x40, *v);
        es_wr(0x42, *v.add(1));
        es_wr(0x44, *v.add(2));
        es_wr(0x46, *v.add(3));
        es_wr(0x48, *v.add(4));
        es_wr(0x4A, *v.add(5));
        es_wr(0x4C, *v.add(6));
        es_wr(0x4E, *v.add(7));
    }
}

fn es_acs_start_uu() {
    es_wr(0x28, 8);
}

fn es_acs_start_tt() {
    es_wr(0x28, 4);
}

fn es_acs_is_uu_complete() -> u8 {
    es_rd(0x1A) & 8
}

fn es_acs_is_tt_complete() -> u8 {
    es_rd(0x1A) & 4
}

fn es_acs_set_uu_complete() {
    es_wr(0x1A, 8);
}

fn es_acs_set_tt_complete() {
    es_wr(0x1A, 4);
}

fn es_acs_set_bbrypted_title_key() {
    es_set(0x08, 4);
}

fn es_acs_set_random_title_key() {
    es_clr(0x08, 4);
}

fn es_acs_set_media_id(v: *const u8) {
    unsafe {
        es_wr(0x50, *v);
        es_wr(0x52, *v.add(1));
        es_wr(0x54, *v.add(2));
        es_wr(0x56, *v.add(3));
        es_wr(0x58, *v.add(4));
        es_wr(0x5A, *v.add(5));
        es_wr(0x5C, *v.add(6));
        es_wr(0x5E, *v.add(7));
    }
}

fn es_acs_set_t_te(v: *const u8) {
    unsafe {
        es_wr(0x60, *v);
        es_wr(0x62, *v.add(1));
        es_wr(0x64, *v.add(2));
        es_wr(0x66, *v.add(3));
        es_wr(0x68, *v.add(4));
        es_wr(0x6A, *v.add(5));
        es_wr(0x6C, *v.add(6));
        es_wr(0x6E, *v.add(7));
    }
}

fn es_acs_get_t_te(v: *mut u8) {
    unsafe {
        *v = es_rd(0x70);
        *v.add(1) = es_rd(0x72);
        *v.add(2) = es_rd(0x74);
        *v.add(3) = es_rd(0x76);
        *v.add(4) = es_rd(0x78);
        *v.add(5) = es_rd(0x7A);
        *v.add(6) = es_rd(0x7C);
        *v.add(7) = es_rd(0x7E);
    }
}

fn es_acs_get_chip_version() -> u8 {
    es_rd(0x02)
}

fn es_acs_get_revision1() -> u8 {
    es_rd(0x04)
}

fn es_acs_get_revision2() -> u8 {
    es_rd(0x06)
}

// ---- ES driver operations ---------------------------------------------

fn es_drv_nn_result_check() -> u8 {
    if es_acs_is_nn_invalid() != 0 {
        return 4;
    }
    if es_acs_is_nn_revoked() != 0 {
        return 3;
    }
    if es_acs_is_nn_replaced() != 0 {
        return 2;
    }
    if es_acs_is_nn_complete() != 0 {
        return 1;
    }
    0
}

fn es_drv_soft_reset() {
    es_acs_soft_reset();
    unsafe {
        DelayThread(1000);
    }
}

fn es_drv_set_serial_number(v: *mut u8) {
    unsafe {
        es_acs_set_serial_number_reg1(*v);
        es_acs_set_serial_number_reg2(*v.add(1));
        es_acs_set_serial_number_reg3(*v.add(2));
        es_acs_set_serial_number_reg4(*v.add(3));
    }
}

fn es_drv_set_sde(v: *mut u8) -> u8 {
    es_acs_set_inidec_error_intr_clear();
    es_acs_set_lrs_complete();
    let mut i: i16 = 0;
    while i < 0x1be {
        unsafe {
            es_acs_set_sde_data(*v.add(i as usize));
        }
        if i == 0x1bd {
            break;
        }
        if es_acs_is_access_prohibit() != 0 {
            return 255;
        }
        i += 1;
    }
    unsafe {
        DelayThread(5000);
    }
    0
}

fn es_drv_check_sde_process(delay: i32) -> u8 {
    if es_acs_is_inidec_error() != 0 {
        es_acs_set_inidec_error_intr_clear();
        return 255;
    }
    if es_acs_is_lrs_complete() == 0 {
        return 255;
    }
    es_acs_set_lrs_complete();
    unsafe {
        DelayThread(delay as u32);
    }
    0
}

fn es_drv_trmnt_init_process() -> u8 {
    es_acs_set_init_complete();
    es_acs_init_terminate();
    let mut i: u16 = 0;
    while i < 0x65 {
        if es_acs_is_init_complete() != 0 {
            es_acs_set_init_complete();
            return 0;
        }
        unsafe {
            DelayThread(100_000);
        }
        i += 1;
    }
    255
}

fn es_drv_cmplt_init_process() {
    es_acs_rand_seed_sn();
    es_acs_set_aaryptor_io_mode();
    es_acs_set_bbryptor_io_mode();
    es_acs_all_int_disable();
    es_acs_all_int_stat_clear();
    es_acs_aaryptor_io_enable();
    es_acs_bbryptor_io_enable();
}

fn es_drv_rnd_nn_check() -> u8 {
    if es_acs_is_bb_status_idle() == 0 {
        return 255;
    }
    0
}

fn es_drv_random() -> u8 {
    let _i = 0;
    let mut j: u16 = 0;
    es_acs_set_random_complete();
    es_acs_start_random();
    while j < 6 {
        if es_acs_is_random_complete() != 0 {
            return 0;
        }
        unsafe {
            DelayThread(2);
        }
        j += 1;
    }
    255
}

fn es_drv_set_nn_param(packs: u8, validation: *const u8) {
    es_acs_set_nn_packs_used(packs);
    es_acs_set_nn_validation_data(validation);
}

fn es_drv_set_nn_start() {
    es_acs_set_nn_intr_all_clear();
    es_acs_bb_through_disable();
    es_acs_start_nn();
}

fn es_drv_start_nn_check_stat() -> i32 {
    es_drv_nn_result_check() as i32
}

fn es_drv_set_nn_stop() {
    unsafe {
        DelayThread(1000);
    }
}

fn es_drv_stop_nn_check_stat() -> i32 {
    let mut retval = es_drv_nn_result_check();
    if retval != 1 {
        es_acs_terminate_nn();
        let mut i = 0;
        while i < 10 {
            retval = es_drv_nn_result_check();
            if retval != 0 {
                break;
            }
            unsafe {
                DelayThread(1000);
            }
            i += 1;
        }
    }
    es_acs_set_nn_intr_all_clear();
    retval as i32
}

fn es_drv_set_uu_start(v: *const u8) -> u8 {
    if es_acs_is_bb_status_uu_tt() == 0 {
        return 255;
    }
    es_acs_bb_through_disable();
    es_acs_set_media_id(v);
    es_acs_set_uu_complete();
    es_acs_start_uu();
    0
}

fn es_drv_cmplt_uu_process() -> u8 {
    let mut i: u16 = 0;
    while i < 0x65 {
        if es_acs_is_uu_complete() != 0 {
            es_acs_set_uu_complete();
            return 0;
        }
        unsafe {
            DelayThread(10_000);
        }
        i += 1;
    }
    255
}

fn es_drv_set_tt_start(bbrypted: u8, v: *const u8) -> u8 {
    if bbrypted != 0 {
        es_acs_set_bbrypted_title_key();
        es_acs_set_t_te(v);
    } else {
        es_acs_set_random_title_key();
    }
    es_acs_set_tt_complete();
    es_acs_start_tt();
    0
}

fn es_drv_cmplt_tt_process(random: u8, out: *mut u8) -> u8 {
    let mut i: u16 = 0;
    while i < 0x65 {
        if es_acs_is_tt_complete() != 0 {
            es_acs_set_tt_complete();
            if random == 0 {
                es_acs_get_t_te(out);
            }
            return 0;
        }
        unsafe {
            DelayThread(10_000);
        }
        i += 1;
    }
    255
}

fn es_drv_bb_start() -> u8 {
    if es_acs_is_bb_block_through() != 0 {
        return 255;
    }
    es_acs_set_bb_pck_error_intr_clear();
    es_acs_set_bb_complete_intr_clear();
    es_acs_bb_stream_on();
    0
}

fn es_drv_bb_bs_check() -> i32 {
    if es_acs_is_bb_pck_error() != 0 {
        es_acs_set_bb_pck_error_intr_clear();
        return 1;
    }
    0
}

fn es_drv_bb_stop() -> u8 {
    es_acs_bb_treminate();
    let mut i: u16 = 0;
    while i < 0x65 {
        if es_acs_is_bb_complete() != 0 {
            es_acs_set_bb_complete_intr_clear();
            return 0;
        }
        unsafe {
            DelayThread(100_000);
        }
        i += 1;
    }
    255
}

fn es_drv_aa_start() {
    es_acs_set_aa_pck_error_intr_clear();
    es_acs_set_aa_complete_intr_clear();
    es_acs_aa_stream_on();
}

fn es_drv_aa_bs_check() -> i32 {
    if es_acs_is_aa_pck_error() != 0 {
        es_acs_set_aa_pck_error_intr_clear();
        return 1;
    }
    0
}

fn es_drv_aa_stop() -> u8 {
    es_acs_aa_treminate();
    let mut i: u16 = 0;
    while i < 0x65 {
        if es_acs_is_aa_complete() != 0 {
            es_acs_set_aa_complete_intr_clear();
            return 0;
        }
        unsafe {
            DelayThread(100_000);
        }
        i += 1;
    }
    255
}

fn es_drv_aa_empty_check() -> i32 {
    (es_acs_get_status_aa_empty() == 0) as i32
}

fn es_drv_bb_empty_check() -> i32 {
    (es_acs_get_status_bb_empty() == 0) as i32
}

// ---- devctl command handlers ------------------------------------------

type Ioctl2Fn = extern "C" fn(
    f: *mut IopFile,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32;

extern "C" fn esioctl2_func_1(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let b = buf as *mut u8;
        *b = es_acs_get_chip_version();
        *b.add(1) = es_acs_get_revision1();
        *b.add(2) = es_acs_get_revision2();
    }
    0
}

extern "C" fn esioctl2_func_10(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        *(buf as *mut u32) = 0x4071200;
    }
    0
}

extern "C" fn esioctl2_func_2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    0
}

extern "C" fn esioctl2_func_3(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    0
}

extern "C" fn esioctl2_func_4(
    _f: *mut IopFile,
    _cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let a = arg as *mut u8;
        es_drv_soft_reset();
        es_drv_set_serial_number(a);
        if es_drv_set_sde(a.add(4)) != 0 {
            return -EPERM;
        }
        let delay = ((*a.add(452) as i32) << 16 & 0x1FFFF)
            | ((*a.add(451) as i32) << 8)
            | *a.add(450) as i32;
        if es_drv_check_sde_process(delay) != 0 {
            return -ENOENT;
        }
        if es_drv_trmnt_init_process() != 0 {
            return -ESRCH;
        }
        es_drv_cmplt_init_process();
    }
    0
}

extern "C" fn esioctl2_func_5(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    if es_drv_rnd_nn_check() != 0 {
        return -EINTR;
    }
    if es_drv_random() != 0 {
        return -EIO;
    }
    0
}

extern "C" fn esioctl2_func_6(
    _f: *mut IopFile,
    _cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        if es_drv_rnd_nn_check() != 0 {
            return -EINTR;
        }
        let a = arg as *mut u8;
        if (*a as u32).wrapping_sub(1) >= 0x10 {
            return -EAGAIN;
        }
        es_drv_set_nn_param(*a, a.add(1));
    }
    es_drv_set_nn_start();
    0
}

extern "C" fn esioctl2_func_7(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        *(buf as *mut u8) = es_drv_start_nn_check_stat() as u8;
    }
    0
}

extern "C" fn esioctl2_func_8(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    es_drv_set_nn_stop();
    unsafe {
        *(buf as *mut u8) = es_drv_stop_nn_check_stat() as u8;
    }
    0
}

extern "C" fn esioctl2_func_9(
    _f: *mut IopFile,
    _cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let a = arg as *mut u8;
        if es_drv_set_uu_start(a) != 0 {
            return -ENXIO;
        }
        if es_drv_cmplt_uu_process() != 0 {
            return -E2BIG;
        }
        if es_drv_set_tt_start(*a.add(8), a.add(9)) != 0 {
            return -ENOEXEC;
        }
        if es_drv_cmplt_tt_process(*a.add(8), a.add(9)) != 0 {
            return -EBADF;
        }
        let b = buf as *mut u8;
        let mut i = 0;
        while i < 8 {
            *b.add(i) = *a.add(i + 9);
            i += 1;
        }
    }
    0
}

extern "C" fn esioctl2_func_a(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    es_drv_aa_start();
    0
}

extern "C" fn esioctl2_func_b(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let b = buf as *mut u8;
        *b = es_drv_aa_bs_check() as u8;
        *b.add(1) = es_drv_aa_empty_check() as u8;
    }
    0
}

extern "C" fn esioctl2_func_c(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    if es_drv_aa_stop() != 0 {
        return -ECHILD;
    }
    0
}

extern "C" fn esioctl2_func_d(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    es_drv_bb_start();
    0
}

extern "C" fn esioctl2_func_e(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let b = buf as *mut u8;
        *b = es_drv_bb_bs_check() as u8;
        *b.add(1) = es_drv_bb_empty_check() as u8;
    }
    0
}

extern "C" fn esioctl2_func_f(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    if es_drv_bb_stop() != 0 {
        return -ECHILD;
    }
    0
}

// ---- device registration ----------------------------------------------

/// `DevctlCmdTbl`.
struct DevctlCmd {
    cmd: u16,
    func: Ioctl2Fn,
}

/// Wrapped so function pointers can live in a `static`.
struct DevctlTable([DevctlCmd; 16]);

// SAFETY: immutable table of fn pointers.
unsafe impl Sync for DevctlTable {}

static DEVCTL_TBL: DevctlTable = DevctlTable([
    DevctlCmd { cmd: 0x5464, func: esioctl2_func_1 },
    DevctlCmd { cmd: 0x5465, func: esioctl2_func_2 },
    DevctlCmd { cmd: 0x5466, func: esioctl2_func_3 },
    DevctlCmd { cmd: 0x5467, func: esioctl2_func_4 },
    DevctlCmd { cmd: 0x5468, func: esioctl2_func_5 },
    DevctlCmd { cmd: 0x5469, func: esioctl2_func_6 },
    DevctlCmd { cmd: 0x546A, func: esioctl2_func_7 },
    DevctlCmd { cmd: 0x546B, func: esioctl2_func_8 },
    DevctlCmd { cmd: 0x546C, func: esioctl2_func_9 },
    DevctlCmd { cmd: 0x546D, func: esioctl2_func_a },
    DevctlCmd { cmd: 0x546E, func: esioctl2_func_b },
    DevctlCmd { cmd: 0x546F, func: esioctl2_func_c },
    DevctlCmd { cmd: 0x5470, func: esioctl2_func_d },
    DevctlCmd { cmd: 0x5471, func: esioctl2_func_e },
    DevctlCmd { cmd: 0x5472, func: esioctl2_func_f },
    DevctlCmd { cmd: 0x5473, func: esioctl2_func_10 },
]);

static mut SEMA_ID: i32 = 0;

#[inline(never)]
fn sema_id() -> *mut i32 {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(SEMA_ID) })
}

extern "C" fn esdrv_df_init(_dev: *mut IopDevice) -> i32 {
    unsafe {
        let mut semaparam = prussia_iop_kernel::sema::IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        let sema_id_tmp = CreateSema(&mut semaparam as *mut _ as *const c_void);
        if sema_id_tmp < 0 {
            return -1;
        }
        *sema_id() = sema_id_tmp;
    }
    0
}

extern "C" fn esdrv_df_exit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        if DeleteSema(*sema_id()) != 0 {
            return -1;
        }
    }
    0
}

extern "C" fn esdrv_df_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

extern "C" fn esdrv_df_devctl(
    f: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buf: *mut c_void,
    buflen: u32,
) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        let mut retres = -EINVAL;
        let mut i = 0;
        while i < DEVCTL_TBL.0.len() {
            if DEVCTL_TBL.0[i].cmd as i32 == cmd {
                retres = (DEVCTL_TBL.0[i].func)(f, cmd, arg, arglen, buf, buflen);
                break;
            }
            i += 1;
        }
        SignalSema(*sema_id());
        retres
    }
}

extern "C" fn esdrv_df_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        WaitSema(*sema_id());
        SignalSema(*sema_id());
    }
    -EINVAL
}

static ESDRV_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: esdrv_df_init,
    deinit: esdrv_df_exit,
    format: {
        extern "C" fn format_ensup(
            _f: *mut IopFile,
            _dev: *const u8,
            _name: *const u8,
            _param: *mut c_void,
            _mode: i32,
        ) -> i32 {
            -ENOTSUP
        }
        format_ensup
    },
    open: {
        extern "C" fn open_ensup(_f: *mut IopFile, _n: *const u8, _fl: i32, _m: i32) -> i32 {
            -ENOTSUP
        }
        open_ensup
    },
    close: {
        extern "C" fn close_ensup(_f: *mut IopFile) -> i32 {
            -ENOTSUP
        }
        close_ensup
    },
    read: {
        extern "C" fn read_ensup(_f: *mut IopFile, _p: *mut u8, _s: i32) -> i32 {
            -ENOTSUP
        }
        read_ensup
    },
    write: {
        extern "C" fn write_ensup(_f: *mut IopFile, _p: *const u8, _s: i32) -> i32 {
            -ENOTSUP
        }
        write_ensup
    },
    lseek: {
        extern "C" fn lseek_ensup(_f: *mut IopFile, _o: i32, _m: i32) -> i32 {
            -ENOTSUP
        }
        lseek_ensup
    },
    ioctl: esdrv_df_ioctl,
    remove: ext_eunsup_file_str,
    mkdir: {
        extern "C" fn mkdir_ensup(_f: *mut IopFile, _p: *const u8, _m: i32) -> i32 {
            -ENOTSUP
        }
        mkdir_ensup
    },
    rmdir: ext_eunsup_file_str,
    dopen: ext_eunsup_file_str,
    dclose: {
        extern "C" fn dclose_ensup(_f: *mut IopFile) -> i32 {
            -ENOTSUP
        }
        dclose_ensup
    },
    dread: {
        extern "C" fn dread_ensup(_f: *mut IopFile, _b: *mut IoxDirent) -> i32 {
            -ENOTSUP
        }
        dread_ensup
    },
    getstat: {
        extern "C" fn getstat_ensup(
            _f: *mut IopFile,
            _n: *const u8,
            _s: *mut IoxStat,
        ) -> i32 {
            -ENOTSUP
        }
        getstat_ensup
    },
    chstat: {
        extern "C" fn chstat_ensup(
            _f: *mut IopFile,
            _n: *const u8,
            _s: *mut IoxStat,
            _m: u32,
        ) -> i32 {
            -ENOTSUP
        }
        chstat_ensup
    },
    rename: ext_eunsup_str_str,
    chdir: ext_eunsup_file_str,
    sync: ext_eunsup_sync,
    mount: ext_eunsup_mount,
    umount: ext_eunsup_file_str,
    lseek64: ext_eunsup_lseek64,
    devctl: esdrv_df_devctl,
    symlink: ext_eunsup_str_str,
    readlink: ext_eunsup_readlink,
    ioctl2: esdrv_df_ioctl2,
};

struct DevWrapper(IopDevice);

// SAFETY: immutable descriptor pointing at 'static literals and the
// immutable ops table.
unsafe impl Sync for DevWrapper {}

static ESDRV: DevWrapper = DevWrapper(IopDevice {
    name: b"es_drv\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 0,
    desc: b"PSX ES DRIVER\0".as_ptr(),
    ops: &ESDRV_OPS as *const IopDeviceOpsX as *const prussia_iop_kernel::ioman::IopDeviceOps,
});

#[inline(never)]
fn esdrv_dev() -> *const IopDevice {
    core::hint::black_box(unsafe { core::ptr::addr_of!(ESDRV.0) })
}

/// `module_start`.
fn module_start() -> i32 {
    unsafe {
        if !add_ext_driver(esdrv_dev()).is_ok() {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

/// `module_stop`.
fn module_stop() -> i32 {
    unsafe {
        if DelDrv((*esdrv_dev()).name) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

/// `int _start(int argc, char *argv[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, _argv: *mut *mut u8) -> i32 {
    if argc >= 0 {
        module_start()
    } else {
        module_stop()
    }
}
