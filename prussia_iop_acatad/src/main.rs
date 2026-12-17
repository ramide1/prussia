//! `ARCADE_ATAD_driver` IOP module (ps2sdk `iop/arcade/acatad` port,
//! v1.80): SCE-compatible `atad` ATA device driver on top of acata.
//! Exports (`atad` v1.1): `_start` (0), `_retonly` (1),
//! `sceAtaTerminate` (2), `_retonly` (3), `sceAtaInit` (4),
//! `sceAtaSoftReset` (5), `sceAtaExecCmd` (6), `sceAtaWaitResult` (7),
//! `sceAtaGetError` (8), `sceAtaDmaTransfer` (9),
//! `sceAtaSecuritySetPassword` (10), `sceAtaSecurityUnLock` (11),
//! `sceAtaSecurityEraseUnit` (12), `sceAtaIdle` (13),
//! `sceAtaGetSceId` (14), `sceAtaSmartReturnStatus` (15),
//! `sceAtaSmartSaveAttr` (16), `sceAtaFlushCache` (17),
//! `sceAtaIdleImmediate` (18).
//!
//! Transliteration of `acatad.c` (AFL 2.0, ps2dev), `_start` aliased to
//! `sceAtaEntry` like upstream. Arcade hardware does not exist in this
//! environment: evidence is build + PCSX2 load (`modres`), not runtime
//! behaviour.
//!
//! Deviations: `memset` is a local byte loop; the unimplemented SCE
//! entry points keep upstream's `while (1);` hang. The device info
//! struct carries the full upstream `ata_devinfo_t` layout (the extra
//! fields stay zero).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{RegisterLibraryEntries, GetThreadId, SleepThread};
use prussia_iop_rt::imports::{
    acAtaRequest, acAtaSetup, ata_probe, printf, IrxExportTable,
};
use prussia_iop_rt::irx_id;

irx_id!("ARCADE_ATAD_driver", 1, 80);

/// `ATA_C_IDENTIFY_DEVICE`.
const ATA_C_IDENTIFY_DEVICE: u16 = 0xEC;
/// `ATA_C_SET_FEATURES`.
const ATA_C_SET_FEATURES: u16 = 0xEF;
/// `ATA_C_READ_DMA_WITHOUT_RETRIES`.
const ATA_C_READ_DMA_WITHOUT_RETRIES: u16 = 0xC9;
/// `ATA_C_WRITE_DMA`.
const ATA_C_WRITE_DMA: u16 = 0xCA;
/// `ATA_C_FLUSH_CACHE`.
const ATA_C_FLUSH_CACHE: u16 = 0xE7;

// ---- acata.h mirrors ----------------------------------------------------

/// `struct ac_queue`.
#[repr(C)]
pub struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `struct ac_ata_h`.
#[repr(C)]
pub struct AcAtaH {
    a_chain: AcQueue,
    a_ops: *mut c_void,
    a_arg: *mut c_void,
    a_buf: *mut c_void,
    a_size: u32,
    a_tmout: u32,
    a_state: u16,
    a_flag: u16,
}

/// `acAtaDone`.
type AcAtaDone = extern "C" fn(ata: *mut AcAtaData, arg: *mut c_void, ret: i32);

/// `struct ac_ata` (`acAtaData`).
#[repr(C)]
pub struct AcAtaData {
    ac_h: AcAtaH,
    ac_done: Option<AcAtaDone>,
    ac_command: [u16; 6],
}

/// `struct acatad_request_data`.
#[repr(C)]
struct RequestData {
    thid: i32,
    ret: i32,
}

/// `ata_devinfo_t` (atad.h).
#[repr(C)]
pub struct AtaDevinfo {
    pub exists: i32,
    pub has_packet: i32,
    pub total_sectors: u32,
    pub security_status: u32,
    pub lba48: u32,
    pub total_sectors_lba48: u32,
}

static mut G_DEVINFO: AtaDevinfo = AtaDevinfo {
    exists: 0,
    has_packet: 0,
    total_sectors: 0,
    security_status: 0,
    lba48: 0,
    total_sectors_lba48: 0,
};

static mut G_SECTORBUF: [u16; 256] = [0; 256];

#[inline(never)]
fn devinfo() -> *mut AtaDevinfo {
    core::hint::black_box(core::ptr::addr_of_mut!(G_DEVINFO))
}

#[inline(never)]
fn sectorbuf() -> *mut u16 {
    core::hint::black_box(core::ptr::addr_of_mut!(G_SECTORBUF) as *mut u16)
}

/// `on_request_done`: acata completion callback.
extern "C" fn on_request_done(_ata: *mut AcAtaData, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *mut RequestData;
        let thid = (*arg).thid;
        (*arg).ret = ret;
        (*arg).thid = 0;
        if thid != 0 {
            prussia_iop_kernel::imports::WakeupThread(thid);
        }
    }
}

/// `do_request`: submit one acata command and wait for its completion.
fn do_request(
    flag: i32,
    cmd: *mut u16,
    item: i32,
    buf: *mut c_void,
    size: i32,
) -> i32 {
    unsafe {
        let mut ata: AcAtaData = core::mem::zeroed();
        let mut reqd = RequestData { thid: 0, ret: 0 };
        let ata_ptr = acAtaSetup(
            &mut ata as *mut AcAtaData as *mut c_void,
            on_request_done as *mut c_void,
            &mut reqd as *mut RequestData as *mut c_void,
            5_000_000,
        );
        reqd.ret = 0;
        reqd.thid = GetThreadId();
        let result = acAtaRequest(ata_ptr, flag, cmd, item, buf, size);
        if result < 0 {
            return result;
        }
        while reqd.thid != 0 {
            SleepThread();
        }
        reqd.ret
    }
}

/// `do_identify`.
fn do_identify(device: i32, total_sectors: &mut u32) -> i32 {
    unsafe {
        let devident = ((device != 0) as u16) << 4;
        let sb = sectorbuf();
        let mut i = 0;
        while i < 256 {
            *sb.add(i) = 0;
            i += 1;
        }
        let mut cmd = [0u16; 4];
        cmd[0] = devident | 0x600;
        cmd[1] = ATA_C_IDENTIFY_DEVICE | 0x700;
        let err = do_request(
            (devident | 2) as i32,
            cmd.as_mut_ptr(),
            2,
            sb as *mut c_void,
            512,
        );
        if err < 0 {
            if err != -6 {
                printf(
                    b"%d:identify: unexpected error %d\n\0".as_ptr(),
                    device,
                    err,
                );
                return err;
            }
            return 0;
        }
        let mut model_no_i = 27;
        while model_no_i < 47 {
            let w = *sb.add(model_no_i as usize);
            *sb.add(model_no_i as usize) = ((w & 0xFF00) >> 8) | (w << 8);
            model_no_i += 1;
        }
        *sb.add(47) = 0;
        *total_sectors = (*sb.add(60) as u32) + ((*sb.add(61) as u32) << 16);
        printf(
            b"%d:identify:%d: %s\n\0".as_ptr(),
            device,
            err,
            sb.add(27),
        );
        1
    }
}

/// `do_setfeatures`.
fn do_setfeatures(device: i32, features: u8) -> i32 {
    unsafe {
        let mut cmd = [0u16; 4];
        cmd[0] = features as u16 | 0x200;
        cmd[1] = 0x03 | 0x100;
        cmd[2] = ATA_C_SET_FEATURES | 0x700;
        let err = do_request(
            (((device != 0) as i32) << 4) | 0x42,
            cmd.as_mut_ptr(),
            3,
            core::ptr::null_mut(),
            0,
        );
        if err < 0 {
            if err != -6 {
                printf(
                    b"%d:setfeatures: unexpected error %d\n\0".as_ptr(),
                    device,
                    err,
                );
                return err;
            }
            return 0;
        }
        1
    }
}

/// One DMA read/write transfer through acata.
fn do_dma_xfer(device: i32, lba: u32, buf: *mut c_void, nsectors: u32, write: bool) -> i32 {
    unsafe {
        let devident = ((device != 0) as u16) << 4;
        let mut cmd = [0u16; 8];
        cmd[0] = (nsectors as u16 & 0xFF) | 0x200;
        cmd[1] = (lba as u16 & 0xFF) | 0x300;
        cmd[2] = (((lba & 0xFF00) >> 8) as u16) | 0x400;
        cmd[3] = (((lba & 0xFF_0000) >> 16) as u16) | 0x500;
        cmd[4] = devident | 0x40 | (((lba & 0xFF00_0000) >> 24) as u16) | 0x600;
        cmd[5] = if write { ATA_C_WRITE_DMA } else { ATA_C_READ_DMA_WITHOUT_RETRIES } | 0x700;
        let flag = if write { devident | 0x47 } else { devident | 0x43 };
        let err = do_request(flag as i32, cmd.as_mut_ptr(), 6, buf, (nsectors << 9) as i32);
        if err < 0 {
            if err != -6 {
                printf(b"%d:read: unexpected error %d\n\0".as_ptr(), device, err);
                return err;
            }
            return 0;
        }
        let mut busywait_tmp = 0u32;
        while busywait_tmp < nsectors + 32 {
            busywait_tmp += 1;
        }
        1
    }
}

/// `do_flushcache`.
fn do_flushcache(device: i32) -> i32 {
    unsafe {
        let mut cmd = [0u16; 4];
        cmd[0] = 0x200;
        cmd[1] = 0x103;
        cmd[2] = ATA_C_FLUSH_CACHE | 0x700;
        let err = do_request(
            (((device != 0) as i32) << 4) | 0x42,
            cmd.as_mut_ptr(),
            3,
            core::ptr::null_mut(),
            0,
        );
        if err < 0 {
            if err != -6 {
                printf(
                    b"%d:flushcache: unexpected error %d\n\0".as_ptr(),
                    device,
                    err,
                );
                return err;
            }
            return 0;
        }
        1
    }
}

/// Upstream's unimplemented-entry hang (`while (1);`).
fn hang() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/// `sceAtaInit` (export 4).
#[no_mangle]
pub extern "C" fn sceAtaInit(device: i32) -> *mut AtaDevinfo {
    unsafe {
        let probe_res = ata_probe(0xB600_0000 as *mut u16);
        let di = devinfo();
        (*di).has_packet = 0;
        (*di).exists = (device == probe_res - 1) as i32;
        if device != probe_res - 1 {
            (*di).total_sectors = 0;
            return di;
        }
        let mut total_sectors = [0u32; 2];
        let ident_err = do_identify(device, &mut total_sectors[0]);
        if ident_err < 0 {
            printf(b"identify error %d\n\0".as_ptr(), ident_err);
            return core::ptr::null_mut();
        }
        do_setfeatures(device, 0x22);
        (*di).security_status = 255;
        (*di).total_sectors = total_sectors[0];
        printf(
            b"sceAtaInit %x %x %x\n\0".as_ptr(),
            device,
            (*di).exists,
            total_sectors[0],
        );
        di
    }
}

/// `sceAtaSoftReset` (export 5).
#[no_mangle]
pub extern "C" fn sceAtaSoftReset() -> i32 {
    unsafe {
        printf(b"sceAtaSoftReset\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaExecCmd` (export 6).
#[no_mangle]
pub extern "C" fn sceAtaExecCmd(
    _buf: *mut c_void,
    _blkcount: u32,
    _feature: u16,
    _nsector: u16,
    _sector: u16,
    _lcyl: u16,
    _hcyl: u16,
    _select: u16,
    _command: u16,
) -> i32 {
    unsafe {
        printf(b"sceAtaExecCmd\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaWaitResult` (export 7).
#[no_mangle]
pub extern "C" fn sceAtaWaitResult() -> i32 {
    unsafe {
        printf(b"sceAtaWaitResult\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaGetError` (export 8).
#[no_mangle]
pub extern "C" fn sceAtaGetError() -> i32 {
    unsafe {
        printf(b"sceAtaGetError\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaDmaTransfer` (export 9).
#[no_mangle]
pub extern "C" fn sceAtaDmaTransfer(
    device: i32,
    buf: *mut c_void,
    lba: u32,
    nsectors: u32,
    dir: i32,
) -> i32 {
    let err = if dir == 1 {
        do_dma_xfer(device, lba, buf, nsectors, true)
    } else {
        do_dma_xfer(device, lba, buf, nsectors, false)
    };
    if err != 1 {
        unsafe {
            printf(b"dma error\n\0".as_ptr());
        }
        hang();
    }
    0
}

/// `sceAtaSecuritySetPassword` (export 10).
#[no_mangle]
pub extern "C" fn sceAtaSecuritySetPassword(_device: i32, _password: *mut c_void) -> i32 {
    unsafe {
        printf(b"sceAtaSecuritySetPassword\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaSecurityUnLock` (export 11).
#[no_mangle]
pub extern "C" fn sceAtaSecurityUnLock(_device: i32, _password: *mut c_void) -> i32 {
    unsafe {
        printf(b"sceAtaSecurityUnLock\n\0".as_ptr());
    }
    0
}

/// `sceAtaSecurityEraseUnit` (export 12).
#[no_mangle]
pub extern "C" fn sceAtaSecurityEraseUnit(_device: i32) -> i32 {
    unsafe {
        printf(b"sceAtaSecurityEraseUnit\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaIdle` (export 13).
#[no_mangle]
pub extern "C" fn sceAtaIdle(_device: i32, _period: i32) -> i32 {
    unsafe {
        printf(b"sceAtaIdle\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaGetSceId` (export 14).
#[no_mangle]
pub extern "C" fn sceAtaGetSceId(_device: i32, _data: *mut c_void) -> i32 {
    unsafe {
        printf(b"sceAtaGetSceId\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaSmartReturnStatus` (export 15).
#[no_mangle]
pub extern "C" fn sceAtaSmartReturnStatus(_device: i32) -> i32 {
    unsafe {
        printf(b"sceAtaSmartReturnStatus\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaSmartSaveAttr` (export 16).
#[no_mangle]
pub extern "C" fn sceAtaSmartSaveAttr(_device: i32) -> i32 {
    unsafe {
        printf(b"sceAtaSmartSaveAttr\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaFlushCache` (export 17).
#[no_mangle]
pub extern "C" fn sceAtaFlushCache(device: i32) -> i32 {
    do_flushcache(device);
    0
}

/// `sceAtaIdleImmediate` (export 18).
#[no_mangle]
pub extern "C" fn sceAtaIdleImmediate(_device: i32) -> i32 {
    unsafe {
        printf(b"sceAtaIdleImmediate\n\0".as_ptr());
    }
    hang()
}

/// `sceAtaTerminate` (export 2).
#[no_mangle]
pub extern "C" fn sceAtaTerminate() -> i32 {
    unsafe {
        printf(b" sceAtaTerminate\n\0".as_ptr());
    }
    0
}

/// `_retonly` (exports 1 and 3).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `atad` v1.1 export table (defined in asm below).
    static _exp_atad: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_atad))
}

/// `int sceAtaEntry()` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            printf(b"atad: module already loaded\n\0".as_ptr());
        }
        printf(b"sceAtaEntry\n\0".as_ptr());
    }
    0
}

// atad v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_atad\n",
    "_exp_atad:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"atad\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word sceAtaTerminate\n",
    ".word _retonly\n",
    ".word sceAtaInit\n",
    ".word sceAtaSoftReset\n",
    ".word sceAtaExecCmd\n",
    ".word sceAtaWaitResult\n",
    ".word sceAtaGetError\n",
    ".word sceAtaDmaTransfer\n",
    ".word sceAtaSecuritySetPassword\n",
    ".word sceAtaSecurityUnLock\n",
    ".word sceAtaSecurityEraseUnit\n",
    ".word sceAtaIdle\n",
    ".word sceAtaGetSceId\n",
    ".word sceAtaSmartReturnStatus\n",
    ".word sceAtaSmartSaveAttr\n",
    ".word sceAtaFlushCache\n",
    ".word sceAtaIdleImmediate\n",
    ".word 0\n",
);
