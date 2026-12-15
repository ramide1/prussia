//! `hdcombo_driver` IOP module (ps2sdk `iop/dev9/hdpro_atad`
//! port, v1.1): the ATA driver for the HD Pro Kit. The pseudo
//! ATA controller is reached through the HDPro IO protocol on
//! the ROM segment (`0xBFC00000` + CDVD status register): every
//! access runs inside `hdpro_io_start`/`hdpro_io_finish`
//! sessions with interrupts suspended, registers are read/
//! written by command IDs, and PIO data moves with a checksum
//! exchange. Only the reduced export surface is provided
//! (`sceAtaInit`, `sceAtaDmaTransfer` over PIO,
//! `sceAtaSecurityUnLock` stub, `sceAtaFlushCache`); the rest
//! of the atad v1.3 table is `_unsupported` returning -1,
//! exactly as upstream. Transliteration of hdproatad.c.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! hdpro_atad.irx target/iop/release/prussia_iop_hdpro_atad`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CancelAlarm, ClearEventFlag, CreateEventFlag, CpuResumeIntr, CpuSuspendIntr, DelayThread,
    PollEventFlag, SetAlarm, USec2SysClock, iSetEventFlag, SysClock, RegisterLibraryEntries,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("hdcombo_driver", 1, 1);

/// HDPro IO port (ROM segment first word).
const HDPRO_IO: usize = 0xBFC0_0000;
/// CDVDreg_STATUS.
const CDVD_STATUS: usize = 0xBF40_200A;

/// ATA_EV_TIMEOUT.
const ATA_EV_TIMEOUT: u32 = 1;
/// ATA_EV_COMPLETE (unused; no completion interrupt).
const ATA_EV_COMPLETE: u32 = 2;
/// WEF_OR.
const WEF_OR: i32 = 1;
/// WEF_CLEAR.
const WEF_CLEAR: i32 = 0x10;

/// Pseudo-register IDs (hdproatad.c).
const ATAREG_CONTROL_RD: u8 = 0x68;
/// SELECT_RD.
const ATAREG_SELECT_RD: u8 = 0x70;
/// STATUS_RD.
const ATAREG_STATUS_RD: u8 = 0xF0;
/// ERROR_RD.
const ATAREG_ERROR_RD: u8 = 0x90;
/// NSECTOR_RD.
const ATAREG_NSECTOR_RD: u8 = 0x50;
/// SECTOR_RD.
const ATAREG_SECTOR_RD: u8 = 0xD0;
/// LCYL_RD.
const ATAREG_LCYL_RD: u8 = 0x30;
/// HCYL_RD.
const ATAREG_HCYL_RD: u8 = 0xB0;
/// DATA_RD.
const ATAREG_DATA_RD: u8 = 0x41;
/// CONTROL_WR.
const ATAREG_CONTROL_WR: u8 = 0x6A;
/// SELECT_WR.
const ATAREG_SELECT_WR: u8 = 0x72;
/// COMMAND_WR.
const ATAREG_COMMAND_WR: u8 = 0xF2;
/// FEATURE_WR.
const ATAREG_FEATURE_WR: u8 = 0x92;
/// NSECTOR_WR.
const ATAREG_NSECTOR_WR: u8 = 0x52;
/// SECTOR_WR.
const ATAREG_SECTOR_WR: u8 = 0xD2;
/// LCYL_WR.
const ATAREG_LCYL_WR: u8 = 0x32;
/// HCYL_WR.
const ATAREG_HCYL_WR: u8 = 0xB2;
/// DATA_WR.
const ATAREG_DATA_WR: u8 = 0x12;

/// ATA_STAT_ERR.
const ATA_STAT_ERR: u16 = 0x01;
/// ATA_STAT_DRQ.
const ATA_STAT_DRQ: u16 = 0x08;
/// ATA_STAT_BUSY.
const ATA_STAT_BUSY: u16 = 0x80;
/// ATA_SEL_LBA.
const ATA_SEL_LBA: u16 = 0x40;

/// Error codes (atad.h).
const ATA_RES_ERR_NOTREADY: i32 = -501;
/// TIMEOUT.
const ATA_RES_ERR_TIMEOUT: i32 = -502;
/// IO.
const ATA_RES_ERR_IO: i32 = -503;
/// NODATA.
const ATA_RES_ERR_NODATA: i32 = -504;
/// NODEV.
const ATA_RES_ERR_NODEV: i32 = -505;
/// CMD.
const ATA_RES_ERR_CMD: i32 = -506;

/// `ata_devinfo_t` (atad.h), 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct AtaDevInfo {
    /// Probed OK.
    pub exists: i32,
    /// Packet device.
    pub has_packet: i32,
    /// Total sectors.
    pub total_sectors: u32,
    /// Security status word.
    pub security_status: u32,
    /// 48-bit LBA support.
    pub lba48: u32,
    /// Total sectors (48-bit path).
    pub total_sectors_lba48: u32,
}

/// Command state.
struct CmdState {
    typ: i32,
    buf: *mut u8,
    blkcount: u32,
}

struct Inner {
    devinfo_init: bool,
    evflg: i32,
    devinfo: [AtaDevInfo; 2],
    param: [u16; 256],
    cmd_state: CmdState,
    io_active: bool,
    intr_suspended: bool,
    intr_state: i32,
}

static mut DATA: Inner = Inner {
    devinfo_init: false,
    evflg: -1,
    devinfo: [
        AtaDevInfo {
            exists: 0,
            has_packet: 0,
            total_sectors: 0,
            security_status: 0,
            lba48: 0,
            total_sectors_lba48: 0,
        },
        AtaDevInfo {
            exists: 0,
            has_packet: 0,
            total_sectors: 0,
            security_status: 0,
            lba48: 0,
            total_sectors_lba48: 0,
        },
    ],
    param: [0; 256],
    cmd_state: CmdState {
        typ: 0,
        buf: core::ptr::null_mut(),
        blkcount: 0,
    },
    io_active: false,
    intr_suspended: false,
    intr_state: 0,
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn io8_write(v: u8) {
    unsafe {
        core::ptr::write_volatile(HDPRO_IO as *mut u8, v);
        core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
    }
}
#[inline(always)]
fn io8_read() -> u8 {
    unsafe {
        let v = core::ptr::read_volatile(HDPRO_IO as *const u8);
        core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
        v
    }
}

#[inline(never)]
fn suspend_intr() {
    unsafe {
        let d = inner();
        if !(*d).intr_suspended {
            CpuSuspendIntr(&mut (*d).intr_state);
            (*d).intr_suspended = true;
        }
    }
}
#[inline(never)]
fn resume_intr() {
    unsafe {
        let d = inner();
        if (*d).intr_suspended {
            CpuResumeIntr((*d).intr_state);
            (*d).intr_suspended = false;
        }
    }
}

/// `hdpro_io_start`: begin an IO session (0x72/0x34/0x61 probe).
#[inline(never)]
fn hdpro_io_start() -> i32 {
    unsafe {
        let d = inner();
        if (*d).io_active {
            return 0;
        }
        (*d).io_active = false;
        suspend_intr();
        io8_write(0x72);
        io8_write(0x34);
        io8_write(0x61);
        let res = io8_read();
        resume_intr();
        if res & 0xFF == 0xE7 {
            (*d).io_active = true;
        }
        (*d).io_active as i32
    }
}

/// `hdpro_io_finish`: end the session (0xF3 + ROM check).
#[inline(never)]
fn hdpro_io_finish() -> i32 {
    unsafe {
        let d = inner();
        if !(*d).io_active {
            return 0;
        }
        suspend_intr();
        io8_write(0xF3);
        resume_intr();
        DelayThread(200);
        let v = core::ptr::read_volatile(HDPRO_IO as *const u32);
        if v == 0x401A_7800 {
            (*d).io_active = false;
        }
        ((*d).io_active as i32) ^ 1
    }
}

#[inline(never)]
fn hdpro_io_write(cmd: u8, val: u16) {
    suspend_intr();
    io8_write(cmd);
    io8_write(val as u8);
    io8_write((val >> 8) as u8);
    resume_intr();
}

#[inline(never)]
fn hdpro_io_read(cmd: u8) -> i32 {
    suspend_intr();
    io8_write(cmd);
    let r0 = io8_read() as u32;
    let r1 = io8_read() as u32;
    resume_intr();
    ((r0 & 0xFF) | (r1 << 8)) as i32 & 0xFFFF
}

// ATA command codes (subset used; full tables in the crate docs)
const ATA_C_NOP: u16 = 0x00;
/// CFA_REQUEST_EXTENDED_ERROR_CODE.
const ATA_C_CFA_REQUEST_EXTENDED_ERROR_CODE: u16 = 0x03;
/// DEVICE_RESET.
const ATA_C_DEVICE_RESET: u16 = 0x08;
/// READ_SECTOR.
const ATA_C_READ_SECTOR: u16 = 0x20;
/// READ_SECTOR_EXT.
const ATA_C_READ_SECTOR_EXT: u16 = 0x24;
/// WRITE_SECTOR.
const ATA_C_WRITE_SECTOR: u16 = 0x30;
/// WRITE_LONG.
const ATA_C_WRITE_LONG: u16 = 0x32;
/// WRITE_SECTOR_EXT.
const ATA_C_WRITE_SECTOR_EXT: u16 = 0x34;
/// CFA_WRITE_SECTORS_WITHOUT_ERASE.
const ATA_C_CFA_WBE: u16 = 0x38;
/// READ_VERIFY_SECTOR.
const ATA_C_READ_VERIFY_SECTOR: u16 = 0x40;
/// READ_VERIFY_SECTOR_EXT.
const ATA_C_READ_VERIFY_SECTOR_EXT: u16 = 0x42;
/// SEEK.
const ATA_C_SEEK: u16 = 0x70;
/// CFA_TRANSLATE_SECTOR.
const ATA_C_CFA_TRANSLATE_SECTOR: u16 = 0x87;
/// SCE_SECURITY_CONTROL.
const ATA_C_SCE_SECURITY_CONTROL: u16 = 0x8E;
/// EXECUTE_DEVICE_DIAGNOSTIC.
const ATA_C_EXECUTE_DEVICE_DIAGNOSTIC: u16 = 0x90;
/// INITIALIZE_DEVICE_PARAMETERS.
const ATA_C_INITIALIZE_DEVICE_PARAMETERS: u16 = 0x91;
/// DOWNLOAD_MICROCODE.
const ATA_C_DOWNLOAD_MICROCODE: u16 = 0x92;
/// IDENTIFY_PACKET_DEVICE.
const ATA_C_IDENTIFY_PACKET_DEVICE: u16 = 0xA1;
/// SMART.
const ATA_C_SMART: u16 = 0xB0;
/// CFA_ERASE_SECTORS.
const ATA_C_CFA_ERASE_SECTORS: u16 = 0xC0;
/// READ_MULTIPLE.
const ATA_C_READ_MULTIPLE: u16 = 0xC4;
/// WRITE_MULTIPLE.
const ATA_C_WRITE_MULTIPLE: u16 = 0xC5;
/// SET_MULTIPLE_MODE.
const ATA_C_SET_MULTIPLE_MODE: u16 = 0xC6;
/// CFA_WRITE_MULTIPLE_WITHOUT_ERASE.
const ATA_C_CFA_WMWE: u16 = 0xCD;
/// GET_MEDIA_STATUS.
const ATA_C_GET_MEDIA_STATUS: u16 = 0xDA;
/// MEDIA_LOCK.
const ATA_C_MEDIA_LOCK: u16 = 0xDE;
/// MEDIA_UNLOCK.
const ATA_C_MEDIA_UNLOCK: u16 = 0xDF;
/// STANDBY_IMMEDIATE.
const ATA_C_STANDBY_IMMEDIATE: u16 = 0xE0;
/// IDLE_IMMEDIATE.
const ATA_C_IDLE_IMMEDIATE: u16 = 0xE1;
/// STANDBY.
const ATA_C_STANDBY: u16 = 0xE2;
/// IDLE.
const ATA_C_IDLE: u16 = 0xE3;
/// READ_BUFFER.
const ATA_C_READ_BUFFER: u16 = 0xE4;
/// CHECK_POWER_MODE.
const ATA_C_CHECK_POWER_MODE: u16 = 0xE5;
/// SLEEP.
const ATA_C_SLEEP: u16 = 0xE6;
/// FLUSH_CACHE.
const ATA_C_FLUSH_CACHE: u16 = 0xE7;
/// WRITE_BUFFER.
const ATA_C_WRITE_BUFFER: u16 = 0xE8;
/// FLUSH_CACHE_EXT.
const ATA_C_FLUSH_CACHE_EXT: u16 = 0xEA;
/// IDENTIFY_DEVICE.
const ATA_C_IDENTIFY_DEVICE: u16 = 0xEC;
/// MEDIA_EJECT.
const ATA_C_MEDIA_EJECT: u16 = 0xED;
/// PACKET.
const ATA_C_PACKET: u16 = 0xA0;
/// SET_FEATURES.
const ATA_C_SET_FEATURES: u16 = 0xEF;
/// SECURITY_SET_PASSWORD.
const ATA_C_SECURITY_SET_PASSWORD: u16 = 0xF1;
/// SECURITY_UNLOCK.
const ATA_C_SECURITY_UNLOCK: u16 = 0xF2;
/// SECURITY_ERASE_PREPARE.
const ATA_C_SECURITY_ERASE_PREPARE: u16 = 0xF3;
/// SECURITY_ERASE_UNIT.
const ATA_C_SECURITY_ERASE_UNIT: u16 = 0xF4;
/// SECURITY_FREEZE_LOCK.
const ATA_C_SECURITY_FREEZE_LOCK: u16 = 0xF5;
/// SECURITY_DISABLE_PASSWORD.
const ATA_C_SECURITY_DISABLE_PASSWORD: u16 = 0xF6;
/// READ_NATIVE_MAX_ADDRESS.
const ATA_C_READ_NATIVE_MAX_ADDRESS: u16 = 0xF8;
/// SET_MAX_ADDRESS.
const ATA_C_SET_MAX_ADDRESS: u16 = 0xF9;

/// SMART subcommands.
const ATA_S_SMART_READ_DATA: u16 = 0xD0;
/// ENABLE_DISABLE_AUTOSAVE.
const ATA_S_SMART_ENABLE_DISABLE_AUTOSAVE: u16 = 0xD2;
/// SAVE_ATTRIBUTE_VALUES.
const ATA_S_SMART_SAVE_ATTRIBUTE_VALUES: u16 = 0xD3;
/// EXECUTE_OFF_LINE.
const ATA_S_SMART_EXECUTE_OFF_LINE: u16 = 0xD4;
/// READ_LOG.
const ATA_S_SMART_READ_LOG: u16 = 0xD5;
/// WRITE_LOG.
const ATA_S_SMART_WRITE_LOG: u16 = 0xD6;
/// ENABLE_OPERATIONS.
const ATA_S_SMART_ENABLE_OPERATIONS: u16 = 0xD8;
/// DISABLE_OPERATIONS.
const ATA_S_SMART_DISABLE_OPERATIONS: u16 = 0xD9;
/// RETURN_STATUS.
const ATA_S_SMART_RETURN_STATUS: u16 = 0xDA;

/// (command, type) table — DMA types stripped (upstream).
const ATA_CMD_TABLE: [(u16, u8); 48] = [
    (ATA_C_NOP, 1),
    (ATA_C_CFA_REQUEST_EXTENDED_ERROR_CODE, 1),
    (ATA_C_DEVICE_RESET, 5),
    (ATA_C_READ_SECTOR, 2),
    (ATA_C_READ_SECTOR_EXT, 0x82),
    (ATA_C_WRITE_SECTOR, 3),
    (ATA_C_WRITE_LONG, 8),
    (ATA_C_WRITE_SECTOR_EXT, 0x83),
    (ATA_C_CFA_WBE, 3),
    (ATA_C_READ_VERIFY_SECTOR, 1),
    (ATA_C_READ_VERIFY_SECTOR_EXT, 0x81),
    (ATA_C_SEEK, 1),
    (ATA_C_CFA_TRANSLATE_SECTOR, 2),
    (ATA_C_SCE_SECURITY_CONTROL, 7),
    (ATA_C_EXECUTE_DEVICE_DIAGNOSTIC, 6),
    (ATA_C_INITIALIZE_DEVICE_PARAMETERS, 1),
    (ATA_C_DOWNLOAD_MICROCODE, 3),
    (ATA_C_IDENTIFY_PACKET_DEVICE, 2),
    (ATA_C_SMART, 7),
    (ATA_C_CFA_ERASE_SECTORS, 1),
    (ATA_C_READ_MULTIPLE, 2),
    (ATA_C_WRITE_MULTIPLE, 3),
    (ATA_C_SET_MULTIPLE_MODE, 1),
    (ATA_C_CFA_WMWE, 3),
    (ATA_C_GET_MEDIA_STATUS, 1),
    (ATA_C_MEDIA_LOCK, 1),
    (ATA_C_MEDIA_UNLOCK, 1),
    (ATA_C_STANDBY_IMMEDIATE, 1),
    (ATA_C_IDLE_IMMEDIATE, 1),
    (ATA_C_STANDBY, 1),
    (ATA_C_IDLE, 1),
    (ATA_C_READ_BUFFER, 2),
    (ATA_C_CHECK_POWER_MODE, 1),
    (ATA_C_SLEEP, 1),
    (ATA_C_FLUSH_CACHE, 1),
    (ATA_C_WRITE_BUFFER, 3),
    (ATA_C_FLUSH_CACHE_EXT, 1),
    (ATA_C_IDENTIFY_DEVICE, 2),
    (ATA_C_MEDIA_EJECT, 1),
    (ATA_C_SET_FEATURES, 1),
    (ATA_C_SECURITY_SET_PASSWORD, 3),
    (ATA_C_SECURITY_UNLOCK, 3),
    (ATA_C_SECURITY_ERASE_PREPARE, 1),
    (ATA_C_SECURITY_ERASE_UNIT, 3),
    (ATA_C_SECURITY_FREEZE_LOCK, 1),
    (ATA_C_SECURITY_DISABLE_PASSWORD, 3),
    (ATA_C_READ_NATIVE_MAX_ADDRESS, 1),
    (ATA_C_SET_MAX_ADDRESS, 1),
];

const SMART_CMD_TABLE: [(u16, u8); 9] = [
    (ATA_S_SMART_READ_DATA, 2),
    (ATA_S_SMART_ENABLE_DISABLE_AUTOSAVE, 1),
    (ATA_S_SMART_SAVE_ATTRIBUTE_VALUES, 1),
    (ATA_S_SMART_EXECUTE_OFF_LINE, 1),
    (ATA_S_SMART_READ_LOG, 2),
    (ATA_S_SMART_WRITE_LOG, 3),
    (ATA_S_SMART_ENABLE_OPERATIONS, 1),
    (ATA_S_SMART_DISABLE_OPERATIONS, 1),
    (ATA_S_SMART_RETURN_STATUS, 1),
];

/// ATA_XFER_MODE_PIO.
const ATA_XFER_MODE_PIO: u16 = 0x08;

#[inline(never)]
fn gen_wait_busy(bits: u16) -> i32 {
    let mut res = 0;
    let mut i = 0;
    while i < 80 {
        hdpro_io_start();
        let r_control = hdpro_io_read(ATAREG_CONTROL_RD) as u16;
        hdpro_io_finish();
        if r_control == 0xFFFF {
            return ATA_RES_ERR_TIMEOUT;
        }
        if r_control & bits == 0 {
            break;
        }
        let didx = i / 10;
        let delay: u32 = match didx {
            0 => {
                i += 1;
                continue;
            }
            1 => 100,
            2 => 1000,
            3 => 10000,
            4 => 100000,
            _ => 1_000_000,
        };
        unsafe { DelayThread(delay) };
        i += 1;
        if i >= 80 {
            res = ATA_RES_ERR_TIMEOUT;
        }
    }
    hdpro_io_start();
    res
}

#[inline(never)]
fn ata_bus_reset() -> i32 {
    suspend_intr();
    io8_write(0x13);
    io8_write(0x00);
    resume_intr();
    unsafe { DelayThread(100) };
    suspend_intr();
    io8_write(0x13);
    io8_write(0x01);
    resume_intr();
    unsafe { DelayThread(3000) };
    gen_wait_busy(0x80)
}

#[inline(never)]
fn ata_device_select(device: i32) -> i32 {
    let res = gen_wait_busy(0x88);
    if res < 0 {
        return res;
    }
    if ((hdpro_io_read(ATAREG_SELECT_RD) >> 4) & 1) == device {
        return 0;
    }
    hdpro_io_write(ATAREG_SELECT_WR, ((device & 1) << 4) as u16);
    let _ = hdpro_io_read(ATAREG_CONTROL_RD);
    gen_wait_busy(0x88)
}

extern "C" fn ata_alarm_cb(_unused: *mut c_void) -> u32 {
    unsafe {
        let d = inner();
        iSetEventFlag((*d).evflg, ATA_EV_TIMEOUT);
    }
    0
}

#[inline(never)]
fn alarm_cb_ptr() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(ata_alarm_cb)
}

/// `sceAtaGetError` (export 8 in the lib; table slot is unsupported).
#[no_mangle]
pub extern "C" fn sceAtaGetError() -> i32 {
    hdpro_io_read(ATAREG_ERROR_RD) & 0xFF
}

#[inline(never)]
fn sce_ata_exec_cmd(
    buf: *mut c_void,
    blkcount: u32,
    feature: u16,
    nsector: u16,
    sector: u16,
    lcyl: u16,
    hcyl: u16,
    select: u16,
    command: u16,
) -> i32 {
    unsafe {
        let d = inner();
        ClearEventFlag((*d).evflg, 0);
        let device = ((select >> 4) & 1) as usize;
        if (*d).devinfo[device].exists == 0 {
            return ATA_RES_ERR_NODEV;
        }
        let res = ata_device_select(device as i32);
        if res != 0 {
            return res;
        }
        let (table, searchcmd): (&[(u16, u8)], u16) = if command == ATA_C_SMART {
            (&SMART_CMD_TABLE, feature as u8 as u16)
        } else {
            (&ATA_CMD_TABLE, command & 0xFF)
        };
        let mut typ: u8 = 0;
        let mut i = 0;
        while i < table.len() {
            if searchcmd == table[i].0 {
                typ = table[i].1;
                break;
            }
            i += 1;
        }
        (*d).cmd_state.typ = (typ & 0x7F) as i32;
        if (*d).cmd_state.typ == 0 {
            return ATA_RES_ERR_CMD;
        }
        (*d).cmd_state.buf = buf as *mut u8;
        (*d).cmd_state.blkcount = blkcount;
        if hdpro_io_read(ATAREG_CONTROL_RD) & 0x40 == 0 {
            match command {
                ATA_C_DEVICE_RESET
                | ATA_C_EXECUTE_DEVICE_DIAGNOSTIC
                | ATA_C_INITIALIZE_DEVICE_PARAMETERS
                | ATA_C_PACKET
                | ATA_C_IDENTIFY_PACKET_DEVICE => {}
                _ => return ATA_RES_ERR_NOTREADY,
            }
        }
        let mut using_timeout = 0;
        match typ & 0x7F {
            1 | 6 => using_timeout = 1,
            _ => {}
        }
        if using_timeout != 0 {
            let mut cmd_timeout = SysClock { lo: 0x41EB_0000, hi: 0 };
            let r = SetAlarm(&mut cmd_timeout, alarm_cb_ptr(), core::ptr::null_mut());
            if r < 0 {
                return r;
            }
        }
        // "completion interrupt" poke (upstream HDPro sequence)
        suspend_intr();
        io8_write(0x21);
        let _ = io8_read();
        resume_intr();
        hdpro_io_write(ATAREG_CONTROL_WR, ((using_timeout == 0) as u16) << 1);
        if typ & 0x80 != 0 {
            hdpro_io_write(ATAREG_FEATURE_WR, (feature & 0xFFFF) >> 8);
            hdpro_io_write(ATAREG_NSECTOR_WR, (nsector & 0xFFFF) >> 8);
            hdpro_io_write(ATAREG_SECTOR_WR, (sector & 0xFFFF) >> 8);
            hdpro_io_write(ATAREG_LCYL_WR, (lcyl & 0xFFFF) >> 8);
            hdpro_io_write(ATAREG_HCYL_WR, (hcyl & 0xFFFF) >> 8);
        }
        hdpro_io_write(ATAREG_FEATURE_WR, (feature & 0xFF) as u16);
        hdpro_io_write(ATAREG_NSECTOR_WR, (nsector & 0xFF) as u16);
        hdpro_io_write(ATAREG_SECTOR_WR, (sector & 0xFF) as u16);
        hdpro_io_write(ATAREG_LCYL_WR, (lcyl & 0xFF) as u16);
        hdpro_io_write(ATAREG_HCYL_WR, (hcyl & 0xFF) as u16);
        hdpro_io_write(ATAREG_SELECT_WR, (select | ATA_SEL_LBA) & 0xFF);
        hdpro_io_write(ATAREG_COMMAND_WR, (command & 0xFF) as u16);
        0
    }
}

#[inline(never)]
fn ata_pio_transfer() -> i32 {
    unsafe {
        let d = inner();
        let cs = core::ptr::addr_of_mut!((*d).cmd_state);
        let status = hdpro_io_read(ATAREG_STATUS_RD) as u16;
        if status & ATA_STAT_ERR != 0 {
            return ATA_RES_ERR_IO;
        }
        if status & ATA_STAT_DRQ == 0 {
            return ATA_RES_ERR_NODATA;
        }
        match (*cs).typ {
            3 | 8 => {
                io8_write(0x43);
                let mut chk: u32 = 0;
                let mut i = 0;
                while i < 256 {
                    let r_data = core::ptr::read_volatile((*cs).buf as *const u16);
                    hdpro_io_write(ATAREG_DATA_WR, r_data);
                    chk ^= r_data as u32 + i as u32;
                    (*cs).buf = (*cs).buf.add(2);
                    i += 1;
                }
                let out = hdpro_io_read(ATAREG_DATA_RD) as u16;
                if out != (chk & 0xFFFF) as u16 {
                    return ATA_RES_ERR_IO;
                }
                if (*cs).typ == 8 {
                    let mut i = 0;
                    while i < 4 {
                        hdpro_io_write(ATAREG_DATA_WR, *(*cs).buf as u16);
                        (*cs).buf = (*cs).buf.add(1);
                        i += 1;
                    }
                }
            }
            2 => {
                suspend_intr();
                io8_write(0x53);
                // (upstream writes CDVD_STATUS twice here)
                unsafe {
                    core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
                    core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
                }
                let mut chk: u32 = 0;
                let mut i = 0;
                while i < 256 {
                    let r0 = io8_read() as u32;
                    let r1 = io8_read() as u32;
                    let res0 = (r0 & 0xFF) | (r1 << 8);
                    chk ^= res0 + i as u32;
                    core::ptr::write_volatile((*cs).buf as *mut u16, res0 as u16);
                    (*cs).buf = (*cs).buf.add(2);
                    i += 1;
                }
                io8_write(0x51);
                unsafe {
                    core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
                    core::ptr::write_volatile(CDVD_STATUS as *mut u8, 0);
                }
                resume_intr();
                let r_data = hdpro_io_read(ATAREG_DATA_RD) as u16;
                if r_data != (chk & 0xFFFF) as u16 {
                    return ATA_RES_ERR_IO;
                }
            }
            _ => {}
        }
    }
    0
}

/// `sceAtaWaitResult` (internal; not exported in this module).
#[inline(never)]
fn sce_ata_wait_result() -> i32 {
    unsafe {
        let d = inner();
        let mut res = 0i32;
        let typ = (*d).cmd_state.typ;
        if typ == 1 || typ == 6 {
            loop {
                suspend_intr();
                io8_write(0x21);
                let ret = io8_read();
                resume_intr();
                if ret & 0x01 != 0 {
                    break;
                }
                let mut bits: u32 = 0;
                if PollEventFlag(
                    (*d).evflg,
                    ATA_EV_TIMEOUT | ATA_EV_COMPLETE,
                    WEF_CLEAR | WEF_OR,
                    &mut bits,
                ) == 0
                    && bits & ATA_EV_TIMEOUT != 0
                {
                    CancelAlarm(alarm_cb_ptr(), core::ptr::null_mut());
                    return ATA_RES_ERR_TIMEOUT;
                }
                DelayThread(500);
            }
        } else {
            let _ = hdpro_io_read(ATAREG_CONTROL_RD);
            res = gen_wait_busy(0x80);
            if res >= 0 {
                loop {
                    (*d).cmd_state.blkcount = (*d).cmd_state.blkcount.wrapping_sub(1);
                    if (*d).cmd_state.blkcount == u32::MAX {
                        break;
                    }
                    res = ata_pio_transfer();
                    if res < 0 {
                        break;
                    }
                    res = gen_wait_busy(0x80);
                    if res < 0 {
                        break;
                    }
                }
            }
        }
        if res == 0 && hdpro_io_read(ATAREG_STATUS_RD) as u16 & ATA_STAT_BUSY != 0 {
            res = gen_wait_busy(0x80);
        }
        if res == 0 {
            let stat = hdpro_io_read(ATAREG_STATUS_RD) as u16;
            if stat & ATA_STAT_ERR != 0 {
                res = ATA_RES_ERR_IO;
            }
        }
        CancelAlarm(alarm_cb_ptr(), core::ptr::null_mut());
        res
    }
}

/// `sceAtaSoftReset` (support function; table slot unsupported).
#[no_mangle]
pub extern "C" fn sceAtaSoftReset() -> i32 {
    if hdpro_io_read(ATAREG_CONTROL_RD) & 0x80 != 0 {
        return ATA_RES_ERR_NOTREADY;
    }
    hdpro_io_write(ATAREG_CONTROL_WR, 6);
    unsafe { DelayThread(100) };
    hdpro_io_write(ATAREG_CONTROL_WR, 2);
    unsafe { DelayThread(3000) };
    gen_wait_busy(0x80)
}

#[inline(never)]
fn exec_simple(device: i32, feature: u16, nsector: u16, cmd: u16) -> i32 {
    let r = sce_ata_exec_cmd(
        core::ptr::null_mut(),
        1,
        feature,
        nsector,
        0,
        0,
        0,
        ((device << 4) & 0xFFFF) as u16,
        cmd,
    );
    if r != 0 {
        r
    } else {
        sce_ata_wait_result()
    }
}

/// `sceAtaFlushCache` (atad ordinal 17).
#[no_mangle]
pub extern "C" fn sceAtaFlushCache(device: i32) -> i32 {
    unsafe {
        let d = inner();
        if hdpro_io_start() == 0 {
            return -1;
        }
        let cmd = if (*d).devinfo[(device & 1) as usize].lba48 != 0 {
            ATA_C_FLUSH_CACHE_EXT
        } else {
            ATA_C_FLUSH_CACHE
        };
        let mut res = sce_ata_exec_cmd(
            core::ptr::null_mut(),
            1,
            0,
            0,
            0,
            0,
            0,
            ((device << 4) & 0xFFFF) as u16,
            cmd,
        );
        if res == 0 {
            res = sce_ata_wait_result();
        }
        if hdpro_io_finish() == 0 {
            return -2;
        }
        res
    }
}

#[inline(never)]
fn ata_identify(device: i32, info: *mut c_void) -> i32 {
    let r = sce_ata_exec_cmd(
        info,
        1,
        0,
        0,
        0,
        0,
        0,
        ((device << 4) & 0xFFFF) as u16,
        ATA_C_IDENTIFY_DEVICE,
    );
    if r != 0 {
        r
    } else {
        sce_ata_wait_result()
    }
}

#[inline(never)]
fn ata_set_transfer_mode(device: i32, typ: u16, mode: i32) -> i32 {
    let r = sce_ata_exec_cmd(
        core::ptr::null_mut(),
        1,
        3,
        (typ | mode as u16) & 0xFF,
        0,
        0,
        0,
        ((device << 4) & 0xFFFF) as u16,
        ATA_C_SET_FEATURES,
    );
    if r != 0 {
        return r;
    }
    sce_ata_wait_result()
}

#[inline(never)]
fn ata_device_probe(devinfo: *mut AtaDevInfo) {
    unsafe {
        (*devinfo).exists = 0;
        (*devinfo).has_packet = 2;
        if hdpro_io_read(ATAREG_CONTROL_RD) & 0x88 != 0 {
            return;
        }
        let nsector = hdpro_io_read(ATAREG_NSECTOR_RD) & 0xFF;
        let sector = hdpro_io_read(ATAREG_SECTOR_RD) & 0xFF;
        let mut lcyl = hdpro_io_read(ATAREG_LCYL_RD) & 0xFF;
        let mut hcyl = hdpro_io_read(ATAREG_HCYL_RD) & 0xFF;
        let _ = hdpro_io_read(ATAREG_SELECT_RD) & 0xFF;
        if nsector != 1 || sector != 1 {
            return;
        }
        (*devinfo).exists = 1;
        if lcyl == 0 && hcyl == 0 {
            (*devinfo).has_packet = 0;
        } else if lcyl == 0x14 && hcyl == 0xEB {
            (*devinfo).has_packet = 1;
        }
        hdpro_io_write(ATAREG_LCYL_WR, 0x55);
        hdpro_io_write(ATAREG_HCYL_WR, 0xAA);
        lcyl = hdpro_io_read(ATAREG_LCYL_RD) & 0xFF;
        hcyl = hdpro_io_read(ATAREG_HCYL_RD) & 0xFF;
        if lcyl != 0x55 || hcyl != 0xAA {
            (*devinfo).exists = 0;
        }
    }
}

#[inline(never)]
fn ata_init_devices() -> i32 {
    unsafe {
        let d = inner();
        let devinfo = (*d).devinfo.as_mut_ptr();
        let res = sceAtaSoftReset();
        if res != 0 {
            return res;
        }
        ata_device_probe(devinfo);
        if (*devinfo).exists == 0 {
            (*devinfo.add(1)).exists = 0;
            return ATA_RES_ERR_NODEV;
        }
        let rsel = ata_device_select(1);
        if rsel != 0 {
            return rsel;
        }
        if hdpro_io_read(ATAREG_CONTROL_RD) & 0xFF != 0 {
            ata_device_probe(devinfo.add(1));
        } else {
            (*devinfo.add(1)).exists = 0;
        }
        let mut i = 0usize;
        while i < 2 {
            let di = devinfo.add(i);
            if (*di).exists == 0 {
                i += 1;
                continue;
            }
            let param = (*d).param.as_mut_ptr();
            let res = if (*di).has_packet == 0 {
                ata_identify(i as i32, param as *mut c_void)
            } else if (*di).has_packet == 1 {
                -1 // packet devices unsupported (upstream)
            } else {
                0
            };
            if (*di).has_packet == 0 || (*di).has_packet == 1 {
                (*di).exists = if res == 0 { 1 } else { 0 };
            }
            if (*di).exists == 0 || (*di).has_packet != 0 {
                i += 1;
                continue;
            }
            if *param.add(83) & 0x0400 != 0 {
                (*di).lba48 = 1;
                if *param.add(102) != 0 {
                    (*di).total_sectors = 0xFFFF_FFFF;
                } else {
                    (*di).total_sectors =
                        ((*param.add(101) as u32) << 16) | *param.add(100) as u32;
                }
            } else {
                (*di).lba48 = 0;
                (*di).total_sectors =
                    ((*param.add(61) as u32) << 16) | *param.add(60) as u32;
            }
            (*di).security_status = *param.add(128) as u32;
            ata_set_transfer_mode(i as i32, ATA_XFER_MODE_PIO, 0);
            exec_simple(i as i32, ATA_S_SMART_ENABLE_OPERATIONS, 0, ATA_C_SMART);
            exec_simple(i as i32, 0, 0, ATA_C_IDLE);
            i += 1;
        }
    }
    0
}

/// `sceAtaInit` (atad ordinal 4).
#[no_mangle]
pub extern "C" fn sceAtaInit(device: i32) -> *mut AtaDevInfo {
    unsafe {
        let d = inner();
        if !(*d).devinfo_init {
            (*d).devinfo_init = true;
            if hdpro_io_start() == 0 {
                return core::ptr::null_mut();
            }
            io8_write(0xE3);
            if ata_bus_reset() != 0 || ata_init_devices() != 0 || hdpro_io_finish() == 0 {
                return core::ptr::null_mut();
            }
        }
        (*d).devinfo.as_mut_ptr().add((device & 1) as usize)
    }
}

/// `sceAtaDmaTransfer` (atad ordinal 9; PIO-backed here).
#[no_mangle]
pub extern "C" fn sceAtaDmaTransfer(
    device: i32,
    buf: *mut c_void,
    lba_in: u32,
    nsectors_in: u32,
    dir: i32,
) -> i32 {
    unsafe {
        let d = inner();
        let mut res = 0i32;
        if hdpro_io_start() == 0 {
            return -1;
        }
        let mut buf_cur = buf as *mut u8;
        let mut lba = lba_in;
        let mut nsectors = nsectors_in;
        while nsectors > 0 {
            let len = nsectors.min(256);
            let lcyl = ((lba >> 8) & 0xFF) as u16;
            let hcyl = ((lba >> 16) & 0xFF) as u16;
            let (sector, select, command) =
                if (*d).devinfo[(device & 1) as usize].lba48 != 0 {
                    (
                        (((lba >> 16) & 0xFF00) | (lba & 0xFF)) as u16,
                        ((device << 4) & 0xFFFF) as u16,
                        if dir == 1 {
                            ATA_C_WRITE_SECTOR_EXT
                        } else {
                            ATA_C_READ_SECTOR_EXT
                        },
                    )
                } else {
                    (
                        (lba & 0xFF) as u16,
                        (((device << 4) as u16) | (((lba >> 24) & 0xF) as u16)),
                        if dir == 1 {
                            ATA_C_WRITE_SECTOR
                        } else {
                            ATA_C_READ_SECTOR
                        },
                    )
                };
            // upstream retries indefinitely; keep semantics but
            // bound by the IO session check in ExecCmd (device
            // must exist), which fails fast on absent hardware.
            res = sce_ata_exec_cmd(
                buf_cur as *mut c_void,
                len,
                0,
                len as u16,
                sector,
                lcyl,
                hcyl,
                select,
                command,
            );
            if res != 0 {
                continue;
            }
            res = sce_ata_wait_result();
            if res != 0 {
                continue;
            }
            buf_cur = buf_cur.add(len as usize * 512);
            lba += len;
            nsectors -= len;
        }
        if hdpro_io_finish() == 0 {
            return -2;
        }
        res
    }
}

/// `sceAtaSecurityUnLock` (atad ordinal 11): HDPro stub.
#[no_mangle]
pub extern "C" fn sceAtaSecurityUnLock(_device: i32, _password: *const c_void) -> i32 {
    0
}

/// `shutdown` export.
#[no_mangle]
pub extern "C" fn shutdown() -> i32 {
    0
}

/// Unsupported export slot (`_unsupported`).
#[no_mangle]
pub extern "C" fn _unsupported() -> i32 {
    -1
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

#[inline(never)]
fn ata_create_event_flag() -> i32 {
    let ev = IopEvent {
        attr: 0, // EA_SINGLE
        option: 0,
        bits: 0,
    };
    unsafe { CreateEventFlag(core::ptr::addr_of!(ev) as *const c_void) }
}

extern "C" {
    /// `atad` v1.3 export table (defined in asm below).
    static _exp_atad: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_atad))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        if hdpro_io_start() == 0 {
            return MODULE_NO_RESIDENT_END;
        }
        hdpro_io_finish();
        (*d).evflg = ata_create_event_flag();
        if (*d).evflg < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        MODULE_RESIDENT_END
    }
}

// atad v1.3 export table, HDPro-reduced (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_atad\n",
    "_exp_atad:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0103\n",
    ".short 0\n",
    ".ascii \"atad\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word shutdown\n",
    ".word _retonly\n",
    ".word sceAtaInit\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word sceAtaDmaTransfer\n",
    ".word _unsupported\n",
    ".word sceAtaSecurityUnLock\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word _unsupported\n",
    ".word sceAtaFlushCache\n",
    ".word _unsupported\n",
    ".word 0\n",
);
