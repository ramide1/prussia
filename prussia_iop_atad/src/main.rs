//! `atad` IOP module (ps2sdk `iop/dev9/atad` port, v2.7):
//! low-level ATA driver over the DEV9 (SPD) ATA interface —
//! PIO and UDMA4 sector I/O with 28/48-bit LBA, IDENTIFY-driven
//! capability detection, SCE security commands, SMART helpers,
//! Transliteration of ps2atad.c with `ATA_USE_DEV9`,
//! `ATA_GAMESTAR_WORKAROUND`, no MWDMA, max UDMA mode 4.
//!
//! Flavors (upstream Makefile defines), all from this one source:
//! - default: upstream `atad.irx` (no BDM registration);
//! - `--features bdm` (upstream `ata_bd.irx`, ATA_ENABLE_BDM=1):
//!   registers the `ata0:`/`ata1:` BDM block devices.
//!
//! - `--features aif` (upstream `aifatad.irx`, ATA_USE_AIFDEV9):
//!   the ATA transport goes through the TOOL AIFDEV9 interface
//!   (`aifIsDetected`, AIF registers at SPD_REGBASE + 0x4000000,
//!   `aifRegisterIntrCb`/`aifRegisterShutdownCb`,
//!   `aifIntrEnable`/`aifIntrDisable`, PIO mode 4 via
//!   `aif_tune_drive`, no DMA). TOOL hardware only. Requires the
//!   `prussia_iop_dev9` `aif` flavor loaded.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o atad.irx
//! target/iop/release/prussia_iop_atad`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CancelAlarm, ClearEventFlag, CreateEventFlag, DelayThread, GetSystemTime, SetAlarm,
    USec2SysClock, WaitEventFlag, iSetEventFlag, SysClock, RegisterLibraryEntries,
};
use prussia_iop_kernel::eventflag::IopEvent;
#[cfg(feature = "aif")]
use prussia_iop_rt::imports::{
    aifIntrDisable, aifIntrEnable, aifIsDetected, aifRegisterIntrCb, aifRegisterShutdownCb,
};
#[cfg(not(feature = "aif"))]
use prussia_iop_rt::imports::{
    Dev9RegisterPowerOffHandler, SpdDmaTransfer, SpdIntrDisable, SpdIntrEnable, SpdRegisterIntrHandler,
    SpdSetLED, dev9RegisterPostDmaCb, dev9RegisterPreDmaCb,
};
#[cfg(feature = "bdm")]
use prussia_iop_rt::imports::{bdm_connect_bd, BlockDevice};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("atad", 2, 7);

/// ATA hwport base (SPD + 0x40), u16 regs.
const ATA_BASE: usize = 0xB000_0000 + 0x40;
/// SPD base (IOP).
const SPD_BASE: usize = 0xB000_0000;

/// ATA register offsets (atahw.h).
const R_DATA: u32 = 0x00;
/// error/feature.
const R_ERROR: u32 = 0x02;
/// nsector.
const R_NSECTOR: u32 = 0x04;
/// sector.
const R_SECTOR: u32 = 0x06;
/// lcyl.
const R_LCYL: u32 = 0x08;
/// hcyl.
const R_HCYL: u32 = 0x0A;
/// select.
const R_SELECT: u32 = 0x0C;
/// status/command.
const R_STATUS: u32 = 0x0E;
/// control.
const R_CONTROL: u32 = 0x1C;

/// ATA_SEL_LBA.
const ATA_SEL_LBA: u16 = 0x40;
/// ATA_STAT_ERR.
const ATA_STAT_ERR: u16 = 0x01;
/// ATA_STAT_DRQ.
const ATA_STAT_DRQ: u16 = 0x08;
/// ATA_STAT_READY.
const ATA_STAT_READY: u16 = 0x40;
/// ATA_STAT_BUSY.
const ATA_STAT_BUSY: u16 = 0x80;
/// ATA_ERR_ICRC.
const ATA_ERR_ICRC: u16 = 0x80;

/// SPD_INTR_ATA.
const SPD_INTR_ATA: i32 = 0x03;
/// SPD_IF_ATA_RESET.
const SPD_IF_ATA_RESET: u16 = 0x80;
/// SPD_IF_DMA_ENABLE (speedregs: check via IF_CTRL uses).
const SPD_IF_DMA_ENABLE: u16 = 0x0004;

/// AIF register base (`AIF_REGBASE` = SPD_REGBASE + 0x4000000).
#[cfg(feature = "aif")]
const AIF_BASE: usize = 0xB400_0000;
/// Byte offset of the AIF ATA port (`AIF_ATA` = u16 index 0x30).
#[cfg(feature = "aif")]
const AIF_ATA_BYTE: usize = 0x30 * 2;
/// `AIF_ATA_TCFG` (u16 index).
#[cfg(feature = "aif")]
const AIF_ATA_TCFG: usize = 0x20;
/// `AIF_INTR_ATA0`.
#[cfg(feature = "aif")]
const AIF_INTR_ATA0: i32 = 1;

/// ATA_EV_TIMEOUT.
const ATA_EV_TIMEOUT: u32 = 1;
/// ATA_EV_COMPLETE.
const ATA_EV_COMPLETE: u32 = 2;
/// WEF_OR.
const WEF_OR: i32 = 1;
/// WEF_CLEAR.
const WEF_CLEAR: i32 = 0x10;

/// Transfer modes.
const ATA_XFER_MODE_PIO: u16 = 0x08;
/// UDMA.
const ATA_XFER_MODE_UDMA: u16 = 0x40;

/// ATA_DIR_READ.
const ATA_DIR_READ: i32 = 0;
/// ATA_DIR_WRITE.
const ATA_DIR_WRITE: i32 = 1;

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
/// LOCKED.
const ATA_RES_ERR_LOCKED: i32 = -509;
/// ICRC.
const ATA_RES_ERR_ICRC: i32 = -510;

/// `ata_devinfo_t` (atad.h), 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct AtaDevInfo {
    /// Probed OK.
    pub exists: i32,
    /// Packet device.
    pub has_packet: i32,
    /// Total sectors (28-bit path).
    pub total_sectors: u32,
    /// Security status word.
    pub security_status: u32,
    /// 48-bit LBA support.
    pub lba48: u32,
    /// Total sectors (48-bit path).
    pub total_sectors_lba48: u32,
}

/// Command state between ExecCmd and WaitResult.
#[repr(C)]
struct CmdState {
    typ: i32,
    buf: *mut u8,
    blkcount: u32,
    dir: i32,
}

struct Inner {
    devinfo_init: bool,
    evflg: i32,
    dvrp_workaround: bool,
    gamestar_workaround: bool,
    devinfo: [AtaDevInfo; 2],
    param: [u16; 256],
    cmd_state: CmdState,
    search_command: i32,
    search_type: i32,
    #[cfg(feature = "bdm")]
    ata_bd: [BlockDevice; 2],
}

#[cfg(feature = "bdm")]
const EMPTY_BD: BlockDevice = BlockDevice {
    priv_: core::ptr::null_mut(),
    name: core::ptr::null(),
    dev_nr: 0,
    par_nr: 0,
    par_id: 0,
    sector_size: 0,
    sector_offset: 0,
    sector_count: 0,
    read: None,
    write: None,
    flush: None,
    stop: None,
    path: core::ptr::null(),
};

static mut DATA: Inner = Inner {
    devinfo_init: false,
    evflg: -1,
    dvrp_workaround: false,
    gamestar_workaround: false,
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
        dir: 0,
    },
    search_command: 0,
    search_type: 0,
    #[cfg(feature = "bdm")]
    ata_bd: [EMPTY_BD, EMPTY_BD],
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn areg(off: u32) -> *mut u16 {
    (ATA_BASE + off as usize) as *mut u16
}
#[inline(always)]
fn ar(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(areg(off)) }
}
#[inline(always)]
fn aw(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(areg(off), v) }
}
#[cfg(not(feature = "aif"))]
#[inline(always)]
fn spd16(off: u32) -> *mut u16 {
    (SPD_BASE + off as usize) as *mut u16
}
#[cfg(not(feature = "aif"))]
fn sr16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(spd16(off)) }
}
#[cfg(not(feature = "aif"))]
fn sw16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(spd16(off), v) }
}
/// AIF ATA register access (u16 regs at AIF_REGBASE + AIF_ATA).
#[cfg(feature = "aif")]
fn sr16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile((AIF_BASE + AIF_ATA_BYTE + off as usize) as *const u16) }
}
#[cfg(feature = "aif")]
fn sw16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile((AIF_BASE + AIF_ATA_BYTE + off as usize) as *mut u16, v) }
}
/// AIF control register access (u16 index).
#[cfg(feature = "aif")]
fn aif_r(idx: usize) -> u16 {
    unsafe { core::ptr::read_volatile((AIF_BASE + idx * 2) as *const u16) }
}
#[cfg(feature = "aif")]
fn aif_w(idx: usize, v: u16) {
    unsafe { core::ptr::write_volatile((AIF_BASE + idx * 2) as *mut u16, v) }
}
/// ATA interrupt enable/disable (DEV9 or AIF).
fn ata_intr_enable() {
    #[cfg(feature = "aif")]
    unsafe { aifIntrEnable(AIF_INTR_ATA0) };
    #[cfg(not(feature = "aif"))]
    unsafe { SpdIntrEnable(SPD_INTR_ATA) };
}
fn ata_intr_disable() {
    #[cfg(feature = "aif")]
    unsafe { aifIntrDisable(AIF_INTR_ATA0) };
    #[cfg(not(feature = "aif"))]
    unsafe { SpdIntrDisable(SPD_INTR_ATA) };
}
/// ATA activity LED (absent on the AIF interface).
fn ata_led(on: i32) {
    #[cfg(not(feature = "aif"))]
    unsafe { SpdSetLED(on) };
    #[cfg(feature = "aif")]
    let _ = on;
}

// ATA command codes used (atahw.h enum)
const ATA_C_NOP: u16 = 0x00;
/// DEVICE_RESET.
const ATA_C_DEVICE_RESET: u16 = 0x08;
/// READ_SECTOR.
const ATA_C_READ_SECTOR: u16 = 0x20;
/// READ_SECTOR_EXT.
const ATA_C_READ_SECTOR_EXT: u16 = 0x24;
/// READ_DMA_EXT.
const ATA_C_READ_DMA_EXT: u16 = 0x25;
/// READ_NATIVE_MAX_ADDRESS_EXT.
const ATA_C_READ_NATIVE_MAX_ADDRESS_EXT: u16 = 0x27;
/// READ_MULTIPLE_EXT.
const ATA_C_READ_MULTIPLE_EXT: u16 = 0x29;
/// WRITE_SECTOR.
const ATA_C_WRITE_SECTOR: u16 = 0x30;
/// WRITE_LONG.
const ATA_C_WRITE_LONG: u16 = 0x32;
/// WRITE_SECTOR_EXT.
const ATA_C_WRITE_SECTOR_EXT: u16 = 0x34;
/// WRITE_DMA_EXT.
const ATA_C_WRITE_DMA_EXT: u16 = 0x35;
/// SET_MAX_ADDRESS_EXT.
const ATA_C_SET_MAX_ADDRESS_EXT: u16 = 0x37;
/// CFA_WRITE_SECTORS_WITHOUT_ERASE.
const ATA_C_CFA_WBE: u16 = 0x38;
/// WRITE_MULTIPLE_EXT.
const ATA_C_WRITE_MULTIPLE_EXT: u16 = 0x39;
/// READ_VERIFY_SECTOR.
const ATA_C_READ_VERIFY_SECTOR: u16 = 0x40;
/// READ_VERIFY_SECTOR_EXT.
const ATA_C_READ_VERIFY_SECTOR_EXT: u16 = 0x42;
/// SEEK.
const ATA_C_SEEK: u16 = 0x70;
/// CFA_TRANSLATE_SECTOR (0x87 in enum? see header list).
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
/// READ_DMA.
const ATA_C_READ_DMA: u16 = 0xC8;
/// WRITE_DMA.
const ATA_C_WRITE_DMA: u16 = 0xCA;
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
/// CFA_REQUEST_EXTENDED_ERROR_CODE.
const ATA_C_CFA_REQUEST_EXTENDED_ERROR_CODE: u16 = 0x03;
/// PACKET.
const ATA_C_PACKET: u16 = 0xA0;

/// SCE security subcommands (feature field).
const ATA_SCE_IDENTIFY_DRIVE: u16 = 0xEC;
/// ERASE_PREPARE.
const ATA_SCE_SECURITY_ERASE_PREPARE: u16 = 0xF3;
/// ERASE_UNIT.
const ATA_SCE_SECURITY_ERASE_UNIT: u16 = 0xF4;
/// FREEZE_LOCK.
const ATA_SCE_SECURITY_FREEZE_LOCK: u16 = 0xF5;
/// SET_PASSWORD.
const ATA_SCE_SECURITY_SET_PASSWORD: u16 = 0xF1;
/// UNLOCK.
const ATA_SCE_SECURITY_UNLOCK: u16 = 0xF2;
/// WRITE_ID.
const ATA_SCE_SECURITY_WRITE_ID: u16 = 0x30;
/// READ_ID.
const ATA_SCE_SECURITY_READ_ID: u16 = 0x20;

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

/// Security status bits.
const ATA_F_SEC_ENABLED: u32 = 1 << 1;
/// LOCKED.
const ATA_F_SEC_LOCKED: u32 = 1 << 2;

/// IDENTIFY word indices used.
const ATA_ID_SECTOTAL_LO: usize = 60;
/// SECTOTAL_HI.
const ATA_ID_SECTOTAL_HI: usize = 61;
/// COMMAND_SETS_SUPPORTED.
const ATA_ID_COMMAND_SETS_SUPPORTED: usize = 83;
/// UDMA_CONTROL.
const ATA_ID_UDMA_CONTROL: usize = 88;
/// 48BIT_SECTOTAL_LO.
const ATA_ID_48BIT_SECTOTAL_LO: usize = 100;
/// MI.
const ATA_ID_48BIT_SECTOTAL_MI: usize = 101;
/// HI.
const ATA_ID_48BIT_SECTOTAL_HI: usize = 102;
/// SECURITY_STATUS.
const ATA_ID_SECURITY_STATUS: usize = 128;

/// (command, type) tables (ps2atad.c).
const ATA_CMD_TABLE: [(u16, u8); 56] = [
    (ATA_C_NOP, 1),
    (ATA_C_CFA_REQUEST_EXTENDED_ERROR_CODE, 1),
    (ATA_C_DEVICE_RESET, 5),
    (ATA_C_READ_SECTOR, 2),
    (ATA_C_READ_SECTOR_EXT, 0x82),
    (ATA_C_READ_DMA_EXT, 0x84),
    (ATA_C_READ_NATIVE_MAX_ADDRESS_EXT, 0x81),
    (ATA_C_READ_MULTIPLE_EXT, 0x82),
    (ATA_C_WRITE_SECTOR, 3),
    (ATA_C_WRITE_LONG, 8),
    (ATA_C_WRITE_SECTOR_EXT, 0x83),
    (ATA_C_WRITE_DMA_EXT, 0x84),
    (ATA_C_SET_MAX_ADDRESS_EXT, 0x81),
    (ATA_C_CFA_WBE, 3),
    (ATA_C_WRITE_MULTIPLE_EXT, 0x83),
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
    (ATA_C_READ_DMA, 4),
    (ATA_C_WRITE_DMA, 4),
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

const SEC_CTRL_CMD_TABLE: [(u16, u8); 8] = [
    (ATA_SCE_IDENTIFY_DRIVE, 2),
    (ATA_SCE_SECURITY_ERASE_PREPARE, 1),
    (ATA_SCE_SECURITY_ERASE_UNIT, 1),
    (ATA_SCE_SECURITY_FREEZE_LOCK, 1),
    (ATA_SCE_SECURITY_SET_PASSWORD, 3),
    (ATA_SCE_SECURITY_UNLOCK, 3),
    (ATA_SCE_SECURITY_WRITE_ID, 3),
    (ATA_SCE_SECURITY_READ_ID, 2),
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


// --- engine ---

#[inline(never)]
fn gen_wait_busy(bits: u16) -> i32 {
    let mut i = 0;
    while i < 80 {
        if ar(R_CONTROL) & bits == 0 {
            return 0;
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
    }
    ATA_RES_ERR_TIMEOUT
}

#[inline(never)]
fn ata_device_select(device: i32) -> i32 {
    let res = gen_wait_busy(0x88);
    if res < 0 {
        return res;
    }
    if ((ar(R_SELECT) >> 4) & 1) as i32 == device {
        return 0;
    }
    aw(R_SELECT, ((device & 1) << 4) as u16);
    let _ = ar(R_CONTROL);
    let _ = ar(R_CONTROL);
    gen_wait_busy(0x88)
}

#[inline(never)]
fn alarm_cb_ptr() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(ata_alarm_cb)
}

extern "C" fn ata_alarm_cb(_unused: *mut c_void) -> u32 {
    unsafe {
        let d = inner();
        iSetEventFlag((*d).evflg, ATA_EV_TIMEOUT);
    }
    0
}

#[cfg(not(feature = "aif"))]
extern "C" fn ata_intr_cb(flag: i32) -> i32 {
    unsafe {
        let d = inner();
        if flag == 1 {
            (*d).devinfo = [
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
            ];
        } else {
            SpdIntrDisable(SPD_INTR_ATA);
            iSetEventFlag((*d).evflg, ATA_EV_COMPLETE);
        }
    }
    1
}

#[cfg(feature = "aif")]
extern "C" fn ata_intr_cb() -> i32 {
    unsafe {
        aifIntrDisable(AIF_INTR_ATA0);
        iSetEventFlag((*inner()).evflg, ATA_EV_COMPLETE);
    }
    1
}

extern "C" fn ata_pre_dma_cb(_bcr: i32, _dir: i32) {
    sw16(0x32, sr16(0x32) | 0x80); // SPD_R_XFR_CTRL
}

extern "C" fn ata_post_dma_cb(_bcr: i32, _dir: i32) {
    sw16(0x32, sr16(0x32) & !0x80);
}

/// `sceAtaGetError` (atad ordinal 8).
#[no_mangle]
pub extern "C" fn sceAtaGetError() -> i32 {
    (ar(R_ERROR) & 0xFF) as i32
}

/// `ata_set_command_type` (atad ordinal 20).
#[no_mangle]
pub extern "C" fn ata_set_command_type(command: i32, typ: i32) -> i32 {
    unsafe {
        let d = inner();
        (*d).search_command = command;
        (*d).search_type = typ;
    }
    0
}

/// `sceAtaExecCmd` (atad ordinal 6).
#[no_mangle]
pub extern "C" fn sceAtaExecCmd(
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
        let (table, searchcmd): (&[(u16, u8)], u16) = if command == ATA_C_SCE_SECURITY_CONTROL {
            (&SEC_CTRL_CMD_TABLE, feature as u8 as u16)
        } else if command == ATA_C_SMART {
            (&SMART_CMD_TABLE, feature as u8 as u16)
        } else {
            (&ATA_CMD_TABLE, command)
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
        if typ == 0 && searchcmd as i32 == (*d).search_command {
            typ = (*d).search_type as u8;
        }
        (*d).cmd_state.typ = (typ & 0x7F) as i32;
        if (*d).cmd_state.typ == 0 {
            return ATA_RES_ERR_CMD;
        }
        (*d).cmd_state.buf = buf as *mut u8;
        (*d).cmd_state.blkcount = blkcount;
        if ar(R_CONTROL) & 0x40 == 0 {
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
            4 => {
                (*d).cmd_state.dir = if command != ATA_C_READ_DMA
                    && command != ATA_C_READ_DMA_EXT
                {
                    1
                } else {
                    0
                };
                using_timeout = 1;
            }
            _ => {}
        }
        if using_timeout != 0 {
            let mut cmd_timeout = SysClock { lo: 0, hi: 0 };
            if command == ATA_C_SCE_SECURITY_CONTROL && feature == ATA_SCE_SECURITY_ERASE_UNIT {
                let mut sc = SysClock { lo: 0, hi: 0 };
                USec2SysClock(180_000_000, &mut sc);
                cmd_timeout = sc;
            } else {
                cmd_timeout.lo = 0x41EB_0000;
            }
            let r = SetAlarm(&cmd_timeout, alarm_cb_ptr(), core::ptr::null_mut());
            if r < 0 {
                return r;
            }
        }
        if typ & 0x7F == 1 {
            ata_intr_enable();
        }
        aw(R_CONTROL, ((using_timeout == 0) as u16) << 1);
        if typ & 0x80 != 0 {
            aw(R_ERROR, (feature >> 8) as u8 as u16);
            aw(R_NSECTOR, (nsector >> 8) as u8 as u16);
            aw(R_SECTOR, (sector >> 8) as u8 as u16);
            aw(R_LCYL, (lcyl >> 8) as u8 as u16);
            aw(R_HCYL, (hcyl >> 8) as u8 as u16);
        }
        aw(R_ERROR, (feature & 0xFF) as u16);
        aw(R_NSECTOR, (nsector & 0xFF) as u16);
        aw(R_SECTOR, (sector & 0xFF) as u16);
        aw(R_LCYL, (lcyl & 0xFF) as u16);
        aw(R_HCYL, (hcyl & 0xFF) as u16);
        aw(R_SELECT, (select | ATA_SEL_LBA) & 0xFF);
        aw(R_STATUS, (command & 0xFF) as u16);
        ata_led(1);
        0
    }
}

#[inline(never)]
fn ata_pio_transfer() -> i32 {
    unsafe {
        let d = inner();
        let cs = core::ptr::addr_of_mut!((*d).cmd_state);
        let status = ar(R_STATUS) & 0xFF;
        if status & ATA_STAT_ERR != 0 {
            return ATA_RES_ERR_IO;
        }
        if status & ATA_STAT_DRQ == 0 {
            return ATA_RES_ERR_NODATA;
        }
        match (*cs).typ {
            3 | 8 => {
                let mut i = 0;
                while i < 256 {
                    let p = (*cs).buf as *mut u16;
                    aw(R_DATA, core::ptr::read_volatile(p));
                    (*cs).buf = p.add(1) as *mut u8;
                    i += 1;
                }
                if (*cs).typ == 8 {
                    let mut i = 0;
                    while i < 4 {
                        aw(R_DATA, *(*cs).buf as u16);
                        (*cs).buf = (*cs).buf.add(1);
                        i += 1;
                    }
                }
            }
            2 => {
                let mut i = 0;
                while i < 256 {
                    let p = (*cs).buf as *mut u16;
                    core::ptr::write_volatile(p, ar(R_DATA));
                    (*cs).buf = p.add(1) as *mut u8;
                    i += 1;
                }
            }
            _ => {}
        }
    }
    0
}

#[cfg(feature = "unused")]
#[inline(never)]
fn ata_dma_complete_unused() {}

#[cfg(not(feature = "aif"))]
#[inline(never)]
fn ata_dma_complete(mut buf: *mut u8, mut blkcount: u32, dir: i32) -> i32 {
    unsafe {
        let d = inner();
        while blkcount > 0 {
            let mut dma_stat: u16 = 0;
            let mut i = 0;
            let mut found = false;
            while i < 20 {
                dma_stat = sr16(0x38) & 0x1F;
                if dma_stat != 0 {
                    found = true;
                    break;
                }
                i += 1;
            }
            if !found {
                ata_intr_enable();
                let mut bits: u32 = 0;
                WaitEventFlag(
                    (*d).evflg,
                    ATA_EV_TIMEOUT | ATA_EV_COMPLETE,
                    WEF_CLEAR | WEF_OR,
                    &mut bits,
                );
                if bits & ATA_EV_TIMEOUT != 0 {
                    return ATA_RES_ERR_TIMEOUT;
                }
                if sr16(0x28) & 0x02 == 0 {
                    if ar(R_CONTROL) & 0x01 != 0 {
                        return if sceAtaGetError() as u16 & ATA_ERR_ICRC != 0 {
                            ATA_RES_ERR_ICRC
                        } else {
                            ATA_RES_ERR_IO
                        };
                    } else {
                        continue;
                    }
                }
                dma_stat = sr16(0x38) & 0x1F;
            }
            let count = blkcount.min(dma_stat as u32);
            let nbytes = count * 512;
            let res = SpdDmaTransfer(0, buf as *mut c_void, ((nbytes << 9) | 32) as i32, dir);
            if res < 0 {
                return res;
            }
            buf = buf.add(nbytes as usize);
            blkcount -= count;
        }
    }
    0
}

/// `sceAtaWaitResult` (atad ordinal 7).
#[no_mangle]
pub extern "C" fn sceAtaWaitResult() -> i32 {
    unsafe {
        let d = inner();
        let mut res = 0i32;
        let typ = (*d).cmd_state.typ;
        let mut stat: u16;
        if typ == 1 || typ == 6 {
            let mut bits: u32 = 0;
            WaitEventFlag((*d).evflg, ATA_EV_TIMEOUT | ATA_EV_COMPLETE, WEF_CLEAR | WEF_OR, &mut bits);
            if bits & ATA_EV_TIMEOUT != 0 {
                CancelAlarm(alarm_cb_ptr(), core::ptr::null_mut());
                ata_led(0);
                return ATA_RES_ERR_TIMEOUT;
            }
        } else if typ == 4 {
            #[cfg(feature = "aif")]
            {
                res = -1;
            }
            #[cfg(not(feature = "aif"))]
            if ata_dma_complete((*d).cmd_state.buf, (*d).cmd_state.blkcount, (*d).cmd_state.dir) < 0 {
                res = ATA_RES_ERR_IO;
            } else {
                stat = 0;
                let mut i = 0;
                while i < 100 {
                    stat = sr16(0x28) & 0x01;
                    if stat != 0 {
                        break;
                    }
                    i += 1;
                }
                if stat == 0 {
                    ata_intr_enable();
                    let mut bits: u32 = 0;
                    WaitEventFlag(
                        (*d).evflg,
                        ATA_EV_TIMEOUT | ATA_EV_COMPLETE,
                        WEF_CLEAR | WEF_OR,
                        &mut bits,
                    );
                    if bits & ATA_EV_TIMEOUT != 0 {
                        res = ATA_RES_ERR_TIMEOUT;
                    }
                }
            }
        } else {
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
        if res == 0 && ar(R_STATUS) & ATA_STAT_BUSY != 0 {
            res = gen_wait_busy(0x80);
        }
        if res == 0 {
            stat = ar(R_STATUS);
            if stat & ATA_STAT_ERR != 0 {
                res = if sceAtaGetError() as u16 & ATA_ERR_ICRC != 0 {
                    ATA_RES_ERR_ICRC
                } else {
                    ATA_RES_ERR_IO
                };
            }
        }
        CancelAlarm(alarm_cb_ptr(), core::ptr::null_mut());
        ata_led(0);
        res
    }
}

#[inline(never)]
fn ata_bus_reset() -> i32 {
    #[cfg(not(feature = "aif"))]
    {
        sw16(0x64, SPD_IF_ATA_RESET); // SPD_R_IF_CTRL
        unsafe { DelayThread(100) };
        sw16(0x64, 0);
        sw16(0x64, 0x48);
        unsafe { DelayThread(3000) };
    }
    gen_wait_busy(0x80)
}

/// `sceAtaSoftReset` (atad ordinal 5).
#[no_mangle]
pub extern "C" fn sceAtaSoftReset() -> i32 {
    if ar(R_CONTROL) & 0x80 != 0 {
        return ATA_RES_ERR_NOTREADY;
    }
    aw(R_CONTROL, 6);
    unsafe { DelayThread(100) };
    aw(R_CONTROL, 2);
    unsafe { DelayThread(3000) };
    gen_wait_busy(0x80)
}

// --- command wrappers ---

#[inline(never)]
fn exec_simple(device: i32, feature: u16, nsector: u16, cmd: u16) -> i32 {
    let r = sceAtaExecCmd(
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
        sceAtaWaitResult()
    }
}

/// `sceAtaFlushCache` (atad ordinal 17).
#[no_mangle]
pub extern "C" fn sceAtaFlushCache(device: i32) -> i32 {
    unsafe {
        let d = inner();
        let idx = (device & 1) as usize;
        let cmd = if (*d).devinfo[idx].lba48 != 0 && !(*d).dvrp_workaround {
            ATA_C_FLUSH_CACHE_EXT
        } else {
            ATA_C_FLUSH_CACHE
        };
        exec_simple(device, 0, 0, cmd)
    }
}

/// `sceAtaIdle` (atad ordinal 13).
#[no_mangle]
pub extern "C" fn sceAtaIdle(device: i32, period: i32) -> i32 {
    exec_simple(device, 0, (period & 0xFF) as u16, ATA_C_IDLE)
}

/// `sceAtaIdleImmediate` (atad ordinal 18).
#[no_mangle]
pub extern "C" fn sceAtaIdleImmediate(device: i32) -> i32 {
    exec_simple(device, 0, 0, ATA_C_IDLE_IMMEDIATE)
}

#[inline(never)]
fn ata_device_standby_immediate(device: i32) -> i32 {
    exec_simple(device, 0, 0, ATA_C_STANDBY_IMMEDIATE)
}

#[inline(never)]
fn ata_identify(device: i32, info: *mut u16, cmd: u16) -> i32 {
    let r = sceAtaExecCmd(
        info as *mut c_void,
        1,
        0,
        0,
        0,
        0,
        0,
        ((device << 4) & 0xFFFF) as u16,
        cmd,
    );
    if r != 0 {
        r
    } else {
        sceAtaWaitResult()
    }
}

/// `sceAtaGetSceId` (atad ordinal 14).
#[no_mangle]
pub extern "C" fn sceAtaGetSceId(device: i32, data: *mut c_void) -> i32 {
    let r = sceAtaExecCmd(
        data,
        1,
        ATA_SCE_IDENTIFY_DRIVE,
        0,
        0,
        0,
        0,
        ((device << 4) & 0xFFFF) as u16,
        ATA_C_SCE_SECURITY_CONTROL,
    );
    if r != 0 {
        r
    } else {
        sceAtaWaitResult()
    }
}

#[inline(never)]
fn ata_smart(device: i32, feature: u16) -> i32 {
    let r = sceAtaExecCmd(
        core::ptr::null_mut(),
        1,
        feature,
        0,
        0,
        0x4F,
        0xC2,
        ((device << 4) & 0xFFFF) as u16,
        ATA_C_SMART,
    );
    if r != 0 {
        r
    } else {
        sceAtaWaitResult()
    }
}

/// `sceAtaSmartSaveAttr` (atad ordinal 16).
#[no_mangle]
pub extern "C" fn sceAtaSmartSaveAttr(device: i32) -> i32 {
    ata_smart(device, ATA_S_SMART_SAVE_ATTRIBUTE_VALUES)
}

/// `sceAtaSmartReturnStatus` (atad ordinal 15).
#[no_mangle]
pub extern "C" fn sceAtaSmartReturnStatus(device: i32) -> i32 {
    let r = ata_smart(device, ATA_S_SMART_RETURN_STATUS);
    if r != 0 {
        return r;
    }
    if ar(R_LCYL) & 0xFF != 0x4F || ar(R_HCYL) & 0xFF != 0xC2 {
        return 1;
    }
    0
}

#[inline(never)]
fn ata_set_dir(dir: i32) {
    sw16(0x38, 3); // SPD_R_?? (upstream SPD_REG16(0x38) = 3)
    let mut val = sr16(0x64) & 1; // SPD_R_IF_CTRL
    val |= if dir == ATA_DIR_WRITE { 0x4C } else { 0x4E };
    sw16(0x64, val);
    // gamestar workaround on (default): 0x86 form
    sw16(0x32, (dir as u16) | 0x86);
}

#[inline(never)]
fn ata_pio_mode(_mode: i32) {
    sw16(0x70, 0x92); // SPD_R_PIO_MODE
}

#[inline(never)]
fn ata_ultra_dma_mode(mode: i32) {
    let val: u16 = match mode {
        1 => 0x85,
        2 => 0x63,
        3 => 0x62,
        4 => 0x61,
        _ => 0xA7,
    };
    sw16(0x74, val); // SPD_R_UDMA_MODE
    sw16(0x64, sr16(0x64) | 0x49);
}

#[inline(never)]
fn ata_set_transfer_mode(device: i32, typ: u16, mode: i32) -> i32 {
    let r = sceAtaExecCmd(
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
    let r = sceAtaWaitResult();
    if r != 0 {
        return r;
    }
    match typ {
        #[cfg(not(feature = "aif"))]
        ATA_XFER_MODE_UDMA => ata_ultra_dma_mode(mode),
        ATA_XFER_MODE_PIO => {
            #[cfg(feature = "aif")]
            aif_tune_drive(0, mode);
            #[cfg(not(feature = "aif"))]
            ata_pio_mode(mode);
        }
        _ => {}
    }
    0
}

/// `aif_tune_drive`: program the AIF ATA timing register (unit 0).
#[cfg(feature = "aif")]
fn aif_tune_drive(unit: i32, mode: i32) {
    let use_iordy: u16 = 1;
    let value: u16 = (use_iordy << 3) | mode as u16;
    let cur = aif_r(AIF_ATA_TCFG);
    match unit {
        0 => aif_w(AIF_ATA_TCFG, (cur & 0xf0) + value),
        1 => aif_w(AIF_ATA_TCFG, (cur & 0x0f) + (value << 4)),
        _ => {}
    }
}

/// `ata_device_sector_io64` (atad ordinal 19).
#[no_mangle]
pub extern "C" fn ata_device_sector_io64(
    device: i32,
    buf: *mut c_void,
    lba_in: u64,
    nsectors_in: u32,
    dir: i32,
) -> i32 {
    unsafe {
        let d = inner();
        let mut res = 0i32;
        let mut buf_cur = buf as *mut u8;
        let mut lba = lba_in;
        let mut nsectors = nsectors_in;
        let dev = (device & 1) as usize;
        while res == 0 && nsectors > 0 {
            let (chunk, len, sector, lcyl, hcyl, select, command) =
                if (*d).devinfo[dev].lba48 != 0
                    && (!(*d).dvrp_workaround
                        || lba >= (*d).devinfo[dev].total_sectors as u64)
                {
                    let chunk = nsectors.min(65536);
                    (
                        chunk,
                        chunk as u16,
                        (((lba >> 16) & 0xFF00) | (lba & 0xFF)) as u16,
                        (((lba >> 24) & 0xFF00) | ((lba >> 8) & 0xFF)) as u16,
                        (((lba >> 32) & 0xFF00) | ((lba >> 16) & 0xFF)) as u16,
                        ((device << 4) & 0xFFFF) as u16,
                        if dir == 1 {
                            ATA_C_WRITE_DMA_EXT
                        } else {
                            ATA_C_READ_DMA_EXT
                        },
                    )
                } else {
                    let chunk = nsectors.min(256);
                    (
                        chunk,
                        chunk as u16,
                        (lba & 0xFF) as u16,
                        ((lba >> 8) & 0xFF) as u16,
                        ((lba >> 16) & 0xFF) as u16,
                        (((device << 4) as u16) | (((lba >> 24) & 0xF) as u16)),
                        if dir == 1 {
                            ATA_C_WRITE_DMA
                        } else {
                            ATA_C_READ_DMA
                        },
                    )
                };
            let mut retries = 3;
            while retries > 0 {
                if (*d).gamestar_workaround {
                    ata_set_dir(dir);
                }
                res = sceAtaExecCmd(buf_cur as *mut c_void, chunk, 0, len, sector, lcyl, hcyl, select, command);
                if res != 0 {
                    break;
                }
                if !(*d).gamestar_workaround {
                    ata_set_dir(dir);
                }
                res = sceAtaWaitResult();
                sw16(0x64, sr16(0x64) & !SPD_IF_DMA_ENABLE);
                if res != ATA_RES_ERR_ICRC {
                    break;
                }
                retries -= 1;
            }
            buf_cur = buf_cur.add(chunk as usize * 512);
            lba += chunk as u64;
            nsectors -= chunk;
        }
        res
    }
}

/// `sceAtaDmaTransfer` (atad ordinal 9).
#[no_mangle]
pub extern "C" fn sceAtaDmaTransfer(device: i32, buf: *mut c_void, lba: u32, nsectors: u32, dir: i32) -> i32 {
    ata_device_sector_io64(device, buf, lba as u64, nsectors, dir)
}

// --- security commands ---

#[inline(never)]
fn get_security_status(device: i32) {
    unsafe {
        let d = inner();
        let param = (*d).param.as_mut_ptr();
        if ata_identify(device, param, ATA_C_IDENTIFY_DEVICE) == 0 {
            (*d).devinfo[(device & 1) as usize].security_status = *param.add(ATA_ID_SECURITY_STATUS) as u32;
        }
    }
}

/// `sceAtaSecuritySetPassword` (atad ordinal 10).
#[no_mangle]
pub extern "C" fn sceAtaSecuritySetPassword(device: i32, password: *const c_void) -> i32 {
    unsafe {
        let d = inner();
        let idx = (device & 1) as usize;
        if (*d).devinfo[idx].security_status & ATA_F_SEC_ENABLED != 0 {
            return 0;
        }
        let param = (*d).param.as_mut_ptr();
        core::ptr::write_bytes(param, 0, 256);
        core::ptr::copy_nonoverlapping(password as *const u8, (param.add(1)) as *mut u8, 32);
        let mut res = sceAtaExecCmd(
            param as *mut c_void,
            1,
            ATA_SCE_SECURITY_SET_PASSWORD,
            0,
            0,
            0,
            0,
            ((device << 4) & 0xFFFF) as u16,
            ATA_C_SCE_SECURITY_CONTROL,
        );
        if res == 0 {
            res = sceAtaWaitResult();
        }
        get_security_status(device);
        res
    }
}

/// `sceAtaSecurityUnLock` (atad ordinal 11).
#[no_mangle]
pub extern "C" fn sceAtaSecurityUnLock(device: i32, password: *const c_void) -> i32 {
    unsafe {
        let d = inner();
        let idx = (device & 1) as usize;
        if (*d).devinfo[idx].security_status & ATA_F_SEC_LOCKED == 0 {
            return 0;
        }
        let param = (*d).param.as_mut_ptr();
        core::ptr::write_bytes(param, 0, 256);
        core::ptr::copy_nonoverlapping(password as *const u8, (param.add(1)) as *mut u8, 32);
        let mut res = sceAtaExecCmd(
            param as *mut c_void,
            1,
            ATA_SCE_SECURITY_UNLOCK,
            0,
            0,
            0,
            0,
            ((device << 4) & 0xFFFF) as u16,
            ATA_C_SCE_SECURITY_CONTROL,
        );
        if res != 0 {
            return res;
        }
        res = sceAtaWaitResult();
        if res != 0 {
            return res;
        }
        get_security_status(device);
        if (*d).devinfo[idx].security_status & ATA_F_SEC_LOCKED != 0 {
            return ATA_RES_ERR_LOCKED;
        }
    }
    0
}

/// `sceAtaSecurityEraseUnit` (atad ordinal 12).
#[no_mangle]
pub extern "C" fn sceAtaSecurityEraseUnit(device: i32) -> i32 {
    unsafe {
        let d = inner();
        let idx = (device & 1) as usize;
        if (*d).devinfo[idx].security_status & ATA_F_SEC_ENABLED == 0
            || (*d).devinfo[idx].security_status & ATA_F_SEC_LOCKED == 0
        {
            return 0;
        }
        let mut res = sceAtaExecCmd(
            core::ptr::null_mut(),
            1,
            ATA_SCE_SECURITY_ERASE_PREPARE,
            0,
            0,
            0,
            0,
            ((device << 4) & 0xFFFF) as u16,
            ATA_C_SCE_SECURITY_CONTROL,
        );
        if res == 0 {
            res = sceAtaWaitResult();
        }
        if res == 0 {
            res = sceAtaExecCmd(
                core::ptr::null_mut(),
                1,
                ATA_SCE_SECURITY_ERASE_UNIT,
                0,
                0,
                0,
                0,
                ((device << 4) & 0xFFFF) as u16,
                ATA_C_SCE_SECURITY_CONTROL,
            );
            if res == 0 {
                res = sceAtaWaitResult();
            }
        }
        get_security_status(device);
        res
    }
}

// --- init / probe ---

#[inline(never)]
fn ata_device_probe(devinfo: *mut AtaDevInfo) {
    unsafe {
        (*devinfo).exists = 0;
        (*devinfo).has_packet = 2;
        if ar(R_CONTROL) & 0x88 != 0 {
            return;
        }
        let nsector = ar(R_NSECTOR) & 0xFF;
        let sector = ar(R_SECTOR) & 0xFF;
        let mut lcyl = ar(R_LCYL) & 0xFF;
        let mut hcyl = ar(R_HCYL) & 0xFF;
        let _ = ar(R_SELECT);
        if nsector != 1 || sector != 1 {
            return;
        }
        (*devinfo).exists = 1;
        if lcyl == 0 && hcyl == 0 {
            (*devinfo).has_packet = 0;
        } else if lcyl == 0x14 && hcyl == 0xEB {
            (*devinfo).has_packet = 1;
        }
        aw(R_LCYL, 0x55);
        aw(R_HCYL, 0xAA);
        lcyl = ar(R_LCYL) & 0xFF;
        hcyl = ar(R_HCYL) & 0xFF;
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
        if !(*d).dvrp_workaround {
            let mut i = 0;
            while i < 2 {
                if sceAtaSoftReset() != 0 {
                    return ATA_RES_ERR_NOTREADY;
                }
                ata_device_select(i);
                if ar(R_CONTROL) & 0xFF != 0 {
                    ata_device_probe(devinfo.add(i as usize));
                } else {
                    (*devinfo.add(i as usize)).exists = 0;
                }
                i += 1;
            }
        } else {
            if sceAtaSoftReset() != 0 {
                return ATA_RES_ERR_NOTREADY;
            }
            ata_device_probe(devinfo);
        }
        if (*devinfo).exists == 0 {
            (*devinfo.add(1)).exists = 0;
            return ATA_RES_ERR_NODEV;
        }
        if (*d).dvrp_workaround {
            let rsel = ata_device_select(1);
            if rsel != 0 {
                return rsel;
            }
            if ar(R_CONTROL) & 0xFF != 0 {
                ata_device_probe(devinfo.add(1));
            } else {
                (*devinfo.add(1)).exists = 0;
            }
        }
        ata_pio_mode(0);
        let mut i = 0usize;
        while i < 2 {
            let di = devinfo.add(i);
            if (*di).exists == 0 {
                i += 1;
                continue;
            }
            let param = (*d).param.as_mut_ptr();
            let res = if (*di).has_packet == 0 {
                ata_identify(i as i32, param, ATA_C_IDENTIFY_DEVICE)
            } else if (*di).has_packet == 1 {
                ata_identify(i as i32, param, ATA_C_IDENTIFY_PACKET_DEVICE)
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
            (*di).lba48 = (*param.add(ATA_ID_COMMAND_SETS_SUPPORTED) & 0x0400 != 0) as u32;
            let total28 = ((*param.add(ATA_ID_SECTOTAL_HI) as u32) << 16) | *param.add(ATA_ID_SECTOTAL_LO) as u32;
            let total48 = if *param.add(ATA_ID_48BIT_SECTOTAL_HI) != 0 {
                0xFFFF_FFFF
            } else {
                ((*param.add(ATA_ID_48BIT_SECTOTAL_MI) as u32) << 16)
                    | *param.add(ATA_ID_48BIT_SECTOTAL_LO) as u32
            };
            (*di).security_status = *param.add(ATA_ID_SECURITY_STATUS) as u32;
            let udma_word = *param.add(ATA_ID_UDMA_CONTROL) & 0xFF;
            let mut udma_mode = 4i32;
            let mut j = 4i32;
            while j >= 0 {
                if udma_word & (1 << j) != 0 {
                    udma_mode = j;
                    break;
                }
                j -= 1;
            }
            #[cfg(not(feature = "aif"))]
            ata_set_transfer_mode(i as i32, ATA_XFER_MODE_UDMA, udma_mode);
            #[cfg(feature = "aif")]
            {
                let _ = udma_mode;
                ata_set_transfer_mode(i as i32, ATA_XFER_MODE_PIO, 4);
            }
            ata_smart(i as i32, ATA_S_SMART_ENABLE_OPERATIONS);
            sceAtaIdle(i as i32, 0xFF);
            if (*di).lba48 != 0 {
                if (*d).dvrp_workaround {
                    (*di).total_sectors = total28;
                    if *param.add(121) == 0x4456
                        && *param.add(122) == 0x524C
                        && *param.add(123) == 0x4241
                        && *param.add(124) == 0x3438
                    {
                        (*d).dvrp_workaround = false;
                        (*di).total_sectors_lba48 = total28;
                    } else {
                        (*di).total_sectors_lba48 = total48;
                    }
                } else {
                    (*di).total_sectors = total48;
                    (*di).total_sectors_lba48 = total48;
                }
            } else {
                (*di).total_sectors = total28;
                (*di).total_sectors_lba48 = total28;
            }
            #[cfg(feature = "bdm")]
            {
                let bd = (*d).ata_bd.as_mut_ptr().add(i);
                (*bd).sector_count = (*di).total_sectors_lba48 as u64;
                bdm_connect_bd(bd);
            }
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
            if ata_bus_reset() != 0 || ata_init_devices() != 0 {
                return core::ptr::null_mut();
            }
        }
        (*d).devinfo.as_mut_ptr().add((device & 1) as usize)
    }
}

// --- bdm glue ---
#[cfg(feature = "bdm")]
extern "C" fn ata_bd_read(bd: *mut BlockDevice, sector: u64, buffer: *mut c_void, count: u16) -> i32 {
    let dev = unsafe { (*bd).dev_nr as i32 };
    if ata_device_sector_io64(dev, buffer, sector, count as u32, ATA_DIR_READ) != 0 {
        return -5; // -EIO
    }
    count as i32
}

#[cfg(feature = "bdm")]
extern "C" fn ata_bd_write(bd: *mut BlockDevice, sector: u64, buffer: *const c_void, count: u16) -> i32 {
    let dev = unsafe { (*bd).dev_nr as i32 };
    if ata_device_sector_io64(dev, buffer as *mut c_void, sector, count as u32, ATA_DIR_WRITE) != 0 {
        return -5;
    }
    count as i32
}

#[cfg(feature = "bdm")]
extern "C" fn ata_bd_flush(bd: *mut BlockDevice) {
    let dev = unsafe { (*bd).dev_nr as i32 };
    sceAtaFlushCache(dev);
}

#[cfg(feature = "bdm")]
extern "C" fn ata_bd_stop(bd: *mut BlockDevice) -> i32 {
    let dev = unsafe { (*bd).dev_nr as i32 };
    ata_device_standby_immediate(dev);
    0
}

extern "C" fn ata_shutdown_cb() {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < 2 {
            if (*d).devinfo[i].exists != 0 {
                ata_device_standby_immediate(i as i32);
            }
            i += 1;
        }
    }
}

// --- module lifecycle ---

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

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `_exit` export.
#[no_mangle]
pub extern "C" fn _exit() -> i32 {
    MODULE_RESIDENT_END
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        // HDD presence: SPD caps + REV_8 bit1, or the AIF interface.
        #[cfg(not(feature = "aif"))]
        {
            if sr16(0x04) & (1 << 1) == 0 || sr16(0x0E) & 0x02 == 0 {
                return MODULE_NO_RESIDENT_END;
            }
            (*d).dvrp_workaround = sr16(0x04) & (1 << 4) != 0;
            (*d).gamestar_workaround = sr16(0x20) != 1;
            if (*d).gamestar_workaround {
                (*d).dvrp_workaround = false;
            }
        }
        #[cfg(feature = "aif")]
        {
            if aifIsDetected() == 0 {
                return MODULE_NO_RESIDENT_END;
            }
            aif_w(AIF_ATA_TCFG, 0); // Clear ATA timing configuration.
        }
        (*d).evflg = ata_create_event_flag();
        if (*d).evflg < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        #[cfg(not(feature = "aif"))]
        {
            SpdRegisterIntrHandler(1, Some(ata_intr_cb));
            SpdRegisterIntrHandler(0, Some(ata_intr_cb));
            if !(*d).gamestar_workaround {
                dev9RegisterPreDmaCb(0, Some(ata_pre_dma_cb));
                dev9RegisterPostDmaCb(0, Some(ata_post_dma_cb));
            }
            Dev9RegisterPowerOffHandler(15, Some(ata_shutdown_cb));
        }
        #[cfg(feature = "aif")]
        {
            aifRegisterIntrCb(0, Some(ata_intr_cb));
            aifRegisterShutdownCb(0, Some(ata_shutdown_cb));
        }
        // BDM devices setup (ATA_ENABLE_BDM enabled in this port)
        #[cfg(feature = "bdm")]
        {
            let mut i = 0;
            while i < 2 {
                let bd = (*d).ata_bd.as_mut_ptr().add(i);
                (*bd).priv_ = (*d).devinfo.as_mut_ptr().add(i) as *mut c_void;
                (*bd).name = b"ata\0".as_ptr();
                (*bd).path = b"ata\0".as_ptr();
                (*bd).dev_nr = i as u32;
                (*bd).par_nr = 0;
                (*bd).par_id = 0;
                (*bd).sector_size = 512;
                (*bd).sector_offset = 0;
                (*bd).sector_count = 0;
                (*bd).read = Some(ata_bd_read);
                (*bd).write = Some(ata_bd_write);
                (*bd).flush = Some(ata_bd_flush);
                (*bd).stop = Some(ata_bd_stop);
                i += 1;
            }
        }
        sceAtaInit(0);
        sceAtaInit(1);
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        MODULE_RESIDENT_END
    }
}

// atad v1.3 export table (upstream exports.tab).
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
    ".word _exit\n",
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
    ".word ata_device_sector_io64\n",
    ".word ata_set_command_type\n",
    ".word 0\n",
);
