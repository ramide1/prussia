//! `dev9` IOP module (ps2sdk `iop/dev9/dev9` port, module id
//! 2.8 / library v1.9): the DEV9 base driver for the CXD9566
//! (PCMCIA) and CXD9611 (expansion bay) chips — SPD register
//! access, interrupt dispatch to registered SMAP/ATA handlers,
//! the DEV9 DMAC transfer arbiter, EEPROM MAC reading, the
//! SMAP self-test init, and the `dev9x:` DDIOC control device.
//! Transliteration of ps2dev9.c in the default build (no AIF,
//! no PSX DMA paths).
//!
//! AIF audit (V3.14, 2026-12-15; completed 2026-12-16):
//! upstream `DEV9_ENABLE_AIF` adds the AIF register/interrupt
//! path (PS2 TOOL AIF block at `SPD_REGBASE + 0x4000000`, u16
//! registers) and the separate `aifdev9` v1.1 export table.
//! The default build keeps the domestic direct-IRQ path
//! exactly like upstream without the define (T10K boot-mode
//! only marks `using_aif`); the `aif` cargo feature builds
//! the AIF flavor with its export table and register-level
//! `aif*` functions transliterated. No domestic SCPH-70012
//! target hardware exposes AIF (TOOL-only at runtime).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o dev9.irx
//! target/iop/release/prussia_iop_dev9`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, CreateSema, CpuResumeIntr, CpuSuspendIntr, DelayThread, DelDrv, DisableIntr, EnableIntr,
    QueryBootMode, RegisterIntrHandler, RegisterLibraryEntries, SignalSema, WaitSema,
};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::{dmac_get_dpcr2, dmac_set_dpcr2, Dev9DmaCb, Dev9IntrCb, Dev9ShutdownCb};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("dev9", 2, 8);

/// `IOP_IRQ_DEV9`.
const IRQ_DEV9: i32 = 13;
/// SA_THFIFO.
const SA_THFIFO: u32 = 0;
/// SA_THPRI.
const SA_THPRI: u32 = 1;

/// DEV9_TYPE_PCMCIA.
const DEV9_TYPE_PCMCIA: i32 = 0;
/// DEV9_TYPE_EXPBAY.
const DEV9_TYPE_EXPBAY: i32 = 1;

/// DDIOC codes (hdd-ioctl.h).
const DDIOC_MODEL: i32 = 0x4401;
/// DDIOC_OFF.
const DDIOC_OFF: i32 = 0x4402;
/// DDIOC_SETPIO3.
const DDIOC_SETPIO3: i32 = 0x4403;
/// DDIOC_LED2CTL.
const DDIOC_LED2CTL: i32 = 0x4404;

/// PC card types.
const PC_CARD_TYPE_NONE: i32 = 0;
/// PCMCIA.
const PC_CARD_TYPE_PCMCIA: i32 = 1;
/// CardBus.
const PC_CARD_TYPE_CARDBUS: i32 = 2;
/// Voltage codes.
const PC_CARD_VOLTAGE_INVALID: i32 = 0;
/// 3V.
const PC_CARD_VOLTAGE_3V: i32 = 1;
/// 5V.
const PC_CARD_VOLTAGE_5V: i32 = 2;
/// 0x04 pattern.
const PC_CARD_VOLTAGE_04H: i32 = 3;

/// DEV9 register block base (u16 array).
const DEV9_BASE: usize = 0xBF80_1460;
/// SPD register base (IOP view).
const SPD_BASE: usize = 0xB000_0000;
/// SMAP register base.
const SMAP_BASE: usize = SPD_BASE + 0x100;
/// EMAC3 register base.
const EMAC3_BASE: usize = SMAP_BASE + 0x1F00;
/// DEV9 DMAC base.
const DEV9_DMAC_BASE: usize = 0xBF80_1510;

/// DEV9 reg indices.
const DR_1460: usize = 0;
/// 1462.
const DR_1462: usize = 1;
/// 1464.
const DR_1464: usize = 2;
/// 1466.
const DR_1466: usize = 3;
/// 1468.
const DR_1468: usize = 4;
/// 146A.
const DR_146A: usize = 5;
/// POWER.
const DR_POWER: usize = 6;
/// REV.
const DR_REV: usize = 7;
/// 1474.
const DR_1474: usize = 10;
/// 1476.
const DR_1476: usize = 11;
/// 147A.
const DR_147A: usize = 13;
/// 147C.
const DR_147C: usize = 14;
/// 147E.
const DR_147E: usize = 15;

fn dreg(idx: usize) -> *mut u16 {
    (DEV9_BASE + idx * 2) as *mut u16
}
fn dr(idx: usize) -> u16 {
    unsafe { core::ptr::read_volatile(dreg(idx)) }
}
fn dw(idx: usize, v: u16) {
    unsafe { core::ptr::write_volatile(dreg(idx), v) }
}
fn spd8(off: u32) -> *mut u8 {
    (SPD_BASE + off as usize) as *mut u8
}
fn spd16(off: u32) -> *mut u16 {
    (SPD_BASE + off as usize) as *mut u16
}
fn sr16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(spd16(off)) }
}
fn sw16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(spd16(off), v) }
}
fn sr8(off: u32) -> u8 {
    unsafe { core::ptr::read_volatile(spd8(off)) }
}
fn sw8(off: u32, v: u8) {
    unsafe { core::ptr::write_volatile(spd8(off), v) }
}
fn smap8(off: u32) -> *mut u8 {
    (SMAP_BASE + off as usize) as *mut u8
}
fn smapr8(off: u32) -> u8 {
    unsafe { core::ptr::read_volatile(smap8(off)) }
}
fn smapw8(off: u32, v: u8) {
    unsafe { core::ptr::write_volatile(smap8(off), v) }
}
fn smap16(off: u32) -> *mut u16 {
    (SMAP_BASE + off as usize) as *mut u16
}
fn smapr16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(smap16(off)) }
}
fn smapw16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(smap16(off), v) }
}
fn smap32(off: u32) -> *mut u32 {
    (SMAP_BASE + off as usize) as *mut u32
}
fn emac3_16(off: u32) -> *mut u16 {
    (EMAC3_BASE + off as usize) as *mut u16
}
/// SMAP_EMAC3_GET (big-endian pair read).
fn emac3_get(off: u32) -> u32 {
    unsafe {
        ((core::ptr::read_volatile(emac3_16(off)) as u32) << 16)
            | (core::ptr::read_volatile(emac3_16(off + 2)) as u32)
    }
}
/// SMAP_EMAC3_SET.
fn emac3_set(off: u32, val: u32) {
    unsafe {
        core::ptr::write_volatile(emac3_16(off), (val >> 16) as u16);
        core::ptr::write_volatile(emac3_16(off + 2), (val & 0xFFFF) as u16);
    }
    let _ = emac3_get(off);
}

/// SMAP BD entry (smapregs.h).
#[repr(C)]
#[derive(Clone, Copy)]
struct SmapBd {
    ctrl_stat: u16,
    reserved: u16,
    length: u16,
    pointer: u16,
}

fn tx_bd(i: usize) -> *mut SmapBd {
    (SMAP_BASE + 0x2F00 + i * 8) as *mut SmapBd
}
fn rx_bd(i: usize) -> *mut SmapBd {
    (SMAP_BASE + 0x2F00 + 0x200 + i * 8) as *mut SmapBd
}

type IntrDispatchCb = extern "C" fn(i32) -> i32;

struct Inner {
    sema_attr_global: u32,
    mod_name: *const u8,
    dev9type: i32,
    using_aif: bool,
    dma_lock_sem: i32,
    pcic_cardtype: i32,
    pcic_voltage: i32,
    eeprom_data: [i16; 5],
    intr_cb: Option<IntrDispatchCb>,
    intr_cbs: [Option<Dev9IntrCb>; 16],
    shutdown_cbs: [Option<Dev9ShutdownCb>; 16],
    #[allow(dead_code)]
    aif_intr_cbs: [Option<AifIntrCb>; 3],
    #[allow(dead_code)]
    aif_shutdown_cbs: [Option<Dev9ShutdownCb>; 3],
    predma_cbs: [Option<Dev9DmaCb>; 4],
    postdma_cbs: [Option<Dev9DmaCb>; 4],
    has_dvr: bool,
}

static mut DATA: Inner = Inner {
    sema_attr_global: SA_THPRI,
    mod_name: core::ptr::null(),
    dev9type: -1,
    using_aif: false,
    dma_lock_sem: -1,
    pcic_cardtype: 0,
    pcic_voltage: 0,
    eeprom_data: [0; 5],
    intr_cb: None,
    intr_cbs: [None; 16],
    shutdown_cbs: [None; 16],
    aif_intr_cbs: [None; 3],
    aif_shutdown_cbs: [None; 3],
    predma_cbs: [None; 4],
    postdma_cbs: [None; 4],
    has_dvr: false,
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(always)]
fn ssbus_w(addr: usize, v: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, v) }
}

const SSBUS_R_1418: usize = 0xBF80_1418;
const SSBUS_R_141C: usize = 0xBF80_141C;
const SSBUS_R_1420: usize = 0xBF80_1420;

// --- dispatch helpers ---

extern "C" fn dev9_intr_dispatch(flag: i32) -> i32 {
    unsafe {
        let d = inner();
        if flag != 0 {
            let mut i = 0;
            while i < 16 {
                if let Some(cb) = (*d).intr_cbs[i] {
                    cb(flag);
                }
                i += 1;
            }
        }
        loop {
            let stat = sr16(0x28);
            let mask = sr16(0x2A);
            if stat & mask == 0 {
                break;
            }
            let mut i = 0;
            while i < 16 {
                if let Some(cb) = (*d).intr_cbs[i] {
                    let bit = (stat & mask) >> i;
                    if bit & 0x01 != 0 {
                        cb(flag);
                    }
                }
                i += 1;
            }
        }
    }
    0
}

#[inline(never)]
fn dev9_set_stat(stat: u16) {
    unsafe {
        let d = inner();
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => pcmcia_set_stat(stat),
            DEV9_TYPE_EXPBAY => expbay_set_stat(stat),
            _ => {}
        }
    }
}

#[inline(never)]
fn dev9_ssbus_mode(mode: i32) -> i32 {
    unsafe {
        let d = inner();
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => pcic_ssbus_mode(mode),
            DEV9_TYPE_EXPBAY => 0,
            _ => -1,
        }
    }
}

#[inline(never)]
fn dev9_device_probe() -> i32 {
    unsafe {
        let d = inner();
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => pcmcia_device_probe(),
            DEV9_TYPE_EXPBAY => expbay_device_probe(),
            _ => -1,
        }
    }
}

#[inline(never)]
fn dev9_device_reset() -> i32 {
    unsafe {
        let d = inner();
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => pcmcia_device_reset(),
            DEV9_TYPE_EXPBAY => expbay_device_reset(),
            _ => -1,
        }
    }
}

#[inline(never)]
fn dev9_card_find_manfid(manfid: u32) -> i32 {
    unsafe {
        let d = inner();
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => card_find_manfid(manfid),
            DEV9_TYPE_EXPBAY => 0,
            _ => -1,
        }
    }
}


// --- exports ---

/// `SpdRegisterIntrHandler` (dev9 ordinal 4).
#[no_mangle]
pub extern "C" fn SpdRegisterIntrHandler(intr: i32, cb: Option<Dev9IntrCb>) {
    unsafe {
        let d = inner();
        if intr >= 0 && intr < 16 {
            (*d).intr_cbs[intr as usize] = cb;
        }
    }
}

/// `dev9RegisterPreDmaCb` (dev9 ordinal 12).
#[no_mangle]
pub extern "C" fn dev9RegisterPreDmaCb(ctrl: i32, cb: Option<Dev9DmaCb>) {
    unsafe {
        let d = inner();
        if ctrl >= 0 && ctrl < 4 {
            (*d).predma_cbs[ctrl as usize] = cb;
        }
    }
}

/// `dev9RegisterPostDmaCb` (dev9 ordinal 13).
#[no_mangle]
pub extern "C" fn dev9RegisterPostDmaCb(ctrl: i32, cb: Option<Dev9DmaCb>) {
    unsafe {
        let d = inner();
        if ctrl >= 0 && ctrl < 4 {
            (*d).postdma_cbs[ctrl as usize] = cb;
        }
    }
}

/// `Dev9CardStop` (dev9 ordinal 6).
#[no_mangle]
pub extern "C" fn Dev9CardStop() {
    unsafe {
        let d = inner();
        let mut idx = 0;
        while idx < 16 {
            if let Some(cb) = (*d).shutdown_cbs[idx] {
                cb();
            }
            idx += 1;
        }
        match (*d).dev9type {
            DEV9_TYPE_PCMCIA => {
                dw(DR_POWER, 0);
                dw(10, 0); // DEV9_R_1474
            }
            DEV9_TYPE_EXPBAY => {
                dw(DR_1466, 1);
                dw(DR_1464, 0);
                let v = dr(DR_1464);
                dw(DR_1460, v);
                dw(DR_POWER, dr(DR_POWER) & !4);
                dw(DR_POWER, dr(DR_POWER) & !1);
            }
            _ => {}
        }
        DelayThread(1_000_000);
    }
}

/// `SpdIntrEnable` (dev9 ordinal 7).
#[no_mangle]
pub extern "C" fn SpdIntrEnable(mask: i32) {
    unsafe {
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        sw16(0x2A, sr16(0x2A) | mask as u16);
        CpuResumeIntr(flags);
    }
}

/// `SpdIntrDisable` (dev9 ordinal 8).
#[no_mangle]
pub extern "C" fn SpdIntrDisable(mask: i32) {
    unsafe {
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        sw16(0x2A, sr16(0x2A) & !(mask as u16));
        CpuResumeIntr(flags);
    }
}

/// `SpdDmaTransfer` (dev9 ordinal 5).
#[no_mangle]
pub extern "C" fn SpdDmaTransfer(device: i32, buf: *mut c_void, bcr: i32, dir: i32) -> i32 {
    unsafe {
        let d = inner();
        if device >= 4 {
            return -1;
        }
        if device >= 2 {
            if (*d).predma_cbs[device as usize].is_none() {
                return -1;
            }
            if (*d).postdma_cbs[device as usize].is_none() {
                return -1;
            }
        }
        let res = WaitSema((*d).dma_lock_sem);
        if res < 0 {
            return res;
        }
        let dmactrl: u16 = match device {
            0 => 0,
            1 => 1,
            _ => 0, // PSX paths not compiled in upstream default
        };
        if sr16(0x02) < 17 {
            sw16(0x24, (dmactrl & 0x03) | 0x04);
        } else {
            sw16(0x24, dmactrl | 0x06);
        }
        if let Some(cb) = (*d).predma_cbs[device as usize] {
            cb(bcr, dir);
        }
        let chan = DEV9_DMAC_BASE as *mut u32;
        core::ptr::write_volatile(chan, buf as u32); // madr
        let mut oldstate: i32 = 0;
        CpuSuspendIntr(&mut oldstate);
        core::ptr::write_volatile(chan.add(1), bcr as u32); // bcr
        // CHCR: 30 (DEV9?) | TR(24) | CO(9) | dir
        core::ptr::write_volatile(
            chan.add(2),
            (1u32 << 30) | (1u32 << 24) | (1u32 << 9) | (dir as u32 & 1),
        );
        CpuResumeIntr(oldstate);
        while core::ptr::read_volatile(chan.add(2)) & (1u32 << 24) != 0 {}
        if let Some(cb) = (*d).postdma_cbs[device as usize] {
            cb(bcr, dir);
        }
        SignalSema((*d).dma_lock_sem);
        0
    }
}

#[inline(never)]
fn read_eeprom_data() -> i32 {
    unsafe {
        let d = inner();
        let mut res = -2;
        if (*d).eeprom_data[0] < 0 {
            sw8(0x2C, if (*d).has_dvr { 7 } else { 1 });
            return res;
        }
        sw8(0x2C, 0xE0 | if (*d).has_dvr { 7 } else { 1 });
        DelayThread(1);
        sw8(0x2E, 0x80);
        DelayThread(1);
        let mut i = 0;
        while i < 2 {
            sw8(0x2E, 0xA0);
            DelayThread(1);
            sw8(0x2E, 0xE0);
            DelayThread(1);
            i += 1;
        }
        let mut i = 0;
        while i < 7 {
            sw8(0x2E, 0x80);
            DelayThread(1);
            sw8(0x2E, 0xC0);
            DelayThread(1);
            i += 1;
        }
        sw8(0x2E, 0xC0);
        DelayThread(1);
        let mut val = sr8(0x2E);
        DelayThread(1);
        if val & 0x10 != 0 {
            sw8(0x2E, 0);
            DelayThread(1);
            res = -1;
            (*d).eeprom_data[0] = 0;
            sw8(0x2C, if (*d).has_dvr { 7 } else { 1 });
            return res;
        }
        sw8(0x2E, 0x80);
        DelayThread(1);
        let mut i = 0;
        while i < 4 {
            (*d).eeprom_data[i as usize + 1] = 0;
            let mut j = 15;
            while j >= 0 {
                sw8(0x2E, 0xC0);
                DelayThread(1);
                val = sr8(0x2E);
                if val & 0x10 != 0 {
                    (*d).eeprom_data[i as usize + 1] |= 1 << j;
                }
                sw8(0x2E, 0x80);
                DelayThread(1);
                j -= 1;
            }
            i += 1;
        }
        sw8(0x2E, 0);
        DelayThread(1);
        (*d).eeprom_data[0] = 1;
        res = 0;
        sw8(0x2C, if (*d).has_dvr { 7 } else { 1 });
        res
    }
}

/// `SpdGetEthernetID` (dev9 ordinal 9).
#[no_mangle]
pub extern "C" fn SpdGetEthernetID(buf: *mut u16) -> i32 {
    unsafe {
        let d = inner();
        if (*d).eeprom_data[0] == 0 {
            return -1;
        }
        if (*d).eeprom_data[0] < 0 {
            return -2;
        }
        let mut i = 0;
        while i < 4 {
            *buf.add(i) = (*d).eeprom_data[i as usize + 1] as u16;
            i += 1;
        }
    }
    0
}

/// `SpdSetLED` (dev9 ordinal 10).
#[no_mangle]
pub extern "C" fn SpdSetLED(ctl: i32) {
    unsafe {
        let d = inner();
        if (*d).has_dvr {
            sw8(0x2C, sr8(0x2C) | 1);
            sw8(0x2E, (sr8(0x2E) & 0xE) | if ctl != 0 { 0 } else { 1 });
        } else {
            sw8(0x2E, if ctl == 0 { 1 } else { 0 });
        }
    }
}

/// `dev9LED2Ctl` (dev9 ordinal 15).
#[no_mangle]
pub extern "C" fn dev9LED2Ctl(ctl: i32) {
    unsafe {
        let d = inner();
        if (*d).has_dvr {
            sw8(0x2C, sr8(0x2C) | 2);
            DelayThread(1);
            sw8(0x2E, (sr8(0x2E) & 0xD) | if ctl != 0 { 0 } else { 2 });
            DelayThread(1);
        }
    }
}

/// `dev9ControlPIO3` (dev9 ordinal 14).
#[no_mangle]
pub extern "C" fn dev9ControlPIO3(ctl: i32) {
    unsafe {
        let d = inner();
        if (*d).has_dvr {
            sw8(0x2C, sr8(0x2C) | 4);
            DelayThread(1);
            sw8(0x2E, (sr8(0x2E) & 0xB) | if ctl != 0 { 0 } else { 4 });
            DelayThread(1);
        }
    }
}

/// `Dev9RegisterPowerOffHandler` (dev9 ordinal 11).
#[no_mangle]
pub extern "C" fn Dev9RegisterPowerOffHandler(idx: i32, cb: Option<Dev9ShutdownCb>) -> i32 {
    unsafe {
        let d = inner();
        if idx >= 0 && idx < 16 {
            (*d).shutdown_cbs[idx as usize] = cb;
            return 0;
        }
    }
    -1
}

// ---------------------------------------------------------------------
// AIF flavor (`DEV9_ENABLE_AIF`, `aifdev9` v1.1): TOOL-only
// register-level interface transliterated from ps2dev9.c +
// `aifregs.h` (u16 registers at SPD_REGBASE + 0x4000000; RTC
// register base index 0x80, 128 entries masked).

/// `aif_intr_cb_t` (`aifdev9.h`).
pub type AifIntrCb = extern "C" fn() -> i32;

/// AIF register base (`AIF_REGBASE` = SPD_REGBASE + 0x4000000;
/// SPD_REGBASE is 0xB0000000 on IOP).
const AIF_BASE: usize = SPD_BASE + 0x40_0000;
/// `AIF_INTEN` register index (byte offset 0x06).
const AIF_INTEN: usize = 3;
/// `AIF_RTC` register base index (byte offset 0x100).
const AIF_RTC: usize = 0x80;
/// `AIF_INUM_COUNT`.
const AIF_INUM_COUNT: i32 = 3;

#[cfg(feature = "aif")]
#[inline(never)]
fn aif_reg16(idx: usize) -> u16 {
    unsafe { core::ptr::read_volatile((AIF_BASE + idx * 2) as *const u16) }
}

#[cfg(feature = "aif")]
#[inline(never)]
fn aif_w_reg16(idx: usize, v: u16) {
    unsafe { core::ptr::write_volatile((AIF_BASE + idx * 2) as *mut u16, v) }
}

/// `aifIsDetected` (aifdev9 ordinal 4).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifIsDetected() -> i32 {
    unsafe { (*inner()).using_aif as i32 }
}

/// `aifIntrEnable` (aifdev9 ordinal 5).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifIntrEnable(mask: i32) {
    unsafe {
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        let v = aif_reg16(AIF_INTEN);
        aif_w_reg16(AIF_INTEN, v | mask as u16);
        CpuResumeIntr(flags);
    }
}

/// `aifIntrDisable` (aifdev9 ordinal 6).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifIntrDisable(mask: i32) {
    unsafe {
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        let v = aif_reg16(AIF_INTEN);
        aif_w_reg16(AIF_INTEN, v & !(mask as u16));
        CpuResumeIntr(flags);
    }
}

/// `aifRegisterIntrCb` (aifdev9 ordinal 7).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifRegisterIntrCb(intr: i32, cb: Option<AifIntrCb>) {
    if intr < AIF_INUM_COUNT {
        unsafe {
            (*inner()).aif_intr_cbs[intr as usize] = cb;
        }
    }
}

/// `aifRegisterShutdownCb` (aifdev9 ordinal 8).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifRegisterShutdownCb(idx: i32, cb: Option<Dev9ShutdownCb>) -> i32 {
    if idx < AIF_INUM_COUNT {
        unsafe {
            (*inner()).aif_shutdown_cbs[idx as usize] = cb;
        }
        return 0;
    }
    -1
}

/// `aifRTCReadData` (aifdev9 ordinal 9): low byte of the RTC
/// register at `address & 0x7F`.
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifRTCReadData(address: u16) -> u8 {
    aif_reg16(AIF_RTC + (address & 0x7f) as usize) as u8
}

/// `aifRTCWriteData` (aifdev9 ordinal 10).
#[cfg(feature = "aif")]
#[no_mangle]
pub extern "C" fn aifRTCWriteData(data: u8, address: u16) {
    aif_w_reg16(AIF_RTC + (address & 0x7f) as usize, data as u16);
}

#[inline(never)]
fn dev9_init(sema_attr: u32) -> i32 {
    unsafe {
        let d = inner();
        let sp = IopSema {
            attr: sema_attr,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).dma_lock_sem = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        if (*d).dma_lock_sem < 0 {
            return -1;
        }
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        dmac_set_dpcr2(dmac_get_dpcr2() | 0x80);
        CpuResumeIntr(flags);
        dev9_set_stat(0x103);
        SpdIntrDisable(0xFFFF);
        (*d).intr_cb = Some(dev9_intr_dispatch);
        let mut i = 0;
        while i < 16 {
            (*d).intr_cbs[i] = None;
            i += 1;
        }
        let mut i = 0;
        while i < 4 {
            (*d).predma_cbs[i] = None;
            (*d).postdma_cbs[i] = None;
            i += 1;
        }
        read_eeprom_data();
        dev9LED2Ctl(0);
        dev9ControlPIO3(0);
        SpdSetLED(0);
    }
    0
}

// --- SMAP self-test init (dev9_smap_init, upstream) ---

#[inline(never)]
fn smap_read_phy(address: u32, data: *mut u32) -> i32 {
    unsafe {
        let mut result: u32 = 0;
        let phy_reg = (address & 0x1F) | (1 << 12) | ((1u32 & 0x1F) << 5);
        emac3_set(0x5C, phy_reg);
        let mut i = 0;
        loop {
            let v = emac3_get(0x5C);
            if v & (1 << 15) != 0 {
                result = (v >> 16) & 0xFFFF;
                break;
            }
            unsafe { DelayThread(1000) };
            i += 1;
            if i >= 100 {
                return 1;
            }
        }
        *data = result;
    }
    0
}

#[inline(never)]
fn smap_write_phy(address: u32, value: u16) -> i32 {
    let phy_reg = (address & 0x1F) | (2 << 12) | ((1u32 & 0x1F) << 5) | ((value as u32) << 16);
    emac3_set(0x5C, phy_reg);
    let mut i = 0;
    loop {
        if emac3_get(0x5C) & (1 << 15) != 0 {
            break;
        }
        unsafe { DelayThread(1000) };
        i += 1;
        if i >= 100 {
            return 1;
        }
    }
    0
}

#[inline(never)]
fn dev9_smap_init() -> i32 {
    unsafe {
        if sr16(0x04) & 0x01 == 0 {
            // SPD_CAPS_SMAP
            return 0;
        }
        smapw8(0xF00, 1); // TXFIFO reset
        let mut i = 9;
        loop {
            if smapr8(0xF00) & 1 == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return 1;
            }
            DelayThread(1000);
        }
        smapw8(0xF30, 1); // RXFIFO reset
        let mut i = 9;
        loop {
            if smapr8(0xF30) & 1 == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return 1;
            }
            DelayThread(1000);
        }
        emac3_set(0x00, 1 << 29); // MODE0 soft reset
        let mut i = 9;
        loop {
            if emac3_get(0x00) & (1 << 29) == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return 3;
            }
            DelayThread(1000);
        }
        if sr16(0x02) >= 0x11 {
            smapw8(0x02, 1); // BD_MODE swap
        }
        let mut j = 0;
        while j < 64 {
            let bd = tx_bd(j);
            (*bd).ctrl_stat = 0;
            (*bd).reserved = 0;
            (*bd).length = 0;
            (*bd).pointer = 0;
            j += 1;
        }
        let mut j = 0;
        while j < 64 {
            let bd = rx_bd(j);
            (*bd).ctrl_stat = 0x80;
            (*bd).reserved = 0;
            (*bd).length = 0;
            (*bd).pointer = 0;
            j += 1;
        }
        smapw16(0x28, 0x7C); // SMAP_INTR_BITMSK
        if sr16(0x02) < 0x11 {
            sw8(0x100, 1);
        }
        emac3_set(
            0x04,
            (1u32 << 31) | (1u32 << 24) | (1u32 << 22) | (2u32 << 20) | (1u32 << 18)
                | (1u32 << 15),
        );
        emac3_set(0x0C, (7u32 << 27) | (15u32 << 16));
        emac3_set(
            0x10,
            (1u32 << 29) | (1u32 << 28) | (1u32 << 27) | (1u32 << 26) | (1u32 << 25)
                | (1u32 << 24),
        );
        emac3_set(0x14, (1u32 << 8) | (1u32 << 7) | (1u32 << 6));
        emac3_set(0x18, (1u32 << 8) | (1u32 << 7) | (1u32 << 6));
        emac3_set(0x1C, 0);
        emac3_set(0x20, 0);
        emac3_set(0x2C, 0xFFFF);
        emac3_set(0x58, 4);
        emac3_set(0x60, 12u32 << 27);
        emac3_set(0x64, (16u32 << 23) | (128u32 << 7));
        smap_write_phy(0x00, (1 << 15) as u16);
        let mut value: u32 = 0;
        let mut i = 9;
        loop {
            if smap_read_phy(0x00, &mut value) != 0 {
                return 4;
            }
            if value & (1 << 15) == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return 5;
            }
        }
        smap_write_phy(0x00, ((1 << 14) | (1 << 13) | (1 << 8)) as u16);
        DelayThread(10000);
        emac3_set(0x00, (1 << 28) | (1 << 27));
        value = smapr16(0xF04) as u32 + 0x1000;
        let mut k = 0u32;
        while k < 0x5EA {
            core::ptr::write_volatile(smap32(0x1000), k);
            k += 4;
        }
        let bd0 = tx_bd(0);
        (*bd0).length = 0xEA05;
        (*bd0).pointer = ((value >> 8) | (value << 8)) as u16;
        smapw8(0xF10, 0);
        (*bd0).ctrl_stat = 0x83; // upstream literal (byte-swapped form)
        emac3_set(0x08, 1u32 << 31); // SMAP_E3_TX_GNP_0
        let mut i = 9;
        loop {
            let v = sr16(0x28);
            if v & ((1 << 5) | (1 << 4) | (1 << 2)) == (1 << 5) | (1 << 4) | (1 << 2) {
                break;
            }
            i -= 1;
            if i <= 0 {
                return 6;
            }
            DelayThread(1000);
        }
        emac3_set(0x00, 1 << 29);
    }
    0
}

#[inline(never)]
fn speed_device_init() -> i32 {
    unsafe {
        let d = inner();
        (*d).eeprom_data[0] = 0;
        let mut res = 0i32;
        let mut attempt = 0;
        while attempt < 8 {
            if dev9_device_probe() < 0 {
                return -1;
            }
            dev9_device_reset();
            res = dev9_card_find_manfid(0xF15300);
            if res == 0 {
                res = dev9_ssbus_mode(5);
            }
            if res != 0 {
                Dev9CardStop();
                return -1;
            }
            res = dev9_smap_init();
            if res == 0 {
                break;
            }
            Dev9CardStop();
            DelayThread(4_500_000);
            attempt += 1;
        }
        if res != 0 {
            (*d).eeprom_data[0] = -1;
        }
        let _ = sr16(0x02);
    }
    0
}

// --- PCMCIA (CXD9566) ---

#[inline(never)]
fn pcic_get_cardtype() -> i32 {
    let val = dr(DR_1462) & 0x03;
    if val == 0 {
        PC_CARD_TYPE_PCMCIA
    } else if val < 3 {
        PC_CARD_TYPE_CARDBUS
    } else {
        PC_CARD_TYPE_NONE
    }
}

#[inline(never)]
fn pcic_get_voltage() -> i32 {
    let val = dr(DR_1462) & 0x0C;
    if val == 0x04 {
        PC_CARD_VOLTAGE_04H
    } else if val == 0 || val == 0x08 {
        PC_CARD_VOLTAGE_3V
    } else if val == 0x0C {
        PC_CARD_VOLTAGE_5V
    } else {
        PC_CARD_VOLTAGE_INVALID
    }
}

#[inline(never)]
fn pcic_power(voltage: i32, flag: i32) -> i32 {
    dw(DR_POWER, 0);
    let mut val: u16 = if voltage == 1 { 1 << 2 } else { 0 };
    if voltage == 2 {
        val |= 0x08;
    }
    if flag == 1 {
        val |= 0x10;
    }
    dw(DR_POWER, val);
    unsafe { DelayThread(22000); }
    if dr(DR_1462) & 0x100 != 0 {
        return 0;
    }
    dw(DR_POWER, 0);
    let c1 = dr(DR_1464);
    dw(DR_1464, c1);
    let c2 = dr(DR_1466);
    dw(DR_1466, c2);
    -1
}

#[inline(never)]
fn pcmcia_set_stat(stat: u16) {
    let mut val: u16 = stat & 0x01;
    if stat & 0x10 != 0 {
        val = 1;
    }
    if stat & 0x02 != 0 || stat & 0x20 != 0 {
        val |= 0x02;
    }
    if stat & 0x04 != 0 {
        val |= 0x08;
    }
    if stat & 0x08 != 0 {
        val |= 0x10;
    }
    if stat & 0x200 != 0 {
        val |= 0x20;
    }
    if stat & 0x100 != 0 {
        val |= 0x40;
    }
    if stat & 0x400 != 0 {
        val |= 0x80;
    }
    if stat & 0x800 != 0 {
        val |= 0x04;
    }
    dw(DR_1476, val & 0xFF);
}

#[inline(never)]
fn pcic_ssbus_mode(mode: i32) -> i32 {
    let stat = dr(DR_1474) & 7;
    if mode != 3 && mode != 5 {
        return -1;
    }
    dw(DR_1460, 2);
    if stat != 0 {
        return -1;
    }
    if mode == 3 {
        dw(PIECE_1474(), 1);
        dw(DR_1460, 1);
        sw8(0x20, 1);
        dw(PIECE_1474(), 3);
    } else {
        dw(PIECE_1474(), 5);
        dw(DR_1460, 1);
        sw8(0x20, 1);
        dw(PIECE_1474(), 7);
    }
    ssbus_w(SSBUS_R_1418, 0xE01A_3043);
    unsafe { DelayThread(5000); }
    dw(DR_POWER, dr(DR_POWER) & !1);
    0
}

#[inline(always)]
fn PIECE_1474() -> usize {
    DR_1474
}

#[inline(never)]
fn pcmcia_device_probe() -> i32 {
    unsafe {
        let d = inner();
        (*d).pcic_voltage = pcic_get_voltage();
        (*d).pcic_cardtype = pcic_get_cardtype();
    }
    if unsafe { (*inner()).pcic_voltage } == PC_CARD_VOLTAGE_04H
        || unsafe { (*inner()).pcic_cardtype } != PC_CARD_TYPE_PCMCIA
    {
        return -1;
    }
    0
}

#[inline(never)]
fn pcmcia_device_reset() -> i32 {
    if dr(DR_1462) & 0x03 != 0 {
        return -1;
    }
    dw(DR_147E, 1);
    if pcic_power(unsafe { (*inner()).pcic_voltage }, 1) < 0 {
        return -1;
    }
    dw(DR_POWER, dr(DR_POWER) | 0x02);
    unsafe { DelayThread(500000); }
    dw(DR_POWER, dr(DR_POWER) | 0x01);
    let c1 = dr(DR_1464);
    dw(DR_1464, c1);
    let c2 = dr(DR_1466);
    dw(DR_1466, c2);
    0
}

#[inline(never)]
fn card_find_manfid(manfid: u32) -> i32 {
    dw(DR_1460, 2);
    ssbus_w(SSBUS_R_1418, 0x1A00BB);
    let mut spdaddr: u32 = 0;
    let spdend: u32 = 0x1000;
    while spdaddr < spdend {
        let hdr = sr8(spdaddr) as u32;
        spdaddr += 2;
        if hdr == 0 {
            continue;
        }
        if hdr == 0xFF {
            break;
        }
        if spdaddr >= spdend {
            return -1;
        }
        let ofs = sr8(spdaddr) as u32;
        spdaddr += 2;
        if ofs == 0xFF {
            break;
        }
        let next = spdaddr + ofs * 2;
        if next >= spdend {
            return -1;
        }
        if hdr == 0x20 {
            if spdaddr + 8 >= spdend {
                return -1;
            }
            let tuple = ((sr8(spdaddr + 2) as u32) << 24)
                | ((sr8(spdaddr) as u32) << 16)
                | ((sr8(spdaddr + 6) as u32) << 8)
                | (sr8(spdaddr + 4) as u32);
            if manfid == tuple {
                return 0;
            }
            return -1;
        }
        spdaddr = next;
    }
    -1
}

extern "C" fn pcmcia_intr(_unused: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let cstc1 = dr(DR_1464);
        let cstc2 = dr(DR_1466);
        dw(DR_1464, cstc1);
        dw(DR_1466, cstc2);
        if cstc1 & 0x03 != 0 || cstc2 & 0x03 != 0 {
            if let Some(cb) = (*d).intr_cb {
                cb(1);
            }
            dw(DR_POWER, 0);
            dw(DR_1474, 0);
            pcmcia_device_probe();
        }
        if cstc1 & 0x80 != 0 || cstc2 & 0x80 != 0 {
            if let Some(cb) = (*d).intr_cb {
                cb(0);
            }
        }
        dw(DR_147E, 1);
        dw(DR_147E, 0);
    }
    1
}

#[inline(never)]
fn pcmcia_init(sema_attr: u32) -> i32 {
    ssbus_w(SSBUS_R_1420, 0x51011);
    ssbus_w(SSBUS_R_1418, 0x1A00BB);
    ssbus_w(SSBUS_R_141C, 0xEF1A_3043);
    unsafe {
        let d = inner();
        let mode = QueryBootMode(6);
        if !mode.is_null() && (*(mode as *const u16) & 0xFE) == 0x60 {
            // T10K: AIF path not compiled in; upstream without
            // DEV9_ENABLE_AIF still enables the PCMCIA AIF intr.
            // AIF register block is at 0xBF801470 via aifregs;
            // simplified: mark using_aif and continue on the
            // direct DEV9 IRQ (documented deviation).
            (*d).using_aif = true;
        }
        if dr(DR_POWER) == 0 {
            dw(DR_POWER, 0);
            dw(DR_147E, 1);
            dw(DR_1460, 0);
            dw(DR_1474, 0);
            let c1 = dr(DR_1464);
            dw(DR_1464, c1);
            let c2 = dr(DR_1466);
            dw(DR_1466, c2);
            dw(DR_1468, 0x10);
            dw(DR_146A, 0x90);
            dw(DR_147C, 1);
            let v = dr(DR_147C);
            dw(DR_147A, v);
            (*d).pcic_voltage = pcic_get_voltage();
            (*d).pcic_cardtype = pcic_get_cardtype();
            if speed_device_init() != 0 {
                return 1;
            }
        } else {
            ssbus_w(SSBUS_R_1418, 0xE01A_3043);
        }
        if dev9_init(sema_attr) != 0 {
            return 1;
        }
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        RegisterIntrHandler(
            IRQ_DEV9,
            1,
            pcmcia_intr as *const c_void,
            core::ptr::null_mut(),
        );
        EnableIntr(IRQ_DEV9);
        CpuResumeIntr(flags);
        dw(DR_147E, 0);
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return 1;
        }
        let _ = RegisterLibraryEntries(modem_exp_ptr());
        #[cfg(feature = "aif")]
        let _ = RegisterLibraryEntries(aif_exp_ptr());
        0
    }
}

// --- expansion bay (CXD9611) ---

#[inline(never)]
fn expbay_set_stat(stat: u16) {
    dw(DR_1464, stat & 0x3F);
}

#[inline(never)]
fn expbay_device_probe() -> i32 {
    if dr(DR_1462) & 0x01 != 0 {
        -1
    } else {
        0
    }
}

#[inline(never)]
fn expbay_device_reset() -> i32 {
    if expbay_device_probe() < 0 {
        return -1;
    }
    dw(DR_POWER, (dr(DR_POWER) & !1) | 0x04);
    unsafe { DelayThread(500000); }
    dw(DR_1460, dr(DR_1460) | 0x01);
    dw(DR_POWER, dr(DR_POWER) | 0x01);
    unsafe { DelayThread(500000); }
    0
}

extern "C" fn expbay_intr(_unused: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        if let Some(cb) = (*d).intr_cb {
            cb(0);
        }
        if !(*d).has_dvr {
            dw(DR_1466, 1);
        }
        dw(DR_1466, 0);
    }
    1
}

#[inline(never)]
fn expbay_init(sema_attr: u32) -> i32 {
    ssbus_w(SSBUS_R_1420, 0x51011);
    ssbus_w(SSBUS_R_1418, 0xE01A_3043);
    ssbus_w(SSBUS_R_141C, 0xEF1A_3043);
    unsafe {
        let d = inner();
        if dr(DR_POWER) & 0x04 == 0 {
            dw(DR_1466, 1);
            dw(DR_1464, 0);
            let v = dr(DR_1464);
            dw(DR_1460, v);
            if speed_device_init() != 0 {
                return 1;
            }
        }
        (*d).has_dvr = sr16(0x04) & (1 << 4) != 0;
        if dev9_init(sema_attr) != 0 {
            return 1;
        }
        let mut flags: i32 = 0;
        CpuSuspendIntr(&mut flags);
        RegisterIntrHandler(
            IRQ_DEV9,
            1,
            expbay_intr as *const c_void,
            core::ptr::null_mut(),
        );
        EnableIntr(IRQ_DEV9);
        CpuResumeIntr(flags);
        dw(DR_1466, 0);
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return 1;
        }
        let _ = RegisterLibraryEntries(modem_exp_ptr());
        #[cfg(feature = "aif")]
        let _ = RegisterLibraryEntries(aif_exp_ptr());
        0
    }
}

// --- dev9x: control device ---

extern "C" fn dev9x_ioctl(_f: *mut IopFile, cmd: i32, args: *mut c_void) -> i32 {
    match cmd {
        DDIOC_MODEL => unsafe { (*inner()).dev9type },
        DDIOC_OFF => {
            Dev9CardStop();
            0
        }
        DDIOC_SETPIO3 => {
            dev9ControlPIO3(unsafe { *(args as *const u32) } as i32);
            0
        }
        DDIOC_LED2CTL => {
            dev9LED2Ctl(unsafe { *(args as *const u32) } as i32);
            0
        }
        _ => 0,
    }
}

extern "C" fn dev9x_ret0(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn dev9x_ret0_str(_f: *mut IopFile, _n: *const u8) -> i32 {
    0
}
extern "C" fn dev9x_ret0_write(_f: *mut IopFile, _b: *const u8, _s: i32) -> i32 {
    0
}
extern "C" fn dev9x_ret0_open(_f: *mut IopFile, _n: *const u8, _m: i32) -> i32 {
    0
}
extern "C" fn dev9x_ret0_dev(_d: *mut IopDevice) -> i32 {
    0
}
extern "C" fn dev9x_ret0_dread(_f: *mut IopFile, _b: *mut IoDirent) -> i32 {
    0
}
extern "C" fn dev9x_ret0_getstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoStat) -> i32 {
    0
}
extern "C" fn dev9x_ret0_chstat(_f: *mut IopFile, _n: *const u8, _s: *mut IoStat, _m: u32) -> i32 {
    0
}

static DEV9X_OPS: IopDeviceOps = IopDeviceOps {
    init: dev9x_ret0_dev,
    deinit: dev9x_ret0_dev,
    format: dev9x_ret0,
    open: dev9x_ret0_open,
    close: dev9x_ret0,
    read: dev9x_ret0_write3,
    write: dev9x_ret0_write,
    lseek: dev9x_ret0_seek,
    ioctl: dev9x_ioctl,
    remove: dev9x_ret0_str,
    mkdir: dev9x_ret0_str,
    rmdir: dev9x_ret0_str,
    dopen: dev9x_ret0_str,
    dclose: dev9x_ret0,
    dread: dev9x_ret0_dread,
    getstat: dev9x_ret0_getstat,
    chstat: dev9x_ret0_chstat,
};

extern "C" fn dev9x_ret0_write3(_f: *mut IopFile, _b: *mut u8, _s: i32) -> i32 {
    0
}
extern "C" fn dev9x_ret0_seek(_f: *mut IopFile, _o: i32, _w: i32) -> i32 {
    0
}

static mut DEV9X_DEV: IopDevice = IopDevice {
    name: b"dev9x\0".as_ptr(),
    device_type: 0x1000_0010, // IOP_DT_FS | IOP_DT_FSEXT
    version: 1,
    desc: b"DEV9\0".as_ptr(),
    ops: core::ptr::addr_of!(DEV9X_OPS),
};

extern "C" {
    /// `dev9` v1.9 export table (defined in asm below).
    static _exp_dev9: IrxExportTable;
    /// `modem` v1.1 export table (defined in asm below).
    static _exp_modem: IrxExportTable;
    /// `aifdev9` v1.1 export table (`aif` feature, asm below).
    #[cfg(feature = "aif")]
    static _exp_aifdev9: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_dev9))
}

#[inline(never)]
fn modem_exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_modem))
}

#[cfg(feature = "aif")]
#[inline(never)]
fn aif_exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_aifdev9))
}

// ---------------------------------------------------------------------
// `modem` library provider (v1.1): modem-device registry used by
// spduart (and PPP stacks). The ps2sdk tree ships no modem export
// table (the BIOS ROM dev9 registers it); provided here so our
// dev9 replacement is a drop-in for modem consumers. Layout
// mirrors the usual _start/_retonly/_exit/_retonly header with
// RegisterDevice at ordinal 4. Registry semantics (append at
// tail, -1 on duplicate/missing) are inferred from the linked
// list fields in sceModemOps_t.

static mut MODEM_HEAD: *mut prussia_iop_rt::imports::ModemOps = core::ptr::null_mut();

#[inline(never)]
fn modem_head_get() -> *mut prussia_iop_rt::imports::ModemOps {
    unsafe { *core::ptr::addr_of!(MODEM_HEAD) }
}

#[inline(never)]
fn modem_head_set(v: *mut prussia_iop_rt::imports::ModemOps) {
    unsafe { *core::ptr::addr_of_mut!(MODEM_HEAD) = v };
}

/// `sceModemRegisterDevice` (modem ordinal 4).
#[no_mangle]
pub extern "C" fn sceModemRegisterDevice(ops: *mut prussia_iop_rt::imports::ModemOps) -> i32 {
    if ops.is_null() {
        return -1;
    }
    let mut flags: i32 = 0;
    let mut rc: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut flags);
        let mut cur = modem_head_get();
        let mut tail: *mut prussia_iop_rt::imports::ModemOps = core::ptr::null_mut();
        while !cur.is_null() {
            if cur == ops {
                rc = -1;
                break;
            }
            tail = cur;
            cur = (*cur).forw;
        }
        if rc == 0 {
            (*ops).forw = core::ptr::null_mut();
            (*ops).back = tail;
            if tail.is_null() {
                modem_head_set(ops);
            } else {
                (*tail).forw = ops;
            }
        }
        CpuResumeIntr(flags);
    }
    rc
}

/// `sceModemUnregisterDevice` (modem ordinal 5).
#[no_mangle]
pub extern "C" fn sceModemUnregisterDevice(ops: *mut prussia_iop_rt::imports::ModemOps) -> i32 {
    if ops.is_null() {
        return -1;
    }
    let mut flags: i32 = 0;
    let mut rc: i32 = -1;
    unsafe {
        CpuSuspendIntr(&mut flags);
        let mut cur = modem_head_get();
        while !cur.is_null() {
            if cur == ops {
                let fw = (*cur).forw;
                let bk = (*cur).back;
                if bk.is_null() {
                    modem_head_set(fw);
                } else {
                    (*bk).forw = fw;
                }
                if !fw.is_null() {
                    (*fw).back = bk;
                }
                (*cur).forw = core::ptr::null_mut();
                (*cur).back = core::ptr::null_mut();
                rc = 0;
                break;
            }
            cur = (*cur).forw;
        }
        CpuResumeIntr(flags);
    }
    rc
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `_exit` export (upstream returns MODULE_RESIDENT_END).
#[no_mangle]
pub extern "C" fn _exit() -> i32 {
    MODULE_RESIDENT_END
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        (*d).sema_attr_global = SA_THPRI;
        (*d).mod_name = argv;
        // parse -sa <attribute>
        let mut ac = argc;
        let mut av = argv as *const *const u8;
        ac -= 1;
        av = av.add(1);
        while ac > 0 {
            let a = *av;
            if a.is_null() || *a != b'-' {
                break;
            }
            if cstr_eq(a, b"-sa") {
                ac -= 1;
                av = av.add(1);
                if ac > 0 {
                    if cstr_eq(*av, b"SA_THFIFO") {
                        (*d).sema_attr_global = SA_THFIFO;
                    } else if cstr_eq(*av, b"SA_THPRI") {
                        (*d).sema_attr_global = SA_THPRI;
                    } else {
                        return MODULE_NO_RESIDENT_END;
                    }
                } else {
                    return MODULE_NO_RESIDENT_END;
                }
            } else {
                return MODULE_NO_RESIDENT_END;
            }
            ac -= 1;
            av = av.add(1);
        }
        let mut i = 0;
        while i < 16 {
            (*d).shutdown_cbs[i] = None;
            i += 1;
        }
        let dev9hw = dr(DR_REV) & 0xF0;
        let res = if dev9hw == 0x20 {
            (*d).dev9type = DEV9_TYPE_PCMCIA;
            pcmcia_init((*d).sema_attr_global)
        } else if dev9hw == 0x30 {
            (*d).dev9type = DEV9_TYPE_EXPBAY;
            expbay_init((*d).sema_attr_global)
        } else {
            MODULE_NO_RESIDENT_END
        };
        if res != 0 {
            return res;
        }
        let _ = DelDrv(b"dev9x\0".as_ptr());
        if AddDrv(core::ptr::addr_of!(DEV9X_DEV) as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        MODULE_RESIDENT_END
    }
}

#[inline(always)]
fn cstr_eq(a: *const u8, b: &[u8]) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            let cb = if i < b.len() { b[i] } else { 0 };
            if ca != cb {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}

// dev9 v1.9 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_dev9\n",
    "_exp_dev9:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0109\n",
    ".short 0\n",
    ".ascii \"dev9\\0\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _exit\n",
    ".word _retonly\n",
    ".word SpdRegisterIntrHandler\n",
    ".word SpdDmaTransfer\n",
    ".word Dev9CardStop\n",
    ".word SpdIntrEnable\n",
    ".word SpdIntrDisable\n",
    ".word SpdGetEthernetID\n",
    ".word SpdSetLED\n",
    ".word Dev9RegisterPowerOffHandler\n",
    ".word dev9RegisterPreDmaCb\n",
    ".word dev9RegisterPostDmaCb\n",
    ".word dev9ControlPIO3\n",
    ".word dev9LED2Ctl\n",
    ".word 0\n",
);

// aifdev9 v1.1 export table (upstream `DEV9_ENABLE_AIF` build).
#[cfg(feature = "aif")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_aifdev9\n",
    "_exp_aifdev9:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"aifdev9\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word aifIsDetected\n",
    ".word aifIntrEnable\n",
    ".word aifIntrDisable\n",
    ".word aifRegisterIntrCb\n",
    ".word aifRegisterShutdownCb\n",
    ".word aifRTCReadData\n",
    ".word aifRTCWriteData\n",
    ".word 0\n",
);

// modem v1.1 export table (provider for spduart/PPP stacks; the
// ps2sdk tree does not ship this table — BIOS dev9 registers it).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_modem\n",
    "_exp_modem:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"modem\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceModemRegisterDevice\n",
    ".word sceModemUnregisterDevice\n",
    ".word 0\n",
);
