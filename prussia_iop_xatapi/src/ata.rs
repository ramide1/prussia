//! ATA core (`xatapi.c`): command execution, busy waits, resets,
//! device probe/identify and transfer-mode setup.

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::{WEF_AND, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{
    CancelAlarm, DelayThread, SetAlarm, USec2SysClock, SysClock, WaitEventFlag,
};

use crate::speed::{
    ata_multiword_dma_mode, ata_pio_mode, ata_ultra_dma_mode, speedIntrEnable, speedLEDCtl,
    AtaAlarmrHandle, IopEventInfo,
};
use crate::state::st;
use crate::expbay_get_has_power;

/// `ata_wait_busy1_busy` (`xatapi.c`).
pub(crate) fn ata_wait_busy1_busy() -> i32 {
    let mut i: u32 = 0;

    while i < 0x50 {
        if (srd!(r_spd_ata_control) & 0x80) == 0 {
            return 0;
        }
        if unsafe { expbay_get_has_power() } as u16 == 0 {
            vkprint!(1, "DEV5 ATA: error: wait busy, power off.\n");
            return -551;
        }
        if st().g_is_wait_busy != 0 {
            vkprint!(1, "DEV5 ATA: error: wait busy, tray eject.\n");
            return -550;
        }
        match i / 0xA {
            0 => {}
            1 => {
                unsafe { DelayThread(100) };
            }
            2 => {
                unsafe { DelayThread(1000) };
            }
            3 => {
                unsafe { DelayThread(10000) };
            }
            4 => {
                unsafe { DelayThread(100000) };
            }
            _ => {
                unsafe { DelayThread(1000000) };
            }
        }
        i += 1;
    }
    vkprint!(1, "DEV5 ATA: error: wait busy, timedout.\n");
    -502
}

/// `ata_wait_busy2_busy` (`xatapi.c`).
fn ata_wait_busy2_busy() -> i32 {
    let mut i: u32 = 0;

    while i < 55 {
        if (srd!(r_spd_ata_control) & 0x80) == 0 {
            return 0;
        }
        if unsafe { expbay_get_has_power() } as u16 == 0 {
            vkprint!(1, "DEV5 ATA: error: wait busy, power off.\n");
            return -551;
        }
        if st().g_is_wait_busy != 0 {
            vkprint!(1, "DEV5 ATA: error: wait busy, tray eject.\n");
            return -550;
        }
        match i / 0xA {
            0 => {}
            1 => {
                unsafe { DelayThread(100) };
            }
            2 => {
                unsafe { DelayThread(1000) };
            }
            3 => {
                unsafe { DelayThread(10000) };
            }
            4 => {
                unsafe { DelayThread(100000) };
            }
            _ => {
                unsafe { DelayThread(1000000) };
            }
        }
        i += 1;
    }
    vkprint!(1, "DEV5 ATA: error: wait busy, timedout.\n");
    -502
}

/// `ata_wait_bus_busy_busbusy` (`xatapi.c`).
fn ata_wait_bus_busy_busbusy() -> i32 {
    let mut i: u32 = 0;

    while i < 80 {
        if (srd!(r_spd_ata_control) & 0x88) == 0 {
            return 0;
        }
        if unsafe { expbay_get_has_power() } as u16 == 0 {
            vkprint!(1, "DEV5 ATA: error: wait busy, power off.\n");
            return -551;
        }
        if st().g_is_wait_busy != 0 {
            vkprint!(1, "DEV5 ATA: error: wait busbusy, tray eject.\n");
            return -550;
        }
        match i / 0xA {
            0 => {}
            1 => {
                unsafe { DelayThread(100) };
            }
            2 => {
                unsafe { DelayThread(1000) };
            }
            3 => {
                unsafe { DelayThread(10000) };
            }
            4 => {
                unsafe { DelayThread(100000) };
            }
            _ => {
                unsafe { DelayThread(1000000) };
            }
        }
        i += 1;
    }
    vkprint!(1, "DEV5 ATA: error: wait busbusy, timedout.\n");
    -502
}

/// `ata_device_select` (`xatapi.c`).
fn ata_device_select(device: i32) -> i32 {
    let result = ata_wait_bus_busy_busbusy();

    if result < 0 {
        return result;
    }
    if (((srd!(r_spd_ata_select) >> 4) & 1) as i32) == device {
        return 0;
    }
    swr!(r_spd_ata_select, (if device != 0 { 1 } else { 0 }) << 4);
    ata_wait_bus_busy_busbusy()
}

/// `sceAtaExecCmd` (`xatapi.c`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn sceAtaExecCmd(
    buf: *mut c_void,
    blkcount: u32,
    feature: u16,
    nsector: u16,
    sector: u16,
    lcyl: u16,
    hcyl: u16,
    select: u16,
    command: u16,
    unk10: u32,
) -> i32 {
    let mut using_timeout: i32;
    let mut sysclk = SysClock::default();

    unsafe { prussia_iop_kernel::imports::ClearEventFlag(st().g_atapi_event_flag, 0) };
    st().g_is_wait_busy = 0;
    if st().atad_devinfo[if (select & 0x10) != 0 { 1 } else { 0 }].exists == 0 {
        return -505;
    }
    let result = ata_device_select(((select >> 4) & 1) as i32);

    if result != 0 {
        return result;
    }
    if command == 142 || command == 176 {
        vkprint!(1, "Not support Ata CMD\n");
        return -503;
    }
    st().atad_cmd_state.typ = unk10 as i32;
    if unk10 == 0 {
        return -506;
    }
    st().atad_cmd_state.buf = buf as *mut u8;
    st().atad_cmd_state.blkcount = blkcount;
    if (srd!(r_spd_ata_control) & 0x40) == 0
        && ((command < 0x90 && command != 8) || (command >= 0xA2 || command < 0xA0))
    {
        vkprint!(1, "DEV5 ATA: error: device not ready\n");
        return -501;
    }
    match st().atad_cmd_state.typ {
        1 | 8 => {
            using_timeout = 1;
        }
        4 => {
            st().atad_cmd_state.dir = if command != 0xC8 { 1 } else { 0 };
            using_timeout = 1;
        }
        5 | 6 => {
            using_timeout = 1;
            st().atad_cmd_state.dir = if st().atad_cmd_state.typ != 5 { 1 } else { 0 };
        }
        _ => {
            using_timeout = 0;
        }
    }
    if st().atad_cmd_state.typ != 9 {
        if using_timeout != 0 {
            unsafe {
                USec2SysClock(
                    if command != 142 || feature != 244 {
                        155000000
                    } else {
                        180000000
                    },
                    &mut sysclk,
                )
            };
            let result = unsafe { SetAlarm(&sysclk, AtaAlarmrHandle, core::ptr::null_mut()) };

            if result < 0 {
                return result;
            }
        }
        if st().atad_cmd_state.typ == 1 {
            speedIntrEnable(1);
        }
        swr!(r_spd_ata_control, ((using_timeout == 0) as u16) << 1);
    }
    swr!(r_spd_ata_error, feature);
    swr!(r_spd_ata_nsector, nsector);
    swr!(r_spd_ata_sector, sector);
    swr!(r_spd_ata_lcyl, lcyl);
    swr!(r_spd_ata_hcyl, hcyl);
    swr!(r_spd_ata_select, select | 0x40);
    swr!(r_spd_ata_status, command);
    speedLEDCtl(1);
    0
}

/// `xatapi_5_sceAtaExecCmd` (`xatapi.c`).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn xatapi_5_sceAtaExecCmd(
    buf: *mut c_void,
    blkcount: u32,
    feature: u16,
    nsector: u16,
    sector: u16,
    lcyl: u16,
    hcyl: u16,
    select: u16,
    command: u16,
    unk10: u32,
) -> i32 {
    let mut efbits: u32 = 0;

    unsafe { WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
    let retres = sceAtaExecCmd(
        buf, blkcount, feature, nsector, sector, lcyl, hcyl, select, command, unk10,
    );
    if retres != 0 {
        unsafe { prussia_iop_kernel::imports::SetEventFlag(st().g_acmd_evfid, 1) };
    }
    retres
}

/// `ata_pio_transfer` (`xatapi.c`).
unsafe fn ata_pio_transfer(cmd_state: *mut crate::state::AtaCmdState) -> i32 {
    let status = srd!(r_spd_ata_status) as u8 as i32;

    if (status & 1) != 0 {
        vkprint!(
            1,
            "DEV5 ATA: error: ATA PIO iocmd err {:02x}, {:02x}\n",
            status,
            crate::speed::sceAtaGetError()
        );
        return -503;
    } else if (status & 8) != 0 {
        match (*cmd_state).typ {
            2 => {
                let buf16 = (*cmd_state).buf as *mut u16;

                for i in 0..256 {
                    *buf16.add(i) = srd!(r_spd_ata_data);
                }
                (*cmd_state).buf = (*cmd_state).buf.add(512);
            }
            3 => {
                let buf16 = (*cmd_state).buf as *const u16;

                for i in 0..256 {
                    swr!(r_spd_ata_data, *buf16.add(i));
                }
                (*cmd_state).buf = (*cmd_state).buf.add(512);
            }
            11 => {
                let buf16 = (*cmd_state).buf as *const u16;

                for i in 0..256 {
                    swr!(r_spd_ata_data, *buf16.add(i));
                }
                (*cmd_state).buf = (*cmd_state).buf.add(512);
                for i in 0..4 {
                    swr!(r_spd_ata_data, *(*cmd_state).buf.add(512 + i) as u16);
                }
                (*cmd_state).buf = (*cmd_state).buf.add(4);
            }
            _ => {}
        }
    } else {
        return -504;
    }
    0
}

/// `sceAtaWaitResult` (`xatapi.c`).
unsafe fn sceAtaWaitResult() -> i32 {
    let mut res: i32 = 0;
    let mut suc: i32 = 0;
    let mut efbits: u32 = 0;

    match st().atad_cmd_state.typ {
        1 | 8 => {
            WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
            if (efbits & 1) != 0 {
                res = -502;
                vkprint!(
                    1,
                    "DEV5 ATA: error: ata timedout while non data command\n"
                );
            }
            if (efbits & 4) != 0 {
                res = -550;
                vkprint!(1, "DEV5 ATA: error: DmaRun, Media Eject\n");
            }
            suc = 1;
        }
        4 | 5 | 6 => {
            res = crate::atapi::atapi_transfer_wrapper(
                st().atad_cmd_state.buf as *mut u8,
                st().atad_cmd_state.blkcount,
                st().atad_cmd_state.dir,
            );
            if res != 0 {
                // break
            } else {
                let mut intr_stat_msk: u16 = 0;
                let mut i = 0;
                while i < 100 && intr_stat_msk == 0 {
                    intr_stat_msk = srd!(r_spd_intr_stat) & 1;
                    i += 1;
                }
                if intr_stat_msk == 0 {
                    speedIntrEnable(1);
                    WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
                    if (efbits & 1) != 0 {
                        vkprint!(
                            1,
                            "DEV5 ATA: error: ata timedout, buffer stat {:04x}\n",
                            srd!(r_spd_dbuf_stat)
                        );
                        vkprint!(
                            1,
                            "DEV5 ATA: error: istat {:x}, ienable {:x}\n",
                            srd!(r_spd_intr_stat),
                            srd!(r_spd_intr_mask)
                        );
                        res = -502;
                    }
                    if (efbits & 4) != 0 {
                        vkprint!(
                            1,
                            "DEV5 ATA: error: ata eject, buffer stat {:04x}\n",
                            srd!(r_spd_dbuf_stat)
                        );
                        vkprint!(
                            1,
                            "DEV5 ATA: error: istat {:x}, ienable {:x}\n",
                            srd!(r_spd_intr_stat),
                            srd!(r_spd_intr_mask)
                        );
                        res = -550;
                    }
                }
                suc = 1;
            }
        }
        _ => loop {
            res = ata_wait_busy1_busy();
            if res < 0 {
                break;
            }
            st().atad_cmd_state.blkcount = st().atad_cmd_state.blkcount.wrapping_sub(1);
            if st().atad_cmd_state.blkcount == 0xFFFFFFFF {
                suc = 1;
                break;
            }
            res = ata_pio_transfer(core::ptr::addr_of_mut!(st().atad_cmd_state));
            if res < 0 {
                break;
            }
        },
    }
    if suc != 0 && res == 0 {
        let mut status_tmp = srd!(r_spd_ata_status) as u8 as i32;

        if (status_tmp & 0x80) != 0 {
            res = ata_wait_busy1_busy();
            status_tmp = srd!(r_spd_ata_status) as u8 as i32;
        }
        if (status_tmp & 1) != 0 {
            let error = crate::speed::sceAtaGetError() as u8 as i32;

            vkprint!(
                1,
                "DEV5 ATA: error: cmd err {:02x}, {:02x}\n",
                status_tmp,
                error
            );
            res = if (error & 0x80) != 0 { -510 } else { -503 };
        }
    }
    unsafe { CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut()) };
    speedLEDCtl(0);
    if res != 0 {
        vkprint!(1, "DEV5 ATA: error: ATA failed, {}\n", res);
    }
    res
}

/// `xatapi_6_sceAtaWaitResult` (`xatapi.c`).
#[no_mangle]
pub unsafe extern "C" fn xatapi_6_sceAtaWaitResult() -> i32 {
    let mut efinfo: IopEventInfo = core::mem::zeroed();

    if crate::speed::vReferEventFlagStatus(st().g_acmd_evfid, &mut efinfo) != 0
        || (efinfo.currBits & 1) != 0
    {
        vkprint!(1, "sceCdAtapiWaitResult Call Error\n");
        return -511;
    }
    let restmp = sceAtaWaitResult();

    prussia_iop_kernel::imports::SetEventFlag(st().g_acmd_evfid, 1);
    restmp
}

/// `ata_bus_reset_inner` (`xatapi.c`).
unsafe fn ata_bus_reset_inner() {
    swr!(r_spd_if_ctrl, 128);
    DelayThread(100);
    swr!(r_spd_if_ctrl, 0);
    swr!(r_spd_if_ctrl, 72);
    DelayThread(3000);
    vkprint!(1, "hard reset\n");
}

/// `ata_bus_reset` (`xatapi.c`).
unsafe fn ata_bus_reset() -> i32 {
    if (srd!(r_spd_if_ctrl) & 0x40) == 0 {
        ata_bus_reset_inner();
    }
    ata_wait_busy2_busy()
}

/// `xatapi_4_sceAtaSoftReset` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_4_sceAtaSoftReset() -> i32 {
    if (srd!(r_spd_ata_control) & 0x80) != 0 {
        return -501;
    }
    swr!(r_spd_ata_control, 6);
    unsafe { DelayThread(100) };
    swr!(r_spd_ata_control, 2);
    unsafe { DelayThread(3000) };
    vkprint!(1, "soft reset\n");
    ata_wait_busy1_busy()
}

/// `sceAtaFlushCache` (`xatapi.c`, kept under `UNUSED_FUNC` upstream).
fn sceAtaFlushCache(device: i32) -> i32 {
    let result = xatapi_5_sceAtaExecCmd(
        core::ptr::null_mut(),
        1,
        0,
        0,
        0,
        0,
        0,
        (device << 4) as u16,
        0xE7,
        1,
    );

    if result != 0 {
        result
    } else {
        unsafe { xatapi_6_sceAtaWaitResult() }
    }
}

/// `ata_device_identify` (`xatapi.c`).
fn ata_device_identify(device: i32, info: *mut c_void) -> i32 {
    let result = xatapi_5_sceAtaExecCmd(info, 1, 0, 0, 0, 0, 0, (device << 4) as u16, 0xEC, 2);

    if result != 0 {
        result
    } else {
        unsafe { xatapi_6_sceAtaWaitResult() }
    }
}

/// `ata_device_pkt_identify` (`xatapi.c`).
fn ata_device_pkt_identify(device: i32, info: *mut c_void) -> i32 {
    let result = xatapi_5_sceAtaExecCmd(info, 1, 0, 0, 0, 0, 0, (device << 4) as u16, 0xA1, 2);

    if result != 0 {
        result
    } else {
        unsafe { xatapi_6_sceAtaWaitResult() }
    }
}

/// `atapi_device_set_transfer_mode` (`xatapi.c`).
fn atapi_device_set_transfer_mode(device: i32, typ: i32, mode: i32) -> i32 {
    let result = xatapi_5_sceAtaExecCmd(
        core::ptr::null_mut(),
        1,
        3,
        (mode | typ) as u8 as u16,
        0,
        0,
        0,
        (device << 4) as u16,
        0xEF,
        1,
    );

    if result != 0 {
        return result;
    }
    let result = unsafe { xatapi_6_sceAtaWaitResult() };

    if result != 0 {
        return result;
    }
    match typ {
        8 => ata_pio_mode(mode),
        0x20 => ata_multiword_dma_mode(mode),
        0x40 => ata_ultra_dma_mode(mode),
        _ => {}
    }
    0
}

/// `ata_device_set_transfer_mode` (`xatapi.c`).
fn ata_device_set_transfer_mode(device: i32, typ: i32, mode: i32) -> i32 {
    let result = sceAtaExecCmd(
        core::ptr::null_mut(),
        1,
        3,
        (mode | typ) as u8 as u16,
        0,
        0,
        0,
        (device << 4) as u16,
        0xEF,
        1,
    );

    if result != 0 {
        return result;
    }
    let result = unsafe { sceAtaWaitResult() };

    if result != 0 {
        return result;
    }
    match typ {
        8 => ata_pio_mode(mode),
        32 => ata_multiword_dma_mode(mode),
        64 => ata_ultra_dma_mode(mode),
        _ => {}
    }
    0
}

/// `ata_device_probe` (`xatapi.c`).
fn ata_device_probe(devinfo: *mut crate::state::AtaDevinfo) {
    unsafe {
        (*devinfo).exists = 0;
        (*devinfo).has_packet = 2;
    }
    if (srd!(r_spd_ata_control) & 0x88) != 0 {
        vkprint!(1, "FindDev ATA_BUSY\n");
        return;
    }
    let r_spd_ata_lcyl = srd!(r_spd_ata_lcyl) as u8;
    let r_spd_ata_hcyl = srd!(r_spd_ata_hcyl) as u8;

    if srd!(r_spd_ata_nsector) != 1 || srd!(r_spd_ata_sector) != 1 {
        vkprint!(1, "FindDev ATA_NOT_CONNECT\n");
        return;
    }
    unsafe { (*devinfo).exists = 1 };
    if r_spd_ata_lcyl == 0 && r_spd_ata_hcyl == 0 {
        unsafe { (*devinfo).has_packet = 0 };
    }
    if r_spd_ata_lcyl == 20 && r_spd_ata_hcyl == 235 {
        unsafe { (*devinfo).has_packet = 1 };
    }
    swr!(r_spd_ata_lcyl, 85);
    swr!(r_spd_ata_hcyl, 170);
    if (srd!(r_spd_ata_lcyl) & 0xFF) != 85 || (srd!(r_spd_ata_hcyl) & 0xFF) != 170 {
        unsafe { (*devinfo).exists = 0 };
    }
}

/// `atapi_device_set_transfer_mode_outer` (`xatapi.c`).
pub(crate) fn atapi_device_set_transfer_mode_outer(device: i32) {
    if st().g_dma_mode_value != 0 {
        vkprint!(0, "UDMA_mode Mode{}\n", 2);
        while atapi_device_set_transfer_mode(device, 64, st().g_dma_speed_value as u8 as i32) < 0
        {
            unsafe { DelayThread(2000000) };
        }
    } else {
        vkprint!(0, "MDMA_mode Mode{}\n", 2);
        while atapi_device_set_transfer_mode(device, 32, st().g_dma_speed_value as u8 as i32) < 0
        {
            unsafe { DelayThread(2000000) };
        }
    }
}

/// `ata_device_set_transfer_mode_outer` (`xatapi.c`).
pub(crate) fn ata_device_set_transfer_mode_outer(device: i32) {
    if st().g_dma_mode_value != 0 {
        vkprint!(0, "UDMA_mode Mode{}\n", 2);
        let mut i = 0;
        while i < 3
            && ata_device_set_transfer_mode(device, 64, st().g_dma_speed_value as u8 as i32) != 0
        {
            unsafe { DelayThread(2000000) };
            i += 1;
        }
    } else {
        vkprint!(0, "MDMA_mode Mode{}\n", 2);
        let mut i = 0;
        while i < 3
            && ata_device_set_transfer_mode(device, 32, st().g_dma_speed_value as u8 as i32) != 0
        {
            unsafe { DelayThread(2000000) };
            i += 1;
        }
    }
}

/// `ata_init_devices` (`xatapi.c`).
unsafe fn ata_init_devices(devinfo: *mut crate::state::AtaDevinfo) {
    if xatapi_4_sceAtaSoftReset() != 0 {
        return;
    }
    ata_device_probe(devinfo);
    if (*devinfo).exists == 0 {
        vkprint!(1, "DEV5 ATA: error: there is no device0\n");
        (*(devinfo.add(1))).exists = 0;
        return;
    }
    if ata_device_select(1) != 0 {
        return;
    }
    if (srd!(r_spd_ata_control) & 0xFF) != 0 {
        ata_device_probe(devinfo.add(1));
    } else {
        (*(devinfo.add(1))).exists = 0;
    }
    ata_pio_mode(0);
    st().g_is_in_read_info = 0;
    let mut i = 0;
    while i < 2 {
        if (*(devinfo.add(i as usize))).exists == 0 {
            i += 1;
            continue;
        }
        if (*(devinfo.add(i as usize))).has_packet == 0 {
            (*(devinfo.add(i as usize))).exists =
                (ata_device_identify(i, st().ata_param.as_mut_ptr() as *mut c_void) == 0) as i32;
        }
        if (*(devinfo.add(i as usize))).has_packet == 1 {
            (*(devinfo.add(i as usize))).exists =
                (ata_device_pkt_identify(i, st().ata_param.as_mut_ptr() as *mut c_void) == 0)
                    as i32;
        }
        vkprint!(
            1,
            "device{} connected, kind {}.\n",
            i,
            (*(devinfo.add(i as usize))).has_packet
        );
        if (*(devinfo.add(i as usize))).exists == 0
            || (*(devinfo.add(i as usize))).has_packet != 1
        {
            i += 1;
            continue;
        }
        crate::do_hex_dump(
            st().ata_param.as_mut_ptr() as *mut c_void,
            core::mem::size_of_val(&st().ata_param) as i32,
        );
        (*(devinfo.add(i as usize))).lba48 = (crate::atapi::do_atapi_cmd_inquiry_12h(i as i16) == 0) as u32;
        if (*(devinfo.add(i as usize))).lba48 != 0 {
            st().g_is_in_read_info = 1;
            vkprint!(0, "Atapi Program Aria Brokun.\n");
            i += 1;
            continue;
        }
        atapi_device_set_transfer_mode_outer(i);
        i += 1;
    }
}

/// `sceAtapiInit` (`xatapi.c`).
pub(crate) unsafe fn sceAtapiInit(_device: i32) {
    if st().g_ata_devinfo_init != 0 {
        return;
    }
    st().g_ata_devinfo_init = 1;
    loop {
        let resetval = loop {
            let r = ata_bus_reset();

            if r != -550 {
                break r;
            }
            st().g_is_wait_busy = 0;
        };

        if resetval == 0 {
            break;
        }
        swr!(r_spd_if_ctrl, 0);
    }
    ata_init_devices(st().atad_devinfo.as_mut_ptr());
}

/// `sceAtInterInit` (`xatapi.c`).
pub(crate) unsafe fn sceAtInterInit() {
    let mut sc_tmp: i32 = 0;

    crate::speed::speedRegisterIntrCb(1, crate::speed::ata_intr_cb as *const () as *mut c_void);
    crate::speed::speedRegisterIntrCb(0, crate::speed::ata_intr_cb as *const () as *mut c_void);
    crate::speed::speedRegisterPreDmaCb(0, crate::speed::ata_pre_dma_cb as *const () as *mut c_void);
    crate::speed::speedRegisterPostDmaCb(0, crate::speed::ata_post_dma_cb as *const () as *mut c_void);
    if prussia_iop_rt::imports::sceCdSC(0xFFFFFFDCu32 as i32, &mut sc_tmp) != 0 {
        crate::speed::speedIntrEnable(256);
    }
}

