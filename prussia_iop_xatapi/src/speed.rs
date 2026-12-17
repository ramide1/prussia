//! SPEED / FPGA support (`xatapi.c`): register access, interrupt
//! dispatch, DMA transfer helpers and transfer timing modes.

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::{WEF_AND, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{
    iReferEventFlagStatus, iSetEventFlag, CpuResumeIntr, CpuSuspendIntr, CreateSema, DelayThread,
    QueryIntrContext, ReferEventFlagStatus, SetEventFlag, SignalSema, WaitEventFlag, WaitSema,
};
use prussia_iop_rt::imports::{
    dmac_ch_get_bcr, dmac_ch_get_chcr, dmac_ch_get_madr, dmac_ch_set_bcr, dmac_ch_set_chcr,
    dmac_ch_set_madr,
};

use crate::state::st;
use crate::expbay_get_has_power;

/// `iop_event_info_t` (`thevent.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopEventInfo {
    pub attr: u32,
    pub option: u32,
    pub initBits: u32,
    pub currBits: u32,
    pub numThreads: i32,
    pub reserved1: i32,
    pub reserved2: i32,
}

/// `iop_sema_t` (`thsemap.h`).
#[repr(C)]
struct IopSema {
    attr: i32,
    initial: i32,
    max: i32,
    option: i32,
}

/// `IOP_DMAC_CDVD` (`dmacman.h`).
const IOP_DMAC_CDVD: u32 = 3;
/// `SA_THPRI` (`thsemap.h`).
const SA_THPRI: i32 = 0x0200;

/// `speedRegisterIntrCb` (`xatapi.c`).
pub(crate) fn speedRegisterIntrCb(intr: i32, cb: *mut c_void) {
    st().g_dev5_intr_cbs[intr as usize] =
        if cb.is_null() { None } else { Some(unsafe { core::mem::transmute(cb) }) };
}

/// `speedRegisterPreDmaCb` (`xatapi.c`).
pub(crate) fn speedRegisterPreDmaCb(ctrl: i32, cb: *mut c_void) {
    st().g_dev5_predma_cbs[ctrl as usize] =
        if cb.is_null() { None } else { Some(unsafe { core::mem::transmute(cb) }) };
}

/// `speedRegisterPostDmaCb` (`xatapi.c`).
pub(crate) fn speedRegisterPostDmaCb(ctrl: i32, cb: *mut c_void) {
    st().g_dev5_postdma_cbs[ctrl as usize] =
        if cb.is_null() { None } else { Some(unsafe { core::mem::transmute(cb) }) };
}

/// `AtaEjectIntrHandle` (`xatapi.c`).
fn AtaEjectIntrHandle() {
    vkprint!(1, "call AtaEjectIntrHandle\n");
    st().g_is_wait_busy = 1;
    unsafe { iSetEventFlag(st().g_atapi_event_flag, 4) };
}

/// `speed_intr_dispatch` (`xatapi.c`).
fn speed_intr_dispatch(flag: i32) -> i32 {
    if flag == 1 {
        AtaEjectIntrHandle();
        return 0;
    }
    if (srd!(r_spd_intr_stat) & 0x3EFC) != 0 {
        vkprint!(
            0,
            "SL3 register access failed({:x}:{:x}) !!\n",
            srd!(r_spd_intr_stat),
            srd!(r_spd_intr_mask)
        );
        return 0;
    }
    let mut i = 0;
    while i < 3 && (srd!(r_spd_intr_stat) & srd!(r_spd_intr_mask)) != 0 {
        let mut j = 0;
        while j < 16 {
            if let Some(cb) = st().g_dev5_intr_cbs[j] {
                if ((((srd!(r_spd_intr_stat) & srd!(r_spd_intr_mask)) as u16) as i32 >> j) & 1)
                    != 0
                {
                    cb(flag);
                }
            }
            j += 1;
        }
        i += 1;
    }
    0
}

/// `speedIntrEnable` (`xatapi.c`).
pub(crate) fn speedIntrEnable(mask: i16) {
    let mut state: i32 = 0;

    unsafe { CpuSuspendIntr(&mut state) };
    let v = srd!(r_spd_intr_mask) & !(mask as u16);

    swr!(r_spd_intr_mask, v);
    let v = srd!(r_spd_intr_mask) | (mask as u16);

    swr!(r_spd_intr_mask, v);
    unsafe { CpuResumeIntr(state) };
}

/// `speedIntrDisable` (`xatapi.c`).
pub(crate) fn speedIntrDisable(mask: i16) {
    let mut state: i32 = 0;

    unsafe { CpuSuspendIntr(&mut state) };
    let v = srd!(r_spd_intr_mask) & !(mask as u16);

    swr!(r_spd_intr_mask, v);
    unsafe { CpuResumeIntr(state) };
}

/// `SpdDmaTransfer` (`xatapi.c`).
pub(crate) fn SpdDmaTransfer(device: u32, buf: *mut c_void, bcr_in: u32, dir: i32) -> i32 {
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, 0) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    if device >= 2
        && (st().g_dev5_predma_cbs[device as usize].is_none()
            || st().g_dev5_postdma_cbs[device as usize].is_none())
    {
        return -1;
    }
    vkprint!(1, "Wait Intr\n");
    let result = unsafe { WaitSema(st().g_dma_lock_sema) };

    if result < 0 {
        return result;
    }
    let dma_ctrl = if srd!(r_spd_rev_1) >= 0x11 {
        ((device & 1) | 6) as u16
    } else {
        ((device & 3) | 4) as u16
    };

    swr!(r_spd_dma_ctrl, dma_ctrl);
    if let Some(cb) = st().g_dev5_predma_cbs[device as usize] {
        cb(bcr_in, dir);
    }
    vkprint!(1, "DMA Ch3 Set.\n");
    vkprint!(1, "Set MADR3:{:08x} Set BCR3:{:08x}\n", buf as u32, bcr_in);
    unsafe { dmac_ch_set_madr(IOP_DMAC_CDVD, buf as u32) };
    unsafe { dmac_ch_set_bcr(IOP_DMAC_CDVD, bcr_in) };
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, (dir | 0x41000200) as u32) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    vkprint!(
        1,
        "CHCR3:{:08x} MADR3:{:08x} BCR3:{:08x}\n",
        unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_bcr(IOP_DMAC_CDVD) }
    );
    while (unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) } & 0x1000000) != 0 {}
    vkprint!(1, "MADR3= {:08x}\n", unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) });
    if let Some(cb) = st().g_dev5_postdma_cbs[device as usize] {
        cb(bcr_in, dir);
    }
    vkprint!(1, "SpdDmaTransfer End.\n");
    unsafe { SignalSema(st().g_dma_lock_sema) };
    0
}

/// `SpdDmaTransfer_extrans_1` (`xatapi.c`).
pub(crate) fn SpdDmaTransfer_extrans_1(device: u32, buf: *mut c_void, bcr_in: u32, dir: i32) -> i32 {
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, 0) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    if device >= 2
        && (st().g_dev5_predma_cbs[device as usize].is_none()
            || st().g_dev5_postdma_cbs[device as usize].is_none())
    {
        return -1;
    }
    vkprint!(1, "Wait Intr\n");
    let result = unsafe { WaitSema(st().g_dma_lock_sema) };

    if result < 0 {
        return result;
    }
    let dma_ctrl = if srd!(r_spd_rev_1) >= 0x11 {
        ((device & 1) | 6) as u16
    } else {
        ((device & 3) | 4) as u16
    };

    swr!(r_spd_dma_ctrl, dma_ctrl);
    if let Some(cb) = st().g_dev5_predma_cbs[device as usize] {
        cb(bcr_in, dir);
    }
    speedIntrDisable(256);
    FpgaLayer1On();
    FpgaXfrenOn();
    vkprint!(1, "DMA Ch3 Set.\n");
    vkprint!(1, "Set MADR3:{:08x} Set BCR3:{:08x}\n", buf as u32, bcr_in);
    unsafe { dmac_ch_set_madr(IOP_DMAC_CDVD, buf as u32) };
    unsafe { dmac_ch_set_bcr(IOP_DMAC_CDVD, bcr_in) };
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, (dir | 0x41000200) as u32) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    vkprint!(
        1,
        "CHCR3:{:08x} MADR3:{:08x} BCR3:{:08x}\n",
        unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_bcr(IOP_DMAC_CDVD) }
    );
    while (unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) } & 0x1000000) != 0 {}
    vkprint!(1, "MADR3= {:08x}\n", unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) });
    FpgaCheckWriteBuffer();
    FpgaXfrenOff();
    FpgaLayer1Off();
    speedIntrEnable(256);
    if let Some(cb) = st().g_dev5_postdma_cbs[device as usize] {
        cb(bcr_in, dir);
    }
    vkprint!(1, "SpdDmaTransfer_extrans End.\n");
    unsafe { SignalSema(st().g_dma_lock_sema) };
    0
}

/// `SpdDmaTransfer_extrans_2` (`xatapi.c`).
pub(crate) fn SpdDmaTransfer_extrans_2(device: u32, buf: *mut c_void, bcr_in: u32, dir: i32) -> i32 {
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, 0) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    if device >= 2
        && (st().g_dev5_predma_cbs[device as usize].is_none()
            || st().g_dev5_postdma_cbs[device as usize].is_none())
    {
        return -1;
    }
    vkprint!(1, "Wait Intr\n");
    let result = unsafe { WaitSema(st().g_dma_lock_sema) };

    if result < 0 {
        return result;
    }
    vkprint!(1, "DMA Ch3 Set.\n");
    vkprint!(1, "Set MADR3:{:08x} Set BCR3:{:08x}\n", buf as u32, bcr_in);
    unsafe { dmac_ch_set_madr(IOP_DMAC_CDVD, buf as u32) };
    unsafe { dmac_ch_set_bcr(IOP_DMAC_CDVD, bcr_in) };
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, (dir | 0x41000200) as u32) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    vkprint!(
        1,
        "CHCR3:{:08x} MADR3:{:08x} BCR3:{:08x}\n",
        unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_bcr(IOP_DMAC_CDVD) }
    );
    while (unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) } & 0x1000000) != 0 {}
    vkprint!(1, "MADR3= {:08x}\n", unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) });
    vkprint!(1, "SpdDmaTransfer_extrans End.\n");
    unsafe { SignalSema(st().g_dma_lock_sema) };
    0
}

/// `SpdDmaTransfer_extrans_3` (`xatapi.c`).
pub(crate) fn SpdDmaTransfer_extrans_3(device: u32, buf: *mut c_void, bcr_in: u32, dir: i32) -> i32 {
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, 0) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    if device >= 2
        && (st().g_dev5_predma_cbs[device as usize].is_none()
            || st().g_dev5_postdma_cbs[device as usize].is_none())
    {
        return -1;
    }
    vkprint!(1, "Wait Intr\n");
    let result = unsafe { WaitSema(st().g_dma_lock_sema) };

    if result < 0 {
        return result;
    }
    FpgaLayer1On();
    FpgaXfrenOn();
    vkprint!(1, "DMA Ch3 Set.\n");
    vkprint!(1, "Set MADR3:{:08x} Set BCR3:{:08x}\n", buf as u32, bcr_in);
    unsafe { dmac_ch_set_madr(IOP_DMAC_CDVD, buf as u32) };
    unsafe { dmac_ch_set_bcr(IOP_DMAC_CDVD, bcr_in) };
    unsafe { dmac_ch_set_chcr(IOP_DMAC_CDVD, (dir | 0x41000200) as u32) };
    unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) };
    vkprint!(
        1,
        "CHCR3:{:08x} MADR3:{:08x} BCR3:{:08x}\n",
        unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) },
        unsafe { dmac_ch_get_bcr(IOP_DMAC_CDVD) }
    );
    while (unsafe { dmac_ch_get_chcr(IOP_DMAC_CDVD) } & 0x1000000) != 0 {}
    vkprint!(1, "MADR3= {:08x}\n", unsafe { dmac_ch_get_madr(IOP_DMAC_CDVD) });
    FpgaCheckWriteBuffer2();
    FpgaXfrenOff();
    FpgaLayer1Off();
    vkprint!(1, "SpdDmaTransfer_extrans End.\n");
    unsafe { SignalSema(st().g_dma_lock_sema) };
    0
}

/// `speedLEDCtl` (`xatapi.c`).
pub(crate) fn speedLEDCtl(ctl: i32) {
    swr!(r_spd_pio_data, if ctl == 0 { 1 } else { 0 });
}

/// `speed_init` (`xatapi.c`).
pub(crate) fn speed_init() {
    let semaparam = IopSema {
        attr: SA_THPRI,
        initial: 1,
        max: 1,
        option: 0,
    };

    st().g_dma_lock_sema =
        unsafe { CreateSema(&semaparam as *const IopSema as *const c_void) };
    if st().g_dma_lock_sema <= 0 {
        return;
    }
    speedIntrDisable(0xFFFFu16 as i16);
    crate::speedRegisterIntrDispatchCb(speed_intr_dispatch as *const () as *mut c_void);
    let mut i = 0;
    while i < st().g_dev5_intr_cbs.len() {
        st().g_dev5_intr_cbs[i] = None;
        i += 1;
    }
    let mut i = 0;
    while i < st().g_dev5_predma_cbs.len() {
        st().g_dev5_predma_cbs[i] = None;
        i += 1;
    }
    let mut i = 0;
    while i < st().g_dev5_postdma_cbs.len() {
        st().g_dev5_postdma_cbs[i] = None;
        i += 1;
    }
    speedLEDCtl(0);
}

/// `speed_device_init` (`xatapi.c`).
pub(crate) fn speed_device_init() {
    let revtypes: [&str; 4] = ["unknown", "TS", "ES1", "ES2"];
    let rev = srd!(r_spd_rev_1);
    let idx = match rev {
        9 => 1,
        16 => 2,
        17 => 3,
        _ => 0,
    };

    if idx != 0 {
        vkprint!(1, "Speed chip: {}\n", revtypes[idx]);
    } else {
        vkprint!(1, "Speed chip: Rev {:x}\n", rev);
    }
    vkprint!(
        1,
        "Speed version(rev3.rev8) = {:04x}.{:04x}\n",
        srd!(r_spd_rev_3),
        srd!(r_spd_rev_8)
    );
}

/// `ata_pre_dma_cb` (`xatapi.c`).
pub(crate) fn ata_pre_dma_cb() {
    vkprint!(
        1,
        "ata_pre_dma_handler:old {:x}\n",
        srd!(r_spd_xfr_ctrl)
    );
    let v = srd!(r_spd_xfr_ctrl) | 0x80;

    swr!(r_spd_xfr_ctrl, v);
    vkprint!(
        1,
        "ata_pre_dma_handler:new {:x}\n",
        srd!(r_spd_xfr_ctrl)
    );
}

/// `ata_post_dma_cb` (`xatapi.c`).
pub(crate) fn ata_post_dma_cb() {
    vkprint!(
        1,
        "ata_post_dma_handler:old {:x}\n",
        srd!(r_spd_xfr_ctrl)
    );
    let v = srd!(r_spd_xfr_ctrl) & !0x80;

    swr!(r_spd_xfr_ctrl, v);
    vkprint!(
        1,
        "ata_post_dma_handler:new {:x}\n",
        srd!(r_spd_xfr_ctrl)
    );
}

/// `vReferEventFlagStatus` (`xatapi.c`).
pub(crate) fn vReferEventFlagStatus(ef: i32, info: *mut IopEventInfo) -> i32 {
    if unsafe { QueryIntrContext() } != 0 {
        unsafe { iReferEventFlagStatus(ef, info as *mut c_void) }
    } else {
        unsafe { ReferEventFlagStatus(ef, info as *mut c_void) }
    }
}

/// `xatapi_9_sceCdSpdAtaDmaStart` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_9_sceCdSpdAtaDmaStart(dir: i32) {
    let mut efbits: u32 = 0;

    st().g_is_wait_busy = 0;
    unsafe { WaitEventFlag(st().g_adma_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
    st().g_should_wait_for_dma_flag = 1;
    vkprint!(1, "sceCdSpdAtaDmaStart Call {} :Read 0:Write 1\n", dir);
    swr!(r_spd_dbuf_stat, 3);
    let spd_if_ctrl_manip_2 = (srd!(r_spd_if_ctrl) & 1) | (if dir != 0 { 0x4C } else { 0x4E });

    swr!(r_spd_if_ctrl, spd_if_ctrl_manip_2);
    vkprint!(1, "sceCdSpdAtaDmaStart Write R_IF_CTR:{:x}\n", spd_if_ctrl_manip_2);
    swr!(r_spd_xfr_ctrl, (dir | 6) as u16);
    vkprint!(
        1,
        "sceCdSpdAtaDmaStart R_IF_CTR:{:x} R_XFR_CTRL:{:x}\n",
        srd!(r_spd_if_ctrl),
        srd!(r_spd_xfr_ctrl)
    );
}

/// `xatapi_10_sceCdSpdAtaDmaEnd` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_10_sceCdSpdAtaDmaEnd() {
    let mut efinfo: IopEventInfo = unsafe { core::mem::zeroed() };

    vkprint!(1, "sceCdSpdAtaDmaEnd Call\n");
    if st().g_should_wait_for_dma_flag == 0 {
        vkprint!(1, "sceCdSpdAtaDmaEnd No Start(flag)\n");
        return;
    }
    if vReferEventFlagStatus(st().g_adma_evfid, &mut efinfo) != 0 || (efinfo.currBits & 1) != 0 {
        vkprint!(1, "sceCdSpdAtaDmaEnd No Start\n");
        st().g_should_wait_for_dma_flag = 0;
        return;
    }
    swr!(r_spd_xfr_ctrl, 1);
    let v = srd!(r_spd_if_ctrl) & !0x4;

    swr!(r_spd_if_ctrl, v);
    swr!(r_spd_dbuf_stat, 3);
    let v = srd!(r_spd_if_ctrl) & !0x84;

    swr!(r_spd_if_ctrl, v);
    let v = srd!(r_spd_if_ctrl) | 0x80;

    swr!(r_spd_if_ctrl, v);
    let v = srd!(r_spd_if_ctrl) & !0x84;

    swr!(r_spd_if_ctrl, v);
    ata_pio_mode(0);
    if st().g_dma_mode_value != 0 {
        ata_ultra_dma_mode(st().g_dma_speed_value);
    } else {
        ata_multiword_dma_mode(st().g_dma_speed_value);
    }
    st().g_should_wait_for_dma_flag = 0;
    unsafe { SetEventFlag(st().g_adma_evfid, 1) };
}

/// `ata_pio_mode` (`xatapi.c`).
pub(crate) fn ata_pio_mode(mode: i32) {
    vkprint!(1, "SpdAtaSetPioTiming {}\n", mode);
    match mode {
        1 => swr!(r_spd_pio_mode, 114),
        2 => swr!(r_spd_pio_mode, 50),
        3 => swr!(r_spd_pio_mode, 36),
        4 => swr!(r_spd_pio_mode, 35),
        _ => swr!(r_spd_pio_mode, 146),
    }
}

/// `ata_multiword_dma_mode` (`xatapi.c`).
pub(crate) fn ata_multiword_dma_mode(mode: i32) {
    vkprint!(1, "SpdAtaSetMdmaTiming {}\n", mode);
    match mode {
        1 => swr!(r_spd_mwdma_mode, 69),
        2 => swr!(r_spd_mwdma_mode, 36),
        _ => swr!(r_spd_mwdma_mode, 255),
    }
    let v = (srd!(r_spd_if_ctrl) & !0x49) | 0x48;

    swr!(r_spd_if_ctrl, v);
}

/// `ata_ultra_dma_mode` (`xatapi.c`).
pub(crate) fn ata_ultra_dma_mode(mode: i32) {
    vkprint!(1, "SpdAtaSetUdmaTiming {}\n", mode);
    match mode {
        1 => swr!(r_spd_udma_mode, 133),
        2 => swr!(r_spd_udma_mode, 99),
        3 => swr!(r_spd_udma_mode, 98),
        4 => swr!(r_spd_udma_mode, 97),
        _ => swr!(r_spd_udma_mode, 167),
    }
    let v = srd!(r_spd_if_ctrl) | 0x49;

    swr!(r_spd_if_ctrl, v);
}

/// `ata_intr_cb` (`xatapi.c`).
pub(crate) fn ata_intr_cb(flag: i32) -> i32 {
    vkprint!(1, "call AtaIntrHandle {}\n", flag);
    speedIntrDisable(3);
    unsafe { iSetEventFlag(st().g_atapi_event_flag, 2) };
    1
}

/// `AtaAlarmrHandle` (`xatapi.c`).
pub(crate) extern "C" fn AtaAlarmrHandle(_usrdat: *mut c_void) -> u32 {
    vkprint!(1, "call AtaAlarmrHandle\n");
    unsafe { iSetEventFlag(st().g_atapi_event_flag, 1) };
    0
}

/// `xatapi_14_set_speed_reg` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_14_set_speed_reg(regaddr: i32, regval: u16) -> i32 {
    let mut efbits: u32 = 0;

    if ((regaddr - 64) as u32) < 0x1D {
        unsafe { WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
        unsafe {
            let p = (crate::regs::DEV5_SPEED_REGS as *mut u8).add(regaddr as usize) as *mut u16;

            core::ptr::write_volatile(p, regval);
        }
        unsafe { SetEventFlag(st().g_acmd_evfid, 1) };
    }
    regval as i32
}

/// `xatapi_13_get_speed_reg` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_13_get_speed_reg(regaddr: i32) -> i32 {
    let mut efbits: u32 = 0;
    let tmpval: u16;

    if ((regaddr - 64) as u32) >= 0x1D {
        return 0;
    }
    unsafe { WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
    tmpval = unsafe {
        let p = (crate::regs::DEV5_SPEED_REGS as *mut u8).add(regaddr as usize) as *mut u16;

        core::ptr::read_volatile(p)
    };
    unsafe { SetEventFlag(st().g_acmd_evfid, 1) };
    tmpval as i32
}

/// `xatapi_11_sceAtaGetError` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_11_sceAtaGetError() -> i32 {
    let mut efbits: u32 = 0;

    unsafe { WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
    let err = srd!(r_spd_ata_error) as u8;

    unsafe { SetEventFlag(st().g_acmd_evfid, 1) };
    err as i32
}

/// `xatapi_12_get_ata_control` (`xatapi.c`).
#[no_mangle]
pub extern "C" fn xatapi_12_get_ata_control() -> i32 {
    let mut efbits: u32 = 0;

    unsafe { WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) };
    let ctrl = srd!(r_spd_ata_control) as u8;

    unsafe { SetEventFlag(st().g_acmd_evfid, 1) };
    ctrl as i32
}

/// `sceAtaGetError` (`xatapi.c`).
pub(crate) fn sceAtaGetError() -> i32 {
    srd!(r_spd_ata_error) as u8 as i32
}

/// `FpgaLayer1On` (`xatapi.c`).
pub(crate) fn FpgaLayer1On() {
    vkprint!(
        1,
        "{}():old:FPGA_LAYER1 {:x}\n",
        "FpgaLayer1On",
        frd!(r_fpga_layer1)
    );
    let v = frd!(r_fpga_layer1) & !1;

    fwr!(r_fpga_layer1, v);
    let v = frd!(r_fpga_layer1) | 1;

    fwr!(r_fpga_layer1, v);
    vkprint!(
        1,
        "{}():new:FPGA_LAYER1 {:x}\n",
        "FpgaLayer1On",
        frd!(r_fpga_layer1)
    );
}

/// `FpgaLayer1Off` (`xatapi.c`).
pub(crate) fn FpgaLayer1Off() {
    vkprint!(
        1,
        "{}():old:FPGA_LAYER1 {:x}\n",
        "FpgaLayer1Off",
        frd!(r_fpga_layer1)
    );
    let v = frd!(r_fpga_layer1) & !1;

    fwr!(r_fpga_layer1, v);
    vkprint!(
        1,
        "{}():new:FPGA_LAYER1 {:x}\n",
        "FpgaLayer1Off",
        frd!(r_fpga_layer1)
    );
}

/// `FpgaLayer2On` (`xatapi.c`, kept under `UNUSED_FUNC` upstream).
fn FpgaLayer2On() {
    vkprint!(
        1,
        "{}():old:FPGA_LAYER2 {:x}\n",
        "FpgaLayer2On",
        frd!(r_fpga_layer2)
    );
    let v = frd!(r_fpga_layer2) & !1;

    fwr!(r_fpga_layer2, v);
    let v = frd!(r_fpga_layer2) | 1;

    fwr!(r_fpga_layer2, v);
    vkprint!(
        1,
        "{}():new:FPGA_LAYER2 {:x}\n",
        "FpgaLayer2On",
        frd!(r_fpga_layer2)
    );
}

/// `FpgaLayer2Off` (`xatapi.c`).
pub(crate) fn FpgaLayer2Off() {
    vkprint!(
        1,
        "{}():old:FPGA_LAYER2 {:x}\n",
        "FpgaLayer2Off",
        frd!(r_fpga_layer2)
    );
    let v = frd!(r_fpga_layer2) & !1;

    fwr!(r_fpga_layer2, v);
    vkprint!(
        1,
        "{}():new:FPGA_LAYER2 {:x}\n",
        "FpgaLayer2Off",
        frd!(r_fpga_layer2)
    );
}

/// `FpgaXfrenOn` (`xatapi.c`).
pub(crate) fn FpgaXfrenOn() {
    vkprint!(
        1,
        "{}():old:FPGA_XFREN {:x}\n",
        "FpgaXfrenOn",
        frd!(r_fpga_xfren)
    );
    let v = frd!(r_fpga_xfren) & !1;

    fwr!(r_fpga_xfren, v);
    let v = frd!(r_fpga_xfren) | 1;

    fwr!(r_fpga_xfren, v);
    vkprint!(
        1,
        "{}():new:FPGA_XFREN {:x}\n",
        "FpgaXfrenOn",
        frd!(r_fpga_xfren)
    );
}

/// `FpgaXfrenOff` (`xatapi.c`).
pub(crate) fn FpgaXfrenOff() {
    vkprint!(
        1,
        "{}():old:FPGA_XFREN {:x}\n",
        "FpgaXfrenOff",
        frd!(r_fpga_xfren)
    );
    let v = frd!(r_fpga_xfren) & !1;

    fwr!(r_fpga_xfren, v);
    vkprint!(
        1,
        "{}():new:FPGA_XFREN {:x}\n",
        "FpgaXfrenOff",
        frd!(r_fpga_xfren)
    );
}

/// `FpgaSpckmodeOn` (`xatapi.c`).
pub(crate) fn FpgaSpckmodeOn() {
    vkprint!(
        1,
        "{}():old:FPGA_SPCKMODE {:x}\n",
        "FpgaSpckmodeOn",
        frd!(r_fpga_spckmode)
    );
    let v = frd!(r_fpga_spckmode) & !1;

    fwr!(r_fpga_spckmode, v);
    let v = frd!(r_fpga_spckmode) | 1;

    fwr!(r_fpga_spckmode, v);
    vkprint!(
        1,
        "{}():new:FPGA_SPCKMODE {:x}\n",
        "FpgaSpckmodeOn",
        frd!(r_fpga_spckmode)
    );
}

/// `FpgaSpckmodeOff` (`xatapi.c`).
pub(crate) fn FpgaSpckmodeOff() {
    vkprint!(
        1,
        "{}():old:FPGA_SPCKMODE {:x}\n",
        "FpgaSpckmodeOff",
        frd!(r_fpga_spckmode)
    );
    let v = frd!(r_fpga_spckmode) & !1;

    fwr!(r_fpga_spckmode, v);
    vkprint!(
        1,
        "{}():new:FPGA_SPCKMODE {:x}\n",
        "FpgaSpckmodeOff",
        frd!(r_fpga_spckmode)
    );
}

/// `FpgaXfdir` (`xatapi.c`).
pub(crate) fn FpgaXfdir(dir: i32) {
    vkprint!(
        1,
        "{}():old:FPGA_XFRDIR {:x}\n",
        "FpgaXfrdir",
        frd!(r_fpga_xfrdir)
    );
    let v = frd!(r_fpga_xfrdir) & !1;

    fwr!(r_fpga_xfrdir, v);
    if dir != 0 {
        let v = frd!(r_fpga_xfrdir) | 1;

        fwr!(r_fpga_xfrdir, v);
    }
    vkprint!(
        1,
        "{}():new:FPGA_XFRDIR {:x}\n",
        "FpgaXfrdir",
        frd!(r_fpga_xfrdir)
    );
}

/// `FpgaGetRevision` (`xatapi.c`).
pub(crate) fn FpgaGetRevision() -> i32 {
    vkprint!(
        1,
        "{}():FPGA_REVISION {:x}\n",
        "FpgaGetRevision",
        frd!(r_fpga_revision)
    );
    frd!(r_fpga_revision) as u16 as i32
}

/// `do_fpga_add_unused8120` (`xatapi.c`, kept under `UNUSED_FUNC`).
fn do_fpga_add_unused8120() -> u32 {
    ((frd!(r_fpga_sl3bufd) as u32) + (frd!(r_fpga_exbufd) as u32)) >> 7
}

/// `do_fpga_check_spckcnt` (`xatapi.c`).
pub(crate) fn do_fpga_check_spckcnt() -> i32 {
    frd!(r_fpga_spckcnt) as u16 as i32
}

/// `FpgaCheckWriteBuffer` (`xatapi.c`).
pub(crate) fn FpgaCheckWriteBuffer() {
    vkprint!(1, "{}():in ...\n", "FpgaCheckWriteBuffer");
    let mut i = 0;
    while i < 10000 && (frd!(r_fpga_exbufe) != 0 || frd!(r_fpga_sl3bufe) != 0) {
        i += 1;
    }
    if i == 10000 {
        vkprint!(
            0,
            "exbuf enc={:x}, sl3buf enc={:x}\n",
            frd!(r_fpga_exbufe),
            frd!(r_fpga_sl3bufe)
        );
    }
    vkprint!(1, "{}():out ...\n", "FpgaCheckWriteBuffer");
}

/// `FpgaCheckWriteBuffer2` (`xatapi.c`).
pub(crate) fn FpgaCheckWriteBuffer2() {
    vkprint!(1, "{}():in ...\n", "FpgaCheckWriteBuffer2");
    while frd!(r_fpga_sl3bufd) != 0 {
        vkprint!(1, "{}():FPGA_SL3BUFD {:x}\n", "FpgaCheckWriteBuffer2", frd!(r_fpga_sl3bufd));
        vkprint!(1, "{}():FPGA_SL3BUFE {:x}\n", "FpgaCheckWriteBuffer2", frd!(r_fpga_sl3bufe));
        vkprint!(1, "{}():FPGA_EXBUFD {:x}\n", "FpgaCheckWriteBuffer2", frd!(r_fpga_exbufd));
        vkprint!(1, "{}():FPGA_EXBUFE {:x}\n", "FpgaCheckWriteBuffer2", frd!(r_fpga_exbufe));
    }
    vkprint!(1, "{}():out ...\n", "FpgaCheckWriteBuffer2");
}

/// `FpgaClearBuffer` (`xatapi.c`).
pub(crate) fn FpgaClearBuffer() {
    vkprint!(1, "{}():old:FPGA_SL3BUFD {:x}\n", "FpgaClearBuffer", frd!(r_fpga_sl3bufd));
    vkprint!(1, "{}():old:FPGA_SL3BUFE {:x}\n", "FpgaClearBuffer", frd!(r_fpga_sl3bufe));
    vkprint!(1, "{}():old:FPGA_EXBUFD {:x}\n", "FpgaClearBuffer", frd!(r_fpga_exbufd));
    vkprint!(1, "{}():old:FPGA_EXBUFE {:x}\n", "FpgaClearBuffer", frd!(r_fpga_exbufe));
    let v = frd!(r_fpga_unk30) & !1;

    fwr!(r_fpga_unk30, v);
    let v = frd!(r_fpga_unk30) | 1;

    fwr!(r_fpga_unk30, v);
    while frd!(r_fpga_exbufd) != 0 || frd!(r_fpga_sl3bufd) != 0 {}
    while frd!(r_fpga_exbufe) != 0 || frd!(r_fpga_sl3bufe) != 0 {}
    let v = frd!(r_fpga_unk30) & !1;

    fwr!(r_fpga_unk30, v);
    vkprint!(1, "{}():new:FPGA_SL3BUFD {:x}\n", "FpgaClearBuffer", frd!(r_fpga_sl3bufd));
    vkprint!(1, "{}():new:FPGA_SL3BUFE {:x}\n", "FpgaClearBuffer", frd!(r_fpga_sl3bufe));
    vkprint!(1, "{}():new:FPGA_EXBUFD {:x}\n", "FpgaClearBuffer", frd!(r_fpga_exbufd));
    vkprint!(1, "{}():new:FPGA_EXBUFE {:x}\n", "FpgaClearBuffer", frd!(r_fpga_exbufe));
}

/// `DmaRun_spck` (`xatapi.c`).
pub(crate) fn DmaRun_spck(buf: *mut u8, secsize: u32) {
    vkprint!(1, "DmaRun_spck start\n");
    FpgaSpckmodeOn();
    FpgaLayer2Off();
    FpgaClearBuffer();
    FpgaXfdir(0);
    let mut secsize_sectors = secsize >> 9;
    let mut cur_buf = buf;
    while secsize_sectors != 0 {
        let mut fpga_spckcnt: u32 = 0;

        while fpga_spckcnt < 4 {
            fpga_spckcnt = do_fpga_check_spckcnt() as u32;
        }
        if secsize_sectors < fpga_spckcnt {
            fpga_spckcnt = secsize_sectors;
        }
        let fpga_spckcnt_bytes = fpga_spckcnt << 9;

        vkprint!(
            1,
            "DmaRun_spck  cnt {} nblk {} secsize {} bcr {:08x}\n",
            fpga_spckcnt,
            secsize_sectors,
            secsize,
            (fpga_spckcnt_bytes << 9) | 0x20
        );
        if SpdDmaTransfer_extrans_3(0, cur_buf as *mut c_void, (fpga_spckcnt_bytes << 9) | 0x20, 1)
            < 0
        {
            FpgaSpckmodeOff();
            return;
        }
        cur_buf = unsafe { cur_buf.add(fpga_spckcnt_bytes as usize) };
        secsize_sectors -= fpga_spckcnt;
    }
    if (secsize & 0x1FF) != 0 {
        let v = srd!(m_spd_unk36).wrapping_add(512);

        swr!(m_spd_unk36, v);
        vkprint!(
            1,
            "SpdDmaTransfer buf:{:08x} bcr:{} dir:{}\n",
            cur_buf as u32,
            0x40020,
            1
        );
        unsafe {
            crate::memcpy(
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut u8,
                cur_buf,
                (secsize & 0x1FF) as usize,
            )
        };
        if SpdDmaTransfer_extrans_3(
            0,
            st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
            0x40020,
            1,
        ) < 0
        {
            return;
        }
    }
    FpgaSpckmodeOff();
    vkprint!(1, "DmaRun_spck End.\n");
}
