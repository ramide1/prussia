//! `cdvd_driver` IOP module (ps2sdk `iop/cdvd/cdvdman` port, based
//! on the SCE SDK 3.1.0 module): the CD/DVD hardware driver behind
//! the DEV5 (CDVD controller) registers at `0xBF402000`, DMA channel
//! 3, IRQs `IOP_IRQ_CDVD` (2) and `IOP_IRQ_DMA_CDVD` (35). It
//! exports the `cdvdman` v1.1 library (`sceCd*`, 140+ entries in the
//! upstream `exports.tab` order) and registers the `cdrom` IOMAN
//! device (`cdrom:`). The EE-side RPC servers live in `cdvdfsv`;
//! this module is the hardware engine they (and IOP clients) call.
//!
//! PORT SCOPE (documented deviations from the upstream 8863-line
//! module): the N-command engine (`cdvdman_send_ncmd`), the
//! S-command engine (`set_prev_command`/`cdvdman_write_scmd`), the
//! DMA3 programming and both interrupt handlers, the core `sceCd*`
//! API (init/read/seek/stop/pause/break/standby/tray/clock/RI/RM/MV/
//! status/diskready/gettoc/search-file/stream) and the `cdrom:`
//! device over a direct ISO9660 walk are ported. Not ported:
//! the `CDVD_VARIANT_XOSD`/`CDVD_VARIANT_OSD` paths (excluded:
//! no ATAPI recording hardware in the homebrew context),
//! DVD9 seek-time layer adaptation (`sceCdLsnDualChg` in the
//! read engine — `sceCdReadDvdDualInfo` detection IS ported,
//! so dual-layer discs report correctly, but parallel-track
//! seeks across the layer boundary are not adjusted), the
//! `iomanX` ioctl2/devctl surface of `cdrom:`
//! (plain IOMAN ops only, plus the `0x10000` ioctl), the host-side
//! path/file cache (`g_cdvdman_pathtbl`, `CDIOC_FSCACHE*`; reads go
//! straight to disc), read-retry accounting and decryption
//! (`sceCdDecSet` is a no-op in the non-DNAS build upstream too),
//! and `sceCdReadChain`'s chained DMA (sequential reads).
//! Streaming (`sceCdSt*`) runs internally over Read0 instead of
//! upstream's separate `cdvdstm` backend module (devctl
//! `cdrom_stm:`); the `cdvdstm` v1.1 export table is registered
//! from here as well (termcall stops the internal stream), so
//! `cdvdstm.irx` consumers resolve against this module.
//! The registered power-off callback is stored, queryable via
//! `sceCdSC(-26)` and invoked from the interrupt handler,
//! upstream-faithfully (consumed by `poffsim`).
//! The `CDVD_VARIANT_DNAS` ID/GUID paths (`sceCdReadGUID`,
//! `sceCdReadModelID`, `sceCdReadDiskID`,
//! `sceCdDoesUniqueKeyExist`, DNAS `sceCdDecSet`) are implemented
//! behind the `dnas` cargo feature; the default build keeps
//! upstream's `_retzero` behavior at those export slots.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o cdvdman.irx
//! target/iop/release/prussia_iop_cdvdman`.
//!
//! NOTE on statics access: every access to `DATA` goes through the
//! `black_box` accessor below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::imports::{
    AddDrv, ClearEventFlag, CreateEventFlag, CpuResumeIntr, CpuSuspendIntr, DelayThread, DelDrv,
    DisableIntr, EnableIntr, FlushDcache, GetThreadId, PollEventFlag, QueryBootMode, QueryIntrContext,
    ReferEventFlagStatus, RegisterIntrHandler, ReleaseIntrHandler, SetAlarm, CancelAlarm, SetEventFlag,
    GetSystemTime, USec2SysClock, WaitEventFlag, iClearEventFlag, iSetEventFlag, SysClock,
};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS};
use prussia_iop_rt::imports::{
    dmac_ch_get_chcr, dmac_ch_get_madr, dmac_ch_set_bcr, dmac_ch_set_chcr, dmac_ch_set_madr,
    dmac_get_dpcr, dmac_set_dpcr, CdClock,
};
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("cdvd_driver", 2, 38);

/// `IOP_IRQ_CDVD`.
const IRQ_CDVD: i32 = 2;
/// `IOP_IRQ_DMA_CDVD` (`IOP_IRQ_DMA_MDEC_IN + 3`).
const IRQ_DMA_CDVD: i32 = 35;
/// DEV5 MMIO base (`dev5_mmio_hwport_t` at `0xBF402000`).
const DEV5_BASE: usize = 0xBF40_2000;

/// SCECd status bits (`libcdvd-common.h`).
pub const SCE_CD_STAT_STOP: i32 = 0x00;
/// status: shell open.
pub const SCE_CD_STAT_SHELL_OPEN: i32 = 0x01;
/// status: pause.
pub const SCE_CD_STAT_PAUSE: i32 = 0x0A;

/// Disk type (`SCECdNODISC`).
pub const SCE_CD_NODISC: i32 = 0x00;
/// Disk type (`SCECdPSCD`).
pub const SCE_CD_PSCD: i32 = 0x01;
/// Disk type (`SCECdPSCDDA`).
pub const SCE_CD_PSCDDA: i32 = 0x02;
/// Disk type (`SCECdPS2CD`).
pub const SCE_CD_PS2CD: i32 = 0x03;
/// Disk type (`SCECdPS2CDDA`).
pub const SCE_CD_PS2CDDA: i32 = 0x04;
/// Disk type (`SCECdPS2DVD`).
pub const SCE_CD_PS2DVD: i32 = 0x05;
/// Disk type (`SCECdDETCT`).
pub const SCE_CD_DETCT: i32 = 0x09;
/// Disk type (`SCECdDETCTCD`).
pub const SCE_CD_DETCTCD: i32 = 0x0A;
/// Disk type (`SCECdDETCTDVDS`).
pub const SCE_CD_DETCTDVDS: i32 = 0x0B;
/// Disk type (`SCECdDETCTDVDD`).
pub const SCE_CD_DETCTDVDD: i32 = 0x0C;
/// Disk type (`SCECdCDDA`).
pub const SCE_CD_CDDA: i32 = 0xFD;

/// Error (`SCECdErNO`).
pub const SCE_CD_ER_NO: i32 = 0x00;

fn reg8(off: usize) -> *mut u8 {
    (DEV5_BASE + off) as *mut u8
}
fn rd8(off: usize) -> u8 {
    unsafe { core::ptr::read_volatile(reg8(off)) }
}
fn wr8(off: usize, v: u8) {
    unsafe { core::ptr::write_volatile(reg8(off), v) }
}

/// DEV5 reg 0x04: N command (R/W).
const REG_NCOMMAND: usize = 0x04;
/// DEV5 reg 0x05: ready / N data in.
const REG_READY: usize = 0x05;
/// DEV5 reg 0x06: error / howto.
const REG_ERROR: usize = 0x06;
/// DEV5 reg 0x07: abort/break.
const REG_ABORT: usize = 0x07;
/// DEV5 reg 0x08: poweroff / interrupt status ack.
const REG_PWOFF: usize = 0x08;
/// DEV5 reg 0x0A: drive status.
const REG_STATUS: usize = 0x0A;
/// DEV5 reg 0x0F: disk type.
const REG_TYPE: usize = 0x0F;
/// DEV5 reg 0x16: S command.
const REG_SCOMMAND: usize = 0x16;
/// DEV5 reg 0x17: S data in/out status.
const REG_SDATAIN: usize = 0x17;
/// DEV5 reg 0x18: S data out.
const REG_SDATAOUT: usize = 0x18;

/// Wait-type flags (`thevent.h`).
const WEF_AND: i32 = 0;
/// Wait-type OR flag.
const WEF_OR: i32 = 1;
/// Wait-type clear flag.
const WEF_CLEAR: i32 = 0x10;
/// `KE_EVF_COND` (PollEventFlag condition met).
const KE_EVF_COND: i32 = 0x03;

/// `sceCdRMode` (`libcdvd-common.h`), 4 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdRMode {
    /// Retry count.
    pub trycount: u8,
    /// Spin control.
    pub spindlctrl: u8,
    /// Sector pattern (`SCECdSecS2048` = 0).
    pub datapattern: u8,
    /// Padding.
    pub pad: u8,
}

/// `sceCdlFILE` (`libcdvd-common.h`), 32 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdlFile {
    /// File LSN.
    pub lsn: u32,
    /// File size.
    pub size: u32,
    /// File name.
    pub name: [u8; 16],
    /// Date bytes (see `CD_cachefile` upstream).
    pub date: [u8; 8],
}

const _: () = assert!(core::mem::size_of::<CdlFile>() == 32);

/// `sceCdlLOCCD` (`libcdvd-common.h`), 4 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdlLocCd {
    /// Minute (BCD).
    pub minute: u8,
    /// Second (BCD).
    pub second: u8,
    /// Sector (BCD).
    pub sector: u8,
    /// Track.
    pub track: u8,
}

/// `sceCdRChain` (`libcdvd-common.h`), 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CdRChain {
    /// Sector to start from.
    pub lbn: u32,
    /// Sectors to read.
    pub sectors: u32,
    /// Buffer (bit 0: 1 = IOP address).
    pub buffer: u32,
}

/// User CDVD callback (`sceCdCBFunc`).
pub type CdCbFunc = extern "C" fn(i32);
/// Stream-chunk callback (`sceCdstm0Cb`/`sceCdstm1Cb` argument).
pub type CdstmCb = extern "C" fn(i32);
/// DMA3 completion callback (`cdvdman_dma3_parameter_t`).
pub type Dma3Cb = extern "C" fn() -> i32;

/// DMA3 channel parameters (`cdvdman_dma3_parameter_t`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Dma3Param {
    /// Block words.
    pub blkwords: u16,
    /// Block count factor.
    pub blkcount: u16,
    /// IOP buffer address.
    pub maddress: *mut c_void,
    /// Completion callback.
    pub callback: Option<Dma3Cb>,
    /// Sectors per interrupt chunk.
    pub csectors: u16,
    /// CDVDreg_HOWTO value.
    pub howto: u16,
    /// Sectors remaining.
    pub msectors: u32,
}

const DMA3_EMPTY: Dma3Param = Dma3Param {
    blkwords: 0,
    blkcount: 0,
    maddress: core::ptr::null_mut(),
    callback: None,
    csectors: 0,
    howto: 0,
    msectors: 0,
};

/// One `cdrom:` open-file slot (simplified `cdvdman_fhinfo_t`: no
/// cluster cache, direct sector reads).
struct FhInfo {
    in_use: bool,
    is_dir: bool,
    lsn: u32,
    size: u32,
    pos: u32,
    dir_index: u32,
    sect_lsn: u32,
    sect_valid: bool,
    sect: [u8; 2048],
}

impl FhInfo {
    const fn new() -> Self {
        Self {
            in_use: false,
            is_dir: false,
            lsn: 0,
            size: 0,
            pos: 0,
            dir_index: 0,
            sect_lsn: 0,
            sect_valid: false,
            sect: [0; 2048],
        }
    }
}

/// `cdvdman_dirtbl_entry_t` (`cdvdman.c`).
#[derive(Clone, Copy)]
struct DirtblEntry {
    m_number: i32,
    m_parent: i32,
    m_extent: i32,
    m_name: [u8; 32],
}

/// `cdvdman_filetbl_entry_t` (`cdvdman.c`).
#[derive(Clone, Copy)]
struct FiletblEntry {
    m_file_struct: CdlFile,
    m_flags: i32,
}

const DIRTBL_EMPTY: DirtblEntry = DirtblEntry {
    m_number: 0,
    m_parent: 0,
    m_extent: 0,
    m_name: [0; 32],
};
const FILETBL_EMPTY: FiletblEntry = FiletblEntry {
    m_file_struct: CdlFile {
        lsn: 0,
        size: 0,
        name: [0; 16],
        date: [0; 8],
    },
    m_flags: 0,
};

struct Inner {
    intr_evfid: i32,
    scmd_evfid: i32,
    ncmd_evfid: i32,
    sfile_evfid: i32,
    fio_fsv_evfid: i32,
    wait_flag: i32,
    scmd_flag: i32,
    read2_flag: i32,
    stream_flag: i32,
    last_error: u8,
    cd_inited: bool,
    cmdfunc: i32,
    cur_ncmd: i32,
    last_cmd: u8,
    dma3: Dma3Param,
    dma3sec: i32,
    drive_intr_req: bool,
    read_chunk: i32,
    read_buf: *mut c_void,
    read_ptr: i32,
    pattern: i32,
    user_cb: Option<CdCbFunc>,
    stm0_cb: Option<CdstmCb>,
    stm1_cb: Option<CdstmCb>,
    tray_is_open: bool,
    use_toc: bool,
    power_flag: bool,
    mmode: i32,
    spinctl: i32,
    spinnom: i32,
    sync_timeout: i32,
    stream_timeout: i32,
    clock: CdClock,
    clk_flg: bool,
    minver_10700: bool,
    minver_20400: bool,
    cd36key: i32,
    ee_rpc_fno: i32,
    dec_state: bool,
    dec_shift: u8,
    /// Registered power-off callback (`g_cdvdman_power_off_callback`,
    /// as raw address; 0 = none) and its userdata.
    poff_cb: u32,
    poff_userdata: u32,
    st_bufmax: u32,
    st_bankmax: u32,
    st_lsn: u32,
    st_active: bool,
    st_paused: bool,
    scmd_sd: [u8; 16],
    scmd_rd: [u8; 16],
    scmd_sd_len: u8,
    scmd_rd_len: u8,
    scmd_cmd: u8,
    fh: [FhInfo; 8],
    iso_sect: [u8; 2048],
    iso_sect_lsn: i32,
    root_extent: u32,
    root_size: u32,
    /// Cached system time for DNAS `cdvdman_readID` (upstream
    /// `g_readid_systemtime`); zero until first use.
    readid_time: SysClock,
    /// Raw TOC scratch for `DvdDual_infochk` (`g_cdvdman_ptoc`).
    ptoc: [u8; 520],
    /// ISO9660 directory/path-table state (`g_cdvdman_fs_*`,
    /// `g_cdvdman_dirtbl`, `g_cdvdman_filetbl`).
    fs_cdsec: i32,
    fs_layer: i32,
    fs_cache: i32,
    fs_base2: u32,
    fs_rbuf: [u8; 0x800],
    dirtbl: [DirtblEntry; 128],
    filetbl: [FiletblEntry; 64],
    chmedia: i32,
    chflags: [i32; 4],
    /// Cached dual-layer state: opo/para (0/1/2), -1 = unchecked.
    dual_opo: i32,
    /// Cached layer-1 LSN from the TOC.
    dual_layer1: u32,
}

static mut DATA: Inner = Inner {
    intr_evfid: -1,
    scmd_evfid: -1,
    ncmd_evfid: -1,
    sfile_evfid: -1,
    fio_fsv_evfid: -1,
    wait_flag: 1,
    scmd_flag: 1,
    read2_flag: 0,
    stream_flag: 0,
    last_error: 0,
    cd_inited: false,
    cmdfunc: 0,
    cur_ncmd: 0,
    last_cmd: 0,
    dma3: DMA3_EMPTY,
    dma3sec: 0,
    drive_intr_req: false,
    read_chunk: 0,
    read_buf: core::ptr::null_mut(),
    read_ptr: 0,
    pattern: 0,
    user_cb: None,
    stm0_cb: None,
    stm1_cb: None,
    tray_is_open: false,
    use_toc: false,
    power_flag: false,
    mmode: 0,
    spinctl: -1,
    spinnom: 0,
    sync_timeout: 15000,
    stream_timeout: 5000,
    clock: CdClock {
        stat: 0,
        second: 0,
        minute: 0,
        hour: 0,
        pad: 0,
        day: 0,
        month: 0,
        year: 0,
    },
    clk_flg: false,
    minver_10700: false,
    minver_20400: false,
    cd36key: 0,
    ee_rpc_fno: 0,
    dec_state: false,
    dec_shift: 0,
    poff_cb: 0,
    poff_userdata: 0,
    st_bufmax: 0,
    st_bankmax: 0,
    st_lsn: 0,
    st_active: false,
    st_paused: false,
    scmd_sd: [0; 16],
    scmd_rd: [0; 16],
    scmd_sd_len: 0,
    scmd_rd_len: 0,
    scmd_cmd: 0,
    fh: [
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
    ],
    iso_sect: [0; 2048],
    iso_sect_lsn: -1,
    root_extent: 0,
    root_size: 0,
    readid_time: SysClock { lo: 0, hi: 0 },
    ptoc: [0; 520],
    fs_cdsec: 0,
    fs_layer: -1,
    fs_cache: 0,
    fs_base2: 0,
    fs_rbuf: [0; 0x800],
    dirtbl: [DIRTBL_EMPTY; 128],
    filetbl: [FILETBL_EMPTY; 64],
    chmedia: 0,
    chflags: [1, 1, 1, 1],
    dual_opo: -1,
    dual_layer1: 0,
};

#[inline(never)]
fn fsvrbuf_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(FSV_RBUF_)) as *mut u8
}

/// Filesystem read buffer (`g_cdvdman_fsvrbuf`, 42128 bytes).
#[repr(C, align(16))]
struct FsvRbuf([u8; 42128]);
static mut FSV_RBUF_: FsvRbuf = FsvRbuf([0; 42128]);

fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn get_i32(p: *mut i32) -> i32 {
    unsafe { *p }
}
#[inline(never)]
fn set_i32(p: *mut i32, v: i32) {
    unsafe { *p = v }
}

// --- eventflag helpers (upstream vSetEventFlag etc.) ---

fn v_query_intr() -> bool {
    unsafe { QueryIntrContext() != 0 }
}

#[inline(never)]
fn v_set_event(ef: i32, bits: u32) -> i32 {
    unsafe { SetEventFlag(ef, bits) }
}
#[inline(never)]
fn v_clear_event(ef: i32, bits: u32) -> i32 {
    if v_query_intr() {
        unsafe { iClearEventFlag(ef, bits) }
    } else {
        unsafe { ClearEventFlag(ef, bits) }
    }
}
#[inline(never)]
fn v_poll_event(ef: i32, bits: u32, wait_type: i32, resbits: *mut u32) -> i32 {
    unsafe { PollEventFlag(ef, bits, wait_type, resbits) }
}
#[inline(never)]
fn v_wait_event(ef: i32, bits: u32, wait_type: i32, resbits: *mut u32) -> i32 {
    unsafe { WaitEventFlag(ef, bits, wait_type, resbits) }
}
#[inline(never)]
fn v_delay(usec: u32) {
    unsafe { DelayThread(usec) };
}

// --- DMA3 (upstream cdvdman_setdma3 / intrh_dma_3) ---

#[inline(never)]
fn cdvdman_setdma3(dma3_param: *const Dma3Param) -> i32 {
    unsafe {
        let d = data();
        if dmac_ch_get_chcr(3) & 0x100_0000 != 0 {
            wr8(REG_ABORT, 1);
        }
        (*d).drive_intr_req = false;
        (*d).dma3.blkwords = (*dma3_param).blkwords;
        (*d).dma3.blkcount = (*dma3_param).blkcount;
        (*d).dma3.maddress = (*dma3_param).maddress;
        (*d).dma3.callback = (*dma3_param).callback;
        (*d).dma3.csectors = (*dma3_param).csectors;
        (*d).dma3.howto = (*dma3_param).howto;
        (*d).dma3.msectors = (*dma3_param).msectors;
        (*d).dma3sec = 0;
        dmac_ch_set_chcr(3, 0);
        let _ = dmac_ch_get_chcr(3);
        if (*dma3_param).csectors != 0 {
            v_clear_event((*d).intr_evfid, !0x20u32);
            let _ = EnableIntr(IRQ_DMA_CDVD);
        }
        wr8(REG_ERROR, (*dma3_param).howto as u8);
        dmac_ch_set_madr(3, (*dma3_param).maddress as u32);
        let chunks = if (*dma3_param).csectors != 0 {
            (*dma3_param).csectors as u32
        } else {
            1
        };
        dmac_ch_set_bcr(
            3,
            ((*dma3_param).blkcount as u32 * chunks) << 16 | (*dma3_param).blkwords as u32,
        );
        dmac_ch_set_chcr(3, 0x4100_0200);
        dmac_ch_get_chcr(3) as i32
    }
}

extern "C" fn intrh_dma_3(_userdata: *mut c_void) -> i32 {
    unsafe {
        let d = data();
        (*d).dma3.msectors = (*d).dma3.msectors.wrapping_sub((*d).dma3.csectors as u32);
        let dmacbres: i32 = match (*d).dma3.callback {
            Some(cb) => cb(),
            None => 1,
        };
        (*d).dma3sec += (*d).dma3.csectors as i32;
        let chunk = (*d).read_chunk as u32;
        (*d).dma3.csectors = if chunk > (*d).dma3.msectors {
            (*d).dma3.msectors as u16
        } else {
            chunk as u16
        };
        if dmacbres != 0 {
            if (*d).dma3.msectors != 0 {
                dmac_ch_set_chcr(3, 0);
                let _ = dmac_ch_get_chcr(3);
                dmac_ch_set_madr(3, (*d).dma3.maddress as u32);
                dmac_ch_set_bcr(
                    3,
                    (((*d).dma3.blkcount as u32 * (*d).dma3.csectors as u32) << 16)
                        | (*d).dma3.blkwords as u32,
                );
                dmac_ch_set_chcr(3, 0x4100_0200);
                let _ = dmac_ch_get_chcr(3);
                let _ = iClearEventFlag((*d).intr_evfid, !0x20u32);
            } else {
                let mut oldstate: i32 = 0;
                DisableIntr(IRQ_DMA_CDVD);
                let _ = iSetEventFlag((*d).intr_evfid, 0x20);
            }
        }
        if (*d).dma3.msectors == 0 && (*d).drive_intr_req {
            cdvdman_intr_cb(d);
            (*d).drive_intr_req = false;
        }
    }
    1
}

/// Upstream `cdvdman_intr_cb` (non-XOSD core): latch the drive error
/// and flag command completion; invoke the user callback when the
/// completed command was a read/seek class command.
#[inline(never)]
fn cdvdman_intr_cb(d: *mut Inner) {
    unsafe {
        (*d).wait_flag = 1;
        let _ = iSetEventFlag((*d).intr_evfid, 1);
    }
}

/// CDVD interrupt handler (simplified upstream `intrh_cdrom`,
/// non-XOSD path): acknowledge, latch status/error, signal the
/// command eventflag, and route DMA-done completions.
extern "C" fn intrh_cdrom(_userdata: *mut c_void) -> i32 {
    unsafe {
        let d = data();
        let reason = rd8(REG_PWOFF);
        if reason & 0x01 != 0 {
            wr8(REG_PWOFF, 0x01);
            (*d).last_error = rd8(REG_ERROR);
        }
        if reason & 0x04 != 0 {
            wr8(REG_PWOFF, 0x04);
            // power-off interrupt (upstream intrh_cdrom): set
            // evfid bits 4+0x10 (cdvdfsv's poffloop waits on
            // them) and invoke the registered callback.
            let _ = iSetEventFlag((*d).intr_evfid, 0x04);
            let _ = iSetEventFlag((*d).intr_evfid, 0x10);
            if (*d).poff_cb != 0 {
                let cb: extern "C" fn(*mut c_void) =
                    core::mem::transmute::<u32, extern "C" fn(*mut c_void)>((*d).poff_cb);
                cb((*d).poff_userdata as *mut c_void);
            }
        }
        if reason & 0x08 != 0 {
            wr8(REG_PWOFF, 0x08);
        }
        if reason & 0x10 != 0 {
            wr8(REG_PWOFF, 0x10);
        }
        if reason & 0x40 != 0 {
            wr8(REG_PWOFF, 0x40);
        }
        (*d).drive_intr_req = true;
        if reason & 0x01 != 0 {
            // command completion: release sceCdSync waiters and run
            // a parked S command (upstream intrh_cdrom behaviour).
            (*d).wait_flag = 1;
            let _ = iSetEventFlag((*d).intr_evfid, 1);
            if (*d).scmd_flag == 0 {
                cdvdman_write_scmd(d);
            }
            if let Some(cb) = (*d).user_cb {
                cb((*d).last_cmd as i32);
            }
        }
    }
    1
}


// --- N-command engine (upstream cdvdman_send_ncmd) ---

#[inline(never)]
fn cdvdman_send_ncmd(
    ncmd: u8,
    ndata: *const u8,
    _ndlen: i32,
    func: i32,
    dma3_param: *const Dma3Param,
    check_cb: i32,
) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if check_cb == 1
            && v_poll_event((*d).ncmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND
        {
            return -1;
        }
        let ready = (rd8(REG_READY) & 0xC0) == 0x40;
        if !ready
            || (*d).wait_flag == 0
            || !((*d).read2_flag != 1 || ncmd == 8)
            || !((*d).read2_flag != 2 || ncmd == 6)
        {
            if check_cb == 1 {
                v_set_event((*d).ncmd_evfid, 1);
            }
            return -1;
        }
        if !dma3_param.is_null() {
            cdvdman_setdma3(dma3_param);
        }
        (*d).cmdfunc = func;
        (*d).cur_ncmd = ncmd as i32;
        (*d).last_cmd = ncmd;
        (*d).wait_flag = 0;
        let _tid = GetThreadId();
        v_clear_event((*d).intr_evfid, !1u32);
        let mut i = 0;
        while i < _ndlen {
            wr8(REG_READY, *ndata.add(i as usize));
            i += 1;
        }
        wr8(REG_NCOMMAND, ncmd);
        if check_cb == 1 {
            v_set_event((*d).ncmd_evfid, 1);
        }
        0
    }
}

/// Wait for the in-flight N command (upstream `sceCdSync`).
#[no_mangle]
pub extern "C" fn sceCdSync(mode: i32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        let mut timeout = get_i32(core::ptr::addr_of_mut!((*d).sync_timeout));
        if timeout <= 0 {
            timeout = 15000;
        }
        // mode 3: wait for DMA completion only.
        if mode == 3 {
            v_wait_event((*d).intr_evfid, 0x20, WEF_AND, &mut efbits);
            return (*d).last_error as i32;
        }
        if mode == 0 {
            // wait_flag becomes 1 via the CDVD interrupt callback.
            let mut waited: i32 = 0;
            while (*d).wait_flag == 0 && waited < timeout {
                v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                waited += 1000;
                v_delay(1000);
            }
        }
        (*d).last_error as i32
    }
}

/// `sceCdCheckCmd`: nonzero when no command is in flight.
#[no_mangle]
pub extern "C" fn sceCdCheckCmd() -> i32 {
    unsafe { ((*data()).wait_flag != 0) as i32 }
}

#[inline(never)]
fn cdvdman_speedctl(_spindlctrl: u32, _dvdflag: i32, _maxlsn: u32) -> u8 {
    // Upstream maps spin controls to drive speed bytes; the port
    // uses the requested control directly (1 = normal).
    if _spindlctrl == 0 {
        1
    } else {
        _spindlctrl as u8
    }
}

#[inline(never)]
fn cdvdman_isdvd() -> i32 {
    let t = sceCdGetDiskType();
    match t {
        SCE_CD_PS2DVD | 0xFC | 0xFE => 1,
        _ => 0,
    }
}

/// `sceCdRead0_Rty` core: one read attempt (upstream wraps it in a
/// retry loop with layer handling).
#[inline(never)]
fn sce_cd_read0_rty(
    lsn: u32,
    nsec: u32,
    buf: *mut c_void,
    mode: *const CdRMode,
    ncmd: i32,
    dintrsec: i32,
    func: *mut c_void,
) -> i32 {
    unsafe {
        let d = data();
        (*d).read_buf = buf;
        let mut ndata = [0u8; 11];
        core::ptr::copy_nonoverlapping(&lsn as *const u32 as *const u8, ndata.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(&nsec as *const u32 as *const u8, ndata.as_mut_ptr().add(4), 4);
        ndata[8] = (*mode).trycount;
        ndata[9] = cdvdman_speedctl((*mode).spindlctrl as u32, cdvdman_isdvd(), lsn.wrapping_add(nsec));
        let mut dma3_param = Dma3Param {
            blkwords: 32,
            blkcount: 16,
            maddress: buf,
            callback: None,
            csectors: 0,
            howto: 128,
            msectors: nsec,
        };
        // func is an optional extern "C" fn()->i32 chunk callback.
        if !func.is_null() {
            dma3_param.callback = Some(core::mem::transmute::<*mut c_void, Dma3Cb>(func));
        }
        (*d).read_chunk = if dintrsec != 0 { dintrsec } else { nsec as i32 };
        match ncmd {
            0x06 => {
                ndata[10] = (*mode).datapattern;
                match (*mode).datapattern {
                    1 => {
                        // SCECdSecS2328
                        dma3_param.blkwords = 6;
                        dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(97);
                        dma3_param.howto = 134;
                    }
                    2 => {
                        // SCECdSecS2340
                        dma3_param.blkwords = 15;
                        dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(39);
                        dma3_param.howto = 143;
                    }
                    _ => {
                        // SCECdSecS2048
                        dma3_param.blkwords = 32;
                        dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(16);
                        dma3_param.howto = 128;
                    }
                }
            }
            0x08 => {
                dma3_param.blkwords = 12;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(43);
                dma3_param.howto = 140;
                ndata[10] = 0;
            }
            _ => return 0,
        }
        let param = if ncmd == 0x06 { 1 } else { 14 };
        (cdvdman_send_ncmd(ncmd as u8, ndata.as_ptr(), 11, param, &dma3_param, 0) >= 0) as i32
    }
}

/// `sceCdRead0`.
#[no_mangle]
pub extern "C" fn sceCdRead0(
    lsn: u32,
    sectors: u32,
    buffer: *mut c_void,
    mode: *mut CdRMode,
    csec: i32,
    callback: *mut c_void,
) -> i32 {
    unsafe {
        let d = data();
        (*d).pattern = (*mode).datapattern as i32;
        if sce_cd_read0_rty(lsn, sectors, buffer, mode, 0x06, csec, callback) != 0 {
            1
        } else {
            0
        }
    }
}

/// `sceCdRead`: blocking read of `sectors` 2048-byte sectors.
#[no_mangle]
pub extern "C" fn sceCdRead(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32 {
    (sceCdRead0(lbn, sectors, buffer, mode, 0, core::ptr::null_mut()) != 0
        && sceCdSync(0) == SCE_CD_ER_NO
        && sceCdSync(3) == SCE_CD_ER_NO) as i32
}

/// `sceCdRE` (upstream: read with error reporting; same core path).
#[no_mangle]
pub extern "C" fn sceCdRE(
    lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    mode: *mut CdRMode,
) -> i32 {
    if sceCdRead0(lsn, sectors, buf, mode, 0, core::ptr::null_mut()) == 0 {
        return 0;
    }
    (sceCdSync(0) == SCE_CD_ER_NO && sceCdSync(3) == SCE_CD_ER_NO) as i32
}

/// `sceCdReadCDDA`.
#[no_mangle]
pub extern "C" fn sceCdReadCDDA(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32 {
    // CDDA uses the 2328/2340 patterns; the core read path is shared.
    sceCdRead(lbn, sectors, buffer, mode)
}

/// `sceCdReadFull` (upstream: chunked reads through the stream
/// buffer throttle; ported as sequential reads).
#[no_mangle]
pub extern "C" fn sceCdReadFull(lsn: u32, sectors: u32, buf: *mut c_void, mode: *mut CdRMode) -> i32 {
    sceCdRead(lsn, sectors, buf, mode)
}

/// `sceCdRV`: async read with a completion callback (upstream
/// registers the callback for the read2 path; ported as a
/// synchronous read + callback invocation).
#[no_mangle]
pub extern "C" fn sceCdRV(
    lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    mode: *mut CdRMode,
    _arg5: i32,
    callback: *mut c_void,
) -> i32 {
    let ok = sceCdRead(lsn, sectors, buf, mode);
    if ok != 0 && !callback.is_null() {
        let cb: extern "C" fn() -> i32 = unsafe { core::mem::transmute(callback) };
        let _ = cb();
    }
    ok
}

/// `sceCdReadChain`: sequential port of the chained DMA walker
/// (upstream programs one DMA chain; results are identical).
#[no_mangle]
pub extern "C" fn sceCdReadChain(tag: *mut CdRChain, mode: *mut CdRMode) -> i32 {
    unsafe {
        let mut t = tag;
        loop {
            if (*t).sectors == 0 {
                break;
            }
            let buf = (((*t).buffer & !1) as *mut c_void);
            if sceCdRead0((*t).lbn, (*t).sectors, buf, mode, 0, core::ptr::null_mut()) == 0 {
                return 0;
            }
            sceCdSync(0);
            sceCdSync(3);
            t = (*t).buffer as *mut CdRChain;
            if t.is_null() {
                break;
            }
        }
    }
    1
}

/// `sceCdSeek`.
#[no_mangle]
pub extern "C" fn sceCdSeek(lbn: u32) -> i32 {
    let mut ndata = [0u8; 4];
    ndata.copy_from_slice(&lbn.to_le_bytes());
    (cdvdman_send_ncmd(0x05, ndata.as_ptr(), 4, 4, core::ptr::null_mut(), 1) >= 0) as i32
}

/// `sceCdStandby`.
#[no_mangle]
pub extern "C" fn sceCdStandby() -> i32 {
    match sceCdGetDiskType() {
        SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_PS2DVD => {
            let mut ndata = [0u8; 11];
            ndata[0] = 16;
            ndata[4] = 1;
            ndata[9] = 1;
            let dma3_param = Dma3Param {
                blkwords: 32,
                blkcount: 16,
                maddress: unsafe { fsvrbuf_ptr().add(0x924) as *mut c_void },
                callback: None,
                csectors: 0,
                howto: 128,
                msectors: 0,
            };
            (cdvdman_send_ncmd(0x06, ndata.as_ptr(), 11, 5, &dma3_param, 1) >= 0) as i32
        }
        _ => (cdvdman_send_ncmd(0x02, core::ptr::null(), 0, 5, core::ptr::null(), 1) >= 0) as i32,
    }
}

/// `sceCdStop`.
#[no_mangle]
pub extern "C" fn sceCdStop() -> i32 {
    (cdvdman_send_ncmd(0x03, core::ptr::null(), 0, 6, core::ptr::null(), 1) >= 0) as i32
}

/// `sceCdPause`.
#[no_mangle]
pub extern "C" fn sceCdPause() -> i32 {
    (cdvdman_send_ncmd(0x04, core::ptr::null(), 0, 7, core::ptr::null(), 1) >= 0) as i32
}

/// `sceCdBreak`.
#[no_mangle]
pub extern "C" fn sceCdBreak() -> i32 {
    wr8(REG_ABORT, 1);
    1
}

/// `sceCdNop`.
#[no_mangle]
pub extern "C" fn sceCdNop() -> i32 {
    (cdvdman_send_ncmd(0x00, core::ptr::null(), 0, 0, core::ptr::null(), 1) >= 0) as i32
}

/// `sceCdGetError`.
#[no_mangle]
pub extern "C" fn sceCdGetError() -> i32 {
    unsafe { (*data()).last_error as i32 }
}

/// `sceCdDiskReady` (upstream port, non-XOSD paths).
#[no_mangle]
pub extern "C" fn sceCdDiskReady(mode: i32) -> i32 {
    match mode {
        8 => rd8(REG_READY) as i32,
        0 => {
            let mut efbits: u32 = 0;
            unsafe {
                let d = data();
                while (*d).read2_flag != 0 {
                    match sceCdGetDiskType() {
                        SCE_CD_DETCT | SCE_CD_DETCTCD | SCE_CD_DETCTDVDS | SCE_CD_DETCTDVDD => {
                            while rd8(REG_READY) & 0xC0 != 0x40 {
                                v_delay(2000);
                                v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                            }
                            continue;
                        }
                        _ => break,
                    }
                }
            }
            2
        }
        _ => {
            unsafe {
                if rd8(REG_READY) & 0xC0 == 0x40 && (*data()).read2_flag == 0 {
                    2
                } else {
                    6
                }
            }
        }
    }
}

/// `sceCdGetDiskType`.
#[no_mangle]
pub extern "C" fn sceCdGetDiskType() -> i32 {
    rd8(REG_TYPE) as i32
}

/// `sceCdStatus` (upstream port minus the tray scmd probe).
#[no_mangle]
pub extern "C" fn sceCdStatus() -> i32 {
    unsafe {
        let d = data();
        let mut reg = rd8(REG_STATUS) as i32;
        if sceCdGetDiskType() == SCE_CD_NODISC {
            if reg & 0x1E != 0 {
                reg = SCE_CD_STAT_STOP;
            }
        }
        if (*d).use_toc {
            reg &= !SCE_CD_STAT_SHELL_OPEN;
        }
        if (*d).power_flag {
            return -1;
        }
        reg
    }
}

/// `sceCdTrayReq` codes (`SCECdTrayOpen`/`Close`/`Check`).
pub const SCE_CD_TRAY_OPEN: i32 = 0x00;
/// tray close.
pub const SCE_CD_TRAY_CLOSE: i32 = 0x01;
/// tray check.
pub const SCE_CD_TRAY_CHECK: i32 = 0x02;

/// `sceCdTrayReq` (upstream: scmd 0x06 with the tray parameter).
#[no_mangle]
pub extern "C" fn sceCdTrayReq(param: i32, traychk: *mut u32) -> i32 {
    unsafe {
        let d = data();
        if param == SCE_CD_TRAY_CHECK {
            *traychk = if (*d).tray_is_open { 1 } else { 0 };
            return 1;
        }
        let mut rdata = [0u8; 1];
        let wdata = [param as u8];
        let r = set_prev_command(0x06, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1);
        rdata[0] = (r != 0 && rdata[0] == 0) as u8;
        if rdata[0] != 0 {
            v_delay(11000);
        }
        rdata[0] as i32
    }
}

// --- S-command engine (upstream set_prev_command/write_scmd) ---

/// `cdvdman_write_scmd` (non-XOSD): issue the parked S command and
/// collect results into `m_scmd_rd`.
#[inline(never)]
fn cdvdman_write_scmd(d: *mut Inner) {
    unsafe {
        let mut rdptr1 = [0u8; 64];
        if rd8(REG_SDATAIN) & 0x80 != 0 {
            (*d).scmd_flag = 1;
            (*d).scmd_cmd = 0;
            return;
        }
        while rd8(REG_SDATAIN) & 0x40 == 0 {}
        let sdlen = (*d).scmd_sd_len as usize;
        let mut j = 0usize;
        while j < sdlen {
            wr8(REG_SDATAIN, *(*d).scmd_sd.as_ptr().add(j));
            j += 1;
        }
        wr8(REG_SCOMMAND, (*d).scmd_cmd);
        if v_query_intr() {
            let mut k: u32 = 0;
            while rd8(REG_SDATAIN) & 0x80 != 0 {
                k += 1;
                if k > 12_500_000 {
                    (*d).scmd_flag = 1;
                    (*d).scmd_cmd = 0;
                    return;
                }
            }
        } else {
            let mut k: u32 = 0;
            while rd8(REG_SDATAIN) & 0x80 != 0 {
                DelayThread(100);
                k += 1;
                if k > 50_000 {
                    (*d).scmd_flag = 1;
                    (*d).scmd_cmd = 0;
                    return;
                }
            }
        }
        let rdlen = (*d).scmd_rd_len as usize;
        let mut rdcnt = 0usize;
        while rdcnt < rdlen {
            if rd8(REG_SDATAIN) & 0x40 != 0 {
                break;
            }
            rdptr1[rdcnt] = rd8(REG_SDATAOUT);
            rdcnt += 1;
        }
        let complete = rdcnt >= rdlen;
        core::ptr::write_bytes((*d).scmd_rd.as_mut_ptr(), 0, 16);
        let copy_n = if (*d).scmd_rd_len == 16 { 16 } else { rdlen.min(16) };
        let mut j = 0usize;
        while j < copy_n && j < rdcnt.max(complete as usize * rdlen) {
            *(*d).scmd_rd.as_mut_ptr().add(j) = rdptr1[j];
            j += 1;
        }
        (*d).scmd_flag = 1;
        (*d).scmd_cmd = if complete { 1 } else { 0 };
    }
}


// --- S-command transport (upstream set_prev_command) ---

/// Issue an S command and collect `rdlen` result bytes; returns the
/// drive's status byte (upstream returns `(u8)m_scmd`, 1 on success).
#[inline(never)]
fn set_prev_command(
    cmd: i32,
    sdata: *const u8,
    sdlen: i32,
    rdata: *mut u8,
    rdlen: i32,
    check_sef: i32,
) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if check_sef == 1
            && v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND
        {
            return 0;
        }
        (*d).scmd_cmd = cmd as u8;
        (*d).scmd_sd_len = sdlen as u8;
        (*d).scmd_rd_len = rdlen as u8;
        let mut i = 0;
        while i < sdlen {
            *(*d).scmd_sd.as_mut_ptr().add(i as usize) = *sdata.add(i as usize);
            i += 1;
        }
        if (*d).wait_flag != 0 {
            (*d).scmd_flag = 1;
            cdvdman_write_scmd(d);
        } else if v_query_intr() {
            while dmac_ch_get_chcr(3) & 0x100_0000 != 0 && (*d).wait_flag == 0 {}
            (*d).scmd_flag = 1;
            cdvdman_write_scmd(d);
        } else {
            (*d).scmd_flag = 0;
        }
        // Non-intr callers park the command for the CDVD interrupt
        // handler to execute; the port executes inline above when
        // wait_flag is set and otherwise polls scmd_flag (which the
        // interrupt-side completion sets via cdvdman_intr_cb).
        let mut delaybackoff: i32 = 1;
        let mut i: i32 = 0;
        while i < 500 {
            if (*d).scmd_flag != 0 {
                let n = (rdlen as usize).min(16);
                let mut j = 0;
                while j < n {
                    *rdata.add(j) = *(*d).scmd_rd.as_ptr().add(j);
                    j += 1;
                }
                if check_sef == 1 {
                    v_set_event((*d).scmd_evfid, 1);
                }
                return (*d).scmd_cmd as i32;
            }
            v_delay((1000 * delaybackoff) as u32);
            if (i & 1) != 0 && delaybackoff < 16 {
                delaybackoff *= 2;
            }
            i += delaybackoff;
        }
        (*d).scmd_flag = 1;
        if check_sef == 1 {
            v_set_event((*d).scmd_evfid, 1);
        }
        0
    }
}

/// `sceCdApplySCmd`: synchronous S command (upstream parks the
/// command when a read is in flight; ported via `set_prev_command`).
#[no_mangle]
pub extern "C" fn sceCdApplySCmd(cmd_num: u8, in_buff: *const c_void, in_size: u16, out_buff: *mut c_void) -> i32 {
    let r = set_prev_command(cmd_num as i32, in_buff as *const u8, in_size as i32, out_buff as *mut u8, 16, 1);
    (r != 0) as i32
}

/// `sceCdApplySCmd2` (upstream variant with a separate result size).
#[no_mangle]
pub extern "C" fn sceCdApplySCmd2(
    cmd_num: u8,
    in_buff: *const c_void,
    in_size: u32,
    out_buff: *mut c_void,
    out_size: u32,
) -> i32 {
    let r = set_prev_command(
        cmd_num as i32,
        in_buff as *const u8,
        in_size as i32,
        out_buff as *mut u8,
        out_size as i32,
        1,
    );
    (r != 0) as i32
}

/// `sceCdApplyNCmd`.
#[no_mangle]
pub extern "C" fn sceCdApplyNCmd(cmd_num: u8, in_buff: *const c_void, in_size: u16) -> i32 {
    (cdvdman_send_ncmd(cmd_num, in_buff as *const u8, in_size as i32, 0, core::ptr::null(), 1) >= 0) as i32
}

/// `sceCdRI` (read ID, scmd 0x12).
#[no_mangle]
pub extern "C" fn sceCdRI(buffer: *mut u8, status: *mut u32) -> i32 {
    let mut rdata = [0u8; 9];
    let retval = set_prev_command(0x12, core::ptr::null(), 0, rdata.as_mut_ptr(), 9, 1);
    unsafe {
        *status = rdata[0] as u32;
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), buffer, 8);
    }
    retval
}

/// `sceCdMV` (mechanism version, scmd 0x03/0x30 via the sender).
#[no_mangle]
pub extern "C" fn sceCdMV(buffer: *mut u8, status: *mut u32) -> i32 {
    let mut rdata = [0u8; 4];
    let wdata = [0x30u8];
    let retval = set_prev_command(0x03, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 4, 1);
    unsafe {
        *status = 0;
        core::ptr::copy_nonoverlapping(rdata.as_ptr(), buffer, 4);
    }
    if retval != 0 {
        1
    } else {
        0
    }
}

/// `M_NAME_UNKNOWN` bytes via an out-of-line accessor (keeps the
/// bulk-copy idiom — and its unpaired relocations — out).
#[inline(never)]
fn rm_name_byte(k: usize) -> u8 {
    static NAME: [u8; 15] = *b"M_NAME_UNKNOWN\0";
    NAME[k]
}

/// `sceCdRM` (read model name; falls back to `M_NAME_UNKNOWN`).
#[no_mangle]
pub extern "C" fn sceCdRM(buffer: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        *status = SCE_CD_ER_NO as u32;
        let mut mver = [0u8; 4];
        let mut mstat: u32 = 0;
        let mv = sceCdMV(mver.as_mut_ptr(), &mut mstat);
        let ver = (mver[3] as u32) | ((mver[2] as u32) << 8) | ((mver[1] as u32) << 16);
        if mv != 1 || ver < 0x10500 {
            let mut k = 0;
            while k < 15 {
                *buffer.add(k) = rm_name_byte(k);
                k += 1;
            }
            *buffer.add(15) = 0;
            *status |= 0x40;
            return 1;
        }
        let mut rdata = [0u8; 9];
        let wdata = [0u8];
        let retval = set_prev_command(0x07, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 9, 1);
        *status = rdata[0] as u32;
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), buffer, 8);
        retval
    }
}

/// `sceCdReadClock` (scmd 0x08; caches valid answers upstream).
#[no_mangle]
pub extern "C" fn sceCdReadClock(clock: *mut CdClock) -> i32 {
    unsafe {
        let d = data();
        let mut tmp = CdClock::default();
        let retval = set_prev_command(0x08, core::ptr::null(), 0, &mut tmp as *mut CdClock as *mut u8, 8, 1);
        tmp.pad = 0;
        tmp.month &= 0x7F;
        if retval != 0 && tmp.stat == 0 {
            (*d).clock = tmp;
            (*d).clk_flg = true;
            *clock = tmp;
        } else if (*d).clk_flg {
            *clock = (*d).clock;
        } else {
            *clock = CdClock {
                stat: tmp.stat,
                second: 7,
                minute: 6,
                hour: 5,
                pad: 0,
                day: 4,
                month: 3,
                year: 0,
            };
        }
        retval
    }
}

/// `sceCdRC`: read clock without touching the cache.
#[no_mangle]
pub extern "C" fn sceCdRC(clock: *mut CdClock) -> i32 {
    set_prev_command(0x08, core::ptr::null(), 0, clock as *mut u8, 8, 1)
}

/// `sceCdlLOCCD *sceCdIntToPos` (exact upstream formula).
#[no_mangle]
pub extern "C" fn sceCdIntToPos(i: u32, p: *mut CdlLocCd) -> *mut CdlLocCd {
    let v = i.wrapping_add(150);
    let sec = v % 75;
    unsafe {
        (*p).sector = (16 * ((sec / 10) as u8)) | ((sec % 10) as u8);
        let total_sec = v / 75;
        let s60 = total_sec % 60;
        (*p).second = (16 * (((s60 / 10) as u8))) | ((s60 % 10) as u8);
        let m60 = (total_sec / 60) % 60;
        (*p).minute = (16 * ((m60 / 10) as u8)) | ((m60 % 10) as u8);
    }
    p
}

/// `sceCdPosToInt` (exact upstream formula).
#[no_mangle]
pub extern "C" fn sceCdPosToInt(p: *const CdlLocCd) -> u32 {
    unsafe {
        let (m, s, f) = ((*p).minute, (*p).second, (*p).sector);
        let mins = 10 * (m >> 4) as u32 + (m & 0xF) as u32;
        let secs = 10 * (s >> 4) as u32 + (s & 0xF) as u32;
        let frames = 10 * (f >> 4) as u32 + (f & 0xF) as u32;
        (75 * (60 * mins + secs) + frames).wrapping_sub(150)
    }
}

/// `sceCdCallback`: install the user callback, return the previous.
#[no_mangle]
pub extern "C" fn sceCdCallback(function: Option<CdCbFunc>) -> Option<CdCbFunc> {
    unsafe {
        let d = data();
        let old = (*d).user_cb;
        (*d).user_cb = function;
        old
    }
}

/// `sceCdGetReadPos`.
#[no_mangle]
pub extern "C" fn sceCdGetReadPos() -> u32 {
    unsafe {
        let d = data();
        match (*d).cmdfunc {
            1 | 12 => dmac_ch_get_madr(3).wrapping_sub((*d).read_buf as u32),
            _ => {
                if (*d).read2_flag != 0 {
                    let sizes = [0x800u32, 0x918, 0x924, 0];
                    let idx = ((*d).pattern.max(0).min(3)) as usize;
                    (*d).read_ptr as u32 * sizes[idx as usize]
                } else {
                    0
                }
            }
        }
    }
}

/// `sceCdCtrlADout` (upstream: ADPCM output gate query).
#[no_mangle]
pub extern "C" fn sceCdCtrlADout(mode: i32, status: *mut u32) -> i32 {
    unsafe {
        *status = SCE_CD_ER_NO as u32;
        let _ = mode;
    }
    1
}

/// `sceCdPowerOff`.
#[no_mangle]
pub extern "C" fn sceCdPowerOff(status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        *status = SCE_CD_ER_NO as u32;
        let mut rdata = [0u8; 1];
        let retval = set_prev_command(0x0F, core::ptr::null(), 0, rdata.as_mut_ptr(), 1, 1);
        *status = rdata[0] as u32;
        if retval == 0 {
            (*d).power_flag = false;
            return 0;
        }
        (*d).power_flag = true;
    }
    1
}

/// `sceCdMmode`.
#[no_mangle]
pub extern "C" fn sceCdMmode(media: i32) -> i32 {
    unsafe { (*data()).mmode = media };
    1
}

/// `sceCdSetTimeout`.
#[no_mangle]
pub extern "C" fn sceCdSetTimeout(param: i32, timeout: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).wait_flag == 0 || (*d).read2_flag != 0 {
            return 0;
        }
    }
    match param {
        1 => {
            unsafe { (*data()).sync_timeout = timeout };
            1
        }
        2 => {
            unsafe { (*data()).stream_timeout = timeout };
            1
        }
        _ => 0,
    }
}

/// `sceCdDecSet`: no-op returning 1 in the non-DNAS build
/// (upstream too); the DNAS build records the key state and
/// programs DEV5 reg 0x3A (`CDVDreg_DEC`).
#[no_mangle]
pub extern "C" fn sceCdDecSet(enable_xor: u8, enable_shift: u8, shiftval: u8) -> i32 {
    #[cfg(feature = "dnas")]
    unsafe {
        (*data()).cd36key = enable_shift as i32 | shiftval as i32;
        wr8(
            0x3A,
            ((shiftval & 7) << 4)
                | (((enable_xor != 0) as u8) << 1)
                | ((enable_shift != 0) as u8),
        );
    }
    #[cfg(not(feature = "dnas"))]
    {
        let _ = (enable_xor, enable_shift, shiftval);
    }
    1
}

// --- DNAS variant (`CDVD_VARIANT_DNAS`, feature "dnas") ---
//
// The four exports below occupy `_retzero` slots in the default
// build's export table (same ordinals, upstream `exports.tab`
// pattern); in the default build they return 0 untouched,
// exactly like upstream `_retzero`.

/// `SCECdErCUD` (unsupported command for current disc).
const SCE_CD_ER_CUD: u32 = 0x14;
/// `SCECdErREADCF` (error setting command).
const SCE_CD_ER_READCF: u32 = 0xFD;
/// `SCECdStatSpin`.
const SCE_CD_STAT_SPIN: i32 = 2;
/// ROM ID base (`read_id_from_rom` source at 0xBFBF0000).
const ROM_ID_BASE: usize = 0xBFBF_0000;

/// 32 KiB scratch for the `sceCdDoesUniqueKeyExist` CD reads
/// (upstream reads into `g_cdvdman_ptoc`).
#[repr(C, align(64))]
struct KeyBuf([u8; 32768]);
static mut KEYBUF_: KeyBuf = KeyBuf([0; 32768]);

#[cfg(feature = "dnas")]
#[inline(always)]
fn rd16_dn(p: *const u8) -> u16 {
    unsafe { (*p as u16) | ((*p.add(1) as u16) << 8) }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn read_id_from_rom(mode: i32, buf: *mut i32) -> i32 {
    unsafe {
        let rom = ROM_ID_BASE as *const u8;
        let mut idinfo = [0i32; 0x20];
        let mut sum: i32 = 0;
        let mut i = 0usize;
        while i < 0x4000 {
            let w = rd_le32(rom.add(i * 4)) as i32;
            if i < 0x20 {
                *idinfo.as_mut_ptr().add(i) = w;
            }
            sum = sum.wrapping_add(w);
            i += 1;
        }
        if sum != 0 {
            return 0;
        }
        if mode != 0 {
            *buf = *idinfo.as_ptr().add(11);
        } else {
            *buf = *idinfo.as_ptr().add(2);
            *buf.add(1) = *idinfo.as_ptr().add(3);
        }
        1
    }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn query_boot_mode_6_nonzero() -> bool {
    unsafe {
        let bm = QueryBootMode(6);
        !bm.is_null() && (rd16_dn(bm as *const u8) & 0xFFFC) == 0x60
    }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn query_boot_mode_6_zero() -> bool {
    unsafe { QueryBootMode(6).is_null() }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn cdvdman_read_id(mode: i32, buf: *mut i32) -> i32 {
    unsafe {
        if query_boot_mode_6_nonzero() {
            if read_id_from_rom(mode, buf) != 0 && mode == 1 {
                if *buf == -1 {
                    *buf = 0x1A0002;
                }
                return 1;
            }
            return 0;
        }
        let mut id_val = [0u8; 8];
        if query_boot_mode_6_zero() {
            let mut id_result: u32 = 0;
            if sceCdRI(id_val.as_mut_ptr(), &mut id_result) == 0 || id_result != 0 {
                return 0;
            }
        } else {
            let d = data();
            if (*d).readid_time.lo == 0 && (*d).readid_time.hi == 0 {
                let mut sc = SysClock::default();
                GetSystemTime(&mut sc);
                (*d).readid_time = sc;
            }
            core::ptr::copy_nonoverlapping(
                &(*d).readid_time as *const SysClock as *const u8,
                id_val.as_mut_ptr(),
                8,
            );
        }
        if mode != 0 {
            *buf = (rd_le32(id_val.as_ptr()) >> 8) as i32;
        } else {
            *buf = (id_val[0] as i32) | 0x8004600;
            *buf.add(1) = rd_le32(id_val.as_ptr().add(4)) as i32;
        }
        1
    }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn cdvdman_ncmd_sender_0c(arg1: i32, arg2: u32, arg3: u32) -> i32 {
    unsafe {
        let mut ndata = [0u8; 7];
        ndata[1] = (arg2 != 0) as u8;
        ndata[0] = arg1 as u8;
        ndata[2] = ((arg2 >> 8) != 0) as u8;
        *(ndata.as_mut_ptr().add(3) as *mut u32) = if arg1 == 0 { arg3 } else { 0 };
        (cdvdman_send_ncmd(0x0C, ndata.as_ptr(), 7, 0, core::ptr::null(), 1) >= 0) as i32
    }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn read_disk_id_impl(id: *mut u32) -> i32 {
    unsafe {
        core::ptr::write_bytes(id as *mut u8, 0, 5);
        match sceCdGetDiskType() {
            SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_PS2DVD => {}
            _ => return 0,
        }
        let mut rmode = CdRMode {
            trycount: 0,
            spindlctrl: 0x12,
            datapattern: 0,
            pad: 0,
        };
        let mut sectbuf = [0u8; 0x800];
        sceCdRead0(
            0x4B,
            1,
            sectbuf.as_mut_ptr() as *mut c_void,
            &mut rmode,
            0,
            core::ptr::null_mut(),
        );
        sceCdSync(3);
        if cdvdman_ncmd_sender_0c(0, 0, 0x4B) == 0 {
            return 0;
        }
        sceCdSync(3);
        if (*data()).last_error != 0 {
            return 0;
        }
        let mut efbits: u32 = 0;
        WaitEventFlag((*data()).scmd_evfid, 1, WEF_AND, &mut efbits);
        if rd8(0x38) & 4 == 0 {
            v_set_event((*data()).scmd_evfid, 1);
            return 0;
        }
        let keyxor = rd8(0x39);
        let mut i = 0usize;
        while i < 5 {
            *(id as *mut u8).add(i) = rd8(0x30 + i) ^ keyxor;
            i += 1;
        }
        v_set_event((*data()).scmd_evfid, 1);
        1
    }
}

#[cfg(feature = "dnas")]
#[inline(never)]
fn does_unique_key_exist_impl(status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        if !(*d).cd_inited {
            *status = SCE_CD_ER_CUD;
            return 0;
        }
        *status = 0;
        let is_cd = match sceCdGetDiskType() {
            SCE_CD_PS2CD | SCE_CD_PS2CDDA => 1,
            SCE_CD_PS2DVD => 0,
            _ => {
                *status = SCE_CD_ER_CUD;
                return 0;
            }
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        if (*d).stream_flag != 0 || (*d).read2_flag != 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            return 0;
        }
        if sceCdStatus() & SCE_CD_STAT_SPIN != 0 {
            CpuResumeIntr(state);
        } else {
            wr8(0x07, 1);
            CpuResumeIntr(state);
            sceCdSync(3);
        }
        let mut rmode = CdRMode {
            trycount: 0,
            spindlctrl: 0x12,
            datapattern: 0,
            pad: 0,
        };
        let kbuf = core::hint::black_box(core::ptr::addr_of_mut!(KEYBUF_)) as *mut u8;
        if is_cd != 0 {
            let mut i = 0u32;
            while i < 20 {
                CpuSuspendIntr(&mut state);
                sceCdRead0(
                    0x4B + (0x10 * i),
                    0x10,
                    kbuf as *mut c_void,
                    &mut rmode,
                    0,
                    core::ptr::null_mut(),
                );
                CpuResumeIntr(state);
                sceCdSync(3);
                i += 1;
            }
        } else {
            CpuSuspendIntr(&mut state);
            sceCdRead0(0x4B, 1, kbuf as *mut c_void, &mut rmode, 0, core::ptr::null_mut());
            CpuResumeIntr(state);
        }
        let mut efbits: u32 = 0;
        WaitEventFlag((*d).scmd_evfid, 1, WEF_AND, &mut efbits);
        CpuSuspendIntr(&mut state);
        if (*d).stream_flag != 0 || (*d).read2_flag != 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        let mut ndata = [0u8; 7];
        ndata[3] = 0x4B;
        if cdvdman_send_ncmd(0x0C, ndata.as_ptr(), 7, 0, core::ptr::null(), 1) < 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        CpuResumeIntr(state);
        sceCdSync(3);
        if (*d).last_error != 0 {
            *status = (*d).last_error as u32;
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        let reg038 = rd8(0x38);
        v_set_event((*d).scmd_evfid, 1);
        ((reg038 & 5) == 5) as i32
    }
}

/// `sceCdReadGUID` (DNAS build; `_retzero` semantics otherwise).
#[no_mangle]
pub extern "C" fn sceCdReadGUID(guid: *mut u64) -> i32 {
    #[cfg(feature = "dnas")]
    {
        cdvdman_read_id(0, guid as *mut i32)
    }
    #[cfg(not(feature = "dnas"))]
    {
        let _ = guid;
        0
    }
}

/// `sceCdReadModelID` (DNAS build; `_retzero` semantics otherwise).
#[no_mangle]
pub extern "C" fn sceCdReadModelID(id: *mut u32) -> i32 {
    #[cfg(feature = "dnas")]
    {
        cdvdman_read_id(1, id as *mut i32)
    }
    #[cfg(not(feature = "dnas"))]
    {
        let _ = id;
        0
    }
}

/// `sceCdReadDiskID` (DNAS build; `_retzero` semantics otherwise).
#[no_mangle]
pub extern "C" fn sceCdReadDiskID(id: *mut u32) -> i32 {
    #[cfg(feature = "dnas")]
    {
        read_disk_id_impl(id)
    }
    #[cfg(not(feature = "dnas"))]
    {
        let _ = id;
        0
    }
}

/// `sceCdDoesUniqueKeyExist` (DNAS build; `_retzero` semantics otherwise).
#[no_mangle]
pub extern "C" fn sceCdDoesUniqueKeyExist(status: *mut u32) -> i32 {
    #[cfg(feature = "dnas")]
    {
        does_unique_key_exist_impl(status)
    }
    #[cfg(not(feature = "dnas"))]
    {
        let _ = status;
        0
    }
}

/// `sceGetFsvRbuf`.
#[no_mangle]
pub extern "C" fn sceGetFsvRbuf() -> *mut c_void {
    fsvrbuf_ptr() as *mut c_void
}

/// `sceCdstm0Cb`: install the stream chunk-0 callback.
#[no_mangle]
pub extern "C" fn sceCdstm0Cb(p: Option<CdstmCb>) -> i32 {
    unsafe {
        (*data()).stm0_cb = p;
    }
    1
}

/// `sceCdstm1Cb`: install the stream chunk-1 callback.
#[no_mangle]
pub extern "C" fn sceCdstm1Cb(p: Option<CdstmCb>) -> i32 {
    unsafe {
        (*data()).stm1_cb = p;
    }
    1
}

// --- TOC ---

/// `cdvdman_readtoc` (upstream): readtoc N-command (0x09) with
/// DMA3 into `toc`.
#[inline(never)]
fn cdvdman_readtoc(toc: *mut u8, param: i32, func: i32) -> i32 {
    unsafe {
        let (howto, blkwords, blkcount, ndata0): (u16, u16, u16, u8) = match sceCdGetDiskType() {
            SCE_CD_PS2DVD | 0xFC | 0xFE => (132, 4, 129, param as u8),
            SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_CDDA => (128, 32, 8, 0),
            _ => return 0,
        };
        let dma3_param = Dma3Param {
            blkwords,
            blkcount,
            maddress: toc as *mut c_void,
            callback: None,
            csectors: 0,
            howto,
            msectors: 0,
        };
        let ndata = [ndata0];
        if cdvdman_send_ncmd(0x09, ndata.as_ptr(), 1, func, &dma3_param, 1) < 0 {
            return 0;
        }
        sceCdSync(3);
        let last_err = sceCdGetError();
        (last_err == SCE_CD_ER_NO) as i32
    }
}

/// `sceCdGetToc`.
#[no_mangle]
pub extern "C" fn sceCdGetToc(toc: *mut u8) -> i32 {
    cdvdman_readtoc(toc, 0, 15)
}

/// `sceCdGetToc2` (upstream export alias path with param).
#[no_mangle]
pub extern "C" fn sceCdGetToc2(toc: *mut u8, param: i32) -> i32 {
    cdvdman_readtoc(toc, param, 15)
}


// --- Stream API (upstream sceCdSt*, simplified over Read0) ---

/// `sceCdStInit`.
#[no_mangle]
pub extern "C" fn sceCdStInit(bufmax: u32, bankmax: u32, _buffer: *mut c_void) -> i32 {
    unsafe {
        let d = data();
        (*d).st_bufmax = bufmax;
        (*d).st_bankmax = bankmax;
        (*d).st_active = false;
    }
    1
}

/// `sceCdStStart`.
#[no_mangle]
pub extern "C" fn sceCdStStart(lbn: u32, _mode: *mut CdRMode) -> i32 {
    unsafe {
        let d = data();
        (*d).st_lsn = lbn;
        (*d).st_active = true;
        (*d).st_paused = false;
    }
    1
}

/// `sceCdStSeek`.
#[no_mangle]
pub extern "C" fn sceCdStSeek(lbn: u32) -> i32 {
    unsafe {
        (*data()).st_lsn = lbn;
    }
    1
}

/// `sceCdStSeekF`.
#[no_mangle]
pub extern "C" fn sceCdStSeekF(lsn: u32) -> i32 {
    sceCdStSeek(lsn)
}

/// `sceCdStStop`.
#[no_mangle]
pub extern "C" fn sceCdStStop() -> i32 {
    unsafe {
        (*data()).st_active = false;
    }
    1
}

/// `sceCdStPause`.
#[no_mangle]
pub extern "C" fn sceCdStPause() -> i32 {
    unsafe {
        (*data()).st_paused = true;
    }
    0
}

/// `sceCdStResume`.
#[no_mangle]
pub extern "C" fn sceCdStResume() -> i32 {
    unsafe {
        (*data()).st_paused = false;
    }
    0
}

/// `sceCdStStat`.
#[no_mangle]
pub extern "C" fn sceCdStStat() -> i32 {
    unsafe {
        let d = data();
        if !(*d).st_active {
            0
        } else if (*d).st_paused {
            // upstream SCECdStreamStatPause is rare here; use the
            // documented enum value via the header constants.
            1
        } else {
            2
        }
    }
}

/// `sceCdStRead`: sequential stream read at the stream position.
#[no_mangle]
pub extern "C" fn sceCdStRead(sectors: u32, buffer: *mut u32, mode: u32, error: *mut u32) -> i32 {
    unsafe {
        let d = data();
        let mut rmode = CdRMode {
            trycount: 0,
            spindlctrl: 0,
            datapattern: 0,
            pad: 0,
        };
        if (*d).st_active && !(*d).st_paused {
            if sceCdRead0((*d).st_lsn, sectors, buffer as *mut c_void, &mut rmode, 0, core::ptr::null_mut()) == 0 {
                *error = 1;
                return 0;
            }
            sceCdSync(0);
            sceCdSync(3);
            (*d).st_lsn = (*d).st_lsn.wrapping_add(sectors);
            *error = 0;
            let _ = mode;
            return 1;
        }
        *error = 1;
    }
    0
}

// --- sceCdSC (upstream internal command dispatcher) ---

/// `sceCdSC`: internal codes used by clients and by this module;
/// unknown codes return 0 (upstream logs "Not found").
#[no_mangle]
pub extern "C" fn sceCdSC(code: i32, param: *mut i32) -> i32 {
    unsafe {
        let d = data();
        match code {
            -14 => {
                *param = d as i32;
                0xFF
            }
            -25 => (*d).scmd_evfid,
            -13 => {
                let boot_mode = QueryBootMode(4);
                let mode_byte = if boot_mode.is_null() {
                    0xFF
                } else {
                    *boot_mode as u8
                };
                match mode_byte {
                    0 | 1 | 2 => (*d).mmode = 0xFF,
                    3 => (*d).mmode = 1,
                    _ => {}
                }
                1
            }
            -12 => match sceCdGetDiskType() {
                SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA => {
                    ((*d).mmode == 1 || (*d).mmode == 0xFF) as i32
                }
                SCE_CD_PS2DVD => ((*d).mmode == 2 || (*d).mmode == 0xFF) as i32,
                SCE_CD_CDDA => ((*d).mmode == 0xFF) as i32,
                _ => 0,
            },
            -11 => (*d).intr_evfid,
            -10 => {
                let mut efbits: u32 = 0;
                if *param != 0 {
                    v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                } else {
                    v_set_event((*d).fio_fsv_evfid, 1);
                }
                (*d).ee_rpc_fno = *param;
                (*d).ee_rpc_fno
            }
            -9 => {
                // module version word (_irx_id.v, 2.38 upstream build
                // packs (major<<8)|minor); use ours (2,38).
                ((2 << 8) | 38) as i32
            }
            -8 => {
                (*d).spinctl = *param;
                1
            }
            -4 => (*d).cd36key,
            -3 => (*d).read2_flag,
            -2 => {
                (*d).last_error = *param as u8;
                (*d).last_error as i32
            }
            -1 | 0 | 1 | 2 => {
                *param = (*d).last_error as i32;
                if code != -1 {
                    (*d).stream_flag = code;
                }
                (*d).stream_flag
            }
            -26 => {
                // poffsim query: *param = callback, return userdata (upstream 0xFFFFFFE6)
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                *param = (*d).poff_cb as i32;
                let ud = (*d).poff_userdata as i32;
                CpuResumeIntr(state);
                ud
            }
            _ => 0,
        }
    }
}

// --- disc_read + ISO9660 walk (simplified CD_newmedia/CD_cachefile) ---

/// Read `size` bytes at sector `loc` into `buffer` (2048-byte
/// sectors); 1 on success. Single-layer only (upstream devolves to
/// the layer-1 offset for DVD9).
#[inline(never)]
fn disc_read(size: i32, loc: i32, buffer: *mut c_void, _layer: i32) -> i32 {
    if size <= 0 || loc < 0 {
        return 0;
    }
    let mut mode = CdRMode {
        trycount: 0,
        spindlctrl: 1,
        datapattern: 0,
        pad: 0,
    };
    let sectors = ((size as u32) + 2047) / 2048;
    if sceCdRead0(loc as u32, sectors, buffer, &mut mode, 0, core::ptr::null_mut()) == 0 {
        return 0;
    }
    sceCdSync(0);
    sceCdSync(3);
    1
}

/// Little-endian 32-bit from a 4-byte buffer (no alignment needs).
#[inline(always)]
fn rd_le32(p: *const u8) -> u32 {
    unsafe {
        (*p as u32)
            | ((*p.add(1) as u32) << 8)
            | ((*p.add(2) as u32) << 16)
            | ((*p.add(3) as u32) << 24)
    }
}

/// Both-endian extent from an ISO9660 dirent (LE half).
#[inline(always)]
fn iso_extent(p: *const u8) -> u32 {
    rd_le32(p)
}
/// Both-endian size from an ISO9660 dirent (LE half).
#[inline(always)]
fn iso_size(p: *const u8) -> u32 {
    rd_le32(p)
}

/// Load the PVD root directory record; 1 on success.
#[inline(never)]
fn iso_load_root() -> i32 {
    unsafe {
        let d = data();
        let mut sect = [0u8; 2048];
        if disc_read(2048, 16, sect.as_mut_ptr() as *mut c_void, 0) == 0 {
            return 0;
        }
        if sect[1] != b'C' || sect[2] != b'D' || sect[3] != b'0' || sect[4] != b'0' || sect[5] != b'1' {
            return 0;
        }
        let root = sect.as_ptr().add(156);
        (*d).root_extent = iso_extent(root.add(2));
        (*d).root_size = iso_size(root.add(10));
    }
    1
}

/// One ISO dirent result.
struct IsoEnt {
    file: CdlFile,
    is_dir: bool,
    extent: u32,
    size: u32,
}

/// Fill a `CdlFile` (and extents) from a dirent at `rec`.
#[inline(never)]
fn iso_fill(rec: *const u8, out_file: bool, ent: &mut IsoEnt) {
    unsafe {
        let name_len = *rec.add(32) as usize;
        ent.extent = iso_extent(rec.add(2));
        ent.size = iso_size(rec.add(10));
        ent.is_dir = *rec.add(25) & 2 != 0;
        if out_file {
            ent.file.lsn = ent.extent;
            ent.file.size = ent.size;
            let year = (*rec.add(18) as u32) + 1900;
            ent.file.date = [
                0,
                *rec.add(23),
                *rec.add(22),
                *rec.add(21),
                *rec.add(20),
                *rec.add(19),
                (year & 0xFF) as u8,
                (year >> 8) as u8,
            ];
            let n = name_len.min(15);
            core::ptr::copy_nonoverlapping(rec.add(33), ent.file.name.as_mut_ptr(), n);
            ent.file.name[n] = 0;
            // strip ";version" and a trailing '.' like upstream naming
            let mut k = 0usize;
            while k < n {
                let c = ent.file.name[k];
                if c == b';' {
                    ent.file.name[k] = 0;
                    break;
                }
                k += 1;
            }
            let mut k = 0usize;
            let mut last = 0usize;
            while k < 16 && ent.file.name[k] != 0 {
                last = k;
                k += 1;
            }
            if k > 0 && ent.file.name[last] == b'.' {
                ent.file.name[last] = 0;
            }
        }
    }
}

/// Find `seg` (NUL-terminated, at most 12 significant chars) in the
/// directory at (`extent`, `size`); on hit fill `ent`. Name compare
/// is `strncmp(..., 12)` upstream; we compare the segment bytes
/// against the dirent name (also stripped of `;ver`).
#[inline(never)]
fn iso_find_in_dir(extent: u32, size: u32, seg: *const u8, seg_len: usize, ent: &mut IsoEnt) -> i32 {
    unsafe {
        let d = data();
        let mut offset: u32 = 0;
        let sect_ptr = (*d).iso_sect.as_mut_ptr();
        while offset < size {
            let lsn = extent + offset / 2048;
            if (*d).iso_sect_lsn != lsn as i32 {
                if disc_read(2048, lsn as i32, sect_ptr as *mut c_void, 0) == 0 {
                    return 0;
                }
                (*d).iso_sect_lsn = lsn as i32;
            }
            let in_sect = (offset % 2048) as usize;
            let rec = sect_ptr.add(in_sect);
            let reclen = *rec as u32;
            if reclen == 0 {
                offset += 2048 - (offset % 2048);
                continue;
            }
            if reclen < 33 {
                return 0;
            }
            let name_len = *rec.add(32) as usize;
            if name_len == seg_len {
                let dname = rec.add(33);
                let mut same = true;
                let mut k = 0;
                while k < seg_len {
                    if *dname.add(k) != *seg.add(k) {
                        same = false;
                        break;
                    }
                    k += 1;
                }
                if same {
                    iso_fill(rec, true, ent);
                    return 1;
                }
            }
            offset += reclen;
        }
    }
    0
}

/// Resolve a `\`-prefixed path to a file entry (upstream
/// `CdSearchFileInner`). Depth is capped at 8 like upstream.
#[inline(never)]
fn iso_search_file(fp: *mut CdlFile, name: *const u8) -> i32 {
    unsafe {
        let d = data();
        if iso_load_root() == 0 {
            return 0;
        }
        if *name != b'\\' {
            return 0;
        }
        let mut extent = (*d).root_extent;
        let mut size = (*d).root_size;
        let mut seg_buf = [0u8; 32];
        let mut depth = 0;
        let mut i = 1usize; // skip leading backslash
        let mut last_seg = [0u8; 32];
        let mut last_len = 0usize;
        loop {
            // collect one segment
            let mut len = 0usize;
            while *name.add(i + len) != 0 && *name.add(i + len) != b'\\' {
                if len < 31 {
                    seg_buf[len] = *name.add(i + len);
                }
                len += 1;
            }
            if len == 0 {
                break;
            }
            last_seg[..len.min(32)].copy_from_slice(&seg_buf[..len.min(32)]);
            last_len = len;
            depth += 1;
            if depth > 8 {
                return 0;
            }
            let is_last = *name.add(i + len) == 0;
            let mut ent = IsoEnt {
                file: CdlFile::default(),
                is_dir: false,
                extent: 0,
                size: 0,
            };
            if iso_find_in_dir(extent, size, seg_buf.as_ptr(), len.min(31), &mut ent) == 0 {
                return 0;
            }
            if is_last {
                *fp = ent.file;
                return 1;
            }
            if !ent.is_dir {
                return 0;
            }
            extent = ent.extent;
            size = ent.size;
            i += len + 1;
        }
        let _ = last_seg;
        let _ = last_len;
    }
    0
}

/// `sceCdSearchFile`.
#[no_mangle]
pub extern "C" fn sceCdSearchFile(file: *mut CdlFile, name: *const u8) -> i32 {
    iso_search_file(file, name)
}

/// `sceCdLayerSearchFile` (`cdvdman.c`): resolve through the path table.
#[no_mangle]
pub extern "C" fn sceCdLayerSearchFile(file: *mut CdlFile, name: *const u8, layer: i32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if file.is_null() {
            return 0;
        }
        v_wait_event((*d).sfile_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let result = CdSearchFileInner(file as *mut FiletblEntry, name, layer);
        v_set_event((*d).sfile_evfid, 1);
        result
    }
}

/// `sceCdReadDvdDualInfo`: real detection transliterated from
/// upstream `DvdDual_infochk` (non-XOSD form): cached after the
/// first successful TOC read; `on_dual` = opo/para flag
/// nonzero, `layer1_start` from `cdvdman_l1start` over the raw
/// TOC. Deviations: the `mediactl(4)` disc-change gating is
/// replaced by the one-shot cache (a disc swap is not detected
/// until module reload), and the dual-layer *emulation* branch
/// is not ported. Seek-time layer adaptation
/// (`sceCdLsnDualChg`) is NOT ported — see crate docs.
#[no_mangle]
pub extern "C" fn sceCdReadDvdDualInfo(on_dual: *mut i32, layer1_start: *mut u32) -> i32 {
    unsafe {
        if on_dual.is_null() || layer1_start.is_null() {
            return 0;
        }
        *on_dual = 0;
        *layer1_start = 0;
        if cdvdman_isdvd() == 0 {
            return 1;
        }
        let d = data();
        if (*d).dual_opo != -1 {
            *on_dual = ((*d).dual_opo != 0) as i32;
            *layer1_start = (*d).dual_layer1;
            return 1;
        }
        let toc = (*d).ptoc.as_mut_ptr();
        if cdvdman_readtoc(toc, 0, 15) == 0 {
            (*d).dual_opo = -1;
            return 0;
        }
        let b14 = *toc.add(14);
        let opo: i32 = if b14 & 0x60 != 0 {
            if b14 & 0x10 != 0 {
                2
            } else {
                1
            }
        } else {
            0
        };
        let l1 = ((*toc.add(23)) as u32)
            .wrapping_add(((*toc.add(22)) as u32) << 8)
            .wrapping_add(((*toc.add(21)) as u32) << 16)
            .wrapping_sub(0x30000)
            .wrapping_add(1);
        (*d).dual_opo = opo;
        (*d).dual_layer1 = l1;
        *on_dual = (opo != 0) as i32;
        *layer1_start = l1;
        1
    }
}


// --- `sceCdPOffCallback` ---

/// Power-off callback registration (upstream stores func+userdata).
#[no_mangle]
pub extern "C" fn sceCdPOffCallback(
    func: Option<extern "C" fn(*mut c_void)>,
    userdata: *mut c_void,
) -> *mut c_void {
    unsafe {
        let d = data();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let old_cb = (*d).poff_cb;
        (*d).poff_cb = match func {
            Some(f) => f as usize as u32,
            None => 0,
        };
        (*d).poff_userdata = userdata as u32;
        CpuResumeIntr(state);
        old_cb as *mut c_void
    }
}

// --- driver init (upstream cdrom_init + cdvdman_init, lite) ---

#[inline(never)]
fn create_ef(attr: u32) -> i32 {
    let ev = IopEvent {
        attr,
        option: 0,
        bits: 0,
    };
    unsafe { CreateEventFlag(core::ptr::addr_of!(ev) as *const c_void) }
}

#[inline(never)]
fn cdvdman_initcfg() -> i32 {
    let mut m_version = [0u8; 5];
    let mut tries = 0;
    while tries <= 100 {
        let mut eflag: u32 = 0;
        let r = sceCdMV(m_version.as_mut_ptr(), &mut eflag);
        if r == 0 {
            v_delay(2000);
            tries += 1;
            continue;
        }
        let mvored = (m_version[3] as u32) | ((m_version[2] as u32) << 8) | ((m_version[1] as u32) << 16);
        unsafe { (*data()).minver_10700 = mvored >= 0x10700 };
        unsafe { (*data()).minver_20400 = mvored >= 0x20400 };
        return 1;
    }
    0
}

/// Register interrupt handlers and reset the drive (lite port of
/// upstream `cdvdman_init`).
#[inline(never)]
fn cdvdman_init() {
    unsafe {
        let d = data();
        (*d).user_cb = None;
        (*d).cmdfunc = 0;
        (*d).drive_intr_req = false;
        let self_p = d as *mut c_void;
        RegisterIntrHandler(IRQ_CDVD, 1, intrh_cdrom as *const c_void, self_p);
        RegisterIntrHandler(IRQ_DMA_CDVD, 1, intrh_dma_3 as *const c_void, self_p);
        EnableIntr(IRQ_CDVD);
        let mut unused: i32 = 0;
        sceCdSC(0xFFFF_FFF3u32 as i32, &mut unused);
        dmac_set_dpcr(dmac_get_dpcr() | 0x8000);
        dmac_ch_set_chcr(3, 0);
        if rd8(REG_PWOFF) & 0x04 != 0 {
            wr8(REG_PWOFF, 0x04);
        }
        if rd8(REG_PWOFF) & 0x01 != 0 {
            wr8(REG_PWOFF, 0x01);
        }
        let mut clock = CdClock::default();
        let r = sceCdReadClock(&mut clock);
        (*d).clk_flg = r != 0 && clock.stat == 0;
        (*d).tray_is_open = rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 == 0;
        cdvdman_initcfg();
    }
}

/// `sceCdInit` modes (`SCECdINIT` = 0, `SCECdEXIT` = 5).
#[no_mangle]
pub extern "C" fn sceCdInit(mode: i32) -> i32 {
    unsafe {
        let d = data();
        if mode == 5 {
            (*d).cd_inited = false;
            sceCdBreak();
            sceCdSync(3);
            let _ = cdvdman_send_ncmd(0x06, core::ptr::null(), 0, 6, core::ptr::null(), 0);
            sceCdSync(0);
            let mut oldstate: i32 = 0;
            DisableIntr(IRQ_CDVD);
            ReleaseIntrHandler(IRQ_CDVD, intrh_cdrom as *const c_void, d as *mut c_void);
            DisableIntr(IRQ_DMA_CDVD);
            ReleaseIntrHandler(IRQ_DMA_CDVD, intrh_dma_3 as *const c_void, d as *mut c_void);
        } else {
            (*d).read2_flag = 0;
            (*d).dec_state = false;
            (*d).dec_shift = 0;
            let _ = sceCdDecSet(0, 0, 0);
            cdvdman_init();
            (*d).cd_inited = true;
            if mode == 0 {
                let mut ready = 0i32;
                while ready & 0xC0 != 0x40 {
                    ready = sceCdDiskReady(8);
                    v_delay(10000);
                }
            }
        }
        (*d).wait_flag = 1;
        (*d).scmd_flag = 1;
        (*d).last_error = SCE_CD_ER_NO as u8;
        (*d).spinctl = -1;
        v_set_event((*d).intr_evfid, 0x29);
        v_set_event((*d).ncmd_evfid, 1);
        v_set_event((*d).scmd_evfid, 1);
        v_set_event((*d).sfile_evfid, 1);
    }
    1
}

/// `cdvdman_termcall` export: stop the drive on termination when
/// `with_stop` is set (upstream also releases the library).
#[no_mangle]
pub extern "C" fn cdvdman_termcall(with_stop: i32) -> i32 {
    if with_stop != 0 {
        let _ = sceCdStop();
    }
    0
}


// --- ISO9660 directory/path tables (upstream CD_newmedia/CD_cachefile) ---

/// `strcmp` equality (`sysclib`).
unsafe fn str_eq_c(a: *const u8, b: *const u8) -> bool {
    let mut i = 0;
    loop {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return false;
        }
        if ca == 0 {
            return true;
        }
        i += 1;
    }
}

/// `strncmp` equality (`sysclib`).
unsafe fn str_neq(a: *const u8, b: *const u8, n: usize) -> bool {
    let mut i = 0;
    while i < n {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return false;
        }
        if ca == 0 {
            return true;
        }
        i += 1;
    }
    true
}

/// `cdvdman_cmpname` (`cdvdman.c`).
fn cdvdman_cmpname(p: *const u8, q: *const u8) -> i32 {
    unsafe { (!str_neq(p, q, 12)) as i32 }
}

/// `cdvdman_cdfname` (`cdvdman.c`): append `;1` unless the name already
/// ends in `;` or `1`. Returns 1 when it appended.
fn cdvdman_cdfname(filename: *mut u8) -> i32 {
    unsafe {
        let mut len = 0usize;
        while *filename.add(len) != 0 {
            len += 1;
        }
        if len >= 3 && !(*filename.add(len - 2) != b';' && *filename.add(len - 1) != b'1') {
            return 0;
        }
        *filename.add(len) = b';';
        *filename.add(len + 1) = b'1';
        *filename.add(len + 2) = 0;
        1
    }
}

/// `cdvdman_finddir` (`cdvdman.c`).
fn cdvdman_finddir(target_parent: i32, target_name: *const u8) -> i32 {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < (*d).dirtbl.len() && (*d).dirtbl[i].m_parent != 0 {
            if (*d).dirtbl[i].m_parent == target_parent
                && str_eq_c(target_name, (*d).dirtbl[i].m_name.as_ptr())
            {
                return i as i32 + 1;
            }
            i += 1;
        }
        -1
    }
}

/// `cdvdman_mediactl` (`cdvdman.c`).
fn cdvdman_mediactl(code: i32) -> i32 {
    unsafe {
        let d = data();
        let mut rdata: [u8; 1] = [0];
        let mut efbits: u32 = 0;
        if v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        let reg_00b_tmp_1 = (rd8(0x0B) as i32) & SCE_CD_STAT_SHELL_OPEN;
        let mut retval;
        if reg_00b_tmp_1 == (*d).chmedia {
            retval = 0;
            if (*d).chflags[code as usize] != 0 {
                (*d).chflags[code as usize] = 0;
                retval = 1;
            }
        } else {
            let mut i = 0;
            while i < (*d).chflags.len() {
                (*d).chflags[i] = (i as i32 != code) as i32;
                i += 1;
            }
            retval = 1;
        }
        if ((rd8(0x0A) as i32) & SCE_CD_STAT_SHELL_OPEN) != reg_00b_tmp_1 {
            while set_prev_command(0x05, core::ptr::null(), 0, rdata.as_mut_ptr(), 1, 0) == 0
                || rdata[0] != 0
            {
                v_delay(4000);
            }
        }
        (*d).chmedia = (rd8(0x0B) as i32) & 1;
        v_set_event((*d).scmd_evfid, 1);
        retval
    }
}

/// `CD_newmedia` (`cdvdman.c`): load the ISO9660 path table.
///
/// Deviation: the path-table cache reset (`g_cdvdman_pathtbl` and the
/// cache bookkeeping) is not ported yet, so only the dirtbl load is
/// done here.
fn CD_newmedia(arg: i32) -> i32 {
    unsafe {
        let d = data();
        let disk_type = sceCdGetDiskType();

        (*d).fs_layer = arg;
        match disk_type {
            SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_PS2DVD => {}
            _ => {
                
                return 0;
            }
        }
        (*d).fs_base2 = 0;
        if disk_type == SCE_CD_PS2DVD {
            let mut on_dual: i32 = 0;
            let mut layer1: u32 = 0;
            if sceCdReadDvdDualInfo(&mut on_dual, &mut layer1) == 0 {
                
                return 0;
            }
            (*d).fs_base2 = if arg != 0 { layer1 } else { 0 };
        }
        if disc_read(
            1,
            ((*d).fs_base2 + 0x10) as i32,
            (*d).fs_rbuf.as_mut_ptr() as *mut c_void,
            arg,
        ) != 1
        {
            
            return 0;
        }
        if !str_neq((*d).fs_rbuf.as_ptr().add(1), b"CD001".as_ptr(), 5) {
            
            return 0;
        }
        let ptsector: u32 = match disk_type {
            SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA => {
                rd_le32((*d).fs_rbuf.as_ptr().add(140))
            }
            _ => 257,
        };
        if disc_read(
            1,
            ((*d).fs_base2 as i32) + ptsector as i32,
            (*d).fs_rbuf.as_mut_ptr() as *mut c_void,
            arg,
        ) != 1
        {
            
            return 0;
        }
        let mut i = 0usize;
        let mut path_cur = (*d).fs_rbuf.as_ptr();
        let end = (*d).fs_rbuf.as_ptr().add((*d).fs_rbuf.len());
        while i < (*d).dirtbl.len() && path_cur < end && *path_cur != 0 {
            let name_len = *path_cur as usize;
            (*d).dirtbl[i].m_extent = rd_le32(path_cur.add(2)) as i32;
            (*d).dirtbl[i].m_number = i as i32;
            (*d).dirtbl[i].m_parent = (*path_cur.add(6) as i32) | ((*path_cur.add(7) as i32) << 8);
            core::ptr::copy_nonoverlapping(path_cur.add(8), (*d).dirtbl[i].m_name.as_mut_ptr(), name_len);
            (*d).dirtbl[i].m_name[name_len] = 0;
            i += 1;
            path_cur = path_cur.add(name_len + (name_len & 1) + 8);
        }
        if i < (*d).dirtbl.len() {
            (*d).dirtbl[i].m_parent = 0;
        }
        (*d).fs_cdsec = 0;
        (*d).fs_layer = arg;
        1
    }
}

/// `CD_cachefile` (`cdvdman.c`): load one directory sector into the file
/// table.
fn CD_cachefile(dsec: i32, layer: i32) -> i32 {
    unsafe {
        let d = data();
        if dsec == (*d).fs_cdsec {
            return 1;
        }
        let loc = (*d).dirtbl[(dsec - 1) as usize].m_extent
            + if layer != 0 { (*d).fs_base2 as i32 } else { 0 };
        if disc_read(1, loc, (*d).fs_rbuf.as_mut_ptr() as *mut c_void, layer) != 1 {
            
            (*d).fs_cdsec = 0;
            return 0;
        }
        let mut i = 0usize;
        let mut dirent = (*d).fs_rbuf.as_ptr();
        let end = (*d).fs_rbuf.as_ptr().add((*d).fs_rbuf.len());
        while i < (*d).filetbl.len() && dirent < end {
            if *dirent == 0 {
                break;
            }
            let ent = (*d).filetbl.as_mut_ptr().add(i);
            (*ent).m_file_struct.lsn = rd_le32(dirent.add(2));
            (*ent).m_file_struct.size = rd_le32(dirent.add(10));
            let file_year = *dirent.add(18) as i32 + 1900;
            (*ent).m_file_struct.date[7] = (file_year >> 8) as u8;
            (*ent).m_file_struct.date[6] = file_year as u8;
            (*ent).m_file_struct.date[5] = *dirent.add(19);
            (*ent).m_file_struct.date[4] = *dirent.add(20);
            (*ent).m_file_struct.date[3] = *dirent.add(21);
            (*ent).m_file_struct.date[2] = *dirent.add(22);
            (*ent).m_file_struct.date[1] = *dirent.add(23);
            (*ent).m_flags = *dirent.add(25) as i32;
            match i {
                0 => {
                    (*ent).m_file_struct.name[0] = b'.';
                    (*ent).m_file_struct.name[1] = 0;
                }
                1 => {
                    (*ent).m_file_struct.name[0] = b'.';
                    (*ent).m_file_struct.name[1] = b'.';
                    (*ent).m_file_struct.name[2] = 0;
                }
                _ => {
                    let name_len = *dirent.add(32) as usize;
                    core::ptr::copy_nonoverlapping(dirent.add(33), (*ent).m_file_struct.name.as_mut_ptr(), name_len);
                    (*ent).m_file_struct.name[name_len] = 0;
                }
            }
            
            i += 1;
            dirent = dirent.add(*dirent as usize);
        }
        (*d).fs_cdsec = dsec;
        if i < (*d).filetbl.len() {
            (*d).filetbl[i].m_file_struct.name[0] = 0;
        }
        1
    }
}

/// `CdSearchFileInner` (`cdvdman.c`): resolve a full ISO path through the
/// path table and one cached directory.
fn CdSearchFileInner(fp: *mut FiletblEntry, name: *const u8, layer: i32) -> i32 {
    unsafe {
        let d = data();
        
        if (*d).fs_layer != layer {
            (*d).fs_cache = 0;
        }
        if cdvdman_mediactl(0) == 0 && (*d).fs_cache != 0 {
            
        } else {
            if CD_newmedia(layer) == 0 {
                (*d).fs_cache = 0;
                return 0;
            }
            (*d).fs_cache = 1;
        }
        if *name != b'\\' {
            return 0;
        }
        let mut name_buf: [u8; 32] = [0; 32];
        name_buf[0] = 0;
        let mut parent_level: i32 = 1;
        let mut j: usize = 0;
        let mut i: i32 = 0;
        while i < 8 && *name.offset(i as isize) != 0 {
            j = 0;
            while *name.offset(i as isize + j as isize) != b'\\' {
                name_buf[j] = *name.offset(i as isize + j as isize);
                j += 1;
            }
            name_buf[j] = 0;
            parent_level = cdvdman_finddir(parent_level, name_buf.as_ptr());
            if parent_level == -1 {
                name_buf[0] = 0;
                break;
            }
            i += 1;
        }
        if i >= 8 {
            
            return 0;
        }
        if name_buf[0] == 0 {
            
            return 0;
        }
        name_buf[j] = 0;
        if CD_cachefile(parent_level, layer) == 0 {
            
            return 0;
        }
        
        let mut j2 = 0usize;
        while j2 < (*d).filetbl.len()
            && (*d).filetbl[j2].m_file_struct.name[0] != 0
        {
            if cdvdman_cmpname((*d).filetbl[j2].m_file_struct.name.as_ptr(), name_buf.as_ptr()) != 0 {
                
                core::ptr::copy_nonoverlapping(
                    (*d).filetbl.as_ptr().add(j2),
                    fp,
                    1,
                );
                (*fp).m_file_struct.lsn += if layer != 0 { (*d).fs_base2 } else { 0 };
                return 1;
            }
            j2 += 1;
        }
        
        0
    }
}

/// NUL-terminated C string as `&str` (ASCII data only).
unsafe fn cstr(p: *const u8) -> &'static str {
    let mut n = 0usize;
    while *p.add(n) != 0 {
        n += 1;
    }
    core::str::from_utf8_unchecked(core::slice::from_raw_parts(p, n))
}

// --- `cdrom:` device (upstream cdrom_* ops, direct ISO walk) ---

/// `FIO_S_IFDIR`/`FIO_S_IFREG` mode bits with rwx owner/group/other.
const FIO_S_IFDIR_M: u32 = 0x1000;
/// regular file bit.
const FIO_S_IFREG_M: u32 = 0x2000;

/// Fill an `IoStat` from a `CdlFile`.
#[inline(never)]
fn fill_stat(file: &CdlFile, is_dir: bool, stat: *mut IoStat) {
    unsafe {
        let s = &mut *stat;
        s.mode = if is_dir {
            FIO_S_IFDIR_M | 0x01FF
        } else {
            FIO_S_IFREG_M | 0x01FF
        };
        s.attr = 0;
        s.size = file.size;
        s.hisize = 0;
        s.ctime = [0; 8];
        s.atime = [0; 8];
        s.mtime = file.date;
    }
}

/// Normalize an EE path for the ISO walk (prepend backslash).
#[inline(never)]
fn normalize_path(name: *const u8, out: *mut u8, out_cap: usize) -> usize {
    unsafe {
        let mut src = name;
        let mut len = 0usize;
        if *src != b'\\' {
            *out.add(len) = b'\\';
            len += 1;
        }
        while *src != 0 && len < out_cap - 1 {
            *out.add(len) = *src;
            src = src.add(1);
            len += 1;
        }
        *out.add(len) = 0;
        len
    }
}

#[inline(never)]
fn fh_slot(file: *mut IopFile) -> *mut FhInfo {
    unsafe {
        let idx = ((*file).privdata as usize).wrapping_sub(1);
        if idx >= 8 {
            return core::ptr::null_mut();
        }
        (*data()).fh.as_mut_ptr().add(idx)
    }
}

#[inline(never)]
fn fh_alloc(fh: &mut FhInfo, file: &CdlFile, is_dir: bool) -> i32 {
    fh.in_use = true;
    fh.is_dir = is_dir;
    fh.lsn = file.lsn;
    fh.size = file.size;
    fh.pos = 0;
    fh.dir_index = 0;
    fh.sect_lsn = 0;
    fh.sect_valid = false;
    0
}

extern "C" fn cdrom_open(file: *mut IopFile, name: *const u8, _mode: i32) -> i32 {
    unsafe {
        let mut path = [0u8; 256];
        normalize_path(name, path.as_mut_ptr(), 256);
        let mut cf = CdlFile::default();
        if iso_search_file(&mut cf, path.as_ptr()) == 0 {
            return -2; // ENOENT
        }
        let d = data();
        let mut i = 0usize;
        while i < 8 {
            let fh = (*d).fh.as_mut_ptr().add(i);
            if !(*fh).in_use {
                let ent_is_dir = false;
                if fh_alloc(&mut *fh, &cf, ent_is_dir) == 0 {
                    (*file).privdata = (i + 1) as *mut c_void;
                    return 0;
                }
            }
            i += 1;
        }
    }
    -24 // ENFILE
}

extern "C" fn cdrom_close(file: *mut IopFile) -> i32 {
    unsafe {
        let fh = fh_slot(file);
        if !fh.is_null() {
            (*fh).in_use = false;
            (*file).privdata = core::ptr::null_mut();
        }
    }
    0
}

extern "C" fn cdrom_read(file: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let fh = fh_slot(file);
        if fh.is_null() || size < 0 {
            return -1;
        }
        let mut total = 0i32;
        let mut remain = size;
        while remain > 0 && (*fh).pos < (*fh).size {
            let sect_off = (*fh).pos % 2048;
            let sect_lsn = (*fh).lsn + (*fh).pos / 2048;
            if !(*fh).sect_valid || (*fh).sect_lsn != sect_lsn {
                if disc_read(2048, sect_lsn as i32, (*fh).sect.as_mut_ptr() as *mut c_void, 0) == 0 {
                    break;
                }
                (*fh).sect_lsn = sect_lsn;
                (*fh).sect_valid = true;
            }
            let mut n = (2048 - sect_off).min(remain as u32) as usize;
            let left = ((*fh).size - (*fh).pos) as usize;
            if n > left {
                n = left;
            }
            core::ptr::copy_nonoverlapping(
                (*fh).sect.as_ptr().add(sect_off as usize),
                ptr.add(total as usize),
                n,
            );
            (*fh).pos += n as u32;
            total += n as i32;
            remain -= n as i32;
        }
        total
    }
}

extern "C" fn cdrom_lseek(file: *mut IopFile, offset: i32, mode: i32) -> i32 {
    unsafe {
        let fh = fh_slot(file);
        if fh.is_null() {
            return -1;
        }
        let new_pos: i32 = match mode {
            0 => offset,
            1 => (*fh).pos as i32 + offset,
            2 => (*fh).size as i32 + offset,
            _ => return -1,
        };
        if new_pos < 0 {
            return -1;
        }
        (*fh).pos = new_pos as u32;
        new_pos
    }
}

extern "C" fn cdrom_dopen(file: *mut IopFile, path: *const u8) -> i32 {
    unsafe {
        let mut np = [0u8; 256];
        normalize_path(path, np.as_mut_ptr(), 256);
        let mut cf = CdlFile::default();
        let mut found = iso_search_file(&mut cf, np.as_ptr());
        if found == 0 {
            // opening the root itself ("\" or "cdrom:/")
            if np[1] == 0 || np[1] == b'.' {
                if iso_load_root() != 0 {
                    let d = data();
                    cf.lsn = (*d).root_extent;
                    cf.size = (*d).root_size;
                    found = 1;
                }
            }
        }
        if found == 0 {
            return -2;
        }
        let d = data();
        let mut i = 0usize;
        while i < 8 {
            let fh = (*d).fh.as_mut_ptr().add(i);
            if !(*fh).in_use {
                (*fh).in_use = true;
                (*fh).is_dir = true;
                (*fh).lsn = cf.lsn;
                (*fh).size = cf.size;
                (*fh).pos = 0;
                (*fh).dir_index = 0;
                (*fh).sect_valid = false;
                (*file).privdata = (i + 1) as *mut c_void;
                return 0;
            }
            i += 1;
        }
    }
    -24
}

extern "C" fn cdrom_dread(file: *mut IopFile, buf: *mut IoDirent) -> i32 {
    unsafe {
        let fh = fh_slot(file);
        if fh.is_null() || !(*fh).is_dir {
            return -1;
        }
        let d = data();
        // iterate raw dirents from the open directory extent
        let mut offset = (*fh).pos;
        let sect_ptr = (*d).iso_sect.as_mut_ptr();
        loop {
            if offset >= (*fh).size {
                return -1;
            }
            let lsn = (*fh).lsn + offset / 2048;
            if (*d).iso_sect_lsn != lsn as i32 {
                if disc_read(2048, lsn as i32, sect_ptr as *mut c_void, 0) == 0 {
                    return -1;
                }
                (*d).iso_sect_lsn = lsn as i32;
            }
            let in_sect = (offset % 2048) as usize;
            let rec = sect_ptr.add(in_sect);
            let reclen = *rec as u32;
            if reclen == 0 {
                offset += 2048 - (offset % 2048);
                continue;
            }
            if reclen < 33 {
                return -1;
            }
            let mut ent = IsoEnt {
                file: CdlFile::default(),
                is_dir: false,
                extent: 0,
                size: 0,
            };
            iso_fill(rec, true, &mut ent);
            (*fh).pos = offset + reclen;
            // skip "." and ".."
            if ent.file.name[0] == b'.' && (ent.file.name[1] == 0 || ent.file.name[1] == b'.') {
                offset = (*fh).pos;
                continue;
            }
            let de = &mut *buf;
            fill_stat(&ent.file, ent.is_dir, core::ptr::addr_of_mut!(de.stat));
            let mut k = 0usize;
            while k < 255 && ent.file.name[k] != 0 {
                de.name[k] = ent.file.name[k];
                k += 1;
            }
            de.name[k] = 0;
            de.privdata = core::ptr::null_mut();
            return 0;
        }
    }
}

extern "C" fn cdrom_getstat(_file: *mut IopFile, name: *const u8, stat: *mut IoStat) -> i32 {
    unsafe {
        let mut np = [0u8; 256];
        normalize_path(name, np.as_mut_ptr(), 256);
        let mut cf = CdlFile::default();
        if iso_search_file(&mut cf, np.as_ptr()) == 0 {
            return -2;
        }
        fill_stat(&cf, false, stat);
        0
    }
}

/// IOMAN ops that a read-only optical device cannot service.
extern "C" fn cdrom_unsup(_file: *mut IopFile) -> i32 {
    -5 // EIO
}
extern "C" fn cdrom_unsup_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -5
}
extern "C" fn cdrom_unsup_ioctl(_file: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -5
}

/// `sceCdSpinCtrlIOP` (`cdvdman.c`): store the spindle speed.
pub extern "C" fn sceCdSpinCtrlIOP(speed: u32) -> i32 {
    unsafe {
        (*data()).spinctl = speed as i32;
    }
    1
}

/// `cdrom_ioctl` (`cdvdman.c`, non-OSD cases): `0x10000` sets the
/// spindle speed through the IOP path; everything else is `-EIO`.
extern "C" fn cdrom_ioctl_op(_file: *mut IopFile, arg: i32, param: *mut c_void) -> i32 {
    match arg {
        0x10000 => {
            unsafe {
                (*data()).spinnom = -1;
            }
            sceCdSpinCtrlIOP(param as u32);
            0
        }
        _ => -5, // -EIO
    }
}

/// `sceCdCancelPOffRdy` (`cdvdman.c`; upstream's `exports.tab` slot 73
/// is `_retzero`, so this is code parity only).
#[no_mangle]
pub extern "C" fn sceCdCancelPOffRdy(status: *mut u32) -> i32 {
    unsafe {
        *status = SCE_CD_ER_NO as u32;
        if (*data()).minver_20400 {
            set_prev_command(0x1B, core::ptr::null(), 0, status as *mut u8, 1, 1)
        } else {
            1
        }
    }
}
extern "C" fn cdrom_unsup_getstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
) -> i32 {
    -5
}
extern "C" fn cdrom_unsup_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    -5
}

static CDROM_OPS: IopDeviceOps = IopDeviceOps {
    init: cdrom_init_op,
    deinit: cdrom_deinit_op,
    format: cdrom_unsup,
    open: cdrom_open,
    close: cdrom_close,
    read: cdrom_read,
    write: cdrom_unsup_write,
    lseek: cdrom_lseek,
    ioctl: cdrom_ioctl_op,
    remove: cdrom_unsup_str,
    mkdir: cdrom_unsup_str,
    rmdir: cdrom_unsup_str,
    dopen: cdrom_dopen,
    dclose: cdrom_close,
    dread: cdrom_dread,
    getstat: cdrom_getstat,
    chstat: cdrom_unsup_chstat,
};

extern "C" fn cdrom_unsup_write(_file: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -5
}
extern "C" fn cdrom_init_op(_dev: *mut IopDevice) -> i32 {
    0
}
extern "C" fn cdrom_deinit_op(_dev: *mut IopDevice) -> i32 {
    0
}

static mut CDROM_DEV: IopDevice = IopDevice {
    name: b"cdrom\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"CD-ROM \0".as_ptr(),
    ops: core::ptr::addr_of!(CDROM_OPS),
};

/// Upstream `cdrom_init` (eventflags + istruct reset), run from
/// `iop_main` before `AddDrv` (the IOP ioman would also call the
/// init op; ours is a no-op to avoid double creation).
#[inline(never)]
fn cdrom_driver_init() {
    unsafe {
        let d = data();
        (*d).wait_flag = 1;
        (*d).scmd_flag = 1;
        (*d).read2_flag = 0;
        (*d).stream_flag = 0;
        (*d).last_error = SCE_CD_ER_NO as u8;
        (*d).use_toc = false;
        (*d).power_flag = false;
        (*d).cd_inited = false;
        (*d).dec_state = false;
        (*d).dec_shift = 0;
        (*d).tray_is_open = false;
        (*d).ee_rpc_fno = 0;
        (*d).spinctl = -1;
        (*d).intr_evfid = create_ef(2); // EA_MULTI
        (*d).scmd_evfid = create_ef(2);
        (*d).ncmd_evfid = create_ef(2);
        (*d).sfile_evfid = create_ef(2);
        (*d).fio_fsv_evfid = create_ef(2);
        v_clear_event((*d).intr_evfid, !0x04u32);
        v_clear_event((*d).intr_evfid, !0x10u32);
        v_set_event((*d).intr_evfid, 0x29);
        v_set_event((*d).ncmd_evfid, 1);
        v_set_event((*d).scmd_evfid, 1);
        v_set_event((*d).sfile_evfid, 1);
        v_set_event((*d).fio_fsv_evfid, 1);
        let mut unused: i32 = 0;
        sceCdSC(0xFFFF_FFF3u32 as i32, &mut unused);
        let mut i = 0usize;
        while i < 8 {
            (*d).fh.as_mut_ptr().add(i).write(FhInfo::new());
            i += 1;
        }
    }
}

extern "C" {
    /// `cdvdman` v1.1 export table (defined in asm below).
    static _exp_cdvdman: IrxExportTable;
    /// `cdvdstm` v1.1 export table (defined in asm below; the
    /// streaming backend folded into this module, see header).
    static _exp_cdvdstm: IrxExportTable;
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(core::ptr::addr_of!(_exp_cdvdman)) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(core::ptr::addr_of!(_exp_cdvdstm)) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let _ = DelDrv(b"cdrom\0".as_ptr());
        cdrom_driver_init();
        if AddDrv(core::ptr::addr_of!(CDROM_DEV) as *const c_void) != 0 {
            let _ = cdrom_deinit_op(core::ptr::addr_of_mut!(CDROM_DEV));
            return MODULE_NO_RESIDENT_END;
        }
        cdvdman_init();
    }
    MODULE_RESIDENT_END
}

/// Empty export slot (`_retonly` in exports.tab).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Zero export slot (`_retzero` in exports.tab).
#[no_mangle]
pub extern "C" fn _retzero() -> i32 {
    0
}

/// `cdvdstm_dummyentry` (`cdvdstm` ordinal 4): upstream prints
/// a verbose line and returns 0.
#[no_mangle]
pub extern "C" fn cdvdstm_dummyentry() -> i32 {
    0
}

/// `cdvdstm_termcall` (`cdvdstm` ordinal 2): upstream stops the
/// stream backend (stop command through the stream handler,
/// then `sceCdStStop`). Our streaming runs internally over
/// Read0, so the equivalent stop is [`sceCdStStop`] itself.
#[no_mangle]
pub extern "C" fn cdvdstm_termcall() -> i32 {
    sceCdStStop();
    0
}

// cdvdman v1.1 export table (generated from upstream exports.tab,
// non-DNAS build): header (magic 0x41c00000, next=0, version,
// mode=0, name[8]) then one .word per entry, zero-terminated.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_cdvdman\n",
    "_exp_cdvdman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"cdvdman\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word cdvdman_termcall\n",
    ".word _retonly\n",
    ".word sceCdInit\n",
    ".word sceCdStandby\n",
    ".word sceCdRead\n",
    ".word sceCdSeek\n",
    ".word sceCdGetError\n",
    ".word sceCdGetToc\n",
    ".word sceCdSearchFile\n",
    ".word sceCdSync\n",
    ".word sceCdGetDiskType\n",
    ".word sceCdDiskReady\n",
    ".word sceCdTrayReq\n",
    ".word sceCdStop\n",
    ".word sceCdPosToInt\n",
    ".word sceCdIntToPos\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdCheckCmd\n",
    ".word sceCdRI\n",
    ".word _retzero\n",
    ".word sceCdReadClock\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdStatus\n",
    ".word sceCdApplySCmd\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdCallback\n",
    ".word sceCdPause\n",
    ".word sceCdBreak\n",
    ".word sceCdReadCDDA\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdGetReadPos\n",
    ".word sceCdCtrlADout\n",
    ".word sceCdNop\n",
    ".word sceGetFsvRbuf\n",
    ".word sceCdstm0Cb\n",
    ".word sceCdstm1Cb\n",
    ".word sceCdSC\n",
    ".word sceCdRC\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdApplyNCmd\n",
    ".word _retzero\n",
    ".word sceCdStInit\n",
    ".word sceCdStRead\n",
    ".word sceCdStSeek\n",
    ".word sceCdStStart\n",
    ".word sceCdStStat\n",
    ".word sceCdStStop\n",
    ".word sceCdRead0\n",
    ".word sceCdRV\n",
    ".word sceCdRM\n",
    ".word _retzero\n",
    ".word sceCdReadChain\n",
    ".word sceCdStPause\n",
    ".word sceCdStResume\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdPowerOff\n",
    ".word sceCdMmode\n",
    ".word _retzero\n",
    ".word sceCdStSeekF\n",
    ".word sceCdPOffCallback\n",
    ".word sceCdReadDiskID\n",
    ".word sceCdReadGUID\n",
    ".word sceCdSetTimeout\n",
    ".word sceCdReadModelID\n",
    ".word sceCdReadDvdDualInfo\n",
    ".word sceCdLayerSearchFile\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdApplySCmd2\n",
    ".word _retzero\n",
    ".word sceCdRE\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word sceCdDoesUniqueKeyExist\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word _retzero\n",
    ".word 0\n",
);

// cdvdstm v1.1 export table (upstream cdvdstm/exports.tab; the
// streaming backend folded into this module — see header).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_cdvdstm\n",
    "_exp_cdvdstm:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"cdvdstm\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word cdvdstm_termcall\n",
    ".word _retonly\n",
    ".word cdvdstm_dummyentry\n",
    ".word 0\n",
);
