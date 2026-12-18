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
//! device (FSEXT, with the upstream open/read/cache/lseek ops,
//! `ioctl2`/`devctl` and the host-side path/file cache of
//! `g_cdvdman_pathtbl`/`CDIOC_FSCACHE*`) are ported. Not ported:
//! most `CDVD_VARIANT_XOSD`/`CDVD_VARIANT_OSD` paths (the `osd` and
//! `xosd` cargo features port the player wrappers, the XOSD DEV5/ATAPI
//! window, the ATAPI interrupt machinery, the writer-drive change
//! (`sceCdChgSys`/`sceCdChgSpdlCtrl`/`cdvdman_change_drive`) and the
//! shared-path branches),
//! `sceCdReadChain`'s chained DMA (ps2sdk stubs it out; this
//! port walks the chain with sequential reads and returns 1).
//! The read2 machine IS ported: `cdvdman_read` chunks reads through
//! the ptoc bounce buffer, `read_cdvd_cb` verifies every sector
//! header, `Read2intrCDVD` continues/retries chunks, the read-timeout
//! alarm aborts stuck reads and `cdvdman_intr_cb` runs the recovery
//! state machine.
//! Upstream's `disc_read` return convention (0 after a clean read,
//! `size` on error or cache hit) is preserved verbatim, as is the
//! `has_success` initialization that makes its path-cache lookup
//! unreachable.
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
    ReferEventFlagStatus, RegisterIntrHandler, ReleaseIntrHandler, SetAlarm, CancelAlarm, SetEventFlag, iSetAlarm, iCancelAlarm,
    DeleteEventFlag, GetSystemTime, USec2SysClock, WaitEventFlag, iClearEventFlag, iSetEventFlag, iReferEventFlagStatus, SysClock,
    AllocSysMemory, FreeSysMemory,
};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, IOP_DT_FS, IOP_DT_FSEXT};
use prussia_iop_rt::imports::{
    dmac_ch_get_chcr, dmac_ch_get_madr, dmac_ch_set_bcr, dmac_ch_set_chcr, dmac_ch_set_madr,
    dmac_get_dpcr, dmac_set_dpcr, CdClock, iomanX_close, iomanX_ioctl2, iomanX_lseek,
    iomanX_open, iomanX_read, iomanX_remove, iomanX_write,
};
#[cfg(feature = "xosd")]
use prussia_iop_rt::imports::{GetBaseAddress, SetBaseAddress, SetDelay};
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
/// Disk type (`SCECdDETCT`).
pub const SCE_CD_DETCT: i32 = 0x01;
/// Disk type (`SCECdDETCTCD`).
pub const SCE_CD_DETCTCD: i32 = 0x02;
/// Disk type (`SCECdDETCTDVDS`).
pub const SCE_CD_DETCTDVDS: i32 = 0x03;
/// Disk type (`SCECdDETCTDVDD`).
pub const SCE_CD_DETCTDVDD: i32 = 0x04;
/// Disk type (`SCECdUNKNOWN`).
pub const SCE_CD_UNKNOWN: i32 = 0x05;
/// Disk type (`SCECdPSCD`).
pub const SCE_CD_PSCD: i32 = 0x10;
/// Disk type (`SCECdPSCDDA`).
pub const SCE_CD_PSCDDA: i32 = 0x11;
/// Disk type (`SCECdPS2CD`).
pub const SCE_CD_PS2CD: i32 = 0x12;
/// Disk type (`SCECdPS2CDDA`).
pub const SCE_CD_PS2CDDA: i32 = 0x13;
/// Disk type (`SCECdPS2DVD`).
pub const SCE_CD_PS2DVD: i32 = 0x14;
/// Disk type (`SCECdDVDVR`).
pub const SCE_CD_DVDVR: i32 = 0xFC;
/// Disk type (`SCECdCDDA`).
pub const SCE_CD_CDDA: i32 = 0xFD;
/// Disk type (`SCECdDVDV`).
pub const SCE_CD_DVDV: i32 = 0xFE;
/// Disk type (`SCECdIllegalMedia`).
pub const SCE_CD_ILLEGAL_MEDIA: i32 = 0xFF;

/// Error (`SCECdErNO`).
pub const SCE_CD_ER_NO: i32 = 0x00;
// Other SCECdEr* codes used by the read-recovery machine.
const SCE_CD_ER_ABRT: i32 = 0x01;
const SCE_CD_ER_NORDY: i32 = 0x13;
const SCE_CD_ER_IPI: i32 = 0x20;
const SCE_CD_ER_READ: i32 = 0x30;
const SCE_CD_ER_TRMOPN: i32 = 0x31;
const SCE_CD_ER_EOM: i32 = 0x32;
const SCE_CD_ER_PRM: i32 = 0x22;


/// `iop_event_info_t` (`thevent.h`); only `curr_bits` is read here.
#[repr(C)]
#[derive(Clone, Copy)]
struct EventInfo {
    attr: u32,
    option: u32,
    init_bits: u32,
    curr_bits: u32,
    num_threads: i32,
    reserved1: i32,
    reserved2: i32,
}

fn reg8(off: usize) -> *mut u8 {
    #[cfg(feature = "xosd")]
    {
        unsafe { ((*data()).dev5_base + off) as *mut u8 }
    }
    #[cfg(not(feature = "xosd"))]
    {
        (DEV5_BASE + off) as *mut u8
    }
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

// iop errno.h values used by the `cdrom:` device.
const EPERM_: i32 = 1;
const ENOENT_: i32 = 2;
const EIO_: i32 = 5;
const ENOMEM_: i32 = 12;
const EBUSY_: i32 = 16;
const ENODEV_: i32 = 19;
const EINVAL_: i32 = 22;
const EMFILE_: i32 = 24;
const ECOMM_: i32 = 70;

// `sceCdRMode` spin controls (`libcdvd-common.h`).
const SCE_CD_SPIN_STM: i32 = 0;
const SCE_CD_SPIN_NOM: i32 = 1;
const SCE_CD_SPIN_X1: i32 = 2;
const SCE_CD_SPIN_X2: i32 = 3;
const SCE_CD_SPIN_X4: i32 = 4;
const SCE_CD_SPIN_X12: i32 = 5;
const SCE_CD_SPIN_MX: i32 = 20;

// `sys/fcntl.h` open flags.
const O_RDONLY: i32 = 0x0001;
const O_RDWR: i32 = 0x0003;
const O_CREAT: i32 = 0x0200;
const O_TRUNC: i32 = 0x0400;

/// `PIOCALLOC` (`hdd-ioctl.h`): preallocate space for the cache file.
const PIOCALLOC: i32 = 0x7001;

/// `g_cdvdman_cache_sector_count` (a `const int` upstream): sectors
/// per read chunk in the read2 machine.
const CACHE_SECTOR_COUNT: i32 = 16;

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

/// Zeroed `sceCdRMode`.
const CDRMODE_EMPTY: CdRMode = CdRMode {
    trycount: 0,
    spindlctrl: 0,
    datapattern: 0,
    pad: 0,
};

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

/// One `cdrom:` open-file slot (`cdvdman_fhinfo_t`, `cdvdman.c`).
struct FhInfo {
    m_file_lsn: u32,
    m_read_pos: u32,
    m_file_size: u32,
    m_filemode: u32,
    m_fd_flags: i32,
    m_fd_layer: i32,
    m_cache_file_fd: i32,
    m_fd_rcvbuf: *mut u8,
    m_fd_rbsize: u32,
    m_max_cluster: *mut c_void,
    m_sector_count_total: i32,
    m_cluster_cur: i32,
}

impl FhInfo {
    const fn new() -> Self {
        Self {
            m_file_lsn: 0,
            m_read_pos: 0,
            m_file_size: 0,
            m_filemode: 0,
            m_fd_flags: 0,
            m_fd_layer: 0,
            m_cache_file_fd: -1,
            m_fd_rcvbuf: core::ptr::null_mut(),
            m_fd_rbsize: 0,
            m_max_cluster: core::ptr::null_mut(),
            m_sector_count_total: 0,
            m_cluster_cur: -1,
        }
    }
}

/// `cdvdman_pathtbl_t` (`cdvdman.c`): one cached path-table block.
#[derive(Clone, Copy)]
struct PathtblEntry {
    m_cache_path_sz: i32,
    m_lsn: i32,
    m_nsec: u32,
    m_layer: i32,
    m_cache_hit_count: u32,
}

const PATHTBL_EMPTY: PathtblEntry = PathtblEntry {
    m_cache_path_sz: 0,
    m_lsn: 0,
    m_nsec: 0,
    m_layer: 0,
    m_cache_hit_count: 0,
};

/// Default `g_cdvdman_cache_name` ("host0:").
const CACHE_NAME_HOST0: [u8; 256] = {
    let mut n = [0u8; 256];
    n[0] = b'h';
    n[1] = b'o';
    n[2] = b's';
    n[3] = b't';
    n[4] = b'0';
    n[5] = b':';
    n
};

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
    /// Decryption state (upstream `m_dec_state`: 0 off, 1 on, 2 done).
    dec_state: i32,
    /// Decryption shift (upstream `m_dec_shift`).
    dec_shift: i32,
    /// `m_dvd_flag`: disk is DVD (set by sceCdRead0/sceCdRV).
    dvd_flag: i32,
    /// `m_recover_status`: read-recovery state (0 none, 1/2/3 retry).
    recover_status: i32,
    /// `m_read_lsn`.
    read_lsn: i32,
    /// `m_read_sectors`.
    read_sectors: i32,
    /// `m_read_mode` (mode of the in-flight read).
    read_mode: CdRMode,
    /// `m_read_callback` (DMA chunk callback for the in-flight read).
    read_callback: *mut c_void,
    /// `m_read_chunk_reprocial_32`.
    read_chunk_reprocial_32: i32,
    /// `m_dintrlsn`.
    dintrlsn: i32,
    /// `m_sync_error`: sector header mismatch counter.
    sync_error: i32,
    /// `m_interupt_read_state` (sector header flags of the last chunk).
    interupt_read_state: i32,
    /// `m_dec_mode_set` / `m_dec_mode_last_set`.
    dec_mode_set: u16,
    dec_mode_last_set: u16,
    /// `m_last_read_timeout`: last read timed out.
    last_read_timeout: i32,
    /// `m_check_version`: decryption XOR byte.
    check_version: i32,
    /// `m_waf_set_test`: wait flag snapshot taken by the interrupt.
    waf_set_test: i32,
    /// `m_ncmd_intr_count` (incremented per N command interrupt;
    /// read through the istruct by cdvdfsv upstream).
    ncmd_intr_count: i32,
    /// `g_cdvdman_read_alarm_cb_timeout`.
    read_alarm: SysClock,
    /// `g_cdvdman_retries`.
    read_retries: i32,
    /// `g_cdvdman_rtindex`.
    read_rtindex: i32,
    /// `g_cdvdman_last_cmdfunc` (function of the previous command).
    last_cmdfunc: i32,
    /// `g_cdvdman_minver_20200`.
    minver_20200: bool,
    /// `g_cdvdman_minver_20800`.
    minver_20800: bool,
    /// `g_cdvdman_minver_50000/50200/50400/60000/60600`.
    minver_50000: bool,
    minver_50200: bool,
    minver_50400: bool,
    minver_60000: bool,
    minver_60600: bool,
    /// `g_cdvdman_config_numblocks` (OSD config API).
    config_numblocks: i32,
    /// `g_cdvdman_minver_50600/60200`.
    minver_50600: bool,
    minver_60200: bool,
    /// `g_cdvdman_emudvd9` (bit 0 of the model byte).
    emudvd9: i32,
    /// `m_no_dec_flag` (BootMode based; never read upstream).
    no_dec_flag: i32,
    /// `g_vernotxxx1x` / `g_debug_atapi_intr` (XOSD).
    vernotxxx1x: i32,
    debug_atapi_intr: i32,
    /// `g_minver_x_model_15`.
    x_model_15: bool,
    /// `m_cd_mode_ps2_atapi` (0/1/2: auto/ATAPI/PS2).
    cd_mode_ps2_atapi: i32,
    /// `m_medium_removal_state`, `m_atapi_disk_ejected`,
    /// `m_cd_atapi_intr_callback`, `m_chgsys_callback*`.
    medium_removal_state: u8,
    atapi_disk_ejected: i32,
    cd_atapi_intr_callback: *mut c_void,
    atapi_eject_bs_power_callback: *mut c_void,
    atapi_eject_bs_power_callback_userdata: *mut c_void,
    /// `m_chgsys_callback` and its disk-type scratch values.
    chgsys_callback: *mut c_void,
    chgsys_callback_next_disktype: i32,
    chgsys_callback_next_disktype_last: i32,
    /// `m_chgsys_writer_drive_shell_is_open`.
    chgsys_writer_drive_shell_is_open: i32,
    /// `m_var_sc_ffffffdb`.
    var_sc_ffffffdb: i32,
    /// `g_cdvdman_apply_scmd_sema` (OSD serialization of ApplySCmd).
    apply_scmd_sema: i32,
    /// XOSD eventflag ids (`g_cdvdman_csys_evfid`, `g_cd_atapi_evfid`,
    /// `g_acmd_evfid`, `g_adma_evfid`; -1 = unused).
    csys_evfid: i32,
    cd_atapi_evfid: i32,
    acmd_evfid: i32,
    adma_evfid: i32,
    /// Current DEV5 register window (XOSD switches between the PS2
    /// and the ATAPI/writer base addresses).
    dev5_base: usize,
    /// `m_cdvdman_lsn/csec/nsec/rsec/rbuffer/pattern/cdrmode`: the
    /// in-flight multi-chunk read.
    cdvdman_lsn: i32,
    cdvdman_csec: i32,
    cdvdman_nsec: i32,
    cdvdman_rsec: i32,
    cdvdman_rbuffer: i32,
    cdvdman_cdrmode: CdRMode,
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
    fh: [FhInfo; 16],
    /// Cached system time for DNAS `cdvdman_readID` (upstream
    /// `g_readid_systemtime`); zero until first use.
    readid_time: SysClock,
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
    /// Host-side path cache (`g_cdvdman_pathtbl` and bookkeeping).
    pathtbl: *mut PathtblEntry,
    pathtblsize: u32,
    cache_count: u32,
    cache_table: u32,
    cache_path_size: i32,
    cache_path_fd: i32,
    pathtblflag: bool,
    /// `g_cdvdman_cache_name` (default "host0:") and sector size.
    cache_name: [u8; 256],
    cache_sector_count: i32,
    /// Read-cache bookkeeping (`g_cdvdman_iocache` etc.).
    iocache: i32,
    lcn_offset: u32,
    numbytes_offset: u32,
    srchspd: i32,
    trycnt: i32,
    /// Stream read error (`g_cdvdman_strmerr`).
    strmerr: i32,
    /// Cached dual-layer state: opo/para (0/1/2), -1 = unchecked.
    dual_opo: i32,
    /// Cached layer-1 LSN from the TOC.
    dual_layer1: u32,
    /// `m_current_dvd` / `m_current_dvd_lsn`: which disc of the DVD9
    /// two-disc emulation is inserted and where its layer starts.
    current_dvd: i32,
    current_dvd_lsn: u32,
    /// `m_dual_layer_emulation`: the DVD9 disc is two physical discs.
    dual_layer_emulation: bool,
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
    dec_state: 0,
    dec_shift: 0,
    dvd_flag: 0,
    recover_status: 0,
    read_lsn: 0,
    read_sectors: 0,
    read_mode: CDRMODE_EMPTY,
    read_callback: core::ptr::null_mut(),
    read_chunk_reprocial_32: 0,
    dintrlsn: 0,
    sync_error: 0,
    interupt_read_state: 0,
    dec_mode_set: 0,
    dec_mode_last_set: 0,
    last_read_timeout: 0,
    check_version: 0,
    waf_set_test: 0,
    ncmd_intr_count: 0,
    read_alarm: SysClock { lo: 0, hi: 0 },
    read_retries: 0,
    read_rtindex: 0,
    last_cmdfunc: 0,
    minver_20200: false,
    minver_20800: false,
    minver_50000: false,
    minver_50200: false,
    minver_50400: false,
    minver_60000: false,
    minver_60600: false,
    config_numblocks: 0,
    minver_50600: false,
    minver_60200: false,
    emudvd9: 0,
    no_dec_flag: 0,
    vernotxxx1x: 0,
    debug_atapi_intr: 0,
    x_model_15: false,
    cd_mode_ps2_atapi: 0,
    medium_removal_state: 0,
    atapi_disk_ejected: 0,
    cd_atapi_intr_callback: core::ptr::null_mut(),
    atapi_eject_bs_power_callback: core::ptr::null_mut(),
    atapi_eject_bs_power_callback_userdata: core::ptr::null_mut(),
    chgsys_callback: core::ptr::null_mut(),
    chgsys_callback_next_disktype: 0,
    chgsys_callback_next_disktype_last: 0,
    chgsys_writer_drive_shell_is_open: 1,
    var_sc_ffffffdb: 0,
    apply_scmd_sema: -1,
    csys_evfid: -1,
    cd_atapi_evfid: -1,
    acmd_evfid: -1,
    adma_evfid: -1,
    dev5_base: DEV5_BASE,
    cdvdman_lsn: 0,
    cdvdman_csec: 0,
    cdvdman_nsec: 0,
    cdvdman_rsec: 0,
    cdvdman_rbuffer: 0,
    cdvdman_cdrmode: CDRMODE_EMPTY,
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
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
        FhInfo::new(),
    ],
    readid_time: SysClock { lo: 0, hi: 0 },
    fs_cdsec: 0,
    fs_layer: -1,
    fs_cache: 0,
    fs_base2: 0,
    fs_rbuf: [0; 0x800],
    dirtbl: [DIRTBL_EMPTY; 128],
    filetbl: [FILETBL_EMPTY; 64],
    chmedia: 0,
    chflags: [1, 1, 1, 1],
    pathtbl: core::ptr::null_mut(),
    pathtblsize: 0,
    cache_count: 0,
    cache_table: 0,
    cache_path_size: 0,
    cache_path_fd: -1,
    pathtblflag: false,
    cache_name: CACHE_NAME_HOST0,
    cache_sector_count: 1,
    iocache: 0,
    lcn_offset: 0,
    numbytes_offset: 0,
    srchspd: 0,
    trycnt: -1,
    strmerr: 0,
    dual_opo: -1,
    dual_layer1: 0,
    current_dvd: 0,
    current_dvd_lsn: 0,
    dual_layer_emulation: false,
};

#[inline(never)]
fn fsvrbuf_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(FSV_RBUF_)) as *mut u8
}

/// `g_cdvdman_ptoc` (upstream: `&g_cdvdman_fsvrbuf[0x924]`): TOC
/// scratch and the DMA bounce buffer for reads. It must live in the
/// 42 KiB fsvrbuf, not in a small array: a DVD TOC read DMAs 129
/// blocks of 4 words (2064 bytes).
#[inline(never)]
fn ptoc() -> *mut u8 {
    unsafe { fsvrbuf_ptr().add(0x924) }
}

/// `cdvdman_syncdec`: undo the sector scrambling when decryption is on.
#[inline(never)]
fn cdvdman_syncdec(decflag: i32, decxor: i32, shift: i32, data: u32) -> i32 {
    if decflag != 0 {
        let b = data as u8;
        let sh = (shift % 8) as u32;
        (((b << sh) | (b >> (8 - sh))) ^ (decxor as u8)) as i32
    } else {
        data as u8 as i32
    }
}

/// `optimized_memcpy` (upstream: word-aligned copy helper).
fn optimized_memcpy(dst: *mut u8, src: *const u8, len: usize) {
    unsafe { core::ptr::copy_nonoverlapping(src, dst, len) }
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

/// `vSetAlarm` (upstream: iSetAlarm in interrupt context, SetAlarm otherwise).
#[inline(never)]
fn v_set_alarm(clk: *mut SysClock, cb: extern "C" fn(*mut c_void) -> u32, arg: *mut c_void) -> i32 {
    unsafe {
        if v_query_intr() {
            iSetAlarm(clk, cb, arg)
        } else {
            SetAlarm(clk, cb, arg)
        }
    }
}

/// `vCancelAlarm`.
#[inline(never)]
fn v_cancel_alarm(cb: extern "C" fn(*mut c_void) -> u32, arg: *mut c_void) -> i32 {
    unsafe {
        if v_query_intr() {
            iCancelAlarm(cb, arg)
        } else {
            CancelAlarm(cb, arg)
        }
    }
}

/// `sync_timeout_alarm_cb`: sceCdSync's watchdog aborts the command.
extern "C" fn sync_timeout_alarm_cb(userdata: *mut c_void) -> u32 {
    let clk = userdata as *const SysClock;
    let _ms = unsafe { (*clk).lo / 0x9000 };
    // KPRINTF("Cdvd Time Out %d(msec)\n", ms) - the port stays silent.
    (!(sceCdBreak() != 0)) as u32
}

/// `read_timeout_alarm_cb`: read watchdog; aborts the read.
extern "C" fn read_timeout_alarm_cb(userdata: *mut c_void) -> u32 {
    let clk = userdata as *const SysClock;
    let read_timeout = unsafe { (*clk).lo / 0x9000 } as i32;
    let mut rt = read_timeout;
    let _ = sceCdSC(-18, &mut rt); // 0xFFFFFFEE
    // KPRINTF("Read Time Out %d(msec)\n", read_timeout) - silent port.
    (!(sceCdBreak() != 0)) as u32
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
            let _ = cdvdman_intr_cb(d);
            (*d).drive_intr_req = false;
        }
    }
    1
}

/// `cdvdman_intr_cb`: command-completion interrupt body, including the
/// read-recovery state machine and the read2 continuation.
#[inline(never)]
fn cdvdman_intr_cb(d: *mut Inner) -> i32 {
    unsafe {
        let mut ext_passthrough = 0;
        (*d).wait_flag = (*d).waf_set_test;
        let _ = iSetEventFlag((*d).intr_evfid, 0x29);
        let _ = DisableIntr(IRQ_DMA_CDVD);
        if (*d).cur_ncmd == 5 && (*d).last_error as i32 == SCE_CD_ER_TRMOPN {
            (*d).last_error = if sceCdStatus() == -1 {
                SCE_CD_ER_TRMOPN as u8
            } else {
                SCE_CD_ER_NO as u8
            };
        }
        if (*d).last_error as i32 == SCE_CD_ER_EOM {
            (*d).last_error = SCE_CD_ER_NO as u8;
        }
        if (*d).scmd_flag == 0 {
            cdvdman_write_scmd(d);
        }
        if ((((*d).last_error as i32 == SCE_CD_ER_READ && (*d).cmdfunc == 1)
            || ((*d).last_error as i32 == SCE_CD_ER_ABRT
                && (*d).last_read_timeout != 0
                && (*d).last_cmdfunc == 1))
            && !(*d).minver_20200
            && (*d).stream_flag == 0
            && (*d).dvd_flag == 0
            && (*d).recover_status == 0
            && (*d).read_mode.trycount != 1)
        {
            (*d).sync_error = 0;
            (*d).interupt_read_state = 0;
            if (*d).dec_mode_set != 0 {
                (*d).dec_mode_last_set = 1;
            } else {
                let chunk = if (*d).read_chunk == 0 {
                    (*d).read_sectors
                } else {
                    (*d).read_chunk
                };
                (*d).read_chunk_reprocial_32 = 1 + (0x20 / chunk);
                (*d).dintrlsn = if (*d).read_lsn < 0x61 {
                    (*d).read_lsn + (*d).read_sectors + 48
                } else {
                    (*d).read_lsn - 80
                };
                (*d).read_mode.spindlctrl = 16;
                if sce_cd_read0_rty(
                    (*d).dintrlsn as u32,
                    chunk as u32,
                    (*d).read_buf,
                    core::ptr::addr_of!((*d).read_mode),
                    (*d).cur_ncmd,
                    0,
                    core::ptr::null_mut(),
                ) != 0
                {
                    ext_passthrough = 1;
                } else {
                    (*d).last_error = SCE_CD_ER_READ as u8;
                    (*d).recover_status = 0;
                }
            }
        }
        if ext_passthrough == 0 {
            let dev5_reg_013_masked = rd8(0x13) & 0xF;
            if dev5_reg_013_masked != 0
                && (((*d).last_error as i32 == SCE_CD_ER_READ)
                    || ((*d).last_error as i32 == SCE_CD_ER_ABRT && (*d).last_read_timeout != 0))
                && (*d).recover_status == 0
                && (*d).stream_flag == 0
                && (*d).cmdfunc != 9
                && (*d).cmdfunc != 2
                && ((*d).read_mode.trycount as u32).wrapping_sub(1) >= 4
            {
                (*d).sync_error = 0;
                (*d).interupt_read_state = 0;
                if (*d).dec_mode_set != 0 {
                    (*d).dec_mode_last_set = 2;
                } else {
                    let mut cdrmode = CDRMODE_EMPTY;
                    cdrmode.trycount = (*d).read_mode.trycount;
                    cdrmode.spindlctrl = (dev5_reg_013_masked + 13) as u8;
                    cdrmode.datapattern = (*d).read_mode.datapattern;
                    if sce_cd_read0_rty(
                        (*d).read_lsn as u32,
                        (*d).read_sectors as u32,
                        (*d).read_buf,
                        &cdrmode,
                        (*d).cur_ncmd,
                        (*d).read_chunk,
                        (*d).read_callback,
                    ) != 0
                    {
                        (*d).last_error = SCE_CD_ER_NO as u8;
                        return 1;
                    }
                    (*d).last_error = SCE_CD_ER_READ as u8;
                }
            }
            (*d).last_read_timeout = 0;
            match (*d).recover_status {
                1 => {
                    (*d).sync_error = 0;
                    (*d).interupt_read_state = 0;
                    let chunk = if (*d).read_chunk == 0 {
                        (*d).read_sectors
                    } else {
                        (*d).read_chunk
                    };
                    if (*d).last_error as i32 != SCE_CD_ER_NO
                        || sce_cd_read0_rty(
                            (*d).dintrlsn as u32,
                            chunk as u32,
                            (*d).read_buf,
                            core::ptr::addr_of!((*d).read_mode),
                            (*d).cur_ncmd,
                            0,
                            core::ptr::null_mut(),
                        ) == 0
                    {
                        (*d).last_error = SCE_CD_ER_READ as u8;
                        (*d).recover_status = 0;
                    } else {
                        ext_passthrough = 1;
                    }
                }
                2 => {
                    (*d).sync_error = 0;
                    (*d).interupt_read_state = 0;
                    if sceCdRead0(
                        (*d).read_lsn as u32,
                        (*d).read_sectors as u32,
                        (*d).read_buf,
                        core::ptr::addr_of_mut!((*d).read_mode),
                        (*d).read_chunk,
                        (*d).read_callback,
                    ) != 0
                    {
                        (*d).last_error = SCE_CD_ER_NO as u8;
                        (*d).recover_status = 3;
                        return 1;
                    }
                    (*d).last_error = SCE_CD_ER_READ as u8;
                    (*d).recover_status = 0;
                }
                3 => (*d).recover_status = 0,
                _ => {}
            }
        }
        if ext_passthrough != 0 {
            (*d).last_error = SCE_CD_ER_NO as u8;
            (*d).dintrlsn += (*d).read_sectors;
            (*d).read_chunk_reprocial_32 -= 1;
            (*d).recover_status = if (*d).read_chunk_reprocial_32 == 0 { 2 } else { 1 };
            return 1;
        }
        if (*d).dec_state != 0 {
            sceCdDecSet(0, 0, 0);
        }
        if ((*d).read2_flag == 1 || (*d).read2_flag == 3) && !(*d).use_toc {
            let r2 = (*d).read2_flag;
            read2_intr_cdvd(r2);
        }
        (*d).sync_error = 0;
        (*d).interupt_read_state = 0;
        if (*d).dec_state == 2 {
            (*d).dec_state = 0;
        }
        if (*d).stream_flag == 1 && !(*d).use_toc && (*d).read2_flag == 0 {
            if let Some(cb) = (*d).stm0_cb {
                cb(1);
            }
        }
        if (*d).read2_flag == 0 {
            if (*d).stream_flag == 2 && !(*d).use_toc {
                if let Some(cb) = (*d).stm1_cb {
                    cb(1);
                }
            } else {
                (*d).read_ptr = 0;
            }
        }
        if ((*d).user_cb).is_some() && (*d).cmdfunc != 0 && (*d).read2_flag == 0 && !(*d).use_toc {
            let mut cmdfunc_tmp = (*d).cmdfunc;
            (*d).cmdfunc = 0;
            if cmdfunc_tmp == 14 || cmdfunc_tmp == 9 {
                cmdfunc_tmp = 1; // SCECdFuncRead
            }
            if let Some(cb) = (*d).user_cb {
                cb(cmdfunc_tmp);
            }
        }
        if ((*d).user_cb).is_none() {
            (*d).cmdfunc = 0;
        }
    }
    1
}

/// CDVD interrupt handler (simplified upstream `intrh_cdrom`,
/// non-XOSD path): acknowledge, latch status/error, signal the
/// command eventflag, and route DMA-done completions.
extern "C" fn intrh_cdrom(_userdata: *mut c_void) -> i32 {
    unsafe {
        let d = data();
        let mut conds1 = 0;
        #[cfg(feature = "xosd")]
        let mut condaddr5 = false;
        #[cfg(feature = "xosd")]
        if (*d).cd_mode_ps2_atapi == 1 {
            let mut spd_intr_stat_cur: u16;
            condaddr5 = GetBaseAddress(5) as u32 == 0x1F40_2000;
            set_cdvd_dev5_base_addr_atapi(1);
            let _ = core::ptr::read_volatile(0xBF41_0028usize as *const u16);
            set_cdvd_dev5_base_addr_atapi(2);
            let atapi_intr_reason = rd8(REG_PWOFF) as i32;
            if atapi_intr_reason & 1 != 0 {
                conds1 = 1;
                wr8(REG_PWOFF, 1);
            }
            if atapi_intr_reason & 4 != 0 {
                wr8(REG_PWOFF, 4);
                conds1 = 1;
                let _ = iSetEventFlag((*d).intr_evfid, 4);
                let _ = iSetEventFlag((*d).intr_evfid, 0x10);
                set_cdvd_dev5_base_addr_atapi(1);
                if (*d).poff_cb != 0 {
                    let cb: extern "C" fn(*mut c_void) =
                        core::mem::transmute::<u32, extern "C" fn(*mut c_void)>((*d).poff_cb);
                    cb((*d).poff_userdata as *mut c_void);
                }
                set_cdvd_dev5_base_addr_atapi(2);
            }
            if atapi_intr_reason & 8 != 0 {
                conds1 = 1;
                wr8(REG_PWOFF, 8);
                if (*d).medium_removal_state == 0 {
                    (*d).atapi_disk_ejected = 0;
                }
                set_cdvd_dev5_base_addr_atapi(1);
                if !(*d).cd_atapi_intr_callback.is_null() && (*d).medium_removal_state == 0 {
                    let cb: extern "C" fn(i32) =
                        core::mem::transmute::<*mut c_void, extern "C" fn(i32)>((*d).cd_atapi_intr_callback);
                    cb(1);
                }
                let _ = iSetEventFlag((*d).intr_evfid, 0x40);
                if !(*d).atapi_eject_bs_power_callback.is_null() {
                    let cb: extern "C" fn(i32, *mut c_void) = core::mem::transmute::<
                        *mut c_void,
                        extern "C" fn(i32, *mut c_void),
                    >((*d).atapi_eject_bs_power_callback);
                    cb(1, (*d).atapi_eject_bs_power_callback_userdata);
                }
                set_cdvd_dev5_base_addr_atapi(2);
            }
            if atapi_intr_reason & 0x10 != 0 {
                wr8(REG_PWOFF, 0x10);
                conds1 = 1;
                set_cdvd_dev5_base_addr_atapi(1);
                let _ = iSetEventFlag((*d).intr_evfid, 0x80);
                if !(*d).atapi_eject_bs_power_callback.is_null() {
                    let cb: extern "C" fn(i32, *mut c_void) = core::mem::transmute::<
                        *mut c_void,
                        extern "C" fn(i32, *mut c_void),
                    >((*d).atapi_eject_bs_power_callback);
                    cb(2, (*d).atapi_eject_bs_power_callback_userdata);
                }
            }
            set_cdvd_dev5_base_addr_atapi(1);
            if (*d).vernotxxx1x != 0 && conds1 != 0 {
                let p = 0xBF41_002Ausize as *mut u16;
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !0x100);
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) | 0x100);
                let _ = core::ptr::read_volatile(p);
            }
            spd_intr_stat_cur = core::ptr::read_volatile(0xBF41_0028usize as *const u16);
            if spd_intr_stat_cur & 3 != 0
                && core::ptr::read_volatile(0xBF80_146Cusize as *const u8) & 4 != 0
            {
                if !(*d).cd_atapi_intr_callback.is_null() {
                    let cb: extern "C" fn(i32) =
                        core::mem::transmute::<*mut c_void, extern "C" fn(i32)>((*d).cd_atapi_intr_callback);
                    cb(0);
                }
                if (*d).scmd_flag == 0 {
                    set_cdvd_dev5_base_addr_atapi(2);
                    cdvdman_write_scmd(d);
                    set_cdvd_dev5_base_addr_atapi(1);
                }
            }
            if condaddr5 {
                set_cdvd_dev5_base_addr_atapi(2);
            }
            return 1;
        }
        #[cfg(feature = "xosd")]
        {
            condaddr5 = GetBaseAddress(5) as u32 == 0xBF41_0000;
            if condaddr5 {
                set_cdvd_dev5_base_addr_atapi(2);
            }
        }
        (*d).waf_set_test = (*d).wait_flag;
        if (*d).last_error as i32 != SCE_CD_ER_ABRT {
            (*d).last_error = rd8(REG_ERROR);
        }
        let reason = rd8(REG_PWOFF);
        if reason & 0x01 != 0 {
            (*d).waf_set_test = if rd8(REG_READY) & 1 != 0 { -1 } else { 1 };
            wr8(REG_PWOFF, 0x01);
            conds1 = 1;
        }
        if reason & 0x04 != 0 {
            wr8(REG_PWOFF, 0x04);
            // power-off interrupt: set evfid bits 4+0x10
            // (cdvdfsv's poffloop waits on them) and invoke the
            // registered callback.
            let _ = iSetEventFlag((*d).intr_evfid, 0x04);
            let _ = iSetEventFlag((*d).intr_evfid, 0x10);
            if (*d).poff_cb != 0 {
                let cb: extern "C" fn(*mut c_void) =
                    core::mem::transmute::<u32, extern "C" fn(*mut c_void)>((*d).poff_cb);
                cb((*d).poff_userdata as *mut c_void);
            }
            if conds1 == 0 {
                return 1;
            }
        } else {
            (*d).waf_set_test = 1;
            (*d).ncmd_intr_count += 1;
            wr8(REG_PWOFF, 0x02);
        }
        let mut efinfo = EventInfo {
            attr: 0,
            option: 0,
            init_bits: 0,
            curr_bits: 0,
            num_threads: 0,
            reserved1: 0,
            reserved2: 0,
        };
        let _ = ReferEventFlagStatus((*d).intr_evfid, &mut efinfo as *mut EventInfo as *mut c_void);
        if efinfo.curr_bits & 0x20 == 0 {
            if (*d).last_error as i32 == SCE_CD_ER_NO {
                (*d).drive_intr_req = true;
                return 1;
            }
            if (*d).last_error as i32 == SCE_CD_ER_EOM {
                intrh_dma_3(core::ptr::null_mut());
            }
        }
        let res = cdvdman_intr_cb(d);
        #[cfg(feature = "xosd")]
        {
            if condaddr5 {
                set_cdvd_dev5_base_addr_atapi(1);
            }
        }
        res
    }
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

/// Wait for the in-flight command (upstream `sceCdSync`).
#[no_mangle]
pub extern "C" fn sceCdSync(mode: i32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        match mode {
            0 => {
                while sceCdCheckCmd() == 0 || (*d).read2_flag != 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
            }
            1 => {
                return (sceCdCheckCmd() == 0 || (*d).read2_flag != 0) as i32;
            }
            3 => {
                let mut clk = SysClock {
                    hi: 0,
                    lo: 0x9000u32.wrapping_mul((*d).sync_timeout as u32),
                };
                let clk_p = &mut clk as *mut SysClock;
                v_set_alarm(clk_p, sync_timeout_alarm_cb, clk_p as *mut c_void);
                while sceCdCheckCmd() == 0 || (*d).read2_flag != 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
                v_cancel_alarm(sync_timeout_alarm_cb, clk_p as *mut c_void);
            }
            4 => {
                let mut clk = SysClock {
                    hi: 0,
                    lo: 0x41EB0000,
                };
                let clk_p = &mut clk as *mut SysClock;
                v_set_alarm(clk_p, sync_timeout_alarm_cb, clk_p as *mut c_void);
                while sceCdCheckCmd() == 0 || (*d).read2_flag != 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
                v_cancel_alarm(sync_timeout_alarm_cb, clk_p as *mut c_void);
            }
            5 => {
                while sceCdCheckCmd() == 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
            }
            6 => {
                let mut clk = SysClock {
                    hi: 0,
                    lo: 0x9000u32.wrapping_mul((*d).sync_timeout as u32),
                };
                let clk_p = &mut clk as *mut SysClock;
                v_set_alarm(clk_p, sync_timeout_alarm_cb, clk_p as *mut c_void);
                while sceCdCheckCmd() == 0 || (*d).read2_flag != 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
                v_cancel_alarm(sync_timeout_alarm_cb, clk_p as *mut c_void);
            }
            16 => {
                while sceCdCheckCmd() == 0
                    || (*d).read2_flag != 0
                    || (*d).ee_rpc_fno != 0
                    || (*d).stream_flag != 0
                {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                    if (*d).ee_rpc_fno != 0 {
                        v_delay(8000);
                    }
                }
            }
            17 => {
                return (sceCdCheckCmd() == 0
                    || (*d).read2_flag != 0
                    || (*d).ee_rpc_fno != 0
                    || (*d).stream_flag != 0) as i32;
            }
            32 => {
                v_wait_event((*d).intr_evfid, 0x21, WEF_OR, &mut efbits);
                let mut efinfo = EventInfo {
                    attr: 0,
                    option: 0,
                    init_bits: 0,
                    curr_bits: 0,
                    num_threads: 0,
                    reserved1: 0,
                    reserved2: 0,
                };
                let _ = ReferEventFlagStatus((*d).intr_evfid, &mut efinfo as *mut EventInfo as *mut c_void);
                if efinfo.curr_bits & 0x20 == 0 {
                    if (*d).last_error != SCE_CD_ER_NO as u8 {
                        let _ = SetEventFlag((*d).intr_evfid, 0x20);
                    } else {
                        v_wait_event((*d).intr_evfid, 0x20, WEF_AND, &mut efbits);
                    }
                }
            }
            _ => {
                while sceCdCheckCmd() == 0 || (*d).read2_flag != 0 {
                    v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                }
            }
        }
        0
    }
}

/// `sceCdCheckCmd`: nonzero when no command is in flight.
#[no_mangle]
pub extern "C" fn sceCdCheckCmd() -> i32 {
    unsafe { ((*data()).wait_flag != 0) as i32 }
}

/// `cdvdman_speedctl`: map a spin control to the drive speed byte.
#[inline(never)]
fn cdvdman_speedctl(spindlctrl: u32, dvdflag: i32, mut maxlsn: u32) -> u8 {
    unsafe {
        let d = data();
        match spindlctrl {
            0 => {
                if dvdflag != 0 {
                    2
                } else {
                    4
                }
            }
            1 => {
                if dvdflag == 0 {
                    return 133;
                }
                if (*d).minver_10700 {
                    return 131;
                }
                #[cfg(feature = "osd")]
                let mut maxlsn_chk: u32 = 0x1C9000;
                #[cfg(not(feature = "osd"))]
                let mut maxlsn_chk: u32 = 0x128000;
                if (*d).dual_opo != 0 {
                    let l1 = (*d).dual_layer1;
                    maxlsn -= if maxlsn >= l1 { l1 } else { 0 };
                    #[cfg(feature = "osd")]
                    {
                        maxlsn_chk = 0x197000;
                    }
                    #[cfg(not(feature = "osd"))]
                    {
                        maxlsn_chk = 0x165000;
                    }
                }
                if maxlsn >= maxlsn_chk {
                    return 130;
                }
                133
            }
            2 => 1,
            3 => 2,
            4 => {
                if dvdflag != 0 {
                    2
                } else {
                    131
                }
            }
            5 => {
                if dvdflag != 0 {
                    3
                } else {
                    4
                }
            }
            6 => 64,
            0xC => {
                if dvdflag != 0 {
                    4
                } else {
                    2
                }
            }
            0xF => 130,
            0x10 => {
                if dvdflag != 0 {
                    130
                } else {
                    131
                }
            }
            0x11 => {
                if dvdflag != 0 {
                    130
                } else {
                    132
                }
            }
            0x12 => {
                if dvdflag != 0 {
                    1
                } else {
                    131
                }
            }
            20 => {
                if dvdflag != 0 {
                    3
                } else {
                    5
                }
            }
            _ => {
                if dvdflag != 0 {
                    131
                } else {
                    133
                }
            }
        }
    }
}

#[inline(never)]
fn cdvdman_isdvd() -> i32 {
    #[cfg(feature = "xosd")]
    let t = get_disk_type_ex();
    #[cfg(not(feature = "xosd"))]
    let t = sceCdGetDiskType();
    match t {
        SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_CDDA => {
            unsafe { (*data()).tray_is_open = true };
            0
        }
        SCE_CD_PS2DVD | SCE_CD_DVDVR | SCE_CD_DVDV => {
            unsafe { (*data()).tray_is_open = true };
            1
        }
        _ => 0,
    }
}

/// `sceCdRead0_Rty`: low-level read/retry command used by the read
/// recovery path (and by `Read2intrCDVD`).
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
            blkwords: 0,
            blkcount: if dintrsec as u16 == 0 { nsec as u16 } else { 1 },
            maddress: buf,
            callback: None,
            csectors: dintrsec as u16,
            howto: 0,
            msectors: nsec,
        };
        // func is an optional extern "C" fn()->i32 chunk callback.
        if !func.is_null() {
            dma3_param.callback = Some(core::mem::transmute::<*mut c_void, Dma3Cb>(func));
        }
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

/// `sceCdRead0`: raw read command (no sector-header checking).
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
        let mut efbits: u32 = 0;
        if v_poll_event((*d).ncmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        (*d).read_buf = buffer;
        let mut dma3_param = Dma3Param {
            blkwords: 0,
            blkcount: if csec == 0 { sectors as u16 } else { 1 },
            maddress: buffer,
            callback: None,
            csectors: if csec != 0 && sectors < csec as u32 {
                sectors as u16
            } else {
                csec as u16
            },
            howto: 0,
            msectors: sectors,
        };
        if !callback.is_null() {
            dma3_param.callback = Some(core::mem::transmute::<*mut c_void, Dma3Cb>(callback));
        }
        match (*mode).datapattern {
            1 => {
                dma3_param.blkwords = 6;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(97);
                dma3_param.howto = 134;
            }
            2 => {
                dma3_param.blkwords = 15;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(39);
                dma3_param.howto = 143;
            }
            _ => {
                dma3_param.blkwords = 32;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(16);
                dma3_param.howto = 128;
            }
        }
        // The disk must match the media mode (upstream mmode gate).
        match sceCdGetDiskType() {
            SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA => {
                if (*d).mmode != 1 && (*d).mmode != 0xFF {
                    v_set_event((*d).ncmd_evfid, 1);
                    return 0;
                }
                (*d).dvd_flag = 0;
            }
            SCE_CD_PS2DVD => {
                if (*d).mmode != 2 && (*d).mmode != 0xFF {
                    v_set_event((*d).ncmd_evfid, 1);
                    return 0;
                }
                (*d).dvd_flag = 1;
            }
            _ => {
                v_set_event((*d).ncmd_evfid, 1);
                return 0;
            }
        }
        (*d).read_mode = *mode;
        (*d).read_callback = callback;
        (*d).read_chunk = dma3_param.csectors as i32;
        (*d).read_lsn = lsn as i32;
        (*d).read_sectors = sectors as i32;
        let mut ndata = [0u8; 11];
        core::ptr::copy_nonoverlapping(&lsn as *const u32 as *const u8, ndata.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(&sectors as *const u32 as *const u8, ndata.as_mut_ptr().add(4), 4);
        ndata[8] = (*mode).trycount;
        ndata[9] = cdvdman_speedctl(
            (*mode).spindlctrl as u32,
            (*d).dvd_flag,
            lsn.wrapping_add(sectors),
        );
        ndata[10] = (*mode).datapattern;
        if cdvdman_send_ncmd(0x06, ndata.as_ptr(), 11, 1, &dma3_param, 0) < 0 {
            v_set_event((*d).ncmd_evfid, 1);
            return 0;
        }
        v_set_event((*d).ncmd_evfid, 1);
        1
    }
}

/// `read_cdvd_cb`: DMA chunk callback of the read2 machine. It checks
/// each sector's header LSN (undoing decryption when enabled) and
/// copies the payload from the ptoc bounce buffer to the destination.
extern "C" fn read_cdvd_cb() -> i32 {
    unsafe {
        let d = data();
        let mut sblock: i32 = 0;
        let mut i: i32 = 0;
        while i < (*d).dma3.csectors as i32 {
            let mut syncdec_res_4: i32 = 0;
            let mut cdreadlsn: u32;
            if (*d).read2_flag == 3 {
                sblock = 0x924;
                let base = ptoc();
                let mut loc = CdlLocCd::default();
                loc.minute = cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock) as usize) as u32) as u8;
                loc.second = cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock + 1) as usize) as u32) as u8;
                loc.sector = cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock + 2) as usize) as u32) as u8;
                cdreadlsn = sceCdPosToInt(&loc);
            } else {
                sblock = 0x810;
                let base = ptoc();
                let mut syncdec_res_1 = cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock + 3) as usize) as u32) as u8 as i32;
                syncdec_res_1 += (cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock + 2) as usize) as u32) as u8 as i32) << 8;
                syncdec_res_1 += (cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock + 1) as usize) as u32) as u8 as i32) << 16;
                syncdec_res_4 = cdvdman_syncdec((*d).dec_state, (*d).check_version, (*d).dec_shift, *base.add((i * sblock) as usize) as u32);
                if (*d).dma3sec == 0 && (*d).interupt_read_state == 0 {
                    (*d).interupt_read_state = (syncdec_res_4 & 0xC)
                        | (((syncdec_res_4 & 0xC) != 0 && i != 0) as i32 * 0x80);
                }
                let layer_add = if (*d).dual_opo == 1
                    && ((*d).cdvdman_lsn + (*d).cdvdman_csec + i) as u32 >= (*d).dual_layer1
                {
                    (*d).dual_layer1
                } else {
                    0
                };
                cdreadlsn = (syncdec_res_1 as u32).wrapping_sub(0x30000).wrapping_add(layer_add);
            }
            let errlsn = (*d).cdvdman_lsn + (*d).cdvdman_csec + (*d).dma3sec + i;
            if cdreadlsn != errlsn as u32 {
                // Sector-ID mismatch: counted as a sync error below.
                break;
            }
            let _ = syncdec_res_4;
            i += 1;
        }
        if i == (*d).dma3.csectors as i32 {
            let mut size: u32 = 0;
            match (*d).pattern {
                0 => size = 0x800,
                2 => {
                    optimized_memcpy(
                        ((*d).cdvdman_rbuffer as *mut u8).add(0x924 * (*d).dma3sec as usize),
                        ptoc() as *const u8,
                        0x924 * i as usize,
                    );
                }
                _ => size = 0x918,
            }
            if size != 0 {
                let mut j: i32 = 0;
                while j < (*d).dma3.csectors as i32 {
                    optimized_memcpy(
                        ((*d).cdvdman_rbuffer as *mut u8)
                            .add(((*d).dma3sec + j) as usize * size as usize),
                        (ptoc() as *const u8).add((12 + j * sblock) as usize),
                        size as usize,
                    );
                    j += 1;
                }
            }
            (*d).read_ptr = (*d).cdvdman_csec + (*d).dma3sec;
        } else {
            (*d).sync_error += 1;
        }
    }
    1
}

/// `Read2intrCDVD`: continue (or retry) the in-flight multi-chunk read
/// when a chunk completes.
#[inline(never)]
fn read2_intr_cdvd(read2_flag: i32) {
    unsafe {
        let d = data();
        iCancelAlarm(read_timeout_alarm_cb, core::ptr::addr_of_mut!((*d).read_alarm) as *mut c_void);
        if (*d).last_error as i32 != SCE_CD_ER_NO || (*d).read_retries >= 5 {
            if (*d).last_error as i32 == SCE_CD_ER_NO {
                (*d).last_error = SCE_CD_ER_READCF as u8;
            }
            (*d).read2_flag = 0;
            (*d).read_retries = 0;
            (*d).read_rtindex = 0;
            (*d).read_ptr = 0;
            if (*d).dec_state != 0 {
                (*d).dec_shift = 0;
                (*d).check_version = 0;
                (*d).dec_state = 0;
            }
            (*d).interupt_read_state = 0;
        } else if (*d).interupt_read_state == 0 || (*d).cdvdman_csec != 0 {
            let mut scres_unused: i32 = 0;
            (*d).interupt_read_state = 0;
            if (*d).sync_error != 0 {
                let mut lsn_tmp: u32;
                if (*d).read_rtindex == 0 {
                    (*d).read_rtindex = 3;
                    (*d).read_retries += 1;
                }
                (*d).sync_error = 0;
                lsn_tmp = ((*d).cdvdman_lsn + (*d).cdvdman_csec) as u32;
                if lsn_tmp >= 0x30 {
                    lsn_tmp -= 0x10 * ((*d).read_rtindex - 1) as u32;
                } else {
                    lsn_tmp += 0x10 * ((*d).read_rtindex - 1) as u32;
                }
                let res = if read2_flag == 3 {
                    sceCdRead0(lsn_tmp, (*d).cdvdman_rsec as u32, ptoc() as *mut c_void, core::ptr::addr_of_mut!((*d).cdvdman_cdrmode), CACHE_SECTOR_COUNT, read_cdvd_cb as *mut c_void)
                } else {
                    sceCdRV(lsn_tmp, (*d).cdvdman_rsec as u32, ptoc() as *mut c_void, core::ptr::addr_of_mut!((*d).cdvdman_cdrmode), CACHE_SECTOR_COUNT, read_cdvd_cb as *mut c_void)
                };
                if res != 0 {
                    (*d).read_alarm.hi = 0;
                    (*d).read_alarm.lo = 0x9000u32.wrapping_mul(sceCdSC(-15, &mut scres_unused) as u32);
                    iSetAlarm(core::ptr::addr_of_mut!((*d).read_alarm), read_timeout_alarm_cb, core::ptr::addr_of_mut!((*d).read_alarm) as *mut c_void);
                } else {
                    (*d).last_error = SCE_CD_ER_NORDY as u8;
                    (*d).read2_flag = 0;
                    (*d).read_retries = 0;
                    (*d).read_rtindex = 0;
                    (*d).read_ptr = 0;
                    if (*d).dec_state != 0 {
                        (*d).dec_shift = 0;
                        (*d).check_version = 0;
                        (*d).dec_state = 0;
                    }
                }
                (*d).read_rtindex -= ((*d).read_rtindex != 0) as i32;
            } else {
                let cdsectorsz: i32 = match (*d).pattern {
                    0 => 0x800,
                    2 => 0x924,
                    _ => 0x918,
                };
                (*d).cdvdman_rbuffer += cdsectorsz * (*d).cdvdman_rsec;
                (*d).cdvdman_csec += (*d).cdvdman_rsec;
                if ((*d).cdvdman_csec as u32) < ((*d).cdvdman_nsec as u32) {
                    (*d).cdvdman_rsec = if (((*d).cdvdman_csec + 0x40) as u32) < ((*d).cdvdman_nsec as u32) {
                        0x40
                    } else {
                        (*d).cdvdman_nsec - (*d).cdvdman_csec
                    };
                    let res = if read2_flag == 3 {
                        sceCdRead0((*d).cdvdman_lsn as u32 + (*d).cdvdman_csec as u32, (*d).cdvdman_rsec as u32, ptoc() as *mut c_void, core::ptr::addr_of_mut!((*d).cdvdman_cdrmode), CACHE_SECTOR_COUNT, read_cdvd_cb as *mut c_void)
                    } else {
                        sceCdRV((*d).cdvdman_lsn as u32 + (*d).cdvdman_csec as u32, (*d).cdvdman_rsec as u32, ptoc() as *mut c_void, core::ptr::addr_of_mut!((*d).cdvdman_cdrmode), CACHE_SECTOR_COUNT, read_cdvd_cb as *mut c_void)
                    };
                    if res != 0 {
                        (*d).read_alarm.hi = 0;
                        (*d).read_alarm.lo = 0x9000u32.wrapping_mul(sceCdSC(-15, &mut scres_unused) as u32);
                        iSetAlarm(core::ptr::addr_of_mut!((*d).read_alarm), read_timeout_alarm_cb, core::ptr::addr_of_mut!((*d).read_alarm) as *mut c_void);
                    } else {
                        (*d).last_error = SCE_CD_ER_NORDY as u8;
                        (*d).read2_flag = 0;
                        (*d).read_ptr = 0;
                        if (*d).dec_state != 0 {
                            (*d).dec_shift = 0;
                            (*d).check_version = 0;
                            (*d).dec_state = 0;
                        }
                    }
                } else {
                    (*d).read2_flag = 0;
                    (*d).read_ptr = 0;
                    if (*d).dec_state != 0 {
                        (*d).dec_shift = 0;
                        (*d).check_version = 0;
                        (*d).dec_state = 0;
                    }
                }
            }
        } else {
            (*d).last_error = if (*d).interupt_read_state & 0x80 != 0 {
                SCE_CD_ER_READCF as u8
            } else {
                SCE_CD_ER_IPI as u8
            };
            (*d).interupt_read_state = 0;
            (*d).read2_flag = 0;
            (*d).read_retries = 0;
            (*d).read_rtindex = 0;
            (*d).read_ptr = 0;
            if (*d).dec_state != 0 {
                (*d).dec_shift = 0;
                (*d).check_version = 0;
                (*d).dec_state = 0;
            }
        }
    }
}

/// `cdvdman_read`: the read funnel behind sceCdRead/sceCdRE. Reads in
/// chunks into the ptoc bounce buffer, checking sector headers, and
/// drives the retry machine on errors.
#[inline(never)]
fn cdvdman_read(
    mut lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    mode: *mut CdRMode,
    decflag: i32,
    shift: i32,
    ef1: i32,
    ef2: i32,
) -> i32 {
    unsafe {
        let d = data();
        let mut scres_unused: i32 = 0;
        let dvd = cdvdman_isdvd();
        if dvd != 0 {
            if dvd_dual_infochk() == 0 {
                if ef1 != 0 {
                    v_set_event(ef1, ef2 as u32);
                }
                return 0;
            }
            lsn = lsn_dual_chg(lsn);
        } else if (*mode).datapattern == 1 || ((*d).cd36key != 0 && (*d).dec_state == 0) {
            if (*d).cd36key != 0 && (*d).dec_state == 0 && (*mode).spindlctrl == SCE_CD_SPIN_NOM as u8 {
                (*mode).spindlctrl = SCE_CD_SPIN_STM as u8;
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let read0_res = sceCdRead0(lsn, sectors, buf, mode, 0, core::ptr::null_mut());
            if ef1 != 0 {
                v_set_event(ef1, ef2 as u32);
            }
            CpuResumeIntr(state);
            return read0_res;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ready = sceCdDiskReady(8) & 0xC0;
        if ready != 0x40 || (*d).read2_flag != 0 {
            if ef1 != 0 {
                v_set_event(ef1, ef2 as u32);
            }
            CpuResumeIntr(state);
            return 0;
        }
        if decflag != 0 {
            (*d).dec_shift = shift;
            (*d).dec_state = 1;
        }
        (*d).read_buf = buf;
        (*d).read_ptr = 0;
        (*d).cdvdman_lsn = lsn as i32;
        (*d).cdvdman_csec = 0;
        (*d).cdvdman_nsec = sectors as i32;
        (*d).cdvdman_rbuffer = buf as i32;
        (*d).pattern = if dvd != 0 { 0 } else { (*mode).datapattern as i32 };
        (*d).cdvdman_cdrmode.trycount = (*mode).trycount;
        (*d).cdvdman_cdrmode.spindlctrl = (*mode).spindlctrl;
        (*d).cdvdman_cdrmode.datapattern = if dvd != 0 { 0 } else { 2 };
        (*d).read2_flag = if dvd != 0 { 1 } else { 3 };
        (*d).sync_error = 0;
        (*d).interupt_read_state = 0;
        (*d).cdvdman_rsec = if sectors >= 0x41 {
            if lsn & 0xF != 0 {
                0x10 - (lsn & 0xF) as i32
            } else {
                0x40
            }
        } else {
            sectors as i32
        };
        (*d).read_alarm.hi = 0;
        (*d).read_alarm.lo = 0x9000u32.wrapping_mul(sceCdSC(-15, &mut scres_unused) as u32);
        let alarm_p = core::ptr::addr_of_mut!((*d).read_alarm);
        v_set_alarm(alarm_p, read_timeout_alarm_cb, alarm_p as *mut c_void);
        let read_res = if dvd != 0 {
            sceCdRV(
                lsn,
                (*d).cdvdman_rsec as u32,
                ptoc() as *mut c_void,
                mode,
                CACHE_SECTOR_COUNT,
                read_cdvd_cb as *mut c_void,
            )
        } else {
            sceCdRead0(
                lsn,
                (*d).cdvdman_rsec as u32,
                ptoc() as *mut c_void,
                core::ptr::addr_of_mut!((*d).cdvdman_cdrmode),
                CACHE_SECTOR_COUNT,
                read_cdvd_cb as *mut c_void,
            )
        };
        if read_res == 0 {
            (*d).last_error = SCE_CD_ER_READCFR as u8;
            (*d).cdvdman_rsec = 0;
            (*d).read2_flag = 0;
            if (*d).dec_state != 0 {
                (*d).dec_shift = 0;
                (*d).check_version = 0;
                (*d).dec_state = 0;
                sceCdDecSet(0, 0, 0);
            }
            v_cancel_alarm(read_timeout_alarm_cb, alarm_p as *mut c_void);
        }
        if ef1 != 0 {
            v_set_event(ef1, ef2 as u32);
        }
        CpuResumeIntr(state);
        (read_res != 0) as i32
    }
}

/// `sceCdRV`: DVD read with a chunk callback (read2 path).
#[no_mangle]
pub extern "C" fn sceCdRV(
    lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    mode: *mut CdRMode,
    arg5: i32,
    cb: *mut c_void,
) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        #[cfg(feature = "xosd")]
        let disk = get_disk_type_ex();
        #[cfg(not(feature = "xosd"))]
        let disk = sceCdGetDiskType();
        let mut bad = disk != SCE_CD_PS2DVD;
        #[cfg(not(feature = "osd"))]
        {
            bad = bad || ((*d).mmode != 2 && (*d).mmode != 0xFF);
        }
        if bad
            || v_poll_event((*d).ncmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND
        {
            return 0;
        }
        (*d).read_buf = buf;
        (*d).dvd_flag = cdvdman_isdvd();
        (*d).read_mode = *mode;
        (*d).read_lsn = lsn as i32;
        (*d).read_sectors = sectors as i32;
        let mut ndata = [0u8; 11];
        core::ptr::copy_nonoverlapping(&lsn as *const u32 as *const u8, ndata.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(&sectors as *const u32 as *const u8, ndata.as_mut_ptr().add(4), 4);
        ndata[8] = (*mode).trycount;
        ndata[9] = cdvdman_speedctl((*mode).spindlctrl as u32, 1, lsn.wrapping_add(sectors));
        ndata[10] = 0;
        let csectors = if arg5 != 0 && sectors < arg5 as u32 { sectors } else { arg5 as u32 } as u16;
        (*d).read_chunk = csectors as i32;
        (*d).read_buf = buf;
        let dma3_param = Dma3Param {
            blkwords: 12,
            blkcount: (if arg5 == 0 { sectors } else { 1 } as u16).wrapping_mul(43),
            maddress: buf,
            callback: if cb.is_null() { None } else { Some(core::mem::transmute::<*mut c_void, Dma3Cb>(cb)) },
            csectors,
            howto: 140,
            msectors: sectors,
        };
        (*d).read_callback = cb;
        if cdvdman_send_ncmd(0x08, ndata.as_ptr(), 11, 14, &dma3_param, 0) < 0 {
            v_set_event((*d).ncmd_evfid, 1);
            return 0;
        }
        v_set_event((*d).ncmd_evfid, 1);
        1
    }
}

/// `sceCdReadDVDV` (OSD): DVD-video read with the video sector sizes.
#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadDVDV(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32 {
    unsafe {
        #[cfg(feature = "xosd")]
        let disk = get_disk_type_ex();
        #[cfg(not(feature = "xosd"))]
        let disk = sceCdGetDiskType();
        match disk {
            SCE_CD_PS2DVD | SCE_CD_DVDVR | SCE_CD_DVDV => {}
            _ => return 0,
        }
        let mut ndata = [0u8; 11];
        ndata[9] = match (*mode).spindlctrl as i32 {
            0 | 4 => 3,   // SCECdSpinMax / SCECdSpinX4
            2 => 1,       // SCECdSpinX1
            3 | 0xC => 4, // SCECdSpinX2 / 0xC
            0xA => 0x40,
            0xB => 2,
            _ => 0x83,
        };
        core::ptr::copy_nonoverlapping(&lbn as *const u32 as *const u8, ndata.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(&sectors as *const u32 as *const u8, ndata.as_mut_ptr().add(4), 4);
        let dma3_param = Dma3Param {
            blkwords: 12,
            blkcount: 43u16.wrapping_mul(sectors as u16),
            maddress: buffer,
            callback: None,
            csectors: 0,
            howto: 140,
            msectors: 0,
        };
        ndata[10] = 0;
        ndata[8] = (*mode).trycount;
        (cdvdman_send_ncmd(0x08, ndata.as_ptr(), 11, 9, &dma3_param, 1) >= 0) as i32
    }
}

/// `sceCdRead`: blocking read of `sectors` 2048-byte sectors.
#[no_mangle]
pub extern "C" fn sceCdRead(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32 {
    unsafe {
        let d = data();
        let mut efinfo = EventInfo {
            attr: 0,
            option: 0,
            init_bits: 0,
            curr_bits: 0,
            num_threads: 0,
            reserved1: 0,
            reserved2: 0,
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let _ = ReferEventFlagStatus((*d).fio_fsv_evfid, &mut efinfo as *mut EventInfo as *mut c_void);
        if efinfo.curr_bits & 1 == 0 {
            CpuResumeIntr(state);
            return 0;
        }
        v_clear_event((*d).fio_fsv_evfid, !1u32);
        CpuResumeIntr(state);
        cdvdman_read(lbn, sectors, buffer, mode, 0, 0, (*d).fio_fsv_evfid, 1)
    }
}

/// `sceCdRE` (upstream: read with error reporting; same core path).
#[no_mangle]
pub extern "C" fn sceCdRE(
    lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    mode: *mut CdRMode,
) -> i32 {
    cdvdman_read(lsn, sectors, buf, mode, 0, 0, 0, 0)
}

/// `cdvdman_readfull`: full-sector (raw) read used by CDDA and
/// `sceCdReadFull` (N command 0x07, or 0x0E with the 20800+ flag).
#[inline(never)]
fn cdvdman_readfull(lsn: u32, sectors: u32, buf: *mut c_void, mode: *const CdRMode, flag: i32) -> i32 {
    unsafe {
        let d = data();
        (*d).read_buf = buf;
        let mut dma3_param = Dma3Param {
            blkwords: 0,
            blkcount: sectors as u16,
            maddress: buf,
            callback: None,
            csectors: 0,
            howto: 0,
            msectors: 0,
        };
        match (*mode).datapattern {
            1 => {
                dma3_param.blkwords = 8;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(74);
                dma3_param.howto = 136;
            }
            2 => {
                dma3_param.blkwords = 12;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(51);
                dma3_param.howto = 140;
            }
            _ => {
                dma3_param.blkwords = 12;
                dma3_param.blkcount = dma3_param.blkcount.wrapping_mul(49);
                dma3_param.howto = 140;
            }
        }
        #[cfg(feature = "osd")]
        {
            (*d).dvd_flag = cdvdman_isdvd();
        }
        #[cfg(not(feature = "osd"))]
        {
            #[cfg(feature = "xosd")]
            let disk = get_disk_type_ex();
            #[cfg(not(feature = "xosd"))]
            let disk = sceCdGetDiskType();
            match disk {
                SCE_CD_PSCDDA | SCE_CD_PS2CDDA | SCE_CD_CDDA => {}
                _ => return 0,
            }
            if (*d).mmode != 1 && (*d).mmode != 0xFF {
                return 0;
            }
        }
        let mut ndata = [0u8; 11];
        core::ptr::copy_nonoverlapping(&lsn as *const u32 as *const u8, ndata.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(&sectors as *const u32 as *const u8, ndata.as_mut_ptr().add(4), 4);
        ndata[8] = (*mode).trycount;
        ndata[9] = cdvdman_speedctl((*mode).spindlctrl as u32, 0, lsn.wrapping_add(sectors));
        ndata[10] = (*mode).datapattern;
        (cdvdman_send_ncmd(
            if flag == 0 { 0x07 } else { 0x0E },
            ndata.as_ptr(),
            11,
            if flag == 0 { 2 } else { 12 },
            &dma3_param,
            1,
        ) >= 0) as i32
    }
}

/// `sceCdReadCDDA`.
#[no_mangle]
pub extern "C" fn sceCdReadCDDA(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32 {
    cdvdman_readfull(lbn, sectors, buffer, mode, 0)
}

/// `sceCdReadFull`.
#[no_mangle]
pub extern "C" fn sceCdReadFull(lsn: u32, sectors: u32, buf: *mut c_void, mode: *mut CdRMode) -> i32 {
    unsafe {
        let d = data();
        if (*d).minver_20800 {
            cdvdman_readfull(lsn, sectors, buf, mode, 1)
        } else {
            cdvdman_readfull(lsn, sectors, buf, mode, 0)
        }
    }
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
    let lbn = match lsn_dual_prepare(lbn) {
        Some(v) => v,
        None => return 0,
    };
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
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if v_poll_event((*d).ncmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        if (*d).last_read_timeout != 0 {
            (*d).read2_flag = 0;
        }
        (*d).last_error = SCE_CD_ER_ABRT as u8;
        // m_thread_id / m_break_cdvdfsv_readchain are only consumed by
        // cdvdfsv upstream; not modelled here.
        if (*d).dec_state != 0 {
            (*d).dec_shift = 0;
            (*d).check_version = 0;
            (*d).dec_state = 0;
            sceCdDecSet(0, 0, 0);
        }
        (*d).recover_status = 0;
        if v_query_intr() {
            let _ = iSetEventFlag((*d).intr_evfid, 0x29);
            iCancelAlarm(read_timeout_alarm_cb, core::ptr::addr_of_mut!((*d).read_alarm) as *mut c_void);
        } else {
            let _ = SetEventFlag((*d).intr_evfid, 0x29);
            CancelAlarm(read_timeout_alarm_cb, core::ptr::addr_of_mut!((*d).read_alarm) as *mut c_void);
        }
        if (*d).wait_flag == 0 || (*d).last_read_timeout != 0 {
            if rd8(REG_READY) & 0xC0 == 0x40 {
                (*d).wait_flag = 1;
            }
            (*d).last_cmdfunc = (*d).cmdfunc;
            (*d).cmdfunc = 8; // SCECdFuncBreak
            wr8(REG_ABORT, 1);
            if (*d).last_read_timeout != 0 {
                let _ = DisableIntr(IRQ_DMA_CDVD);
            }
            (*d).drive_intr_req = false;
        }
        v_set_event((*d).ncmd_evfid, 1);
        CpuResumeIntr(state);
    }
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
    #[cfg(feature = "xosd")]
    unsafe {
        let d = data();
        if (*d).cd_mode_ps2_atapi == 1 {
            return if mode == 8 { -1 } else { 6 };
        }
        match get_disk_type_ex() {
            SCE_CD_NODISC | 257 => return 2,
            _ => {}
        }
    }
    match mode {
        8 => rd8(REG_READY) as i32,
        0 => {
            let mut efbits: u32 = 0;
            unsafe {
                let d = data();
                while (*d).read2_flag != 0 {
                    #[cfg(feature = "xosd")]
                    let disk = get_disk_type_ex();
                    #[cfg(not(feature = "xosd"))]
                    let disk = sceCdGetDiskType();
                    match disk {
                        SCE_CD_DETCT | SCE_CD_DETCTCD | SCE_CD_DETCTDVDS | SCE_CD_DETCTDVDD => {
                            while rd8(REG_READY) & 0xC0 != 0x40 {
                                v_delay(2000);
                                v_wait_event((*d).intr_evfid, 1, WEF_AND, &mut efbits);
                                #[cfg(feature = "xosd")]
                                if get_disk_type_ex() == 0 {
                                    return 2;
                                }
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
    #[cfg(feature = "xosd")]
    {
        get_cdvd_register(0x0F)
    }
    #[cfg(not(feature = "xosd"))]
    {
        rd8(REG_TYPE) as i32
    }
}

/// `sceCdStatus` (upstream port minus the tray scmd probe).
#[no_mangle]
pub extern "C" fn sceCdStatus() -> i32 {
    unsafe {
        let d = data();
        #[cfg(feature = "xosd")]
        let mut reg = get_cdvd_register(0x0A);
        #[cfg(not(feature = "xosd"))]
        let mut reg = rd8(REG_STATUS) as i32;
        #[cfg(not(feature = "xosd"))]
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
            *traychk = cdvdman_mediactl(1) as u32;
            return 1;
        }
        if (*d).x_model_15 && param == SCE_CD_TRAY_CLOSE {
            return 1;
        }
        (*d).iocache = 0;
        let mut rdata = [0u8; 1];
        let wdata = [param as u8];
        #[cfg(feature = "xosd")]
        let mut state: i32 = 0;
        #[cfg(feature = "xosd")]
        CpuSuspendIntr(&mut state);
        let r = set_prev_command(0x06, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1);
        #[cfg(feature = "xosd")]
        CpuResumeIntr(state);
        rdata[0] = (r != 0 && rdata[0] == 0) as u8;
        if rdata[0] != 0 {
            #[cfg(feature = "xosd")]
            {
                if param == 0 {
                    (*d).medium_removal_state = 0;
                    (*d).atapi_disk_ejected = 0;
                }
            }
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

/// `cdvdman_send_scmd2`: S command writer on the raw DEV5 port.
#[allow(dead_code)]
#[inline(never)]
fn cdvdman_send_scmd2(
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
        let mut rdstart = [0u8; 64];
        if check_sef == 1
            && v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND
        {
            return 0;
        }
        let mut i = 0;
        while i <= 0 {
            if rd8(REG_SDATAIN) & 0x80 != 0 {
                if check_sef == 1 {
                    v_set_event((*d).scmd_evfid, 1);
                }
                return 0;
            }
            while rd8(REG_SDATAIN) & 0x40 == 0 {}
            let mut j = 0;
            while j < sdlen {
                wr8(REG_SDATAIN, *sdata.add(j as usize));
                j += 1;
            }
            wr8(REG_SCOMMAND, cmd as u8);
            while rd8(REG_SDATAIN) & 0x80 != 0 {
                #[cfg(not(feature = "xosd"))]
                v_delay(100);
            }
            let mut cmdresoverflow = 0;
            let mut j = 0;
            while rd8(REG_SDATAIN) & 0x40 == 0 {
                if j >= rdlen {
                    cmdresoverflow = 1;
                    break;
                }
                rdstart[j as usize] = rd8(REG_SDATAOUT);
                j += 1;
            }
            if (cmdresoverflow == 0 && j >= rdlen) || rdlen == 16 {
                break;
            }
            while rd8(REG_SDATAIN) & 0x20 == 0 {}
            i += 1;
        }
        if i == 1 {
            if check_sef == 1 {
                v_set_event((*d).scmd_evfid, 1);
            }
            return 0;
        }
        let mut j = 0;
        while j < rdlen {
            *rdata.add(j as usize) = rdstart[j as usize];
            j += 1;
        }
        if check_sef == 1 {
            v_set_event((*d).scmd_evfid, 1);
        }
        1
    }
}

/// `signal_sema_timeout_callback` (OSD): release the apply-SCmd sema
/// when the 0x9000-tick alarm fires.
#[cfg(feature = "osd")]
extern "C" fn signal_sema_timeout_callback(userdata: *mut c_void) -> u32 {
    unsafe { prussia_iop_kernel::imports::iSignalSema(userdata as i32) };
    0
}

/// `sceCdApplySCmd`: synchronous S command with upstream's retry loop
/// (OSD builds serialize through `apply_scmd_sema`).
#[no_mangle]
pub extern "C" fn sceCdApplySCmd(cmd_num: u8, in_buff: *const c_void, in_size: u16, out_buff: *mut c_void) -> i32 {
    #[cfg(feature = "osd")]
    unsafe {
        if (*data()).minver_50000 {
            prussia_iop_kernel::imports::WaitSema((*data()).apply_scmd_sema);
        }
    }
    let mut i = 0;
    while i <= 2500 {
        if set_prev_command(cmd_num as i32, in_buff as *const u8, in_size as i32, out_buff as *mut u8, 16, 1) != 0 {
            #[cfg(feature = "osd")]
            unsafe {
                if (*data()).minver_50000 {
                    let mut sysclk = SysClock { hi: 0, lo: 0x9000 };
                    SetAlarm(
                        &mut sysclk,
                        signal_sema_timeout_callback,
                        (*data()).apply_scmd_sema as *mut c_void,
                    );
                } else {
                    v_delay(2000);
                }
            }
            #[cfg(not(feature = "osd"))]
            v_delay(2000);
            return 1;
        }
        v_delay(2000);
        i += 1;
    }
    0
}

/// `sceCdApplySCmd2`: XOSD forwards to `sceCdApplySCmd`, otherwise the
/// raw S command writer is used.
#[no_mangle]
pub extern "C" fn sceCdApplySCmd2(cmd_num: u8, in_buff: *const c_void, in_size: u32, out_buff: *mut c_void) -> i32 {
    #[cfg(feature = "xosd")]
    {
        sceCdApplySCmd(cmd_num, in_buff, in_size as u16, out_buff)
    }
    #[cfg(not(feature = "xosd"))]
    {
        let mut i = 0;
        while i <= 2500 {
            if cdvdman_send_scmd2(cmd_num as i32, in_buff as *const u8, in_size as i32, out_buff as *mut u8, 16, 1) != 0 {
                return 1;
            }
            v_delay(2000);
            i += 1;
        }
        0
    }
}

/// `sceCdApplySCmd3` (OSD): retrying S command with a delay before
/// each attempt.
#[cfg(feature = "osd")]
#[allow(dead_code)]
#[no_mangle]
pub extern "C" fn sceCdApplySCmd3(cmd_num: u8, in_buff: *const c_void, in_size: u32, out_buff: *mut c_void) -> i32 {
    let mut i = 0;
    while i <= 2500 {
        v_delay(2000);
        if set_prev_command(cmd_num as i32, in_buff as *const u8, in_size as i32, out_buff as *mut u8, 16, 1) != 0 {
            v_delay(2000);
            return 1;
        }
        i += 1;
    }
    0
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
    let wdata = [0x00u8];
    let retval = set_prev_command(0x03, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 4, 1);
    unsafe {
        #[cfg(feature = "xosd")]
        {
            *status = SCE_CD_ER_NO as u32;
        }
        #[cfg(not(feature = "xosd"))]
        {
            *status = (rdata[0] & 0x80) as u32;
            rdata[0] &= !0x80;
        }
        core::ptr::copy_nonoverlapping(rdata.as_ptr(), buffer, 4);
    }
    (retval != 0) as i32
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
        if (*d).recover_status != 0 && (*d).recover_status != 3 {
            return 0;
        }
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
/// `SCECdErREADCFR` (read command issue failure).
const SCE_CD_ER_READCFR: i32 = 0xFE;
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

#[cfg(any(feature = "dnas", feature = "osd"))]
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
    #[cfg(feature = "osd")]
    {
        let dma3_param = Dma3Param {
            blkwords: 12,
            blkcount: 43,
            maddress: toc as *mut c_void,
            callback: None,
            csectors: 0,
            howto: 140,
            msectors: 0,
        };
        let ndata = [param as u8; 1];
        (cdvdman_send_ncmd(0x09, ndata.as_ptr(), 1, 0, &dma3_param, 1) >= 0) as i32
    }
    #[cfg(not(feature = "osd"))]
    {
        cdvdman_readtoc(toc, param, 15)
    }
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
    1
}

/// `sceCdStResume`.
#[no_mangle]
pub extern "C" fn sceCdStResume() -> i32 {
    unsafe {
        (*data()).st_paused = false;
    }
    1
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
            return sectors as i32;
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
            -12 => {
                if cfg!(feature = "osd") {
                    1
                } else {
                    match sceCdGetDiskType() {
                        SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA => {
                            ((*d).mmode == 1 || (*d).mmode == 0xFF) as i32
                        }
                        SCE_CD_PS2DVD => ((*d).mmode == 2 || (*d).mmode == 0xFF) as i32,
                        SCE_CD_CDDA => ((*d).mmode == 0xFF) as i32,
                        _ => 0,
                    }
                }
            }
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
            -23 => lsn_dual_chg(*param as u32) as i32,
            -18 => {
                // 0xFFFFFFEE: store the last-read-timeout flag.
                (*d).last_read_timeout = *param;
                0
            }
            -15 => (*d).sync_timeout,
            -26 => {
                // poffsim query: *param = callback, return userdata (upstream 0xFFFFFFE6)
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                *param = (*d).poff_cb as i32;
                let ud = (*d).poff_userdata as i32;
                CpuResumeIntr(state);
                ud
            }
            #[cfg(feature = "xosd")]
            -42 => {
                // 0xFFFFFFD6: raw DEV5 register byte at *param.
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                set_cdvd_dev5_base_addr_atapi(2);
                let regval = *((0xBF40_2000usize.wrapping_add(*param as usize)) as *const u8);
                set_cdvd_dev5_base_addr_atapi(1);
                CpuResumeIntr(state);
                regval as i32
            }
            #[cfg(feature = "xosd")]
            -41 => {
                // 0xFFFFFFD7: address of m_chgsys_writer_drive_shell_is_open.
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                *param = core::ptr::addr_of_mut!((*d).chgsys_writer_drive_shell_is_open) as i32;
                CpuResumeIntr(state);
                1
            }
            #[cfg(feature = "xosd")]
            -40 => sc_ffffffd8(param as *mut u32),
            #[cfg(feature = "xosd")]
            -39 => {
                // 0xFFFFFFD9: address of m_atapi_disk_ejected.
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                *param = core::ptr::addr_of_mut!((*d).atapi_disk_ejected) as i32;
                CpuResumeIntr(state);
                1
            }
            #[cfg(feature = "xosd")]
            -38 => get_disk_type_ex(),
            #[cfg(feature = "xosd")]
            -37 => {
                // 0xFFFFFFDB: upstream stores the pointer itself.
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                (*d).var_sc_ffffffdb = param as i32;
                CpuResumeIntr(state);
                1
            }
            #[cfg(feature = "xosd")]
            -36 => (*d).vernotxxx1x,
            #[cfg(feature = "xosd")]
            -35 => get_cdvd_register(*param),
            #[cfg(feature = "xosd")]
            -33 => {
                (*d).adma_evfid = *param;
                1
            }
            #[cfg(feature = "xosd")]
            -32 => {
                (*d).acmd_evfid = *param;
                1
            }
            #[cfg(feature = "xosd")]
            -31 => {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                (*d).chgsys_callback = param as *mut c_void;
                CpuResumeIntr(state);
                1
            }
            #[cfg(feature = "xosd")]
            -28 => {
                (*d).cd_atapi_evfid = *param;
                1
            }
            #[cfg(feature = "xosd")]
            -27 => {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                (*d).cd_atapi_intr_callback = param as *mut c_void;
                CpuResumeIntr(state);
                1
            }
            _ => 0,
        }
    }
}

// --- disc_read + ISO9660 walk (simplified CD_newmedia/CD_cachefile) ---

/// `disc_read` (`cdvdman.c`): sector read with the optional path-table
/// cache.
///
/// Upstream quirks preserved verbatim: `has_success` starts at 1 (so
/// the cache lookup block is dead unless that changes), and the
/// function returns `size` on a cache hit or on a read error, 0 after
/// a clean read. Callers (`CD_newmedia`/`CD_cachefile`) test it
/// against 1, exactly like upstream.
#[inline(never)]
fn disc_read(size: i32, loc: i32, buffer: *mut c_void, layer: i32) -> i32 {
    unsafe {
        let d = data();
        let mut f = false;
        let mut rmode = CdRMode {
            trycount: 16,
            spindlctrl: 0,
            datapattern: 0,
            pad: 0,
        };
        if cdvdman_l0check(layer) {
            (*d).srchspd = 0;
        }
        match (*d).srchspd {
            SCE_CD_SPIN_X1 | SCE_CD_SPIN_X2 | SCE_CD_SPIN_X4 => {
                rmode.spindlctrl = (*d).srchspd as u8
            }
            SCE_CD_SPIN_STM | SCE_CD_SPIN_NOM => rmode.spindlctrl = ((*d).srchspd != 0) as u8,
            _ => rmode.spindlctrl = SCE_CD_SPIN_NOM as u8,
        }
        rmode.datapattern = 0;
        let mut has_success = true;
        if !(*d).pathtblflag {
            has_success = true;
        }
        if !has_success {
            let pathcachecnt = if (*d).cache_count < (*d).pathtblsize {
                (*d).cache_count
            } else {
                (*d).pathtblsize
            };
            let mut i = 0u32;
            while i < pathcachecnt {
                let e = (*d).pathtbl.add(i as usize);
                if (*e).m_lsn == loc && (*e).m_nsec == size as u32 && (*e).m_layer == layer {
                    break;
                }
                i += 1;
            }
            if i != pathcachecnt {
                let e = (*d).pathtbl.add(i as usize);
                if iomanX_lseek((*d).cache_path_fd, (*e).m_cache_path_sz, 0) >= 0 {
                    iomanX_read((*d).cache_path_fd, buffer, size << 11);
                    f = true;
                    (*e).m_cache_hit_count += 1;
                }
                has_success = true;
            }
            if !has_success {
                if sceCdRE(loc as u32, size as u32, buffer, &mut rmode) == 0 {
                    return 0;
                }
                sceCdSync(3);
            }
        }
        if !has_success && sceCdGetError() != SCE_CD_ER_NO {
            let cache_path_sz;
            if (*d).cache_count >= (*d).pathtblsize {
                (*d).cache_table += 1;
                if (*d).cache_table >= (*d).pathtblsize {
                    (*d).cache_table = 0;
                }
                let mut cachetblo1 = (*d).cache_table;
                let mut cacheblo2 = cachetblo1;
                let mut i = 0u32;
                while i < (*d).cache_count {
                    if cacheblo2 >= (*d).pathtblsize {
                        cacheblo2 = 0;
                    }
                    let a = (*d).pathtbl.add(cacheblo2 as usize);
                    let b = (*d).pathtbl.add(cachetblo1 as usize);
                    if (*a).m_nsec >= size as u32 && (*a).m_cache_hit_count < (*b).m_cache_hit_count {
                        cachetblo1 = cacheblo2;
                    }
                    cacheblo2 += 1;
                    i += 1;
                }
                cache_path_sz = (*d).pathtbl.add(cachetblo1 as usize).read().m_cache_path_sz;
                (*d).cache_table = cachetblo1;
            } else {
                cache_path_sz = (*d).cache_path_size;
                (*d).cache_table = (*d).cache_count;
                (*d).cache_count += 1;
            }
            if iomanX_lseek((*d).cache_path_fd, cache_path_sz, 0) >= 0 {
                let res = iomanX_write((*d).cache_path_fd, buffer, size << 11);
                if res == size << 11 {
                    f = true;
                    let e = (*d).pathtbl.add((*d).cache_table as usize);
                    (*e).m_cache_path_sz = cache_path_sz;
                    (*e).m_lsn = loc;
                    (*e).m_nsec = size as u32;
                    (*e).m_layer = layer;
                    (*e).m_cache_hit_count = 0;
                    (*d).cache_path_size += if (*d).cache_count < (*d).pathtblsize {
                        res
                    } else {
                        0
                    };
                } else {
                    let e = (*d).pathtbl.add((*d).cache_table as usize);
                    (*e).m_cache_hit_count = 0;
                    (*e).m_layer = 0;
                    (*e).m_nsec = 0;
                    (*e).m_lsn = 0;
                }
            }
            has_success = true;
        }
        if has_success {
            if f {
                return size;
            }
            if sceCdRE(loc as u32, size as u32, buffer, &mut rmode) == 0 {
                return 0;
            }
            sceCdSync(3);
            if sceCdGetError() != SCE_CD_ER_NO {
                return size;
            }
        }
        0
    }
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

/// `sceCdSearchFile` (`cdvdman.c`): layer 0 search.
#[no_mangle]
pub extern "C" fn sceCdSearchFile(file: *mut CdlFile, name: *const u8) -> i32 {
    sceCdLayerSearchFile(file, name, 0)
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
/// (`sceCdLsnDualChg`) is ported in the read/seek paths; the
/// two-disc emulation branch is not — see crate docs.
#[no_mangle]
pub extern "C" fn sceCdReadDvdDualInfo(on_dual: *mut i32, layer1_start: *mut u32) -> i32 {
    unsafe {
        let d = data();
        *on_dual = 0;
        *layer1_start = 0;
        (*d).dual_layer_emulation = false;
        #[cfg(not(feature = "xosd"))]
        if cdvdman_isdvd() == 0 {
            return 1;
        }
        if (*d).emudvd9 == 0 {
            if dvd_dual_infochk() == 0 {
                return 0;
            }
            *on_dual = ((*d).dual_opo != 0) as i32;
            *layer1_start = (*d).dual_layer1;
            return 1;
        }
        #[cfg(feature = "osd")]
        if cdvdman_isdvd() == 0 {
            return 1;
        }
        #[cfg(not(feature = "xosd"))]
        if (*d).mmode != 2 && (*d).mmode != 0xFF {
            return 0;
        }
        let mut cdrmode = CdRMode::default();
        cdrmode.trycount = 0;
        cdrmode.spindlctrl = SCE_CD_SPIN_STM as u8;
        cdrmode.datapattern = 0; // SCECdSecS2048
        let read0_result = sceCdRead0(
            0xE,
            1,
            ptoc() as *mut c_void,
            &mut cdrmode,
            0,
            core::ptr::null_mut(),
        );
        sceCdSync(3);
        if (*d).last_error as i32 != SCE_CD_ER_NO && read0_result == 0 {
            return 0;
        }
        let mut i = 0;
        while i < 20 {
            if *ptoc().add(i + 104) != *MASTERDISC_HEADER.get_unchecked(i) {
                break;
            }
            i += 1;
        }
        if i != 20 {
            if dvd_dual_infochk() == 0 {
                return 0;
            }
            *on_dual = ((*d).dual_opo != 0) as i32;
            *layer1_start = (*d).dual_layer1;
            return 1;
        }
        if *ptoc().add(131) != 2 || (*ptoc().add(132) & 2) == 0 {
            return 1;
        }
        (*d).current_dvd = *ptoc().add(133) as i32;
        (*d).current_dvd_lsn = (*ptoc().add(134) as u32)
            .wrapping_add((*ptoc().add(135) as u32) << 8)
            .wrapping_add((*ptoc().add(136) as u32) << 16)
            .wrapping_add((*ptoc().add(137) as u32) << 24)
            .wrapping_add(1);
        (*d).dual_opo = 0;
        (*d).dual_layer1 = (*d).current_dvd_lsn;
        (*d).dual_layer_emulation = true;
        *on_dual = 1;
        *layer1_start = (*d).dual_layer1;
        1
    }
}


// --- dual-layer LSN mapping ---

/// `cdvdman_l1start`: layer-1 start LSN from the TOC sector bytes.
fn l1start(toc: *const u8) -> u32 {
    unsafe {
        let sum = (*toc.add(23)) as u32
            + (((*toc.add(22)) as u32) << 8)
            + (((*toc.add(21)) as u32) << 16);
        sum.wrapping_sub(0x30000).wrapping_add(1)
    }
}

/// `DvdDual_infochk` (non-OSD form): refresh the layer type/start from
/// the TOC. The dual-layer-emulation (two-disc) branch is not ported;
/// see the crate docs.
#[inline(never)]
fn dvd_dual_infochk() -> i32 {
    unsafe {
        let d = data();
        #[cfg(feature = "osd")]
        let mediactl_code = 3;
        #[cfg(not(feature = "osd"))]
        let mediactl_code = 4;
        if QueryIntrContext() != 0
            || !(cdvdman_mediactl(mediactl_code) != 0 || ((*d).dual_opo as u8) == 0xFF)
        {
            return 1;
        }
        (*d).use_toc = true;
        if cdvdman_readtoc(ptoc(), 0, 3) == 0 {
            (*d).use_toc = false;
            (*d).dual_opo = -1;
            return 0;
        }
        (*d).use_toc = false;
        let toc = ptoc() as *const u8;
        (*d).dual_layer1 = l1start(toc);
        let b14 = *toc.add(14);
        (*d).dual_opo = if b14 & 0x60 != 0 {
            if b14 & 0x10 != 0 {
                2
            } else {
                1
            }
        } else {
            0
        };
        if (*d).dual_layer_emulation {
            (*d).dual_layer1 = (*d).current_dvd_lsn;
            (*d).dual_opo = 0;
        }
        1
    }
}

/// `g_masterdisc_header`: marker at offset 104 of the master disc TOC.
const MASTERDISC_HEADER: &[u8] = b"PlayStation Master Disc";

/// `cdvdman_scmd_sender_3B`: tray-open style S command used by the
/// DVD9 two-disc exchange. Upstream only defines it in OSD builds but
/// declares it unconditionally, so the port defines it in every build.
#[inline(never)]
fn cdvdman_scmd_sender_3b(arg1: i32) -> i32 {
    unsafe {
        let d = data();
        let mut rdata = [0u8; 1];
        if (*d).x_model_15 && arg1 == 1 {
            return 1;
        }
        (*d).iocache = 0;
        let wdata = [arg1 as u8];
        if set_prev_command(0x3B, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1) != 0 && rdata[0] == 0 {
            v_delay(11000);
            return 1;
        }
        0
    }
}

/// `sceCdLsnDualChg`: map a logical LSN to the physical disc. On normal
/// PTP discs the second layer's LSNs are 16 sectors above the logical
/// address; with `m_dual_layer_emulation` the disc is two physical
/// discs and the user is asked to exchange them.
#[inline(never)]
fn lsn_dual_chg(lsn: u32) -> u32 {
    unsafe {
        let d = data();
        let mut layer_disk_needed: i32 = 2;
        let mut has_change_lsn = false;
        let mut change_lsn: u32 = 0;
        if cdvdman_isdvd() != 0 && dvd_dual_infochk() != 0 {
            if (*d).dual_layer_emulation {
                if (*d).current_dvd == 0 && lsn >= (*d).current_dvd_lsn {
                    layer_disk_needed = 1;
                }
                if (*d).current_dvd != 0 && lsn < (*d).current_dvd_lsn {
                    layer_disk_needed = 0;
                }
                if layer_disk_needed == 2 {
                    change_lsn = lsn.wrapping_sub(if (*d).current_dvd != 0 {
                        (*d).current_dvd_lsn
                    } else {
                        0
                    });
                    has_change_lsn = true;
                } else if !v_query_intr() {
                    let mut traychk: u32 = 0;
                    while if (*d).minver_60200 {
                        cdvdman_scmd_sender_3b(0) == 0
                    } else {
                        sceCdTrayReq(SCE_CD_TRAY_OPEN, &mut traychk) == 0
                    } {}
                    let mut cdrmode = CdRMode::default();
                    cdrmode.trycount = 0;
                    cdrmode.spindlctrl = SCE_CD_SPIN_STM as u8;
                    cdrmode.datapattern = 0; // SCECdSecS2048
                    (*d).use_toc = true;
                    while layer_disk_needed != 2 {
                        if cdvdman_isdvd() != 0 {
                            let read0_result = sceCdRead0(
                                0xE,
                                1,
                                ptoc() as *mut c_void,
                                &mut cdrmode,
                                0,
                                core::ptr::null_mut(),
                            );
                            sceCdSync(3);
                            if (*d).last_error as i32 == SCE_CD_ER_NO || read0_result != 0 {
                                let mut i = 0;
                                while i < 20 {
                                    if *ptoc().add(i + 104)
                                        != *MASTERDISC_HEADER.get_unchecked(i)
                                    {
                                        break;
                                    }
                                    i += 1;
                                }
                                if i == 20
                                    && *ptoc().add(131) == 2
                                    && (*ptoc().add(132) & 2) != 0
                                {
                                    if layer_disk_needed == *ptoc().add(133) as i32 {
                                        (*d).current_dvd = layer_disk_needed;
                                        layer_disk_needed = 2;
                                    } else {
                                        if (*d).current_dvd == 0 && lsn >= (*d).current_dvd_lsn {
                                            layer_disk_needed = 1;
                                        }
                                        while if (*d).minver_60200 {
                                            cdvdman_scmd_sender_3b(0) == 0
                                        } else {
                                            sceCdTrayReq(SCE_CD_TRAY_OPEN, &mut traychk) == 0
                                        } {}
                                    }
                                } else {
                                    while if (*d).minver_60200 {
                                        cdvdman_scmd_sender_3b(0) == 0
                                    } else {
                                        sceCdTrayReq(SCE_CD_TRAY_OPEN, &mut traychk) == 0
                                    } {}
                                }
                            }
                        } else {
                            v_delay(16000);
                        }
                    }
                    change_lsn = lsn.wrapping_sub(if (*d).current_dvd != 0 {
                        (*d).current_dvd_lsn
                    } else {
                        0
                    });
                    (*d).use_toc = false;
                    has_change_lsn = true;
                }
            } else {
                change_lsn = lsn.wrapping_sub(
                    if (*d).dual_opo != 0 && lsn >= (*d).dual_layer1 {
                        0x10
                    } else {
                        0
                    },
                );
                has_change_lsn = true;
            }
        }
        if has_change_lsn {
            change_lsn
        } else {
            lsn
        }
    }
}

/// Upstream `cdvdman_read` prologue: on DVD, abort the read when the
/// dual-layer info cannot be refreshed, otherwise map the LSN.
#[inline(never)]
fn lsn_dual_prepare(lsn: u32) -> Option<u32> {
    unsafe {
        if cdvdman_isdvd() != 0 {
            if dvd_dual_infochk() == 0 {
                return None;
            }
            return Some(lsn_dual_chg(lsn));
        }
        Some(lsn)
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
        // Upstream has no `continue` here: a failed sceCdMV only delays
        // and the first iteration always returns 1.
        #[cfg(feature = "xosd")]
        let failed = r == 0;
        #[cfg(not(feature = "xosd"))]
        let failed = r == 0 && (eflag & 0x80) != 0;
        if failed {
            v_delay(2000);
        }
        let mvored = (m_version[3] as u32) | ((m_version[2] as u32) << 8) | ((m_version[1] as u32) << 16);
        unsafe {
            let d = data();
            (*d).emudvd9 = (m_version[2] & 1) as i32;
            (*d).minver_10700 = mvored >= 0x10700;
            (*d).minver_20200 = mvored >= 0x20200;
            (*d).minver_20400 = mvored >= 0x20400;
            (*d).minver_20800 = mvored >= 0x20800;
            (*d).minver_50000 = mvored >= 0x50000;
            (*d).minver_50200 = mvored >= 0x50200;
            (*d).minver_50400 = mvored >= 0x50400;
            (*d).minver_50600 = mvored >= 0x50600;
            #[cfg(feature = "xosd")]
            {
                let _ = cdvdman_get_renewal_date(m_version.as_mut_ptr(), &mut eflag);
                (*d).vernotxxx1x = 0;
                if (*d).minver_50600 && mvored & 0xF0 == 0x10 {
                    // principle prototype machine
                    (*d).vernotxxx1x = 1;
                }
            }
            (*d).x_model_15 = mvored & 0xF == 1;
            (*d).minver_60000 = mvored >= 0x60000;
            (*d).minver_60200 = mvored >= 0x60200;
            #[cfg(feature = "osd")]
            {
                (*d).minver_60600 = mvored >= 0x60600;
            }
        }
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
        #[cfg(feature = "xosd")]
        {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*d).cd_mode_ps2_atapi = 2;
            cdvdman_change_drive(2);
            CpuResumeIntr(state);
        }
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
        #[cfg(feature = "xosd")]
        {
            if rd8(REG_PWOFF) & 0x10 != 0 {
                wr8(REG_PWOFF, 0x10);
            }
            if rd8(REG_PWOFF) & 0x08 != 0 {
                wr8(REG_PWOFF, 0x08);
            }
        }
        if rd8(REG_PWOFF) & 0x04 != 0 {
            wr8(REG_PWOFF, 0x04);
        }
        if rd8(REG_PWOFF) & 0x01 != 0 {
            wr8(REG_PWOFF, 0x01);
        }
        #[cfg(not(feature = "xosd"))]
        {
            let mut clock = CdClock::default();
            let r = sceCdReadClock(&mut clock);
            (*d).clk_flg = r != 0 && clock.stat == 0;
        }
        (*d).tray_is_open = rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 == 0;
        #[cfg(feature = "xosd")]
        {
            let mut clock = CdClock::default();
            let r = sceCdReadClock(&mut clock);
            (*d).clk_flg = r != 0 && clock.stat == 0;
        }
        cdvdman_initcfg();
        let boot_mode = QueryBootMode(6);
        (*d).no_dec_flag = if boot_mode.is_null() {
            0
        } else {
            ((*(boot_mode as *const u16) & 0xFFFC) == 0x60) as i32
        };
        let mut argres: u32 = 0;
        let mut i = 0;
        while i <= 60 && (sceCdCancelPOffRdy(&mut argres) == 0 || argres != 0) {
            v_delay(16000);
            i += 1;
        }
        #[cfg(feature = "xosd")]
        {
            let mut medium_res: u32 = 0;
            let mut medium_removal: i32 = 0;
            let mut i = 0;
            while i <= 60 && (sceCdSetMediumRemoval(0, &mut argres) == 0 || argres != 0) {
                v_delay(16000);
                i += 1;
            }
            i = 0;
            while i <= 60 {
                medium_removal = sceCdGetMediumRemoval(&mut medium_res, &mut argres);
                if !(medium_removal == 0 || argres != 0) {
                    break;
                }
                v_delay(16000);
                i += 1;
            }
            (*d).medium_removal_state = if medium_removal != 0 && argres == 0 {
                medium_res as u8
            } else {
                0
            };
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let chgsys_tmp = rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 != 0;
            (*d).cd_mode_ps2_atapi = if chgsys_tmp
                || (rd8(0x15) & 0x80 == 0 && rd8(0x0F) != 6)
            {
                2
            } else {
                1
            };
            cdvdman_change_drive((*d).cd_mode_ps2_atapi);
            CpuResumeIntr(state);
            if chgsys_tmp {
                sceCdChgSys(1);
            }
        }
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
            (*d).dec_state = 0;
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

/// `strlen` (`sysclib`).
unsafe fn c_strlen(p: *const u8) -> usize {
    let mut n = 0usize;
    while *p.add(n) != 0 {
        n += 1;
    }
    n
}

/// `strcpy` (`sysclib`).
unsafe fn c_strcpy(dst: *mut u8, src: *const u8) -> *mut u8 {
    let mut i = 0usize;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return dst;
        }
        i += 1;
    }
}

/// `strcat` (`sysclib`).
unsafe fn c_strcat(dst: *mut u8, src: *const u8) {
    c_strcpy(dst.add(c_strlen(dst)), src);
}

/// `strncpy` (`sysclib`).
unsafe fn c_strncpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0usize;
    while i < n {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return;
        }
        i += 1;
    }
}

/// `strcmp` (`sysclib`).
unsafe fn c_strcmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0usize;
    loop {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb || ca == 0 {
            return ca as i32 - cb as i32;
        }
        i += 1;
    }
}

/// `strncmp` (`sysclib`).
unsafe fn c_strncmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0usize;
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

/// `strtol` (`sysclib`), base 0/10/16/8.
unsafe fn c_strtol(mut p: *const u8, base_in: i32) -> i32 {
    while *p == b' ' || *p == b'\t' {
        p = p.add(1);
    }
    let mut neg = false;
    if *p == b'-' {
        neg = true;
        p = p.add(1);
    } else if *p == b'+' {
        p = p.add(1);
    }
    let mut base = base_in;
    if base == 0 {
        if *p == b'0' {
            if *p.add(1) == b'x' || *p.add(1) == b'X' {
                base = 16;
                p = p.add(2);
            } else {
                base = 8;
            }
        } else {
            base = 10;
        }
    }
    let mut v: i32 = 0;
    loop {
        let c = *p;
        let d = if c.is_ascii_digit() {
            (c - b'0') as i32
        } else if c.is_ascii_uppercase() {
            (c - b'A') as i32 + 10
        } else if c.is_ascii_lowercase() {
            (c - b'a') as i32 + 10
        } else {
            break;
        };
        if d >= base {
            break;
        }
        v = v.wrapping_mul(base).wrapping_add(d);
        p = p.add(1);
    }
    if neg {
        -v
    } else {
        v
    }
}

/// Append an `i32` as decimal text at `p`, returning the new end.
unsafe fn push_i32(p: *mut u8, mut v: i32) -> *mut u8 {
    let mut tmp = [0u8; 12];
    let mut n = 0usize;
    let neg = v < 0;
    let mut u = if neg { (v as u32).wrapping_neg() } else { v as u32 };
    loop {
        tmp[n] = b'0' + (u % 10) as u8;
        n += 1;
        u /= 10;
        if u == 0 {
            break;
        }
    }
    let mut out = p;
    if neg {
        *out = b'-';
        out = out.add(1);
    }
    while n > 0 {
        n -= 1;
        *out = tmp[n];
        out = out.add(1);
    }
    let _ = &mut v;
    *out = 0;
    out
}

/// `sprintf(cache_filename, "%sCache_%d_%d_%d_%d", prefix, a, b, c, e)`.
unsafe fn cache_filename(out: *mut u8, prefix: *const u8, vals: [i32; 4]) {
    let mut p = c_strcpy(out, prefix);
    let suffix = b"Cache_";
    let mut i = 0usize;
    while suffix[i] != 0 {
        *p = suffix[i];
        p = p.add(1);
        i += 1;
    }
    let mut k = 0usize;
    while k < 4 {
        p = push_i32(p, vals[k]);
        if k != 3 {
            *p = b'_';
            p = p.add(1);
        }
        k += 1;
    }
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

/// `cdvdman_devready` (`cdvdman.c`): wait up to ~1 s for the drive.
fn cdvdman_devready() -> i32 {
    unsafe {
        let d = data();
        let mut i = 0;
        while i < 100 {
            if sceCdStatus() & SCE_CD_STAT_SHELL_OPEN != 0 {
                (*d).iocache = 0;
                return -EIO_;
            }
            if sceCdDiskReady(8) & 0xC0 == 0x40 && (*d).read2_flag == 0 && (*d).ee_rpc_fno == 0 {
                return 1;
            }
            v_delay(10000);
            i += 1;
        }
        -EBUSY_
    }
}

/// `cdvdman_l0check` (`cdvdman.c`): layer-0 read with dual-layer
/// emulation or a PTP/OTP disc (`dual_opo` carries `m_opo_or_para`:
/// -1 unknown, 0 parallel, 1 PTP, 2 OTP).
fn cdvdman_l0check(layer: i32) -> bool {
    unsafe {
        let d = data();
        layer == 0 && ((*d).dual_layer_emulation || (*d).dual_opo == 1 || (*d).dual_opo == 2)
    }
}

/// `cdvdman_iormode` (`cdvdman.c`): fill a read mode from a file mode.
fn cdvdman_iormode(rmode: &mut CdRMode, fmode: i32, layer: i32) {
    unsafe {
        let d = data();
        rmode.datapattern = 0; // SCECdSecS2048
        rmode.trycount = if (*d).trycnt == -1 {
            16
        } else {
            (*d).trycnt as u8
        };
        if cdvdman_l0check(layer) {
            if (*d).spinnom == -1 {
                rmode.spindlctrl = if fmode == SCE_CD_SPIN_X1 || fmode == SCE_CD_SPIN_MX {
                    fmode as u8
                } else {
                    SCE_CD_SPIN_STM as u8
                };
                return;
            }
            if fmode != SCE_CD_SPIN_X1 && fmode != SCE_CD_SPIN_MX {
                rmode.spindlctrl = SCE_CD_SPIN_STM as u8;
                return;
            }
            rmode.spindlctrl = (*d).spinnom as u8;
        } else if (*d).spinnom == -1 {
            rmode.spindlctrl = match fmode {
                SCE_CD_SPIN_STM => SCE_CD_SPIN_STM,
                SCE_CD_SPIN_NOM => SCE_CD_SPIN_NOM,
                SCE_CD_SPIN_X1 => SCE_CD_SPIN_X1,
                SCE_CD_SPIN_X2 => SCE_CD_SPIN_X2,
                SCE_CD_SPIN_X4 => SCE_CD_SPIN_X4,
                SCE_CD_SPIN_X12 => SCE_CD_SPIN_X12,
                SCE_CD_SPIN_MX => SCE_CD_SPIN_MX,
                _ => SCE_CD_SPIN_NOM,
            } as u8;
        }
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

        match disk_type {
            SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA | SCE_CD_PS2DVD
            | SCE_CD_DVDVR | SCE_CD_DVDV | SCE_CD_ILLEGAL_MEDIA => {}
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
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut i = 0u32;
        while i < (*d).pathtblsize {
            let e = (*d).pathtbl.add(i as usize);
            (*e).m_cache_hit_count = 0;
            (*e).m_layer = 0;
            (*e).m_nsec = 0;
            (*e).m_lsn = 0;
            (*e).m_cache_path_sz = 0;
            i += 1;
        }
        (*d).cache_count = 0;
        (*d).cache_table = 0;
        (*d).cache_path_size = 0;
        CpuResumeIntr(state);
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
        // Unofficial: bounds check (upstream indexes g_cdvdman_dirtbl
        // with dsec - 1 unchecked).
        if dsec < 1 || dsec as usize > (*d).dirtbl.len() {
            (*d).fs_cdsec = 0;
            return 0;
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
                    // Unofficial: clamp to the 16-byte name (upstream
                    // copies name_len bytes unchecked).
                    let mut name_len = *dirent.add(32) as usize;
                    if name_len > 15 {
                        name_len = 15;
                    }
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

/// `sceCdSearchDir` (`cdvdman.c`).
fn sceCdSearchDir(dirname: *mut u8, layer: i32) -> i32 {
    unsafe {
        let mut fp = CdlFile::default();
        if sceCdLayerSearchFile(&mut fp, dirname, layer) != 0 {
            (*data()).fs_cdsec
        } else {
            SCE_CD_ER_READCFR
        }
    }
}

/// `sceCdReadDir` (`cdvdman.c`): directory entry `index` of the directory
/// starting at sector `dsec`.
fn sceCdReadDir(fp: *mut CdlFile, dsec: i32, index: i32, layer: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).fs_cdsec != dsec || (*d).fs_layer != layer {
            if (*d).fs_layer != layer {
                if CD_newmedia(layer) == 0 {
                    return -ENOENT_;
                }
                (*d).fs_cache = 1;
            }
            if CD_cachefile(dsec, layer) == 0 {
                return -ENOENT_;
            }
        }
        // Unofficial: bounds check (upstream indexes the table directly).
        if index < 0 || index >= (*d).filetbl.len() as i32 {
            return 0;
        }
        let ent = (*d).filetbl.as_ptr().add(index as usize);
        if (*ent).m_file_struct.name[0] != 0 {
            *fp = (*ent).m_file_struct;
            return 1;
        }
        0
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
            // Unofficial: cap the segment at name_buf's size (upstream
            // copies until a backslash with no bound).
            while j < 31 && *name.offset(i as isize + j as isize) != b'\\' {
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

// --- `cdrom:` device (upstream cdrom_* ops over the path-table cache) ---

/// `FIO_S_IFDIR`.
const FIO_S_IFDIR_C: u32 = 0x1000;
/// `FIO_S_IFREG`.
const FIO_S_IFREG_C: u32 = 0x2000;
/// `FIO_S_IRUSR`.
const FIO_S_IRUSR_C: u32 = 0x0100;
/// `FIO_S_IXUSR`.
const FIO_S_IXUSR_C: u32 = 0x0040;
/// `FIO_S_IRGRP`.
const FIO_S_IRGRP_C: u32 = 0x0020;
/// `FIO_S_IXGRP`.
const FIO_S_IXGRP_C: u32 = 0x0008;
/// `FIO_S_IROTH`.
const FIO_S_IROTH_C: u32 = 0x0004;
/// `FIO_S_IXOTH`.
const FIO_S_IXOTH_C: u32 = 0x0001;

/// `STMNBLK` (`libcdvd-common.h`): non-blocking stream mode.
const STMNBLK: u32 = 0;

// `cdvd-ioctl.h` ioctl2/devctl commands.
const CIOCSTREAMPAUSE: i32 = 0x630D;
const CIOCSTREAMRESUME: i32 = 0x630E;
const CIOCSTREAMSTAT: i32 = 0x630F;
const CDIOC_READCLOCK: i32 = 0x430C;
const CDIOC_GETDISKTYP: i32 = 0x431F;
const CDIOC_GETERROR: i32 = 0x4320;
const CDIOC_TRAYREQ: i32 = 0x4321;
const CDIOC_STATUS: i32 = 0x4322;
const CDIOC_POWEROFF: i32 = 0x4323;
const CDIOC_MMODE: i32 = 0x4324;
const CDIOC_DISKRDY: i32 = 0x4325;
const CDIOC_STREAMINIT: i32 = 0x4327;
const CDIOC_BREAK: i32 = 0x4328;
const CDIOC_SPINNOM: i32 = 0x4380;
const CDIOC_SPINSTM: i32 = 0x4381;
const CDIOC_TRYCNT: i32 = 0x4382;
const CDIOC_STANDBY: i32 = 0x4384;
const CDIOC_STOP: i32 = 0x4385;
const CDIOC_PAUSE: i32 = 0x4386;
const CDIOC_GETTOC: i32 = 0x4387;
const CDIOC_SETTIMEOUT: i32 = 0x4388;
const CDIOC_READDVDDUALINFO: i32 = 0x4389;
const CDIOC_INIT: i32 = 0x438A;
const CDIOC_FSCACHEINIT: i32 = 0x4395;
const CDIOC_FSCACHEDELETE: i32 = 0x4397;

/// `cdvdman_fillstat` (`cdvdman.c`).
#[inline(never)]
fn cdvdman_fillstat(buf: *mut IoxStat, fp: *const FiletblEntry) {
    unsafe {
        let s = &mut *buf;
        let e = &*fp;
        s.attr = 0;
        s.private_5 = 0;
        s.private_4 = 0;
        s.private_3 = 0;
        s.private_2 = 0;
        s.private_1 = 0;
        s.private_0 = 0;
        s.hisize = 0;
        let mut i = 0usize;
        while i < s.mtime.len() {
            s.mtime[i] = e.m_file_struct.date[i];
            s.atime[i] = e.m_file_struct.date[i];
            s.ctime[i] = e.m_file_struct.date[i];
            i += 1;
        }
        s.size = e.m_file_struct.size;
        s.mode = if e.m_flags & 2 != 0 {
            FIO_S_IFDIR_C | FIO_S_IXUSR_C | FIO_S_IXGRP_C | FIO_S_IXOTH_C
        } else {
            FIO_S_IFREG_C
        } | (FIO_S_IRUSR_C | FIO_S_IRGRP_C | FIO_S_IROTH_C);
    }
}

/// File-handle slot for `f->privdata` (upstream indexes directly).
#[inline(never)]
fn fh_at(file: *mut IopFile) -> *mut FhInfo {
    unsafe {
        let idx = (*file).privdata as usize;
        let d = data();
        if idx >= (*d).fh.len() {
            return core::ptr::null_mut();
        }
        (*d).fh.as_mut_ptr().add(idx)
    }
}

/// `cdrom_open` (`cdvdman.c`).
extern "C" fn cdrom_open(file: *mut IopFile, name: *const u8, mode: i32, _arg4: i32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let mut fds1 = 0usize;
        let mut emptyfdfound = false;
        let mut streamfdfound = false;
        let mut i = 0usize;
        while i < (*d).fh.len() {
            let fh = (*d).fh.as_ptr().add(i);
            if (*fh).m_fd_flags == 0 && !emptyfdfound {
                fds1 = i;
                emptyfdfound = true;
            }
            if (*fh).m_fd_flags & 8 != 0 {
                streamfdfound = true;
            }
            i += 1;
        }
        if !emptyfdfound || streamfdfound {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EMFILE_;
        }
        (*file).privdata = fds1 as *mut c_void;
        let fh = (*d).fh.as_mut_ptr().add(fds1);
        // 256-byte buffers where upstream uses 128: same strncpy limit,
        // but the ";1" append cannot run off the object (it can upstream).
        let mut filename = [0u8; 256];
        c_strncpy(filename.as_mut_ptr(), name, 128);
        cdvdman_cdfname(filename.as_mut_ptr());
        (*d).srchspd = if mode & 0x40000000 == 0 && !cdvdman_l0check((*file).unit) {
            if (*d).spinnom == -1 {
                (mode as u16) as i32
            } else {
                ((*d).spinnom != SCE_CD_SPIN_STM) as i32
            }
        } else {
            0
        };
        let mut devready_tmp: i32 = 0;
        let mut fp = CdlFile::default();
        if (*file).unit as u32 >= 2 {
            devready_tmp = -ENOENT_;
        } else if c_strncmp(name, b"sce_cdvd_lsn\0".as_ptr(), 12) == 0 {
            c_strncpy(filename.as_mut_ptr(), name, 128);
            // Unofficial: avoid out-of-bounds access (upstream comment).
            i = 12;
            while i < 128 - 5 && filename[i] != 0 && filename[i] != b'_' {
                i += 1;
            }
            if filename[i] == 0 || i >= 128 - 5 {
                devready_tmp = -ENOENT_;
            } else {
                fp.size = c_strtol(filename.as_ptr().add(i + 5), 10) as u32;
                filename[i] = 0;
                fp.lsn = c_strtol(filename.as_ptr().add(12), 10) as u32;
                if (*file).unit != 0 {
                    let mut on_dual: i32 = 0;
                    let mut layer1: u32 = 0;
                    if cdvdman_devready() < 0
                        || sceCdReadDvdDualInfo(&mut on_dual, &mut layer1) == 0
                    {
                        devready_tmp = -ENOENT_;
                    } else {
                        fp.lsn = fp.lsn.wrapping_add(layer1);
                    }
                }
            }
        } else if cfg!(feature = "osd")
            && c_strcmp(filename.as_ptr(), b"sce_dev5;1\0".as_ptr()) == 0
        {
            fp.lsn = -1i32 as u32;
            fp.size = 0;
        } else {
            devready_tmp = cdvdman_devready();
            if devready_tmp < 0 {
                v_set_event((*d).fio_fsv_evfid, 1);
                return devready_tmp;
            }
            if sceCdLayerSearchFile(&mut fp, filename.as_ptr(), (*file).unit) == 0 {
                devready_tmp = -ENOENT_;
            }
        }
        if devready_tmp < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return devready_tmp;
        }
        (*fh).m_fd_flags = 1;
        (*d).srchspd = 0;
        if mode & 0x40000000 != 0 {
            let mut rmode = CdRMode::default();
            rmode.datapattern = 0; // SCECdSecS2048
            rmode.spindlctrl = SCE_CD_SPIN_STM as u8;
            rmode.trycount = if (*d).trycnt != -1 { (*d).trycnt as u8 } else { 0 };
            if sceCdStStart(fp.lsn, &mut rmode) == 0 {
                (*fh).m_fd_flags = 0;
                v_set_event((*d).fio_fsv_evfid, 1);
                return -ENOENT_;
            }
            (*d).strmerr = 0;
            (*fh).m_fd_flags |= 8;
        }
        (*fh).m_file_lsn = fp.lsn;
        (*fh).m_read_pos = 0;
        (*fh).m_filemode = (mode & !0x40000000) as u32;
        (*fh).m_file_size = fp.size;
        (*fh).m_fd_layer = (*file).unit;
        if mode & 0x50000000 == 0x10000000 {
            devready_tmp = -ENODEV_;
            if (*d).cache_path_fd != -1 {
                devready_tmp = cdvd_odcinit(fh, true, fds1 as i32);
                if devready_tmp >= 0 {
                    (*fh).m_fd_flags |= 4;
                }
            }
        }
        if devready_tmp < 0 {
            (*fh).m_fd_flags = 0;
            (*fh).m_fd_layer = 0;
            (*fh).m_filemode = 0;
            (*fh).m_read_pos = 0;
            (*fh).m_file_size = 0;
            (*fh).m_file_lsn = 0;
            v_set_event((*d).fio_fsv_evfid, 1);
            return devready_tmp;
        }
        (*file).mode = O_RDONLY;
        v_set_event((*d).fio_fsv_evfid, 1);
        0
    }
}

/// `cdrom_close` (`cdvdman.c`).
extern "C" fn cdrom_close(file: *mut IopFile) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let fh = fh_at(file);
        if fh.is_null() {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EIO_;
        }
        if (*fh).m_fd_flags & 8 != 0 {
            (*d).strmerr = 0;
            if sceCdStStop() == 0 {
                v_set_event((*d).fio_fsv_evfid, 1);
                return -EIO_;
            }
        }
        if (*fh).m_fd_flags & 0xC == 4 && cdvd_odcinit(fh, false, (*file).privdata as i32) < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EIO_;
        }
        (*fh).m_file_lsn = 0;
        (*fh).m_file_size = 0;
        (*fh).m_read_pos = 0;
        (*fh).m_fd_flags = 0;
        (*fh).m_fd_layer = 0;
        (*fh).m_filemode = 1;
        (*file).mode = 0;
        v_set_event((*d).fio_fsv_evfid, 1);
        0
    }
}

/// `cdrom_internal_read` (`cdvdman.c`): unbuffered sector read.
extern "C" fn cdrom_internal_read(file: *mut IopFile, addr: *mut u8, mut nbytes: i32) -> i32 {
    unsafe {
        let d = data();
        let mut sectors: u32 = 1;
        let op_result = cdvdman_devready();
        if op_result < 0 {
            (*d).iocache = 0;
            return op_result;
        }
        let fh = fh_at(file);
        if fh.is_null() {
            return -EINVAL_;
        }
        let mut rmode = CdRMode::default();
        cdvdman_iormode(&mut rmode, (*fh).m_filemode as i32, (*file).unit);
        if nbytes < 0 {
            return -EINVAL_;
        }
        if nbytes as u32 > (*fh).m_file_size.wrapping_sub((*fh).m_read_pos) {
            nbytes = (*fh).m_file_size.wrapping_sub((*fh).m_read_pos) as i32;
        }
        let filesize_bsr_11 = ((*fh).m_file_size >> 11)
            + ((*fh).m_file_size & 0x7FF != 0) as u32
            + (*fh).m_file_lsn;
        let mut buf: *mut c_void = core::ptr::null_mut();
        let mut i: i32 = 0;
        let mut nbytes_segment: i32;
        while i < nbytes {
            let nbytes_cur = nbytes - i;
            if (*d).spinctl != -1 {
                rmode.spindlctrl = (*d).spinctl as u8;
                (*fh).m_filemode = match (*d).spinctl {
                    SCE_CD_SPIN_STM => 0,
                    SCE_CD_SPIN_NOM => 1,
                    SCE_CD_SPIN_X1 => 2,
                    SCE_CD_SPIN_X2 => 3,
                    SCE_CD_SPIN_X4 => 4,
                    SCE_CD_SPIN_X12 => 5,
                    _ => 1,
                } as u32;
            }
            let mut pos_sub_2048: i32 = 0;
            let mut lbn = (*fh).m_file_lsn + ((*fh).m_read_pos.wrapping_add(i as u32) >> 11);
            let lbn_tmp = lbn;
            let pos_extra = ((*fh).m_read_pos.wrapping_add(i as u32) & 0x7FF) as i32;
            if nbytes_cur <= 0x4000 {
                nbytes_segment = nbytes_cur;
                let nbytes_div_2048 = (nbytes_cur / 0x800) + ((nbytes_cur & 0x7FF != 0) as i32);
                sectors = (nbytes_div_2048 + ((pos_extra != 0) as i32)) as u32;
            } else {
                nbytes_segment = 0x4000;
                if !buf.is_null()
                    && (*fh).m_read_pos.wrapping_add(i as u32) & 0x7FF != 0
                    && (*d).iocache != 0
                {
                    lbn += 1;
                    pos_sub_2048 = 0x800 - pos_extra;
                    core::ptr::copy_nonoverlapping(
                        fsvrbuf_ptr().add(0x800 * (sectors as usize - 1) + pos_extra as usize),
                        addr.add(i as usize),
                        (0x800 - pos_extra) as usize,
                    );
                    (*d).iocache = 0;
                    sectors = 8;
                } else {
                    sectors = 8 + (((*fh).m_read_pos.wrapping_add(i as u32) & 0x7FF != 0) as u32);
                }
            }
            buf = fsvrbuf_ptr() as *mut c_void;
            if sectors > filesize_bsr_11.wrapping_sub(lbn) {
                sectors = filesize_bsr_11.wrapping_sub(lbn);
            }
            if (*d).iocache != 0
                && lbn >= (*d).lcn_offset
                && (*d).lcn_offset.wrapping_add((*d).numbytes_offset) >= lbn.wrapping_add(sectors)
            {
                core::ptr::copy_nonoverlapping(
                    (buf as *const u8)
                        .add(0x800 * lbn.wrapping_sub((*d).lcn_offset) as usize + pos_extra as usize),
                    addr.add(i as usize),
                    nbytes_segment as usize,
                );
            } else if (addr.add(i as usize) as usize & 3) != 0
                || pos_extra != 0
                || nbytes_segment != 0x4000
            {
                let mut sec: u32 = if sectors >= 8 { sectors } else { 8 };
                if sec > filesize_bsr_11.wrapping_sub(lbn) {
                    sec = filesize_bsr_11.wrapping_sub(lbn);
                }
                let sectors_count: u32 = if sec >= 9 { sec - 8 } else { 0 };
                if sectors_count != 0 {
                    while sceCdRE(lbn, sectors_count, buf, &mut rmode) == 0 {
                        if sceCdStatus() & SCE_CD_STAT_SHELL_OPEN != 0 {
                            (*d).iocache = 0;
                            (*d).spinctl = -1;
                            return -EIO_;
                        }
                        v_delay(10000);
                    }
                    sceCdSync(0);
                    if sceCdGetError() != SCE_CD_ER_NO {
                        (*d).iocache = 0;
                        break;
                    }
                }
                while sceCdRE(
                    lbn.wrapping_add(sectors_count),
                    sec.wrapping_sub(sectors_count),
                    (buf as *mut u8).add(0x800 * sectors_count as usize) as *mut c_void,
                    &mut rmode,
                ) == 0
                {
                    if sceCdStatus() & SCE_CD_STAT_SHELL_OPEN != 0 {
                        (*d).iocache = 0;
                        (*d).spinctl = -1;
                        return -EIO_;
                    }
                    v_delay(10000);
                }
                sceCdSync(0);
                if sceCdGetError() != SCE_CD_ER_NO {
                    (*d).iocache = 0;
                    break;
                }
                (*d).lcn_offset = lbn_tmp;
                (*d).numbytes_offset = sec;
                (*d).iocache = 1;
                core::ptr::copy_nonoverlapping(
                    fsvrbuf_ptr().add(if pos_sub_2048 == 0 { pos_extra as usize } else { 0 }),
                    addr.add((pos_sub_2048 + i) as usize),
                    (nbytes_segment - pos_sub_2048) as usize,
                );
            } else {
                while sceCdRE(lbn, sectors, addr.add(i as usize) as *mut c_void, &mut rmode) == 0 {
                    if sceCdStatus() & SCE_CD_STAT_SHELL_OPEN != 0 {
                        (*d).iocache = 0;
                        (*d).spinctl = -1;
                        return -EIO_;
                    }
                    v_delay(10000);
                }
                sceCdSync(0);
                let last_err = sceCdGetError();
                (*d).iocache = 0;
                if last_err != SCE_CD_ER_NO {
                    break;
                }
            }
            if nbytes_segment <= 0 {
                (*d).spinctl = -1;
                return nbytes_segment;
            }
            i += nbytes_segment;
        }
        (*fh).m_read_pos = (*fh).m_read_pos.wrapping_add(i as u32);
        (*d).spinctl = -1;
        i
    }
}

/// `cdrom_stream_read` (`cdvdman.c`).
extern "C" fn cdrom_stream_read(file: *mut IopFile, bbuf: *mut u8, nbytes: i32) -> i32 {
    unsafe {
        let d = data();
        let fh = fh_at(file);
        if fh.is_null() {
            return -EIO_;
        }
        (*d).strmerr = 0;
        let mut rmode = CdRMode::default();
        cdvdman_iormode(&mut rmode, (*fh).m_filemode as i32, (*file).unit);
        rmode.spindlctrl = SCE_CD_SPIN_STM as u8;
        rmode.trycount = 0;
        let _ = rmode;
        let mut err: u32 = (*d).strmerr as u32;
        let buf = sceCdStRead((nbytes >> 11) as u32, bbuf as *mut u32, STMNBLK, &mut err);
        (*d).strmerr = err as i32;
        (*fh).m_read_pos = (*fh).m_read_pos.wrapping_add((buf as u32) << 11);
        buf << 11
    }
}

/// `cdrom_read` (`cdvdman.c`): dispatch stream / direct / cache reads.
extern "C" fn cdrom_read(file: *mut IopFile, buf: *mut u8, nbytes: i32) -> i32 {
    unsafe {
        let d = data();
        if nbytes < 0 {
            return -EINVAL_;
        }
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let fh = fh_at(file);
        if fh.is_null() {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EIO_;
        }
        if cdvdman_mediactl(2) != 0 {
            (*d).iocache = 0;
            cdvdman_invcaches();
        }
        let mut rc;
        if (*fh).m_fd_flags & 8 != 0 {
            rc = cdrom_stream_read(file, buf, nbytes);
        } else if (*fh).m_fd_flags & 4 == 0 {
            rc = cdrom_internal_read(file, buf, nbytes);
        } else {
            rc = cdrom_internal_cache_read(file, nbytes);
            if rc != 0 {
                if rc != -EBUSY_ {
                    if rc != 1 {
                        (*fh).m_fd_flags &= !4;
                        rc = -EIO_;
                        cdvd_odcinit(fh, false, (*file).privdata as i32);
                    } else {
                        rc = cdvdfile_cache_fill_read(file, buf as *mut c_void, nbytes);
                    }
                }
            } else {
                rc = cdvdfile_cache_read(file, buf as *mut c_void, nbytes);
            }
            if rc == -EBUSY_ || rc == -ECOMM_ {
                cdvdman_cache_invalidate(fh, (*file).privdata as i32);
            }
            if rc < 0 {
                rc = cdrom_internal_read(file, buf, nbytes);
            }
        }
        v_set_event((*d).fio_fsv_evfid, 1);
        rc
    }
}

/// `cdrom_ioctl` (`cdvdman.c`, non-OSD cases): `0x10000` sets the
/// spindle speed through the IOP path; everything else is `-EIO`.
extern "C" fn cdrom_ioctl_op(_file: *mut IopFile, arg: i32, param: *mut c_void) -> i32 {
    match arg {
        #[cfg(feature = "osd")]
        0x6310 => cop0_prid() as i32,
        #[cfg(feature = "osd")]
        0x6311 => unsafe {
            if cop0_prid() < 35 {
                return -22; // -EINVAL
            }
            let p = 0xBF80_8284usize as *mut u32;
            if *(param as *const u32) != 0 {
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) | 1);
            } else {
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !1);
            }
            0
        },
        #[cfg(feature = "osd")]
        0x6312 => unsafe {
            if cop0_prid() >= 35 {
                (core::ptr::read_volatile(0xBF80_8284usize as *const u32) & 1) as i32
            } else {
                -22
            }
        },
        0x10000 => {
            unsafe {
                (*data()).spinnom = -1;
            }
            sceCdSpinCtrlIOP(param as u32);
            0
        }
        #[cfg(feature = "osd")]
        0x10008 => unsafe {
            let p = param as *const u32;
            sceCdDecSet(*p as u8, *p.add(1) as u8, *p.add(2) as u8);
            0
        },
        #[cfg(feature = "osd")]
        0x10020 => unsafe {
            let p = param as *const u32;
            if sceCdReadKey(*p as u8, *p.add(1) as u8, *p.add(2), (param as *mut u8).add(12)) != 0 {
                1
            } else {
                -16 // -EBUSY
            }
        },
        #[cfg(feature = "osd")]
        0x10030 => sceCdGetDiskType(),
        _ => -EIO_,
    }
}

/// `cdrom_ioctl2` (`cdvdman.c`): stream pause/resume/stat.
extern "C" fn cdrom_ioctl2(
    file: *mut IopFile,
    request: i32,
    _argp: *mut c_void,
    _arglen: u32,
    _bufp: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let fh = fh_at(file);
        let mut retval = -EIO_;
        if !fh.is_null() && (*fh).m_fd_flags & 8 != 0 {
            match request {
                CIOCSTREAMPAUSE => {
                    if sceCdStPause() != 0 {
                        retval = 0;
                    }
                }
                CIOCSTREAMRESUME => {
                    if sceCdStResume() != 0 {
                        retval = 0;
                    }
                }
                CIOCSTREAMSTAT => retval = sceCdStStat(),
                _ => {}
            }
        }
        v_set_event((*d).fio_fsv_evfid, 1);
        retval
    }
}

/// `cdrom_devctl` (`cdvdman.c`, non-OSD/DNAS cases + FSCACHE).
extern "C" fn cdrom_devctl(
    _file: *mut IopFile,
    _name: *const u8,
    cmd: i32,
    argp: *mut c_void,
    arglen: u32,
    bufp: *mut c_void,
    _buflen: u32,
) -> i32 {
    unsafe {
        let d = data();
        let mut retval2: i32 = 0;
        let mut efbits: u32 = 0;
        let mut scres_unused: i32 = 0;
        if cmd != CDIOC_BREAK {
            v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        }
        match cmd {
            CDIOC_READCLOCK => {
                let mut i = 0;
                while i < 3 && retval2 == 0 {
                    v_wait_event((*d).scmd_evfid, 1, WEF_AND, &mut efbits);
                    retval2 = sceCdReadClock(bufp as *mut CdClock);
                    i += 1;
                }
                retval2 = if retval2 != 1 { -EIO_ } else { 0 };
            }
            CDIOC_GETDISKTYP => {
                *(bufp as *mut u32) = sceCdGetDiskType() as u32;
            }
            CDIOC_GETERROR => {
                let e = if (*d).strmerr != 0 {
                    (*d).strmerr
                } else {
                    sceCdGetError()
                };
                *(bufp as *mut u32) = e as u32;
            }
            CDIOC_TRAYREQ => {
                retval2 = if sceCdTrayReq(*(argp as *const u32) as i32, bufp as *mut u32) != 1 {
                    -EIO_
                } else {
                    0
                };
            }
            CDIOC_STATUS => {
                *(bufp as *mut u32) = sceCdStatus() as u32;
            }
            CDIOC_POWEROFF => {
                let mut i = 0;
                while i < 3 && retval2 == 0 {
                    v_wait_event((*d).scmd_evfid, 1, WEF_AND, &mut efbits);
                    retval2 = sceCdPowerOff(bufp as *mut u32);
                    i += 1;
                }
                retval2 = if retval2 != 1 { -EIO_ } else { 0 };
            }
            CDIOC_MMODE => {
                sceCdMmode(*(argp as *const u32) as i32);
            }
            CDIOC_DISKRDY => {
                *(bufp as *mut u32) = sceCdDiskReady(*(argp as *const u32) as i32) as u32;
            }
            CDIOC_STREAMINIT => {
                let a = *(argp as *const u32);
                let b = *((argp as *const u32).add(1));
                let c = *((argp as *const u32).add(2)) as *mut c_void;
                retval2 = if sceCdStInit(a, b, c) == 0 { -EIO_ } else { 0 };
            }
            CDIOC_BREAK => {
                retval2 = if sceCdBreak() == 0 { -EIO_ } else { 0 };
                sceCdSync(4);
            }
            CDIOC_SPINNOM => {
                (*d).spinnom = SCE_CD_SPIN_NOM;
            }
            CDIOC_SPINSTM => {
                (*d).spinnom = SCE_CD_SPIN_STM;
            }
            CDIOC_TRYCNT => {
                (*d).trycnt = *(argp as *const u8) as i32;
            }
            0x4383 => {
                retval2 = if sceCdSeek(*(argp as *const u32)) != 1 { -EIO_ } else { 0 };
                sceCdSync(6);
            }
            CDIOC_STANDBY => {
                retval2 = if sceCdStandby() != 1 { -EIO_ } else { 0 };
                sceCdSync(4);
            }
            CDIOC_STOP => {
                retval2 = if sceCdStop() != 1 { -EIO_ } else { 0 };
                sceCdSync(4);
            }
            CDIOC_PAUSE => {
                retval2 = if sceCdPause() != 1 { -EIO_ } else { 0 };
                sceCdSync(6);
            }
            CDIOC_GETTOC => match sceCdGetDiskType() {
                SCE_CD_PSCD | SCE_CD_PSCDDA | SCE_CD_PS2CD | SCE_CD_PS2CDDA => {
                    retval2 = if sceCdGetToc(bufp as *mut u8) != 1 { -EIO_ } else { 0 };
                }
                _ => {}
            },
            CDIOC_SETTIMEOUT => {
                retval2 = if sceCdSetTimeout(1, *(argp as *const u32) as i32) != 1 {
                    -EIO_
                } else {
                    0
                };
            }
            CDIOC_READDVDDUALINFO => {
                let mut on_dual_tmp: i32 = 0;
                retval2 = if sceCdReadDvdDualInfo(&mut on_dual_tmp, bufp as *mut u32) == 0 {
                    -EIO_
                } else {
                    0
                };
            }
            CDIOC_INIT => {
                sceCdInit(*(argp as *const u32) as i32);
                retval2 = 0;
            }
            0x438C => {
                (*d).spinnom = SCE_CD_SPIN_X1;
            }
            0x438D => {
                (*d).spinnom = SCE_CD_SPIN_X2;
            }
            0x438E => {
                (*d).spinnom = SCE_CD_SPIN_X4;
            }
            0x438F => {
                (*d).spinnom = SCE_CD_SPIN_X12;
            }
            0x4390 => {
                (*d).spinnom = SCE_CD_SPIN_MX;
            }
            0x4391 => {
                *(bufp as *mut u32) = sceCdSC(0xFFFF_FFF5u32 as i32, &mut scres_unused) as u32;
            }
            0x4392 => {
                retval2 = if sceCdApplySCmd(
                    *(argp as *const u8),
                    (argp as *const u8).add(4) as *const c_void,
                    arglen.wrapping_sub(4) as u16,
                    bufp,
                ) != 1
                {
                    -EIO_
                } else {
                    0
                };
            }
            CDIOC_FSCACHEINIT => {
                retval2 = -EBUSY_;
                if (*d).cache_path_fd == -1 {
                    retval2 = -EINVAL_;
                    let sc_tmp_2 = argp as *mut u8;
                    let mut i: u32 = 0;
                    while i < arglen && *sc_tmp_2.add(i as usize) != 0 && *sc_tmp_2.add(i as usize) != b',' {
                        (*d).cache_name[i as usize] = *sc_tmp_2.add(i as usize);
                        i += 1;
                    }
                    let sc_tmp_3 = i;
                    if i <= arglen {
                        i += 1;
                        while i < arglen && *sc_tmp_2.add(i as usize) != 0 && *sc_tmp_2.add(i as usize) != b',' {
                            i += 1;
                        }
                    }
                    if i <= arglen {
                        *sc_tmp_2.add(i as usize) = 0;
                        (*d).cache_sector_count = c_strtol((argp as *const u8).add(sc_tmp_3 as usize), 10);
                        retval2 = path_tbl_init(
                            c_strtol(sc_tmp_2.add(i as usize + 1), 10) as u32,
                            (*d).cache_name.as_mut_ptr(),
                            true,
                        );
                    }
                }
            }
            CDIOC_FSCACHEDELETE => {
                let mut i = 0usize;
                while i < (*d).fh.len() && (*d).fh[i].m_fd_flags & 4 == 0 {
                    i += 1;
                }
                retval2 = if i == (*d).fh.len() {
                    path_tbl_init(0, core::ptr::null_mut(), false)
                } else {
                    -EBUSY_
                };
            }
            _ => {
                retval2 = -EIO_;
            }
        }
        if cmd != CDIOC_BREAK {
            v_set_event((*d).fio_fsv_evfid, 1);
        }
        retval2
    }
}

/// `cdrom_lseek` (`cdvdman.c`).
extern "C" fn cdrom_lseek(file: *mut IopFile, offset: i32, pos: i32) -> i32 {
    unsafe {
        let d = data();
        let mut retval = -EPERM_;
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let fh = fh_at(file);
        if fh.is_null() {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EIO_;
        }
        match pos {
            0 => retval = offset,
            1 => retval = (*fh).m_read_pos as i32 + offset,
            2 => retval = (*fh).m_file_size as i32 - offset,
            _ => {}
        }
        if retval > (*fh).m_file_size as i32 {
            retval = (*fh).m_file_size as i32;
        }
        (*fh).m_read_pos = retval as u32;
        if (*fh).m_fd_flags & 8 != 0 {
            if sceCdStSeekF((*fh).m_file_lsn + (retval as u32) / 0x800) == 0 {
                retval = -EIO_;
            }
        }
        v_set_event((*d).fio_fsv_evfid, 1);
        retval
    }
}

/// `cdrom_dopen` (`cdvdman.c`).
extern "C" fn cdrom_dopen(file: *mut IopFile, dirname: *const u8) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let mut i = 0usize;
        while i < (*d).fh.len() && (*d).fh[i].m_fd_flags != 0 {
            i += 1;
        }
        if i == (*d).fh.len() {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EMFILE_;
        }
        (*file).privdata = i as *mut c_void;
        let devready = cdvdman_devready();
        if devready < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return devready;
        }
        let mut path_name = [0u8; 256];
        c_strncpy(path_name.as_mut_ptr(), dirname, 128);
        if c_strcmp(path_name.as_ptr(), b".\0".as_ptr()) == 0 {
            c_strcpy(path_name.as_mut_ptr(), b"\\.\0".as_ptr());
        }
        let mut path_name_ind = c_strlen(path_name.as_ptr());
        path_name_ind -= if path_name_ind >= 2 { 2 } else { 0 };
        if c_strcmp(path_name.as_ptr().add(path_name_ind), b"\\.\0".as_ptr()) != 0 {
            c_strcat(path_name.as_mut_ptr(), b"\\.\0".as_ptr());
        }
        if (*file).unit as u32 >= 2 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -ENOENT_;
        }
        (*d).fh[i].m_file_lsn = 0;
        (*d).srchspd = 0;
        let file_lsn_tmp = sceCdSearchDir(path_name.as_mut_ptr(), (*file).unit);
        if file_lsn_tmp < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -ENOENT_;
        }
        (*d).fh[i].m_file_lsn = file_lsn_tmp as u32;
        (*d).fh[i].m_read_pos = 0;
        (*d).fh[i].m_filemode = 0;
        (*d).fh[i].m_fd_flags = 1;
        (*d).fh[i].m_fd_layer = (*file).unit;
        v_set_event((*d).fio_fsv_evfid, 1);
        0
    }
}

/// `cdrom_getstat` (`cdvdman.c`).
extern "C" fn cdrom_getstat(file: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let devready = cdvdman_devready();
        if devready < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return devready;
        }
        let mut filename = [0u8; 256];
        c_strncpy(filename.as_mut_ptr(), name, 128);
        if c_strcmp(filename.as_ptr(), b".\0".as_ptr()) == 0 {
            c_strcpy(filename.as_mut_ptr(), b"\\.\0".as_ptr());
        }
        if c_strcmp(filename.as_ptr(), b"\\\0".as_ptr()) == 0 {
            c_strcpy(filename.as_mut_ptr(), b"\\.\0".as_ptr());
        }
        if c_strlen(filename.as_ptr()) == 0 {
            c_strcpy(filename.as_mut_ptr(), b"\\.\0".as_ptr());
        }
        (*d).srchspd = 0;
        let mut fp = FiletblEntry {
            m_file_struct: CdlFile::default(),
            m_flags: 0,
        };
        if sceCdLayerSearchFile(&mut fp.m_file_struct, filename.as_ptr(), (*file).unit) == 0
            && !(cdvdman_cdfname(filename.as_mut_ptr()) != 0
                && sceCdLayerSearchFile(&mut fp.m_file_struct, filename.as_ptr(), (*file).unit) != 0)
        {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -ENOENT_;
        }
        cdvdman_fillstat(stat, &fp);
        v_set_event((*d).fio_fsv_evfid, 1);
        1
    }
}

/// `cdrom_dread` (`cdvdman.c`).
extern "C" fn cdrom_dread(file: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    unsafe {
        let d = data();
        let mut fp = FiletblEntry {
            m_file_struct: CdlFile::default(),
            m_flags: 0,
        };
        let mut efbits: u32 = 0;
        v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let mut devready = cdvdman_devready();
        if devready < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return devready;
        }
        let fh = fh_at(file);
        if fh.is_null() {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -EIO_;
        }
        (*d).srchspd = 0;
        devready = sceCdReadDir(&mut fp.m_file_struct, (*fh).m_file_lsn as i32, (*fh).m_read_pos as i32, (*fh).m_fd_layer);
        if devready < 0 {
            v_set_event((*d).fio_fsv_evfid, 1);
            return -ENOENT_;
        }
        if devready != 0 {
            (*fh).m_read_pos = (*fh).m_read_pos.wrapping_add(1);
            devready = c_strlen(fp.m_file_struct.name.as_ptr()) as i32;
        }
        c_strncpy((*buf).name.as_mut_ptr(), fp.m_file_struct.name.as_ptr(), (*buf).name.len());
        cdvdman_fillstat(&mut (*buf).stat, &fp);
        v_set_event((*d).fio_fsv_evfid, 1);
        devready
    }
}

/// `cdvd_odcinit` (`cdvdman.c`): open/close the per-file cluster cache.
fn cdvd_odcinit(fh: *mut FhInfo, open_or_close: bool, id: i32) -> i32 {
    unsafe {
        let d = data();
        let mut cache_name_buf = [0u8; 512];
        cache_filename(
            cache_name_buf.as_mut_ptr(),
            (*d).cache_name.as_ptr(),
            [(*fh).m_fd_layer, (*fh).m_file_lsn as i32, (*fh).m_file_size as i32, id],
        );
        let mut cache_remove_result: i32 = 0;
        let mut cache_result: i32 = 0;
        let mut cache_file_fd_new: i32 = 0;
        let mut file_size_bsr_3: u32 = 0;
        let mut file_size_bsr_17: u32 = 0;
        let mut ioctl_arg: u32 = 0;
        (*d).iocache = 0;
        if open_or_close {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*fh).m_fd_rbsize = if (*d).cache_sector_count != 0 {
                ((*d).cache_sector_count as u32) << 11
            } else {
                0x800
            };
            (*fh).m_fd_rcvbuf = AllocSysMemory(1, (*fh).m_fd_rbsize as i32, core::ptr::null_mut()) as *mut u8;
            if (*fh).m_fd_rcvbuf.is_null() {
                CpuResumeIntr(state);
                return -ENOMEM_;
            }
            CpuResumeIntr(state);
            (*fh).m_cache_file_fd = -1;
            cache_result = iomanX_open(cache_name_buf.as_ptr(), O_TRUNC | O_CREAT | O_RDWR, 0x1FF);
            cache_file_fd_new = cache_result;
            if cache_result >= 0 {
                let file_size_sectors = ((*fh).m_file_size >> 11)
                    + (((*fh).m_file_size & 0x7FF != 0) as u32);
                file_size_bsr_3 = (file_size_sectors >> 3) + ((file_size_sectors & 7 != 0) as u32);
                let file_size_bsr_6 = (file_size_bsr_3 >> 3) + ((file_size_bsr_3 & 7 != 0) as u32);
                file_size_bsr_17 = (file_size_bsr_6 >> 11) + ((file_size_bsr_6 & 0x7FF != 0) as u32);
                ioctl_arg = (file_size_bsr_17 + file_size_sectors + 8) << 11;
                let mut i = 0u32;
                while i < (*fh).m_fd_rbsize {
                    *(*fh).m_fd_rcvbuf.add(i as usize) = 0;
                    i += 1;
                }
                if c_strncmp(cache_name_buf.as_ptr(), b"pfs\0".as_ptr(), 3) == 0 {
                    cache_result = iomanX_ioctl2(
                        cache_file_fd_new,
                        PIOCALLOC,
                        &mut ioctl_arg as *mut u32 as *mut c_void,
                        4,
                        core::ptr::null_mut(),
                        0,
                    );
                }
            }
            if cache_result >= 0 {
                cache_result = iomanX_lseek(cache_file_fd_new, 0, 0);
            }
            if cache_result >= 0 {
                if (*d).cache_sector_count == 0 {
                    panic!();
                }
                let mut i = 0i32;
                while i < ((*d).cache_sector_count << 11) {
                    *fsvrbuf_ptr().add(i as usize) = 0;
                    i += 1;
                }
                let mut i = 0i32;
                while i < (((ioctl_arg >> 11) / (*d).cache_sector_count as u32) as i32) {
                    cache_result = iomanX_write(
                        cache_file_fd_new,
                        fsvrbuf_ptr() as *const c_void,
                        (*d).cache_sector_count << 11,
                    );
                    if cache_result != ((*d).cache_sector_count << 11) {
                        if cache_result >= 0 {
                            cache_result = -EIO_;
                        }
                        break;
                    }
                    i += 1;
                }
            }
            if cache_result >= 0 {
                let mut i = (ioctl_arg >> 11)
                    - (*d).cache_sector_count as u32
                        * ((ioctl_arg >> 11) / (*d).cache_sector_count as u32);
                while i > 0 {
                    cache_result = iomanX_write(cache_file_fd_new, (*fh).m_fd_rcvbuf as *const c_void, 0x800);
                    if cache_result != 0x800 {
                        if cache_result >= 0 {
                            cache_result = -EIO_;
                        }
                        break;
                    }
                    i -= 1;
                }
            }
        }
        if !open_or_close || cache_result < 0 {
            if (*fh).m_cache_file_fd != -1 {
                cache_remove_result = iomanX_close((*fh).m_cache_file_fd);
                if cache_remove_result >= 0 {
                    if c_strncmp(cache_name_buf.as_ptr(), b"pfs\0".as_ptr(), 3) == 0 {
                        cache_remove_result = iomanX_remove(cache_name_buf.as_ptr());
                    } else if c_strncmp(cache_name_buf.as_ptr(), b"host\0".as_ptr(), 4) == 0 {
                        cache_remove_result = 0;
                        iomanX_remove(cache_name_buf.as_ptr());
                    }
                }
            }
            (*fh).m_cache_file_fd = -1;
            (*fh).m_max_cluster = core::ptr::null_mut();
            (*fh).m_cluster_cur = -1;
            (*fh).m_sector_count_total = 0;
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            FreeSysMemory((*fh).m_fd_rcvbuf as *mut c_void);
            CpuResumeIntr(state);
            (*fh).m_fd_rcvbuf = core::ptr::null_mut();
            if !open_or_close {
                return cache_remove_result;
            }
            return cache_result;
        }
        (*fh).m_sector_count_total = (file_size_bsr_17 << 11) as i32;
        (*fh).m_cache_file_fd = cache_file_fd_new;
        (*fh).m_max_cluster = file_size_bsr_3 as *mut c_void;
        (*fh).m_cluster_cur = -1;
        0
    }
}

/// `cdvdman_cache_invalidate` (`cdvdman.c`).
fn cdvdman_cache_invalidate(fh: *mut FhInfo, index: i32) -> i32 {
    unsafe {
        if (*fh).m_cluster_cur == -1 {
            return 0;
        }
        (*fh).m_cluster_cur = -1;
        let mut i = 0u32;
        while i < (*fh).m_fd_rbsize {
            *(*fh).m_fd_rcvbuf.add(i as usize) = 0;
            i += 1;
        }
        let mut fileio_res = iomanX_lseek((*fh).m_cache_file_fd, 0, 0);
        if fileio_res >= 0 {
            let mut i = 0u32;
            while i < ((*fh).m_sector_count_total as u32 >> 11) {
                fileio_res = iomanX_write(
                    (*fh).m_cache_file_fd,
                    (*fh).m_fd_rcvbuf as *const c_void,
                    0x800,
                );
                if fileio_res < 0 {
                    break;
                }
                i += 1;
            }
        }
        if fileio_res >= 0 {
            return fileio_res;
        }
        (*fh).m_fd_flags &= !4;
        cdvd_odcinit(fh, false, index);
        fileio_res
    }
}

/// `cdvdman_invcaches` (`cdvdman.c`).
fn cdvdman_invcaches() -> i32 {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < (*d).fh.len() {
            if (*d).fh[i].m_fd_flags & 4 != 0 {
                cdvdman_cache_invalidate((*d).fh.as_mut_ptr().add(i), i as i32);
            }
            i += 1;
        }
        0
    }
}

/// `cdrom_internal_cache_read` (`cdvdman.c`): are `nbytes` worth of
/// clusters already cached?
fn cdrom_internal_cache_read(file: *mut IopFile, nbytes: i32) -> i32 {
    unsafe {
        let d = data();
        let fh = fh_at(file);
        if fh.is_null() {
            return -EINVAL_;
        }
        if cdvdman_devready() < 0 {
            (*d).iocache = 0;
            return -EBUSY_;
        }
        if (*fh).m_cluster_cur == -1 {
            if ((8 * (*fh).m_fd_rbsize) as usize) < (*fh).m_max_cluster as usize {
                (*fh).m_cluster_cur = (((*fh).m_read_pos >> 14) & !0x7) as i32;
                if iomanX_lseek((*fh).m_cache_file_fd, (*fh).m_cluster_cur >> 3, 0) < 0
                    || iomanX_read(
                        (*fh).m_cache_file_fd,
                        (*fh).m_fd_rcvbuf as *mut c_void,
                        (*fh).m_fd_rbsize as i32,
                    ) < 0
                {
                    (*fh).m_cluster_cur = -1;
                    return -EIO_;
                }
            } else {
                (*fh).m_cluster_cur = -2;
            }
        }
        let readpos_plus_nbytes: i16 = ((*fh).m_read_pos.wrapping_add(nbytes as u32)) as i16;
        let rpn_i = readpos_plus_nbytes as i32;
        let readpos_plus_nbytes_bsr_14 =
            (rpn_i >> 14) - (if rpn_i & 0x3FFF == 0 { 1 } else { 0 });
        let readpos_plus_nbytes_bsr_14 = readpos_plus_nbytes_bsr_14 as u32;
        let readpos_bsr_14 = ((*fh).m_read_pos >> 14) as i32;
        let mut cluster_cur = (*fh).m_cluster_cur;
        if cluster_cur < 0 {
            cluster_cur = 0;
        } else if (readpos_bsr_14 as u32) < (cluster_cur as u32)
            || readpos_plus_nbytes_bsr_14
                >= (cluster_cur as u32).wrapping_add(8 * (*fh).m_fd_rbsize)
        {
            if iomanX_lseek((*fh).m_cache_file_fd, cluster_cur >> 3, 0) < 0 {
                (*fh).m_cluster_cur = -1;
                return -EIO_;
            }
            let cluster_write_tmp2 = if (*fh).m_max_cluster as u32
                >= (*fh).m_cluster_cur.wrapping_add(8 * (*fh).m_fd_rbsize as i32) as u32
            {
                (*fh).m_fd_rbsize
            } else {
                ((*fh).m_max_cluster as u32)
                    .wrapping_sub((*fh).m_cluster_cur as u32)
                    .wrapping_add(7)
                    >> 3
            };
            if iomanX_write(
                (*fh).m_cache_file_fd,
                (*fh).m_fd_rcvbuf as *const c_void,
                cluster_write_tmp2 as i32,
            ) != cluster_write_tmp2 as i32
            {
                (*fh).m_cluster_cur = -1;
                return -EIO_;
            }
            let mut readpos_band = (readpos_bsr_14 & !0x7) as u32;
            (*fh).m_cluster_cur = readpos_band as i32;
            readpos_band += if readpos_bsr_14 < 0 { 7 } else { 0 };
            let read_len = if ((*fh).m_max_cluster as u32)
                < ((*fh).m_cluster_cur as u32).wrapping_add(8 * (*fh).m_fd_rbsize)
            {
                ((*fh).m_max_cluster as u32)
                    .wrapping_sub((*fh).m_cluster_cur as u32)
                    .wrapping_add(7)
                    >> 3
            } else {
                (*fh).m_fd_rbsize
            };
            if iomanX_lseek((*fh).m_cache_file_fd, (readpos_band >> 3) as i32, 0) < 0
                || iomanX_read(
                    (*fh).m_cache_file_fd,
                    (*fh).m_fd_rcvbuf as *mut c_void,
                    read_len as i32,
                ) < 0
            {
                (*fh).m_cluster_cur = -1;
                return -EIO_;
            }
            cluster_cur = (*fh).m_cluster_cur;
        }
        let mut i: u32 = readpos_bsr_14 as u32;
        while i <= readpos_plus_nbytes_bsr_14 {
            let bit_idx = i.wrapping_sub(cluster_cur as u32);
            let byte = *(*fh).m_fd_rcvbuf.add((bit_idx >> 3) as usize) as i32;
            if (byte >> (bit_idx & 7)) & 1 == 0 {
                break;
            }
            i += 1;
        }
        (i <= readpos_plus_nbytes_bsr_14) as i32
    }
}

/// `cdrom_internal_write_cache` (`cdvdman.c`): fill missing clusters
/// of the cache file from disc.
fn cdrom_internal_write_cache(file: *mut IopFile, mut nbytes: u32) -> i32 {
    unsafe {
        let d = data();
        (*d).iocache = 0;
        if cdvdman_devready() < 0 {
            return -EBUSY_;
        }
        let fh = fh_at(file);
        if fh.is_null() {
            return -EIO_;
        }
        if nbytes > (*fh).m_file_size.wrapping_sub((*fh).m_read_pos) {
            nbytes = (*fh).m_file_size.wrapping_sub((*fh).m_read_pos);
        }
        if nbytes == 0 {
            return 0;
        }
        let cur = ((*fh).m_read_pos.wrapping_add(nbytes) >> 14)
            - ((*fh).m_read_pos.wrapping_add(nbytes) & 0x3FFF == 0) as u32;
        let rst = (*fh).m_read_pos >> 14;
        let cluster_cur = if (*fh).m_cluster_cur >= 0 {
            (*fh).m_cluster_cur
        } else {
            0
        };
        let mut rmode = CdRMode::default();
        cdvdman_iormode(&mut rmode, (*fh).m_filemode as i32, (*file).unit);
        let mut write_ret: i32 = 0;
        let mut i = rst;
        while i <= cur {
            let bit_idx = i.wrapping_sub(cluster_cur as u32);
            let byte = *(*fh).m_fd_rcvbuf.add((bit_idx >> 3) as usize) as i32;
            if (byte >> (bit_idx & 7)) & 1 == 0 {
                let mut tray_open = false;
                while sceCdRE(
                    (*fh).m_file_lsn.wrapping_add(8 * i),
                    8,
                    fsvrbuf_ptr() as *mut c_void,
                    &mut rmode,
                ) == 0
                {
                    if sceCdStatus() & SCE_CD_STAT_SHELL_OPEN != 0 {
                        (*d).iocache = 0;
                        tray_open = true;
                        break;
                    }
                    v_delay(10000);
                }
                sceCdSync(0);
                let last_err = sceCdGetError();
                if last_err != SCE_CD_ER_NO || tray_open {
                    return -ECOMM_;
                }
                let lseek_result = iomanX_lseek(
                    (*fh).m_cache_file_fd,
                    (i * 0x4000).wrapping_add((*fh).m_sector_count_total as u32) as i32,
                    0,
                );
                if lseek_result < 0 {
                    return lseek_result;
                }
                write_ret = iomanX_write(
                    (*fh).m_cache_file_fd,
                    fsvrbuf_ptr() as *const c_void,
                    0x4000,
                );
                if write_ret != 0x4000 {
                    if write_ret >= 0 {
                        return -EIO_;
                    }
                    break;
                }
                *(*fh).m_fd_rcvbuf.add((bit_idx >> 3) as usize) |= 1 << (bit_idx & 7);
            }
            i += 1;
        }
        write_ret
    }
}

/// `cdvdfile_cache_read` (`cdvdman.c`).
fn cdvdfile_cache_read(file: *mut IopFile, buf: *mut c_void, nbyte: i32) -> i32 {
    unsafe {
        if nbyte < 0 {
            return -EINVAL_;
        }
        let fh = fh_at(file);
        if fh.is_null() {
            return -EIO_;
        }
        let nbyte_tmp = if (nbyte as u32) > (*fh).m_file_size.wrapping_sub((*fh).m_read_pos) {
            (*fh).m_file_size.wrapping_sub((*fh).m_read_pos) as i32
        } else {
            nbyte
        };
        let mut fd_result = 0;
        if nbyte_tmp > 0 {
            fd_result = iomanX_lseek(
                (*fh).m_cache_file_fd,
                (*fh).m_read_pos.wrapping_add((*fh).m_sector_count_total as u32) as i32,
                0,
            );
            if fd_result >= 0 {
                fd_result = iomanX_read((*fh).m_cache_file_fd, buf, nbyte_tmp);
                if fd_result >= 0 {
                    (*fh).m_read_pos = (*fh).m_read_pos.wrapping_add(fd_result as u32);
                }
            }
        }
        fd_result
    }
}

/// `cdvdfile_cache_fill_read` (`cdvdman.c`).
fn cdvdfile_cache_fill_read(file: *mut IopFile, buf: *mut c_void, nbytes: i32) -> i32 {
    let mut op_result = cdvdman_devready();
    if op_result >= 0 {
        op_result = cdrom_internal_write_cache(file, nbytes as u32);
    } else {
        unsafe {
            (*data()).iocache = 0;
        }
    }
    if op_result >= 0 {
        op_result = cdvdfile_cache_read(file, buf, nbytes);
    }
    op_result
}

/// `path_tbl_init` (`cdvdman.c`): create/destroy the path-table cache.
fn path_tbl_init(blocks: u32, fname: *mut u8, action: bool) -> i32 {
    unsafe {
        let d = data();
        let mut num: i32 = 0;
        let mut v: i32 = 0;
        let mut cachedir = [0u8; 512];
        if action {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*d).pathtbl = AllocSysMemory(
                1,
                (core::mem::size_of::<PathtblEntry>() as i32) * blocks as i32,
                core::ptr::null_mut(),
            ) as *mut PathtblEntry;
            if (*d).pathtbl.is_null() {
                CpuResumeIntr(state);
                (*d).pathtblflag = false;
                return -ENOMEM_;
            }
            CpuResumeIntr(state);
            c_strcpy(cachedir.as_mut_ptr(), fname);
            c_strcat(cachedir.as_mut_ptr(), b"Cache_Path\0".as_ptr());
            v = iomanX_open(cachedir.as_ptr(), O_TRUNC | O_CREAT | O_RDWR, 0x1FF);
            if v >= 0 {
                (*d).cache_path_fd = v;
                if c_strncmp(cachedir.as_ptr(), b"pfs\0".as_ptr(), 3) == 0 {
                    let mut blocksbs: u32 = blocks << 11;
                    iomanX_ioctl2(
                        (*d).cache_path_fd,
                        PIOCALLOC,
                        &mut blocksbs as *mut u32 as *mut c_void,
                        core::mem::size_of::<u32>() as u32,
                        core::ptr::null_mut(),
                        0,
                    );
                }
                let mut i = 0u32;
                while i < blocks {
                    v = iomanX_write(
                        (*d).cache_path_fd,
                        (*d).fs_rbuf.as_ptr() as *const c_void,
                        (*d).fs_rbuf.len() as i32,
                    );
                    if v < 0 {
                        break;
                    }
                    i += 1;
                }
                if v >= 0 {
                    let mut state: i32 = 0;
                    CpuSuspendIntr(&mut state);
                    (*d).pathtblsize = blocks;
                    let mut i = 0u32;
                    while i < blocks {
                        let e = (*d).pathtbl.add(i as usize);
                        (*e).m_cache_hit_count = 0;
                        (*e).m_layer = 0;
                        (*e).m_nsec = 0;
                        (*e).m_lsn = 0;
                        (*e).m_cache_path_sz = 0;
                        i += 1;
                    }
                    (*d).cache_path_size = 0;
                    (*d).cache_count = 0;
                    (*d).cache_table = 0;
                    (*d).pathtblflag = true;
                    CpuResumeIntr(state);
                    return 0;
                }
            }
        }
        if (*d).cache_path_fd != -1 {
            num = iomanX_close((*d).cache_path_fd);
            if num >= 0 {
                if c_strncmp(cachedir.as_ptr(), b"pfs\0".as_ptr(), 3) == 0 {
                    num = iomanX_remove(cachedir.as_ptr());
                } else if c_strncmp(cachedir.as_ptr(), b"host\0".as_ptr(), 4) == 0 {
                    num = 0;
                    iomanX_remove(cachedir.as_ptr());
                }
            }
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*d).cache_path_fd = -1;
        (*d).cache_count = 0;
        (*d).cache_table = 0;
        (*d).cache_path_size = 0;
        (*d).pathtblflag = false;
        (*d).pathtblsize = 0;
        FreeSysMemory((*d).pathtbl as *mut c_void);
        (*d).pathtbl = core::ptr::null_mut();
        CpuResumeIntr(state);
        if action {
            v
        } else {
            num
        }
    }
}

/// `sceCdSpinCtrlIOP` (`cdvdman.c`): store the spindle speed.
pub extern "C" fn sceCdSpinCtrlIOP(speed: u32) -> i32 {
    unsafe {
        (*data()).spinctl = speed as i32;
    }
    1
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

// Non-device stubs for the extended ops table (upstream IOMANX_RETURN_VALUE).
extern "C" fn cdrom_unsup_format(
    _file: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_mkdir(_file: *mut IopFile, _path: *const u8, _mode: i32) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _mask: u32,
) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_str_str(_file: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_mount(
    _file: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_lseek64(_file: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EIO_ as i64
}
extern "C" fn cdrom_unsup_readlink(
    _file: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EIO_
}
extern "C" fn cdrom_unsup_write(_file: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO_
}

extern "C" fn cdrom_init_op(_dev: *mut IopDevice) -> i32 {
    // Upstream cdrom_init runs here. The port also runs the same reset
    // from iop_main before AddDrv, so only recreate the resources when
    // a previous deinit removed them.
    unsafe {
        if (*data()).intr_evfid == -1 {
            cdrom_driver_init();
        }
    }
    0
}
extern "C" fn cdrom_deinit_op(_dev: *mut IopDevice) -> i32 {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < (*d).fh.len() {
            (*d).fh.as_mut_ptr().add(i).as_mut().unwrap().m_fd_flags = 0;
            i += 1;
        }
        // DelDrv can run at module start, before our init created the
        // eventflags, so only delete live ids.
        if (*d).fio_fsv_evfid != -1 {
            let _ = DeleteEventFlag((*d).fio_fsv_evfid);
        }
        if (*d).intr_evfid != -1 {
            let _ = DeleteEventFlag((*d).intr_evfid);
        }
        if (*d).ncmd_evfid != -1 {
            let _ = DeleteEventFlag((*d).ncmd_evfid);
        }
        if (*d).scmd_evfid != -1 {
            let _ = DeleteEventFlag((*d).scmd_evfid);
        }
        if (*d).sfile_evfid != -1 {
            let _ = DeleteEventFlag((*d).sfile_evfid);
        }
        #[cfg(feature = "xosd")]
        if (*d).csys_evfid != -1 {
            let _ = DeleteEventFlag((*d).csys_evfid);
        }
        // The upstream globals keep the stale ids; resetting them lets a
        // later AddDrv recreate the eventflags.
        (*d).fio_fsv_evfid = -1;
        (*d).intr_evfid = -1;
        (*d).ncmd_evfid = -1;
        (*d).scmd_evfid = -1;
        (*d).sfile_evfid = -1;
        #[cfg(feature = "xosd")]
        {
            (*d).csys_evfid = -1;
        }
    }
    0
}

static CDROM_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: cdrom_init_op,
    deinit: cdrom_deinit_op,
    format: cdrom_unsup_format,
    open: cdrom_open,
    close: cdrom_close,
    read: cdrom_read,
    write: cdrom_unsup_write,
    lseek: cdrom_lseek,
    ioctl: cdrom_ioctl_op,
    remove: cdrom_unsup_str,
    mkdir: cdrom_unsup_mkdir,
    rmdir: cdrom_unsup_str,
    dopen: cdrom_dopen,
    dclose: cdrom_close,
    dread: cdrom_dread,
    getstat: cdrom_getstat,
    chstat: cdrom_unsup_chstat,
    rename: cdrom_unsup_str_str,
    chdir: cdrom_unsup_str,
    sync: cdrom_unsup_sync,
    mount: cdrom_unsup_mount,
    umount: cdrom_unsup_str,
    lseek64: cdrom_unsup_lseek64,
    devctl: cdrom_devctl,
    symlink: cdrom_unsup_str_str,
    readlink: cdrom_unsup_readlink,
    ioctl2: cdrom_ioctl2,
};

static mut CDROM_DEV: IopDevice = IopDevice {
    name: b"cdrom\0".as_ptr(),
    device_type: IOP_DT_FSEXT | IOP_DT_FS,
    version: 1,
    desc: b"CD-ROM \0".as_ptr(),
    // Extended table behind the plain ops pointer: iomanX reads all
    // 27 slots because IOP_DT_FSEXT is set (see IopDeviceOpsX).
    ops: core::ptr::addr_of!(CDROM_OPS) as *const prussia_iop_kernel::ioman::IopDeviceOps,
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
        (*d).dual_opo = -1;
        (*d).dual_layer1 = 0;
        (*d).current_dvd = 0;
        (*d).dual_layer_emulation = false;
        (*d).no_dec_flag = 0;
        (*d).cd_inited = false;
        (*d).dec_state = 0;
        (*d).dec_shift = 0;
        (*d).tray_is_open = false;
        (*d).ee_rpc_fno = 0;
        (*d).spinctl = -1;
        (*d).spinnom = -1;
        (*d).trycnt = -1;
        (*d).intr_evfid = create_ef(2); // EA_MULTI
        (*d).scmd_evfid = create_ef(2);
        (*d).ncmd_evfid = create_ef(2);
        (*d).sfile_evfid = create_ef(2);
        (*d).fio_fsv_evfid = create_ef(2);
        #[cfg(feature = "xosd")]
        {
            (*d).csys_evfid = create_ef(2);
        }
        #[cfg(feature = "osd")]
        {
            let sema = prussia_iop_kernel::sema::IopSema {
                attr: 1,
                option: 0,
                initial: 1,
                max: 1,
            };
            (*d).apply_scmd_sema = prussia_iop_kernel::imports::CreateSema(
                core::ptr::addr_of!(sema) as *const c_void,
            );
        }
        v_clear_event((*d).intr_evfid, !0x04u32);
        v_clear_event((*d).intr_evfid, !0x10u32);
        v_set_event((*d).intr_evfid, 0x29);
        v_set_event((*d).ncmd_evfid, 1);
        v_set_event((*d).scmd_evfid, 1);
        v_set_event((*d).sfile_evfid, 1);
        v_set_event((*d).fio_fsv_evfid, 1);
        #[cfg(feature = "xosd")]
        {
            v_set_event((*d).csys_evfid, 1);
        }
        let mut unused: i32 = 0;
        sceCdSC(0xFFFF_FFF3u32 as i32, &mut unused);
        let mut i = 0usize;
        while i < (*d).fh.len() {
            (*d).fh.as_mut_ptr().add(i).write(FhInfo::new());
            i += 1;
        }
        #[cfg(feature = "xosd")]
        {
            set_cdvd_dev5_base_addr_atapi(2);
            let mut i = 0;
            while i < 600 && rd8(0x15) == 0 {
                v_delay(16000);
                i += 1;
            }
            (*d).cd_mode_ps2_atapi = if rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 == 0
                && rd8(0x15) & 0x80 == 0
                && rd8(0x0F) != 6
            {
                2
            } else {
                1
            };
            set_cdvd_dev5_base_addr_atapi((*d).cd_mode_ps2_atapi);
        }
    }
}

// --- XOSD (ATAPI/DVR) infrastructure ---------------------------
//
// CDVD_VARIANT_XOSD functions, enabled with the `xosd` cargo feature.
// The XOSD flavor drives a DVD recorder through an ATAPI bridge; the
// CDVD registers are reachable through two different DEV5 windows
// (PS2 mode at 0xBF402000, ATAPI/writer mode at 0xBF410000).

/// `g_cdvdreg_bf801460/4` (iop mmio hwport DEV9C bytes).
#[cfg(feature = "xosd")]
fn cdvdreg_1460() -> *mut u8 {
    0xBF80_1460usize as *mut u8
}
#[cfg(feature = "xosd")]
fn cdvdreg_1464() -> *mut u8 {
    0xBF80_1464usize as *mut u8
}

/// `set_cdvd_dev5_base_addr_atapi`: switch the DEV5 window.
#[cfg(feature = "xosd")]
#[inline(never)]
fn set_cdvd_dev5_base_addr_atapi(mode: i32) -> i32 {
    unsafe {
        let d = data();
        let mut state: i32 = 0;
        let is_intr_context = QueryIntrContext() == 0;
        if is_intr_context {
            CpuSuspendIntr(&mut state);
        }
        if mode == 1 {
            let _ = SetBaseAddress(5, 0xBF41_0000);
            let _ = SetDelay(5, 0xEF10_1043);
            core::ptr::write_volatile(cdvdreg_1464(), core::ptr::read_volatile(cdvdreg_1464()) | 0xC);
            core::ptr::write_volatile(cdvdreg_1460(), core::ptr::read_volatile(cdvdreg_1460()) | 0x40);
            core::ptr::write_volatile(cdvdreg_1460(), core::ptr::read_volatile(cdvdreg_1460()) | 2);
            (*d).dev5_base = 0xBF41_0000;
        } else {
            let _ = SetBaseAddress(5, 0x1F40_2000);
            let _ = SetDelay(5, 0x6F06_0011);
            core::ptr::write_volatile(cdvdreg_1460(), core::ptr::read_volatile(cdvdreg_1460()) & !2);
            core::ptr::write_volatile(cdvdreg_1460(), core::ptr::read_volatile(cdvdreg_1460()) & !0x40);
            core::ptr::write_volatile(cdvdreg_1464(), core::ptr::read_volatile(cdvdreg_1464()) & 0xF3);
            (*d).dev5_base = 0xBF40_2000;
        }
        if is_intr_context {
            CpuResumeIntr(state);
        }
    }
    1
}

/// `update_cd_mode_ps2_atapi`: make the DEV5 window match the
/// current mode; returns the previous mode.
#[cfg(feature = "xosd")]
#[inline(never)]
fn update_cd_mode_ps2_atapi() -> i32 {
    unsafe {
        let d = data();
        let mut state: i32 = 0;
        let is_intr_context = QueryIntrContext() == 0;
        if is_intr_context {
            CpuSuspendIntr(&mut state);
        }
        let saved = (*d).cd_mode_ps2_atapi;
        if saved == 1 {
            if core::ptr::read_volatile(cdvdreg_1460()) & 2 == 0
                || GetBaseAddress(5) as u32 != 0xBF41_0000
            {
                set_cdvd_dev5_base_addr_atapi(1);
            }
        } else if core::ptr::read_volatile(cdvdreg_1460()) & 2 != 0
            || GetBaseAddress(5) as u32 != 0x1F40_2000
        {
            set_cdvd_dev5_base_addr_atapi(2);
        }
        if is_intr_context {
            CpuResumeIntr(state);
        }
        saved
    }
}

/// `get_disk_type_ex`: disk type, or 257 when the writer drive is
/// selected.
#[cfg(feature = "xosd")]
#[inline(never)]
fn get_disk_type_ex() -> i32 {
    unsafe {
        let d = data();
        let intr_context = QueryIntrContext();
        let mut state: i32 = 0;
        // Upstream literally suspends only when *not* in interrupt
        // context (`if (IntrContext)`, with the inverted variable).
        if intr_context != 0 {
            CpuSuspendIntr(&mut state);
        }
        let retval = if (*d).cd_mode_ps2_atapi == 1 {
            257
        } else {
            rd8(REG_TYPE) as i32
        };
        if intr_context != 0 {
            CpuResumeIntr(state);
        }
        retval
    }
}

/// `get_cdvd_register`: serialized CDVD register access in XOSD mode.
#[cfg(feature = "xosd")]
#[inline(never)]
fn get_cdvd_register(regnr: i32) -> i32 {
    unsafe {
        let d = data();
        let mut state: i32 = 0;
        let intrres = CpuSuspendIntr(&mut state);
        CpuResumeIntr(state);
        let intr_context = QueryIntrContext();
        let mut efbits: u32 = 0;
        let mut efinfo = EventInfo {
            attr: 0,
            option: 0,
            init_bits: 0,
            curr_bits: 0,
            num_threads: 0,
            reserved1: 0,
            reserved2: 0,
        };
        if intr_context == 0 && intrres == 0 {
            v_wait_event((*d).csys_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
            CpuSuspendIntr(&mut state);
        } else {
            let r = if intr_context != 0 {
                iReferEventFlagStatus((*d).csys_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
            } else {
                ReferEventFlagStatus((*d).csys_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
            };
            let _ = r;
            if efinfo.curr_bits & 1 == 0 {
                return -1;
            }
        }
        let mut regval: i32;
        if update_cd_mode_ps2_atapi() != 1 {
            regval = rd8(regnr as usize) as i32;
        } else {
            if intr_context == 0 && intrres == 0 {
                CpuResumeIntr(state);
                if (*d).cd_atapi_evfid != -1 {
                    v_wait_event((*d).cd_atapi_evfid, 3, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                if (*d).adma_evfid != -1 {
                    v_wait_event((*d).adma_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                if (*d).acmd_evfid != -1 {
                    v_wait_event((*d).acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                CpuSuspendIntr(&mut state);
            } else {
                if (*d).cd_atapi_evfid != -1 {
                    let r = if intr_context != 0 {
                        iReferEventFlagStatus((*d).cd_atapi_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    } else {
                        ReferEventFlagStatus((*d).cd_atapi_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    };
                    let _ = r;
                    if efinfo.curr_bits & 3 == 0 {
                        return -1;
                    }
                }
                if (*d).adma_evfid != -1 {
                    let r = if intr_context != 0 {
                        iReferEventFlagStatus((*d).adma_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    } else {
                        ReferEventFlagStatus((*d).adma_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    };
                    let _ = r;
                    if efinfo.curr_bits & 1 == 0 {
                        return -1;
                    }
                }
                if (*d).acmd_evfid != -1 {
                    let r = if intr_context != 0 {
                        iReferEventFlagStatus((*d).acmd_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    } else {
                        ReferEventFlagStatus((*d).acmd_evfid, &mut efinfo as *mut EventInfo as *mut c_void)
                    };
                    let _ = r;
                }
                if efinfo.curr_bits & 1 == 0 {
                    return -1;
                }
            }
            set_cdvd_dev5_base_addr_atapi(2);
            regval = rd8(regnr as usize) as i32;
            set_cdvd_dev5_base_addr_atapi(1);
            if intr_context == 0 && intrres == 0 {
                if (*d).acmd_evfid != -1 {
                    v_set_event((*d).acmd_evfid, 1);
                }
                if (*d).adma_evfid != -1 {
                    v_set_event((*d).adma_evfid, 1);
                }
                if (*d).cd_atapi_evfid != -1 {
                    v_set_event((*d).cd_atapi_evfid, 3);
                }
            }
        }
        if intr_context == 0 && intrres == 0 {
            CpuResumeIntr(state);
            v_set_event((*d).csys_evfid, 1);
        }
        regval
    }
}

/// `cdvdman_get_renewal_date` (XOSD): model renewal date.
#[cfg(feature = "xosd")]
#[inline(never)]
fn cdvdman_get_renewal_date(buffer: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 6];
        let wdata = [0xFDu8];
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x03, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 6, 1);
        if retval != 0 {
            *status = rdata[0] as u32;
        }
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), buffer, 5);
        retval
    }
}

/// `cdvdman_change_drive` (XOSD): reset/prime the eventflags and the
/// DEV5 window for the requested drive mode (1 = ATAPI writer).
#[cfg(feature = "xosd")]
#[inline(never)]
fn cdvdman_change_drive(mode: i32) -> i32 {
    unsafe {
        let d = data();
        let _ = ClearEventFlag((*d).csys_evfid, !1u32);
        if mode == 1 {
            let _ = ClearEventFlag((*d).fio_fsv_evfid, !1u32);
            let _ = ClearEventFlag((*d).sfile_evfid, !1u32);
            let _ = ClearEventFlag((*d).scmd_evfid, !1u32);
            let _ = ClearEventFlag((*d).ncmd_evfid, !1u32);
            set_cdvd_dev5_base_addr_atapi(1);
            if (*d).cd_atapi_evfid != -1 {
                let _ = SetEventFlag((*d).cd_atapi_evfid, 3);
            }
            if (*d).adma_evfid != -1 {
                let _ = SetEventFlag((*d).adma_evfid, 1);
            }
            if (*d).acmd_evfid != -1 {
                let _ = SetEventFlag((*d).acmd_evfid, 1);
            }
            let _ = SetEventFlag((*d).scmd_evfid, 1);
            let _ = SetEventFlag((*d).fio_fsv_evfid, 1);
        } else {
            let _ = ClearEventFlag((*d).scmd_evfid, !1u32);
            if (*d).acmd_evfid != -1 {
                let _ = ClearEventFlag((*d).acmd_evfid, !1u32);
            }
            if (*d).adma_evfid != -1 {
                let _ = ClearEventFlag((*d).adma_evfid, !1u32);
            }
            if (*d).cd_atapi_evfid != -1 {
                let _ = ClearEventFlag((*d).cd_atapi_evfid, !3u32);
            }
            set_cdvd_dev5_base_addr_atapi(mode);
            let _ = SetEventFlag((*d).ncmd_evfid, 1);
            let _ = SetEventFlag((*d).scmd_evfid, 1);
            let _ = SetEventFlag((*d).sfile_evfid, 1);
            let _ = SetEventFlag((*d).fio_fsv_evfid, 1);
        }
        let _ = SetEventFlag((*d).csys_evfid, 1);
        1
    }
}

/// `sceCdChgSpdlCtrl` (XOSD): spindle control for the writer drive.
#[cfg(feature = "xosd")]
#[inline(never)]
fn sceCdChgSpdlCtrl(mode: i32) -> u32 {
    let ndata = [mode as u8];
    let retval = !(cdvdman_send_ncmd(0x0F, ndata.as_ptr(), 1, 0xF, core::ptr::null(), 0) as u32);
    retval >> 31
}

/// XOSD drive-change callback (`m_chgsys_callback`).
#[cfg(feature = "xosd")]
type ChgsysCallback = extern "C" fn(*mut c_void, i32) -> i32;

/// `sceCdChgSys` (XOSD): switch between the PS2 drive and the ATAPI
/// writer drive, waiting for the in-flight commands and re-syncing the
/// spindle. Returns the drive mode that was active on entry.
#[cfg(feature = "xosd")]
#[inline(never)]
fn sceCdChgSys(use_writer_drive: u32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if QueryIntrContext() != 0 {
            return 0;
        }
        v_wait_event((*d).csys_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
        let current_mode = update_cd_mode_ps2_atapi();
        if use_writer_drive == 0 {
            (*d).cd_mode_ps2_atapi = current_mode;
        }
        if use_writer_drive != 0
            && (use_writer_drive != current_mode as u32 || (*d).cd_mode_ps2_atapi != current_mode)
        {
            let mut disc_type: i32;
            if use_writer_drive == 1 {
                v_wait_event((*d).fio_fsv_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                v_wait_event((*d).sfile_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                sceCdSync(0);
                v_wait_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                v_wait_event((*d).ncmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                set_cdvd_dev5_base_addr_atapi(2);
                disc_type = rd8(0x0F) as i32;
                if (*d).vernotxxx1x != 0 {
                    if rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 != 0 {
                        (*d).chgsys_writer_drive_shell_is_open = 1;
                    }
                    if (!(rd8(0x15) & 0x80 != 0) && rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 == 0)
                        || rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 != 0
                    {
                        let mut last_err = 2;
                        while last_err != SCE_CD_ER_NO && last_err != SCE_CD_ER_ABRT {
                            while sceCdChgSpdlCtrl(0) == 0 {
                                v_delay(16000);
                            }
                            sceCdSync(3);
                            last_err = sceCdGetError();
                            if last_err != SCE_CD_ER_NO {
                                v_delay(250000);
                            }
                        }
                    }
                }
                set_cdvd_dev5_base_addr_atapi(1);
                (*d).cd_mode_ps2_atapi = 1;
                if (*d).vernotxxx1x != 0
                    && disc_type != SCE_CD_NODISC
                    && (*d).chgsys_callback_next_disktype_last != 0
                    && !(*d).chgsys_callback.is_null()
                {
                    let cb: ChgsysCallback =
                        core::mem::transmute::<*mut c_void, ChgsysCallback>((*d).chgsys_callback);
                    let mut i = 0;
                    while i < 10
                        && cb(
                            core::ptr::addr_of_mut!((*d).chgsys_callback_next_disktype) as *mut c_void,
                            1,
                        ) != 0
                    {
                        v_delay(16000);
                        i += 1;
                    }
                    (*d).chgsys_callback_next_disktype_last = SCE_CD_NODISC;
                }
                if (*d).cd_atapi_evfid != -1 {
                    let _ = SetEventFlag((*d).cd_atapi_evfid, 3);
                }
                if (*d).adma_evfid != -1 {
                    let _ = SetEventFlag((*d).adma_evfid, 1);
                }
                if (*d).acmd_evfid != -1 {
                    let _ = SetEventFlag((*d).acmd_evfid, 1);
                }
                let _ = SetEventFlag((*d).scmd_evfid, 1);
                let _ = SetEventFlag((*d).fio_fsv_evfid, 1);
            } else {
                v_wait_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                if (*d).acmd_evfid != -1 {
                    v_wait_event((*d).acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                if (*d).adma_evfid != -1 {
                    v_wait_event((*d).adma_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                if (*d).cd_atapi_evfid != -1 {
                    v_wait_event((*d).cd_atapi_evfid, 3, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                set_cdvd_dev5_base_addr_atapi(1);
                (*d).chgsys_callback_next_disktype = SCE_CD_DETCTDVDD;
                if (*d).vernotxxx1x != 0 {
                    set_cdvd_dev5_base_addr_atapi(2);
                    disc_type = rd8(0x0F) as i32;
                    set_cdvd_dev5_base_addr_atapi(1);
                    if disc_type == 6 && !(*d).chgsys_callback.is_null() {
                        let cb: ChgsysCallback =
                            core::mem::transmute::<*mut c_void, ChgsysCallback>((*d).chgsys_callback);
                        let mut i = 0;
                        while i < 10
                            && cb(
                                core::ptr::addr_of_mut!((*d).chgsys_callback_next_disktype)
                                    as *mut c_void,
                                0,
                            ) != 0
                        {
                            v_delay(16000);
                            i += 1;
                        }
                        if i == 10 {
                            (*d).chgsys_callback_next_disktype = SCE_CD_DETCTDVDD;
                        }
                        if (*d).chgsys_callback_next_disktype == 256 {
                            (*d).chgsys_callback_next_disktype_last =
                                (*d).chgsys_callback_next_disktype;
                            (*d).chgsys_callback_next_disktype = SCE_CD_DETCTDVDD;
                        }
                    }
                }
                set_cdvd_dev5_base_addr_atapi(use_writer_drive as i32);
                (*d).cd_mode_ps2_atapi = use_writer_drive as i32;
                disc_type = rd8(0x0F) as i32;
                if (*d).vernotxxx1x != 0 {
                    if ((rd8(0x15) & 0x80 != 0) && rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 == 0)
                        || rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 != 0
                    {
                        let mut last_err = 2;
                        while last_err != SCE_CD_ER_NO
                            && last_err != SCE_CD_ER_ABRT
                            && last_err != SCE_CD_ER_PRM
                        {
                            if rd8(REG_STATUS) & SCE_CD_STAT_SHELL_OPEN as u8 != 0 {
                                (*d).chgsys_callback_next_disktype = SCE_CD_DETCT;
                            }
                            while sceCdChgSpdlCtrl((*d).chgsys_callback_next_disktype) == 0 {
                                v_delay(16000);
                            }
                            sceCdSync(3);
                            last_err = sceCdGetError();
                            if last_err != SCE_CD_ER_NO {
                                v_delay(250000);
                            }
                        }
                    }
                } else {
                    let _ = disc_type;
                }
                let _ = SetEventFlag((*d).ncmd_evfid, 1);
                let _ = SetEventFlag((*d).scmd_evfid, 1);
                let _ = SetEventFlag((*d).sfile_evfid, 1);
                let _ = SetEventFlag((*d).fio_fsv_evfid, 1);
            }
        }
        let _ = SetEventFlag((*d).csys_evfid, 1);
        current_mode
    }
}

/// `sc_ffffffd8` (XOSD, `sceCdSC(0xFFFFFFD8)`): reject the disk.
#[cfg(feature = "xosd")]
#[inline(never)]
fn sc_ffffffd8(status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x34, core::ptr::null(), 0, status as *mut u8, 1, 1);
        if retval == 0 {
            return 0;
        }
        (*data()).atapi_disk_ejected = 0;
        retval
    }
}

/// `sceCdSetMediumRemoval` (XOSD): arm/disarm medium removal handling.
#[cfg(feature = "xosd")]
#[inline(never)]
fn sceCdSetMediumRemoval(wanted_val: u8, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let d = data();
        let saved = (*d).medium_removal_state;
        (*d).medium_removal_state = wanted_val;
        let wdata = [wanted_val];
        let retval = set_prev_command(0x31, wdata.as_ptr(), 1, status as *mut u8, 1, 1);
        if retval == 0 || *status != 0 {
            (*d).medium_removal_state = saved;
        }
        CpuResumeIntr(state);
        retval
    }
}

/// `sceCdGetMediumRemoval` (XOSD): query the drive's removal state.
#[cfg(feature = "xosd")]
#[inline(never)]
fn sceCdGetMediumRemoval(param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 2];
        *param = 0;
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x32, core::ptr::null(), 0, rdata.as_mut_ptr(), 2, 1);
        if retval == 0 {
            return 0;
        }
        *status = rdata[0] as u32;
        *param = rdata[1] as u32;
        if rdata[0] == 0 {
            (*data()).medium_removal_state = rdata[1];
        }
        retval
    }
}

/// `cdvdman_write_scmd_swap_dev5` (XOSD): S command writer that
/// swaps the DEV5 window back to the PS2 registers while talking to
/// the drive.
#[cfg(feature = "xosd")]
#[inline(never)]
fn cdvdman_write_scmd_swap_dev5(
    cmd: u8,
    wdata: *const u8,
    sdlen: i32,
    rdata: *mut u8,
    rdlen: i32,
    check_sef: i32,
) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        let mut rdstart = [0u8; 64];
        if check_sef == 1
            && v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND
        {
            return 0;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let atapi_check = update_cd_mode_ps2_atapi() == 1;
        if atapi_check {
            set_cdvd_dev5_base_addr_atapi(2);
        }
        let mut i = 0;
        while i <= 0 {
            if rd8(REG_SDATAIN) & 0x80 != 0 {
                if atapi_check {
                    set_cdvd_dev5_base_addr_atapi(1);
                }
                CpuResumeIntr(state);
                if check_sef == 1 {
                    v_set_event((*d).scmd_evfid, 1);
                }
                return 0;
            }
            while rd8(REG_SDATAIN) & 0x40 == 0 {}
            let mut j = 0;
            while j < sdlen {
                wr8(REG_SDATAIN, *wdata.add(j as usize));
                j += 1;
            }
            wr8(REG_SCOMMAND, cmd);
            while rd8(REG_SDATAIN) & 0x80 != 0 {}
            let mut cmdresoverflow = 0;
            let mut j = 0;
            while rd8(REG_SDATAIN) & 0x40 == 0 {
                if j >= rdlen {
                    cmdresoverflow = 1;
                    break;
                }
                rdstart[j as usize] = rd8(REG_SDATAOUT);
                j += 1;
            }
            if (cmdresoverflow == 0 && j >= rdlen) || rdlen == 16 {
                break;
            }
            while rd8(REG_SDATAIN) & 0x20 == 0 {}
            i += 1;
        }
        if i == 1 {
            if atapi_check {
                set_cdvd_dev5_base_addr_atapi(1);
            }
            CpuResumeIntr(state);
            if check_sef == 1 {
                v_set_event((*d).scmd_evfid, 1);
            }
            return 0;
        }
        let mut j = 0;
        while j < rdlen {
            *rdata.add(j as usize) = rdstart[j as usize];
            j += 1;
        }
        if atapi_check {
            set_cdvd_dev5_base_addr_atapi(1);
        }
        CpuResumeIntr(state);
        if check_sef == 1 {
            v_set_event((*d).scmd_evfid, 1);
        }
        1
    }
}

/// `sceCdNoticeGameStart` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdNoticeGameStart(arg1: u8, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 1];
        let wdata = [arg1];
        if !(*data()).minver_50400 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x29, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1);
        *status = rdata[0] as u32;
        if retval != 0 && rdata[0] == 0 {
            (*data()).medium_removal_state = 0;
        }
        retval
    }
}

/// `sceCdDeobfuscateUsingUniqueKey` (XOSD): read the drive key sector
/// and rebuild the 9-byte deobfuscated area from the key registers.
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdDeobfuscateUsingUniqueKey(
    buffer: *mut u8,
    shiftval: u32,
    xorval: i32,
    status: *mut u32,
) -> i32 {
    unsafe {
        let d = data();
        let mut xorarea = [0u8; 16];
        let mut ndata = [0u8; 7];
        let mut efbits: u32 = 0;
        let mut state: i32 = 0;
        core::ptr::write_bytes(buffer, 0, 16);
        *status = SCE_CD_ER_NO as u32;
        if shiftval >= 8 || xorval < 0 || xorval >= 256 {
            *status = SCE_CD_ER_READCF;
            return 0;
        }
        if !(*d).cd_inited {
            *status = SCE_CD_ER_CUD;
            return 0;
        }
        let is_cd = match get_disk_type_ex() {
            SCE_CD_PS2CD | SCE_CD_PS2CDDA => 1,
            SCE_CD_PS2DVD => 0,
            _ => {
                *status = SCE_CD_ER_CUD;
                return 0;
            }
        };
        CpuSuspendIntr(&mut state);
        if (*d).stream_flag != 0 || (*d).read2_flag != 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            return 0;
        }
        if sceCdStatus() & SCE_CD_STAT_SPIN == 0 {
            wr8(REG_ABORT, 1);
            CpuResumeIntr(state);
            sceCdSync(3);
            CpuSuspendIntr(&mut state);
        }
        if (*d).stream_flag != 0 || (*d).read2_flag != 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            return 0;
        }
        let mut rmode = CdRMode {
            spindlctrl: 0x12,
            datapattern: 0,
            trycount: 0,
            pad: 0,
        };
        if is_cd != 0 {
            let mut i = 0;
            while i < 0x14 {
                sceCdRead0(
                    75 + 16 * i,
                    0x10,
                    ptoc() as *mut c_void,
                    &mut rmode,
                    0,
                    core::ptr::null_mut(),
                );
                CpuResumeIntr(state);
                sceCdSync(3);
                CpuSuspendIntr(&mut state);
                i += 1;
            }
            CpuResumeIntr(state);
        } else {
            sceCdRead0(
                0x4B,
                1,
                ptoc() as *mut c_void,
                &mut rmode,
                0,
                core::ptr::null_mut(),
            );
            CpuResumeIntr(state);
            sceCdSync(3);
        }
        v_wait_event((*d).scmd_evfid, 1, WEF_AND, &mut efbits);
        CpuSuspendIntr(&mut state);
        if (*d).stream_flag != 0 || (*d).read2_flag != 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        ndata[3] = 0x4B;
        if cdvdman_send_ncmd(0x0C, ndata.as_ptr(), 7, 0, core::ptr::null(), 1) < 0 {
            *status = SCE_CD_ER_READCF;
            CpuResumeIntr(state);
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        CpuResumeIntr(state);
        sceCdSync(3);
        if (*d).last_error as i32 != SCE_CD_ER_NO {
            *status = (*d).last_error as u32;
            v_set_event((*d).scmd_evfid, 1);
            return 0;
        }
        let mut retval = 0;
        let mut xor_1 = 0u8;
        let mut xor_2 = 0u8;
        let mut xor_3 = 0u8;
        let mut xor_4 = 0u8;
        let mut xor_1x = 0u8;
        let mut xor_2x = 0u8;
        if rd8(0x38) & 5 == 5 {
            let dev5_reg_020 = rd8(0x20);
            let dev5_reg_039 = rd8(0x39);
            xor_1 = dev5_reg_020 ^ dev5_reg_039;
            xor_2 = dev5_reg_039 ^ rd8(0x21);
            let dev5_reg_022 = rd8(0x22);
            let reg_039_tmp1 = rd8(0x39);
            xor_3 = dev5_reg_022 ^ reg_039_tmp1;
            xor_4 = reg_039_tmp1 ^ rd8(0x23);
            xor_1x = rd8(0x24) ^ rd8(0x39);
            xor_2x = rd8(0x39) ^ rd8(0x34);
            retval = 1;
        }
        v_set_event((*d).scmd_evfid, 1);
        xorarea[0] = (xor_4 >> 4) | ((xor_1x << 4) & 0x70);
        xorarea[1] = (xor_3 >> 5) | ((xor_4 << 3) & 0x78);
        xorarea[2] = (xor_2 >> 6) | ((xor_3 << 2) & 0x7C);
        xorarea[3] = (xor_1 >> 7) | ((xor_2 << 1) & 0x7E);
        // sprintf(&xorarea[4], "%d", ...) without a C library.
        let value = ((xor_1 as u32 & 0x7F) << 10)
            | (xor_1x as u32 >> 3)
            | ((xor_2x as u32 >> 3) << 5);
        let mut digits = [0u8; 10];
        let mut ndigits = 0;
        let mut v = value;
        loop {
            digits[ndigits] = b'0' + (v % 10) as u8;
            v /= 10;
            ndigits += 1;
            if v == 0 {
                break;
            }
        }
        let mut k = 0;
        while k < ndigits {
            xorarea[4 + k] = digits[ndigits - 1 - k];
            k += 1;
        }
        xorarea[4 + ndigits] = 0;
        let mut i = 0;
        while i < 9 {
            xorarea[i] ^= xorval as u8;
            i += 1;
        }
        if shiftval != 0 {
            let mut i = 0;
            while i < 9 {
                let prev = if i > 0 { i - 1 } else { 8 };
                buffer.add(i).write(
                    ((xorarea[i] as u32) << shiftval) as u8
                        | ((xorarea[prev] as u32) >> (8 - shiftval)) as u8,
                );
                i += 1;
            }
        } else {
            core::ptr::copy_nonoverlapping(xorarea.as_ptr(), buffer, 16);
        }
        retval
    }
}

/// `sceCdXLEDCtl` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdXLEDCtl(arg1: u8, arg2: u8, param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        let wdata = [arg1, arg2];
        let mut rdata = [0u8; 2];
        *param = 0;
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x2D, wdata.as_ptr(), 2, rdata.as_mut_ptr(), 2, 1);
        if retval == 0 {
            return 0;
        }
        *status = rdata[0] as u32;
        *param = rdata[1] as u32;
        retval
    }
}

/// `sceCdBuzzerCtl` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdBuzzerCtl(status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        set_prev_command(0x2E, core::ptr::null(), 0, status as *mut u8, 1, 1)
    }
}

/// `cdvdman_167_atapi2dragon` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn cdvdman_167_atapi2dragon(inbuf: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        cdvdman_write_scmd_swap_dev5(0x2F, inbuf, 16, status as *mut u8, 1, 1)
    }
}

/// `cdvdman_169_dragon2atapi` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn cdvdman_169_dragon2atapi(outbuf: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        let mut rdata = [0u8; 9];
        let mut efbits: u32 = 0;
        if !(*d).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        if v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        core::ptr::write_bytes(outbuf, 0, 16);
        if *status != 0 {
            v_set_event((*d).scmd_evfid, 1);
            return 1;
        }
        let mut retval = 0;
        let mut i = 0;
        while i < 2 && rdata[0] == 0 {
            let wdata = [(i * 8) as u8];
            retval = 0;
            while retval == 0 {
                v_delay(2000);
                retval = cdvdman_write_scmd_swap_dev5(
                    0x30,
                    wdata.as_ptr(),
                    1,
                    rdata.as_mut_ptr(),
                    9,
                    0,
                );
                core::ptr::copy_nonoverlapping(
                    rdata.as_ptr().add(1),
                    outbuf.add((i * 8) as usize),
                    8,
                );
                *status = rdata[0] as u32;
            }
            i += 1;
        }
        retval
    }
}

/// `sceCdXBSPowerCtl` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdXBSPowerCtl(arg1: u8, arg2: u8, param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        let wdata = [arg1, arg2];
        let mut rdata = [0u8; 2];
        *param = 0;
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x2C, wdata.as_ptr(), 2, rdata.as_mut_ptr(), 2, 1);
        if retval == 0 {
            return 0;
        }
        *status = rdata[0] as u32;
        *param = rdata[1] as u32;
        retval
    }
}

/// `sceCdXDVRPReset` (XOSD).
#[cfg(feature = "xosd")]
#[allow(dead_code)] // library surface with no in-module caller (like upstream)
#[inline(never)]
fn sceCdXDVRPReset(arg1: u8, status: *mut u32) -> i32 {
    unsafe {
        let wdata = [arg1];
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        set_prev_command(0x33, wdata.as_ptr(), 1, status as *mut u8, 1, 1)
    }
}

/// `cdvdman_scmd_sender_35` (XOSD; upstream guards it with
/// `DEAD_CODE`).
#[cfg(feature = "xosd")]
#[allow(dead_code)]
#[inline(never)]
fn cdvdman_scmd_sender_35(param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 2];
        *param = 0;
        if !(*data()).minver_50600 {
            *status = 256;
            return 1;
        }
        *status = SCE_CD_ER_NO as u32;
        let retval = set_prev_command(0x35, core::ptr::null(), 0, rdata.as_mut_ptr(), 2, 1);
        if retval == 0 {
            return 0;
        }
        *status = rdata[0] as u32;
        *param = rdata[1] as u32;
        retval
    }
}

// --- OSD (DVD player) variant -----------------------------------
//
// CDVD_VARIANT_OSD functions, enabled with the `osd` cargo feature.
// They are the DVD-player S-command wrappers; most of them exist only
// in SCE's player builds. Ported from cdvdman.c (ps2sdk f59ffda).

/// `SCECdErNO` as written to the u32 status words.
#[cfg(feature = "osd")]
const OSD_NO: u32 = 0x00;
#[cfg(feature = "osd")]
const OSD_256: u32 = 256;

/// COP0 PRId (`get_mips_cop_reg(0, COP0_REG_PRId)` upstream).
#[cfg(feature = "osd")]
fn cop0_prid() -> u32 {
    let v: u32;
    unsafe { core::arch::asm!("mfc0 {0}, $15", out(reg) v, options(nomem, nostack)) };
    v
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdStatus2() -> i32 {
    unsafe {
        if !(*data()).power_flag {
            rd8(REG_STATUS) as i32
        } else {
            -1
        }
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWI(buffer: *const u8, status: *mut u32) -> i32 {
    unsafe {
        v_delay(16000);
        *status = OSD_NO;
        let retres = set_prev_command(0x13, buffer, 8, status as *mut u8, 1, 1);
        v_delay(16000);
        retres
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWM(buffer: *const u8, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 1];
        let mut wdata = [0u8; 9];
        *status = OSD_NO;
        if sceCdMV(wdata.as_mut_ptr(), status) != 1
            || (wdata[3] as u32 | ((wdata[2] as u32) << 8) | ((wdata[1] as u32) << 16)) < 0x10500
        {
            *status |= 0x40;
            return 1;
        }
        v_delay(2000);
        wdata[0] = 0;
        core::ptr::copy_nonoverlapping(buffer, wdata.as_mut_ptr().add(1), 8);
        let mut retres = set_prev_command(0x18, wdata.as_ptr(), 9, rdata.as_mut_ptr(), 1, 1);
        *status = rdata[0] as u32;
        v_delay(16000);
        wdata[0] = 8;
        core::ptr::copy_nonoverlapping(buffer.add(8), wdata.as_mut_ptr().add(1), 8);
        let second = set_prev_command(0x18, wdata.as_ptr(), 9, rdata.as_mut_ptr(), 1, 1);
        retres = (second != 0 && retres != 0) as i32;
        *status |= rdata[0] as u32;
        v_delay(16000);
        retres
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadConsoleID(buffer: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 9];
        let wdata = [0x45u8; 1];
        let retval = set_prev_command(0x03, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 9, 1);
        *status = rdata[0] as u32;
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), buffer, 8);
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteConsoleID(buffer: *const u8, status: *mut u32) -> i32 {
    unsafe {
        v_delay(16000);
        *status = OSD_NO;
        let mut wdata = [0u8; 9];
        wdata[0] = 0x44;
        core::ptr::copy_nonoverlapping(buffer, wdata.as_mut_ptr().add(1), 8);
        let retval = set_prev_command(0x03, wdata.as_ptr(), 9, status as *mut u8, 1, 1);
        v_delay(16000);
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdForbidDVDP(status: *mut u32) -> i32 {
    unsafe {
        let mut rdata = [0u8; 1];
        let retval = set_prev_command(0x15, core::ptr::null(), 0, rdata.as_mut_ptr(), 1, 1);
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdForbidRead(status: *mut u32) -> i32 {
    unsafe {
        *status = OSD_NO;
        set_prev_command(0x19, core::ptr::null(), 0, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdBootCertify(romname: *const u8) -> i32 {
    unsafe {
        let mut rdata = [0u8; 1];
        set_prev_command(0x1A, romname, 4, rdata.as_mut_ptr(), 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdBlueLEDCtl(control: u8, status: *mut u32) -> i32 {
    unsafe {
        *status = OSD_NO;
        let wdata = [control; 1];
        set_prev_command(0x1C, wdata.as_ptr(), 1, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdAutoAdjustCtrl(mode: i32, status: *mut u32) -> i32 {
    unsafe {
        *status = OSD_NO;
        v_delay(2000);
        let wdata = [mode as u8; 1];
        set_prev_command(0x16, wdata.as_ptr(), 1, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteWakeUpTime(clock: *const CdClock, userdata: u16, flags: i32) -> i32 {
    unsafe {
        if !(*data()).minver_50000 {
            return 0;
        }
        let clkmonth = 10 * ((*clock).month >> 4) as u32 + ((*clock).month & 0xF) as u32;
        let clkday = 10 * ((*clock).day >> 4) as u32 + ((*clock).day & 0xF) as u32;
        if (10 * ((*clock).second >> 4) as u32 + ((*clock).second & 0xF) as u32 >= 0x3C
            || 10 * ((*clock).minute >> 4) as u32 + ((*clock).minute & 0xF) as u32 >= 0x3C
            || 10 * ((*clock).hour >> 4) as u32 + ((*clock).hour & 0xF) as u32 >= 0x18
            || 10 * ((*clock).year >> 4) as u32 + ((*clock).year & 0xF) as u32 >= 0x64
            || clkmonth >= 0xD
            || clkmonth == 0
            || clkday >= 0x20
            || clkday == 0)
            && flags != 255
            && (*clock).second & 0x80 == 0
            && (*clock).minute & 0x80 == 0
        {
            return 0;
        }
        let mut wdata = [0u8; 8];
        wdata[0] = if flags == 255 { 255 } else { (*clock).second };
        wdata[1] = (*clock).minute | if flags == 1 { 0x80 } else { 0 };
        wdata[2] = (*clock).hour;
        wdata[3] = (*clock).day;
        wdata[4] = (*clock).month;
        wdata[5] = (*clock).year;
        wdata[6] = userdata as u8;
        wdata[7] = (userdata >> 8) as u8;
        set_prev_command(0x21, wdata.as_ptr(), 8, core::ptr::addr_of!((*clock).stat) as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadWakeUpTime(
    clock: *mut CdClock,
    userdata: *mut u16,
    wakeupreason: *mut u32,
    flags: *mut i32,
) -> i32 {
    unsafe {
        (*clock).year = 0;
        (*clock).month = 0;
        (*clock).day = 0;
        (*clock).pad = 0;
        (*clock).hour = 0;
        (*clock).minute = 0;
        (*clock).second = 0;
        (*clock).stat = 0;
        *userdata = 0;
        *wakeupreason = 0;
        *flags = 0;
        if !(*data()).minver_50000 {
            *wakeupreason = OSD_256;
            return 1;
        }
        let mut rdata = [0u8; 10];
        let retval = set_prev_command(0x22, core::ptr::null(), 0, rdata.as_mut_ptr(), 10, 1);
        if retval == 0 {
            return 0;
        }
        (*clock).stat = rdata[0];
        (*clock).second = if rdata[2] == 255 { 0xFF } else { rdata[2] & 0x7F };
        (*clock).minute = rdata[3] & 0x7F;
        (*clock).pad = 0;
        (*clock).hour = rdata[4];
        (*clock).day = rdata[5];
        (*clock).month = rdata[6];
        (*clock).year = rdata[7];
        *userdata = rdata[8] as u16 | ((rdata[9] as u16) << 8);
        *wakeupreason = rdata[1] as u32;
        *flags = (((rdata[2] >> 7) as i32) << 1) | ((rdata[3] & 0x80 != 0) as i32);
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdSendSCmd1D(arg1: *mut i32, arg2: *mut u32, arg3: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        *arg3 = 0;
        *arg2 = 0;
        *arg1 = 0;
        if !(*data()).minver_50000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let mut rdata = [0u8; 5];
        let retval = set_prev_command(0x1D, core::ptr::null(), 0, rdata.as_mut_ptr(), 5, 1);
        if retval != 1 {
            return retval;
        }
        *status = rdata[0] as u32;
        *arg1 = rdata[1] as i32;
        let rdata2tmp = rdata[4] as u32 | ((rdata[3] as u32) << 8) | ((rdata[2] as u32) << 16);
        match *arg1 {
            12 => {
                *arg2 = (rdata2tmp >> 17) & 0x7F;
                *arg3 = (rdata2tmp >> 12) & 0x1F;
                1
            }
            15 => {
                *arg2 = (rdata2tmp >> 17) & 0x7F;
                *arg3 = (rdata2tmp >> 9) & 0xFF;
                1
            }
            20 => {
                *arg2 = (rdata2tmp >> 17) & 0x7F;
                *arg3 = (rdata2tmp >> 4) & 0x1FFF;
                1
            }
            _ => 0,
        }
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceRemote2_7(param: u16, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let wdata = [param as u8, (param >> 8) as u8];
        set_prev_command(0x1F, wdata.as_ptr(), 2, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceRemote2_7Get(param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        *param = 0;
        if !(*data()).minver_50000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let mut rdata = [0u8; 3];
        let retval = set_prev_command(0x26, core::ptr::null(), 0, rdata.as_mut_ptr(), 3, 1);
        *param = ((rdata[2] as u32) << 8) | rdata[1] as u32;
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadPS1BootParam(out: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        core::ptr::write_bytes(out, 0, 11);
        if !(*data()).minver_50200 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let mut rdata = [0u8; 13];
        let retval = set_prev_command(0x27, core::ptr::null(), 0, rdata.as_mut_ptr(), 13, 1);
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), out, 11);
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdSetFanProfile(param: u8, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50400 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let wdata = [param; 1];
        let mut rdata = [0u8; 1];
        let retval = set_prev_command(0x28, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1);
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn cdvdman_152_get_temperature(param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50400 {
            *status = OSD_256;
            *param = 0;
            return 1;
        }
        *status = OSD_NO;
        let wdata = [0xEFu8; 1];
        let mut rdata = [0u8; 3];
        let retval = set_prev_command(0x03, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 3, 1);
        let raw = (rdata[2] as u32 | ((rdata[1] as u32) << 8)) << 16 >> 18;
        *param = 3125 * raw / 100;
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdRcBypassCtl(mode: i32, status: *mut u32) -> i32 {
    unsafe {
        if cop0_prid() >= 0x23 {
            let p = 0xBF80_8284usize as *mut u32;
            if mode & 0xFF != 0 {
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) | 1);
            } else {
                core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !1);
            }
            *status = OSD_NO;
            return 1;
        }
        if !(*data()).minver_50000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let wdata = [mode as u8; 1];
        set_prev_command(0x24, wdata.as_ptr(), 1, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadRegionParams(param: *mut u32, status: *mut u32) -> i32 {
    unsafe {
        core::ptr::write_bytes(param as *mut u8, 0, 15);
        if !(*data()).minver_60000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let mut rdata = [0u8; 15];
        let retval = set_prev_command(0x36, core::ptr::null(), 0, rdata.as_mut_ptr(), 15, 1);
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), param as *mut u8, 14);
        *status = rdata[0] as u32;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteRegionParams(arg1: u8, arg2: *mut u32, arg3: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        *status = OSD_NO;
        let mut wdata = [0u8; 15];
        if !(*data()).minver_60600 {
            *status = OSD_256;
            return 1;
        }
        wdata[0] = arg1;
        core::ptr::copy_nonoverlapping(arg2 as *const u8, wdata.as_mut_ptr().add(1), 12);
        core::ptr::copy_nonoverlapping(arg3, wdata.as_mut_ptr().add(13), 2);
        set_prev_command(0x3E, wdata.as_ptr(), 15, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdSetLEDsMode(param: u32, status: *mut u32) -> i32 {
    unsafe {
        if !(*data()).minver_50000 {
            *status = OSD_256;
            return 1;
        }
        *status = OSD_NO;
        let wdata = [param as u8; 1];
        set_prev_command(0x25, wdata.as_ptr(), 1, status as *mut u8, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteClock(clock: *mut CdClock) -> i32 {
    unsafe {
        // Upstream passes `sizeof(clock) - 1`, i.e. 3 on the IOP (the
        // size of the pointer, not of the struct): preserved verbatim.
        set_prev_command(
            0x09,
            core::ptr::addr_of!((*clock).second),
            3,
            core::ptr::addr_of_mut!((*clock).stat),
            1,
            1,
        )
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadNVM(address: u32, data: *mut u16, result: *mut u8) -> i32 {
    unsafe {
        let wdata = [(address >> 8) as u8, address as u8];
        let mut rdata = [0u8; 3];
        let retval = set_prev_command(0x0A, wdata.as_ptr(), 2, rdata.as_mut_ptr(), 3, 1);
        *result = rdata[0];
        *data = ((rdata[1] as u16) << 8) | rdata[2] as u16;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteNVM(address: u32, data: u16, result: *mut u8) -> i32 {
    unsafe {
        let wdata = [(address >> 8) as u8, address as u8, (data >> 8) as u8, data as u8];
        set_prev_command(0x0B, wdata.as_ptr(), 4, result, 1, 1)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdOpenConfig(block: i32, mode: i32, numblocks: i32, status: *mut u32) -> i32 {
    unsafe {
        v_delay(16000);
        *status = OSD_NO;
        let wdata = [mode as u8, block as u8, numblocks as u8];
        let retval = set_prev_command(0x40, wdata.as_ptr(), 3, status as *mut u8, 1, 0);
        (*data()).config_numblocks = numblocks;
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdCloseConfig(status: *mut u32) -> i32 {
    unsafe {
        *status = OSD_NO;
        v_delay(16000);
        let retval = set_prev_command(0x43, core::ptr::null(), 0, status as *mut u8, 1, 1);
        (*data()).config_numblocks = 0;
        retval
    }
}

#[cfg(feature = "osd")]
fn read_config_process(outval: *mut u8, status: *mut u32) -> i32 {
    unsafe {
        v_delay(2000);
        let mut rdata = [0u8; 16];
        let retval = set_prev_command(0x41, core::ptr::null(), 0, rdata.as_mut_ptr(), 16, 0);
        let mut sum: u8 = 0;
        let mut i = 0usize;
        while i < 15 {
            sum = sum.wrapping_add(rdata[i]);
            i += 1;
        }
        *status = (sum != rdata[15]) as u32;
        core::ptr::copy_nonoverlapping(rdata.as_ptr(), outval, 15);
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdReadConfig(buffer: *mut c_void, status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        let mut retval: i32 = 0;
        while retval < (*d).config_numblocks {
            if read_config_process((buffer as *mut u8).add(15 * retval as usize), status) == 0 {
                break;
            }
            if *status != 0 {
                break;
            }
            retval += 1;
        }
        v_set_event((*d).scmd_evfid, 1);
        retval
    }
}

#[cfg(feature = "osd")]
fn write_config_process(inval: *const u8, status: *mut u32) -> i32 {
    unsafe {
        v_delay(2000);
        *status = OSD_NO;
        let mut wdata = [0u8; 16];
        core::ptr::copy_nonoverlapping(inval, wdata.as_mut_ptr(), 15);
        let mut sum: u8 = 0;
        let mut i = 0usize;
        while i < 15 {
            sum = sum.wrapping_add(wdata[i]);
            i += 1;
        }
        wdata[15] = sum;
        set_prev_command(0x42, wdata.as_ptr(), 16, status as *mut u8, 1, 0)
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdWriteConfig(buffer: *const c_void, status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        if v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        let mut retval: i32 = 0;
        while retval < (*d).config_numblocks {
            if write_config_process((buffer as *const u8).add(15 * retval as usize), status) == 0 {
                break;
            }
            if *status != 0 {
                break;
            }
            retval += 1;
        }
        v_set_event((*d).scmd_evfid, 1);
        retval
    }
}

#[cfg(feature = "osd")]
#[no_mangle]
pub extern "C" fn sceCdSetHDMode(mode: u32) -> i32 {
    unsafe {
        let wdata = [mode as u8; 1];
        let mut rdata = [0u8; 1];
        (set_prev_command(0x0C, wdata.as_ptr(), 1, rdata.as_mut_ptr(), 1, 1) != 0 && rdata[0] == 0) as i32
    }
}

/// `sceCdReadSUBQ` (OSD): sub-Q data from the drive.
#[cfg(feature = "osd")]
#[allow(dead_code)]
#[no_mangle]
pub extern "C" fn sceCdReadSUBQ(buffer: *mut c_void, status: *mut u32) -> i32 {
    unsafe {
        let d = data();
        let mut efbits: u32 = 0;
        let mut rdata = [0u8; 11];
        if v_poll_event((*d).scmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits) == KE_EVF_COND {
            return 0;
        }
        wr8(0x09, 0);
        let retval = cdvdman_send_scmd2(0x02, core::ptr::null(), 0, rdata.as_mut_ptr(), 11, 0);
        core::ptr::copy_nonoverlapping(rdata.as_ptr().add(1), buffer as *mut u8, 10);
        let mut dev5_reg_00e = 0u8;
        let mut dev5_reg_00d = 0u8;
        let mut dev5_reg_00c = 0u8;
        let mut i = 0;
        while i < 10 {
            dev5_reg_00e = rd8(0x0E);
            dev5_reg_00d = rd8(0x0D);
            dev5_reg_00c = rd8(0x0C);
            let tmp00e = rd8(0x0E);
            let tmp00d = rd8(0x0D);
            let tmp00c = rd8(0x0C);
            if dev5_reg_00e == tmp00e && dev5_reg_00d == tmp00d && dev5_reg_00c == tmp00c {
                break;
            }
            i += 1;
        }
        if i != 10 {
            let b = buffer as *mut u8;
            *b.add(9) = dev5_reg_00e;
            *b.add(8) = dev5_reg_00d;
            *b.add(7) = dev5_reg_00c;
        }
        *status = rdata[0] as u32;
        v_set_event((*d).scmd_evfid, 1);
        retval
    }
}

/// `sceCdReadKey` (OSD): read and deobfuscate the drive's unique key.
#[cfg(feature = "osd")]
#[allow(dead_code)]
#[no_mangle]
pub extern "C" fn sceCdReadKey(arg1: u8, arg2: u8, command: u32, key: *mut u8) -> i32 {
    unsafe {
        let d = data();
        let mut rmode = CdRMode {
            spindlctrl: 0x12,
            datapattern: 0,
            trycount: 0,
            pad: 0,
        };
        let mut sectorbuf = [0u8; 0x800];
        let mut efbits: u32 = 0;
        let mut command = command;
        if cdvdman_isdvd() != 0 && arg1 == 0 {
            if dvd_dual_infochk() == 0 {
                return 0;
            }
            command = lsn_dual_chg(command);
        }
        sceCdRead0(
            command,
            1,
            sectorbuf.as_mut_ptr() as *mut c_void,
            &mut rmode,
            0,
            core::ptr::null_mut(),
        );
        sceCdSync(3);
        let mut i = 0;
        while i < 300 {
            if cdvdman_ncmd_sender_0c(arg1 as i32, arg2 as u32, command.wrapping_add(i)) == 0 {
                return 0;
            }
            sceCdSync(3);
            if (*d).last_error as i32 == SCE_CD_ER_NO {
                break;
            }
            i += 1;
        }
        v_wait_event((*d).scmd_evfid, 1, WEF_AND, &mut efbits);
        core::ptr::write_bytes(key, 0, 16);
        let dev5_reg_038 = rd8(0x38);
        if dev5_reg_038 & 1 != 0 {
            *key.add(0) = rd8(0x20) ^ rd8(0x39);
            *key.add(1) = rd8(0x21) ^ rd8(0x39);
            *key.add(2) = rd8(0x22) ^ rd8(0x39);
            *key.add(3) = rd8(0x23) ^ rd8(0x39);
            *key.add(4) = rd8(0x24) ^ rd8(0x39);
        }
        if dev5_reg_038 & 2 != 0 {
            *key.add(5) = rd8(0x28) ^ rd8(0x39);
            *key.add(6) = rd8(0x29) ^ rd8(0x39);
            *key.add(7) = rd8(0x2A) ^ rd8(0x39);
            *key.add(8) = rd8(0x2B) ^ rd8(0x39);
            *key.add(9) = rd8(0x2C) ^ rd8(0x39);
        }
        if dev5_reg_038 & 4 != 0 {
            *key.add(10) = rd8(0x30) ^ rd8(0x39);
            *key.add(11) = rd8(0x31) ^ rd8(0x39);
            *key.add(12) = rd8(0x32) ^ rd8(0x39);
            *key.add(13) = rd8(0x33) ^ rd8(0x39);
            *key.add(14) = rd8(0x34) ^ rd8(0x39);
        }
        *key.add(15) = dev5_reg_038 & 7;
        v_set_event((*d).scmd_evfid, 1);
        1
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
