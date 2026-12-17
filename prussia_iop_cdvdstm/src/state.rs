//! All mutable state of the cdvdstm module (`cdvdstm.c` file-scope
//! globals) in a single BSS struct, plus the shared devctl packet type.

use prussia_iop_kernel::imports::SysClock;
use prussia_iop_rt::imports::{CdRMode, SifDmaTransfer};

/// `cdrom_stm_devctl_t` (`cdvd-ioctl.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CdromStmDevctl {
    /// Position/size argument 1.
    pub m_posszarg1: u32,
    /// Position/size argument 2.
    pub m_posszarg2: u32,
    /// Data buffer.
    pub m_buffer: *mut core::ffi::c_void,
    /// Command id.
    pub m_cmdid: u32,
    /// Read mode.
    pub m_rmode: CdRMode,
    /// Error code.
    pub m_error: u32,
}

/// All mutable cdvdstm globals, field names kept as in the C source.
pub struct State {
    pub g_verbose_level: i32,
    pub g_cdvdstm_in_deldrv: i32,
    pub g_cdvdstm_bufmax: i32,
    pub g_cdvdstm_numbytes: i32,
    pub g_cdvdstm_bankmax: i32,
    pub g_cdvdstm_buffer: *mut core::ffi::c_void,
    pub g_cdvdstm_sectorcount: u32,
    pub g_cdvdstm_last_error_for_iop: i32,
    pub g_cdvdstm_retryerr_iop: i32,
    pub g_cdvdstm_retrycnt_iop: i32,
    pub g_cdvdstm_last_error_for_ee: i32,
    pub g_cdvdstm_bufsz2: i32,
    pub g_cdvdstm_chunksz2: i32,
    pub g_cdvdstm_bankcnt2: i32,
    pub g_cdvdstm_buffer2: *mut core::ffi::c_void,
    pub g_cdvdstm_sectorcount2: u32,
    pub g_cdvdstm_retryerr_ee: i32,
    pub g_cdvdstm_retrycnt_ee_normal: i32,
    pub g_cdvdstm_usedchunksize2: i32,
    pub g_cdvdstm_retrycnt_ee_cdda: u32,
    pub g_rmode_for_stream0: CdRMode,
    pub g_cdvdstm_tgt: i32,
    pub g_cdvdstm_semid: i32,
    pub g_cdvdman_intr_efid: i32,
    pub g_cdvdstm_usedmap_iop: [u8; 512],
    pub g_cdvdstm_lsn_iop: u32,
    pub g_cdvdstm_bankgp_iop: i32,
    pub g_cdvdstm_bankcur_iop: i32,
    pub g_cdvdstm_bankoffs_iop: i32,
    pub g_cdvdstm_mode_iop: CdRMode,
    pub g_cdvdstm_stmstart_iop: i32,
    pub g_cdvdstm_curclk_iop: SysClock,
    pub g_cdvdstm_dmat: SifDmaTransfer,
    pub g_cdvdstm_readlbn_ee_normal: i32,
    pub g_cdvdstm_dmat2: SifDmaTransfer,
    pub g_cdvdstm_readlbn_ee_cdda: u32,
    pub g_cdvdstm_usedmap_ee: [u8; 512],
    pub g_cdvdstm_lsn_ee: u32,
    pub g_cdvdstm_bankgp_ee: i32,
    pub g_cdvdstm_bankcur_ee: i32,
    pub g_cdvdstm_bankoffs_ee: i32,
    pub g_cdvdstm_mode_ee: CdRMode,
    pub g_cdvdstm_stmstart_ee: i32,
    pub g_cdvdstm_curclk_ee: SysClock,
}

static mut STATE: State = unsafe { core::mem::zeroed() };

/// Access the module state (single BSS struct, same discipline as the
/// other Prussia IOP libraries).
pub fn st() -> &'static mut State {
    unsafe { &mut *core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}
