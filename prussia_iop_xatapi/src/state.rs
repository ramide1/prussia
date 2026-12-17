//! All mutable state of the xatapi module (`xatapi.c` file-scope
//! globals) in a single BSS struct, plus the command-state types.

/// ATA command state (`ata_cmd_state_t`).
#[repr(C)]
pub struct AtaCmdState {
    /// Command type.
    pub typ: i32,
    /// Data buffer (the C union `buf`/`buf8`/`buf16`).
    pub buf: *mut u8,
    /// Block count.
    pub blkcount: u32,
    /// Transfer direction.
    pub dir: i32,
    /// ATAPI command type.
    pub type_atapi: i32,
    /// ATAPI data buffer.
    pub buf_atapi: *mut u8,
    /// ATAPI block count.
    pub blkcount_atapi: u32,
    /// ATAPI block size.
    pub blksize_atapi: u32,
    /// ATAPI transfer direction.
    pub dir_atapi: i32,
}

/// ATA device information (`ata_devinfo_t`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct AtaDevinfo {
    /// Device present.
    pub exists: i32,
    /// Packet device kind (`2` unknown, `1` ATAPI, `0` plain ATA).
    pub has_packet: i32,
    /// Total sectors (unused by this module).
    pub total_sectors: u32,
    /// Security status (unused).
    pub security_status: u32,
    /// LBA48 capable.
    pub lba48: u32,
}

/// All mutable xatapi globals, field names kept as in the C source.
pub struct State {
    pub g_devctl_retonly_unset: i32,
    pub g_reset_scrambling_pack: i32,
    pub g_pes_scrambling_control_pack: i32,
    pub g_dma_mode_value: i32,
    pub g_dma_speed_value: i32,
    pub g_should_wait_for_dma_flag: i32,
    pub g_is_wait_busy: i32,
    pub g_verbose_level: i32,
    pub g_ata_devinfo_init: i32,
    pub g_bf40200a_is_set_ptr: i32,
    pub g_cd_sc_ffffffd9_ptr: *mut u32,
    pub g_is_in_read_info: i32,
    pub g_io_event_flag: i32,
    pub g_adma_evfid: i32,
    pub g_acmd_evfid: i32,
    pub g_dma_lock_sema: i32,
    pub g_dev5_intr_cbs: [Option<extern "C" fn(i32)>; 16],
    pub g_dev5_predma_cbs: [Option<extern "C" fn(u32, i32)>; 4],
    pub g_dev5_postdma_cbs: [Option<extern "C" fn(u32, i32)>; 4],
    pub g_atapi_event_flag: i32,
    pub atad_devinfo: [AtaDevinfo; 2],
    pub atad_cmd_state: AtaCmdState,
    pub ata_param: [i32; 128],
    pub g_atapi_xfer_buf: [i32; 130],
    pub p_dev5_intr_cb: Option<extern "C" fn(i32) -> i32>,
}

static mut STATE: State = unsafe { core::mem::zeroed() };

/// Access the module state (single BSS struct, same discipline as the
/// other Prussia IOP libraries).
pub fn st() -> &'static mut State {
    unsafe { &mut *core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}
