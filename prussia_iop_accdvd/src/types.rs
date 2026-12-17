//! Shared types and constants for the accdvd stack: mirrors of
//! `accdvd.h`, `cdvdman.h` structures and the internal `accdvd_internal.h`
//! declarations. Layouts follow the C definitions exactly (32-bit IOP).

use core::ffi::c_void;

// ---- acCdvdsifId -------------------------------------------------------

pub const AC_CDVDSIF_ID_NOP: i32 = 0x0;
pub const AC_CDVDSIF_ID_BREAK: i32 = 0x1;
pub const AC_CDVDSIF_ID_READY: i32 = 0x2;
pub const AC_CDVDSIF_ID_TYPE: i32 = 0x3;
pub const AC_CDVDSIF_ID_ERROR: i32 = 0x4;
pub const AC_CDVDSIF_ID_GETPOS: i32 = 0x5;
pub const AC_CDVDSIF_ID_READTOC: i32 = 0x6;
pub const AC_CDVDSIF_ID_INIT: i32 = 0x7;
pub const AC_CDVDSIF_ID_PAUSE: i32 = 0x8;
pub const AC_CDVDSIF_ID_READ: i32 = 0x9;
pub const AC_CDVDSIF_ID_READI: i32 = 0xA;
pub const AC_CDVDSIF_ID_SYNC: i32 = 0xB;
pub const AC_CDVDSIF_ID_LOOKUP: i32 = 0xC;
pub const AC_CDVDSIF_ID_SEEK: i32 = 0xD;
pub const AC_CDVDSIF_ID_STANDBY: i32 = 0xE;
pub const AC_CDVDSIF_ID_STAT: i32 = 0xF;
pub const AC_CDVDSIF_ID_STOP: i32 = 0x10;
pub const AC_CDVDSIF_ID_TRAY: i32 = 0x11;
pub const AC_CDVDSIF_ID_INITS: i32 = 0x12;
pub const AC_CDVDSIF_ID_READS: i32 = 0x13;
pub const AC_CDVDSIF_ID_SEEKS: i32 = 0x14;
pub const AC_CDVDSIF_ID_STARTS: i32 = 0x15;
pub const AC_CDVDSIF_ID_STATS: i32 = 0x16;
pub const AC_CDVDSIF_ID_STOPS: i32 = 0x17;
pub const AC_CDVDSIF_ID_PAUSES: i32 = 0x18;
pub const AC_CDVDSIF_ID_RESUMES: i32 = 0x19;
pub const AC_CDVDSIF_ID_READRTC: i32 = 0x1A;
pub const AC_CDVDSIF_ID_STREAM: i32 = 0x1B;
pub const AC_CDVDSIF_ID_LAST: i32 = 0x1B;

/// `acCdvdsifId`.
pub type AcCdvdsifId = i32;

/// `enum cdc_xfer_dir`.
pub const CDC_XFER_SYNC: i32 = 0;
pub const CDC_XFER_IN: i32 = 1;
pub const CDC_XFER_OUT: i32 = 2;

/// `cdc_xfer_t`.
pub type CdcXfer = extern "C" fn(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32;
/// `cdc_done_t`.
pub type CdcDone = extern "C" fn(eveid: i32);

// ---- acata / accore mirrors -------------------------------------------

/// `struct ac_queue`.
#[repr(C)]
pub struct AcQueue {
    pub q_prev: *mut AcQueue,
    pub q_next: *mut AcQueue,
}

/// `acDmaOp`.
pub type AcDmaOp =
    extern "C" fn(dma: *mut AcDma, ioptr: *mut c_void, buf: *mut c_void, count: i32) -> i32;

/// `struct ac_dma_ops`.
#[repr(C)]
pub struct AcDmaOps {
    pub do_xfer: Option<extern "C" fn(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32>,
    pub do_done: Option<extern "C" fn(dma: *mut AcDma)>,
    pub do_error: Option<extern "C" fn(dma: *mut AcDma, intr: i32, state: i32, result: i32)>,
}

/// `struct ac_dma`.
#[repr(C)]
pub struct AcDma {
    pub d_chain: AcQueue,
    pub d_ops: *mut AcDmaOps,
    pub d_slice: u16,
    pub d_attr: u8,
    pub d_state: u8,
}

/// `struct ac_ata_h`.
#[repr(C)]
pub struct AcAtaH {
    pub a_chain: AcQueue,
    pub a_ops: *mut c_void,
    pub a_arg: *mut c_void,
    pub a_buf: *mut c_void,
    pub a_size: u32,
    pub a_tmout: u32,
    pub a_state: u16,
    pub a_flag: u16,
}

/// `acAtaDone`.
pub type AcAtaDone = extern "C" fn(ata: *mut AcAtaData, arg: *mut c_void, ret: i32);

/// `struct ac_ata` (`acAtaData`).
#[repr(C)]
pub struct AcAtaData {
    pub ac_h: AcAtaH,
    pub ac_done: Option<AcAtaDone>,
    pub ac_command: [u16; 6],
}

/// `acAtaT`.
pub type AcAtaT = *mut AcAtaData;

/// `acAtaCommandData`.
pub type AcAtaCommandData = u16;

/// `acAtapiDone`.
pub type AcAtapiDone = extern "C" fn(atapi: *mut AcAtapiData, arg: *mut c_void, ret: i32);

/// `union ac_atapi_pkt` (`acAtapiPacketData`).
#[repr(C)]
#[derive(Clone, Copy)]
pub union AcAtapiPacketData {
    pub u_b: [u8; 12],
    pub u_h: [u16; 6],
    pub u_w: [u32; 3],
}

impl AcAtapiPacketData {
    pub const fn zeroed() -> Self {
        Self { u_w: [0; 3] }
    }
}

/// `acAtapiPacketT`.
pub type AcAtapiPacketT = *mut AcAtapiPacketData;

/// `struct ac_atapi` (`acAtapiData`).
#[repr(C)]
pub struct AcAtapiData {
    pub ap_h: AcAtaH,
    pub ap_done: Option<AcAtapiDone>,
    pub ap_packet: AcAtapiPacketData,
}

/// `acAtapiT`.
pub type AcAtapiT = *mut AcAtapiData;

// ---- acmem -------------------------------------------------------------

/// `struct ac_mem` (`acMemData`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct AcMemData {
    pub m_buf: *mut c_void,
    pub m_size: u32,
    pub m_id: u32,
    pub m_attr: u32,
}

// ---- acd ---------------------------------------------------------------

/// `acd_lsn_t`.
pub type AcdLsn = u32;
/// `acd_done_t`.
pub type AcdDone = extern "C" fn(acd: *mut Acd, arg: *mut c_void, ret: i32);

/// `struct acd`.
#[repr(C)]
pub struct Acd {
    pub c_atapi: AcAtapiData,
    pub c_done: Option<AcdDone>,
    pub c_arg: *mut c_void,
    pub c_thid: i32,
    pub c_tmout: i32,
}

impl Acd {
    pub const fn zeroed() -> Self {
        Self {
            c_atapi: AcAtapiData {
                ap_h: AcAtaH {
                    a_chain: AcQueue {
                        q_prev: core::ptr::null_mut(),
                        q_next: core::ptr::null_mut(),
                    },
                    a_ops: core::ptr::null_mut(),
                    a_arg: core::ptr::null_mut(),
                    a_buf: core::ptr::null_mut(),
                    a_size: 0,
                    a_tmout: 0,
                    a_state: 0,
                    a_flag: 0,
                },
                ap_done: None,
                ap_packet: AcAtapiPacketData::zeroed(),
            },
            c_done: None,
            c_arg: core::ptr::null_mut(),
            c_thid: 0,
            c_tmout: 0,
        }
    }
}

/// `struct atapi_mode_h`.
#[repr(C)]
pub struct AtapiModeH {
    pub h_len: [u8; 2],
    pub h_mtype: u8,
    pub h_nblocks: u8,
    pub h_padding: [u8; 4],
}

impl AtapiModeH {
    pub const fn zeroed() -> Self {
        Self {
            h_len: [0; 2],
            h_mtype: 0,
            h_nblocks: 0,
            h_padding: [0; 4],
        }
    }
}

/// `struct atapi_mode`.
#[repr(C)]
pub struct AtapiMode {
    pub d_pgcode: u8,
    pub d_pglen: u8,
}

impl AtapiMode {
    pub const fn zeroed() -> Self {
        Self {
            d_pgcode: 0,
            d_pglen: 0,
        }
    }
}

/// `struct atapi_mode_error`.
#[repr(C)]
pub struct AtapiModeError {
    pub me_h: AtapiModeH,
    pub me_d: AtapiMode,
    pub me_param: u8,
    pub me_rretry: u8,
    pub me_unused1: [u8; 4],
    pub me_wretry: u8,
    pub me_unused2: [u8; 3],
}

impl AtapiModeError {
    pub const fn zeroed() -> Self {
        Self {
            me_h: AtapiModeH::zeroed(),
            me_d: AtapiMode::zeroed(),
            me_param: 0,
            me_rretry: 0,
            me_unused1: [0; 4],
            me_wretry: 0,
            me_unused2: [0; 3],
        }
    }
}

/// `struct atapi_mode_drive`.
#[repr(C)]
pub struct AtapiModeDrive {
    pub md_h: AtapiModeH,
    pub md_d: AtapiMode,
    pub md_unused: u8,
    pub md_timer: u8,
    pub md_spm: [u8; 2],
    pub md_fps: [u8; 2],
}

impl AtapiModeDrive {
    pub const fn zeroed() -> Self {
        Self {
            md_h: AtapiModeH::zeroed(),
            md_d: AtapiMode::zeroed(),
            md_unused: 0,
            md_timer: 0,
            md_spm: [0; 2],
            md_fps: [0; 2],
        }
    }
}

/// `struct atapi_mode_capmach`.
#[repr(C)]
pub struct AtapiModeCapmach {
    pub mc_h: AtapiModeH,
    pub mc_d: AtapiMode,
    pub mc_mer: u8,
    pub mc_padding: u8,
    pub mc_cap: [u8; 4],
    pub mc_maxspeed: [u8; 2],
    pub mc_novl: [u8; 2],
    pub mc_bufsize: [u8; 2],
    pub mc_speed: [u8; 2],
    pub mc_padding2: u8,
    pub mc_flags2: u8,
    pub mc_padding3: [u8; 2],
}

impl AtapiModeCapmach {
    pub const fn zeroed() -> Self {
        Self {
            mc_h: AtapiModeH::zeroed(),
            mc_d: AtapiMode::zeroed(),
            mc_mer: 0,
            mc_padding: 0,
            mc_cap: [0; 4],
            mc_maxspeed: [0; 2],
            mc_novl: [0; 2],
            mc_bufsize: [0; 2],
            mc_speed: [0; 2],
            mc_padding2: 0,
            mc_flags2: 0,
            mc_padding3: [0; 2],
        }
    }
}

/// `struct atapi_read_capacity`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct AtapiReadCapacity {
    pub lba: [u8; 4],
    pub blen: [u8; 4],
}

impl AtapiReadCapacity {
    pub const fn zeroed() -> Self {
        Self {
            lba: [0; 4],
            blen: [0; 4],
        }
    }
}

/// `struct acd_softc`.
#[repr(C)]
pub struct AcdSoftc {
    pub active: i32,
    pub status: u32,
    pub drive: u32,
    pub dma: AcCdvdsifId,
    pub medium: i32,
    pub sense: i32,
    pub dmamap: u32,
    pub padding: u32,
    pub timer: AtapiModeDrive,
    pub retry: AtapiModeError,
    pub speed: AtapiModeCapmach,
}

impl AcdSoftc {
    pub const fn zeroed() -> Self {
        Self {
            active: 0,
            status: 0,
            drive: 0,
            dma: AC_CDVDSIF_ID_NOP,
            medium: 0,
            sense: 0,
            dmamap: 0,
            padding: 0,
            timer: AtapiModeDrive::zeroed(),
            retry: AtapiModeError::zeroed(),
            speed: AtapiModeCapmach::zeroed(),
        }
    }
}

/// `struct acd_ata`.
#[repr(C)]
pub struct AcdAta {
    pub a_ata: AcAtaData,
    pub a_thid: i32,
    pub a_result: i32,
    pub a_padding: [u32; 2],
}

impl AcdAta {
    pub const fn zeroed() -> Self {
        Self {
            a_ata: AcAtaData {
                ac_h: AcAtaH {
                    a_chain: AcQueue {
                        q_prev: core::ptr::null_mut(),
                        q_next: core::ptr::null_mut(),
                    },
                    a_ops: core::ptr::null_mut(),
                    a_arg: core::ptr::null_mut(),
                    a_buf: core::ptr::null_mut(),
                    a_size: 0,
                    a_tmout: 0,
                    a_state: 0,
                    a_flag: 0,
                },
                ac_done: None,
                ac_command: [0; 6],
            },
            a_thid: 0,
            a_result: 0,
            a_padding: [0; 2],
        }
    }
}

// ---- cdc ---------------------------------------------------------------

/// `struct cdc_read_stru`.
#[repr(C)]
pub struct CdcReadStru {
    pub buf: *mut u8,
    pub size: i32,
    pub bsize: i32,
    pub pos: i32,
    pub bank: i32,
    pub lsn: AcdLsn,
    pub xfer: Option<CdcXfer>,
    pub spindle: i16,
    pub maxspeed: u16,
}

impl CdcReadStru {
    pub const fn zeroed() -> Self {
        Self {
            buf: core::ptr::null_mut(),
            size: 0,
            bsize: 0,
            pos: 0,
            bank: 0,
            lsn: 0,
            xfer: None,
            spindle: 0,
            maxspeed: 0,
        }
    }
}

/// `struct cdc_stream_stru`.
#[repr(C)]
pub struct CdcStreamStru {
    pub buf: *mut u8,
    pub size: i32,
    pub bsize: i32,
    pub head: i32,
    pub tail: i32,
    pub lsn: AcdLsn,
    pub reqlsn: u32,
    pub flag: i32,
}

impl CdcStreamStru {
    pub const fn zeroed() -> Self {
        Self {
            buf: core::ptr::null_mut(),
            size: 0,
            bsize: 0,
            head: 0,
            tail: 0,
            lsn: 0,
            reqlsn: 0,
            flag: 0,
        }
    }
}

/// `struct cdc_softc`.
#[repr(C)]
pub struct CdcSoftc {
    pub lockid: i32,
    pub syncid: i32,
    pub error: i32,
    pub fno: AcCdvdsifId,
    pub buf: *mut u8,
    pub done: Option<CdcDone>,
    pub cdsize: u32,
    pub tray: u16,
    pub stat: u16,
    pub rd: CdcReadStru,
    pub st: CdcStreamStru,
    pub acd: Acd,
}

impl CdcSoftc {
    pub const fn zeroed() -> Self {
        Self {
            lockid: 0,
            syncid: 0,
            error: 0,
            fno: AC_CDVDSIF_ID_NOP,
            buf: core::ptr::null_mut(),
            done: None,
            cdsize: 0,
            tray: 0,
            stat: 0,
            rd: CdcReadStru::zeroed(),
            st: CdcStreamStru::zeroed(),
            acd: Acd::zeroed(),
        }
    }
}

/// `struct cdc_module`.
#[repr(C)]
pub struct CdcModule {
    pub start: Option<extern "C" fn(argc: i32, argv: *mut *mut u8) -> i32>,
    pub stop: Option<extern "C" fn() -> i32>,
    pub status: Option<extern "C" fn() -> i32>,
}

// ---- cdi ---------------------------------------------------------------

/// `struct cdi_softc`.
#[repr(C)]
pub struct CdiSoftc {
    pub error: i32,
    pub done: Option<CdcDone>,
    pub padding: [u32; 2],
}

impl CdiSoftc {
    pub const fn zeroed() -> Self {
        Self {
            error: 0,
            done: None,
            padding: [0; 2],
        }
    }
}

// ---- cdfs --------------------------------------------------------------

/// `struct iso9660_path` (trailing flexible name array).
#[repr(C)]
pub struct Iso9660Path {
    pub name_len: [u8; 2],
    pub extent: [u8; 4],
    pub parent: [u8; 2],
    pub name: [u8; 0],
}

/// `struct iso9660_dirent` (trailing flexible name array).
#[repr(C)]
pub struct Iso9660Dirent {
    pub length: [u8; 1],
    pub ext_attr_length: [u8; 1],
    pub extent: [u8; 8],
    pub size: [u8; 8],
    pub date: [u8; 7],
    pub flags: [u8; 1],
    pub file_unit_size: [u8; 1],
    pub interleave: [u8; 1],
    pub volume_sequence_number: [u8; 4],
    pub name_len: [u8; 1],
    pub name: [u8; 0],
}

/// `struct iso9660_desc`: the primary-volume descriptor (2048 bytes).
#[repr(C)]
pub struct Iso9660Desc {
    pub type_: [u8; 1],
    pub id: [u8; 5],
    pub version: [u8; 1],
    pub unused1: [u8; 1],
    pub system_id: [u8; 32],
    pub volume_id: [u8; 32],
    pub unused2: [u8; 8],
    pub volume_space_size: [u8; 8],
    pub unused3: [u8; 32],
    pub volume_set_size: [u8; 4],
    pub volume_sequence_number: [u8; 4],
    pub logical_block_size: [u8; 4],
    pub path_table_size: [u8; 8],
    pub type_l_path_table: [u8; 4],
    pub opt_type_l_path_table: [u8; 4],
    pub type_m_path_table: [u8; 4],
    pub opt_type_m_path_table: [u8; 4],
    pub root_directory_record: [u8; 34],
    pub volume_set_id: [u8; 128],
    pub publisher_id: [u8; 128],
    pub preparer_id: [u8; 128],
    pub application_id: [u8; 128],
    pub copyright_file_id: [u8; 37],
    pub abstract_file_id: [u8; 37],
    pub bibliographic_file_id: [u8; 37],
    pub creation_date: [u8; 17],
    pub modification_date: [u8; 17],
    pub expiration_date: [u8; 17],
    pub effective_date: [u8; 17],
    pub file_structure_version: [u8; 1],
    pub unused4: [u8; 1],
    pub application_data: [u8; 512],
    pub unused5: [u8; 653],
}

const _: () = assert!(core::mem::size_of::<Iso9660Desc>() == 2048);

/// `struct cdfs_ptable`.
#[repr(C)]
pub struct CdfsPtable {
    pub path: *mut Iso9660Path,
    pub size: u32,
}

impl CdfsPtable {
    pub const fn zeroed() -> Self {
        Self {
            path: core::ptr::null_mut(),
            size: 0,
        }
    }
}

/// `struct cdfs_time`.
#[repr(C)]
pub struct CdfsTime {
    pub t_padding: u8,
    pub t_sec: u8,
    pub t_min: u8,
    pub t_hour: u8,
    pub t_day: u8,
    pub t_mon: u8,
    pub t_year: u16,
}

/// `struct cdfs_dirent`.
#[repr(C)]
pub struct CdfsDirent {
    pub d_lsn: u32,
    pub d_size: u32,
    pub d_vol: u32,
    pub d_padding: u32,
    pub d_ftype: u8,
    pub d_namlen: u8,
    pub d_name: [u8; 14],
    pub d_time: CdfsTime,
}

impl CdfsDirent {
    pub const fn zeroed() -> Self {
        Self {
            d_lsn: 0,
            d_size: 0,
            d_vol: 0,
            d_padding: 0,
            d_ftype: 0,
            d_namlen: 0,
            d_name: [0; 14],
            d_time: CdfsTime {
                t_padding: 0,
                t_sec: 0,
                t_min: 0,
                t_hour: 0,
                t_day: 0,
                t_mon: 0,
                t_year: 0,
            },
        }
    }
}

/// `struct cdfs_file`.
#[repr(C)]
pub struct CdfsFile {
    pub f_lsn: u32,
    pub f_pos: u32,
    pub f_size: u32,
    pub f_padding: u32,
}

impl CdfsFile {
    pub const fn zeroed() -> Self {
        Self {
            f_lsn: 0,
            f_pos: 0,
            f_size: 0,
            f_padding: 0,
        }
    }
}

/// `struct cdfs_softc`.
#[repr(C)]
pub struct CdfsSoftc {
    pub semid: i32,
    pub all: u32,
    pub ptable: *mut CdfsPtable,
    pub ptnum: i32,
    pub rootlsn: u32,
    pub rootsize: u32,
    pub rootidx: i32,
    pub dcache: *mut Iso9660Dirent,
    pub dclsn: u32,
    pub dcsize: u32,
    pub pcache: *mut Iso9660Path,
    pub pcsize: u32,
    pub padding: [i32; 4],
    pub buf: [u8; 2048],
}

impl CdfsSoftc {
    pub const fn zeroed() -> Self {
        Self {
            semid: 0,
            all: 0,
            ptable: core::ptr::null_mut(),
            ptnum: 0,
            rootlsn: 0,
            rootsize: 0,
            rootidx: -1,
            dcache: core::ptr::null_mut(),
            dclsn: 0,
            dcsize: 0,
            pcache: core::ptr::null_mut(),
            pcsize: 0,
            padding: [0; 4],
            buf: [0; 2048],
        }
    }
}
