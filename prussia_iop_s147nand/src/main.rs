//! `S147NAN2` IOP module (ps2sdk `iop/arcade/s147nand` port, v5.2):
//! System 147 NAND flash filesystem driver. Registers a `nand` device on
//! the s147mdev multi-device manager and exposes the low-level NAND API
//! (read/write DMA and PIO, block erase, id read, logical-address
//! translation, partition info). Exports (`s147nand` v4.2):
//! `_start` (0), `_retonly` (1-3), then exports 4-30 as listed in
//! upstream `src/exports.tab`.
//!
//! Transliteration of `s147nand.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: MMIO goes through volatile byte accesses at the offsets
//! documented in `s147_mmio_hwport.h`/`iop_mmio_hwport.h`; libc string
//! helpers are local implementations with bounded copies where upstream
//! could overflow a stack buffer; `__builtin_trap` is a hang; `%s`-style
//! formatting uses the C variadic `Kprintf`/`printf` imports like
//! upstream.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile};
use prussia_iop_kernel::imports::{
    iWakeupThread, AllocSysMemory, CreateSema, CpuResumeIntr, CpuSuspendIntr, DelayThread,
    DisableIntr, EnableIntr, FreeSysMemory, GetThreadId, RegisterIntrHandler, RegisterLibraryEntries,
    ReleaseIntrHandler, SignalSema, SleepThread, WaitSema, Kprintf,
};
use prussia_iop_rt::imports::{
    s147mdev_4_addfs, s147mdev_5_delfs, sceDisableDMAChannel, sceEnableDMAChannel,
    sceSetDMAPriority, sceSetSliceDMA, sceStartDMA, SetAcIoDelayReg, SetAcMemDelayReg, printf,
    IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("S147NAN2", 5, 2);

/// `IOP_DT_FS` (ioman.h device type).
const IOP_DT_FS: u32 = 0x10;
/// `IOP_IRQ_DMA_DEV9`.
const IOP_IRQ_DMA_DEV9: i32 = 0x29;
/// `IOP_DMAC_DEV9`.
const IOP_DMAC_DEV9: u32 = 8;
/// `SA_THPRI`.
const SA_THPRI: u32 = 1;
/// `ALLOC_FIRST`.
const ALLOC_FIRST: i32 = 0;
/// `ALLOC_LAST`.
const ALLOC_LAST: i32 = 1;
/// `SEEK_SET`.
const SEEK_SET: i32 = 0;
/// `SEEK_CUR`.
const SEEK_CUR: i32 = 1;
/// `SEEK_END`.
const SEEK_END: i32 = 2;
/// `ENOMEM`.
const ENOMEM: i32 = 12;
/// `ENODEV`.
const ENODEV: i32 = 19;
/// `EINVAL`.
const EINVAL: i32 = 22;
/// `ENOENT`.
const ENOENT: i32 = 2;
/// `EFBIG`.
const EFBIG: i32 = 27;

// ---- System 147 MMIO windows ------------------------------------------

/// `s147_dev9_mem_mmio` base (s147_mmio_hwport.h).
const S147_MEM_MMIO: u32 = 0xB000_0000;
/// `s147nand_dev9_io_mmio` base.
const NAND_IO_MMIO: u32 = 0xB400_0000;

// s147_dev9_mem_mmio_t offsets.
const MEM_LED: u32 = 1;
const MEM_SECURITY_UNLOCK_UNLOCK: u32 = 2;
const MEM_WATCHDOG_FLAG2: u32 = 5;
const MEM_SECURITY_UNLOCK_SET1: u32 = 12;
const MEM_SECURITY_UNLOCK_SET2: u32 = 13;

// s147nand_dev9_io_mmio_t offsets.
const IO_WAITFLAG: u32 = 0;
const IO_CMD_ENABLE: u32 = 1;
const IO_CMD_SEL: u32 = 2;
const IO_CMD_OFFS: u32 = 3;
const IO_WRITE_CMD_UNLOCK: u32 = 4;
const IO_OUTBYTE: u32 = 8;

/// Read a byte from the System 147 memory window.
#[inline]
fn mem_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((S147_MEM_MMIO + offs) as *const u8) }
}

/// Write a byte to the System 147 memory window.
#[inline]
fn mem_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((S147_MEM_MMIO + offs) as *mut u8, value) }
}

/// Read a byte from the NAND I/O window.
#[inline]
fn io_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((NAND_IO_MMIO + offs) as *const u8) }
}

/// Write a byte to the NAND I/O window.
#[inline]
fn io_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((NAND_IO_MMIO + offs) as *mut u8, value) }
}

/// `USE_IOP_MMIO_HWPORT`: `iop_mmio_hwport->ssbus2.ind_B_address`
/// (0xBF800000 + 0x1400 + 4 * 4).
fn ssbus2_ind_b_address(value: u32) {
    unsafe { core::ptr::write_volatile(0xBF80_1410 as *mut u32, value) }
}

/// Upstream `__builtin_trap` replacement: hang.
fn trap() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

// ---- s147nand.h types --------------------------------------------------

/// `s147nand_info_t`.
#[repr(C)]
pub struct S147NandInfo {
    /// Page size without ECC.
    pub m_page_size_noecc: i32,
    /// Page size with ECC.
    pub m_page_size_withecc: i32,
    /// Pages per block.
    pub m_pages_per_block: i32,
    /// Blocks per device.
    pub m_block_size: i32,
    /// Total pages.
    pub m_page_count: i32,
}

/// `s147nand_header_part_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct S147NandHeaderPart {
    /// Partition start block.
    pub m_offset: i32,
    /// Partition size in blocks.
    pub m_size: i32,
}

/// `s147nand_header_t`: boot sector header (160 bytes).
#[repr(C)]
pub struct S147NandHeader {
    m_sig: [u8; 16],
    m_bootsector_ver_1: i32,
    m_bootsector_ver_2: i32,
    m_nand_partition_info: [S147NandHeaderPart; 8],
    m_nand_seccode: [u8; 2],
    pad: [u8; 2],
    m_nand_vidmode: [i32; 1],
    m_nand_desc: [u8; 32],
    m_page_size_noecc: i32,
    m_page_size_withecc: i32,
    m_pages_per_block: i32,
    m_block_size: i32,
    m_acmem_delay_val: u32,
    m_acio_delay_val: u32,
    m_nand_partition_8_info: S147NandHeaderPart,
}

const _: () = assert!(core::mem::size_of::<S147NandHeader>() == 160);

impl S147NandHeader {
    const fn zeroed() -> Self {
        Self {
            m_sig: [0; 16],
            m_bootsector_ver_1: 0,
            m_bootsector_ver_2: 0,
            m_nand_partition_info: [S147NandHeaderPart {
                m_offset: 0,
                m_size: 0,
            }; 8],
            m_nand_seccode: [0; 2],
            pad: [0; 2],
            m_nand_vidmode: [0; 1],
            m_nand_desc: [0; 32],
            m_page_size_noecc: 0,
            m_page_size_withecc: 0,
            m_pages_per_block: 0,
            m_block_size: 0,
            m_acmem_delay_val: 0,
            m_acio_delay_val: 0,
            m_nand_partition_8_info: S147NandHeaderPart {
                m_offset: 0,
                m_size: 0,
            },
        }
    }
}

/// `s147nand_direntry_t` (32 bytes).
#[repr(C)]
pub struct S147NandDirentry {
    m_name: [u8; 16],
    m_unk: u32,
    m_type: u8,
    m_pad: [u8; 3],
    m_size: u32,
    m_offset: u32,
}

/// `s147nand_dir_t` (2048 bytes).
#[repr(C)]
pub struct S147NandDir {
    m_sig: [u8; 8],
    m_ver: u16,
    m_unk0: [u8; 6],
    m_entrycnt: u32,
    m_unk1: u32,
    m_unk2: u32,
    m_unk3: u32,
    m_direntry: [S147NandDirentry; 63],
}

const _: () = assert!(core::mem::size_of::<S147NandDir>() == 2048);

/// `s147nand_mdev_privdata_t`.
#[repr(C)]
struct MdevPrivdata {
    m_seek_cur: i32,
    m_flags: i32,
    m_seek_max: i32,
    m_partition_offset: i32,
}

// ---- module state ------------------------------------------------------

struct State {
    g_nand_unaligned_buf: *mut c_void,
    g_nand_watchdog_enabled: i32,
    g_nand_info: S147NandInfo,
    g_drv: IopDevice,
    g_nand_sector_buffer: *mut c_void,
    g_sema_id_dev: i32,
    g_sema_id_init: i32,
    g_logical_addr_tbl: *mut u16,
    g_sema_id_nand: i32,
    g_thid: i32,
}

/// 16-byte-aligned boot header (`g_nand_header`).
#[repr(C, align(16))]
struct AlignedHeader(S147NandHeader);

static mut G_NAND_HEADER: AlignedHeader = AlignedHeader(S147NandHeader::zeroed());

#[inline(never)]
fn hdr() -> *mut S147NandHeader {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(G_NAND_HEADER.0) })
}

static mut STATE: State = State {
    g_nand_unaligned_buf: core::ptr::null_mut(),
    g_nand_watchdog_enabled: 0,
    g_nand_info: S147NandInfo {
        m_page_size_noecc: 0,
        m_page_size_withecc: 0,
        m_pages_per_block: 0,
        m_block_size: 0,
        m_page_count: 0,
    },
    g_drv: IopDevice {
        name: core::ptr::null(),
        device_type: 0,
        version: 0,
        desc: core::ptr::null(),
        ops: core::ptr::null(),
    },
    g_nand_sector_buffer: core::ptr::null_mut(),
    g_sema_id_dev: 0,
    g_sema_id_init: 0,
    g_logical_addr_tbl: core::ptr::null_mut(),
    g_sema_id_nand: 0,
    g_thid: 0,
};

/// Shared `CreateSema error` print, kept out of line so the format
/// string has a single HI16/LO16 pair (srxfixup IRX1).
#[inline(never)]
fn create_sema_error(id: i32) {
    unsafe {
        Kprintf(b"s147nand.irx: CreateSema error (%d)\n\0".as_ptr(), id);
    }
}

#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

// ---- libc helpers ------------------------------------------------------

unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

unsafe fn strcmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0;
    loop {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return ca as i32 - cb as i32;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
}

unsafe fn strncmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return ca as i32 - cb as i32;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
    0
}

unsafe fn strcpy(dst: *mut u8, src: *const u8) {
    let mut i = 0;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
}

unsafe fn strncpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
}

unsafe fn strcat(dst: *mut u8, src: *const u8) {
    let mut end = 0;
    while *dst.add(end) != 0 {
        end += 1;
    }
    strcpy(dst.add(end), src);
}

// ---- device operations -------------------------------------------------

extern "C" fn ret0(_f: *mut IopFile) -> i32 {
    0
}

extern "C" fn ret0_dev(_d: *mut IopDevice) -> i32 {
    0
}

extern "C" fn ret0_dread(
    _f: *mut IopFile,
    _buf: *mut prussia_iop_kernel::ioman::IoDirent,
) -> i32 {
    0
}

extern "C" fn ret0_getstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
) -> i32 {
    0
}

extern "C" fn ret0_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    0
}

extern "C" fn ret0_2a(_f: *mut IopFile, _name: *const u8) -> i32 {
    0
}

extern "C" fn ret0_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
    _mask: u32,
) -> i32 {
    0
}

extern "C" fn nand_mdev_op_init(_dev: *mut IopDevice) -> i32 {
    unsafe {
        Kprintf(
            b"s147nand.irx: SectorBuffer=%d, FileParam=%d\n\0".as_ptr(),
            0,
            1,
        );
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*st()).g_nand_sector_buffer = AllocSysMemory(ALLOC_FIRST, 2048, core::ptr::null_mut());
        CpuResumeIntr(state);
        if !(*st()).g_nand_sector_buffer.is_null() {
            return 0;
        }
        Kprintf(b"s147nand.irx: AllocSysMemory failed (s147file_Init)\n\0".as_ptr());
        -ENOMEM
    }
}

extern "C" fn nand_mdev_op_deinit(_dev: *mut IopDevice) -> i32 {
    unsafe {
        let s = st();
        if !(*s).g_nand_sector_buffer.is_null() {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            FreeSysMemory((*s).g_nand_sector_buffer);
            CpuResumeIntr(state);
        }
        0
    }
}

extern "C" fn nand_mdev_op_open(f: *mut IopFile, name: *const u8, _flags: i32) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_dev);
        if (*f).unit == 9 {
            let retres = nand_mdev_open_special(f, name);
            SignalSema((*s).g_sema_id_dev);
            return retres;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*f).privdata =
            AllocSysMemory(ALLOC_LAST, core::mem::size_of::<MdevPrivdata>() as i32, core::ptr::null_mut());
        CpuResumeIntr(state);
        let mut retres = 0;
        if (*f).privdata.is_null() {
            Kprintf(b"s147nand.irx: AllocSysMemory failed (Open)\n\0".as_ptr());
            retres = -ENOMEM;
        }
        if retres >= 0 {
            let privdat = (*f).privdata as *mut MdevPrivdata;
            memset(privdat as *mut u8, 0, core::mem::size_of::<MdevPrivdata>());
            retres = do_nand_open_inner1(privdat, (*f).unit, name);
        }
        if retres < 0 {
            if !(*f).privdata.is_null() {
                CpuSuspendIntr(&mut state);
                FreeSysMemory((*f).privdata);
                CpuResumeIntr(state);
            }
            SignalSema((*s).g_sema_id_dev);
            return retres;
        }
        (*((*f).privdata as *mut MdevPrivdata)).m_seek_cur = 0;
        SignalSema((*s).g_sema_id_dev);
        0
    }
}

extern "C" fn nand_mdev_op_close(f: *mut IopFile) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_dev);
        if !(*f).privdata.is_null() {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            FreeSysMemory((*f).privdata);
            CpuResumeIntr(state);
            (*f).privdata = core::ptr::null_mut();
        }
        SignalSema((*s).g_sema_id_dev);
        0
    }
}

extern "C" fn nand_mdev_op_read(f: *mut IopFile, ptr: *mut u8, size: i32) -> i32 {
    unsafe {
        let s = st();
        let privdat = (*f).privdata as *mut MdevPrivdata;
        WaitSema((*s).g_sema_id_dev);
        if (*privdat).m_seek_cur >= (*privdat).m_seek_max {
            SignalSema((*s).g_sema_id_dev);
            return 0;
        }
        let xsize2 = if (*privdat).m_seek_max >= (*privdat).m_seek_cur + size {
            size
        } else {
            (*privdat).m_seek_max - (*privdat).m_seek_cur
        };
        if (*privdat).m_seek_cur < 0 || (*privdat).m_seek_max < 0 {
            Kprintf(
                b"s147file: CallBack_Read -> Param=0x%08x Seek=%d/%d Count=%d CountEnd=%d\n\0".as_ptr(),
                privdat as u32,
                (*privdat).m_seek_cur,
                (*privdat).m_seek_max,
                size,
                xsize2,
            );
        }
        if (*f).unit == 9 {
            let special = nand_mdev_read_special(f, ptr as *mut c_void, size);
            SignalSema((*s).g_sema_id_dev);
            return special;
        }
        let xsector1 = do_nand_bytes2sector((*privdat).m_partition_offset, (*privdat).m_seek_cur + xsize2);
        let xsector2 = do_nand_bytes2sector_remainder((*privdat).m_seek_cur + xsize2);
        let mut cursz = 0;
        while cursz < xsize2 {
            let pageoffs = do_nand_bytes2sector((*privdat).m_partition_offset, (*privdat).m_seek_cur);
            let xsize3 = (if pageoffs >= xsector1 { xsector2 } else { 2048 })
                - do_nand_bytes2sector_remainder((*privdat).m_seek_cur);
            do_nand_sector_rw(
                ptr.add(cursz as usize) as *mut c_void,
                pageoffs,
                do_nand_bytes2sector_remainder((*privdat).m_seek_cur),
                xsize3,
            );
            (*privdat).m_seek_cur += xsize3;
            cursz += xsize3;
        }
        SignalSema((*s).g_sema_id_dev);
        xsize2
    }
}

extern "C" fn nand_mdev_op_write(f: *mut IopFile, ptr: *const u8, size: i32) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_dev);
        if (*f).unit == 9 {
            let retres = nand_mdev_write_special(f, ptr as *mut c_void, size);
            SignalSema((*s).g_sema_id_dev);
            return retres;
        }
        SignalSema((*s).g_sema_id_dev);
        size
    }
}

extern "C" fn nand_mdev_op_lseek(f: *mut IopFile, offset: i32, mode: i32) -> i32 {
    unsafe {
        let s = st();
        let privdat = (*f).privdata as *mut MdevPrivdata;
        WaitSema((*s).g_sema_id_dev);
        match mode {
            SEEK_SET => (*privdat).m_seek_cur = offset,
            SEEK_CUR => (*privdat).m_seek_cur += offset,
            SEEK_END => (*privdat).m_seek_cur = (*privdat).m_seek_max + offset,
            _ => {
                SignalSema((*s).g_sema_id_dev);
                return -EINVAL;
            }
        }
        if (*privdat).m_seek_max < (*privdat).m_seek_cur {
            Kprintf(
                b"s147nand.irx: Out of range (seek=%d, filesize=%d)\n\0".as_ptr(),
                (*privdat).m_seek_cur,
                (*privdat).m_seek_max,
            );
            (*privdat).m_seek_cur = (*privdat).m_seek_max;
            SignalSema((*s).g_sema_id_dev);
            return -EINVAL;
        }
        SignalSema((*s).g_sema_id_dev);
        (*privdat).m_seek_cur
    }
}

// ---- directory/file lookup ---------------------------------------------

/// `s147nand_4_dumpprintinfo` (export 4).
#[no_mangle]
pub extern "C" fn s147nand_4_dumpprintinfo(part: i32) -> i32 {
    unsafe {
        let s = st();
        let mut hdrret = -1;
        let mut dircnt = 0;
        let mut filcnt = 0;
        let mut finished = 0;
        let nand_partition_offset = get_nand_partition_offset(part);
        if nand_partition_offset < 0 {
            return -ENODEV;
        }
        let mut pathtmp = [0u8; 18];
        let mut i = 0;
        while i < 64 {
            s147nand_7_multi_read_dma((*s).g_nand_sector_buffer, nand_partition_offset + i, 1);
            let mut j = 0;
            while j < 64 {
                if (i << 6) - 1 + j == -1 {
                    let hdrbuf = (*s).g_nand_sector_buffer as *const S147NandDir;
                    if strncmp((*hdrbuf).m_sig.as_ptr(), b"S147ROM\0".as_ptr(), 8) != 0 {
                        Kprintf(
                            b" \"%s%d:\" ... No data\n\0".as_ptr(),
                            (*s).g_drv.name,
                            part,
                        );
                        Kprintf(b" -----------------------------\n\n\0".as_ptr());
                        return -ENODEV;
                    }
                    hdrret = (*hdrbuf).m_entrycnt as i32;
                    Kprintf(b" \"%s%d:\"\n\0".as_ptr(), (*s).g_drv.name, part);
                    Kprintf(b" -----------------------------\n\0".as_ptr());
                } else {
                    let dirbuf = (*s).g_nand_sector_buffer as *const S147NandDirentry;
                    if (i << 6) - 1 + j >= hdrret {
                        finished = 1;
                        break;
                    }
                    bounded_strcpy(pathtmp.as_mut_ptr(), 18, (*dirbuf.add(j as usize)).m_name.as_ptr());
                    if (*dirbuf.add(j as usize)).m_type == b'D' as u8 {
                        strcat(pathtmp.as_mut_ptr(), b"/\0".as_ptr());
                        dircnt += 1;
                    } else {
                        filcnt += 1;
                    }
                    Kprintf(
                        b" %9d  %s\n\0".as_ptr(),
                        (*dirbuf.add(j as usize)).m_size,
                        pathtmp.as_ptr(),
                    );
                }
                j += 1;
            }
            if finished != 0 {
                break;
            }
            i += 1;
        }
        Kprintf(b" -----------------------------\n\0".as_ptr());
        Kprintf(
            b"   %d directories, %d files\n\0".as_ptr(),
            dircnt,
            filcnt,
        );
        Kprintf(b"\n\0".as_ptr());
        hdrret
    }
}

/// `strcpy` into a fixed buffer, bounded (upstream writes unbounded).
unsafe fn bounded_strcpy(dst: *mut u8, cap: usize, src: *const u8) {
    let mut i = 0;
    while i + 1 < cap {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return;
        }
        i += 1;
    }
    *dst.add(cap - 1) = 0;
}

unsafe fn do_nand_open_inner1(
    privdat: *mut MdevPrivdata,
    part: i32,
    name: *const u8,
) -> i32 {
    let nand_partition_offset = get_nand_partition_offset(part);
    if nand_partition_offset < 0 {
        Kprintf(b"s147nand.irx: Error invalid unit number\n\0".as_ptr());
        return -ENODEV;
    }
    (*privdat).m_partition_offset = nand_partition_offset;
    let skip = if *name == b'/' as u8 { 1 } else { 0 };
    do_nand_open_inner2(privdat, name.add(skip))
}

unsafe fn do_nand_open_inner2(privdat: *mut MdevPrivdata, name: *const u8) -> i32 {
    let mut i = 0;
    while *name.add(i) != 0 && *name.add(i) != b'/' as u8 {
        i += 1;
    }
    if *name.add(i) == b'/' as u8 {
        let nand_direntry = do_get_nand_direntry(privdat, name, i as i32, b'D');
        if nand_direntry >= 0 {
            do_nand_open_inner2(privdat, name.add(i + 1))
        } else {
            nand_direntry
        }
    } else {
        do_get_nand_direntry(privdat, name, i as i32, b'F')
    }
}

unsafe fn do_get_nand_direntry(
    privdat: *mut MdevPrivdata,
    name: *const u8,
    idx: i32,
    typ: u8,
) -> i32 {
    let s = st();
    let mut hdrret = -1;
    let mut name_trunc = [0u8; 18];
    let size = if idx > (name_trunc.len() - 2) as i32 {
        (name_trunc.len() - 2) as i32
    } else {
        idx
    };
    strncpy(name_trunc.as_mut_ptr(), name, size as usize);
    name_trunc[size as usize] = 0;
    let mut offscnt = 0;
    while offscnt < 64 {
        s147nand_7_multi_read_dma(
            (*s).g_nand_sector_buffer,
            (*privdat).m_partition_offset + offscnt,
            1,
        );
        let mut i = 0;
        while i < 64 {
            if (offscnt << 6) - 1 + i == -1 {
                let hdrbuf = (*s).g_nand_sector_buffer as *const S147NandDir;
                if strncmp((*hdrbuf).m_sig.as_ptr(), b"S147ROM\0".as_ptr(), 8) != 0 {
                    Kprintf(b"s147nand.irx: No directory entries\n\0".as_ptr());
                    return -ENODEV;
                }
                if (*hdrbuf).m_ver >= 0x101 {
                    Kprintf(
                        b"s147nand.irx: Version 0x%04x format is not supported\n\0".as_ptr(),
                        (*hdrbuf).m_ver as i32,
                    );
                    return -ENODEV;
                }
                hdrret = (*hdrbuf).m_entrycnt as i32;
            } else {
                let dirbuf = (*s).g_nand_sector_buffer as *const S147NandDirentry;
                if (offscnt << 6) - 1 + i >= hdrret {
                    return -ENOENT;
                }
                let de = dirbuf.add(i as usize);
                let lvtyp = (*de).m_type as i32;
                if (((lvtyp == b'D' as i32) && typ == b'D')
                    || ((lvtyp == b'F' as i32 || lvtyp == 0) && typ == b'F'))
                    && strcmp((*de).m_name.as_ptr(), name_trunc.as_ptr()) == 0
                {
                    (*privdat).m_seek_max = (*de).m_size as i32;
                    (*privdat).m_partition_offset += (*de).m_offset as i32;
                    return (*de).m_size as i32;
                }
            }
            i += 1;
        }
        offscnt += 1;
    }
    -ENOENT
}

fn do_nand_bytes2sector(pageoffs: i32, byteoffs: i32) -> i32 {
    pageoffs + byteoffs / 2048
}

fn do_nand_bytes2sector_remainder(byteoffs: i32) -> i32 {
    byteoffs % 2048
}

// ---- initialization ----------------------------------------------------

/// `s147nand_5_outerinit` (export 5).
#[no_mangle]
pub extern "C" fn s147nand_5_outerinit() -> i32 {
    unsafe {
        let initres = s147nand_15_nandinit();
        if initres != 0 {
            Kprintf(
                b"s147nand.irx: NAND initialize failed (%d)\n\0".as_ptr(),
                initres,
            );
            return -1;
        }
        let mut semaparam = prussia_iop_kernel::sema::IopSema {
            attr: SA_THPRI,
            option: 0,
            initial: 1,
            max: 1,
        };
        let s = st();
        (*s).g_sema_id_init = CreateSema(&mut semaparam as *mut _ as *const c_void);
        if (*s).g_sema_id_init < 0 {
            create_sema_error((*s).g_sema_id_init);
            return -1;
        }
        s147nand_6_checkformat();
        0
    }
}

/// `s147nand_6_checkformat` (export 6).
#[no_mangle]
pub extern "C" fn s147nand_6_checkformat() {
    unsafe {
        let mut state: i32 = 0;
        let nandinf = s147nand_16_getnandinfo();
        let h = hdr();
        s147nand_20_nand_read_dma(
            h as *mut c_void,
            0,
            0,
            core::mem::size_of::<S147NandHeader>() as i32,
        );
        if strncmp((*h).m_sig.as_ptr(), b"S147NAND\0".as_ptr(), 9) != 0 {
            Kprintf(cf_fmt(0));
            Kprintf(cf_fmt(1));
            return;
        }
        Kprintf(cf_fmt(2), (*h).m_bootsector_ver_1, (*h).m_bootsector_ver_2);
        if ((*h).m_bootsector_ver_1 as u32) < 2 {
            Kprintf(cf_fmt(3));
        } else {
            Kprintf(cf_fmt(4), (*h).m_nand_desc.as_ptr());
            CpuSuspendIntr(&mut state);
            (*nandinf).m_page_size_noecc = (*h).m_page_size_noecc;
            (*nandinf).m_page_size_withecc = (*h).m_page_size_withecc;
            (*nandinf).m_pages_per_block = (*h).m_pages_per_block;
            (*nandinf).m_block_size = (*h).m_block_size;
            (*nandinf).m_page_count = (*h).m_block_size * (*h).m_pages_per_block;
            CpuResumeIntr(state);
        }
        Kprintf(
            cf_fmt(5),
            (*nandinf).m_page_size_noecc,
            (*nandinf).m_page_size_withecc - (*nandinf).m_page_size_noecc,
        );
        Kprintf(cf_fmt(6), (*nandinf).m_pages_per_block);
        Kprintf(cf_fmt(7), (*nandinf).m_block_size);
        Kprintf(cf_fmt(8), (*nandinf).m_page_count);
        Kprintf(cf_fmt(1));
    }
}

/// `checkformat` format strings, materialized in one place.
static CF_FMTS: [&[u8]; 9] = [
    b"s147nand.irx: Unformatted device\n\0",
    b"\n\0",
    b"s147nand.irx: BootSector format version = %d.%d\n\0",
    b"s147nand.irx: Old version format, 256MB-NAND only\n\0",
    b"s147nand.irx: %-.32s\n\0",
    b"s147nand.irx: PageSize    = %d + %d (Bytes)\n\0",
    b"s147nand.irx: Pages/Block = %d (Pages)\n\0",
    b"s147nand.irx: BlockSize   = %d (Blocks)\n\0",
    b"s147nand.irx: PageSize    = %d (Pages)\n\0",
];

#[inline(never)]
fn cf_fmt(i: usize) -> *const u8 {
    core::hint::black_box(CF_FMTS[i].as_ptr())
}

/// `do_update_acdelay`.
fn do_update_acdelay() {
    unsafe {
        let h = hdr();
        Kprintf(
            b"s147nand.irx: Update Acdelay\n\0".as_ptr(),
            (*h).m_bootsector_ver_1,
            (*h).m_bootsector_ver_2,
        );
        DelayThread(10000);
        if ((*h).m_bootsector_ver_1 as u32) < 2 {
            Kprintf(b"s147nand.irx: Old version format, no update\n\0".as_ptr());
            DelayThread(10000);
            return;
        }
        let mut state: i32 = 0;
        if (*h).m_acmem_delay_val == 0 || (*h).m_acmem_delay_val as i32 == -1 {
            Kprintf(
                b"s147nand.irx: AcMem = 0x%08x (Default)\n\0".as_ptr(),
                (*h).m_acmem_delay_val,
            );
        } else {
            CpuSuspendIntr(&mut state);
            SetAcMemDelayReg((*h).m_acmem_delay_val);
            CpuResumeIntr(state);
            Kprintf(
                b"s147nand.irx: AcMem = 0x%08x (DMA=%d, Read=%d, Write=%d)\n\0".as_ptr(),
                (*h).m_acmem_delay_val,
                (((*h).m_acmem_delay_val & 0xF000000) >> 24) + 1,
                ((((*h).m_acmem_delay_val & 0xF0) as u8 >> 4) + 1) as u32,
                ((*h).m_acmem_delay_val & 0xF) + 1,
            );
        }
        DelayThread(10000);
        if (*h).m_acio_delay_val == 0 || (*h).m_acio_delay_val as i32 == -1 {
            Kprintf(
                b"s147nand.irx: AcIo  = 0x%08x (Default)\n\0".as_ptr(),
                (*h).m_acio_delay_val,
            );
        } else {
            CpuSuspendIntr(&mut state);
            SetAcIoDelayReg((*h).m_acio_delay_val);
            CpuResumeIntr(state);
            Kprintf(
                b"s147nand.irx: AcIo  = 0x%08x (DMA=%d, Read=%d, Write=%d)\n\0".as_ptr(),
                (*h).m_acio_delay_val,
                (((*h).m_acio_delay_val & 0xF000000) >> 24) + 1,
                ((((*h).m_acio_delay_val & 0xF0) as u8 >> 4) + 1) as u32,
                ((*h).m_acio_delay_val & 0xF) + 1,
            );
        }
        DelayThread(10000);
        Kprintf(b"\n\0".as_ptr());
        DelayThread(10000);
    }
}

/// `do_nand_sector_rw`.
unsafe fn do_nand_sector_rw(ptr: *mut c_void, pageoffs: i32, byteoffs: i32, size: i32) -> i32 {
    let s = st();
    WaitSema((*s).g_sema_id_init);
    let dma;
    if (ptr as usize & 3) != 0 || (byteoffs & 3) != 0 || (size & 3) != 0 {
        dma = s147nand_20_nand_read_dma(
            (*s).g_nand_unaligned_buf,
            s147nand_14_translate_pageoffs(pageoffs),
            0,
            (*s147nand_16_getnandinfo()).m_page_size_noecc,
        );
        memcpy(
            ptr as *mut u8,
            ((*s).g_nand_unaligned_buf as *mut u8).add(byteoffs as usize),
            size as usize,
        );
    } else {
        dma = s147nand_20_nand_read_dma(
            ptr,
            s147nand_14_translate_pageoffs(pageoffs),
            byteoffs,
            size,
        );
    }
    SignalSema((*s).g_sema_id_init);
    dma
}

/// `s147nand_7_multi_read_dma` (export 7).
#[no_mangle]
pub extern "C" fn s147nand_7_multi_read_dma(ptr: *mut c_void, pageoffs: i32, pagecnt: i32) -> i32 {
    unsafe {
        let s = st();
        let mut retres = 0;
        WaitSema((*s).g_sema_id_init);
        let mut i = 0;
        while i < pagecnt {
            let page_size = (*s147nand_16_getnandinfo()).m_page_size_noecc;
            retres = s147nand_20_nand_read_dma(
                (ptr as *mut u8).add((((page_size >> 2) << 2) * i) as usize) as *mut c_void,
                s147nand_14_translate_pageoffs(pageoffs + i),
                0,
                page_size,
            );
            if retres != 0 {
                return retres;
            }
            i += 1;
        }
        SignalSema((*s).g_sema_id_init);
        retres
    }
}

/// `s147nand_8_multi_write_dma` (export 8).
#[no_mangle]
pub extern "C" fn s147nand_8_multi_write_dma(ptr: *mut c_void, pageoffs: i32, pagecnt: i32) -> i32 {
    unsafe {
        let mut retres = 0;
        let mut i = 0;
        while i < pagecnt {
            let page_size = (*s147nand_16_getnandinfo()).m_page_size_noecc;
            retres = s147nand_22_nand_write_dma(
                (ptr as *mut u8).add((((page_size >> 2) << 2) * i) as usize) as *mut c_void,
                s147nand_14_translate_pageoffs(pageoffs + i),
                0,
                page_size,
            );
            if retres != 0 {
                return retres;
            }
            i += 1;
        }
        retres
    }
}

/// `s147nand_9_get_nand_partition` (export 9).
#[no_mangle]
pub extern "C" fn s147nand_9_get_nand_partition(part: i32) -> i32 {
    unsafe {
        let h = hdr();
        if part == 8 {
            return (*h).m_nand_partition_8_info.m_offset;
        }
        if part >= 0 && part < 8 {
            return (*h).m_nand_partition_info[part as usize].m_offset;
        }
        0
    }
}

/// `get_nand_partition_offset`.
fn get_nand_partition_offset(part: i32) -> i32 {
    unsafe {
        let h = hdr();
        s147nand_9_get_nand_partition(part) * (*h).m_pages_per_block
    }
}

/// `s147nand_10_get_nand_partition_size` (export 10).
#[no_mangle]
pub extern "C" fn s147nand_10_get_nand_partition_size(part: i32) -> i32 {
    unsafe {
        let h = hdr();
        if part == 8 {
            return (*h).m_nand_partition_8_info.m_size;
        }
        if part >= 0 && part < 8 {
            return (*h).m_nand_partition_info[part as usize].m_size;
        }
        0
    }
}

unsafe fn nand_mdev_open_special(f: *mut IopFile, name: *const u8) -> i32 {
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    (*f).privdata = AllocSysMemory(
        ALLOC_FIRST,
        core::mem::size_of::<MdevPrivdata>() as i32,
        core::ptr::null_mut(),
    );
    CpuResumeIntr(state);
    if (*f).privdata.is_null() {
        Kprintf(b"s147nand.irx: AllocSysMemory failed (9:Open)\n\0".as_ptr());
        return -ENOENT;
    }
    let privdat = (*f).privdata as *mut MdevPrivdata;
    memset(privdat as *mut u8, 0, core::mem::size_of::<MdevPrivdata>());
    (*privdat).m_seek_cur = 0;
    let h = hdr();
    if strcmp(name, b"watchdog-enable\0".as_ptr()) == 0 {
        s147nand_18_enable_nand_watchdog();
        (*privdat).m_flags = 0;
        (*privdat).m_seek_max = 0;
        (*privdat).m_partition_offset = 0;
        (*privdat).m_seek_cur = 0;
        Kprintf(b"s147nand.irx: WatchDogTimer Enable\n\0".as_ptr());
        DelayThread(10000);
    } else if strcmp(name, b"acdelay\0".as_ptr()) == 0 {
        do_update_acdelay();
        (*privdat).m_flags = 0;
        (*privdat).m_seek_max = 0;
        (*privdat).m_partition_offset = 0;
        (*privdat).m_seek_cur = 0;
    } else if strcmp(name, b"seccode\0".as_ptr()) == 0 {
        (*privdat).m_flags = 0x10000;
        (*privdat).m_seek_max = 2;
        (*privdat).m_partition_offset = 0;
        (*privdat).m_seek_cur = 0;
    } else if strcmp(name, b"videomode\0".as_ptr()) == 0 {
        (*privdat).m_flags = 0x40000;
        (*privdat).m_seek_max = 4;
        (*privdat).m_partition_offset = 0;
        (*privdat).m_seek_cur = 0;
    } else if strcmp(name, b"info\0".as_ptr()) == 0 {
        (*privdat).m_flags = 0x100000;
        (*privdat).m_seek_max = 2048;
        (*privdat).m_partition_offset =
            (s147nand_9_get_nand_partition(8) - 1) * (*h).m_pages_per_block;
        (*privdat).m_seek_cur = 0;
    } else if strcmp(name, b"romwrite-tmp\0".as_ptr()) == 0 {
        (*privdat).m_flags = 0x3000000;
        (*privdat).m_seek_max = 0;
        (*privdat).m_partition_offset = s147nand_9_get_nand_partition(8) * (*h).m_pages_per_block;
        (*privdat).m_seek_cur = 0;
    } else {
        CpuSuspendIntr(&mut state);
        FreeSysMemory((*f).privdata);
        CpuResumeIntr(state);
        return -ENOENT;
    }
    0
}

unsafe fn nand_mdev_read_special(f: *mut IopFile, ptr: *mut c_void, size: i32) -> i32 {
    let privdata = (*f).privdata as *mut MdevPrivdata;
    if ((*privdata).m_flags & 0x10000) != 0 {
        return do_nand_copy_seccode_from_buf(f, ptr, size);
    }
    if ((*privdata).m_flags & 0x40000) != 0 {
        return do_nand_copy_videomode_from_buf(f, ptr, size);
    }
    if ((*privdata).m_flags & 0x100000) != 0 {
        let retres1 = do_nand_sector_rw(ptr, (*privdata).m_partition_offset, (*privdata).m_seek_cur, size);
        if retres1 < 0 {
            return retres1;
        }
        (*privdata).m_seek_cur += size;
        return size;
    }
    if ((*privdata).m_flags & 0x1000000) != 0 {
        let retres1 = do_nand_sector_rw(ptr, (*privdata).m_partition_offset, (*privdata).m_seek_cur, size);
        if retres1 < 0 {
            return retres1;
        }
        (*privdata).m_seek_cur += size;
        return size;
    }
    -ENOENT
}

unsafe fn nand_mdev_write_special(f: *mut IopFile, ptr: *mut c_void, size: i32) -> i32 {
    let h = hdr();
    let privdata = (*f).privdata as *mut MdevPrivdata;
    let xsz = (*h).m_nand_partition_8_info.m_size
        * (*h).m_pages_per_block
        * (*h).m_page_size_noecc;
    if ((*privdata).m_flags & 0x1000000) == 0 {
        return -EINVAL;
    }
    if xsz < (*privdata).m_seek_cur + size {
        Kprintf(
            b"s147nand.irx: Out of rewritable partition, lseek(%d) > max(%d)\n\0".as_ptr(),
            (*privdata).m_seek_cur + size,
            xsz,
        );
        return -EFBIG;
    }
    if ((*privdata).m_flags & 0x2000000) != 0 {
        let mut retres1 = 0;
        let mut i = 0;
        while i < (*h).m_nand_partition_8_info.m_size {
            retres1 = s147nand_11_erasetranslatepageoffs(s147nand_27_blocks2pages(
                i + (*h).m_nand_partition_8_info.m_offset,
            ));
            i += 1;
        }
        (*privdata).m_flags &= !0x2000000;
        if retres1 != 0 {
            return retres1;
        }
    }
    let ps = (*h).m_page_size_noecc;
    let cur_page = match (*privdata).m_seek_cur.checked_div(ps) {
        Some(v) => v,
        None => trap(),
    };
    let size_pages = match size.checked_div(ps) {
        Some(v) => v,
        None => trap(),
    };
    let retres1 = s147nand_8_multi_write_dma(
        ptr,
        cur_page + (*privdata).m_partition_offset,
        size_pages,
    );
    if retres1 < 0 {
        return retres1;
    }
    (*privdata).m_seek_cur += size;
    (*privdata).m_seek_max = (*privdata).m_seek_cur;
    size
}

unsafe fn do_nand_copy_seccode_from_buf(f: *mut IopFile, ptr: *mut c_void, size: i32) -> i32 {
    let h = hdr();
    let privdata = (*f).privdata as *mut MdevPrivdata;
    if (*privdata).m_seek_cur >= (*privdata).m_seek_max {
        return 0;
    }
    let xsize = if (*privdata).m_seek_max >= (*privdata).m_seek_cur + size {
        size
    } else {
        (*privdata).m_seek_max - (*privdata).m_seek_cur
    };
    memcpy(
        ptr as *mut u8,
        (*h).m_nand_seccode.as_ptr().add((*privdata).m_seek_cur as usize),
        xsize as usize,
    );
    (*privdata).m_seek_cur += xsize;
    xsize
}

unsafe fn do_nand_copy_videomode_from_buf(f: *mut IopFile, ptr: *mut c_void, size: i32) -> i32 {
    let h = hdr();
    let privdata = (*f).privdata as *mut MdevPrivdata;
    if (*privdata).m_seek_cur >= (*privdata).m_seek_max {
        return 0;
    }
    let xsize = if (*privdata).m_seek_max >= (*privdata).m_seek_cur + size {
        size
    } else {
        (*privdata).m_seek_max - (*privdata).m_seek_cur
    };
    memcpy(
        ptr as *mut u8,
        ((*h).m_nand_vidmode.as_ptr() as *const u8).add(4 * (*privdata).m_seek_cur as usize),
        xsize as usize,
    );
    (*privdata).m_seek_cur += xsize;
    xsize
}

/// `s147nand_11_erasetranslatepageoffs` (export 11).
#[no_mangle]
pub extern "C" fn s147nand_11_erasetranslatepageoffs(pageoffs: i32) -> i32 {
    s147nand_24_eraseoffset(s147nand_14_translate_pageoffs(pageoffs))
}

/// `s147nand_12_load_logaddrtable` (export 12).
#[no_mangle]
pub extern "C" fn s147nand_12_load_logaddrtable() -> i32 {
    unsafe {
        let mut hdr_local = AlignedHeader(S147NandHeader::zeroed());
        let state_ptr = core::ptr::addr_of_mut!(hdr_local.0);
        s147nand_20_nand_read_dma(
            state_ptr as *mut c_void,
            0,
            0,
            core::mem::size_of::<S147NandHeader>() as i32,
        );
        let h = state_ptr;
        if strncmp((*h).m_sig.as_ptr(), b"S147NAND\0".as_ptr(), 9) != 0 {
            Kprintf(b"s147nand.irx: Unformatted device error.\n\0".as_ptr());
            return -19;
        }
        let s = st();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*s).g_logical_addr_tbl = AllocSysMemory(
            ALLOC_FIRST,
            core::mem::size_of::<u16>() as i32 * (*h).m_block_size,
            core::ptr::null_mut(),
        ) as *mut u16;
        CpuResumeIntr(state);
        s147nand_19_logaddr_read(
            (*s).g_logical_addr_tbl,
            1,
            core::mem::size_of::<u16>() as i32 * (*h).m_block_size,
        );
        CpuSuspendIntr(&mut state);
        (*s).g_nand_unaligned_buf = AllocSysMemory(
            ALLOC_FIRST,
            (*s147nand_16_getnandinfo()).m_page_size_noecc,
            core::ptr::null_mut(),
        );
        CpuResumeIntr(state);
        if (*s).g_nand_unaligned_buf.is_null() {
            Kprintf(b"s147nand.irx: AllocSysMemory failed (LogAddrTable)\n\0".as_ptr());
            return -1;
        }
        0
    }
}

/// `s147nand_13_translate_blockoffs` (export 13).
#[no_mangle]
pub extern "C" fn s147nand_13_translate_blockoffs(blockoffs: i32) -> i32 {
    unsafe {
        let s = st();
        if blockoffs <= 0 || blockoffs >= (*s147nand_16_getnandinfo()).m_block_size {
            Kprintf(
                b"s147nand.irx: Invalid logical block address %d\n\0".as_ptr(),
                blockoffs,
            );
            return -1470010;
        }
        if (*s).g_nand_unaligned_buf.is_null() {
            let logaddrtable = s147nand_12_load_logaddrtable();
            if logaddrtable < 0 {
                return logaddrtable;
            }
        }
        let tbladdr = *(*s).g_logical_addr_tbl.add(blockoffs as usize) as i32;
        match tbladdr {
            0xAAAA => blockoffs,
            0xCCCC | 0xEEEE => -1470010,
            _ => tbladdr,
        }
    }
}

/// `s147nand_14_translate_pageoffs` (export 14).
#[no_mangle]
pub extern "C" fn s147nand_14_translate_pageoffs(pageoffs: i32) -> i32 {
    let h = hdr();
    let tblockoffs = s147nand_13_translate_blockoffs(s147nand_28_pages2blocks(pageoffs));
    if tblockoffs == -1470010 {
        return -1470010;
    }
    unsafe {
        let ppb = (*h).m_pages_per_block;
        let rem = match pageoffs.checked_rem(ppb) {
            Some(v) => v,
            None => trap(),
        };
        s147nand_27_blocks2pages(tblockoffs) + rem
    }
}

/// `dev9_intr_handler`.
extern "C" fn dev9_intr_handler(_unusd: *mut c_void) -> i32 {
    unsafe {
        iWakeupThread((*st()).g_thid);
    }
    1
}

/// `s147nand_15_nandinit` (export 15).
#[no_mangle]
pub extern "C" fn s147nand_15_nandinit() -> i32 {
    unsafe {
        DisableIntr(IOP_IRQ_DMA_DEV9);
        ReleaseIntrHandler(IOP_IRQ_DMA_DEV9, core::ptr::null(), core::ptr::null_mut());
        RegisterIntrHandler(
            IOP_IRQ_DMA_DEV9,
            1,
            dev9_intr_handler as *const c_void,
            core::ptr::null_mut(),
        );
        EnableIntr(IOP_IRQ_DMA_DEV9);
        sceDisableDMAChannel(IOP_DMAC_DEV9);
        sceSetDMAPriority(IOP_DMAC_DEV9, 7);
        sceEnableDMAChannel(IOP_DMAC_DEV9);
        ssbus2_ind_b_address(0xB400_0008);
        let mut semaparam = prussia_iop_kernel::sema::IopSema {
            attr: SA_THPRI,
            option: 0,
            initial: 1,
            max: 1,
        };
        let s = st();
        (*s).g_sema_id_nand = CreateSema(&mut semaparam as *mut _ as *const c_void);
        if (*s).g_sema_id_nand >= 0 {
            return 0;
        }
        nandinit_error((*s).g_sema_id_nand);
        -1
    }
}

/// `nand_Init` error print, kept out of line for HI16/LO16 pairing.
#[inline(never)]
fn nandinit_error(id: i32) {
    unsafe {
        printf(b"nand_Init: CreateSema error (%d)\n\0".as_ptr(), id);
    }
}

/// `s147nand_16_getnandinfo` (export 16).
#[no_mangle]
pub extern "C" fn s147nand_16_getnandinfo() -> *mut S147NandInfo {
    unsafe { core::ptr::addr_of_mut!((*st()).g_nand_info) }
}

/// `s147nand_17_get_sema` (export 17).
#[no_mangle]
pub extern "C" fn s147nand_17_get_sema() -> i32 {
    unsafe { (*st()).g_sema_id_nand }
}

/// `s147nand_18_enable_nand_watchdog` (export 18).
#[no_mangle]
pub extern "C" fn s147nand_18_enable_nand_watchdog() {
    unsafe {
        (*st()).g_nand_watchdog_enabled = 1;
    }
}

/// `s147nand_19_logaddr_read` (export 19).
#[no_mangle]
pub extern "C" fn s147nand_19_logaddr_read(tbl: *mut u16, pageoffs: i32, bytecnt: i32) -> i32 {
    let pagecnt = s147nand_30_bytes2pagesnoeccround(bytecnt);
    let mut i = 0;
    while i < pagecnt {
        let retres = s147nand_20_nand_read_dma(
            unsafe { tbl.add((((nand_info_page_size() >> 2) << 1) * i) as usize) as *mut c_void },
            pageoffs + i,
            0,
            nand_info_page_size(),
        );
        if retres != 0 {
            return retres;
        }
        i += 1;
    }
    0
}

/// `g_nand_info.m_page_size_noecc`.
fn nand_info_page_size() -> i32 {
    unsafe { (*s147nand_16_getnandinfo()).m_page_size_noecc }
}

/// `s147nand_20_nand_read_dma` (export 20).
#[no_mangle]
pub extern "C" fn s147nand_20_nand_read_dma(
    ptr: *mut c_void,
    pageoffs: i32,
    byteoffs: i32,
    bytecnt: i32,
) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let retres = nand_lowlevel_read_dma(ptr, pageoffs, byteoffs, bytecnt);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_21_nand_read_pio` (export 21).
#[no_mangle]
pub extern "C" fn s147nand_21_nand_read_pio(
    ptr: *mut c_void,
    pageoffs: i32,
    byteoffs: i32,
    bytecnt: i32,
) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let retres = nand_lowlevel_read_pio(ptr, pageoffs, byteoffs, bytecnt);
        CpuResumeIntr(state);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_22_nand_write_dma` (export 22).
#[no_mangle]
pub extern "C" fn s147nand_22_nand_write_dma(
    ptr: *mut c_void,
    pageoffs: i32,
    byteoffs: i32,
    bytecnt: i32,
) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let retres = nand_lowlevel_write_dma(ptr, pageoffs, byteoffs, bytecnt);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_23_nand_write_pio` (export 23).
#[no_mangle]
pub extern "C" fn s147nand_23_nand_write_pio(
    ptr: *mut c_void,
    pageoffs: i32,
    byteoffs: i32,
    bytecnt: i32,
) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let retres = nand_lowlevel_write_pio(ptr, pageoffs, byteoffs, bytecnt);
        CpuResumeIntr(state);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_24_eraseoffset` (export 24).
#[no_mangle]
pub extern "C" fn s147nand_24_eraseoffset(pageoffs: i32) -> i32 {
    unsafe {
        let s = st();
        let info = s147nand_16_getnandinfo();
        let mut val1: u8 = 0;
        let mut val2: u8 = 0;
        s147nand_21_nand_read_pio(
            &mut val1 as *mut u8 as *mut c_void,
            s147nand_27_blocks2pages(s147nand_28_pages2blocks(pageoffs)) + 0,
            (*info).m_page_size_noecc,
            1,
        );
        s147nand_21_nand_read_pio(
            &mut val2 as *mut u8 as *mut c_void,
            s147nand_27_blocks2pages(s147nand_28_pages2blocks(pageoffs)) + 1,
            (*info).m_page_size_noecc,
            1,
        );
        if val1 != 255 || val2 != 255 {
            return -1470020;
        }
        WaitSema((*s).g_sema_id_nand);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let retres = nand_lowlevel_blockerase(pageoffs);
        CpuResumeIntr(state);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_25_nand_blockerase` (export 25).
#[no_mangle]
pub extern "C" fn s147nand_25_nand_blockerase(pageoffs: i32) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let retres = nand_lowlevel_blockerase(pageoffs);
        CpuResumeIntr(state);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

/// `s147nand_26_nand_readid` (export 26).
#[no_mangle]
pub extern "C" fn s147nand_26_nand_readid(ptr: *mut c_void) -> i32 {
    unsafe {
        let s = st();
        WaitSema((*s).g_sema_id_nand);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let retres = nand_lowlevel_readid(ptr);
        CpuResumeIntr(state);
        SignalSema((*s).g_sema_id_nand);
        retres
    }
}

// ---- low-level NAND access --------------------------------------------

unsafe fn nand_lowlevel_read_dma(ptr: *mut c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32 {
    let s = st();
    let info = s147nand_16_getnandinfo();
    if pageoffs < 0 || pageoffs >= (*info).m_page_count {
        return -1470010;
    }
    if byteoffs < 0 || byteoffs >= (*info).m_page_size_withecc {
        return -1470010;
    }
    if bytecnt < 4 || (*info).m_page_size_withecc < byteoffs + bytecnt {
        return -1470010;
    }
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0);
    io_wr(IO_CMD_OFFS, byteoffs as u8);
    io_wr(IO_CMD_OFFS, ((byteoffs as u16 & 0xF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, pageoffs as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs as u16 & 0xFF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs & 0xFF0000) >> 16) as u8);
    io_wr(IO_CMD_SEL, 0x30);
    CpuResumeIntr(state);
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    CpuSuspendIntr(&mut state);
    mem_wr(MEM_SECURITY_UNLOCK_UNLOCK, 0);
    sceSetSliceDMA(IOP_DMAC_DEV9, ptr, (bytecnt >> 2) as u32, 1, 0);
    (*s).g_thid = GetThreadId();
    CpuResumeIntr(state);
    sceStartDMA(IOP_DMAC_DEV9);
    SleepThread();
    io_wr(IO_CMD_ENABLE, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    0
}

unsafe fn nand_lowlevel_read_pio(ptr: *mut c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32 {
    let s = st();
    let info = s147nand_16_getnandinfo();
    if pageoffs < 0 || pageoffs >= (*info).m_page_count {
        return -1470010;
    }
    if byteoffs < 0 || byteoffs >= (*info).m_page_size_withecc {
        return -1470010;
    }
    if bytecnt <= 0 || (*info).m_page_size_withecc < byteoffs + bytecnt {
        return -1470010;
    }
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0);
    io_wr(IO_CMD_OFFS, byteoffs as u8);
    io_wr(IO_CMD_OFFS, ((byteoffs as u16 & 0xF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, pageoffs as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs as u16 & 0xFF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs & 0xFF0000) >> 16) as u8);
    io_wr(IO_CMD_SEL, 0x30);
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    let mut i = 0;
    while i < bytecnt {
        *(ptr as *mut u8).add(i as usize) = io_rd(IO_OUTBYTE);
        i += 1;
    }
    io_wr(IO_CMD_ENABLE, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    0
}

unsafe fn nand_lowlevel_write_dma(ptr: *mut c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32 {
    let s = st();
    let info = s147nand_16_getnandinfo();
    if pageoffs < 0 || pageoffs >= (*info).m_page_count {
        return -1470010;
    }
    if byteoffs < 0 || byteoffs >= (*info).m_page_size_withecc {
        return -1470010;
    }
    if bytecnt < 4 || (*info).m_page_size_withecc < byteoffs + bytecnt {
        return -1470010;
    }
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    io_wr(IO_WRITE_CMD_UNLOCK, 0xA5);
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0x80);
    io_wr(IO_CMD_OFFS, byteoffs as u8);
    io_wr(IO_CMD_OFFS, ((byteoffs as u16 & 0xF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, pageoffs as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs as u16 & 0xFF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs & 0xFF0000) >> 16) as u8);
    mem_wr(MEM_SECURITY_UNLOCK_UNLOCK, 0);
    sceSetSliceDMA(IOP_DMAC_DEV9, ptr, (bytecnt >> 2) as u32, 1, 1);
    (*s).g_thid = GetThreadId();
    CpuResumeIntr(state);
    sceStartDMA(IOP_DMAC_DEV9);
    SleepThread();
    io_wr(IO_CMD_SEL, 0x10);
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    io_wr(IO_CMD_SEL, 0x70);
    let flgtmp = io_rd(IO_OUTBYTE);
    io_wr(IO_CMD_ENABLE, 0);
    io_wr(IO_WRITE_CMD_UNLOCK, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    if (flgtmp & 0x80) == 0 {
        return -1470030;
    }
    if (flgtmp & 1) != 0 {
        return -1470020;
    }
    0
}

unsafe fn nand_lowlevel_write_pio(ptr: *mut c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32 {
    let s = st();
    let info = s147nand_16_getnandinfo();
    if pageoffs < 0 || pageoffs >= (*info).m_page_count {
        return -1470010;
    }
    if byteoffs < 0 || byteoffs >= (*info).m_page_size_withecc {
        return -1470010;
    }
    if bytecnt <= 0 || (*info).m_page_size_withecc < byteoffs + bytecnt {
        return -1470010;
    }
    io_wr(IO_WRITE_CMD_UNLOCK, 0xA5);
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0x80);
    io_wr(IO_CMD_OFFS, byteoffs as u8);
    io_wr(IO_CMD_OFFS, ((byteoffs as u16 & 0xF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, pageoffs as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs as u16 & 0xFF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs & 0xFF0000) >> 16) as u8);
    let mut i = 0;
    while i < bytecnt {
        io_wr(IO_OUTBYTE, *(ptr as *const u8).add(i as usize));
        i += 1;
    }
    io_wr(IO_CMD_SEL, 0x10);
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    io_wr(IO_CMD_SEL, 0x70);
    let flgtmp = io_rd(IO_OUTBYTE);
    io_wr(IO_CMD_ENABLE, 0);
    io_wr(IO_WRITE_CMD_UNLOCK, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    if (flgtmp & 0x80) == 0 {
        return -1470030;
    }
    if (flgtmp & 1) != 0 {
        return -1470020;
    }
    0
}

unsafe fn nand_lowlevel_blockerase(pageoffs: i32) -> i32 {
    let s = st();
    let info = s147nand_16_getnandinfo();
    if pageoffs < 0 || pageoffs >= (*info).m_page_count {
        return -1470010;
    }
    io_wr(IO_WRITE_CMD_UNLOCK, 0xA5);
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0x60);
    io_wr(IO_CMD_OFFS, (pageoffs & 0xC0) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs as u16 & 0xFF00) >> 8) as u8);
    io_wr(IO_CMD_OFFS, ((pageoffs & 0xFF0000) >> 16) as u8);
    io_wr(IO_CMD_SEL, 0xD0);
    while (io_rd(IO_WAITFLAG) & 1) != 0 {}
    io_wr(IO_CMD_SEL, 0x70);
    let flgtmp = io_rd(IO_OUTBYTE);
    io_wr(IO_CMD_ENABLE, 0);
    io_wr(IO_WRITE_CMD_UNLOCK, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    if (flgtmp & 0x80) == 0 {
        return -1470030;
    }
    if (flgtmp & 1) != 0 {
        return -1470020;
    }
    0
}

unsafe fn nand_lowlevel_readid(ptr: *mut c_void) -> i32 {
    let s = st();
    if ptr.is_null() {
        return -1470010;
    }
    io_wr(IO_CMD_ENABLE, 1);
    io_wr(IO_CMD_SEL, 0x90);
    io_wr(IO_CMD_OFFS, 0);
    let mut i = 0;
    while i < 5 {
        *(ptr as *mut u8).add(i) = io_rd(IO_OUTBYTE);
        i += 1;
    }
    io_wr(IO_CMD_ENABLE, 0);
    if (*s).g_nand_watchdog_enabled == 1 {
        mem_wr(MEM_WATCHDOG_FLAG2, 0);
    }
    0
}

/// `s147nand_27_blocks2pages` (export 27).
#[no_mangle]
pub extern "C" fn s147nand_27_blocks2pages(blocks: i32) -> i32 {
    blocks * nand_info_pages_per_block()
}

/// `g_nand_info.m_pages_per_block`.
fn nand_info_pages_per_block() -> i32 {
    unsafe { (*s147nand_16_getnandinfo()).m_pages_per_block }
}

/// `s147nand_28_pages2blocks` (export 28).
#[no_mangle]
pub extern "C" fn s147nand_28_pages2blocks(pages: i32) -> i32 {
    let ppb = nand_info_pages_per_block();
    match pages.checked_div(ppb) {
        Some(v) => v,
        None => trap(),
    }
}

/// `s147nand_29_pages2blockround` (export 29).
#[no_mangle]
pub extern "C" fn s147nand_29_pages2blockround(pages: i32) -> i32 {
    let ppb = nand_info_pages_per_block();
    let blocks = match pages.checked_div(ppb) {
        Some(v) => v,
        None => trap(),
    };
    let rem = match pages.checked_rem(ppb) {
        Some(v) => v,
        None => trap(),
    };
    blocks + if rem != 0 { 1 } else { 0 }
}

/// `s147nand_30_bytes2pagesnoeccround` (export 30).
#[no_mangle]
pub extern "C" fn s147nand_30_bytes2pagesnoeccround(bytes: i32) -> i32 {
    let ps = nand_info_page_size();
    let pages = match bytes.checked_div(ps) {
        Some(v) => v,
        None => trap(),
    };
    let rem = match bytes.checked_rem(ps) {
        Some(v) => v,
        None => trap(),
    };
    pages + if rem != 0 { 1 } else { 0 }
}

// ---- registration and entry -------------------------------------------

static NAND_MDEV_OPS: IopDeviceOps = IopDeviceOps {
    init: nand_mdev_op_init,
    deinit: nand_mdev_op_deinit,
    format: ret0,
    open: nand_mdev_op_open,
    close: nand_mdev_op_close,
    read: nand_mdev_op_read,
    write: nand_mdev_op_write,
    lseek: nand_mdev_op_lseek,
    ioctl: ret0_ioctl,
    remove: ret0_2a,
    mkdir: ret0_2a,
    rmdir: ret0_2a,
    dopen: ret0_2a,
    dclose: ret0,
    dread: ret0_dread,
    getstat: ret0_getstat,
    chstat: ret0_chstat,
};

/// `do_register_nand_to_mdev`.
fn do_register_nand_to_mdev(drv_name: *const u8, drv_desc: *const u8) -> i32 {
    unsafe {
        if s147nand_5_outerinit() < 0 {
            return -1;
        }
        let mut semaparam = prussia_iop_kernel::sema::IopSema {
            attr: SA_THPRI,
            option: 0,
            initial: 1,
            max: 1,
        };
        let s = st();
        (*s).g_sema_id_dev = CreateSema(&mut semaparam as *mut _ as *const c_void);
        if (*s).g_sema_id_dev < 0 {
            create_sema_error((*s).g_sema_id_dev);
            return -1;
        }
        (*s).g_drv.name = drv_name;
        (*s).g_drv.device_type = IOP_DT_FS;
        (*s).g_drv.version = 0;
        (*s).g_drv.desc = drv_desc;
        (*s).g_drv.ops = &NAND_MDEV_OPS;
        s147mdev_5_delfs(0);
        s147mdev_4_addfs(&mut (*s).g_drv as *mut IopDevice as *mut c_void, 0);
        0
    }
}

extern "C" {
    /// `s147nand` v4.2 export table (defined in asm below).
    static _exp_s147nand: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_s147nand))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Entry-point format strings, materialized in one place so each
/// literal has a single HI16/LO16 pair (srxfixup IRX1).
static MAIN_FMTS: [&[u8]; 3] = [
    b"\ns147nand.irx: System147 NAND-Flash File System Driver v%d.%d\n\0",
    b"s147nand.irx: RegisterLibraryEntries - Failed.\n\0",
    b"s147nand.irx: RegisterLibraryEntries - OK.\n\0",
];

#[inline(never)]
fn main_fmt(i: usize) -> *const u8 {
    core::hint::black_box(MAIN_FMTS[i].as_ptr())
}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    unsafe {
        Kprintf(main_fmt(0), 5, 2);
        let info = s147nand_16_getnandinfo();
        (*info).m_page_size_noecc = 0x800;
        (*info).m_page_size_withecc = 0x840;
        (*info).m_pages_per_block = 0x40;
        (*info).m_block_size = 0x800;
        (*info).m_page_count = 0x20000;
        if do_register_nand_to_mdev(b"nand\0".as_ptr(), b"NAND-Flash\0".as_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            Kprintf(main_fmt(1));
            return MODULE_NO_RESIDENT_END;
        }
        Kprintf(main_fmt(2));
    }
    MODULE_RESIDENT_END
}

// s147nand v4.2 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_s147nand\n",
    "_exp_s147nand:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0402\n",
    ".short 0\n",
    ".ascii \"s147nand\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word s147nand_4_dumpprintinfo\n",
    ".word s147nand_5_outerinit\n",
    ".word s147nand_6_checkformat\n",
    ".word s147nand_7_multi_read_dma\n",
    ".word s147nand_8_multi_write_dma\n",
    ".word s147nand_9_get_nand_partition\n",
    ".word s147nand_10_get_nand_partition_size\n",
    ".word s147nand_11_erasetranslatepageoffs\n",
    ".word s147nand_12_load_logaddrtable\n",
    ".word s147nand_13_translate_blockoffs\n",
    ".word s147nand_14_translate_pageoffs\n",
    ".word s147nand_15_nandinit\n",
    ".word s147nand_16_getnandinfo\n",
    ".word s147nand_17_get_sema\n",
    ".word s147nand_18_enable_nand_watchdog\n",
    ".word s147nand_19_logaddr_read\n",
    ".word s147nand_20_nand_read_dma\n",
    ".word s147nand_21_nand_read_pio\n",
    ".word s147nand_22_nand_write_dma\n",
    ".word s147nand_23_nand_write_pio\n",
    ".word s147nand_24_eraseoffset\n",
    ".word s147nand_25_nand_blockerase\n",
    ".word s147nand_26_nand_readid\n",
    ".word s147nand_27_blocks2pages\n",
    ".word s147nand_28_pages2blocks\n",
    ".word s147nand_29_pages2blockround\n",
    ".word s147nand_30_bytes2pagesnoeccround\n",
    ".word 0\n",
);
