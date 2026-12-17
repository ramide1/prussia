//! `ROMWRITE` IOP module (ps2sdk `iop/arcade/romwrite` port, v7.1):
//! System 147 NAND ROM writer. Erases/formats the NAND, writes
//! `atfile[0..7]` / `atfile9:info` images, builds the boot sector and
//! logical-address table, lists files and blinks the LED. The module has
//! no export table (upstream has none); `_start` parses the command line
//! and spawns the writer thread.
//!
//! Transliteration of `romwrite.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: `USER_PRINTF`/`STATUS_PRINTF` are `Kprintf` (the
//! upstream "Unofficial" defines); `sprintf` for the `atfile%d.147` path
//! is a small local decimal formatter; libc string/memory helpers are
//! local implementations with bounded copies where upstream can
//! overflow; MMIO is volatile.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_lseek, io_open, io_read, AllocSysMemory, CreateThread, CpuResumeIntr,
    CpuSuspendIntr, DelayThread, FreeSysMemory, StartThread, Kprintf,
};
use prussia_iop_rt::imports::{
    s147nand_10_get_nand_partition_size,
    s147nand_11_erasetranslatepageoffs, s147nand_12_load_logaddrtable,
    s147nand_13_translate_blockoffs, s147nand_16_getnandinfo, s147nand_22_nand_write_dma,
    s147nand_24_eraseoffset, s147nand_25_nand_blockerase, s147nand_26_nand_readid,
    s147nand_27_blocks2pages, s147nand_28_pages2blocks, s147nand_29_pages2blockround,
    s147nand_30_bytes2pagesnoeccround, s147nand_6_checkformat,
    s147nand_7_multi_read_dma, s147nand_8_multi_write_dma, s147nand_9_get_nand_partition,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("ROMWRITE", 7, 1);

/// `O_RDONLY`.
const O_RDONLY: i32 = 1;
/// `SEEK_SET`.
const SEEK_SET: i32 = 0;
/// `SEEK_END`.
const SEEK_END: i32 = 2;
/// `ALLOC_FIRST`.
const ALLOC_FIRST: i32 = 0;
/// `TH_C`.
const TH_C: u32 = 0x0200_0000;

// ---- System 147 MMIO ---------------------------------------------------

/// `s147_dev9_mem_mmio` base.
const S147_MEM_MMIO: u32 = 0xB000_0000;
const MEM_LED: u32 = 1;
const MEM_WATCHDOG_FLAG2: u32 = 5;
const MEM_SECURITY_UNLOCK_SET1: u32 = 12;
const MEM_SECURITY_UNLOCK_SET2: u32 = 13;

#[inline]
fn mem_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((S147_MEM_MMIO + offs) as *const u8) }
}

#[inline]
fn mem_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((S147_MEM_MMIO + offs) as *mut u8, value) }
}

// ---- s147nand.h mirrors ------------------------------------------------

/// `s147nand_info_t`.
#[repr(C)]
struct S147NandInfo {
    m_page_size_noecc: i32,
    m_page_size_withecc: i32,
    m_pages_per_block: i32,
    m_block_size: i32,
    m_page_count: i32,
}

/// `s147nand_header_part_t`.
#[repr(C)]
#[derive(Clone, Copy)]
struct S147NandHeaderPart {
    m_offset: i32,
    m_size: i32,
}

/// `s147nand_header_t` (160 bytes).
#[repr(C)]
struct S147NandHeader {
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

/// `s147nand_direntry_t`.
#[repr(C)]
struct S147NandDirentry {
    m_name: [u8; 16],
    m_unk: u32,
    m_type: u8,
    m_pad: [u8; 3],
    m_size: u32,
    m_offset: u32,
}

/// `s147nand_dir_t`.
#[repr(C)]
struct S147NandDir {
    m_sig: [u8; 8],
    m_ver: u16,
    m_unk0: [u8; 6],
    m_entrycnt: u32,
    m_unk1: u32,
    m_unk2: u32,
    m_unk3: u32,
    m_direntry: [S147NandDirentry; 63],
}

/// `nand_id_desc_info_t`.
#[repr(C)]
struct NandIdDescInfo {
    m_id: [u32; 5],
    m_nand_name: *const u8,
    m_nand_desc: *const u8,
    m_page_size_noecc: i32,
    m_page_size_withecc: i32,
    m_pages_per_block: i32,
    m_block_size: i32,
}

/// `g_nand_type_info` (wrapped so the raw string pointers can live in a
/// `static`).
struct NandTable([NandIdDescInfo; 4]);

// SAFETY: the table is immutable; the string pointers point at 'static
// literals.
unsafe impl Sync for NandTable {}

static G_NAND_TYPE_INFO: NandTable = NandTable([
    NandIdDescInfo {
        m_id: [0xEC, 0xDA, 0xFFFF_FFFF, 0x15, 0xFFFF_FFFF],
        m_nand_name: b"SAMSUNG K9F2G08U0M\0".as_ptr(),
        m_nand_desc: b"8bit width, 256MBytes\0".as_ptr(),
        m_page_size_noecc: 0x800,
        m_page_size_withecc: 0x840,
        m_pages_per_block: 0x40,
        m_block_size: 0x800,
    },
    NandIdDescInfo {
        m_id: [0xEC, 0xDC, 0x10, 0x95, 0x54],
        m_nand_name: b"SAMSUNG K9F4G08U0M\0".as_ptr(),
        m_nand_desc: b"8bit width, 512MBytes\0".as_ptr(),
        m_page_size_noecc: 0x800,
        m_page_size_withecc: 0x840,
        m_pages_per_block: 0x40,
        m_block_size: 0x1000,
    },
    NandIdDescInfo {
        m_id: [0xEC, 0xD3, 0x51, 0x95, 0x58],
        m_nand_name: b"SAMSUNG K9K8G08U0M\0".as_ptr(),
        m_nand_desc: b"8bit width, 1GBytes\0".as_ptr(),
        m_page_size_noecc: 0x800,
        m_page_size_withecc: 0x840,
        m_pages_per_block: 0x40,
        m_block_size: 0x2000,
    },
    NandIdDescInfo {
        m_id: [0; 5],
        m_nand_name: core::ptr::null(),
        m_nand_desc: core::ptr::null(),
        m_page_size_noecc: 0,
        m_page_size_withecc: 0,
        m_pages_per_block: 0,
        m_block_size: 0,
    },
]);

// ---- module state ------------------------------------------------------

/// Size of the partition buffer (`romwrite_part_buf_` union).
const PARTBUF_SIZE: usize = 0x20000;

/// 16-byte-aligned partition buffer (union of byte buffer, header,
/// directory and direntries - accessed through pointer casts).
#[repr(C, align(16))]
struct PartBuf([u8; PARTBUF_SIZE]);

struct State {
    g_secr_code: [u8; 2],
    g_curflag: i32,
    g_boot_video_mode: i32,
    g_page_buf: *mut u8,
    g_badblock_count: i32,
    g_product_code_tmp: [u8; 32],
    g_blockinfo_str_buf: *mut u8,
    g_blockinfo_dat_buf: *mut u16,
    g_device_info: *const NandIdDescInfo,
    g_atfile_part_image: [[u8; 0x100]; 8],
    g_atfile_info_image: [u8; 0x100],
    g_atfile_147_dir: [u8; 0x100],
    g_nand_partbuf: PartBuf,
}

static mut STATE: State = State {
    g_secr_code: [0; 2],
    g_curflag: 0,
    g_boot_video_mode: 0,
    g_page_buf: core::ptr::null_mut(),
    g_badblock_count: 0,
    g_product_code_tmp: [0; 32],
    g_blockinfo_str_buf: core::ptr::null_mut(),
    g_blockinfo_dat_buf: core::ptr::null_mut(),
    g_device_info: core::ptr::null(),
    g_atfile_part_image: [[0; 0x100]; 8],
    g_atfile_info_image: [0; 0x100],
    g_atfile_147_dir: [0; 0x100],
    g_nand_partbuf: PartBuf([0; PARTBUF_SIZE]),
};

#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

/// Base of the partition buffer.
fn partbuf() -> *mut u8 {
    unsafe { core::ptr::addr_of_mut!((*st()).g_nand_partbuf.0) as *mut u8 }
}

/// Partition buffer as a boot header.
fn partbuf_hdr() -> *mut S147NandHeader {
    partbuf() as *mut S147NandHeader
}

/// Partition buffer as a directory header.
fn partbuf_dir() -> *mut S147NandDir {
    partbuf() as *mut S147NandDir
}

/// Partition buffer as directory entries.
fn partbuf_direntry(i: usize) -> *mut S147NandDirentry {
    unsafe { (partbuf() as *mut S147NandDirentry).add(i) }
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

/// `Kprintf` with a literal format.
///
/// The format pointer is materialized inside a fresh non-inlined
/// function per call site: a literal reused at several sites would
/// otherwise share one HI16 with several LO16 relocations, which
/// srxfixup's IRX1 mode rejects.
macro_rules! kprintf {
    ($fmt:literal) => {{
        #[inline(never)]
        fn f() -> *const u8 {
            core::hint::black_box($fmt.as_ptr())
        }
        unsafe { Kprintf(f()) }
    }};
    ($fmt:literal, $($arg:expr),+ $(,)?) => {{
        #[inline(never)]
        fn f() -> *const u8 {
            core::hint::black_box($fmt.as_ptr())
        }
        unsafe { Kprintf(f(), $($arg),+) }
    }};
}

/// Minimal base-0 `strtol`.
fn strtol(mut s: *const u8, end: *mut *mut u8) -> i32 {
    unsafe {
        while *s == b' ' || (*s >= 9 && *s <= 13) {
            s = s.add(1);
        }
        let mut neg = false;
        if *s == b'-' || *s == b'+' {
            neg = *s == b'-';
            s = s.add(1);
        }
        let mut base = 10u32;
        if *s == b'0' {
            s = s.add(1);
            if *s == b'x' || *s == b'X' {
                base = 16;
                s = s.add(1);
            } else {
                base = 8;
            }
        }
        let mut value: u32 = 0;
        loop {
            let c = *s;
            let digit = match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a' + 10) as u32,
                b'A'..=b'F' => (c - b'A' + 10) as u32,
                _ => break,
            };
            if digit >= base {
                break;
            }
            value = value.wrapping_mul(base).wrapping_add(digit);
            s = s.add(1);
        }
        if !end.is_null() {
            *end = s as *mut u8;
        }
        if neg {
            (value as i32).wrapping_neg()
        } else {
            value as i32
        }
    }
}

/// `sprintf(dst, "%satfile%d.147", dir, part)`.
unsafe fn sprintf_atfile(dst: *mut u8, dir: *const u8, part: i32) {
    let mut o = 0;
    while *dir.add(o) != 0 {
        *dst.add(o) = *dir.add(o);
        o += 1;
    }
    for c in b"atfile" {
        *dst.add(o) = *c;
        o += 1;
    }
    if part == 0 {
        *dst.add(o) = b'0';
        o += 1;
    } else {
        let mut digits = [0u8; 10];
        let mut n = 0;
        let mut v = part as u32;
        while v != 0 {
            digits[n] = (v % 10) as u8 + b'0';
            v /= 10;
            n += 1;
        }
        while n > 0 {
            n -= 1;
            *dst.add(o) = digits[n];
            o += 1;
        }
    }
    for c in b".147\0" {
        *dst.add(o) = *c;
        o += 1;
    }
}

// ---- helpers -----------------------------------------------------------

/// `do_set_flag`.
fn do_set_flag(flg: i32) {
    unsafe {
        (*st()).g_curflag |= flg;
    }
}

/// `do_set_secr_code`.
fn do_set_secr_code(code1: u8, code2: u8) {
    unsafe {
        (*st()).g_secr_code[0] = code1;
        (*st()).g_secr_code[1] = code2;
    }
}

/// `set_boot_video_mode`.
fn set_boot_video_mode(flg: i32) {
    unsafe {
        (*st()).g_boot_video_mode = flg;
    }
}

/// `generate_acio_delay_val`.
fn generate_acio_delay_val(dmat_val: u8, rddl_val: u8, wrdl_val: u8) -> u32 {
    ((((dmat_val.wrapping_sub(1)) & 0xF) as u32) << 24)
        | ((((rddl_val.wrapping_sub(1)) & 0xF) as u32) << 4)
        | 0xA01A0100
        | ((wrdl_val.wrapping_sub(1)) & 0xF) as u32
}

/// `do_handle_atfile_image`.
fn do_handle_atfile_image(part: i32, str_: *const u8) {
    unsafe {
        let s = st();
        if part == 9 {
            bounded_strcpy((*s).g_atfile_info_image.as_mut_ptr(), 0x100, str_);
            return;
        }
        if part >= 0 && part < 8 && (*s).g_atfile_part_image[part as usize].as_ptr() != str_ {
            bounded_strcpy(
                (*s).g_atfile_part_image[part as usize].as_mut_ptr(),
                0x100,
                str_,
            );
        }
    }
}

/// `do_set_atfile_147_dir`.
fn do_set_atfile_147_dir(str_: *const u8) {
    unsafe {
        bounded_strcpy((*st()).g_atfile_147_dir.as_mut_ptr(), 0x100, str_);
    }
}

// ---- NAND geometry helpers --------------------------------------------

/// `get_nand_block_size_div_32`.
fn get_nand_block_size_div_32() -> i32 {
    unsafe { (*(*st()).g_device_info).m_block_size / 32 }
}

/// `get_nand_block_size_div_32_div_64`.
fn get_nand_block_size_div_32_div_64() -> i32 {
    unsafe { get_nand_block_size_div_32() + (*(*st()).g_device_info).m_block_size / 64 }
}

/// `get_nand_partition_offset`.
fn get_nand_partition_offset(part: i32, abspart: i32) -> i32 {
    unsafe {
        let dev = (*st()).g_device_info;
        if part == 8 {
            return get_nand_block_size_div_32();
        }
        if abspart != 0 {
            if part < 0 || part >= abspart {
                return -1;
            }
        }
        if part == 0 {
            return get_nand_block_size_div_32_div_64();
        }
        if abspart != 0 {
            return (*dev).m_block_size / abspart * part;
        }
        if part != 1 {
            return -1;
        }
        (*dev).m_block_size / 4
    }
}

/// `get_nand_partition_size`.
fn get_nand_partition_size(part: i32, abspart: i32) -> i32 {
    unsafe {
        let dev = (*st()).g_device_info;
        if part == 8 {
            return get_nand_block_size_div_32_div_64() - get_nand_block_size_div_32();
        }
        if abspart != 0 {
            if part < 0 || part >= abspart {
                return 0;
            }
            return (*dev).m_block_size / abspart
                - if part != 0 {
                    0
                } else {
                    get_nand_block_size_div_32_div_64()
                };
        }
        if part != 0 {
            return if part == 1 {
                3 * ((*dev).m_block_size / 4)
            } else {
                0
            };
        }
        (*dev).m_block_size / 4 - get_nand_block_size_div_32_div_64()
    }
}

/// `check_badblock_count`.
fn check_badblock_count() -> i32 {
    unsafe {
        let s = st();
        let mut retval = -1;
        while (*s).g_badblock_count < get_nand_partition_offset(8, 8) - 1 {
            if *(*s).g_blockinfo_str_buf.add((*s).g_badblock_count as usize) == b'R' {
                retval = (*s).g_badblock_count;
                (*s).g_badblock_count += 1;
                break;
            }
            (*s).g_badblock_count += 1;
        }
        retval
    }
}

/// `do_verify`.
fn do_verify(buf1: *mut u8, buf2: *mut u8, len: i32) -> i32 {
    let a = buf1 as *mut u32;
    let b = buf2 as *mut u32;
    let mut i = 0;
    while i < len / 4 {
        unsafe {
            if *a.add(i as usize) != *b.add(i as usize) {
                return (*a.add(i as usize)).wrapping_sub(*b.add(i as usize)) as i32;
            }
        }
        i += 1;
    }
    0
}

/// `strcpy(sig, "S147NAND")` written byte-wise: a 9-byte constant compared
/// or copied inline gets several HI16/LO16 pairs for one merged symbol.
fn write_s147nand_sig(dst: *mut u8) {
    unsafe {
        for (i, c) in b"S147NAND\0".iter().enumerate() {
            core::ptr::write_volatile(dst.add(i), *c);
        }
    }
}

/// Address of one device-info table entry, materialized in one place
/// (srxfixup IRX1 HI16/LO16 pairing).
#[inline(never)]
fn nand_table(i: usize) -> *const NandIdDescInfo {
    core::hint::black_box(unsafe { &G_NAND_TYPE_INFO.0[i] })
}

/// `do_parse_device_info`.
#[inline(never)]
fn do_parse_device_info(nandid: *const u8) -> *const NandIdDescInfo {
    let mut i = 0usize;
    loop {
        let info = unsafe { &*nand_table(i) };
        if info.m_nand_name.is_null() {
            return core::ptr::null();
        }
        let mut cmpval = 0;
        let mut j = 0;
        while j < 5 {
            if info.m_id[j] as i32 == -1
                || (info.m_id[j] as u8) == unsafe { *nandid.add(j) }
            {
                cmpval += 1;
            }
            j += 1;
        }
        if cmpval == 5 {
            return nand_table(i);
        }
        i += 1;
    }
}

/// `do_output_bb_info`.
fn do_output_bb_info(blocksd: i32, _abspart: i32, bboffs: i32) {
    unsafe {
        let s = st();
        if (blocksd & 0x3F) == 0 {
            kprintf!(
                b" %04X(%4d):\0",
                blocksd,
                blocksd,
            );
        }
        let ch = if blocksd == bboffs {
            b'I'
        } else {
            *(*s).g_blockinfo_str_buf.add(blocksd as usize)
        };
        kprintf!(b"%c\0", ch as i32);
        if (blocksd & 0xF) == 15 {
            kprintf!(b" \0");
        }
        if (blocksd & 0x3F) == b'?' as i32 {
            kprintf!(b"\n\0");
        }
    }
}

/// `do_dma_write_bytes_multi`.
fn do_dma_write_bytes_multi(ptr: *mut c_void, pageoffs: i32, pagecnt: i32) {
    unsafe {
        let bytecnt = s147nand_30_bytes2pagesnoeccround(pagecnt);
        let mut i = 0;
        while i < bytecnt {
            let page_size = (*(*st()).g_device_info).m_page_size_noecc;
            s147nand_22_nand_write_dma(
                (ptr as *mut u8).add((((page_size >> 2) << 2) * i) as usize) as *mut c_void,
                pageoffs + i,
                0,
                page_size,
            );
            i += 1;
        }
    }
}

// ---- file list ---------------------------------------------------------

/// `do_list_files`.
#[inline(never)]
fn do_list_files(part: i32) -> i32 {
    unsafe {
        let s = st();
        let mut hdrret = -1;
        let mut dircnt = 0;
        let mut filcnt = 0;
        let mut finished = 0;
        let pageoffs = s147nand_9_get_nand_partition(part) * (*(*s).g_device_info).m_pages_per_block;
        if pageoffs < 0 {
            return -19;
        }
        let mut pathtmp = [0u8; 18];
        let mut xind1 = 0;
        while xind1 < 64 {
            s147nand_7_multi_read_dma(partbuf() as *mut c_void, pageoffs + xind1, 1);
            let mut i = 0;
            while i < 64 {
                if (xind1 << 6) - 1 + i == -1 {
                    if strncmp((*partbuf_dir()).m_sig.as_ptr(), b"S147ROM\0".as_ptr(), 8) != 0 {
                        kprintf!(b" \"%s%d:\" ... No data\n\0", b"atfile\0".as_ptr(), part);
                        kprintf!(b" -----------------------------\n\n\0");
                        return -19;
                    }
                    hdrret = (*partbuf_dir()).m_entrycnt as i32;
                    kprintf!(b" \"%s%d:\"\n\0", b"atfile\0".as_ptr(), part);
                    kprintf!(b" -----------------------------\n\0");
                } else {
                    if (xind1 << 6) - 1 + i >= hdrret {
                        finished = 1;
                        break;
                    }
                    let de = partbuf_direntry(i as usize);
                    bounded_strcpy(pathtmp.as_mut_ptr(), 18, (*de).m_name.as_ptr());
                    if (*de).m_type == b'D' {
                        strcat(pathtmp.as_mut_ptr(), b"/\0".as_ptr());
                        dircnt += 1;
                    } else {
                        filcnt += 1;
                    }
                    kprintf!(
                        b" %9d  %s\n\0",
                        (*de).m_size,
                        pathtmp.as_ptr(),
                    );
                    DelayThread(20000);
                }
                i += 1;
            }
            if finished != 0 {
                break;
            }
            xind1 += 1;
        }
        kprintf!(b" -----------------------------\n\0");
        kprintf!(
            b"   %d directories, %d files\n\0",
            dircnt,
            filcnt,
        );
        kprintf!(b"\n\0");
        hdrret
    }
}

// ---- format ------------------------------------------------------------

/// `do_format_device`.
#[inline(never)]
fn do_format_device(abspart: i32) -> i32 {
    unsafe {
        let s = st();
        let dev = (*s).g_device_info;
        kprintf!(b"====== Format NAND device ======\n\0");
        kprintf!(b" [1/3]Block Erase and Check Bad Blocks\n\0");
        kprintf!(b" BadBlock =\0");
        let mut blocks = 0;
        while blocks < (*dev).m_block_size {
            mem_wr(MEM_LED, ((blocks >> 4) & 3) as u8);
            let eraseres = if blocks != 0 {
                s147nand_24_eraseoffset(s147nand_27_blocks2pages(blocks))
            } else {
                s147nand_25_nand_blockerase(s147nand_27_blocks2pages(0))
            };
            match eraseres {
                -1470020 => {
                    *(*s).g_blockinfo_str_buf.add(blocks as usize) = b'X';
                    kprintf!(b" %d\0", blocks);
                }
                0 => {
                    *(*s).g_blockinfo_str_buf.add(blocks as usize) = b'=';
                }
                _ => {
                    kprintf!(b" %d*(%d)\0", blocks, eraseres);
                }
            }
            blocks += 1;
        }
        kprintf!(b"\n\n\0");
        Kprintf(
            b" [2/3]Replace Bad Blocks ('B':Boot, 'I':Info, 'X':Broken, 'R':Reserved, '@':Occupied)\n\0"
                .as_ptr(),
        );
        *(*s).g_blockinfo_dat_buf = 0xEEEE;
        *(*s).g_blockinfo_str_buf = b'B';
        let nand_partition_offset = get_nand_partition_offset(8, 8);
        blocks = 1;
        while blocks < nand_partition_offset - 1 {
            if *(*s).g_blockinfo_str_buf.add(blocks as usize) == b'=' {
                *(*s).g_blockinfo_dat_buf.add(blocks as usize) = 0xEEEE;
                *(*s).g_blockinfo_str_buf.add(blocks as usize) = b'R';
            }
            blocks += 1;
        }
        let mut bbcnt1 = 0;
        let mut bboffs = 0;
        if *(*s).g_blockinfo_str_buf.add((nand_partition_offset - 1) as usize) == b'X' {
            bbcnt1 = check_badblock_count();
            if bbcnt1 >= 0 {
                *(*s).g_blockinfo_dat_buf.add((nand_partition_offset - 1) as usize) =
                    bbcnt1 as u16;
                *(*s).g_blockinfo_dat_buf.add(bbcnt1 as usize) = 0xCCCC;
                *(*s).g_blockinfo_str_buf.add(bbcnt1 as usize) = b'@';
                bboffs = bbcnt1;
            }
        } else {
            *(*s).g_blockinfo_dat_buf.add((nand_partition_offset - 1) as usize) = 0xAAAA;
            bboffs = nand_partition_offset - 1;
        }
        if bbcnt1 >= 0 {
            blocks = nand_partition_offset;
            while blocks < (*dev).m_block_size {
                if *(*s).g_blockinfo_str_buf.add(blocks as usize) != b'X' {
                    *(*s).g_blockinfo_dat_buf.add(blocks as usize) = 0xAAAA;
                    blocks += 1;
                    continue;
                }
                bbcnt1 = check_badblock_count();
                if bbcnt1 < 0 {
                    break;
                }
                *(*s).g_blockinfo_dat_buf.add(blocks as usize) = bbcnt1 as u16;
                *(*s).g_blockinfo_dat_buf.add(bbcnt1 as usize) = 0xCCCC;
                *(*s).g_blockinfo_str_buf.add(bbcnt1 as usize) = b'@';
                blocks += 1;
            }
        }
        if bbcnt1 < 0 {
            kprintf!(b" Error: Too many bad blocks to replace\n\0");
            return -1;
        }
        blocks = 0;
        while blocks < (*dev).m_block_size {
            do_output_bb_info(blocks, abspart, bboffs);
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            blocks += 1;
        }
        kprintf!(b"\n\0");
        kprintf!(b" [3/3]Write Boot Sector and Logical Address Table\n\0");
        let h = partbuf_hdr();
        memset(h as *mut u8, 0, core::mem::size_of::<S147NandHeader>());
        write_s147nand_sig((*h).m_sig.as_mut_ptr());
        (*h).m_bootsector_ver_1 = 3;
        (*h).m_bootsector_ver_2 = 0;
        let mut i = 0;
        while i < 8 {
            (*h).m_nand_partition_info[i as usize].m_offset = get_nand_partition_offset(i, abspart);
            (*h).m_nand_partition_info[i as usize].m_size = get_nand_partition_size(i, abspart);
            kprintf!(
                b" atfile%d: StartBlock = 0x%04x(%4d) / BlockSize = 0x%04x(%4d)\n\0",
                i,
                (*h).m_nand_partition_info[i as usize].m_offset,
                (*h).m_nand_partition_info[i as usize].m_offset,
                (*h).m_nand_partition_info[i as usize].m_size,
                (*h).m_nand_partition_info[i as usize].m_size,
            );
            i += 1;
        }
        (*h).m_nand_partition_8_info.m_offset = get_nand_partition_offset(8, abspart);
        (*h).m_nand_partition_8_info.m_size = get_nand_partition_size(8, abspart);
        kprintf!(
            b" system : StartBlock = 0x%04x(%4d) / BlockSize = 0x%04x(%4d)\n\0",
            (*h).m_nand_partition_8_info.m_offset,
            (*h).m_nand_partition_8_info.m_offset,
            (*h).m_nand_partition_8_info.m_size,
            (*h).m_nand_partition_8_info.m_size,
        );
        kprintf!(b"\n\0");
        (*h).m_nand_seccode[0] = (*s).g_secr_code[0];
        (*h).m_nand_seccode[1] = (*s).g_secr_code[1];
        (*h).m_nand_vidmode[0] = (*s).g_boot_video_mode;
        strncpy(
            (*h).m_nand_desc.as_mut_ptr(),
            (*dev).m_nand_name,
            (*h).m_nand_desc.len(),
        );
        (*h).m_page_size_noecc = (*dev).m_page_size_noecc;
        (*h).m_page_size_withecc = (*dev).m_page_size_withecc;
        (*h).m_pages_per_block = (*dev).m_pages_per_block;
        (*h).m_block_size = (*dev).m_block_size;
        (*h).m_acmem_delay_val = 0;
        (*h).m_acio_delay_val = generate_acio_delay_val(3, 3, 3);
        s147nand_22_nand_write_dma(
            h as *mut c_void,
            0,
            0,
            core::mem::size_of::<S147NandHeader>() as i32,
        );
        do_dma_write_bytes_multi(
            (*s).g_blockinfo_dat_buf as *mut c_void,
            1,
            core::mem::size_of::<u16>() as i32 * (*dev).m_block_size,
        );
        0
    }
}

// ---- write a partition -------------------------------------------------

/// `do_write_partition`.
#[inline(never)]
fn do_write_partition(part: i32) -> i32 {
    unsafe {
        let s = st();
        let dev = (*s).g_device_info;
        let mut state: i32 = 0;
        let mut actual_readres = 0;
        let mut expected_readres = 0;
        let mut err = 0;
        let fd;
        let partblocks1;
        if part == 9 {
            partblocks1 =
                (s147nand_9_get_nand_partition(8) - 1) * (*dev).m_pages_per_block;
            if partblocks1 < 0 {
                kprintf!(b" Error: No partition #0 table\n\0");
                return -1;
            }
            fd = io_open((*s).g_atfile_info_image.as_ptr(), O_RDONLY);
            if fd < 0 {
                kprintf!(
                    b" Error: File not found - \"%s\"\n\0",
                    (*s).g_atfile_info_image.as_ptr(),
                );
                return -1;
            }
        } else {
            partblocks1 = s147nand_9_get_nand_partition(part) * (*dev).m_pages_per_block;
            if partblocks1 < 0 {
                kprintf!(b" Error: Invalid unit number\n\0");
                return -1;
            }
            fd = io_open(
                (*s).g_atfile_part_image[part as usize].as_ptr(),
                O_RDONLY,
            );
            if fd < 0 {
                kprintf!(
                    b" Error: File not found - \"%s\"\n\0",
                    (*s).g_atfile_part_image[part as usize].as_ptr(),
                );
                return -1;
            }
        }
        CpuSuspendIntr(&mut state);
        (*s).g_page_buf = AllocSysMemory(ALLOC_FIRST, (*dev).m_page_size_noecc, core::ptr::null_mut())
            as *mut u8;
        CpuResumeIntr(state);
        if (*s).g_page_buf.is_null() {
            kprintf!(b"\nError: AllocSysMemory failed\n\n\0");
            err = 1;
        }
        let mut bytes = 0;
        let mut pages = 0;
        let mut blocks = 0;
        if err == 0 {
            if part == 9 {
                bytes = io_lseek(fd, 0, SEEK_END);
                if (*dev).m_page_size_noecc < bytes {
                    kprintf!(
                        b" Error: INFO image file is too large - \"%s\"\n\0",
                        (*s).g_atfile_info_image.as_ptr(),
                    );
                    kprintf!(
                        b" FileSize(%d) > info(%d)\n\0",
                        bytes,
                        (*dev).m_page_size_noecc,
                    );
                    err = 1;
                }
                if err == 0 {
                    io_lseek(fd, 0, SEEK_SET);
                    expected_readres = 8;
                    actual_readres = io_read(
                        fd,
                        (*s).g_page_buf as *mut c_void,
                        expected_readres as u32,
                    ) as i32;
                    if actual_readres < expected_readres {
                        err = 1;
                    }
                    if err == 0 {
                        if strncmp((*s).g_page_buf, b"S147INFO\0".as_ptr(), 8) != 0 {
                            kprintf!(
                                b" Error: \"%s\" is not a S147INFO-image file\n\0",
                                (*s).g_atfile_info_image.as_ptr(),
                            );
                            err = 1;
                        }
                        if err == 0 {
                            pages = 1;
                            blocks = 1;
                        }
                    }
                }
            } else {
                bytes = io_lseek(fd, 0, SEEK_END);
                let partsizebytes = s147nand_10_get_nand_partition_size(part)
                    * (*dev).m_pages_per_block
                    * (*dev).m_page_size_noecc;
                if partsizebytes < bytes {
                    kprintf!(
                        b" Error: ROM image file is too large - \"%s\"\n\0",
                        (*s).g_atfile_part_image[part as usize].as_ptr(),
                    );
                    kprintf!(
                        b" FileSize(%d) > atfile%d(%d)\n\0",
                        bytes,
                        part,
                        partsizebytes,
                    );
                    err = 1;
                }
                if err == 0 {
                    io_lseek(fd, 0, SEEK_SET);
                    expected_readres = 0x20;
                    actual_readres = io_read(
                        fd,
                        (*s).g_page_buf as *mut c_void,
                        expected_readres as u32,
                    ) as i32;
                    if actual_readres < expected_readres {
                        err = 1;
                    }
                    if err == 0 {
                        if strncmp((*s).g_page_buf, b"S147ROM\0".as_ptr(), 8) != 0 {
                            kprintf!(
                                b" Error: \"%s\" is not a S147ROM-image file\n\0",
                                (*s).g_atfile_part_image[part as usize].as_ptr(),
                            );
                            err = 1;
                        }
                        if err == 0 {
                            pages = s147nand_30_bytes2pagesnoeccround(bytes);
                            blocks = s147nand_29_pages2blockround(pages);
                        }
                    }
                }
            }
        }
        if err == 0 {
            kprintf!(
                b" FileSize = %dbytes SectorSize=%dsectors BlockSize=%dblocks\n\0",
                bytes,
                pages,
                blocks,
            );
            io_lseek(fd, 0, SEEK_SET);
            let mut xind2 = 0;
            let mut pageoffs = partblocks1;
            let mut finished = 0;
            let mut xind1 = 0;
            while xind1 < blocks {
                kprintf!(
                    b" atfile%d(%d/%d): LogBlock=%d (PhyBlock=%d) \0",
                    part,
                    xind1,
                    blocks - 1,
                    s147nand_28_pages2blocks(pageoffs),
                    s147nand_13_translate_blockoffs(s147nand_28_pages2blocks(pageoffs)),
                );
                mem_wr(MEM_LED, (s147nand_28_pages2blocks(pageoffs) & 3) as u8);
                if ((*s).g_curflag & 0xFF0000) == 0 {
                    kprintf!(b"Erase -> \0");
                    if s147nand_11_erasetranslatepageoffs(pageoffs) == -1470020 {
                        kprintf!(b"\nromwrite: Bad block error, use \"-f\" option.\n\0");
                        err = 1;
                        break;
                    }
                }
                kprintf!(b"Write -> Verify\n\0");
                let mut xind3 = 0;
                while xind3 < (*dev).m_pages_per_block {
                    if part != 9 {
                        let xindbytes = bytes - xind2 * (*dev).m_page_size_noecc;
                        expected_readres = if xindbytes > 0x20000 { 0x20000 } else { xindbytes };
                    } else {
                        memset(partbuf(), 0, (*dev).m_page_size_noecc as usize);
                        expected_readres = if (*dev).m_page_size_noecc < bytes {
                            (*dev).m_page_size_noecc
                        } else {
                            bytes
                        };
                    }
                    actual_readres = io_read(
                        fd,
                        partbuf() as *mut c_void,
                        expected_readres as u32,
                    ) as i32;
                    if actual_readres < expected_readres {
                        err = 1;
                        finished = 1;
                        break;
                    }
                    let mut i = 0;
                    while i <= 0x1FFFF {
                        s147nand_8_multi_write_dma(
                            partbuf().add(i as usize) as *mut c_void,
                            pageoffs,
                            1,
                        );
                        s147nand_7_multi_read_dma(
                            (*s).g_page_buf as *mut c_void,
                            pageoffs,
                            1,
                        );
                        if do_verify(
                            partbuf().add(i as usize),
                            (*s).g_page_buf,
                            (*dev).m_page_size_noecc,
                        ) != 0
                        {
                            kprintf!(
                                b"romwrite: Verify error - LogBlock=%d LogPage=%d\n\0",
                                s147nand_28_pages2blocks(pageoffs),
                                pageoffs,
                            );
                            err = 1;
                            finished = 1;
                            break;
                        }
                        pageoffs += 1;
                        xind2 += 1;
                        xind3 += 1;
                        if xind2 >= pages {
                            finished = 1;
                            break;
                        }
                        i += (*dev).m_page_size_noecc;
                    }
                    if finished != 0 {
                        break;
                    }
                }
                if finished != 0 {
                    break;
                }
                xind1 += 1;
            }
        }
        if actual_readres < expected_readres {
            kprintf!(b" Error: File-I/O fault (%d)\n\0", actual_readres);
        }
        if fd >= 0 {
            io_close(fd);
        }
        if err != 0 {
            CpuSuspendIntr(&mut state);
            if !(*s).g_page_buf.is_null() {
                FreeSysMemory((*s).g_page_buf as *mut c_void);
            }
            CpuResumeIntr(state);
        }
        if err != 0 {
            -1
        } else {
            0
        }
    }
}

// ---- main writer -------------------------------------------------------

/// `do_start_write_proc`.
#[inline(never)]
fn do_start_write_proc() -> i32 {
    unsafe {
        let s = st();
        let mut state: i32 = 0;
        let mut nandid = [0u8; 5];
        io_close(io_open(b"ctrl99:watchdog-stop\0".as_ptr(), O_RDONLY));
        if ((*s).g_curflag & 0x1000000) != 0 {
            kprintf!(b"====== Set security code ======\n\0");
            mem_wr(MEM_SECURITY_UNLOCK_SET1, (*s).g_secr_code[0]);
            mem_wr(MEM_SECURITY_UNLOCK_SET2, (*s).g_secr_code[1]);
            kprintf!(b"\n\0");
        }
        kprintf!(b"====== Device information ======\n\0");
        s147nand_26_nand_readid(nandid.as_mut_ptr() as *mut c_void);
        (*s).g_device_info = do_parse_device_info(nandid.as_ptr());
        if (*s).g_device_info.is_null() {
            kprintf!(
                b" ID = %02X/%02X/%02X/%02X/%02X\n\0",
                nandid[0] as i32,
                nandid[1] as i32,
                nandid[2] as i32,
                nandid[3] as i32,
                nandid[4] as i32,
            );
            kprintf!(b"\nError: Unknown Device\n\0");
            return -1;
        }
        let dev = (*s).g_device_info;
        kprintf!(
            b" ID = %02X/%02X/%02X/%02X/%02X\n\0",
            nandid[0] as i32,
            nandid[1] as i32,
            nandid[2] as i32,
            nandid[3] as i32,
            nandid[4] as i32,
        );
        kprintf!(
            b" \"%s\", %s\n\0",
            (*dev).m_nand_name,
            (*dev).m_nand_desc,
        );
        kprintf!(
            b" PageSize    = %d + %d (Bytes)\n\0",
            (*dev).m_page_size_noecc,
            (*dev).m_page_size_withecc - (*dev).m_page_size_noecc,
        );
        kprintf!(
            b" Pages/Block = %d (Pages)\n\0",
            (*dev).m_pages_per_block,
        );
        kprintf!(
            b" BlockSize   = %d (Blocks)\n\0",
            (*dev).m_block_size,
        );
        kprintf!(b"\n\0");
        CpuSuspendIntr(&mut state);
        (*s).g_blockinfo_str_buf = AllocSysMemory(
            ALLOC_FIRST,
            (*dev).m_block_size,
            core::ptr::null_mut(),
        ) as *mut u8;
        (*s).g_blockinfo_dat_buf = AllocSysMemory(
            ALLOC_FIRST,
            core::mem::size_of::<u16>() as i32 * (*dev).m_block_size,
            core::ptr::null_mut(),
        ) as *mut u16;
        CpuResumeIntr(state);
        if (*s).g_blockinfo_str_buf.is_null() || (*s).g_blockinfo_dat_buf.is_null() {
            kprintf!(b"\nError: AllocSysMemory failed\n\n\0");
            return -1;
        }
        let nandinf = s147nand_16_getnandinfo() as *mut S147NandInfo;
        CpuSuspendIntr(&mut state);
        (*nandinf).m_page_size_noecc = (*dev).m_page_size_noecc;
        (*nandinf).m_page_size_withecc = (*dev).m_page_size_withecc;
        (*nandinf).m_pages_per_block = (*dev).m_pages_per_block;
        (*nandinf).m_block_size = (*dev).m_block_size;
        (*nandinf).m_page_count = (*dev).m_block_size * (*dev).m_pages_per_block;
        CpuResumeIntr(state);
        let mut logaddrtable = 0;
        match (*s).g_curflag & 0xFF0000 {
            0x10000 => logaddrtable = do_format_device(2),
            0x20000 => logaddrtable = do_format_device(4),
            0x30000 => logaddrtable = do_format_device(8),
            0xF0000 => logaddrtable = do_format_device(0),
            _ => {}
        }
        if logaddrtable != 0 {
            return logaddrtable;
        }
        s147nand_6_checkformat();
        io_close(io_open(b"atfile9:acdelay\0".as_ptr(), O_RDONLY));
        if ((*s).g_curflag & 0x2000000) != 0 {
            kprintf!(b"====== Search directory ======\n\0");
            let mut part = 0;
            while part < 8 {
                if s147nand_10_get_nand_partition_size(part) <= 0 {
                    kprintf!(b" atfile%d: Unformatted - Do nothing\n\0", part);
                    part += 1;
                    continue;
                }
                sprintf_atfile(
                    (*s).g_atfile_part_image[part as usize].as_mut_ptr(),
                    (*s).g_atfile_147_dir.as_ptr(),
                    part,
                );
                let fd = io_open((*s).g_atfile_part_image[part as usize].as_ptr(), O_RDONLY);
                if fd < 0 {
                    DelayThread(10000);
                    part += 1;
                    continue;
                }
                do_set_flag(1 << part);
                do_handle_atfile_image(
                    part,
                    (*s).g_atfile_part_image[part as usize].as_ptr(),
                );
                io_close(fd);
                kprintf!(
                    b" \"%s\" is found\n\0",
                    (*s).g_atfile_part_image[part as usize].as_ptr(),
                );
                part += 1;
            }
            kprintf!(b" \n\0");
        }
        let mut part = 0;
        while part < 8 {
            if ((1 << part) & (*s).g_curflag) == 0 {
                part += 1;
                continue;
            }
            kprintf!(
                b"====== Write \"%s\" to atfile%d: ======\n\0",
                (*s).g_atfile_part_image[part as usize].as_ptr(),
                part,
            );
            logaddrtable = do_write_partition(part);
            if logaddrtable != 0 {
                return logaddrtable;
            }
            kprintf!(b" \n\0");
            part += 1;
        }
        if ((*s).g_curflag & 0x200) != 0 {
            kprintf!(
                b"====== Write \"%s\" to \"atfile9:info\" ======\n\0",
                (*s).g_atfile_info_image.as_ptr(),
            );
            logaddrtable = do_write_partition(9);
            if logaddrtable != 0 {
                return logaddrtable;
            }
            kprintf!(b" \n\0");
        }
        if ((*s).g_curflag & 0x4000000) != 0 {
            kprintf!(b"====== Display file list ======\n\0");
            logaddrtable = s147nand_12_load_logaddrtable();
            if logaddrtable != 0 {
                kprintf!(
                    b" Error: Unformatted device (%d)\n\0",
                    logaddrtable,
                );
                return logaddrtable;
            }
            let mut part = 0;
            while part < 8 {
                do_list_files(part);
                part += 1;
            }
        }
        0
    }
}

// ---- LED / thread ------------------------------------------------------

/// `do_toggle_dev9addr_inner`.
fn do_toggle_dev9addr_inner(len: i32, cnt: i32) {
    let mut i = 0;
    while i < cnt {
        if len > 0 {
            mem_wr(MEM_LED, 3);
            unsafe {
                DelayThread((10 * len) as u32);
            }
        }
        if len < 100 {
            mem_wr(MEM_LED, 0);
            unsafe {
                DelayThread((10 * (100 - len)) as u32);
            }
        }
        i += 1;
    }
}

/// `thread_proc`: the writer thread.
extern "C" fn thread_proc(_userdata: *mut c_void) {
    if do_start_write_proc() != 0 {
        unsafe {
            kprintf!(b"\n****** Aborted ******\n\n\0");
        }
        loop {
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            mem_wr(MEM_LED, 1);
            unsafe {
                DelayThread(250000);
            }
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            mem_wr(MEM_LED, 0);
            unsafe {
                DelayThread(250000);
            }
        }
    }
    unsafe {
        kprintf!(b"====== Completed ======\n\n\0");
    }
    loop {
        let mut i = 1;
        while i < 20 {
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            do_toggle_dev9addr_inner(5 * i, 50);
            i += 1;
        }
        let mut i = 20;
        while i > 0 {
            mem_wr(MEM_WATCHDOG_FLAG2, 0);
            do_toggle_dev9addr_inner(5 * i, 50);
            i -= 1;
        }
    }
}

/// `iop_thread_t` layout.
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `do_read_product_code`.
fn do_read_product_code(fd: i32) -> *mut u8 {
    unsafe {
        let s = st();
        io_read(
            fd,
            (*s).g_product_code_tmp.as_mut_ptr() as *mut c_void,
            (*s).g_product_code_tmp.len() as u32,
        );
        kprintf!(
            b"  ---> OK, set product code - \"%s\"\n\0",
            (*s).g_product_code_tmp.as_ptr().add(16),
        );
        (*s).g_product_code_tmp.as_mut_ptr().add(4)
    }
}

/// `do_format_nand_device`.
fn do_format_nand_device(mut devindchr: u8) {
    match devindchr {
        b'2' => do_set_flag(0x10000),
        b'4' => do_set_flag(0x20000),
        b'8' => do_set_flag(0x30000),
        _ => {
            do_set_flag(0xF0000);
            devindchr = b' ';
        }
    }
    unsafe {
        kprintf!(
            b" -f%c: Format NAND(atfile:) device\n\0",
            devindchr as i32,
        );
    }
}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, av: *mut *mut u8) -> i32 {
    unsafe {
        if ac < 2 {
            kprintf!(b"SYS147 ROM Writer (version 0x%04x)\n\n\0", 0x701);
            DelayThread(10000);
            kprintf!(
                b"usage: %s [OPTION]... [FILE]...\n\0",
                b"romwrite.irx\0".as_ptr(),
            );
            DelayThread(10000);
            kprintf!(b"  -m, --main ............. MainPCB mode (Send PRINTF to EE)\n\0");
            DelayThread(10000);
            kprintf!(b"  -s0 .................... Set default security code\n\0");
            DelayThread(10000);
            kprintf!(b"  -sr .................... Read \"s147secr.147\" and set security code\n\0");
            DelayThread(10000);
            kprintf!(b"  -f(f2, f4, f8) ......... Format NAND(atfile:) device\n\0");
            DelayThread(10000);
            kprintf!(b"  -0([1..7]) filename .... Write \"atfile[0..7]:\" image file\n\0");
            DelayThread(10000);
            kprintf!(b"  -d directory ........... Search \"atfile*.147\" in the directory and Write\n\0");
            DelayThread(10000);
            kprintf!(b"  -i filename ............ Write \"atfile9:info\" image from file\n\0");
            DelayThread(10000);
            kprintf!(b"  -l ..................... Read NAND device and Display all file list\n\0");
            DelayThread(10000);
            kprintf!(b"  -v, --vga .............. Set boot video mode (VGA)\n\0");
            DelayThread(10000);
            return MODULE_NO_RESIDENT_END;
        }
        (*st()).g_badblock_count = 1;
        kprintf!(b"\n====== romwrite(version 0x%04x): Check argument ======\n\0", 0x701);
        DelayThread(10000);
        let mut i = 1;
        while i < ac {
            let arg = *av.add(i as usize);
            if strcmp(arg, b"-m\0".as_ptr()) == 0 || strcmp(arg, b"--main\0".as_ptr()) == 0 {
                kprintf!(b" -m, --main : MainPCB mode (Send PRINTF to EE)\n\0");
                DelayThread(10000);
                break;
            }
            if strcmp(arg, b"-v\0".as_ptr()) == 0 || strcmp(arg, b"--vga\0".as_ptr()) == 0 {
                kprintf!(b" -v, --vga : Set boot video mode (VGA)\n\0");
                DelayThread(10000);
                set_boot_video_mode(2);
                break;
            }
            i += 1;
        }
        let mut i = 1;
        while i < ac {
            let arg = *av.add(i as usize);
            if *arg != b'-' {
                i += 1;
                continue;
            }
            match *arg.add(1) {
                b'0'..=b'7' => {
                    let image_file_idx = strtol(arg.add(1), core::ptr::null_mut());
                    kprintf!(
                        b" -%d : Write \"atfile%d:\" image file\n\0",
                        image_file_idx,
                        image_file_idx,
                    );
                    do_set_flag(1 << image_file_idx);
                    i += 1;
                    do_handle_atfile_image(image_file_idx, *av.add(i as usize));
                }
                b'd' => {
                    kprintf!(b" -d : Search \"atfile*.147\" in the directory and Write\n\0");
                    i += 1;
                    do_set_flag(0x2000000);
                    do_set_atfile_147_dir(*av.add(i as usize));
                }
                b'f' => {
                    do_format_nand_device(*arg.add(2));
                }
                b'i' => {
                    kprintf!(b" -i : Write \"atfile9:info\" image\n\0");
                    do_set_flag(0x200);
                    i += 1;
                    do_handle_atfile_image(9, *av.add(i as usize));
                }
                b'l' => {
                    kprintf!(b" -l : Read NAND device and Display all file list\n\0");
                    do_set_flag(0x4000000);
                }
                b's' => match *arg.add(2) {
                    b'0' => {
                        kprintf!(b" -s0: Set default security code\n\0");
                        do_set_flag(0x1000000);
                        do_set_secr_code(0xFF, 0xFF);
                    }
                    b'r' => {
                        kprintf!(b" -sr: Read \"s147secr.147\" file\n\0");
                        do_set_flag(0x1000000);
                        i += 1;
                        let fd = io_open(*av.add(i as usize), O_RDONLY);
                        if fd < 0 {
                            kprintf!(b"  ---> File not found, set default code\n\0");
                            do_set_secr_code(0xFF, 0xFF);
                        } else {
                            let product_code = do_read_product_code(fd);
                            do_set_secr_code(*product_code, *product_code.add(1));
                            io_close(fd);
                        }
                    }
                    _ => {
                        kprintf!(b" -s : Set immediate secrity code\n\0");
                        i += 1;
                        let secrcode1 = strtol(*av.add(i as usize), core::ptr::null_mut()) as u8;
                        i += 1;
                        let secrcode2 = strtol(*av.add(i as usize), core::ptr::null_mut()) as u8;
                        do_set_flag(0x1000000);
                        do_set_secr_code(secrcode1, secrcode2);
                    }
                },
                _ => {}
            }
            i += 1;
        }
        kprintf!(b"\n\0");
        let mut thparam = IopThread {
            attr: TH_C,
            option: 0,
            thread: thread_proc as *const c_void,
            stacksize: 0x80000,
            priority: 0x7A,
        };
        let thid = CreateThread(&mut thparam as *mut IopThread as *mut c_void);
        if thid <= 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(thid, core::ptr::null_mut());
        MODULE_RESIDENT_END
    }
}
