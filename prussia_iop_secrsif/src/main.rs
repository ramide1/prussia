//! `secrsif` IOP transport (ps2sdk
//! `iop/security/secrsif` port, Academic Free License
//! 2.0 upstream): seven single-function RPC servers
//! (one thread each, priority 0x28, stack 0x800, one
//! shared 0x1000-byte buffer) wrapping the secrman
//! exports for the EE `libsecr` client:
//! DownloadHeader `0x80000A01`, DownloadBlock
//! `0x80000A02`, GetKbit `0x80000A03`, GetKc
//! `0x80000A04`, GetICVPS2 `0x80000A05`,
//! DiskBootHeader `0x80000A06`, DiskBootBlock
//! `0x80000A07`. Each handler fills the `result` field
//! of its `secrsif.h` parameter struct in place.
//! Export table is the upstream dummy v1.1 (only
//! `_start` is real). Entry fails non-resident if any
//! `CreateThread` returns 0 (upstream check, verbatim).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o secrsif.irx target/iop/release/prussia_iop_secrsif`.
//! Load `secrman` first so the Secr* imports resolve.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateThread, GetThreadId, RegisterLibraryEntries, StartThread,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifInit, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop,
    sceSifSetRpcQueue, SecrDiskBootBlock, SecrDiskBootHeader, SecrDownloadBlock,
    SecrDownloadGetICVPS2, SecrDownloadGetKbit, SecrDownloadGetKc, SecrDownloadHeader,
    IrxExportTable, SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("secrsif", 1, 2);

const SID_DOWNLOAD_HEADER: i32 = 0x8000_0A01u32.cast_signed();
const SID_DOWNLOAD_BLOCK: i32 = 0x8000_0A02u32.cast_signed();
const SID_DOWNLOAD_GET_KBIT: i32 = 0x8000_0A03u32.cast_signed();
const SID_DOWNLOAD_GET_KC: i32 = 0x8000_0A04u32.cast_signed();
const SID_DOWNLOAD_GET_ICVPS2: i32 = 0x8000_0A05u32.cast_signed();
const SID_DISK_BOOT_HEADER: i32 = 0x8000_0A06u32.cast_signed();
const SID_DISK_BOOT_BLOCK: i32 = 0x8000_0A07u32.cast_signed();

/// `SecrBitBlockData_t`, 16 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct BitBlockData {
    size: u32,
    flags: u32,
    checksum: [u8; 8],
}

/// `SecrBitTableHeader_t`, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct BitTableHeader {
    headersize: u32,
    block_count: u8,
    pad: [u8; 3],
}

/// `SecrBitTable_t` (1016 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct BitTable {
    header: BitTableHeader,
    blocks: [BitBlockData; 63],
}

/// `SecrSifDownloadHeaderParams` (secrsif.h).
#[repr(C)]
struct DownloadHeaderParams {
    port: i32,
    slot: i32,
    buffer: [u8; 1024],
    bit_table: BitTable,
    size: i32,
    result: i32,
}

/// `SecrSifDownloadBlockParams`.
#[repr(C)]
struct DownloadBlockParams {
    buffer: [u8; 1024],
    size: i32,
    result: i32,
}

/// `SecrSifDownloadGetKbitParams`.
#[repr(C)]
struct DownloadGetKbitParams {
    port: i32,
    slot: i32,
    kbit: [u8; 16],
    result: i32,
}

/// `SecrSifDownloadGetKcParams`.
#[repr(C)]
struct DownloadGetKcParams {
    port: i32,
    slot: i32,
    kc: [u8; 16],
    result: i32,
}

/// `SecrSifDownloadGetIcvps2Params`.
#[repr(C)]
struct DownloadGetIcvps2Params {
    icvps2: [u8; 8],
    result: i32,
}

/// `SecrSifDiskBootHeaderParams`.
#[repr(C)]
struct DiskBootHeaderParams {
    buffer: [u8; 1024],
    bit_table: BitTable,
    size: i32,
    result: i32,
}

/// `SecrSifDiskBootBlockParams`.
#[repr(C)]
struct DiskBootBlockParams {
    source: [u8; 1024],
    destination: [u8; 1024],
    size: i32,
    result: i32,
}

struct Inner {
    qds: [SifRpcDataQueue; 7],
    sds: [SifRpcServerData; 7],
    tids: [i32; 7],
    buffer: [u8; 0x1000],
}

static mut DATA: Inner = Inner {
    qds: [
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
    ],
    sds: [
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
    ],
    tids: [0; 7],
    buffer: [0; 0x1000],
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

// ---- handlers ----

extern "C" fn h_download_header(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DownloadHeaderParams;
        (*p).result = SecrDownloadHeader(
            (*p).port,
            (*p).slot,
            (*p).buffer.as_mut_ptr() as *mut c_void,
            core::ptr::addr_of_mut!((*p).bit_table) as *mut c_void,
            core::ptr::addr_of_mut!((*p).size),
        );
        buffer
    }
}

extern "C" fn h_download_block(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DownloadBlockParams;
        (*p).result = SecrDownloadBlock(
            (*p).buffer.as_ptr() as *const c_void,
            (*p).size as u32,
        );
        buffer
    }
}

extern "C" fn h_download_get_kbit(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DownloadGetKbitParams;
        (*p).result = SecrDownloadGetKbit(
            (*p).port,
            (*p).slot,
            (*p).kbit.as_mut_ptr() as *mut c_void,
        );
        buffer
    }
}

extern "C" fn h_download_get_kc(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DownloadGetKcParams;
        (*p).result = SecrDownloadGetKc(
            (*p).port,
            (*p).slot,
            (*p).kc.as_mut_ptr() as *mut c_void,
        );
        buffer
    }
}

extern "C" fn h_download_get_icvps2(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DownloadGetIcvps2Params;
        (*p).result = SecrDownloadGetICVPS2((*p).icvps2.as_mut_ptr() as *mut c_void);
        buffer
    }
}

extern "C" fn h_disk_boot_header(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DiskBootHeaderParams;
        (*p).result = SecrDiskBootHeader(
            (*p).buffer.as_mut_ptr() as *mut c_void,
            core::ptr::addr_of_mut!((*p).bit_table) as *mut c_void,
            core::ptr::addr_of_mut!((*p).size),
        );
        buffer
    }
}

extern "C" fn h_disk_boot_block(_f: i32, buffer: *mut c_void, _n: i32) -> *mut c_void {
    unsafe {
        let p = buffer as *mut DiskBootBlockParams;
        (*p).result = SecrDiskBootBlock(
            (*p).source.as_ptr() as *const c_void,
            (*p).destination.as_mut_ptr() as *mut c_void,
            (*p).size as u32,
        );
        buffer
    }
}

// ---- threads ----

#[inline(never)]
fn rpc_thread_common(idx: usize, sid: i32, handler: SifRpcFunc) {
    unsafe {
        let d = data();
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        sceSifInitRpc(0);
        let qd = (*d).qds.as_mut_ptr().add(idx);
        sceSifSetRpcQueue(qd, GetThreadId());
        sceSifRegisterRpc(
            (*d).sds.as_mut_ptr().add(idx),
            sid,
            handler,
            (*d).buffer.as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
    }
}

extern "C" fn t_download_header(_p: *mut c_void) {
    rpc_thread_common(0, SID_DOWNLOAD_HEADER, h_download_header);
}
extern "C" fn t_download_block(_p: *mut c_void) {
    rpc_thread_common(1, SID_DOWNLOAD_BLOCK, h_download_block);
}
extern "C" fn t_download_get_kbit(_p: *mut c_void) {
    rpc_thread_common(2, SID_DOWNLOAD_GET_KBIT, h_download_get_kbit);
}
extern "C" fn t_download_get_kc(_p: *mut c_void) {
    rpc_thread_common(3, SID_DOWNLOAD_GET_KC, h_download_get_kc);
}
extern "C" fn t_download_get_icvps2(_p: *mut c_void) {
    rpc_thread_common(4, SID_DOWNLOAD_GET_ICVPS2, h_download_get_icvps2);
}
extern "C" fn t_disk_boot_header(_p: *mut c_void) {
    rpc_thread_common(5, SID_DISK_BOOT_HEADER, h_disk_boot_header);
}
extern "C" fn t_disk_boot_block(_p: *mut c_void) {
    rpc_thread_common(6, SID_DISK_BOOT_BLOCK, h_disk_boot_block);
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `secrsif` v1.1 dummy export table (defined in asm below).
    static _exp_secrsif: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_secrsif))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let d = data();
        let entries: [extern "C" fn(*mut c_void); 7] = [
            t_download_header,
            t_download_block,
            t_download_get_kbit,
            t_download_get_kc,
            t_download_get_icvps2,
            t_disk_boot_header,
            t_disk_boot_block,
        ];
        let mut i = 0usize;
        while i < 7 {
            let param = IopThread {
                attr: 0x0200_0000, // TH_C
                option: 0,
                func: *entries.as_ptr().add(i) as *const c_void,
                stack_size: 0x800,
                priority: 0x28,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            *(*d).tids.as_mut_ptr().add(i) = tid;
            if tid == 0 {
                return MODULE_NO_RESIDENT_END;
            }
            StartThread(tid, core::ptr::null_mut());
            i += 1;
        }
        MODULE_RESIDENT_END
    }
}

// secrsif v1.1 dummy export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_secrsif\n",
    "_exp_secrsif:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"secrsif\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);
