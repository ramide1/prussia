//! `mcserv` IOP module (ps2sdk XMCSERV port, RPC layer): serves
//! the EE `libmc` client on SID `0x80000400` with both protocol
//! generations (old MCMAN 0x70-0x80 and XMCMAN 0x01-0x33), the
//! upstream `mcRpcStat_t` response slot, and the SIF-DMA
//! end-parameter appendages for read/get-info/chdir/getdir.
//!
//! Backend: the real mcman library, imported through the
//! `mcman` v2.3 import table (feature `mcman-imports` in
//! `prussia_iop_rt`); every `_Mc*` op below is a transliteration
//! of the upstream mcserv.c function over those imports,
//! including the EE payload splits (16/64-byte alignment
//! head/tail in `mcEndParam_t`/`mcEndParam2_t`) and the
//! post-op `McReplaceBadBlock`.
//!
//! Documented deviation: upstream `_McEraseBlock`/`_McReadPage`/
//! `_McWritePage` transform the port to `(port & 1) + 2` for the
//! Sony-era McEraseBlock calling convention; our mcman indexes
//! its devinfo by the EE port directly, so the port goes
//! through unchanged (see op_erase_block).
//!
//! The DEV9 variant is the `xfromserv` cargo feature
//! (`BUILDING_XFROMSERV` + `BUILDING_XMCSERV` upstream):
//! SID `0x80000480`, module `xfrmserv` v3.1, export table
//! `xfromsrv`; the EE client only ever drives the SIO2
//! interface, so the flavor is load/bind-level parity.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o mcserv.irx
//! target/iop/release/prussia_iop_mcserv`.
//!
//! NOTE on statics access: every access to the module statics
//! goes through `black_box` / `#[inline(never)]` helpers below
//! (srxfixup HI16/LO16 pairing, see ramdrv).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, DeleteThread, RegisterLibraryEntries,
    ReleaseLibraryEntries, TerminateThread,
};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifDmaStat, sceSifGetOtherData, sceSifInit, sceSifInitRpc,
    sceSifRegisterRpc, sceSifRemoveRpc, sceSifRemoveRpcQueue, sceSifRpcLoop, sceSifSetDma,
    sceSifSetRpcQueue, IrxExportTable, McCheckBlock, McChDir, McClose, McDataChecksum,
    McDelete, McDetectCard, McDetectCard2, McEraseBlock2, McFlush, McFormat, McGetDir,
    McGetEntSpace, McGetFormat, McGetFreeClusters, McGetModuleInfo, McGetMcType, McOpen,
    McRead, McReadPage, McReadPS1PDACard, McReplaceBadBlock, McRetOnly, McSeek, McSetFileInfo,
    McUnformat, McWrite, McWritePage, McWritePS1PDACard, SifDmaTransfer, SifRpcDataQueue,
    SifRpcFunc, SifRpcReceiveData, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

#[cfg(feature = "xfromserv")]
irx_id!("xfrmserv", 3, 1);
#[cfg(not(feature = "xfromserv"))]
irx_id!("mcserv", 2, 8);

/// mc RPC service id (`MCSERV_RPC_ID`): `0x80000480` for the
/// XFROMSERV build, `0x80000400` otherwise.
#[cfg(feature = "xfromserv")]
const SID_SIO2: i32 = 0x8000_0480u32 as i32;
#[cfg(not(feature = "xfromserv"))]
const SID_SIO2: i32 = 0x8000_0400u32 as i32;
/// RPC thread priority (mcserv.c).
const RPC_PRIORITY: i32 = 0x68;
/// Claimed mcserv version (`MODVER`): 0x301 for XFROMSERV,
/// else 0x208 (XMCSERV).
#[cfg(feature = "xfromserv")]
const MCSERV_VERSION: u32 = 0x301;
#[cfg(not(feature = "xfromserv"))]
const MCSERV_VERSION: u32 = 0x208;

/// `mcDescParam_t` (libmc-common.h), 48 bytes.
#[repr(C)]
struct DescParam {
    fd: i32,
    port: i32,
    slot: i32,
    size: i32,
    offset: i32,
    origin: i32,
    buffer: u32,
    param: u32,
    data: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<DescParam>() == 48);

/// `mcNameParam_t` (mcserv.h), 1044 bytes.
#[repr(C)]
struct NameParam {
    port: i32,
    slot: i32,
    flags: i32,
    maxent: i32,
    ptr: u32,
    name: [u8; 1024],
}

const _: () = assert!(core::mem::size_of::<NameParam>() == 1044);

/// `mcEndParam_t` (libmc-common.h), 64 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct EndParam {
    size1: i32,
    size2: i32,
    dest1: *mut c_void,
    dest2: *mut c_void,
    src1: [u8; 16],
    src2: [u8; 16],
    unused: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<EndParam>() == 64);

impl EndParam {
    fn zeroed() -> Self {
        Self {
            size1: 0,
            size2: 0,
            dest1: core::ptr::null_mut(),
            dest2: core::ptr::null_mut(),
            src1: [0; 16],
            src2: [0; 16],
            unused: [0; 16],
        }
    }
}

/// `mcEndParam2_t` (libmc-common.h), 192 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct EndParam2 {
    size1: i32,
    size2: i32,
    dest1: *mut c_void,
    dest2: *mut c_void,
    src1: [u8; 64],
    src2: [u8; 64],
    formatted: i32,
    unused: [u8; 44],
}

const _: () = assert!(core::mem::size_of::<EndParam2>() == 192);

impl EndParam2 {
    fn zeroed() -> Self {
        Self {
            size1: 0,
            size2: 0,
            dest1: core::ptr::null_mut(),
            dest2: core::ptr::null_mut(),
            src1: [0; 64],
            src2: [0; 64],
            formatted: 0,
            unused: [0; 44],
        }
    }
}

/// `mcRpcStat_t`: the response slot returned for every call.
#[repr(C)]
#[derive(Clone, Copy)]
struct RpcStat {
    result: i32,
    mcserv_version: u32,
    mcman_version: u32,
}

#[repr(C, align(16))]
struct RpcBuf([u8; 2048]);
#[repr(C, align(16))]
struct WorkBuf([u8; 8192]);

static mut QD: SifRpcDataQueue = SifRpcDataQueue::new();
static mut SD: SifRpcServerData = SifRpcServerData::new();
static mut RPC_BUF: RpcBuf = RpcBuf([0; 2048]);
static mut WORK_BUF: WorkBuf = WorkBuf([0; 8192]);
static mut RPC_STAT: RpcStat = RpcStat {
    result: 0,
    mcserv_version: 0,
    mcman_version: 0,
};
static mut IN_RPC: bool = false;
static mut RPC_TID: i32 = 0;

#[inline(never)]
fn rpc_stat() -> &'static mut RpcStat {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(RPC_STAT));
    unsafe { &mut *p }
}

fn set_in_rpc(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(IN_RPC));
    unsafe { *p = v };
}

fn in_rpc() -> bool {
    let p = core::hint::black_box(core::ptr::addr_of!(IN_RPC));
    unsafe { *p }
}

#[inline(never)]
fn rpc_tid_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_TID))
}

#[inline(never)]
fn qd_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(QD))
}

#[inline(never)]
fn sd_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD))
}

#[inline(never)]
fn exp_mcserv_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_mcserv))
}

#[inline(never)]
fn work_buf() -> &'static mut [u8; 8192] {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(WORK_BUF));
    unsafe { &mut (*p).0 }
}

/// DMA `size` bytes from IOP `src` to EE address `dest`, then wait
/// (upstream: CpuSuspendIntr around sceSifSetDma, DelayThread poll).
fn dma_to_ee(src: *const u8, dest: u32, size: usize) {
    let dmat = SifDmaTransfer {
        src: src as *mut u8,
        dest: dest as *mut u8,
        size: size as i32,
        attr: 0,
    };
    let qid = prussia_iop_kernel::intr::interrupts_free(|_| unsafe { sceSifSetDma(&dmat, 1) });
    if qid != 0 {
        while unsafe { sceSifDmaStat(qid) } >= 0 {
            let _ = prussia_iop_kernel::thread::delay(100);
        }
    }
}

/// Pull `size` bytes from EE address `ee_addr` into IOP `dst`
/// (`sceSifGetOtherData`, sync).
fn pull_from_ee(ee_addr: u32, dst: *mut u8, size: usize) {
    let mut rd = SifRpcReceiveData {
        pkt_addr: core::ptr::null_mut(),
        rpc_id: 0,
        sema_id: 0,
        mode: 0,
        src: ee_addr as *mut c_void,
        dest: dst as *mut c_void,
        size: size as i32,
    };
    unsafe {
        sceSifGetOtherData(
            &mut rd,
            ee_addr as *mut c_void,
            dst as *mut c_void,
            size as i32,
            0,
        );
    }
}

fn desc(buf: *const c_void) -> *const DescParam {
    buf as *const DescParam
}

fn namep(buf: *const c_void) -> *const NameParam {
    buf as *const NameParam
}

// --- operations (mcserv.c _Mc* ports over the mcman library) ---

fn op_init(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let r = unsafe { McRetOnly(d.fd) };
    let mi = unsafe { McGetModuleInfo() };
    let st = rpc_stat();
    st.mcserv_version = MCSERV_VERSION;
    st.mcman_version = unsafe { (*mi).version } as u32;
    r
}

fn op_open(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    unsafe { McOpen(n.port, n.slot, n.name.as_ptr(), n.flags) }
}

fn op_close(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McClose(d.fd) }
}

fn op_seek(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McSeek(d.fd, d.offset, d.origin) }
}

fn op_flush(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McFlush(d.fd) }
}

fn op_format(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McFormat(d.port, d.slot) }
}

fn op_unformat(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McUnformat(d.port, d.slot) }
}

fn op_delete(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    unsafe { McDelete(n.port, n.slot, n.name.as_ptr(), n.flags) }
}

fn op_get_ent_space(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    unsafe { McGetEntSpace(n.port, n.slot, n.name.as_ptr()) }
}

fn op_check_block(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    unsafe { McCheckBlock(d.port, d.slot, d.offset) }
}

/// `_McRead` (old protocol, 16-byte alignment split).
fn op_read(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let mut ep = EndParam::zeroed();
    let mut eedata = d.buffer;
    ep.size1 = d.size;
    if d.size > 16 {
        // (((addr-1) & ~0xf) - (addr-16)) with MIPS int semantics:
        ep.size1 = (((eedata.wrapping_sub(1)) & 0xffff_fff0)
            .wrapping_sub(eedata.wrapping_sub(16))) as i32;
    }
    ep.size2 = (d.size - ep.size1) & 0xf;
    let mut left = (d.size - ep.size1) - ep.size2;
    if ep.size2 != 0 {
        ep.dest2 = (eedata.wrapping_add(ep.size1 as u32).wrapping_add(left as u32))
            as *mut c_void;
    }
    let mut file_offset = 0i32;
    let mut size_readed = 0i32;
    'finish: {
        if ep.size1 != 0 {
            size_readed = unsafe { McRead(d.fd, ep.src1.as_mut_ptr(), ep.size1) };
            if size_readed < 0 {
                ep.size1 = 0;
                ep.size2 = 0;
                break 'finish;
            }
            file_offset = size_readed;
            ep.dest1 = eedata as *mut c_void;
            eedata = eedata.wrapping_add(size_readed as u32);
            if size_readed != ep.size1 {
                ep.size1 = size_readed;
                ep.size2 = 0;
                size_readed = 0;
                break 'finish;
            }
            size_readed = 0;
        }
        while left > 0 {
            let to_read = core::cmp::min(left, 8192);
            let work = work_buf().as_mut_ptr();
            size_readed = unsafe { McRead(d.fd, work, to_read) };
            if size_readed < 0 {
                ep.size2 = 0;
                break 'finish;
            }
            dma_to_ee(work, eedata, size_readed as usize);
            file_offset += size_readed;
            left -= size_readed;
            eedata = eedata.wrapping_add(size_readed as u32);
            if to_read != size_readed {
                ep.size2 = 0;
                size_readed = 0;
                break 'finish;
            }
            size_readed = 0;
        }
        if ep.size2 == 0 {
            break 'finish;
        }
        size_readed = unsafe { McRead(d.fd, ep.src2.as_mut_ptr(), ep.size2) };
        if size_readed < 0 {
            ep.size2 = 0;
            break 'finish;
        }
        file_offset += size_readed;
        ep.size2 = size_readed;
        size_readed = 0;
    }
    dma_to_ee(
        &ep as *const EndParam as *const u8,
        d.param,
        core::mem::size_of::<EndParam>(),
    );
    if size_readed != 0 {
        size_readed
    } else {
        file_offset
    }
}

/// `_McRead2` (XMCMAN protocol, 64-byte alignment split).
fn op_read2(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let mut ep = EndParam2::zeroed();
    let mut eedata = d.buffer;
    ep.size1 = d.size;
    if d.size > 64 {
        ep.size1 = (((eedata.wrapping_sub(1)) & 0xffff_ffc0)
            .wrapping_sub(eedata.wrapping_sub(64))) as i32;
    }
    ep.size2 = (d.size - ep.size1) & 0x3f;
    let mut left = (d.size - ep.size1) - ep.size2;
    if ep.size2 != 0 {
        ep.dest2 = (eedata.wrapping_add(ep.size1 as u32).wrapping_add(left as u32))
            as *mut c_void;
    }
    let mut file_offset = 0i32;
    let mut size_readed = 0i32;
    'finish: {
        if ep.size1 != 0 {
            size_readed = unsafe { McRead(d.fd, ep.src1.as_mut_ptr(), ep.size1) };
            if size_readed < 0 {
                ep.size1 = 0;
                ep.size2 = 0;
                break 'finish;
            }
            file_offset = size_readed;
            ep.dest1 = eedata as *mut c_void;
            eedata = eedata.wrapping_add(size_readed as u32);
            if size_readed != ep.size1 {
                ep.size1 = size_readed;
                ep.size2 = 0;
                size_readed = 0;
                break 'finish;
            }
            size_readed = 0;
        }
        while left > 0 {
            let to_read = core::cmp::min(left, 8192);
            let work = work_buf().as_mut_ptr();
            size_readed = unsafe { McRead(d.fd, work, to_read) };
            if size_readed < 0 {
                ep.size2 = 0;
                break 'finish;
            }
            if size_readed == to_read {
                dma_to_ee(work, eedata, size_readed as usize);
            } else {
                ep.size2 = size_readed & 0x3f;
                if ep.size2 != 0 {
                    let tail_at = (size_readed & !0x3f) as usize;
                    ep.dest2 = eedata.wrapping_add(tail_at as u32) as *mut c_void;
                    unsafe {
                        core::ptr::copy_nonoverlapping(
                            work.add(tail_at),
                            ep.src2.as_mut_ptr(),
                            ep.size2 as usize,
                        );
                    }
                }
                if ep.size2 != size_readed {
                    dma_to_ee(work, eedata, (size_readed - ep.size2) as usize);
                }
            }
            file_offset += size_readed;
            left -= size_readed;
            eedata = eedata.wrapping_add(size_readed as u32);
            if to_read != size_readed {
                size_readed = 0;
                break 'finish;
            }
            size_readed = 0;
        }
        if ep.size2 == 0 {
            break 'finish;
        }
        size_readed = unsafe { McRead(d.fd, ep.src2.as_mut_ptr(), ep.size2) };
        if size_readed < 0 {
            ep.size2 = 0;
            break 'finish;
        }
        file_offset += size_readed;
        ep.size2 = size_readed;
        size_readed = 0;
    }
    dma_to_ee(
        &ep as *const EndParam2 as *const u8,
        d.param,
        core::mem::size_of::<EndParam2>(),
    );
    if size_readed != 0 {
        size_readed
    } else {
        file_offset
    }
}

/// `_McWrite`.
fn op_write(buf: *mut c_void) -> i32 {
    let d = unsafe { &mut *(desc(buf) as *mut DescParam) };
    let mut written = 0i32;
    if d.origin != 0 {
        let r = unsafe { McWrite(d.fd, d.data.as_ptr(), d.origin) };
        if r != d.origin {
            return r;
        }
    }
    while d.size > 0 {
        let to_write = core::cmp::min(d.size, 8192);
        let work = work_buf().as_mut_ptr();
        pull_from_ee(d.buffer, work, to_write as usize);
        let r = unsafe { McWrite(d.fd, work, to_write) };
        if r != to_write {
            if r < 0 {
                return r;
            }
            return r + written;
        }
        written += to_write;
        d.size -= to_write;
        d.buffer = d.buffer.wrapping_add(to_write as u32);
    }
    written
}

/// `_McGetDir`: one entry per McGetDir call, DMA'd to the EE.
fn op_get_dir(buf: *mut c_void) -> i32 {
    let n = unsafe { &mut *(namep(buf) as *mut NameParam) };
    let mut entries = 0i32;
    let mut flags = n.flags;
    let mut maxent = n.maxent - 1;
    let mut mct = n.ptr;
    while maxent > -1 {
        let work = work_buf().as_mut_ptr();
        let r = unsafe {
            McGetDir(
                n.port,
                n.slot,
                n.name.as_ptr(),
                flags & 0xffff,
                1,
                work as *mut c_void,
            )
        };
        if r < 0 {
            return r;
        }
        if r == 0 {
            break;
        }
        entries += 1;
        dma_to_ee(work, mct, 64);
        flags = 1;
        mct = mct.wrapping_add(64);
        maxent -= 1;
    }
    entries
}

/// `_McChDir`.
fn op_chdir(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    let work = work_buf();
    work[..1024].fill(0);
    let workp = work.as_mut_ptr();
    let r = unsafe { McChDir(n.port, n.slot, n.name.as_ptr(), workp) };
    dma_to_ee(workp, n.ptr, 1024);
    r
}

/// `_McGetInfo` (old protocol).
fn op_get_info(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let mut ep = EndParam::zeroed();
    let mut mc_free = 0i32;
    let r = unsafe { McDetectCard(d.port, d.slot) };
    if d.size > 0 {
        ep.size1 = unsafe { McGetMcType(d.port, d.slot) };
    }
    ep.size2 = 0;
    if r >= -1 && d.offset != 0 {
        mc_free = unsafe { McGetFreeClusters(d.port, d.slot) };
        if mc_free >= 0 {
            ep.size2 = mc_free;
        }
    }
    dma_to_ee(
        &ep as *const EndParam as *const u8,
        d.param,
        core::mem::size_of::<EndParam>(),
    );
    if mc_free < 0 {
        mc_free
    } else {
        r
    }
}

/// `_McGetInfo2` (XMCMAN protocol).
fn op_get_info2(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let mut ep = EndParam2::zeroed();
    let mut mc_free = 0i32;
    let r = unsafe { McDetectCard2(d.port, d.slot) };
    if d.origin > 0 {
        ep.size1 = unsafe { McGetMcType(d.port, d.slot) };
    }
    if r < -1 {
        ep.size2 = 0;
        ep.formatted = 0;
    } else {
        if d.offset > 0 {
            mc_free = unsafe { McGetFreeClusters(d.port, d.slot) };
            ep.size2 = if mc_free < 0 { 0 } else { mc_free };
        }
        if d.size > 0 {
            ep.formatted = if unsafe { McGetFormat(d.port, d.slot) } > 0 {
                1
            } else {
                0
            };
        }
    }
    dma_to_ee(
        &ep as *const EndParam2 as *const u8,
        d.param,
        core::mem::size_of::<EndParam2>(),
    );
    if mc_free < 0 {
        mc_free
    } else {
        r
    }
}

/// `_McEraseBlock`. Deviation: upstream transforms the port to
/// `(port & 1) + 2` for the Sony-era McEraseBlock; our mcman
/// indexes devinfo by the EE port directly, so the port and
/// slot go through unchanged to McEraseBlock2.
fn op_erase_block(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let work = work_buf();
    if unsafe { McGetMcType(d.port, d.slot) } == 2 {
        let r = unsafe {
            McEraseBlock2(
                d.port,
                d.slot,
                d.offset,
                core::ptr::null_mut(),
                core::ptr::null_mut(),
            )
        };
        if r != 0 {
            return r;
        }
        if d.origin == -1 {
            return r;
        }
        work[..512].fill(d.origin as u8);
        let mut eccbuf = [0u8; 16];
        let wp = work.as_ptr();
        unsafe {
            McDataChecksum(wp, eccbuf.as_mut_ptr());
            McDataChecksum(wp.add(128), eccbuf.as_mut_ptr().add(3));
            McDataChecksum(wp.add(256), eccbuf.as_mut_ptr().add(6));
            McDataChecksum(wp.add(384), eccbuf.as_mut_ptr().add(9));
        }
        let mut pagenum = 0i32;
        let mut r = 0i32;
        loop {
            r = unsafe {
                McWritePage(
                    d.port,
                    d.slot,
                    (d.offset << 4) + pagenum,
                    work.as_ptr(),
                    eccbuf.as_ptr(),
                )
            };
            pagenum += 1;
            if pagenum >= 16 {
                break;
            }
        }
        return r;
    }
    work[..128].fill(d.origin as u8);
    unsafe { McWritePS1PDACard(d.port, d.slot, d.offset, work.as_mut_ptr()) }
}

/// `_McReadPage`. Deviation: port transform dropped (see
/// op_erase_block); the PS2 branch ignores the McReadPage
/// result exactly like upstream (returns 0).
fn op_read_page(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let mut ep = EndParam::zeroed();
    ep.dest1 = d.buffer as *mut c_void;
    let fastsize = (d.buffer & 0xf) as usize;
    let work = work_buf().as_mut_ptr();
    let r = if unsafe { McGetMcType(d.port, d.slot) } == 2 {
        unsafe { McReadPage(d.port, d.slot, d.fd, work.add(fastsize)) };
        0
    } else {
        unsafe { core::ptr::write_bytes(work.add(fastsize), 0, 512) };
        unsafe { McReadPS1PDACard(d.port, d.slot, d.fd, work.add(fastsize)) }
    };
    if fastsize == 0 {
        dma_to_ee(work, d.buffer, 512);
    } else {
        let srcbase = ep.src1.as_mut_ptr();
        let mut i = 0usize;
        let mut j = fastsize;
        while j < 16 {
            unsafe { *srcbase.add(i) = *work.add(j) };
            j += 1;
            i += 1;
        }
        let mut j = 0usize;
        while j < 16 {
            unsafe { *srcbase.add(i) = *work.add(512 + j) };
            j += 1;
            i += 1;
        }
        dma_to_ee(
            unsafe { work.add(16) },
            d.buffer.wrapping_sub((fastsize as u32).wrapping_sub(16)),
            496,
        );
    }
    dma_to_ee(
        &ep as *const EndParam as *const u8,
        d.param,
        core::mem::size_of::<EndParam>(),
    );
    r
}

/// `_McWritePage`. Deviation: port transform dropped (see
/// op_erase_block).
fn op_write_page(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let fastsize = (d.buffer & 0xf) as usize;
    let work = work_buf().as_mut_ptr();
    if fastsize == 0 {
        pull_from_ee(d.buffer, work, 512);
    } else {
        pull_from_ee(
            d.buffer.wrapping_sub((fastsize as u32).wrapping_sub(16)),
            work,
            496,
        );
        let mut i = fastsize;
        while i < 16 {
            unsafe { *work.add(i) = d.data[i - fastsize] };
            i += 1;
        }
        let mut j = 16usize;
        let mut i = 0usize;
        while i < fastsize {
            unsafe { *work.add(496 + j) = d.data[j - fastsize] };
            i += 1;
            j += 1;
        }
    }
    let mut eccbuf = [0u8; 16];
    unsafe {
        McDataChecksum(work.add(fastsize), eccbuf.as_mut_ptr());
        McDataChecksum(work.add(128), eccbuf.as_mut_ptr().add(3));
        McDataChecksum(work.add(256), eccbuf.as_mut_ptr().add(6));
        McDataChecksum(work.add(384), eccbuf.as_mut_ptr().add(9));
    }
    unsafe {
        McWritePage(
            d.port,
            d.slot,
            d.fd,
            work.add(fastsize),
            eccbuf.as_ptr(),
        )
    }
}

/// `_McSetFileInfo`.
fn op_set_file_info(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    let work = work_buf().as_mut_ptr();
    pull_from_ee(n.ptr, work, 64);
    unsafe {
        McSetFileInfo(
            n.port,
            n.slot,
            n.name.as_ptr(),
            work as *mut c_void,
            n.flags,
        )
    }
}


extern "C" fn cb_rpc(fno: i32, buf: *mut c_void, _size: i32) -> *mut c_void {
    // mcserv-1300 (non-XMCSERV): XMCSERV-only function numbers
    // (small aliases 0x01..0x33 and the extra 0xFE init alias) are
    // not handled, exactly as upstream's #ifdef dispatch.
    #[cfg(feature = "mcserv1300")]
    if fno == 0xFE || (0x01..=0x33).contains(&fno) {
        let _ = buf;
        set_in_rpc(true);
        set_in_rpc(false);
        return rpc_stat() as *mut RpcStat as *mut c_void;
    }
    set_in_rpc(true);
    let mut handled = true;
    // Upstream reads the command from the RPC number argument;
    // sceSifExecRequest delivers it as `fno`.
    let result = match fno {
        // Old MCMAN protocol (0x70..0x80) and XMCMAN protocol
        // (0x01..0x33) share the dispatch, as in the XMCSERV build.
        0x70 | 0xFE => op_init(buf),
        0x71 | 0x02 => op_open(buf),
        0x72 | 0x03 => op_close(buf),
        0x73 => op_read(buf),
        0x05 => op_read2(buf),
        0x74 | 0x06 => op_write(buf),
        0x75 | 0x04 => op_seek(buf),
        0x76 | 0x0D => op_get_dir(buf),
        0x77 | 0x10 => op_format(buf),
        0x78 => op_get_info(buf),
        0x01 => op_get_info2(buf),
        0x79 | 0x0F => op_delete(buf),
        0x7A | 0x0A => op_flush(buf),
        0x7B | 0x0C => op_chdir(buf),
        0x7C | 0x0E => op_set_file_info(buf),
        0x7D => op_erase_block(buf),
        0x7E => op_read_page(buf),
        0x7F => op_write_page(buf),
        0x80 | 0x11 => op_unformat(buf),
        0x12 => op_get_ent_space(buf),
        0x33 => op_check_block(buf),
        _ => {
            // Unknown function: do not touch rpc_stat.result
            // (libmc version detection depends on it).
            handled = false;
            0
        }
    };
    if handled {
        rpc_stat().result = result;
        let _ = unsafe { McReplaceBadBlock() };
    }
    set_in_rpc(false);
    rpc_stat() as *mut RpcStat as *mut c_void
}

extern "C" fn rpc_thread(_arg: *mut c_void) {
    if unsafe { sceSifCheckInit() } == 0 {
        unsafe { sceSifInit() };
    }
    unsafe {
        sceSifInitRpc(0);
        let qd_p = qd_ptr();
        sceSifSetRpcQueue(qd_p, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = cb_rpc;
        sceSifRegisterRpc(
            sd_ptr(),
            SID_SIO2,
            f,
            core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUF)) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd_p,
        );
        sceSifRpcLoop(qd_p);
    }
}

/// Empty export slot (`_dummy` in exports.tab).
#[no_mangle]
pub extern "C" fn _dummy() {}

extern "C" {
    /// `mcserv` v1.1 dummy export table (asm below).
    static _exp_mcserv: IrxExportTable;
}

#[no_mangle]
pub extern "C" fn iop_main(argc: i32, _argv: *mut u8) -> i32 {
    if argc < 0 {
        // Unload request (upstream convention).
        if in_rpc() {
            return MODULE_REMOVABLE_END;
        }
        let mut state = 0i32;
        unsafe { CpuSuspendIntr(&mut state) };
        let release_res = unsafe { ReleaseLibraryEntries(exp_mcserv_ptr()) };
        unsafe { CpuResumeIntr(state) };
        if release_res == 0 || release_res == -213 {
            let tid = unsafe { *rpc_tid_ptr() };
            if tid > 0 {
                unsafe {
                    TerminateThread(tid);
                    DeleteThread(tid);
                }
            }
            unsafe {
                sceSifRemoveRpc(sd_ptr(), qd_ptr());
                sceSifRemoveRpcQueue(qd_ptr());
            }
            return MODULE_NO_RESIDENT_END;
        }
        return MODULE_REMOVABLE_END;
    }
    if unsafe { RegisterLibraryEntries(exp_mcserv_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    match Thread::spawn_with_stack(rpc_thread, RPC_PRIORITY, 0x1000) {
        Ok(t) => {
            unsafe { *rpc_tid_ptr() = t.id() };
            if t.start(core::ptr::null_mut()).is_err() {
                return MODULE_NO_RESIDENT_END;
            }
            core::mem::forget(t);
        }
        Err(_) => return MODULE_NO_RESIDENT_END,
    }
    MODULE_RESIDENT_END
}

// Dummy export table (`mcserv` v1.1): entries mirror exports.tab
// (_start, _dummy x3, _start, _dummy x3). The xfromserv flavor
// only renames the table (`xfromsrv`, upstream exports.tab).
#[cfg(feature = "xfromserv")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mcserv\n",
    "_exp_mcserv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"xfromsrv\"\n",
    ".word _start\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _start\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word 0\n",
);
#[cfg(not(feature = "xfromserv"))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mcserv\n",
    "_exp_mcserv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"mcserv\\0\\0\"\n",
    ".word _start\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _start\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word 0\n",
);
