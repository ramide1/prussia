//! `mcserv` IOP module (ps2sdk XMCSERV port, RPC layer): serves
//! the EE `libmc` client on SID `0x80000400` with both protocol
//! generations (old MCMAN 0x70-0x80 and XMCMAN 0x01-0x33), the
//! upstream `mcRpcStat_t` response slot, and the SIF-DMA
//! end-parameter appendages for read/get-info/chdir/getdir.
//!
//! Backend scope (documented deviation, Phase A step 1): no
//! mcman library behind it yet, so every operation reports the
//! upstream no-card outcomes -- detect fails with
//! `sceMcResFailDetect` (-12), invalid-fd ops with
//! `sceMcResDeniedPermit` (-5), end-params are zeroed (type
//! `sceMcTypeNoCard`, no free clusters, not formatted), read-page
//! DMAs a zeroed page. Write paths still pull their EE payloads
//! with `sceSifGetOtherData` exactly like upstream before the
//! backend rejects them. `McReplaceBadBlock` (called after every
//! handled op upstream) is a no-op without a card.
//!
//! The DEV9 variant (`xfromserv`, SID `0x80000480`) is not built;
//! the EE client only ever drives the SIO2 interface.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o mcserv.irx
//! target/iop/release/prussia_iop_mcserv`.
//!
//! NOTE on statics access: every access to `RPC_STAT`/`IN_RPC`
//! goes through the `black_box` helpers below (srxfixup HI16/LO16
//! pairing, see ramdrv).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_kernel::thread::Thread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifDmaStat, sceSifGetOtherData, sceSifInit, sceSifInitRpc,
    sceSifRegisterRpc, sceSifRpcLoop, sceSifSetDma, sceSifSetRpcQueue, IrxExportTable,
    SifDmaTransfer, SifRpcDataQueue, SifRpcFunc, SifRpcReceiveData, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("mcserv", 2, 8);

/// SIO2 mc RPC service id (`MCSERV_RPC_ID`, non-XFROMSERV build).
const SID_SIO2: i32 = 0x8000_0400u32 as i32;
/// RPC thread priority (mcserv.c).
const RPC_PRIORITY: i32 = 0x68;
/// Claimed mcserv version (`MODVER` XMCSERV).
const MCSERV_VERSION: u32 = 0x208;
/// Claimed mcman version (stub backend; EE libmc requires >= 0x206
/// to accept the XMCMAN protocol path).
const MCMAN_VERSION: u32 = 0x206;

/// `sceMcResDeniedPermit` (invalid fd).
const RES_DENIED_PERMIT: i32 = -5;
/// `sceMcResFailDetect` (no card detected).
const RES_FAIL_DETECT: i32 = -12;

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

fn rpc_stat() -> &'static mut RpcStat {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(RPC_STAT));
    unsafe { &mut *p }
}

fn set_in_rpc(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(IN_RPC));
    unsafe { *p = v };
}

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

// --- operations (backend: no card; see module docs) ---

fn op_init(buf: *mut c_void) -> i32 {
    let _d = unsafe { &*desc(buf) };
    let st = rpc_stat();
    st.mcserv_version = MCSERV_VERSION;
    st.mcman_version = MCMAN_VERSION;
    0
}

fn op_open(buf: *mut c_void) -> i32 {
    let _n = unsafe { &*namep(buf) };
    RES_FAIL_DETECT
}

fn op_invalid_fd() -> i32 {
    RES_DENIED_PERMIT
}

fn op_read(buf: *mut c_void, new_proto: bool) -> i32 {
    let d = unsafe { &*desc(buf) };
    if new_proto {
        let ep = EndParam2::zeroed();
        dma_to_ee(
            &ep as *const EndParam2 as *const u8,
            d.param,
            core::mem::size_of::<EndParam2>(),
        );
    } else {
        let ep = EndParam::zeroed();
        dma_to_ee(
            &ep as *const EndParam as *const u8,
            d.param,
            core::mem::size_of::<EndParam>(),
        );
    }
    RES_DENIED_PERMIT
}

fn op_write(buf: *mut c_void) -> i32 {
    let mut d = unsafe { &mut *(desc(buf) as *mut DescParam) };
    if d.origin != 0 {
        // McWrite(fd, data, origin) on an invalid fd fails here.
        return RES_DENIED_PERMIT;
    }
    while d.size > 0 {
        let chunk = core::cmp::min(d.size as usize, 8192);
        let dst = work_buf().as_mut_ptr();
        pull_from_ee(d.buffer, dst, chunk);
        // McWrite into the backend fails (invalid fd / no card).
        return RES_DENIED_PERMIT;
    }
    0
}

fn op_get_dir(_buf: *mut c_void) -> i32 {
    RES_FAIL_DETECT
}

fn op_chdir(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    work_buf()[..1024].fill(0);
    let src = work_buf().as_ptr();
    dma_to_ee(src, n.ptr, 1024);
    RES_FAIL_DETECT
}

fn op_format() -> i32 {
    RES_FAIL_DETECT
}

fn op_get_info(buf: *mut c_void, new_proto: bool) -> i32 {
    let d = unsafe { &*desc(buf) };
    if new_proto {
        let mut ep = EndParam2::zeroed();
        if d.origin > 0 {
            ep.size1 = 0; // type: sceMcTypeNoCard
        }
        ep.size2 = 0; // free
        ep.formatted = 0;
        dma_to_ee(
            &ep as *const EndParam2 as *const u8,
            d.param,
            core::mem::size_of::<EndParam2>(),
        );
    } else {
        let mut ep = EndParam::zeroed();
        if d.size > 0 {
            ep.size1 = 0; // type: sceMcTypeNoCard
        }
        ep.size2 = 0; // free
        dma_to_ee(
            &ep as *const EndParam as *const u8,
            d.param,
            core::mem::size_of::<EndParam>(),
        );
    }
    RES_FAIL_DETECT
}

fn op_read_page(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let fastsize = (d.buffer & 0xf) as usize;
    let mut ep = EndParam::zeroed();
    ep.dest1 = d.buffer as *mut c_void;
    // No card: upstream takes the PS1/PDA path and DMAs a zeroed
    // page (with the unaligned head/tail split). Replicated here.
    let work = work_buf();
    work[fastsize..fastsize + 512].fill(0);
    if fastsize == 0 {
        dma_to_ee(work.as_ptr(), d.buffer, 512);
    } else {
        dma_to_ee(
            unsafe { work.as_ptr().add(16) },
            d.buffer.wrapping_sub((fastsize - 16) as u32),
            496,
        );
    }
    dma_to_ee(
        &ep as *const EndParam as *const u8,
        d.param,
        core::mem::size_of::<EndParam>(),
    );
    RES_FAIL_DETECT
}

fn op_write_page(buf: *mut c_void) -> i32 {
    let d = unsafe { &*desc(buf) };
    let fastsize = (d.buffer & 0xf) as usize;
    let dst = work_buf().as_mut_ptr();
    if fastsize == 0 {
        pull_from_ee(d.buffer, dst, 512);
    } else {
        pull_from_ee(d.buffer.wrapping_sub((fastsize - 16) as u32), dst, 496);
    }
    RES_FAIL_DETECT
}

fn op_set_file_info(buf: *mut c_void) -> i32 {
    let n = unsafe { &*namep(buf) };
    let dst = work_buf().as_mut_ptr();
    pull_from_ee(n.ptr, dst, 128);
    RES_FAIL_DETECT
}

extern "C" fn cb_rpc(_fno: i32, buf: *mut c_void, _size: i32) -> *mut c_void {
    set_in_rpc(true);
    let mut handled = true;
    // Upstream reads the command from the RPC number argument;
    // sceSifExecRequest delivers it as `fno`.
    let result = match _fno {
        // Old MCMAN protocol (0x70..0x80) and XMCMAN protocol
        // (0x01..0x33) share the dispatch, as in the XMCSERV build.
        0x70 | 0xFE => op_init(buf),
        0x71 | 0x02 => op_open(buf),
        0x72 | 0x03 => op_invalid_fd(),
        0x73 => op_read(buf, false),
        0x05 => op_read(buf, true),
        0x74 | 0x06 => op_write(buf),
        0x75 | 0x04 => op_invalid_fd(),
        0x76 | 0x0D => op_get_dir(buf),
        0x77 | 0x10 => op_format(),
        0x78 => op_get_info(buf, false),
        0x01 => op_get_info(buf, true),
        0x79 | 0x0F => RES_FAIL_DETECT,
        0x7A | 0x0A => op_invalid_fd(),
        0x7B | 0x0C => op_chdir(buf),
        0x7C | 0x0E => op_set_file_info(buf),
        0x7D => RES_FAIL_DETECT,
        0x7E => op_read_page(buf),
        0x7F => op_write_page(buf),
        0x80 | 0x11 => op_format(),
        0x12 => RES_FAIL_DETECT,
        0x33 => RES_FAIL_DETECT,
        _ => {
            // Unknown function: do not touch rpc_stat.result
            // (libmc version detection depends on it).
            handled = false;
            0
        }
    };
    if handled {
        rpc_stat().result = result;
        // McReplaceBadBlock(): no-op without a card.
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
        let qd_p = core::hint::black_box(core::ptr::addr_of_mut!(QD));
        sceSifSetRpcQueue(qd_p, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = cb_rpc;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!(SD),
            SID_SIO2,
            f,
            core::ptr::addr_of_mut!(RPC_BUF) as *mut c_void,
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
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(core::ptr::addr_of!(_exp_mcserv)) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    match Thread::spawn_with_stack(rpc_thread, RPC_PRIORITY, 0x1000) {
        Ok(t) => {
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
// (_start, _dummy x3, _start, _dummy x3).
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
