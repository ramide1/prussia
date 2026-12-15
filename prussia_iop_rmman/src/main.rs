//! `rmman` IOP remote-control manager (ps2sdk
//! `iop/input/rmman` port, Academic Free License 2.0
//! upstream): the *original* variant (IRX `rmman` v1.16,
//! not the `BUILDING_RMMAN2`/`RMMANX` CDVD-based flavours).
//! Polls the IR receiver plugged into a pad port over
//! rsio2man once per vblank (`sio2_rm_transfer_init` +
//! `sio2_transfer`), and DMAs a 128-byte state frame per
//! open port/slot to the EE buffer supplied at
//! `rmmanOpen`, alternating two slots. RPC service
//! `0x80000C00`; commands dispatch on the in-packet
//! `command` field (INIT=3, CLOSE=4, OPEN=5, VERSION=7,
//! END=1), exactly upstream.
//!
//! Exports (`rmman` v1.1): `rmmanInit` (4), `rmmanOpen`
//! (5), `rmmanClose` (6), `rmmanEnd` (7).
//!
//! Faithfully preserved upstream quirks (documented):
//! - `rmmanEnd` zeroes `eventFlagID` and then calls
//!   `DeleteThread(eventFlagID)`, i.e. deletes thread 0 and
//!   reports failure unless the kernel accepts it — the
//!   `IsInitialized` gate then stays set. Verbatim.
//! - `rmmanClose` sets `RM_EF_EXIT_THREAD` on the per-port
//!   eventflag and waits for `RM_EF_EXIT_THREAD_DONE`, but
//!   the main thread only reacts to `RM_EF_CLOSE_PORT` on
//!   that flag — the close handshake never completes while
//!   `state != RM_STATE_FINDRM`. Verbatim (only the
//!   FINDRM fast path closes cleanly).
//!
//! Safety deviation: negative `port`/`slot` are rejected in
//! `rmmanOpen`/`rmmanClose` (upstream only checks the upper
//! bound and would index `portStatus` out of bounds).
//!
//! Against `prussia_iop_sio2man`, ordinal 49
//! (`sio2_rm_transfer_init`) resolves to the pad transfer
//! init alias — same semaphore-wait body upstream.
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o rmman.irx target/iop/release/prussia_iop_rmman`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateEventFlag, CreateThread, CpuResumeIntr, CpuSuspendIntr, DeleteEventFlag,
    DeleteThread, ExitThread, GetThreadId, ReferEventFlagStatus, RegisterLibraryEntries,
    SetEventFlag, StartThread, WaitEventFlag,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_kernel::vblank;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifInit, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetDma,
    sceSifSetRpcQueue, IrxExportTable, SifDmaTransfer, SifRpcDataQueue, SifRpcFunc,
    SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("rmman", 1, 16);

/// `RMMAN_RPC_ID`.
const RM_RPC_ID: i32 = 0x8000_0C00u32.cast_signed();

/// RPC commands (`RMMAN_RPCFUNC_*`).
const RPCFUNC_END: i32 = 1;
const RPCFUNC_INIT: i32 = 3;
const RPCFUNC_CLOSE: i32 = 4;
const RPCFUNC_OPEN: i32 = 5;
const RPCFUNC_VERSION: i32 = 7;

/// Per-port eventflag bits.
const EF_EXIT_THREAD: u32 = 1;
const EF_EXIT_THREAD_DONE: u32 = 2;
const EF_CLOSE_PORT: u32 = 4;
const EF_CLOSE_PORT_DONE: u32 = 8;

const RM_MAX_PORT: usize = 2;
const RM_MAX_SLOT: usize = 4;

/// `RM_STATE_*`.
const STATE_DISCONN: u32 = 0;
const STATE_FINDRM: u32 = 1;
const STATE_EXECCMD: u32 = 2;
const STATE_STABLE: u32 = 3;

/// `RM_RSTATE_*`.
const RSTATE_COMPLETE: u32 = 0;
const RSTATE_FAILED: u32 = 1;
const RSTATE_BUSY: u32 = 2;

/// `RM_TASK_*`.
const TASK_QUERY: u32 = 0;
const TASK_INIT: u32 = 1;
const TASK_POLL: u32 = 2;

const THREAD_PRIORITY: i32 = 0x2E;
const THREAD_STACK: u32 = 0x800;

/// `WEF_AND | WEF_CLEAR`.
const WEF_AND_CLEAR: i32 = 0x10;

/// `struct rmEEData` (librm-common.h), 48 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct RmEeData {
    data: [u8; 32],
    frame: u32,
    unused: u32,
    connected: u32,
    state: u32,
}

impl RmEeData {
    const fn new() -> Self {
        Self {
            data: [0; 32],
            frame: 0,
            unused: 0,
            connected: 0,
            state: 0,
        }
    }
}

/// `struct _sio2_dma_arg`, 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sio2DmaArg {
    addr: *mut c_void,
    size: i32,
    count: i32,
}

impl Sio2DmaArg {
    const fn new() -> Self {
        Self {
            addr: core::ptr::null_mut(),
            size: 0,
            count: 0,
        }
    }
}

/// `sio2_transfer_data_t` (sio2man.h), 148 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct TransferData {
    stat6c: u32,
    port_ctrl1: [u32; 4],
    port_ctrl2: [u32; 4],
    stat70: u32,
    regdata: [u32; 16],
    stat74: u32,
    in_size: u32,
    out_size: u32,
    in_buf: *mut u8,
    out_buf: *mut u8,
    in_dma: Sio2DmaArg,
    out_dma: Sio2DmaArg,
}

const _: () = assert!(core::mem::size_of::<TransferData>() == 148);

impl TransferData {
    const fn new() -> Self {
        Self {
            stat6c: 0,
            port_ctrl1: [0; 4],
            port_ctrl2: [0; 4],
            stat70: 0,
            regdata: [0; 16],
            stat74: 0,
            in_size: 0,
            out_size: 0,
            in_buf: core::ptr::null_mut(),
            out_buf: core::ptr::null_mut(),
            in_dma: Sio2DmaArg::new(),
            out_dma: Sio2DmaArg::new(),
        }
    }
}

/// `struct RmData` (upstream, non-RMMAN2 layout).
#[repr(C)]
#[derive(Clone, Copy)]
struct RmData {
    ee_data: RmEeData,
    unused1: u32,
    in_buffer: [u8; 32],
    out_buffer: [u8; 32],
    state: u32,
    req_state: u32,
    frame: u32,
    ee_buffer: *mut u8,
    port: i32,
    slot: i32,
    current_task: u32,
    counter: u32,
    power_mode: u32,
    closed: u32,
    connected: u32,
    event_flag_id: i32,
    unused2: u32,
    sio2_data: TransferData,
}

impl RmData {
    const fn new() -> Self {
        Self {
            ee_data: RmEeData::new(),
            unused1: 0,
            in_buffer: [0; 32],
            out_buffer: [0; 32],
            state: 0,
            req_state: 0,
            frame: 0,
            ee_buffer: core::ptr::null_mut(),
            port: 0,
            slot: 0,
            current_task: 0,
            counter: 0,
            power_mode: 0,
            closed: 0,
            connected: 0,
            event_flag_id: 0,
            unused2: 0,
            sio2_data: TransferData::new(),
        }
    }
}

/// `iop_event_info_t` (only `currBits` is read upstream).
#[repr(C)]
#[derive(Clone, Copy)]
struct EventInfo {
    attr: u32,
    option: u32,
    init_bits: u32,
    curr_bits: u32,
    wait_thread: u32,
    wait_count: u32,
    wait_bits: u32,
    wait_type: u32,
}

impl EventInfo {
    const fn new() -> Self {
        Self {
            attr: 0,
            option: 0,
            init_bits: 0,
            curr_bits: 0,
            wait_thread: 0,
            wait_count: 0,
            wait_bits: 0,
            wait_type: 0,
        }
    }
}

/// `struct rmRpcPacket` (librm-common.h), 128 bytes.
#[repr(C)]
struct RmRpcPacket {
    command: i32,
    port: i32,
    slot: i32,
    result: i32,
    data: *mut c_void,
    pad: [u8; 108],
}

const _: () = assert!(core::mem::size_of::<RmRpcPacket>() == 128);

struct Inner {
    rm_data: [[RmData; RM_MAX_SLOT]; RM_MAX_PORT],
    port_status: [i32; RM_MAX_PORT],
    event_flag_id: i32,
    main_thread_id: i32,
    is_initialized: i32,
    rpc_thread_id: i32,
    qd: SifRpcDataQueue,
    sd: SifRpcServerData,
    rpc_buffer: RmRpcPacket,
}

static mut DATA: Inner = Inner {
    rm_data: [[RmData::new(); RM_MAX_SLOT]; RM_MAX_PORT],
    port_status: [0; RM_MAX_PORT],
    event_flag_id: 0,
    main_thread_id: 0,
    is_initialized: 0,
    rpc_thread_id: 0,
    qd: SifRpcDataQueue::new(),
    sd: SifRpcServerData::new(),
    rpc_buffer: RmRpcPacket {
        command: 0,
        port: 0,
        slot: 0,
        result: 0,
        data: core::ptr::null_mut(),
        pad: [0; 108],
    },
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn rm_at(port: usize, slot: usize) -> *mut RmData {
    unsafe {
        let d = data();
        core::hint::black_box(core::ptr::addr_of_mut!((*d).rm_data))
            .cast::<RmData>()
            .add(port * RM_MAX_SLOT + slot)
    }
}

/// `CreateMainThread` (upstream): starts the RPC thread
/// (upstream's name notwithstanding).
#[inline(never)]
fn create_rpc_thread() -> i32 {
    unsafe {
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: rpc_thread as *const c_void,
            stack_size: THREAD_STACK,
            priority: THREAD_PRIORITY as u32,
        };
        let d = data();
        let tid = CreateThread(&param as *const IopThread as *mut c_void);
        (*d).rpc_thread_id = tid;
        if tid != 0 {
            StartThread(tid, core::ptr::null_mut());
            1
        } else {
            0
        }
    }
}

/// `rmmanInit` (rmman ordinal 4).
#[no_mangle]
pub extern "C" fn rmmanInit() -> i32 {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < RM_MAX_PORT {
            *(*d).port_status.as_mut_ptr().add(i) = 0;
            i += 1;
        }
        (*d).is_initialized = 1;
        let ev = prussia_iop_kernel::eventflag::IopEvent {
            attr: 2, // EA_MULTI
            option: 0,
            bits: 0,
        };
        let ef = CreateEventFlag(&ev as *const _ as *const c_void);
        (*d).event_flag_id = ef;
        if ef != 0 {
            let param = IopThread {
                attr: 0x0200_0000, // TH_C
                option: 0,
                func: main_thread as *const c_void,
                stack_size: THREAD_STACK,
                priority: THREAD_PRIORITY as u32,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            (*d).main_thread_id = tid;
            if tid != 0 {
                StartThread(tid, core::ptr::null_mut());
                tid
            } else {
                0
            }
        } else {
            0
        }
    }
}

/// `rmmanOpen` (rmman ordinal 5).
#[no_mangle]
pub extern "C" fn rmmanOpen(port: i32, slot: i32, buffer: *mut c_void) -> i32 {
    // Safety deviation: upstream lacks the negative check.
    if port < 0 || slot < 0 || port as usize >= RM_MAX_PORT || slot as usize >= RM_MAX_SLOT {
        return 0;
    }
    unsafe {
        let d = data();
        let status = *(*d).port_status.as_ptr().add(port as usize);
        if (status >> slot) & 1 == 0 {
            let p = rm_at(port as usize, slot as usize);
            (*p).port = port;
            (*p).slot = slot;
            (*p).state = STATE_EXECCMD;
            (*p).req_state = RSTATE_COMPLETE;
            (*p).ee_buffer = buffer as *mut u8;
            (*p).current_task = TASK_QUERY;
            (*p).counter = 0;
            let ev = prussia_iop_kernel::eventflag::IopEvent {
                attr: 2, // EA_MULTI
                option: 0,
                bits: 0,
            };
            let ef = CreateEventFlag(&ev as *const _ as *const c_void);
            (*p).event_flag_id = ef;
            if ef != 0 {
                (*p).power_mode = 0;
                *(*d).port_status.as_mut_ptr().add(port as usize) |= 1 << slot;
                1
            } else {
                0
            }
        } else {
            0
        }
    }
}

/// `rmmanClose` (rmman ordinal 6).
#[no_mangle]
pub extern "C" fn rmmanClose(port: i32, slot: i32) -> i32 {
    if port < 0 || slot < 0 || port as usize >= RM_MAX_PORT || slot as usize >= RM_MAX_SLOT {
        return 0;
    }
    unsafe {
        let d = data();
        let status = *(*d).port_status.as_ptr().add(port as usize);
        if (status >> slot) & 1 != 0 {
            let p = rm_at(port as usize, slot as usize);
            if (*p).state != STATE_FINDRM {
                SetEventFlag((*p).event_flag_id, EF_EXIT_THREAD);
                let mut bits: u32 = 0;
                WaitEventFlag(
                    (*p).event_flag_id,
                    EF_EXIT_THREAD_DONE,
                    WEF_AND_CLEAR,
                    &mut bits,
                );
                if (*p).closed != 0 {
                    *(*d).port_status.as_mut_ptr().add(port as usize) ^= 1 << slot;
                    1
                } else {
                    0
                }
            } else {
                *(*d).port_status.as_mut_ptr().add(port as usize) ^= 1 << slot;
                1
            }
        } else {
            0
        }
    }
}

/// `rmmanEnd` (rmman ordinal 7). Preserves upstream's
/// `DeleteThread(eventFlagID)` after zeroing the id.
#[no_mangle]
pub extern "C" fn rmmanEnd() -> i32 {
    unsafe {
        let d = data();
        if (*d).is_initialized != 0 {
            let mut port = 0usize;
            while port < RM_MAX_PORT {
                let mut slot = 0usize;
                while slot < RM_MAX_SLOT {
                    let status = *(*d).port_status.as_ptr().add(port);
                    if (status >> slot) & 1 != 0 {
                        rmmanClose(port as i32, slot as i32);
                    }
                    slot += 1;
                }
                port += 1;
            }
            SetEventFlag((*d).event_flag_id, EF_EXIT_THREAD);
            let mut bits: u32 = 0;
            WaitEventFlag((*d).event_flag_id, EF_EXIT_THREAD_DONE, WEF_AND_CLEAR, &mut bits);
            DeleteEventFlag((*d).event_flag_id);
            (*d).event_flag_id = 0;
            // Upstream bug, verbatim: deletes thread 0.
            if DeleteThread((*d).event_flag_id) == 0 {
                (*d).main_thread_id = 0;
                (*d).is_initialized = 0;
                1
            } else {
                0
            }
        } else {
            1
        }
    }
}

/// `rmmanVersion` (upstream): the IRX id version word.
extern "C" fn rmman_version() -> i32 {
    unsafe { _irx_id.version as i32 }
}

extern "C" fn main_thread(_arg: *mut c_void) {
    unsafe {
        let d = data();
        loop {
            vblank::wait_start();
            let mut info = EventInfo::new();
            ReferEventFlagStatus(
                (*d).event_flag_id,
                &mut info as *mut EventInfo as *mut c_void,
            );
            if info.curr_bits == EF_EXIT_THREAD {
                SetEventFlag((*d).event_flag_id, EF_EXIT_THREAD_DONE);
                ExitThread();
            }
            let mut port = 0usize;
            while port < RM_MAX_PORT {
                let mut slot = 0usize;
                while slot < RM_MAX_SLOT {
                    let status = *(*d).port_status.as_ptr().add(port);
                    if (status >> slot) & 1 != 0 {
                        let p = rm_at(port, slot);
                        let mut pinfo = EventInfo::new();
                        ReferEventFlagStatus(
                            (*p).event_flag_id,
                            &mut pinfo as *mut EventInfo as *mut c_void,
                        );
                        if pinfo.curr_bits == EF_CLOSE_PORT {
                            (*p).power_mode = 3;
                            (*p).closed = if init_remote(p) != 0 { 1 } else { 0 };
                            SetEventFlag((*p).event_flag_id, EF_CLOSE_PORT_DONE);
                        } else {
                            handle_tasks(p);
                        }
                    }
                    slot += 1;
                }
                port += 1;
            }
        }
    }
}

unsafe fn handle_tasks(p: *mut RmData) -> i32 {
    match (*p).current_task {
        TASK_QUERY => {
            if (*p).counter == 0 && find_remote(p) != 0 {
                (*p).counter = 0;
                (*p).state = STATE_EXECCMD;
                (*p).current_task += 1;
            } else if (*p).counter < 10 {
                (*p).counter += 1;
                (*p).state = STATE_FINDRM;
            } else {
                (*p).counter = 0;
            }
        }
        TASK_INIT => {
            if init_remote(p) != 0 {
                (*p).counter = 0;
                (*p).current_task += 1;
            } else {
                handle_rm_task_failed(p);
            }
        }
        TASK_POLL => {
            (*p).state = STATE_STABLE;
            if poll_remote(p) != 0 {
                (*p).counter = 0;
                if (*p).req_state == RSTATE_BUSY {
                    (*p).req_state = RSTATE_COMPLETE;
                }
            } else if handle_rm_task_failed(p) == 0 && (*p).req_state == RSTATE_BUSY {
                (*p).req_state = RSTATE_FAILED;
            }
        }
        _ => {}
    }
    dma_send_ee(p);
    1
}

unsafe fn find_remote(p: *mut RmData) -> i32 {
    init_find_rm_cmd(p);
    if rm_execute(p) != 0 {
        if (*p).port < RM_MAX_PORT as i32 {
            match *(*p).out_buffer.as_ptr().add(1) {
                0x12 => 1,
                0x1F => {
                    init_remote(p);
                    1
                }
                _ => {
                    (*p).connected = 0;
                    0
                }
            }
        } else {
            1
        }
    } else {
        0
    }
}

unsafe fn init_find_rm_cmd(p: *mut RmData) -> i32 {
    let port = (*p).port as usize;
    let td = core::ptr::addr_of_mut!((*p).sio2_data);
    *(*td).port_ctrl1.as_mut_ptr().add(port) = 0xFFC0_050F;
    *(*td).port_ctrl2.as_mut_ptr().add(port) = 0x0006_0014;
    let pc2 = (*td).port_ctrl2.as_ptr().add(port);
    *(*td).port_ctrl2.as_mut_ptr().add(port) = (*pc2 & !0x0300_0000) | 0x0100_0000;
    (*td).in_buf = (*p).in_buffer.as_mut_ptr();
    (*td).out_buf = (*p).out_buffer.as_mut_ptr();
    *(*p).in_buffer.as_mut_ptr() = 0x61;
    (*td).in_size = 7;
    (*td).out_size = 7;
    *(*td).regdata.as_mut_ptr().add(1) = 0;
    *(*p).in_buffer.as_mut_ptr().add(1) = 0x0F;
    let r0 = (*td).regdata.as_mut_ptr();
    *r0 = (*r0 & !3) | ((*p).port as u32 & 3);
    *r0 = (*r0 & !0x0000_00C0) | 0x40;
    *r0 = (*r0 & !0x0001_FF00) | 0x0000_0700;
    *r0 = (*r0 & !0x07FC_0000) | 0x001C_0000;
    let mut i = 2usize;
    while i < 7 {
        *(*p).in_buffer.as_mut_ptr().add(i) = 0;
        i += 1;
    }
    1
}

unsafe fn poll_remote(p: *mut RmData) -> i32 {
    init_poll_rm_cmd(p);
    (rm_execute(p) > 0) as i32
}

unsafe fn init_poll_rm_cmd(p: *mut RmData) -> i32 {
    *(*p).in_buffer.as_mut_ptr() = 0x61;
    *(*p).in_buffer.as_mut_ptr().add(1) = 0x04;
    let mut i = 2usize;
    while i < 7 {
        *(*p).in_buffer.as_mut_ptr().add(i) = 0;
        i += 1;
    }
    1
}

unsafe fn rm_execute(p: *mut RmData) -> i32 {
    let td = core::ptr::addr_of_mut!((*p).sio2_data);
    prussia_iop_rt::imports::sio2_rm_transfer_init();
    prussia_iop_rt::imports::sio2_transfer(td as *mut c_void);
    prussia_iop_rt::imports::sio2_transfer_reset();
    if (((*td).stat6c >> 14) & 3) == 0 {
        (*p).connected = 1;
        1
    } else {
        (*p).connected = 0;
        0
    }
}

unsafe fn handle_rm_task_failed(p: *mut RmData) -> i32 {
    if (*p).counter + 1 < 10 {
        (*p).counter += 1;
        (*p).counter as i32
    } else {
        (*p).current_task = TASK_QUERY;
        0
    }
}

unsafe fn dma_send_ee(p: *mut RmData) -> i32 {
    (*p).ee_data.frame = (*p).frame;
    (*p).frame += 1;
    let mut i = 0usize;
    while i < 32 {
        *(*p).ee_data.data.as_mut_ptr().add(i) = *(*p).out_buffer.as_ptr().add(i);
        i += 1;
    }
    (*p).ee_data.state = (*p).state;
    (*p).ee_data.connected = (*p).connected;
    let dest = if (*p).frame & 1 == 0 {
        (*p).ee_buffer
    } else {
        (*p).ee_buffer.add(128)
    };
    let dmat = SifDmaTransfer {
        src: core::ptr::addr_of_mut!((*p).ee_data) as *mut u8,
        dest,
        size: 128,
        attr: 0,
    };
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    let id = sceSifSetDma(&dmat, 1);
    CpuResumeIntr(old_state);
    (id > 0) as i32
}

unsafe fn init_remote(p: *mut RmData) -> i32 {
    init_init_rm_cmd(p);
    (rm_execute(p) > 0) as i32
}

unsafe fn init_init_rm_cmd(p: *mut RmData) -> i32 {
    *(*p).in_buffer.as_mut_ptr() = 0x61;
    *(*p).in_buffer.as_mut_ptr().add(1) = 0x06;
    *(*p).in_buffer.as_mut_ptr().add(2) = (*p).power_mode as u8;
    let mut i = 3usize;
    while i < 7 {
        *(*p).in_buffer.as_mut_ptr().add(i) = 0;
        i += 1;
    }
    1
}

// ---- RPC server ----

extern "C" fn rpc_handler(_fno: i32, buffer: *mut c_void, _len: i32) -> *mut c_void {
    unsafe {
        let packet = buffer as *mut RmRpcPacket;
        match (*packet).command {
            RPCFUNC_END => (*packet).result = rmmanEnd(),
            RPCFUNC_INIT => (*packet).result = rmmanInit(),
            RPCFUNC_CLOSE => (*packet).result = rmmanClose((*packet).port, (*packet).slot),
            RPCFUNC_OPEN => {
                (*packet).result =
                    rmmanOpen((*packet).port, (*packet).slot, (*packet).data)
            }
            RPCFUNC_VERSION => (*packet).result = rmman_version(),
            _ => {}
        }
        buffer
    }
}

extern "C" fn rpc_thread(_arg: *mut c_void) {
    unsafe {
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        sceSifInitRpc(0);
        let d = data();
        let qd = core::ptr::addr_of_mut!((*d).qd);
        sceSifSetRpcQueue(qd, GetThreadId());
        let handler: SifRpcFunc = rpc_handler;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*d).sd),
            RM_RPC_ID,
            handler,
            core::ptr::addr_of_mut!((*d).rpc_buffer) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `rmman` v1.1 export table (defined in asm below).
    static _exp_rmman: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_rmman))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) == 0 {
            if create_rpc_thread() <= 0 {
                MODULE_NO_RESIDENT_END
            } else {
                MODULE_RESIDENT_END
            }
        } else {
            MODULE_NO_RESIDENT_END
        }
    }
}

// rmman v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_rmman\n",
    "_exp_rmman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"rmman\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word rmmanInit\n",
    ".word rmmanOpen\n",
    ".word rmmanClose\n",
    ".word rmmanEnd\n",
    ".word 0\n",
);
