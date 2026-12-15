//! `multitap_manager` IOP module (ps2sdk
//! `iop/sio/mtapman` "freemtap" port, Academic Free
//! License 2.0 upstream): detects multitaps on the four
//! pad ports over rsio2man (`sio2_mtap_transfer_init` +
//! `sio2_transfer2`), tracks slot counts, and registers
//! the four multitap callbacks with sio2man
//! (`change_slot`, both slot-max getters, slot update) so
//! padman sees the extra pads. Five single-function RPC
//! servers (upstream XMTAPMAN-compatible quirk: one
//! server+thread per function, all sharing one buffer):
//! port-open `0x80000901`, port-close `0x80000902`,
//! get-connection `0x80000903`, get-slot-number
//! `0x800009FE`, change-slot `0x800009FF`.
//!
//! Exports (`mtapman` v1.2): `shutdown` (2),
//! `mtapPortOpen` (4), `mtapPortClose` (5),
//! `mtapGetSlotNumber` (6), `mtapChangeSlot` (7).
//!
//! The `mtapman1400` cargo feature builds the upstream
//! `mtapman-1400` flavor (`MTAPMAN_BUILDING_XMTAPMAN_V2=0`):
//! identical code, but the sio2 imports resolve through
//! the xsio2man v1.2 table (feature `sio2-imports-v1` in
//! `prussia_iop_rt`). Build it with
//! `--no-default-features --features mtapman1400`.
//!
//! Faithfully preserved upstream quirks (documented):
//! - `mtapChangeSlot` checks the *requested* slot word
//!   `data[port] < 0` (not the result word `data[port+4]`),
//!   so it reports success unless the slot argument is
//!   negative when reinterpreted.
//! - `mtapPortClose`/`mtapGetConnection` have no port
//!   bounds check upstream; here an out-of-range port is
//!   rejected (`0`) instead of writing `state_*` out of
//!   bounds (safety deviation). Same for the slot-max
//!   callbacks (return 1 out of range, upstream reads
//!   `state_slots[port]` unchecked).
//! - The version banner prints via `Kprintf` (upstream
//!   `printf`); entry refuses residency on the same
//!   failure points upstream checks (`< 0` for the
//!   eventflag/thread creates, `== 0` for RPC threads).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o mtapman.irx target/iop/release/prussia_iop_mtapman`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateEventFlag, CreateThread, ExitThread, GetThreadId, Kprintf, RegisterLibraryEntries,
    SetEventFlag, StartThread, WaitEventFlag,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifInit, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop,
    sceSifSetRpcQueue, sio2_mtap_change_slot_set, sio2_mtap_get_slot_max2_set,
    sio2_mtap_get_slot_max_set, sio2_mtap_transfer_init, sio2_mtap_update_slots_set,
    sio2_transfer2, sio2_transfer_reset2, IrxExportTable, SifRpcDataQueue, SifRpcFunc,
    SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("multitap_manager", 2, 2);

const EF_UPDATE_SLOTS: u32 = 0x1;
const EF_EXIT_THREAD: u32 = 0x2;

/// `WEF_OR | WEF_CLEAR` (upstream wait type `0x11`).
const WEF_OR_CLEAR: i32 = 0x11;

const SID_PORT_OPEN: i32 = 0x8000_0901u32.cast_signed();
const SID_PORT_CLOSE: i32 = 0x8000_0902u32.cast_signed();
const SID_GET_CONNECTION: i32 = 0x8000_0903u32.cast_signed();
const SID_GET_SLOT_NUMBER: i32 = 0x8000_09FEu32.cast_signed();
const SID_CHANGE_SLOT: i32 = 0x8000_09FFu32.cast_signed();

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

struct Inner {
    event_flag: i32,
    threadid_main: i32,
    state_open: [u32; 4],
    state_getcon: [u32; 4],
    state_slots: [u32; 4],
    in_buffer: [u8; 256],
    out_buffer: [u8; 256],
    td: TransferData,
    sb: [u32; 4],
    rpc_thread_ids: [i32; 5],
    qd: [SifRpcDataQueue; 5],
    sd: [SifRpcServerData; 5],
}

static mut DATA: Inner = Inner {
    event_flag: 0,
    threadid_main: 0,
    state_open: [0; 4],
    state_getcon: [0; 4],
    state_slots: [0; 4],
    in_buffer: [0; 256],
    out_buffer: [0; 256],
    td: TransferData::new(),
    sb: [0; 4],
    rpc_thread_ids: [0; 5],
    qd: [
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
        SifRpcDataQueue::new(),
    ],
    sd: [
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
        SifRpcServerData::new(),
    ],
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn td() -> *mut TransferData {
    unsafe { core::ptr::addr_of_mut!((*data()).td) }
}

unsafe fn read_stat6c_bit(bit: u32) -> i32 {
    let t = td();
    (if bit < 16 {
        ((*t).stat6c >> (16 + bit)) & 1
    } else {
        0
    }) as i32
}

/// Upstream writes `td.port_ctrl1[p]`/`port_ctrl2[p]` with
/// `p = port | 2` in 2..=6, i.e. past the 4-entry arrays
/// into the following struct fields (contiguous layout).
/// Byte offsets: stat6c@0, port_ctrl1@4, port_ctrl2@20.
unsafe fn ctrl_slot(p: u32, ctrl2: bool) -> *mut u32 {
    let base = td() as *mut u8;
    let off = if ctrl2 { 20 + p * 4 } else { 4 + p * 4 } as usize;
    base.add(off) as *mut u32
}

unsafe fn get_slot_number_setup_td(port: u32, reg: usize) {
    let t = td();
    let p = port | 0x2;
    *ctrl_slot(p, false) = 0xFF02_0505;
    *ctrl_slot(p, true) = 0x0003_0064;
    *(*t).regdata.as_mut_ptr().add(reg) = (p & 0x3) | 0x18_0640;
    let base = (*t).in_size as usize;
    let inp = (*t).in_buf;
    let cmd2 = if port < 2 { 0x12 } else { 0x13 };
    let mut i = 0usize;
    while i < 6 {
        *inp.add(base + i) = 0;
        i += 1;
    }
    *inp.add(base) = 0x21;
    *inp.add(base + 1) = cmd2;
    (*t).in_size += 6;
    (*t).out_size += 6;
    (*t).in_dma.addr = core::ptr::null_mut();
    (*t).out_dma.addr = core::ptr::null_mut();
}

unsafe fn get_slot_number_check_td(bit: u32) -> i32 {
    let t = td();
    let res = if read_stat6c_bit(bit) != 1 {
        if *(*t).out_buf.add(5) == 0x66 {
            -2
        } else {
            *(*t).out_buf.add(3) as i32
        }
    } else {
        -1
    };
    let out = (*t).out_buf;
    let mut i = 0usize;
    while i < 250 {
        *out.add(i) = *out.add(i + 6);
        i += 1;
    }
    (*t).out_size -= 6;
    res
}

unsafe fn get_slot_number(port: u32, retries: u32) -> i32 {
    let d = data();
    let t = td();
    if port >= 4 {
        return -3;
    }
    if *(*d).state_open.as_ptr().add(port as usize) == 0 {
        return -4;
    }
    let mut slots: i32 = -1;
    let mut i = 0u32;
    while slots < 0 && i <= retries {
        sio2_mtap_transfer_init();
        (*t).in_size = 0;
        (*t).out_size = 0;
        let mut j = 0usize;
        while j < 16 {
            *(*t).regdata.as_mut_ptr().add(j) = 0;
            j += 1;
        }
        get_slot_number_setup_td(port, 0);
        sio2_transfer2(t as *mut c_void);
        slots = get_slot_number_check_td(0);
        sio2_transfer_reset2();
        if slots == -2 || slots >= 0 {
            return slots;
        }
        i += 1;
    }
    -4
}

extern "C" fn update_slot_numbers_thread(_arg: *mut c_void) {
    unsafe {
        let d = data();
        loop {
            let mut resbits: u32 = 0;
            WaitEventFlag(
                (*d).event_flag,
                EF_UPDATE_SLOTS | EF_EXIT_THREAD,
                WEF_OR_CLEAR,
                &mut resbits,
            );
            if resbits & EF_EXIT_THREAD != 0 {
                SetEventFlag((*d).event_flag, 0x4);
                ExitThread();
            }
            let mut port = 0u32;
            while port < 4 {
                if *(*d).state_open.as_ptr().add(port as usize) == 1 {
                    let slots = if *(*d).state_getcon.as_ptr().add(port as usize) == 0 {
                        get_slot_number(port, 10)
                    } else {
                        get_slot_number(port, 0)
                    };
                    if slots < 0 {
                        *(*d).state_slots.as_mut_ptr().add(port as usize) = 1;
                        *(*d).state_getcon.as_mut_ptr().add(port as usize) = 0;
                    } else {
                        *(*d).state_slots.as_mut_ptr().add(port as usize) = slots as u32;
                        *(*d).state_getcon.as_mut_ptr().add(port as usize) = 1;
                    }
                }
                port += 1;
            }
        }
    }
}

unsafe fn change_slot_setup_td(port: u32, slot: i32, reg: usize) {
    let t = td();
    let p = port | 0x2;
    *ctrl_slot(p, false) = 0xFF02_0505;
    *ctrl_slot(p, true) = 0x0003_0064;
    *(*t).regdata.as_mut_ptr().add(reg) = (p & 0x3) | 0x1C_0740;
    let base = (*t).in_size as usize;
    let inp = (*t).in_buf;
    let cmd2 = if port < 2 { 0x21 } else { 0x22 };
    let mut i = 0usize;
    while i < 7 {
        *inp.add(base + i) = 0;
        i += 1;
    }
    *inp.add(base) = 0x21;
    *inp.add(base + 1) = cmd2;
    *inp.add(base + 2) = slot as u8;
    (*t).in_size += 7;
    (*t).out_size += 7;
    (*t).in_dma.addr = core::ptr::null_mut();
    (*t).out_dma.addr = core::ptr::null_mut();
}

unsafe fn change_slot_check_td(a: u32) -> i32 {
    let t = td();
    let res;
    if (*t).out_size >= 7 {
        if read_stat6c_bit(a) != 1 {
            if *(*t).out_buf.add(5) == 0x66 {
                res = -2;
            } else {
                res = *(*t).out_buf.add(5) as i32;
            }
        } else {
            res = -1;
        }
    } else {
        return -99;
    }
    let out = (*t).out_buf;
    let mut i = 0usize;
    while i < 249 {
        *out.add(i) = *out.add(i + 7);
        i += 1;
    }
    (*t).out_size -= 7;
    res
}

/// `change_slot` (upstream): sio2man callback body.
extern "C" fn change_slot(arg: *mut i32) -> i32 {
    unsafe {
        let d = data();
        let t = td();
        let mut loop_ = 0u32;
        let mut count = 4u32;
        while loop_ < 10 && count != 0 {
            let mut reg = 0usize;
            count = 4;
            (*t).in_size = 0;
            (*t).out_size = 0;
            let mut i = 0usize;
            while i < 16 {
                *(*t).regdata.as_mut_ptr().add(i) = 0;
                i += 1;
            }
            let mut tdata = [-1i32; 4];
            let mut port = 0usize;
            while port < 4 {
                let want = *arg.add(port);
                if want >= 0 {
                    if *(*d).state_open.as_ptr().add(port) == 1
                        && *(*d).state_getcon.as_ptr().add(port) == 1
                    {
                        if *(*d).state_slots.as_ptr().add(port) > want as u32 {
                            change_slot_setup_td(port as u32, want, reg);
                            *tdata.as_mut_ptr().add(port) = port as i32;
                            reg += 1;
                        } else {
                            *arg.add(port + 4) = -1;
                        }
                    } else if want == 0 {
                        *arg.add(port + 4) = 1;
                    } else {
                        *arg.add(port + 4) = -1;
                    }
                } else {
                    *arg.add(port + 4) = 0;
                }
                port += 1;
            }
            if reg > 0 {
                sio2_transfer2(t as *mut c_void);
                let mut port2 = 0usize;
                while port2 < 4 {
                    let started = *tdata.as_ptr().add(port2);
                    if started >= 0 {
                        let res = change_slot_check_td(started as u32);
                        if res == -2 {
                            *arg.add(port2 + 4) = -1;
                            count -= 1;
                        } else if res >= 0 {
                            *arg.add(port2 + 4) =
                                if res == *arg.add(port2) { 1 } else { -1 };
                            count -= 1;
                        }
                    } else {
                        count -= 1;
                    }
                    port2 += 1;
                }
            }
            if count != 0 {
                loop_ += 1;
            }
        }
        let mut i = 0usize;
        while i < 4 {
            if *arg.add(i + 4) < 0 {
                return 0;
            }
            i += 1;
        }
        1
    }
}

extern "C" fn get_slots1(port: i32) -> i32 {
    // Safety deviation: upstream reads state_slots[port]
    // unchecked; out-of-range reports 1 (plain pad).
    if port < 0 || port >= 4 {
        return 1;
    }
    unsafe { *(*data()).state_slots.as_ptr().add(port as usize) as i32 }
}

extern "C" fn get_slots2(port: i32) -> i32 {
    get_slots1(port)
}

extern "C" fn update_slot_numbers() {
    unsafe {
        SetEventFlag((*data()).event_flag, EF_UPDATE_SLOTS);
    }
}

/// `shutdown` (mtapman ordinal 2).
#[no_mangle]
pub extern "C" fn shutdown() {
    unsafe {
        let d = data();
        sio2_mtap_change_slot_set(None);
        sio2_mtap_get_slot_max_set(None);
        sio2_mtap_get_slot_max2_set(None);
        sio2_mtap_update_slots_set(None);
        let mut i = 0usize;
        while i < 4 {
            *(*d).state_open.as_mut_ptr().add(i) = 0;
            *(*d).state_getcon.as_mut_ptr().add(i) = 0;
            *(*d).state_slots.as_mut_ptr().add(i) = 0;
            i += 1;
        }
    }
}

/// `mtapPortOpen` (mtapman ordinal 4).
#[no_mangle]
pub extern "C" fn mtapPortOpen(port: u32) -> i32 {
    if port < 4 {
        unsafe {
            let d = data();
            *(*d).state_open.as_mut_ptr().add(port as usize) = 1;
            let res = get_slot_number(port, 10);
            if res < 0 {
                *(*d).state_getcon.as_mut_ptr().add(port as usize) = 0;
                *(*d).state_slots.as_mut_ptr().add(port as usize) = 1;
                res
            } else {
                *(*d).state_getcon.as_mut_ptr().add(port as usize) = 1;
                *(*d).state_slots.as_mut_ptr().add(port as usize) = res as u32;
                1
            }
        }
    } else {
        0
    }
}

/// `mtapPortClose` (mtapman ordinal 5). Safety deviation:
/// upstream has no bounds check.
#[no_mangle]
pub extern "C" fn mtapPortClose(port: u32) -> i32 {
    if port >= 4 {
        return 0;
    }
    unsafe {
        let d = data();
        *(*d).state_open.as_mut_ptr().add(port as usize) = 0;
        *(*d).state_getcon.as_mut_ptr().add(port as usize) = 0;
        1
    }
}

fn mtap_get_connection(port: u32) -> i32 {
    // Safety deviation: upstream has no bounds check.
    if port >= 4 {
        return 0;
    }
    unsafe { *(*data()).state_getcon.as_ptr().add(port as usize) as i32 }
}

/// `mtapGetSlotNumber` (mtapman ordinal 6).
#[no_mangle]
pub extern "C" fn mtapGetSlotNumber(port: u32) -> i32 {
    if port >= 4 {
        return -1;
    }
    unsafe {
        if *(*data()).state_open.as_ptr().add(port as usize) == 0 {
            return 1;
        }
    }
    let res = unsafe { get_slot_number(port, 10) };
    if res >= 0 {
        res
    } else {
        1
    }
}

/// `mtapChangeSlot` (mtapman ordinal 7). Preserves
/// upstream's check of the requested slot word.
#[no_mangle]
pub extern "C" fn mtapChangeSlot(port: u32, slot: u32) -> i32 {
    if port >= 4 {
        return 0;
    }
    unsafe {
        if *(*data()).state_open.as_ptr().add(port as usize) == 0 {
            Kprintf(b"freemtap: mtap manager doesn't work\n\0".as_ptr());
            return -1;
        }
        let mut data_arg = [-1i32; 8];
        *data_arg.as_mut_ptr().add(port as usize) = slot as i32;
        sio2_mtap_transfer_init();
        change_slot(data_arg.as_mut_ptr());
        sio2_transfer_reset2();
        // Upstream bug, verbatim: tests data[port] (the slot
        // request), not the result word data[port+4].
        let requested = *data_arg.as_ptr().add(port as usize);
        if requested < 0 {
            Kprintf(b"freemtap: Failed to change slot.\n\0".as_ptr());
            requested
        } else {
            Kprintf(b"freemtap: Change slot complete.\n\0".as_ptr());
            1
        }
    }
}

// ---- RPC servers (one thread per function, upstream) ----

extern "C" fn rpc_server_port_open(_fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let words = data_ as *mut u32;
        *words.add(1) = mtapPortOpen(*words) as u32;
        data_
    }
}

extern "C" fn rpc_server_port_close(_fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let words = data_ as *mut u32;
        *words.add(1) = mtapPortClose(*words) as u32;
        data_
    }
}

extern "C" fn rpc_server_get_connection(_fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let words = data_ as *mut u32;
        *words.add(1) = mtap_get_connection(*words) as u32;
        data_
    }
}

extern "C" fn rpc_server_get_slot_number(_fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let words = data_ as *mut u32;
        *words.add(1) = mtapGetSlotNumber(*words) as u32;
        data_
    }
}

extern "C" fn rpc_server_change_slot(_fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let words = data_ as *mut u32;
        let port = *words;
        let slot = *words.add(1);
        *words.add(1) = mtapChangeSlot(port, slot) as u32;
        data_
    }
}

unsafe fn rpc_thread_common(idx: usize, sid: i32, handler: SifRpcFunc) {
    let d = data();
    if sceSifCheckInit() == 0 {
        sceSifInit();
    }
    sceSifInitRpc(0);
    let qd = (*d).qd.as_mut_ptr().add(idx);
    sceSifSetRpcQueue(qd, GetThreadId());
    sceSifRegisterRpc(
        (*d).sd.as_mut_ptr().add(idx),
        sid,
        handler,
        (*d).sb.as_mut_ptr() as *mut c_void,
        None,
        core::ptr::null_mut(),
        qd,
    );
    sceSifRpcLoop(qd);
}

extern "C" fn rpc_thread_port_open(_arg: *mut c_void) {
    unsafe { rpc_thread_common(0, SID_PORT_OPEN, rpc_server_port_open) }
}
extern "C" fn rpc_thread_port_close(_arg: *mut c_void) {
    unsafe { rpc_thread_common(1, SID_PORT_CLOSE, rpc_server_port_close) }
}
extern "C" fn rpc_thread_get_connection(_arg: *mut c_void) {
    unsafe { rpc_thread_common(2, SID_GET_CONNECTION, rpc_server_get_connection) }
}
extern "C" fn rpc_thread_get_slot_number(_arg: *mut c_void) {
    unsafe { rpc_thread_common(3, SID_GET_SLOT_NUMBER, rpc_server_get_slot_number) }
}
extern "C" fn rpc_thread_change_slot(_arg: *mut c_void) {
    unsafe { rpc_thread_common(4, SID_CHANGE_SLOT, rpc_server_change_slot) }
}

/// `InitRpcServers` (upstream): one thread per function.
#[inline(never)]
fn init_rpc_servers() -> i32 {
    unsafe {
        let d = data();
        let entries: [extern "C" fn(*mut c_void); 5] = [
            rpc_thread_port_open,
            rpc_thread_port_close,
            rpc_thread_get_connection,
            rpc_thread_get_slot_number,
            rpc_thread_change_slot,
        ];
        let mut i = 0usize;
        while i < 5 {
            let param = IopThread {
                attr: 0x0200_0000, // TH_C
                option: 0,
                func: *entries.as_ptr().add(i) as *const c_void,
                stack_size: 0x2000,
                priority: 32,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            *(*d).rpc_thread_ids.as_mut_ptr().add(i) = tid;
            if tid == 0 {
                return 0;
            }
            StartThread(tid, core::ptr::null_mut());
            i += 1;
        }
        1
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `mtapman` v1.2 export table (defined in asm below).
    static _exp_mtapman: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_mtapman))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        Kprintf(b"FREEMTAP v1.0\n\0".as_ptr());
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            Kprintf(b"freemtap: RegisterLibraryEntries failed.\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        if init_rpc_servers() == 0 {
            Kprintf(b"freemtap: Failed to setup RPC Servers.\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        let d = data();
        let ev = prussia_iop_kernel::eventflag::IopEvent {
            attr: 2, // EA_MULTI (upstream attr field)
            option: 0,
            bits: 0,
        };
        let ef = CreateEventFlag(&ev as *const _ as *const c_void);
        (*d).event_flag = ef;
        if ef < 0 {
            Kprintf(b"freemtap: Could not create event flag (%d)\n\0".as_ptr(), ef);
            return MODULE_NO_RESIDENT_END;
        }
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: update_slot_numbers_thread as *const c_void,
            stack_size: 0x800,
            priority: 32,
        };
        let tid = CreateThread(&param as *const IopThread as *mut c_void);
        (*d).threadid_main = tid;
        if tid < 0 {
            Kprintf(b"freemtap: Could not create thread (%d)\n\0".as_ptr(), tid);
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(tid, core::ptr::null_mut());
        // Upstream zeroes the state arrays after starting
        // the update thread (which first blocks on the
        // eventflag, so the order is race-free in practice).
        let mut i = 0usize;
        while i < 4 {
            *(*d).state_open.as_mut_ptr().add(i) = 0;
            *(*d).state_getcon.as_mut_ptr().add(i) = 0;
            *(*d).state_slots.as_mut_ptr().add(i) = 0;
            i += 1;
        }
        let change_cb: prussia_iop_rt::imports::MtapChangeSlotCb = change_slot;
        let get1: prussia_iop_rt::imports::MtapGetSlotMaxCb = get_slots1;
        let get2: prussia_iop_rt::imports::MtapGetSlotMaxCb = get_slots2;
        let upd: prussia_iop_rt::imports::MtapUpdateSlotsCb = update_slot_numbers;
        sio2_mtap_change_slot_set(Some(change_cb));
        sio2_mtap_get_slot_max_set(Some(get1));
        sio2_mtap_get_slot_max2_set(Some(get2));
        sio2_mtap_update_slots_set(Some(upd));
        let t = td();
        (*t).in_buf = (*d).in_buffer.as_mut_ptr();
        (*t).out_buf = (*d).out_buffer.as_mut_ptr();
        MODULE_RESIDENT_END
    }
}

// mtapman v1.2 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mtapman\n",
    "_exp_mtapman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"mtapman\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word shutdown\n",
    ".word _retonly\n",
    ".word mtapPortOpen\n",
    ".word mtapPortClose\n",
    ".word mtapGetSlotNumber\n",
    ".word mtapChangeSlot\n",
    ".word 0\n",
);
