//! `padman` IOP module (ps2sdk freepad/xpadman port, RPC layer):
//! registers the NEW (0x80000100) and OLD (0x8000010f) pad RPC
//! servers plus the EXT pair (0x80000101 / 0x8000011f) with the
//! upstream command decoding and response-word layout, so the EE
//! `prussia_pad` client (and ps2sdk libpad) binds unchanged.
//!
//! Backend scope (documented deviation, Phase A step 1): there is
//! no sio2man transfer backend yet, so every port reports the
//! upstream "disconnected pad" state -- exactly what freepad does
//! before `TASK_UPDATE_PAD` starts producing frames: open/close
//! succeed (tracked in the open-slot bitmask), info/set queries
//! return 0, port max is 2, slot max is 1 (no multitap detected).
//! Frame DMA to the EE pad area is not performed; adding the
//! sio2man hardware layer (separate crate) lights that up without
//! protocol changes.
//!
//! `thpri=` argv parsing from upstream is not ported; threads run
//! at the upstream default low priority (46).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o padman.irx
//! target/iop/release/prussia_iop_padman`.
//!
//! NOTE on statics access: every access to `OPEN_SLOTS` /
//! `PADMAN_INIT` goes through the `black_box` helpers below.
//! `srxfixup` rejects a `R_MIPS_LO16` without a paired `R_MIPS_HI16`
//! and LLVM otherwise CSEs one `lui` across several `addiu` uses of
//! the same global address within a function (see ramdrv).

#![no_std]
#![no_main]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::thread::Thread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifInit, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop,
    sceSifSetRpcQueue, SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("padman", 3, 6);

/// NEW main server sid (`PAD_BIND_RPC_ID1`).
const SID_NEW1: i32 = 0x8000_0100u32 as i32;
/// NEW ext server sid (`PAD_BIND_RPC_ID2`).
const SID_NEW2: i32 = 0x8000_0101u32 as i32;
/// OLD main server sid (`PAD_BIND_OLD_RPC_ID1`).
const SID_OLD1: i32 = 0x8000_010fu32 as i32;
/// OLD ext server sid (`PAD_BIND_OLD_RPC_ID2`).
const SID_OLD2: i32 = 0x8000_011fu32 as i32;

/// Default RPC thread priority (`PADMAN_THPRI_LO`).
const THPRI_LO: i32 = 46;
/// Module version word for `PAD_RPCCMD_GET_MODVER` (`_irx_id.v`).
const MOD_VERSION: u32 = (3 << 8) | 6;

static mut OPEN_SLOTS: [u32; 2] = [0; 2];
static mut PADMAN_INIT: bool = false;

fn open_slots() -> &'static mut [u32; 2] {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(OPEN_SLOTS));
    unsafe { &mut *p }
}

fn padman_init() -> bool {
    let p = core::hint::black_box(core::ptr::addr_of!(PADMAN_INIT));
    unsafe { *p }
}

fn set_padman_init(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(PADMAN_INIT));
    unsafe { *p = v };
}

/// `padEnd`: close every open slot, clear the init flag, return 1.
fn pad_end() -> i32 {
    if padman_init() {
        *open_slots() = [0; 2];
        set_padman_init(false);
    }
    1
}

/// `padInit` (no transfer threads without the sio2 backend):
/// refresh semantics -- a re-init ends the previous driver state.
fn pad_init() -> i32 {
    if padman_init() {
        pad_end();
    }
    set_padman_init(true);
    1
}

/// `padPortOpen`: validate, refresh an already-open slot, mark the
/// slot open (disconnected until a transfer backend exists).
fn pad_port_open(port: u32, slot: u32) -> i32 {
    if port >= 2 || slot >= 4 {
        return 0;
    }
    if !padman_init() {
        pad_init();
    }
    open_slots()[port as usize] |= 1 << slot;
    1
}

/// `padPortClose`: 1 when the slot was open, 0 otherwise.
fn pad_port_close(port: u32, slot: u32) -> i32 {
    if port >= 2 || slot >= 4 {
        return 0;
    }
    let slots = open_slots();
    let bit = 1u32 << slot;
    if slots[port as usize] & bit == 0 {
        return 0;
    }
    slots[port as usize] &= !bit;
    1
}

#[repr(C, align(16))]
struct ServerBuf([u8; 128]);

static mut QD: SifRpcDataQueue = SifRpcDataQueue::new();
static mut QD_EXT: SifRpcDataQueue = SifRpcDataQueue::new();
static mut SD0: SifRpcServerData = SifRpcServerData::new();
static mut SD1: SifRpcServerData = SifRpcServerData::new();
static mut SDEXT0: SifRpcServerData = SifRpcServerData::new();
static mut SDEXT1: SifRpcServerData = SifRpcServerData::new();
static mut SB0: ServerBuf = ServerBuf([0; 128]);
static mut SB1: ServerBuf = ServerBuf([0; 128]);
static mut SBEXT0: ServerBuf = ServerBuf([0; 128]);
static mut SBEXT1: ServerBuf = ServerBuf([0; 128]);

extern "C" fn rpc_pad_server(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    let data = buffer as *mut u32;
    let mut command = unsafe { *data };
    // xpadman command normalisation (rpcserver.c): old-style
    // 0x800001xx commands map to xx+1; a bare 0x100 is a no-op.
    if command & 0x100 != 0 {
        if command & 0x8000_0000 != 0 {
            command = (command & 0xff).wrapping_add(1);
        } else if command == 0x100 {
            return buffer;
        }
    }
    let word = |i: usize| unsafe { *data.add(i) };
    let set = |i: usize, v: u32| unsafe { *data.add(i) = v };
    match command {
        // PAD_RPCCMD_OPEN: result at data[3]
        0x01 => set(3, pad_port_open(word(1), word(2)) as u32),
        // PAD_RPCCMD_INFO_ACT / INFO_COMB / INFO_MODE: data[5];
        // disconnected pads never reach TASK_UPDATE_PAD upstream,
        // so these return 0.
        0x03 | 0x04 | 0x05 => set(5, 0),
        // PAD_RPCCMD_SET_MMODE / SET_ACTDIR / SET_ACTALIGN: data[5]
        0x06 | 0x07 | 0x08 => set(5, 0),
        // PAD_RPCCMD_GET_BTNMASK: data[3]
        0x09 => set(3, 0),
        // PAD_RPCCMD_SET_BTNINFO: data[4]
        0x0a => set(4, 0),
        // PAD_RPCCMD_SET_VREF: data[7]
        0x0b => set(7, 0),
        // PAD_RPCCMD_GET_PORTMAX: data[3]
        0x0c => set(3, 2),
        // PAD_RPCCMD_GET_SLOTMAX: data[3] (no multitap backend)
        0x0d => set(3, 1),
        // PAD_RPCCMD_CLOSE: data[3]
        0x0e => set(3, pad_port_close(word(1), word(2)) as u32),
        // PAD_RPCCMD_END: data[3]
        0x0f => set(3, pad_end() as u32),
        // PAD_RPCCMD_INIT: data[3]
        0x10 => set(3, pad_init() as u32),
        // PAD_RPCCMD_GET_MODVER: data[3]
        0x12 => set(3, MOD_VERSION),
        _ => {}
    }
    buffer
}

extern "C" fn rpc_pad_server_ext(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    // Upstream: the extend service is unsupported; buffer returned
    // unchanged.
    buffer
}

fn ensure_sif() {
    if unsafe { sceSifCheckInit() } == 0 {
        unsafe { sceSifInit() };
    }
    unsafe { sceSifInitRpc(0) };
}

extern "C" fn rpc_thread(_arg: *mut c_void) {
    ensure_sif();
    let qd_p = core::hint::black_box(core::ptr::addr_of_mut!(QD));
    unsafe {
        sceSifSetRpcQueue(qd_p, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = rpc_pad_server;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!(SD0),
            SID_NEW1,
            f,
            core::ptr::addr_of_mut!(SB0) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd_p,
        );
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!(SD1),
            SID_OLD1,
            f,
            core::ptr::addr_of_mut!(SB1) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd_p,
        );
        sceSifRpcLoop(qd_p);
    }
}

extern "C" fn rpc_thread_ext(_arg: *mut c_void) {
    ensure_sif();
    let qd_p = core::hint::black_box(core::ptr::addr_of_mut!(QD_EXT));
    unsafe {
        sceSifSetRpcQueue(qd_p, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = rpc_pad_server_ext;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!(SDEXT0),
            SID_NEW2,
            f,
            core::ptr::addr_of_mut!(SBEXT0) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd_p,
        );
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!(SDEXT1),
            SID_OLD2,
            f,
            core::ptr::addr_of_mut!(SBEXT1) as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd_p,
        );
        sceSifRpcLoop(qd_p);
    }
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let mut ok = true;
    match Thread::spawn_with_stack(rpc_thread, THPRI_LO, 0x800) {
        Ok(t) => {
            if t.start(core::ptr::null_mut()).is_err() {
                ok = false;
            }
            core::mem::forget(t);
        }
        Err(_) => ok = false,
    }
    match Thread::spawn_with_stack(rpc_thread_ext, THPRI_LO, 0x800) {
        Ok(t) => {
            if t.start(core::ptr::null_mut()).is_err() {
                ok = false;
            }
            core::mem::forget(t);
        }
        Err(_) => ok = false,
    }
    if ok {
        MODULE_RESIDENT_END
    } else {
        MODULE_NO_RESIDENT_END
    }
}
