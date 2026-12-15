//! `padman` IOP module (ps2sdk freepad/xpadman port): registers
//! the NEW (0x80000100) and OLD (0x8000010f) pad RPC servers
//! plus the EXT pair (0x80000101 / 0x8000011f), the `padman`
//! v1.2 library export table, and the full freepad transfer
//! engine on top of the sio2man pad transfers:
//!
//! * `sio2Cmds`: per-device-class command packet builders
//!   (find-pads, mouse, negicon, guns, digital, joystick,
//!   analog, jogcon, config) with the upstream fn-table dispatch.
//! * `padData`: per-slot transfer records, `pdTransfer` frame
//!   assembly over `sio2_transfer2`, multitap slot switching.
//! * `padCmds`: transfer-synchronised pad commands (read data,
//!   config-mode queries, actuator/mode programming).
//! * `padInit`: vblank-driven main/transfer threads, EE frame
//!   DMA (`DmaSendEE`), connection tracking.
//! * `padPortOpen`: per-slot update/query/set-* task threads.
//! * `padMiscFuncs`: end/close and the public pad* API.
//!
//! Builds with `BUILDING_XPADMAN` semantics (so padGetSlotMax
//! queries the multitap slot count through sio2man).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o padman.irx
//! target/iop/release/prussia_iop_padman`.
//!
//! NOTE on statics access: module globals are reached through
//! `#[inline(never)]` pointer helpers (`black_box` based), and
//! divisions use only constant divisors or proven-nonzero
//! values -- `srxfixup --irx1` rejects unpaired HI16/LO16
//! relocations (see ramdrv).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports as imp;
use prussia_iop_kernel::thread::{IopThread, IopThreadInfo, TH_C};
use prussia_iop_kernel::vblank::{
    register_handler as vblank_register, release_handler as vblank_release,
    VBLANK_END as VB_PHASE_END, VBLANK_START as VB_PHASE_START,
};
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifDmaStat, sceSifInit, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRpcLoop, sceSifSetDma, sceSifSetRpcQueue, IrxExportTable, SifDmaTransfer,
    SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
    sio2_mtap_change_slot, sio2_mtap_get_slot_max, sio2_mtap_update_slots, sio2_pad_transfer_init2,
    sio2_stat70_get2, sio2_transfer2, sio2_transfer_reset2,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("padman", 3, 6);

/// RPC thread default priority (`PADMAN_THPRI_LO`).
const THPRI_LO_DFLT: i32 = 46;
/// Transfer thread default priority (`PADMAN_THPRI_HI`).
const THPRI_HI_DFLT: i32 = 20;

/// Pad states.
const PAD_STATE_DISCONN: u16 = 0x00;
const PAD_STATE_FINDPAD: u16 = 0x01;
const PAD_STATE_FINDCTP1: u16 = 0x02;
const PAD_STATE_EXECCMD: u16 = 0x05;
const PAD_STATE_STABLE: u16 = 0x06;
const PAD_STATE_ERROR: u16 = 0x07;

/// Pad request states.
const PAD_RSTAT_COMPLETE: u16 = 0x00;
const PAD_RSTAT_FAILED: u16 = 0x01;
const PAD_RSTAT_BUSY: u16 = 0x02;

/// Mode-config states.
const MODE_CONFIG_NO_PAD: u8 = 0x0;
const MODE_CONFIG_QUERY_PAD: u8 = 0x1;
const MODE_CONFIG_READY: u8 = 0x2;

/// Pad tasks.
const TASK_NONE: u32 = 0;
const TASK_UPDATE_PAD: u32 = 1;
const TASK_QUERY_PAD: u32 = 2;
const TASK_PORT_CLOSE: u32 = 3;
const TASK_SET_MAIN_MODE: u32 = 4;
const TASK_SET_ACT_ALIGN: u32 = 5;
const TASK_SET_BUTTON_INFO: u32 = 6;
const TASK_SET_VREF_PARAM: u32 = 7;

/// Main eventflag bits.
const EF_UPDATE_PAD: u32 = 0x0001;
const EF_QUERY_PAD: u32 = 0x0002;
const EF_SET_MAIN_MODE: u32 = 0x0008;
const EF_SET_ACT_ALIGN: u32 = 0x0010;
const EF_SET_SET_BUTTON_INFO: u32 = 0x0020;
const EF_SET_VREF_PARAM: u32 = 0x0040;
const EF_PAD_TRANSFER_START: u32 = 0x0080;
const EF_PAD_TRANSFER_DONE: u32 = 0x0100;
const EF_TASK_DONE: u32 = 0x0200;
const EF_PORT_CLOSE: u32 = 0x0400;
const EF_EXIT_THREAD: u32 = 0x1000;

/// Vblank eventflag bits.
const EF_VB_TRANSFER: u32 = 0x0001;
const EF_VB_TRANSFER_DONE: u32 = 0x0004;
const EF_VB_WAIT_THREAD_EXIT: u32 = 0x0008;

/// WaitEventFlag modes (`WEF_OR`/`WEF_AND`/`WEF_CLEAR`).
const WEF_OR: i32 = 1;
const WEF_CLEAR: i32 = 0x10;

/// Pad IDs (`PAD_ID_*` in sio2Cmds.h).
const PAD_ID_FINDPADS: u8 = 0x01;
const PAD_ID_CONFIG: u8 = 0xF3;

/// `vblankData_t` (24 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct VblankData {
    pad_end: i32,
    eventflag: i32,
    init: i32,
    stop_transfer: i32,
    tid_1: i32,
    tid_2: i32,
}

const _: () = assert!(core::mem::size_of::<VblankData>() == 24);

/// `ee_paddata_t` (128 bytes; DMA'd to the EE pad area).
#[repr(C)]
#[derive(Clone, Copy)]
struct EePadData {
    data: [u8; 32],
    act_dir_data: [u32; 2],
    act_align_data: [u32; 2],
    act_data: [u32; 4],
    comb_data: [u32; 4],
    mode_table: [u32; 2],
    frame: u32,
    find_pad_retries: u32,
    length: u32,
    mode_config: u8,
    mode_cur_id: u8,
    model: u8,
    button_data_ready: u8,
    nr_of_modes: u8,
    mode_cur_offs: u8,
    nr_of_actuators: u8,
    num_act_comb: u8,
    val_c6: u8,
    mode: u8,
    lock: u8,
    act_dir_size: u8,
    state: u8,
    req_state: u8,
    current_task: u8,
    run_task: u8,
    stat70bit: u8,
    padding: [u8; 11],
}

impl EePadData {
    const fn zeroed() -> Self {
        Self {
            data: [0; 32],
            act_dir_data: [0; 2],
            act_align_data: [0; 2],
            act_data: [0; 4],
            comb_data: [0; 4],
            mode_table: [0; 2],
            frame: 0,
            find_pad_retries: 0,
            length: 0,
            mode_config: 0,
            mode_cur_id: 0,
            model: 0,
            button_data_ready: 0,
            nr_of_modes: 0,
            mode_cur_offs: 0,
            nr_of_actuators: 0,
            num_act_comb: 0,
            val_c6: 0,
            mode: 0,
            lock: 0,
            act_dir_size: 0,
            state: 0,
            req_state: 0,
            current_task: 0,
            run_task: 0,
            stat70bit: 0,
            padding: [0; 11],
        }
    }
}

const _: () = assert!(core::mem::size_of::<EePadData>() == 128);

/// `ee_old_paddata_t` (64 bytes pre-3.6 EE frame).
#[repr(C)]
#[derive(Clone, Copy)]
struct EeOldPadData {
    frame: u32,
    state: u8,
    req_state: u8,
    ok: u8,
    unkn7: u8,
    data: [u8; 32],
    length: u32,
    request: u8,
    ctp: u8,
    model: u8,
    correction: u8,
    error_count: u8,
    unk49: [u8; 15],
}

impl EeOldPadData {
    const fn zeroed() -> Self {
        Self {
            frame: 0,
            state: 0,
            req_state: 0,
            ok: 0,
            unkn7: 0,
            data: [0; 32],
            length: 0,
            request: 0,
            ctp: 0,
            model: 0,
            correction: 0,
            error_count: 0,
            unk49: [0; 15],
        }
    }
}

const _: () = assert!(core::mem::size_of::<EeOldPadData>() == 64);

/// `padState_t` (460 bytes; `ee_pdata`/`ee_old_pdata` are the
/// EE-DMA'd heads).
#[repr(C)]
struct PadState {
    ee_pdata: EePadData,
    ee_old_pdata: EeOldPadData,
    mode_config: u8,
    mode_cur_id: u8,
    model: u8,
    num_modes: u8,
    mode_cur_offs: u8,
    num_actuators: u8,
    num_act_comb: u8,
    disconnected: u8,
    act_data: [u8; 16],
    comb_data: [u8; 16],
    mode_table: [u8; 8],
    button_info: [u8; 4],
    button_mask: [u8; 4],
    mode_param: [u8; 12],
    val_c4: u16,
    val_c6: u16,
    inbuffer: [u8; 32],
    outbuffer: [u8; 32],
    button_status: [u8; 32],
    button_data_ready: u32,
    mode: u8,
    lock: u8,
    _pad_a: [u8; 2],
    ee_act_direct_data: [u8; 8],
    ee_act_direct_size: i16,
    _pad_b: [u8; 2],
    ee_act_align_data: [u8; 8],
    state: u16,
    req_state: u16,
    frame: u32,
    padarea_ee_addr: u32,
    find_pad_retries: u32,
    updatepad_tid: i32,
    querypad_tid: i32,
    unused158: i32,
    setmainmode_tid: i32,
    setactalign_tid: i32,
    setbuttoninfo_tid: i32,
    setvrefparam_tid: i32,
    eventflag: i32,
    port: u16,
    slot: u16,
    current_task: u32,
    run_task: u32,
    task_tid: u32,
    stat70bit: u32,
    val_184: u32,
}

const _: () = assert!(core::mem::size_of::<PadState>() == 460);

/// `sif_buffer` immediately followed by `padState[2][4]`
/// (upstream relies on the adjacency for the 128-byte sif DMA).
#[repr(C)]
struct SifBlock {
    sif_buffer: [u32; 4],
    pad_state: [PadState; 8],
}

static mut SIF_BLOCK: SifBlock = unsafe { core::mem::zeroed() };
static mut PAD_PORTDATA: [u32; 2] = [0; 2];
static mut OPEN_SLOTS: [u32; 2] = [0; 2];
static mut VBLANK_DATA: VblankData = VblankData {
    pad_end: 0,
    eventflag: 0,
    init: 0,
    stop_transfer: 0,
    tid_1: 0,
    tid_2: 0,
};
static mut PADMAN_INITF: bool = false;
static mut PAD_EE_ADDR: u32 = 0;
static mut PAD_PORT: i32 = 0;
static mut PAD_SLOT: i32 = 0;
static mut THPRI_HI: i32 = THPRI_HI_DFLT;
static mut THPRI_LO: i32 = THPRI_LO_DFLT;
static mut SIFDMA_TD: [SifDmaTransfer; 9] = [SifDmaTransfer {
    src: core::ptr::null_mut(),
    dest: core::ptr::null_mut(),
    size: 0,
    attr: 0,
}; 9];
static mut VBLANK_END: i32 = 0;
static mut FRAME_COUNT: u32 = 0;
static mut SIFDMA_ID: i32 = 0;
static mut VBLANK_START_COUNT: u32 = 0;
static mut MAIN_THREAD_COUNT: i32 = 0;
static mut MAIN_THREAD_COUNT2: u32 = 0;

#[inline(never)]
fn sif_buffer_ptr() -> *mut u32 {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SIF_BLOCK)) as *mut u32;
    b
}

#[inline(never)]
fn pad_state_base() -> *mut PadState {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SIF_BLOCK)) as *mut SifBlock;
    unsafe { core::ptr::addr_of_mut!((*b).pad_state) as *mut PadState }
}

#[inline(never)]
fn pstate(port: usize, slot: usize) -> *mut PadState {
    unsafe { pad_state_base().add(port * 4 + slot) }
}

#[inline(never)]
fn pad_portdata_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAD_PORTDATA)) as *mut u32
}

#[inline(never)]
fn open_slots_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(OPEN_SLOTS)) as *mut u32
}

#[inline(never)]
fn vblank_data_ptr() -> *mut VblankData {
    core::hint::black_box(core::ptr::addr_of_mut!(VBLANK_DATA))
}

#[inline(never)]
fn padman_initf_ptr() -> *mut bool {
    core::hint::black_box(core::ptr::addr_of_mut!(PADMAN_INITF))
}

#[inline(never)]
fn pad_ee_addr_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAD_EE_ADDR))
}

#[inline(never)]
fn pad_port_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAD_PORT))
}

#[inline(never)]
fn pad_slot_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAD_SLOT))
}

#[inline(never)]
fn thpri_hi_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(THPRI_HI))
}

#[inline(never)]
fn thpri_lo_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(THPRI_LO))
}

#[inline(never)]
fn sifdma_td_ptr() -> *mut SifDmaTransfer {
    core::hint::black_box(core::ptr::addr_of_mut!(SIFDMA_TD)) as *mut SifDmaTransfer
}

#[inline(never)]
fn vblank_end_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(VBLANK_END))
}

#[inline(never)]
fn frame_count_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(FRAME_COUNT))
}

#[inline(never)]
fn sifdma_id_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(SIFDMA_ID))
}

#[inline(never)]
fn vblank_start_count_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(VBLANK_START_COUNT))
}

#[inline(never)]
fn main_thread_count_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(MAIN_THREAD_COUNT))
}

#[inline(never)]
fn main_thread_count2_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(MAIN_THREAD_COUNT2))
}

fn padman_init_get() -> bool {
    unsafe { *padman_initf_ptr() }
}

fn padman_init_set(v: bool) {
    unsafe { *padman_initf_ptr() = v };
}

/// `WaitClearEvent` (freepad.c): OR-wait including the exit bit,
/// clear the waited bits (exit thread when EF_EXIT_THREAD seen).
#[inline(never)]
fn wait_clear_event(eventflag: i32, bits: u32) {
    let mut resbits: u32 = 0;
    let _ = unsafe {
        imp::WaitEventFlag(eventflag, bits | EF_EXIT_THREAD, WEF_OR, &mut resbits)
    };
    if resbits & EF_EXIT_THREAD != 0 {
        let _ = unsafe { imp::SetEventFlag(eventflag, EF_EXIT_THREAD) };
        prussia_iop_kernel::thread::exit_thread();
    }
    let _ = unsafe { imp::ClearEventFlag(eventflag, !bits) };
}

#[inline(never)]
fn create_event() -> i32 {
    let param = prussia_iop_kernel::eventflag::IopEvent {
        attr: prussia_iop_kernel::eventflag::EA_MULTI,
        option: 0,
        bits: 0,
    };
    unsafe {
        imp::CreateEventFlag(&param as *const prussia_iop_kernel::eventflag::IopEvent as *const c_void)
    }
}

#[inline(never)]
fn set_event(ef: i32, bits: u32) -> i32 {
    unsafe { imp::SetEventFlag(ef, bits) }
}

#[inline(never)]
fn wait_event(ef: i32, bits: u32, mode: i32) {
    let _ = unsafe { imp::WaitEventFlag(ef, bits, mode, core::ptr::null_mut()) };
}

#[inline(never)]
fn create_thread(
    entry: extern "C" fn(*mut c_void),
    option: u32,
    stacksize: u32,
    priority: i32,
) -> i32 {
    let param = IopThread {
        attr: TH_C,
        option,
        func: entry as *const c_void,
        stack_size: stacksize,
        priority: priority as u32,
    };
    unsafe {
        imp::CreateThread(
            core::ptr::addr_of!(param) as *mut IopThread as *mut c_void,
        )
    }
}

#[inline(never)]
fn start_thread(tid: i32) -> i32 {
    unsafe { imp::StartThread(tid, core::ptr::null_mut()) }
}

#[inline(never)]
fn delete_thread(tid: i32) -> i32 {
    unsafe { imp::DeleteThread(tid) }
}

/// The padstate owning the calling task thread (its creation
/// `option`), as upstream obtains via ReferThreadStatus(TH_SELF).
#[inline(never)]
fn thread_pstate() -> *mut PadState {
    let mut info: IopThreadInfo = unsafe { core::mem::zeroed() };
    let _ = prussia_iop_kernel::thread::refer_status(0, &mut info);
    info.option as *mut PadState
}

fn cstr_len(s: *const u8) -> i32 {
    let mut n = 0i32;
    while unsafe { *s.add(n as usize) } != 0 {
        n += 1;
    }
    n
}

fn cstr_ncmp(a: *const u8, b: *const u8, n: i32) -> i32 {
    let mut i = 0i32;
    while i < n {
        let (x, y) = (
            unsafe { *a.add(i as usize) },
            unsafe { *b.add(i as usize) },
        );
        if x != y {
            return x as i32 - y as i32;
        }
        if x == 0 {
            return 0;
        }
        i += 1;
    }
    0
}

fn strtol10(s: *const u8) -> i32 {
    let mut v = 0i32;
    let mut i = 0usize;
    while unsafe { *s.add(i) }.is_ascii_digit() {
        v = v * 10 + (unsafe { *s.add(i) } - b'0') as i32;
        i += 1;
    }
    v
}


// ============================================================
// sio2Cmds.c: per-device-class command packet builders.
// ============================================================

/// Maximum registered device classes (`SIO2_CMD_MAX`).
const SIO2_CMD_MAX: usize = 16;

type CmdReadData = extern "C" fn(*mut u8);
type CmdCtrl1 = extern "C" fn(u32, u32) -> u32;
type CmdCtrl2 = extern "C" fn(u32) -> u32;
type CmdU32Fn = extern "C" fn() -> u32;
type CmdBufFn = extern "C" fn(*mut u8) -> u32;

/// `sio2Cmds_t` (fn-table per device class).
#[repr(C)]
#[derive(Clone, Copy)]
struct Sio2Cmds {
    id: u8,
    pad: [u8; 3],
    readdata: Option<CmdReadData>,
    getportctrl1: Option<CmdCtrl1>,
    getportctrl2: Option<CmdCtrl2>,
    reg_data: Option<CmdU32Fn>,
    size1: Option<CmdU32Fn>,
    size2: Option<CmdU32Fn>,
    enterconfigmode: Option<CmdBufFn>,
    exitconfigmode: Option<CmdBufFn>,
    querymodel: Option<CmdBufFn>,
    queryact: Option<CmdBufFn>,
    querycomb: Option<CmdBufFn>,
    querymode: Option<CmdBufFn>,
    querybuttonmask: Option<CmdBufFn>,
    setbuttoninfo: Option<CmdBufFn>,
    setvrefparam: Option<CmdBufFn>,
    setmainmode: Option<CmdBufFn>,
    setactalign: Option<CmdBufFn>,
}

impl Sio2Cmds {
    const fn zeroed() -> Self {
        Self {
            id: 0,
            pad: [0; 3],
            readdata: None,
            getportctrl1: None,
            getportctrl2: None,
            reg_data: None,
            size1: None,
            size2: None,
            enterconfigmode: None,
            exitconfigmode: None,
            querymodel: None,
            queryact: None,
            querycomb: None,
            querymode: None,
            querybuttonmask: None,
            setbuttoninfo: None,
            setvrefparam: None,
            setmainmode: None,
            setactalign: None,
        }
    }
}

static mut SIO2_CMDS: [Sio2Cmds; SIO2_CMD_MAX] = [Sio2Cmds::zeroed(); SIO2_CMD_MAX];
static mut NUM_CONTROLLERS: i32 = 0;

#[inline(never)]
fn sio2_cmds_base() -> *mut Sio2Cmds {
    core::hint::black_box(core::ptr::addr_of_mut!(SIO2_CMDS)) as *mut Sio2Cmds
}

#[inline(never)]
fn num_controllers_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(NUM_CONTROLLERS))
}

#[inline(never)]
fn sio2cmd_reset() {
    for i in 0..SIO2_CMD_MAX {
        unsafe { (*sio2_cmds_base().add(i)).id = 0 };
    }
    unsafe { *num_controllers_ptr() = 0 };
}

#[inline(never)]
fn setup_cmds(s: &Sio2Cmds) -> i32 {
    let num = unsafe { *num_controllers_ptr() };
    if num + 1 < SIO2_CMD_MAX as i32 {
        if num > 0 {
            let mut i = 0i32;
            loop {
                if s.id == unsafe { (*sio2_cmds_base().add(i as usize)).id } {
                    return 0;
                }
                i += 1;
                if !(num > i) {
                    break;
                }
            }
        }
        unsafe {
            *sio2_cmds_base().add(num as usize) = *s;
            *num_controllers_ptr() = num + 1;
        }
        return 1;
    }
    0
}

fn cmd_entry(id_hi: u8) -> Option<*mut Sio2Cmds> {
    let num = unsafe { *num_controllers_ptr() };
    let base = sio2_cmds_base();
    for i in 0..num {
        let e = unsafe { base.add(i as usize) };
        if unsafe { (*e).id } == id_hi {
            return Some(e);
        }
    }
    None
}

fn sio2cmd_check_id(id: u8) -> u32 {
    if cmd_entry(id >> 4).is_some() {
        1
    } else {
        0
    }
}

fn cmd_get_port_ctrl1(id: u8, b: u32, c: u8) -> u32 {
    if let Some(e) = cmd_entry(id >> 4) {
        if let Some(f) = unsafe { (*e).getportctrl1 } {
            return f(b, c as u32);
        }
    }
    0
}

fn cmd_get_port_ctrl2(id: u32, b: u32) -> u32 {
    if let Some(e) = cmd_entry((id >> 4) as u8) {
        if let Some(f) = unsafe { (*e).getportctrl2 } {
            return f(b);
        }
    }
    0
}

fn cmd_set_read_data(id: u32, buf: *mut u8) {
    if let Some(e) = cmd_entry((id >> 4) as u8) {
        if let Some(f) = unsafe { (*e).readdata } {
            f(buf);
        }
    }
}

fn cmd_buf_dispatch(id: u32, buf: *mut u8, which: u8) -> u32 {
    if let Some(e) = cmd_entry((id >> 4) as u8) {
        let f = unsafe {
            match which {
                0 => (*e).enterconfigmode,
                1 => (*e).exitconfigmode,
                2 => (*e).querymodel,
                3 => (*e).queryact,
                4 => (*e).querycomb,
                5 => (*e).querymode,
                6 => (*e).querybuttonmask,
                7 => (*e).setbuttoninfo,
                8 => (*e).setvrefparam,
                9 => (*e).setmainmode,
                _ => (*e).setactalign,
            }
        };
        if let Some(f) = f {
            return f(buf);
        }
    }
    0
}

// ---- FindPads (id hi 0x0) ----
extern "C" fn findpads_read_data(a: *mut u8) {
    unsafe {
        *a = 1;
        *a.add(1) = 0x42;
        *a.add(2) = 0;
        *a.add(3) = 0;
        *a.add(4) = 0;
    }
}
extern "C" fn findpads_ctrl1(a: u32, _b: u32) -> u32 {
    if a == 0 {
        0xFFC0_0505
    } else {
        0xFF06_0505
    }
}
extern "C" fn findpads_ctrl2(a: u32) -> u32 {
    if a == 0 {
        0x2000A
    } else {
        0x2012C
    }
}
extern "C" fn findpads_size1() -> u32 {
    0x5
}
extern "C" fn findpads_reg_data() -> u32 {
    let res1 = ((findpads_size1() & 0x1FF) << 8) | 0x40;
    let res2 = (findpads_size1() & 0x1FF) << 18;
    res1 | res2
}
extern "C" fn findpads_enter_config(_a: *mut u8) -> u32 {
    0
}
#[inline(never)]
fn init_findpads() {
    let mut s = Sio2Cmds::zeroed();
    s.id = PAD_ID_FINDPADS >> 4;
    s.readdata = Some(findpads_read_data);
    s.getportctrl1 = Some(findpads_ctrl1);
    s.getportctrl2 = Some(findpads_ctrl2);
    s.reg_data = Some(findpads_reg_data);
    s.size1 = Some(findpads_size1);
    s.size2 = Some(findpads_size1);
    s.enterconfigmode = Some(findpads_enter_config);
    setup_cmds(&s);
}

// ---- Mouse (id hi 0x1) ----
extern "C" fn mouse_read_data(a: *mut u8) {
    unsafe {
        *a = 1;
        *a.add(1) = 0x42;
        for i in 2..9 {
            *a.add(i) = 0;
        }
    }
}
extern "C" fn mouse_ctrl1(a: u32, _b: u32) -> u32 {
    findpads_ctrl1(a, 0)
}
extern "C" fn mouse_ctrl2(a: u32) -> u32 {
    if a == 0 {
        0x20014
    } else {
        0x2012C
    }
}
extern "C" fn mouse_reg_data() -> u32 {
    0x1c0740
}
extern "C" fn mouse_size() -> u32 {
    0x7
}
extern "C" fn mouse_enter_config(a: *mut u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = 0x43;
        *a.add(3) = 1;
    }
    0x7
}
#[inline(never)]
fn init_mouse() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x12 >> 4;
    s.readdata = Some(mouse_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(mouse_reg_data);
    s.size1 = Some(mouse_size);
    s.size2 = Some(mouse_size);
    s.enterconfigmode = Some(mouse_enter_config);
    setup_cmds(&s);
}

// ---- Negicon (id hi 0x2) ----
extern "C" fn negicon_enter_config(a: *mut u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = 0x43;
        *a.add(3) = 1;
    }
    0x9
}
extern "C" fn size9() -> u32 {
    0x9
}
extern "C" fn reg_240940() -> u32 {
    0x240940
}
#[inline(never)]
fn init_negicon() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x23 >> 4;
    s.readdata = Some(mouse_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_240940);
    s.size1 = Some(size9);
    s.size2 = Some(size9);
    s.enterconfigmode = Some(negicon_enter_config);
    setup_cmds(&s);
}

// ---- KonamiGun (id hi 0x3) / Digital (id hi 0x4): identical cmd sets ----
extern "C" fn size5() -> u32 {
    0x5
}
extern "C" fn reg_140540() -> u32 {
    0x140540
}
extern "C" fn small_enter_config(a: *mut u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = 0x43;
        *a.add(3) = 1;
    }
    0x5
}
#[inline(never)]
fn init_konami_gun() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x31 >> 4;
    s.readdata = Some(findpads_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_140540);
    s.size1 = Some(size5);
    s.size2 = Some(size5);
    s.enterconfigmode = Some(small_enter_config);
    setup_cmds(&s);
}
#[inline(never)]
fn init_digital() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x41 >> 4;
    s.readdata = Some(findpads_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_140540);
    s.size1 = Some(size5);
    s.size2 = Some(size5);
    s.enterconfigmode = Some(small_enter_config);
    setup_cmds(&s);
}

// ---- Joystick (id hi 0x5) / NamcoGun (id hi 0x6) ----
#[inline(never)]
fn init_joystick() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x53 >> 4;
    s.readdata = Some(mouse_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_240940);
    s.size1 = Some(size9);
    s.size2 = Some(size9);
    s.enterconfigmode = Some(negicon_enter_config);
    setup_cmds(&s);
}
#[inline(never)]
fn init_namco_gun() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x63 >> 4;
    s.readdata = Some(mouse_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_240940);
    s.size1 = Some(size9);
    s.size2 = Some(size9);
    s.enterconfigmode = Some(negicon_enter_config);
    setup_cmds(&s);
}

// ---- Analog (id hi 0x7) ----
extern "C" fn analog_read_data(a: *mut u8) {
    unsafe {
        *a = 1;
        *a.add(1) = 0x42;
        for i in 2..15 {
            *a.add(i) = 0;
        }
    }
}
extern "C" fn analog_ctrl1(a: u32, b: u32) -> u32 {
    if a != 0 {
        return 0xFF06_0505;
    }
    let mut val1 = if b & 0x2 == 0 { 0x5 } else { 0xA };
    let val2 = if b & 0x2 == 0 { 0x5 } else { 0xA };
    val1 &= 0xFFFF_00FF;
    let mut val3 = val1 | (val2 << 8);
    val1 = if b & 0x2 == 0 { 0xC0 } else { 0x60 };
    val3 &= 0xFF00_FFFF;
    val3 = val3 | (val1 << 16) | 0xFF00_0000;
    val3
}
extern "C" fn analog_ctrl2(a: u32) -> u32 {
    mouse_ctrl2(a)
}
extern "C" fn analog_enter_config(a: *mut u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = 0x43;
        *a.add(3) = 1;
    }
    0x15
}
#[inline(never)]
fn init_analog() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0x73 >> 4;
    s.readdata = Some(analog_read_data);
    s.getportctrl1 = Some(analog_ctrl1);
    s.getportctrl2 = Some(analog_ctrl2);
    s.enterconfigmode = Some(analog_enter_config);
    setup_cmds(&s);
}

// ---- Jogcon (id hi 0xE) ----
extern "C" fn jogcon_reg_data() -> u32 {
    0x340d40
}
extern "C" fn size13() -> u32 {
    0xD
}
extern "C" fn jogcon_enter_config(a: *mut u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = 0x43;
        *a.add(3) = 1;
    }
    0xD
}
#[inline(never)]
fn init_jogcon() {
    let mut s = Sio2Cmds::zeroed();
    s.id = 0xE3 >> 4;
    s.readdata = Some(analog_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(jogcon_reg_data);
    s.size1 = Some(size13);
    s.size2 = Some(size13);
    s.enterconfigmode = Some(jogcon_enter_config);
    setup_cmds(&s);
}

// ---- Config (id hi 0xF) ----
extern "C" fn config_read_data(a: *mut u8) {
    unsafe {
        *a = 1;
        *a.add(1) = 0x42;
        *a.add(3) = 0x5A;
        *a.add(4) = 0x5A;
        *a.add(5) = 0x5A;
        *a.add(6) = 0x5A;
        *a.add(7) = 0x5A;
        *a.add(8) = 0x5A;
    }
}
fn config_pkt(a: *mut u8, cmd: u8, fill: u8) -> u32 {
    unsafe {
        *a = 1;
        *a.add(1) = cmd;
        *a.add(2) = 0;
        *a.add(3) = fill;
        *a.add(4) = fill;
        *a.add(5) = fill;
        *a.add(6) = fill;
        *a.add(7) = fill;
        *a.add(8) = fill;
    }
    9
}
extern "C" fn config_exit_config(a: *mut u8) -> u32 {
    let r = config_pkt(a, 0x43, 0x5a);
    unsafe { *a.add(3) = 0 };
    r
}
extern "C" fn config_query_model(a: *mut u8) -> u32 {
    config_pkt(a, 0x45, 0x5a)
}
extern "C" fn config_query_act(a: *mut u8) -> u32 {
    let r = config_pkt(a, 0x46, 0x5a);
    unsafe { *a.add(3) = 0 };
    r
}
extern "C" fn config_query_comb(a: *mut u8) -> u32 {
    let r = config_pkt(a, 0x47, 0x5a);
    unsafe { *a.add(3) = 0 };
    r
}
extern "C" fn config_query_mode(a: *mut u8) -> u32 {
    let r = config_pkt(a, 0x4c, 0x5a);
    unsafe { *a.add(3) = 0 };
    r
}
extern "C" fn config_query_button_mask(a: *mut u8) -> u32 {
    config_pkt(a, 0x41, 0x5a)
}
extern "C" fn config_set_button_info(a: *mut u8) -> u32 {
    config_pkt(a, 0x4F, 0)
}
extern "C" fn config_set_vref_param(a: *mut u8) -> u32 {
    config_pkt(a, 0x40, 0)
}
extern "C" fn config_set_main_mode(a: *mut u8) -> u32 {
    config_pkt(a, 0x44, 0)
}
extern "C" fn config_set_act_align(a: *mut u8) -> u32 {
    config_pkt(a, 0x4d, 0)
}
#[inline(never)]
fn init_config() {
    let mut s = Sio2Cmds::zeroed();
    s.id = PAD_ID_CONFIG >> 4;
    s.readdata = Some(config_read_data);
    s.getportctrl1 = Some(mouse_ctrl1);
    s.getportctrl2 = Some(mouse_ctrl2);
    s.reg_data = Some(reg_240940);
    s.size1 = Some(size9);
    s.size2 = Some(size9);
    s.exitconfigmode = Some(config_exit_config);
    s.querymodel = Some(config_query_model);
    s.queryact = Some(config_query_act);
    s.querycomb = Some(config_query_comb);
    s.querymode = Some(config_query_mode);
    s.querybuttonmask = Some(config_query_button_mask);
    s.setbuttoninfo = Some(config_set_button_info);
    s.setvrefparam = Some(config_set_vref_param);
    s.setmainmode = Some(config_set_main_mode);
    s.setactalign = Some(config_set_act_align);
    setup_cmds(&s);
}


// ============================================================
// padData.c: per-slot transfer records + sio2 frame assembly.
// ============================================================

/// `padData_t` (104 bytes, XPADMAN build).
#[repr(C)]
struct PadDataRec {
    active: u32,
    unused_4: u32,
    unused_8: u32,
    stat70bit: u32,
    in_size: u32,
    out_size: u32,
    in_buffer: [u8; 32],
    out_buffer: [u8; 32],
    port_ctrl1: u32,
    port_ctrl2: u32,
    reg_data: u32,
    error: u32,
}

const _: () = assert!(core::mem::size_of::<PadDataRec>() == 104);

/// `sio2_dma_arg_t` (12 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct Sio2DmaArg {
    addr: *mut u8,
    size: i32,
    count: i32,
}

/// `sio2_transfer_data_t` (148 bytes).
#[repr(C)]
struct PadTransferData {
    stat6c: u32,
    port_ctrl1: [u32; 4],
    port_ctrl2: [u32; 4],
    stat70: u32,
    regdata: [u32; 16],
    stat74: u32,
    in_size: u32,
    out_size: u32,
    inn: *mut u8,
    outt: *mut u8,
    in_dma: Sio2DmaArg,
    out_dma: Sio2DmaArg,
}

const _: () = assert!(core::mem::size_of::<PadTransferData>() == 148);

static mut PAD_DATA: [PadDataRec; 8] = unsafe { core::mem::zeroed() };
static mut SIO2_TD: PadTransferData = PadTransferData {
    stat6c: 0,
    port_ctrl1: [0; 4],
    port_ctrl2: [0; 4],
    stat70: 0,
    regdata: [0; 16],
    stat74: 0,
    in_size: 0,
    out_size: 0,
    inn: core::ptr::null_mut(),
    outt: core::ptr::null_mut(),
    in_dma: Sio2DmaArg {
        addr: core::ptr::null_mut(),
        size: 0,
        count: 0,
    },
    out_dma: Sio2DmaArg {
        addr: core::ptr::null_mut(),
        size: 0,
        count: 0,
    },
};
static mut SIO2_IN_BUFFER: [u8; 256] = [0; 256];
static mut SIO2_OUT_BUFFER: [u8; 256] = [0; 256];
static mut CHANGE_SLOT_BUFFER: [i32; 8] = [0; 8];
static mut TRANSFER_COUNT: i32 = 0;

#[inline(never)]
fn pad_data_base() -> *mut PadDataRec {
    core::hint::black_box(core::ptr::addr_of_mut!(PAD_DATA)) as *mut PadDataRec
}

#[inline(never)]
fn pdata(port: usize, slot: usize) -> *mut PadDataRec {
    unsafe { pad_data_base().add(port * 4 + slot) }
}

#[inline(never)]
fn sio2_td_ptr() -> *mut PadTransferData {
    core::hint::black_box(core::ptr::addr_of_mut!(SIO2_TD))
}

#[inline(never)]
fn sio2_in_buffer_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(SIO2_IN_BUFFER)) as *mut u8
}

#[inline(never)]
fn sio2_out_buffer_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(SIO2_OUT_BUFFER)) as *mut u8
}

#[inline(never)]
fn change_slot_buffer_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(CHANGE_SLOT_BUFFER)) as *mut i32
}

#[inline(never)]
fn transfer_count_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(TRANSFER_COUNT))
}

fn pd_get_in_size(id: u8) -> u32 {
    let id = if id == 0 { 0x41 } else { id };
    ((id & 0xf) as u32) * 2 + 3
}

fn pd_get_out_size(id: u8) -> u32 {
    pd_get_in_size(id)
}

fn pd_get_reg_data(id: u32) -> u32 {
    let ret1 = pd_get_in_size(id as u8);
    let ret2 = pd_get_out_size(id as u8);
    ((ret2 & 0x1FF) << 18) | ((ret1 & 0x1FF) << 8) | 0x40
}

fn pd_set_reg_data(port: u32, slot: u32, reg_data: u32) -> u32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).reg_data = reg_data };
        return 1;
    }
    0
}

#[inline(never)]
fn setup_read_data(port: u32, slot: u32, val: u32) -> u32 {
    let mut buf = [0u8; 32];
    let res = cmd_get_port_ctrl1(0, val, 0);
    pd_set_ctrl1(port, slot, res);
    let res = cmd_get_port_ctrl2(0, val);
    pd_set_ctrl2(port, slot, res);
    let res = pd_get_reg_data(0);
    pd_set_reg_data(port, slot, res);
    let res = pd_get_in_size(0);
    pd_set_in_size(port, slot, res);
    let res = pd_get_out_size(0);
    pd_set_out_size(port, slot, res);
    cmd_set_read_data(0, buf.as_mut_ptr());
    pd_set_in_buffer(port, slot, 0, buf.as_ptr());
    1
}

fn pd_set_active(port: u32, slot: u32, active: u32) -> u32 {
    let p = pdata(port as usize, slot as usize);
    let res = unsafe { (*p).active };
    unsafe { (*p).active = active };
    res
}

fn pd_is_active(port: u32, slot: u32) -> u32 {
    unsafe { (*pdata(port as usize, slot as usize)).active }
}

fn mtap_change_slot(slot: u32) -> u32 {
    let csb = change_slot_buffer_ptr();
    unsafe {
        *csb = -1;
        *csb.add(1) = -1;
        *csb.add(2) = -1;
        *csb.add(3) = -1;
    }
    if unsafe { (*pdata(0, slot as usize)).active } == 0
        && unsafe { (*pdata(1, slot as usize)).active } == 0
    {
        return 0;
    }
    if unsafe { (*pdata(0, slot as usize)).active } == 1 {
        unsafe { *csb = slot as i32 };
    }
    if unsafe { (*pdata(1, slot as usize)).active } == 1 {
        unsafe { *csb.add(1) = slot as i32 };
    }
    unsafe { sio2_mtap_change_slot(csb) };
    1
}

fn pd_set_stat70bit(port: u32, slot: u32, val: u32) -> u32 {
    let p = pdata(port as usize, slot as usize);
    let ret = unsafe { (*p).stat70bit };
    unsafe { (*p).stat70bit = val };
    ret
}

fn setup_transfer_data(index: u32, port: u32, slot: u32) -> u32 {
    let td = sio2_td_ptr();
    let rec = pdata(port as usize, slot as usize);
    let in_size = unsafe { (*rec).in_size };
    if in_size > 0 {
        for i in 0..in_size {
            unsafe {
                *(*td).inn.add((*td).in_size as usize) = *(*rec).in_buffer.as_ptr().add(i as usize);
                (*td).in_size += 1;
            }
        }
    }
    unsafe {
        (*td).out_size += (*rec).out_size;
        *(*td).port_ctrl1.as_mut_ptr().add(port as usize) = (*rec).port_ctrl1;
        *(*td).port_ctrl2.as_mut_ptr().add(port as usize) = (*rec).port_ctrl2;
        *(*td).regdata.as_mut_ptr().add(index as usize) =
            ((*rec).reg_data & 0xFFFF_FFFC) | (port & 0x3);
        *(*td).regdata.as_mut_ptr().add((index + 1) as usize) = 0;
    }
    index + 1
}

fn read_stat6c_bit(bit: u32) -> u32 {
    if unsafe { (*sio2_td_ptr()).stat6c } & (0x0001_0000u32 << bit) != 0 {
        1
    } else {
        0
    }
}

fn read_sio2_out_buffer(bit: u32, port: u32, slot: u32) -> u32 {
    let td = sio2_td_ptr();
    let rec = pdata(port as usize, slot as usize);
    if (unsafe { (*td).stat6c } >> 13) & 0x1 == 1 {
        unsafe { (*rec).error = 1 };
        return 0;
    }
    if read_stat6c_bit(bit) == 1 {
        unsafe { (*rec).error = 1 };
        return 0;
    }
    unsafe { (*rec).error = 0 };
    let out_size = unsafe { (*rec).out_size };
    if out_size > 0 {
        for i in 0..out_size {
            unsafe {
                *(*rec).out_buffer.as_mut_ptr().add(i as usize) =
                    *(*td).outt.add((*td).out_size as usize);
                (*td).out_size += 1;
            }
        }
    }
    1
}

fn pad_transfer(slot: u32) -> u32 {
    let td = sio2_td_ptr();
    let mut trans_count = 0u32;
    let mut port0_start = 0u32;
    let mut port1_start = 0u32;
    let mut val_port0 = 0u32;
    let mut val_port1 = 0u32;
    unsafe {
        (*td).in_size = 0;
        (*td).out_size = 0;
        (*td).in_dma.addr = core::ptr::null_mut();
        (*td).out_dma.addr = core::ptr::null_mut();
    }
    let stat70 = unsafe { sio2_stat70_get2() };
    pd_set_stat70bit(0, slot, (stat70 >> 4) & 1);
    pd_set_stat70bit(1, slot, (stat70 >> 5) & 1);
    let csb = change_slot_buffer_ptr();
    if unsafe { (*pdata(0, slot as usize)).active } == 1 && unsafe { *csb.add(4) } == 1 {
        val_port0 = 1;
        port0_start = 0;
        trans_count = setup_transfer_data(0, 0, slot);
    }
    if unsafe { (*pdata(1, slot as usize)).active } == 1 && unsafe { *csb.add(5) } == 1 {
        val_port1 = 1;
        port1_start = trans_count;
        trans_count = setup_transfer_data(trans_count, 1, slot);
    }
    if unsafe { (*pdata(0, slot as usize)).active } == 1 && unsafe { *csb.add(4) } != 1 {
        unsafe { (*pdata(0, slot as usize)).error = 0xA };
    }
    if unsafe { (*pdata(1, slot as usize)).active } == 1 && unsafe { *csb.add(5) } != 1 {
        unsafe { (*pdata(1, slot as usize)).error = 0xA };
    }
    if trans_count != 0 {
        unsafe { sio2_transfer2(td as *mut c_void) };
        unsafe { (*td).out_size = 0 };
        if val_port0 == 1 {
            read_sio2_out_buffer(port0_start, 0, slot);
            unsafe { (*td).out_size = (*pdata(0, slot as usize)).out_size };
        }
        if val_port1 == 1 {
            read_sio2_out_buffer(port1_start, 1, slot);
            unsafe { (*td).out_size = (*pdata(1, slot as usize)).out_size };
        }
        return 1;
    }
    0
}

fn pd_transfer() {
    unsafe { sio2_pad_transfer_init2() };
    unsafe { *transfer_count_ptr() += 1 };
    for slot in 0..4u32 {
        if unsafe { (*pdata(0, slot as usize)).active } == 1
            || unsafe { (*pdata(1, slot as usize)).active } == 1
        {
            if slot > 0 {
                mtap_change_slot(slot);
            }
            pad_transfer(slot);
        }
    }
    mtap_change_slot(0);
    unsafe { sio2_transfer_reset2() };
}

fn pd_get_stat70bit(port: u32, slot: u32) -> u32 {
    unsafe { (*pdata(port as usize, slot as usize)).stat70bit }
}

#[inline(never)]
fn pd_reset() {
    for i in 0..2usize {
        for j in 0..4usize {
            let rec = pdata(i, j);
            unsafe {
                (*rec).active = 0;
                (*rec).stat70bit = 0;
            }
        }
    }
    let td = sio2_td_ptr();
    unsafe {
        (*td).inn = sio2_in_buffer_ptr();
        (*td).outt = sio2_out_buffer_ptr();
    }
}

fn slot_check_connection(port: u32, slot: u32) -> u32 {
    let td = sio2_td_ptr();
    unsafe {
        (*td).in_size = 0;
        (*td).out_size = 0;
        (*td).out_dma.addr = core::ptr::null_mut();
        (*td).in_dma.addr = core::ptr::null_mut();
    }
    let csb = change_slot_buffer_ptr();
    if unsafe { *csb.add(4 + port as usize) } == 1 {
        let stat70 = unsafe { sio2_stat70_get2() };
        match port {
            0 => {
                pd_set_stat70bit(0, slot, (stat70 >> 4) & 0x1);
            }
            1 => {
                pd_set_stat70bit(1, slot, (stat70 >> 5) & 0x1);
            }
            _ => {}
        }
        setup_transfer_data(0, port, slot);
        unsafe { sio2_transfer2(td as *mut c_void) };
        unsafe { (*td).out_size = 0 };
        read_sio2_out_buffer(0, port, slot);
        unsafe { (*td).out_size = (*pdata(port as usize, slot as usize)).out_size };
        if unsafe { *csb.add(4 + port as usize) } != 1 {
            unsafe { (*pdata(port as usize, slot as usize)).error = 0xA };
        }
        return 1;
    }
    0
}

fn pd_check_connection(port: u32, slot: u32) -> u32 {
    let mut ret = 0u32;
    unsafe { sio2_pad_transfer_init2() };
    let csb = change_slot_buffer_ptr();
    unsafe {
        *csb = slot as i32;
        *csb.add(1) = slot as i32;
        *csb.add(2) = -1;
        *csb.add(3) = -1;
    }
    unsafe { sio2_mtap_change_slot(csb) };
    let res = pd_get_stat70bit(0, slot);
    setup_read_data(0, slot, res);
    let res = pd_get_stat70bit(1, slot);
    setup_read_data(1, slot, res);
    if slot_check_connection(port, slot) == 1
        && unsafe { (*pdata(port as usize, slot as usize)).error } == 0
    {
        ret = 1;
    }
    unsafe {
        *csb = 0;
        *csb.add(1) = 0;
        *csb.add(2) = -1;
        *csb.add(3) = -1;
    }
    unsafe { sio2_mtap_change_slot(csb) };
    unsafe { sio2_transfer_reset2() };
    ret
}

fn pd_get_error(port: u32, slot: u32) -> i32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).error as i32 }
    } else {
        -1
    }
}

fn pd_set_ctrl1(port: u32, slot: u32, ctrl: u32) -> u32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).port_ctrl1 = ctrl };
        return 1;
    }
    0
}

fn pd_set_ctrl2(port: u32, slot: u32, ctrl: u32) -> u32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).port_ctrl2 = ctrl };
        return 1;
    }
    0
}

fn pd_set_in_size(port: u32, slot: u32, size: u32) -> u32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).in_size = size };
        return size;
    }
    0
}

fn pd_set_out_size(port: u32, slot: u32, size: u32) -> u32 {
    if port < 2 {
        unsafe { (*pdata(port as usize, slot as usize)).out_size = size };
        return size;
    }
    0
}

fn pd_set_in_buffer(port: u32, slot: u32, size_in: u32, buf: *const u8) -> u32 {
    if port < 2 {
        let rec = pdata(port as usize, slot as usize);
        let mut size = size_in;
        if size == 0 {
            size = unsafe { (*rec).in_size };
        }
        if size > 0 {
            for i in 0..size {
                unsafe { *(*rec).in_buffer.as_mut_ptr().add(i as usize) = *buf.add(i as usize) };
            }
        }
        return size;
    }
    0
}

fn pd_get_out_buffer(port: u32, slot: u32, size_in: u32, buf: *mut u8) -> u32 {
    if port < 2 {
        let rec = pdata(port as usize, slot as usize);
        let mut size = size_in;
        if size == 0 {
            size = unsafe { (*rec).out_size };
        }
        if size > 0 {
            for i in 0..size {
                unsafe { *buf.add(i as usize) = *(*rec).out_buffer.as_ptr().add(i as usize) };
            }
        }
        return size;
    }
    0
}


// ============================================================
// padCmds.c: transfer-synchronised pad commands. Every command
// programs the slot's padData record, signals the main thread
// (EF_PAD_TRANSFER_START), waits for the frame transfer to
// finish (EF_PAD_TRANSFER_DONE) and signals EF_TASK_DONE.
// ============================================================

fn shiftarray(buf: *mut u8) {
    let mut temp = [0u8; 32];
    for i in 0..32 {
        temp[i] = unsafe { *buf.add(i) };
    }
    unsafe { *buf = 0xFF };
    for i in 0..31 {
        unsafe { *buf.add(i + 1) = temp[i] };
    }
}

#[inline(never)]
fn cmd_setup(pstate: *mut PadState, id: u32) {
    let (port, slot, stat70, model) = unsafe {
        (
            (*pstate).port as u32,
            (*pstate).slot as u32,
            (*pstate).stat70bit,
            (*pstate).model,
        )
    };
    pd_set_ctrl1(port, slot, cmd_get_port_ctrl1(id as u8, stat70, model));
    pd_set_ctrl2(port, slot, cmd_get_port_ctrl2(id, stat70));
    pd_set_reg_data(port, slot, pd_get_reg_data(id));
    pd_set_in_size(port, slot, pd_get_in_size(id as u8));
    pd_set_out_size(port, slot, pd_get_out_size(id as u8));
}

/// Signal transfer start, wait for completion; true when the
/// transfer reported no error.
#[inline(never)]
fn cmd_xfer(pstate: *mut PadState) -> bool {
    let (ef, port, slot) = unsafe {
        (
            (*pstate).eventflag,
            (*pstate).port as u32,
            (*pstate).slot as u32,
        )
    };
    set_event(ef, EF_PAD_TRANSFER_START);
    wait_clear_event(ef, EF_PAD_TRANSFER_DONE);
    pd_get_error(port, slot) == 0
}

/// Common tail: fetch out buffer (with stat70 shift fix), then
/// signal task done. Returns whether the transfer succeeded.
#[inline(never)]
fn cmd_fetch_out(pstate: *mut PadState) -> bool {
    let ok = cmd_xfer(pstate);
    if ok {
        let (port, slot, stat70) = unsafe {
            (
                (*pstate).port as u32,
                (*pstate).slot as u32,
                (*pstate).stat70bit,
            )
        };
        pd_get_out_buffer(port, slot, 0, unsafe { (*pstate).outbuffer.as_mut_ptr() });
        if stat70 == 1 {
            shiftarray(unsafe { (*pstate).outbuffer.as_mut_ptr() });
        }
    }
    set_event(unsafe { (*pstate).eventflag }, EF_TASK_DONE);
    ok
}

fn cmd_push_in(pstate: *mut PadState) {
    let (port, slot) = unsafe { ((*pstate).port as u32, (*pstate).slot as u32) };
    pd_set_in_buffer(
        port,
        slot,
        0,
        unsafe { (*pstate).inbuffer.as_ptr() },
    );
}

#[allow(dead_code)]
#[inline(never)]
fn pad_is_supported(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, 0);
    cmd_set_read_data(0, unsafe { (*pstate).inbuffer.as_mut_ptr() });
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) {
        let x = unsafe { (*pstate).outbuffer[1] };
        if x != 0 && sio2cmd_check_id(x) == 1 {
            if x != 0 && sio2cmd_check_id(x) == 1 {
                unsafe { (*pstate).mode_cur_id = x };
                return 1;
            }
        }
    }
    0
}

fn vref_param(val: u32, pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        8,
    );
    unsafe {
        (*pstate).inbuffer[3] = val as u8;
        (*pstate).inbuffer[4] = *(*pstate).mode_param.as_ptr().add(val as usize);
    }
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate)
        && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG
    {
        return 1;
    }
    0
}

#[inline(never)]
fn read_data(pstate: *mut PadState) -> u32 {
    let mode_cur_id = unsafe { (*pstate).mode_cur_id };
    cmd_setup(pstate, mode_cur_id as u32);
    unsafe {
        for i in 0..32usize {
            *(*pstate).inbuffer.as_mut_ptr().add(i) = 0;
            *(*pstate).outbuffer.as_mut_ptr().add(i) = 0;
        }
    }
    cmd_set_read_data(
        mode_cur_id as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
    );
    let direct_size = unsafe { (*pstate).ee_act_direct_size };
    for i in 0..direct_size as u32 {
        let align = unsafe { *(*pstate).ee_act_align_data.as_ptr().add(i as usize) };
        let v = if align == 0xFF {
            align
        } else {
            unsafe { *(*pstate).ee_act_direct_data.as_ptr().add(i as usize) }
        };
        unsafe { *(*pstate).inbuffer.as_mut_ptr().add((i + 3) as usize) = v };
    }
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) {
        return 1;
    }
    0
}

fn enter_config_mode(val: u8, pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, val as u32);
    cmd_buf_dispatch(val as u32, unsafe { (*pstate).inbuffer.as_mut_ptr() }, 0);
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) {
        return 1;
    }
    0
}

fn query_model(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        2,
    );
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        unsafe {
            (*pstate).num_actuators = (*pstate).outbuffer[6];
            (*pstate).model = (*pstate).outbuffer[3];
            (*pstate).num_modes = (*pstate).outbuffer[4];
            (*pstate).mode_cur_offs = (*pstate).outbuffer[5];
            (*pstate).num_act_comb = (*pstate).outbuffer[7];
            if (*pstate).num_actuators > 4 {
                (*pstate).num_actuators = 4;
            }
            if (*pstate).num_act_comb > 4 {
                (*pstate).num_act_comb = 4;
            }
            if (*pstate).num_modes > 4 {
                (*pstate).num_modes = 4;
            }
        }
        return 1;
    }
    0
}

fn set_main_mode_cmd(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        9,
    );
    unsafe {
        (*pstate).inbuffer[3] = (*pstate).mode;
        (*pstate).inbuffer[4] = (*pstate).lock;
    }
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        return 1;
    }
    0
}

fn query_act(actuator: u32, pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        3,
    );
    unsafe { (*pstate).inbuffer[3] = actuator as u8 };
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        let base = unsafe { (*pstate).act_data.as_mut_ptr().add((actuator * 4) as usize) };
        unsafe {
            *base = (*pstate).outbuffer[5];
            *base.add(1) = (*pstate).outbuffer[6];
            *base.add(2) = (*pstate).outbuffer[7];
            *base.add(3) = (*pstate).outbuffer[8];
        }
        return 1;
    }
    0
}

fn query_comb(val: u32, pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        4,
    );
    unsafe { (*pstate).inbuffer[3] = val as u8 };
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        let base = unsafe { (*pstate).comb_data.as_mut_ptr().add((val * 4) as usize) };
        unsafe {
            *base = (*pstate).outbuffer[5];
            *base.add(1) = (*pstate).outbuffer[6];
            *base.add(2) = (*pstate).outbuffer[7];
            *base.add(3) = (*pstate).outbuffer[8];
        }
        return 1;
    }
    0
}

fn query_mode(val: u32, pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        5,
    );
    unsafe { (*pstate).inbuffer[3] = val as u8 };
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        let v = ((unsafe { (*pstate).outbuffer[5] } as u16) << 8)
            | unsafe { (*pstate).outbuffer[6] } as u16;
        let base = unsafe { (*pstate).mode_table.as_mut_ptr() as *mut u16 };
        unsafe { *base.add(val as usize) = v };
        return 1;
    }
    0
}

fn exit_config_mode(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        1,
    );
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) {
        return 1;
    }
    0
}

fn set_act_align_cmd(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        10,
    );
    for i in 0..6 {
        unsafe {
            let v = *(*pstate).ee_act_align_data.as_ptr().add(i);
            *(*pstate).inbuffer.as_mut_ptr().add(3 + i) = v;
        }
    }
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        return 1;
    }
    0
}

fn query_button_mask(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        6,
    );
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) {
        unsafe {
            if (*pstate).outbuffer[8] == 0x5A {
                (*pstate).button_mask[0] = (*pstate).outbuffer[3];
                (*pstate).button_mask[1] = (*pstate).outbuffer[4];
                (*pstate).button_mask[2] = (*pstate).outbuffer[5];
                (*pstate).button_mask[3] = (*pstate).outbuffer[6];
            } else {
                (*pstate).button_mask = [0; 4];
            }
        }
        return 1;
    }
    0
}

fn set_button_info_cmd(pstate: *mut PadState) -> u32 {
    cmd_setup(pstate, PAD_ID_CONFIG as u32);
    cmd_buf_dispatch(
        PAD_ID_CONFIG as u32,
        unsafe { (*pstate).inbuffer.as_mut_ptr() },
        7,
    );
    for i in 0..4 {
        unsafe {
            let v = (*pstate).button_info[i];
            *(*pstate).inbuffer.as_mut_ptr().add(3 + i) = v;
        }
    }
    cmd_push_in(pstate);
    if cmd_fetch_out(pstate) && unsafe { (*pstate).outbuffer[1] } == PAD_ID_CONFIG {
        return 1;
    }
    0
}


// ============================================================
// padInit.c: vblank-driven main/transfer threads + EE DMA.
// ============================================================

/// `padSetupEEButtonData` (exported): pack buttonStatus into
/// the EE frame data area.
#[inline(never)]
#[no_mangle]
pub extern "C" fn padSetupEEButtonData(
    port: u32,
    slot: u32,
    pstate: *mut PadState,
) -> u32 {
    let use_new = unsafe { *pad_ee_addr_ptr() } != 0;
    let data: *mut u8 = if use_new {
        unsafe { (*pstate).ee_pdata.data.as_mut_ptr() }
    } else {
        unsafe { (*pstate).ee_old_pdata.data.as_mut_ptr() }
    };
    let _ = (port, slot);
    if unsafe { (*pstate).button_data_ready } == 1 {
        unsafe {
            *data = 0;
            *data.add(1) = (*pstate).mode_cur_id;
            *data.add(31) = *(*pstate).button_status.as_ptr().add(2);
            for i in 2..31 {
                *data.add(i) = *(*pstate).button_status.as_ptr().add(i + 1);
            }
            if (*pstate).mode_cur_id == 0x12 {
                *data.add(2) = 0xFF;
                *data.add(3) = 0xFF;
                *data.add(4) = 0;
                *data.add(5) = 0;
            }
            if (*pstate).mode_cur_id == 0x79 {
                let value: u32 = !(((*data.add(2) as u32) << 8) | (*data.add(3) as u32));
                let bits: [(u32, usize); 12] = [
                    (0x2000, 8),
                    (0x8000, 9),
                    (0x1000, 10),
                    (0x4000, 11),
                    (0x0010, 12),
                    (0x0020, 13),
                    (0x0040, 14),
                    (0x0080, 15),
                    (0x0004, 16),
                    (0x0008, 17),
                    (0x0001, 18),
                    (0x0002, 19),
                ];
                for (bit, idx) in bits {
                    if value & bit != 0 {
                        if *data.add(idx) == 0 {
                            *data.add(idx) = 1;
                        }
                    } else {
                        *data.add(idx) = 0;
                    }
                }
            }
        }
        return 32;
    }
    unsafe {
        *data = 0xFF;
        for i in 1..32 {
            *data.add(i) = 0;
        }
    }
    0
}

#[inline(never)]
fn dma_send_ee() {
    let dma_stat = unsafe { sceSifDmaStat(*sifdma_id_ptr()) };
    if dma_stat >= 0 {
        return;
    }
    let mut sifdma_count = 0usize;
    let sb = sif_buffer_ptr();
    unsafe {
        *sb = (*sb).wrapping_add(1);
        let ppd = pad_portdata_ptr();
        *sb.add(1) = *ppd;
        *sb.add(2) = *ppd.add(1);
    }
    let pad_ee_addr = unsafe { *pad_ee_addr_ptr() };
    let tds = sifdma_td_ptr();
    if pad_ee_addr != 0 {
        let dest = if unsafe { *sb } % 2 == 0 {
            pad_ee_addr + 128
        } else {
            pad_ee_addr
        };
        unsafe {
            (*tds.add(sifdma_count)).dest = dest as *mut u8;
            (*tds.add(sifdma_count)).src = sb as *mut u8;
            (*tds.add(sifdma_count)).size = 128;
            (*tds.add(sifdma_count)).attr = 0;
        }
        sifdma_count += 1;
    }
    let open = open_slots_ptr();
    for port in 0..2usize {
        for slot in 0..4usize {
            if (unsafe { *open.add(port) } >> slot) & 1 != 0 {
                let p = pstate(port, slot);
                unsafe {
                    (*p).ee_pdata.frame = (*p).frame;
                    (*p).ee_pdata.find_pad_retries = (*p).find_pad_retries;
                    (*p).ee_pdata.mode_config = (*p).mode_config;
                    (*p).ee_pdata.mode_cur_id = (*p).mode_cur_id;
                    (*p).ee_pdata.model = (*p).model;
                    (*p).ee_pdata.button_data_ready = (*p).button_data_ready as u8;
                    (*p).ee_pdata.nr_of_modes = (*p).num_modes;
                    (*p).ee_pdata.mode_cur_offs = (*p).mode_cur_offs;
                    (*p).ee_pdata.nr_of_actuators = (*p).num_actuators;
                    (*p).ee_pdata.num_act_comb = (*p).num_act_comb;
                    (*p).ee_pdata.val_c6 = (*p).val_c6 as u8;
                    (*p).ee_pdata.mode = (*p).mode;
                    (*p).ee_pdata.lock = (*p).lock;
                    (*p).ee_pdata.act_dir_size = (*p).ee_act_direct_size as u8;
                    (*p).ee_pdata.state = (*p).state as u8;
                    (*p).ee_pdata.req_state = (*p).req_state as u8;
                    (*p).ee_pdata.current_task = (*p).current_task as u8;
                    (*p).ee_old_pdata.frame = (*p).frame;
                    (*p).ee_old_pdata.model = (*p).model;
                    (*p).ee_old_pdata.state = (*p).state as u8;
                    if (*p).state == PAD_STATE_ERROR && (*p).find_pad_retries != 0 {
                        (*p).ee_old_pdata.state = PAD_STATE_FINDPAD as u8;
                    }
                    (*p).ee_old_pdata.req_state = (*p).req_state as u8;
                    (*p).frame += 1;
                    (*p).ee_pdata.run_task = (*p).run_task as u8;
                    core::ptr::copy_nonoverlapping(
                        (*p).ee_act_direct_data.as_ptr() as *const u32,
                        (*p).ee_pdata.act_dir_data.as_mut_ptr(),
                        2,
                    );
                    core::ptr::copy_nonoverlapping(
                        (*p).ee_act_align_data.as_ptr() as *const u32,
                        (*p).ee_pdata.act_align_data.as_mut_ptr(),
                        2,
                    );
                    core::ptr::copy_nonoverlapping(
                        (*p).act_data.as_ptr() as *const u32,
                        (*p).ee_pdata.act_data.as_mut_ptr(),
                        4,
                    );
                    core::ptr::copy_nonoverlapping(
                        (*p).comb_data.as_ptr() as *const u32,
                        (*p).ee_pdata.comb_data.as_mut_ptr(),
                        4,
                    );
                    core::ptr::copy_nonoverlapping(
                        (*p).mode_table.as_ptr() as *const u32,
                        (*p).ee_pdata.mode_table.as_mut_ptr(),
                        2,
                    );
                    (*p).ee_pdata.stat70bit = (*p).stat70bit as u8;
                    let len = if (*p).button_data_ready == 1 {
                        padSetupEEButtonData(port as u32, slot as u32, p)
                    } else {
                        0
                    };
                    if pad_ee_addr != 0 {
                        (*p).ee_pdata.length = len;
                    } else {
                        (*p).ee_old_pdata.length = len;
                    }
                    let dest = if (*p).frame & 1 == 0 {
                        (*p).padarea_ee_addr
                    } else if pad_ee_addr != 0 {
                        (*p).padarea_ee_addr + 128
                    } else {
                        (*p).padarea_ee_addr + 64
                    };
                    (*tds.add(sifdma_count)).dest = dest as *mut u8;
                    (*tds.add(sifdma_count)).src = if pad_ee_addr != 0 {
                        core::ptr::addr_of_mut!((*p).ee_pdata) as *mut u8
                    } else {
                        core::ptr::addr_of_mut!((*p).ee_old_pdata) as *mut u8
                    };
                    (*tds.add(sifdma_count)).size = if pad_ee_addr != 0 { 128 } else { 64 };
                    (*tds.add(sifdma_count)).attr = 0;
                }
                sifdma_count += 1;
            }
        }
    }
    if sifdma_count != 0 {
        let mut intr_state = 0i32;
        unsafe { imp::CpuSuspendIntr(&mut intr_state) };
        let id = unsafe { sceSifSetDma(tds, sifdma_count as i32) };
        unsafe { imp::CpuResumeIntr(intr_state) };
        unsafe { *sifdma_id_ptr() = id };
    }
}

#[inline(never)]
fn get_threads_status(state: *mut PadState) -> u32 {
    let mut count = 0u32;
    let tids = [
        unsafe { (*state).updatepad_tid },
        unsafe { (*state).querypad_tid },
        unsafe { (*state).setmainmode_tid },
        unsafe { (*state).setactalign_tid },
        unsafe { (*state).setbuttoninfo_tid },
        unsafe { (*state).setvrefparam_tid },
    ];
    let mut info: IopThreadInfo = unsafe { core::mem::zeroed() };
    for tid in tids {
        if prussia_iop_kernel::thread::refer_status(tid, &mut info).is_ok()
            && info.status & prussia_iop_kernel::thread::THS_DORMANT == 0
        {
            count += 1;
        }
    }
    if count == 0 {
        1
    } else {
        0
    }
}

#[inline(never)]
fn delete_threads(state: *mut PadState) {
    let tids = [
        unsafe { (*state).updatepad_tid },
        unsafe { (*state).querypad_tid },
        unsafe { (*state).setmainmode_tid },
        unsafe { (*state).setactalign_tid },
        unsafe { (*state).setbuttoninfo_tid },
        unsafe { (*state).setvrefparam_tid },
    ];
    for tid in tids {
        delete_thread(tid);
    }
}

extern "C" fn transfer_thread(_arg: *mut c_void) {
    loop {
        let ef = unsafe { (*vblank_data_ptr()).eventflag };
        wait_clear_event(ef, EF_VB_TRANSFER);
        pd_transfer();
        set_event(ef, EF_VB_TRANSFER_DONE);
    }
}

extern "C" fn main_thread(_arg: *mut c_void) {
    loop {
        unsafe { *main_thread_count_ptr() += 1 };
        if unsafe { *main_thread_count_ptr() } % 30 == 0 {
            unsafe { sio2_mtap_update_slots() };
        }
        let open = open_slots_ptr();
        for port in 0..2u32 {
            for slot in 0..4u32 {
                if (unsafe { *open.add(port as usize) } >> slot) & 1 == 1 {
                    pd_set_active(port, slot, 0);
                    let st = pstate(port as usize, slot as usize);
                    let bit = pd_get_stat70bit(port, slot);
                    unsafe { (*st).stat70bit = bit };
                    let run_task = unsafe { (*st).run_task };
                    if run_task != TASK_NONE {
                        if run_task == TASK_PORT_CLOSE {
                            unsafe {
                                (*st).current_task = run_task;
                                (*st).run_task = TASK_NONE;
                                (*st).req_state = PAD_RSTAT_BUSY;
                            }
                            set_event(unsafe { (*st).eventflag }, EF_EXIT_THREAD);
                        } else if unsafe { (*st).current_task } == TASK_UPDATE_PAD {
                            let tid = (unsafe { (*st).task_tid }) as i32;
                            start_thread(tid);
                            unsafe {
                                (*st).current_task = run_task;
                                (*st).run_task = TASK_NONE;
                                (*st).req_state = PAD_RSTAT_BUSY;
                            }
                        } else {
                            unsafe {
                                (*st).run_task = TASK_NONE;
                                (*st).req_state = PAD_RSTAT_FAILED;
                            }
                        }
                    }
                }
                let st = pstate(port as usize, slot as usize);
                let ef = unsafe { (*st).eventflag };
                match unsafe { (*st).current_task } {
                    TASK_UPDATE_PAD => {
                        set_event(ef, EF_UPDATE_PAD);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    TASK_QUERY_PAD => {
                        unsafe { (*st).button_data_ready = 0 };
                        set_event(ef, EF_QUERY_PAD);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    TASK_PORT_CLOSE => {
                        if get_threads_status(st) == 1 {
                            unsafe {
                                (*st).current_task = TASK_NONE;
                                (*st).req_state = PAD_RSTAT_COMPLETE;
                            }
                            unsafe { *open.add(port as usize) ^= 1 << slot };
                            delete_threads(st);
                            set_event(ef, EF_PORT_CLOSE);
                        }
                    }
                    TASK_SET_MAIN_MODE => {
                        unsafe { (*st).button_data_ready = 0 };
                        set_event(ef, EF_SET_MAIN_MODE);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    TASK_SET_ACT_ALIGN => {
                        unsafe { (*st).button_data_ready = 0 };
                        set_event(ef, EF_SET_ACT_ALIGN);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    TASK_SET_BUTTON_INFO => {
                        unsafe { (*st).button_data_ready = 0 };
                        set_event(ef, EF_SET_SET_BUTTON_INFO);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    TASK_SET_VREF_PARAM => {
                        unsafe { (*st).button_data_ready = 0 };
                        set_event(ef, EF_SET_VREF_PARAM);
                        wait_event(ef, EF_PAD_TRANSFER_START, WEF_CLEAR);
                        pd_set_active(port, slot, 1);
                    }
                    _ => {}
                }
            }
        }
        let vd = vblank_data_ptr();
        unsafe { (*vd).stop_transfer = 0 };
        wait_clear_event(unsafe { (*vd).eventflag }, EF_VB_TRANSFER_DONE);
        let open = open_slots_ptr();
        if unsafe { *open } != 0 || unsafe { *open.add(1) } != 0 {
            for port in 0..2u32 {
                for slot in 0..4u32 {
                    if pd_is_active(port, slot) == 1 {
                        let ef = unsafe { (*pstate(port as usize, slot as usize)).eventflag };
                        set_event(ef, EF_PAD_TRANSFER_DONE);
                        wait_event(ef, EF_TASK_DONE, WEF_CLEAR);
                    }
                }
            }
        }
        dma_send_ee();
        unsafe { *main_thread_count2_ptr() += 1 };
        if unsafe { *main_thread_count2_ptr() } >= 8
            && unsafe { *main_thread_count_ptr() } % 30 != 0
        {
            let (cport, cslot) = unsafe { (*pad_port_ptr(), *pad_slot_ptr()) };
            let ppd = pad_portdata_ptr();
            if pd_is_active(cport as u32, cslot as u32) == 1 {
                if unsafe { (*pstate(cport as usize, cslot as usize)).state }
                    == PAD_STATE_DISCONN
                {
                    unsafe { *ppd.add(cport as usize) &= !(1 << cslot) };
                } else {
                    unsafe { *ppd.add(cport as usize) |= 1 << cslot };
                }
            } else if pd_check_connection(cport as u32, cslot as u32) == 1 {
                unsafe { *ppd.add(cport as usize) |= 1 << cslot };
            } else {
                unsafe { *ppd.add(cport as usize) &= !(1 << cslot) };
            }
            let mut nslot = cslot + 1;
            let mut nport = cport;
            if nslot >= 4 {
                nslot = 0;
                nport += 1;
                if nport >= 2 {
                    nport = 0;
                }
            }
            unsafe {
                *pad_slot_ptr() = nslot;
                *pad_port_ptr() = nport;
                *main_thread_count2_ptr() = 0;
            }
        }
    }
}

#[inline(never)]
fn vb_refer_thread_status(vd: *mut VblankData) -> i32 {
    let mut ret = 0i32;
    let mut info: IopThreadInfo = unsafe { core::mem::zeroed() };
    let tids = [unsafe { (*vd).tid_1 }, unsafe { (*vd).tid_2 }];
    for tid in tids {
        if prussia_iop_kernel::thread::i_refer_status(tid, &mut info).is_ok()
            && info.status & prussia_iop_kernel::thread::THS_DORMANT == 0
        {
            ret += 1;
        }
    }
    ret
}

extern "C" fn vblank_start(arg: *mut c_void) -> i32 {
    let vd = arg as *mut VblankData;
    unsafe { *vblank_end_ptr() = 0 };
    unsafe { *vblank_start_count_ptr() += 1 };
    unsafe { *frame_count_ptr() += 1 };
    if unsafe { (*vd).init } == 1 && unsafe { (*vd).stop_transfer } == 0 {
        unsafe { (*vd).stop_transfer = 1 };
        let _ = unsafe { imp::iSetEventFlag((*vd).eventflag, EF_VB_TRANSFER) };
    }
    if unsafe { (*vd).pad_end } == 1 && vb_refer_thread_status(vd) == 0 {
        let _ = unsafe { imp::iSetEventFlag((*vd).eventflag, EF_VB_WAIT_THREAD_EXIT) };
    }
    1
}

extern "C" fn vblank_end_handler(_arg: *mut c_void) -> i32 {
    unsafe { *vblank_end_ptr() = 1 };
    1
}

/// `padInit` (exported).
#[no_mangle]
pub extern "C" fn padInit(ee_addr: *mut c_void) -> i32 {
    if padman_init_get() {
        padEnd();
    }
    let vd = vblank_data_ptr();
    unsafe {
        (*vd).pad_end = 0;
        (*vd).init = 0;
        (*vd).stop_transfer = 1;
        *pad_ee_addr_ptr() = ee_addr as u32;
        *pad_port_ptr() = 0;
        *pad_slot_ptr() = 0;
        *main_thread_count2_ptr() = 0;
        let ppd = pad_portdata_ptr();
        *ppd = 0;
        *ppd.add(1) = 0;
        *sif_buffer_ptr() = 0;
    }
    sio2cmd_reset();
    init_findpads();
    init_mouse();
    init_negicon();
    init_konami_gun();
    init_digital();
    init_joystick();
    init_namco_gun();
    init_analog();
    init_jogcon();
    init_config();
    pd_reset();
    let open = open_slots_ptr();
    unsafe {
        *open = 0;
        *open.add(1) = 0;
    }
    let ef = create_event();
    unsafe { (*vd).eventflag = ef };
    if ef == 0 {
        return 0;
    }
    let hi = unsafe { *thpri_hi_ptr() };
    let lo = unsafe { *thpri_lo_ptr() };
    let tid2 = create_thread(transfer_thread, 0, 0x800, hi);
    unsafe { (*vd).tid_2 = tid2 };
    if tid2 == 0 {
        return 0;
    }
    start_thread(tid2);
    let tid1 = create_thread(main_thread, 0, 0x1000, lo);
    unsafe { (*vd).tid_1 = tid1 };
    if tid1 == 0 {
        return 0;
    }
    start_thread(tid1);
    let mut intr_state = 0i32;
    unsafe { imp::CpuSuspendIntr(&mut intr_state) };
    let _ = vblank_register(VB_PHASE_START, 16, vblank_start, vd as *mut c_void);
    let _ = vblank_register(VB_PHASE_END, 16, vblank_end_handler, vd as *mut c_void);
    unsafe { imp::CpuResumeIntr(intr_state) };
    unsafe { (*vd).init = 1 };
    padman_init_set(true);
    1
}


// ============================================================
// padPortOpen.c: per-slot task threads + padPortOpen.
// Task threads recover their padState from their creation
// option via ReferThreadStatus(TH_SELF), as upstream.
// ============================================================

macro_rules! retry_step {
    ($ef:expr, $bits:expr, $call:expr) => {{
        let mut i = 0u32;
        let mut res = 0u32;
        while res != 1 {
            wait_clear_event($ef, $bits);
            res = $call;
            if res != 1 && i >= 10 {
                break;
            }
            i += 1;
        }
        res
    }};
}

extern "C" fn update_pad_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let mut res: u32 = 0;
    loop {
        let ef = unsafe { (*pstate).eventflag };
        wait_clear_event(ef, EF_UPDATE_PAD);
        if read_data(pstate) == 1 {
            res = 0;
            let bad = unsafe {
                (*pstate).outbuffer[2] != 0x5a
                    || (*pstate).outbuffer[1] != (*pstate).mode_cur_id
                    || (*pstate).outbuffer[1] == 0xf3
            };
            if bad {
                unsafe {
                    (*pstate).button_data_ready = 0;
                    (*pstate).state = PAD_STATE_EXECCMD;
                    (*pstate).current_task = TASK_QUERY_PAD;
                }
                let q = unsafe { (*pstate).querypad_tid };
                start_thread(q);
            } else {
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        (*pstate).outbuffer.as_ptr(),
                        (*pstate).button_status.as_mut_ptr(),
                        32,
                    );
                    (*pstate).button_data_ready = 1;
                    (*pstate).state = if (*pstate).mode_config == MODE_CONFIG_QUERY_PAD {
                        PAD_STATE_FINDCTP1
                    } else {
                        PAD_STATE_STABLE
                    };
                    if (*pstate).req_state == PAD_RSTAT_BUSY
                        && (*pstate).run_task == TASK_NONE
                    {
                        (*pstate).req_state = PAD_RSTAT_COMPLETE;
                    }
                }
            }
        } else {
            unsafe {
                (*pstate).button_data_ready = 0;
                (*pstate).state = PAD_STATE_ERROR;
                (*pstate).find_pad_retries += 1;
            }
            let (port, slot) = unsafe { ((*pstate).port as u32, (*pstate).slot as u32) };
            res += pd_get_error(port, slot) as u32;
            if res >= 10 {
                unsafe { (*pstate).current_task = TASK_QUERY_PAD };
                let q = unsafe { (*pstate).querypad_tid };
                start_thread(q);
            }
        }
    }
}

extern "C" fn query_pad_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let ef = unsafe { (*pstate).eventflag };
    let mut mode_cur_id_local: u32 = 0xFF;
    unsafe {
        (*pstate).mode_config = 0;
        (*pstate).mode_cur_id = 0;
        (*pstate).model = 0;
        (*pstate).num_modes = 0;
        (*pstate).num_actuators = 0;
        (*pstate).num_act_comb = 0;
        for i in 0..4 {
            (*pstate).button_info[i] = 0;
            (*pstate).button_mask[i] = 0;
        }
        (*pstate).button_data_ready = 0;
        (*pstate).ee_act_direct_size = 0;
        (*pstate).find_pad_retries = 0;
    }
    let mut res: u32;
    loop {
        wait_clear_event(ef, EF_QUERY_PAD);
        res = pad_is_supported(pstate);
        if res == 1 {
            if unsafe { (*pstate).mode_cur_id } != 0xFF {
                mode_cur_id_local = unsafe { (*pstate).mode_cur_id } as u32;
                unsafe {
                    (*pstate).mode_cur_id = 0;
                    (*pstate).state = PAD_STATE_EXECCMD;
                }
            } else {
                unsafe {
                    (*pstate).state = PAD_STATE_DISCONN;
                    (*pstate).disconnected = 1;
                }
            }
        } else {
            unsafe {
                (*pstate).state = PAD_STATE_DISCONN;
                (*pstate).disconnected = 1;
            }
        }
        if !(res != 1 || unsafe { (*pstate).mode_cur_id } == 0xFF) {
            break;
        }
    }
    if unsafe { (*pstate).disconnected } != 0 {
        for i in 0..6 {
            unsafe { *(*pstate).ee_act_align_data.as_mut_ptr().add(i) = 0xFF };
        }
    }
    // EnterConfigMode: bounded 10 tries.
    res = 0;
    let mut i = 0u32;
    while i < 10 && res != 1 {
        wait_clear_event(ef, EF_QUERY_PAD);
        res = enter_config_mode(mode_cur_id_local as u8, pstate);
        if res == 1 {
            unsafe { (*pstate).mode_config = MODE_CONFIG_READY };
        }
        i += 1;
    }
    if res != 1 {
        unsafe {
            (*pstate).mode_config = MODE_CONFIG_QUERY_PAD;
            (*pstate).mode_cur_id = mode_cur_id_local as u8;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    if retry_step!(ef, EF_QUERY_PAD, query_model(pstate)) != 1 {
        unsafe {
            (*pstate).mode_cur_id = 0;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    if unsafe { (*pstate).disconnected } == 1 && unsafe { (*pstate).mode_cur_offs } != 0 {
        unsafe {
            (*pstate).mode = 0;
            (*pstate).lock = 0;
        }
        if retry_step!(ef, EF_QUERY_PAD, set_main_mode_cmd(pstate)) == 1 {
            unsafe {
                (*pstate).mode_cur_id = 0;
                (*pstate).current_task = TASK_UPDATE_PAD;
                (*pstate).disconnected = 0;
            }
            prussia_iop_kernel::thread::exit_thread();
        }
        unsafe {
            (*pstate).req_state = PAD_RSTAT_FAILED;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    let num_act = unsafe { (*pstate).num_actuators };
    for count in 0..num_act {
        if retry_step!(ef, EF_QUERY_PAD, query_act(count as u32, pstate)) != 1 {
            unsafe {
                (*pstate).mode_cur_id = 0;
                (*pstate).current_task = TASK_UPDATE_PAD;
            }
            prussia_iop_kernel::thread::exit_thread();
        }
    }
    let num_comb = unsafe { (*pstate).num_act_comb };
    for count in 0..num_comb {
        if retry_step!(ef, EF_QUERY_PAD, query_comb(count as u32, pstate)) != 1 {
            unsafe {
                (*pstate).mode_cur_id = 0;
                (*pstate).current_task = TASK_UPDATE_PAD;
            }
            prussia_iop_kernel::thread::exit_thread();
        }
    }
    let num_modes = unsafe { (*pstate).num_modes };
    for count in 0..num_modes {
        if retry_step!(ef, EF_QUERY_PAD, query_mode(count as u32, pstate)) != 1 {
            unsafe {
                (*pstate).mode_cur_id = 0;
                (*pstate).current_task = TASK_UPDATE_PAD;
            }
            prussia_iop_kernel::thread::exit_thread();
        }
    }
    if retry_step!(ef, EF_QUERY_PAD, set_act_align_cmd(pstate)) != 1 {
        unsafe {
            (*pstate).req_state = PAD_RSTAT_FAILED;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    if unsafe { (*pstate).mode_config } == MODE_CONFIG_READY
        && unsafe { (*pstate).model } & 0x02 == 0x02
    {
        if retry_step!(ef, EF_QUERY_PAD, query_button_mask(pstate)) != 1 {
            unsafe {
                (*pstate).mode_cur_id = 0;
                (*pstate).current_task = TASK_UPDATE_PAD;
            }
            prussia_iop_kernel::thread::exit_thread();
        }
    }
    if retry_step!(ef, EF_QUERY_PAD, exit_config_mode(pstate)) != 1 {
        unsafe {
            (*pstate).mode_cur_id = 0;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    if retry_step!(ef, EF_QUERY_PAD, pad_is_supported(pstate)) != 1 {
        unsafe {
            (*pstate).mode_cur_id = 0;
            (*pstate).current_task = TASK_UPDATE_PAD;
        }
        prussia_iop_kernel::thread::exit_thread();
    }
    mode_cur_id_local = unsafe { (*pstate).mode_cur_id } as u32;
    unsafe {
        (*pstate).state = PAD_STATE_EXECCMD;
        (*pstate).mode_cur_id = 0;
        (*pstate).current_task = TASK_UPDATE_PAD;
        (*pstate).disconnected = 0;
        (*pstate).mode_cur_id = mode_cur_id_local as u8;
    }
    prussia_iop_kernel::thread::exit_thread();
}

fn task_enter(pstate: *mut PadState, ef: i32, bit: u32) -> bool {
    let mid = unsafe { (*pstate).mode_cur_id };
    retry_step!(ef, bit, enter_config_mode(mid, pstate)) == 1
}

fn task_fail(pstate: *mut PadState) -> ! {
    unsafe {
        (*pstate).req_state = PAD_RSTAT_FAILED;
        (*pstate).current_task = TASK_UPDATE_PAD;
    }
    prussia_iop_kernel::thread::exit_thread();
}

extern "C" fn set_main_mode_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let ef = unsafe { (*pstate).eventflag };
    unsafe {
        (*pstate).button_data_ready = 0;
        (*pstate).state = PAD_STATE_EXECCMD;
    }
    if !task_enter(pstate, ef, EF_SET_MAIN_MODE) {
        task_fail(pstate);
    }
    if retry_step!(ef, EF_SET_MAIN_MODE, set_main_mode_cmd(pstate)) != 1 {
        task_fail(pstate);
    }
    if retry_step!(ef, EF_SET_MAIN_MODE, exit_config_mode(pstate)) != 1 {
        task_fail(pstate);
    }
    unsafe { (*pstate).current_task = TASK_UPDATE_PAD };
    prussia_iop_kernel::thread::exit_thread();
}

extern "C" fn set_act_align_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let ef = unsafe { (*pstate).eventflag };
    unsafe {
        (*pstate).button_data_ready = 0;
        (*pstate).state = PAD_STATE_EXECCMD;
    }
    if !task_enter(pstate, ef, EF_SET_ACT_ALIGN) {
        task_fail(pstate);
    }
    if retry_step!(ef, EF_SET_ACT_ALIGN, set_act_align_cmd(pstate)) != 1 {
        task_fail(pstate);
    }
    if retry_step!(ef, EF_SET_ACT_ALIGN, exit_config_mode(pstate)) != 1 {
        task_fail(pstate);
    }
    unsafe { (*pstate).current_task = TASK_UPDATE_PAD };
    prussia_iop_kernel::thread::exit_thread();
}

extern "C" fn set_button_info_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let ef = unsafe { (*pstate).eventflag };
    unsafe {
        (*pstate).button_data_ready = 0;
        (*pstate).state = PAD_STATE_EXECCMD;
    }
    if !task_enter(pstate, ef, EF_SET_SET_BUTTON_INFO) {
        task_fail(pstate);
    }
    if retry_step!(ef, EF_SET_SET_BUTTON_INFO, set_button_info_cmd(pstate)) != 1 {
        task_fail(pstate);
    }
    for val in 0..12u32 {
        if retry_step!(ef, EF_SET_SET_BUTTON_INFO, vref_param(val, pstate)) != 1 {
            task_fail(pstate);
        }
    }
    if retry_step!(ef, EF_SET_SET_BUTTON_INFO, exit_config_mode(pstate)) != 1 {
        task_fail(pstate);
    }
    unsafe {
        (*pstate).val_c6 = 1;
        (*pstate).current_task = TASK_UPDATE_PAD;
    }
    prussia_iop_kernel::thread::exit_thread();
}

extern "C" fn set_vref_param_thread(_arg: *mut c_void) {
    let pstate = thread_pstate();
    let ef = unsafe { (*pstate).eventflag };
    unsafe {
        (*pstate).button_data_ready = 0;
        (*pstate).state = PAD_STATE_EXECCMD;
    }
    if !task_enter(pstate, ef, EF_SET_VREF_PARAM) {
        task_fail(pstate);
    }
    for val in 0..12u32 {
        if retry_step!(ef, EF_SET_VREF_PARAM, vref_param(val, pstate)) != 1 {
            task_fail(pstate);
        }
    }
    if retry_step!(ef, EF_SET_VREF_PARAM, exit_config_mode(pstate)) != 1 {
        task_fail(pstate);
    }
    unsafe { (*pstate).current_task = TASK_UPDATE_PAD };
    prussia_iop_kernel::thread::exit_thread();
}

/// `padPortOpen` (exported).
#[no_mangle]
pub extern "C" fn padPortOpen(
    port: i32,
    slot: i32,
    pad_area_ee_addr: i32,
    _buf: *mut u32,
) -> i32 {
    if port >= 2 {
        return 0;
    }
    if slot >= 4 {
        return 0;
    }
    if !padman_init_get() {
        padInit(core::ptr::null_mut());
    }
    let open = open_slots_ptr();
    if (unsafe { *open.add(port as usize) } >> slot) & 0x1 != 0 {
        padPortClose(port, slot, 1);
    }
    let st = pstate(port as usize, slot as usize);
    let opt = st as u32;
    unsafe {
        (*st).port = port as u16;
        (*st).slot = slot as u16;
        *open.add(port as usize) |= 1 << slot;
        (*st).state = PAD_STATE_EXECCMD;
        (*st).mode_cur_id = 0;
        (*st).req_state = PAD_RSTAT_COMPLETE;
        (*st).frame = 0;
        (*st).padarea_ee_addr = pad_area_ee_addr as u32;
        (*st).button_data_ready = 0;
        (*st).ee_act_direct_size = 0;
        (*st).val_c6 = 0;
        (*st).current_task = TASK_NONE;
        (*st).run_task = TASK_NONE;
        (*st).val_184 = 0;
        (*st).disconnected = 1;
        (*st).stat70bit = 0;
    }
    let ef = create_event();
    unsafe { (*st).eventflag = ef };
    if ef == 0 {
        return 0;
    }
    let lo = unsafe { *thpri_lo_ptr() };
    let tid = create_thread(update_pad_thread, opt, 0x600, lo);
    unsafe { (*st).updatepad_tid = tid };
    if tid == 0 {
        return 0;
    }
    let tid = create_thread(query_pad_thread, opt, 0x600, lo);
    unsafe { (*st).querypad_tid = tid };
    if tid == 0 {
        return 0;
    }
    let tid = create_thread(set_main_mode_thread, opt, 0x400, lo);
    unsafe { (*st).setmainmode_tid = tid };
    if tid == 0 {
        return 0;
    }
    let tid = create_thread(set_act_align_thread, opt, 0x400, lo);
    unsafe { (*st).setactalign_tid = tid };
    if tid == 0 {
        return 0;
    }
    let tid = create_thread(set_button_info_thread, opt, 0x400, lo);
    unsafe { (*st).setbuttoninfo_tid = tid };
    if tid == 0 {
        return 0;
    }
    let tid = create_thread(set_vref_param_thread, opt, 0x400, lo);
    unsafe { (*st).setvrefparam_tid = tid };
    if tid == 0 {
        return 0;
    }
    if unsafe { (*st).current_task } < TASK_QUERY_PAD {
        start_thread(unsafe { (*st).updatepad_tid });
        unsafe { (*st).current_task = TASK_UPDATE_PAD };
    } else {
        return 0;
    }
    1
}


// ============================================================
// padMiscFuncs.c: end/close + the public pad* API.
// ============================================================

fn valid_ps(port: u32, slot: u32) -> bool {
    port < 2 && slot < 4
}

fn delete_threads_event_flag(s: *mut VblankData) {
    delete_thread(unsafe { (*s).tid_1 });
    delete_thread(unsafe { (*s).tid_2 });
    let _ = unsafe { imp::DeleteEventFlag((*s).eventflag) };
}

/// `padEnd` (exported).
#[no_mangle]
pub extern "C" fn padEnd() -> i32 {
    if padman_init_get() {
        let open = open_slots_ptr();
        for port in 0..2usize {
            for slot in 0..4i32 {
                if (unsafe { *open.add(port) } >> slot) & 0x1 != 0 {
                    padPortClose(port as i32, slot, 1);
                }
            }
        }
        let vd = vblank_data_ptr();
        set_event(unsafe { (*vd).eventflag }, EF_EXIT_THREAD);
        unsafe { (*vd).pad_end = 1 };
        wait_event(unsafe { (*vd).eventflag }, EF_VB_WAIT_THREAD_EXIT, 0x11);
        delete_threads_event_flag(vd);
        while vblank_release(VB_PHASE_START, vblank_start).is_err() {}
        while vblank_release(VB_PHASE_END, vblank_end_handler).is_err() {}
        unsafe { *pad_ee_addr_ptr() = 0 };
        padman_init_set(false);
    }
    1
}

/// `padPortClose` (exported).
#[no_mangle]
pub extern "C" fn padPortClose(port: i32, slot: i32, wait: i32) -> i32 {
    if port < 0 || port >= 2 || slot < 0 || slot >= 4 {
        return 0;
    }
    let open = open_slots_ptr();
    if (unsafe { *open.add(port as usize) } >> slot) & 1 == 0 {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).req_state } == PAD_RSTAT_BUSY {
        return 0;
    }
    unsafe {
        (*st).run_task = TASK_PORT_CLOSE;
        (*st).task_tid = 0;
        (*st).req_state = PAD_RSTAT_BUSY;
    }
    if wait != 0 {
        let ef = unsafe { (*st).eventflag };
        let _ = unsafe {
            imp::WaitEventFlag(ef, EF_PORT_CLOSE, WEF_CLEAR, core::ptr::null_mut())
        };
        let _ = unsafe { imp::DeleteEventFlag(ef) };
        unsafe { (*st).eventflag = 0 };
    }
    1
}

/// `padSetMainMode` (exported).
#[no_mangle]
pub extern "C" fn padSetMainMode(port: u32, slot: u32, mode: u32, lock: u32) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).mode_config } < MODE_CONFIG_READY
    {
        return 0;
    }
    if mode >= unsafe { (*st).num_modes } as u32 {
        return 0;
    }
    if unsafe { (*st).req_state } != PAD_RSTAT_BUSY {
        unsafe {
            (*st).mode = mode as u8;
            (*st).lock = lock as u8;
            (*st).run_task = TASK_SET_MAIN_MODE;
            (*st).req_state = PAD_RSTAT_BUSY;
            (*st).task_tid = (*st).setmainmode_tid as u32;
        }
        return 1;
    }
    0
}

/// `padInfoAct` (exported).
#[no_mangle]
pub extern "C" fn padInfoAct(port: u32, slot: u32, act: i32, val: u32) -> i32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD {
        return 0;
    }
    if unsafe { (*st).mode_config } < MODE_CONFIG_READY {
        return -1;
    }
    if act == -1 {
        return (unsafe { (*st).num_actuators }) as i32;
    }
    if act >= 0 && act < (unsafe { (*st).num_actuators }) as i32 {
        let base = unsafe { (*st).act_data.as_ptr().add((act * 4) as usize) };
        return match val {
            1 => (unsafe { *base }) as i32,
            2 => (unsafe { *base.add(1) }) as i32,
            3 => (unsafe { *base.add(2) }) as i32,
            4 => (unsafe { *base.add(3) }) as i32,
            _ => -1,
        };
    }
    -1
}

/// `padInfoComb` (exported).
#[no_mangle]
pub extern "C" fn padInfoComb(port: u32, slot: u32, listno: i32, offs: u32) -> i32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD {
        return 0;
    }
    if unsafe { (*st).mode_config } < MODE_CONFIG_READY {
        return -1;
    }
    if listno == -1 {
        return (unsafe { (*st).num_act_comb }) as i32;
    }
    if listno >= 0 && listno < (unsafe { (*st).num_act_comb }) as i32 {
        let base = unsafe {
            (*st).comb_data.as_ptr().add((listno * 4) as usize)
        };
        return match offs {
            0xffff_ffff => (unsafe { *base }) as i32,
            0 => (unsafe { *base.add(1) }) as i32,
            1 => (unsafe { *base.add(2) }) as i32,
            2 => (unsafe { *base.add(3) }) as i32,
            _ => -1,
        };
    }
    -1
}

/// `padInfoMode` (exported).
#[no_mangle]
pub extern "C" fn padInfoMode(port: u32, slot: u32, term: i32, offs: u32) -> i32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).req_state } == PAD_RSTAT_BUSY
    {
        return 0;
    }
    match term {
        2 => {
            if unsafe { (*st).mode_config } == MODE_CONFIG_QUERY_PAD {
                0
            } else {
                let offs_idx = unsafe { (*st).mode_cur_offs } as usize;
                let base = unsafe { (*st).mode_table.as_ptr() as *const u16 };
                (unsafe { *base.add(offs_idx) }) as i32
            }
        }
        1 => {
            if unsafe { (*st).mode_cur_id } != PAD_ID_CONFIG {
                (PAD_ID_CONFIG >> 4) as i32
            } else {
                0
            }
        }
        3 => {
            if unsafe { (*st).mode_config } == MODE_CONFIG_QUERY_PAD {
                0
            } else {
                (unsafe { (*st).mode_cur_offs }) as i32
            }
        }
        4 => {
            if unsafe { (*st).mode_config } == MODE_CONFIG_QUERY_PAD {
                0
            } else if offs == 0xffff_ffff {
                (unsafe { (*st).num_modes }) as i32
            } else if offs < unsafe { (*st).num_modes } as u32 {
                let base = unsafe { (*st).mode_table.as_ptr() as *const u16 };
                (unsafe { *base.add(offs as usize) }) as i32
            } else {
                0
            }
        }
        _ => -1,
    }
}

fn act_direct_total(port: u32, slot: u32) -> u32 {
    let mut ret = 0u32;
    for p in 0..pad_get_port_max() {
        for s in 0..pad_get_slot_max(port) {
            if p == port
                && s == slot
                && (unsafe { *open_slots_ptr().add(port as usize) } >> slot) & 1 != 0
            {
                let st = pstate(port as usize, slot as usize);
                if unsafe { (*st).mode_cur_id } != 0 {
                    let sz = unsafe { (*st).ee_act_direct_size };
                    for i in 0..sz {
                        let align = unsafe {
                            *(*st).ee_act_align_data.as_ptr().add(i as usize)
                        };
                        let direct = unsafe {
                            *(*st).ee_act_direct_data.as_ptr().add(i as usize)
                        };
                        if align != 0xFF && direct != 0 {
                            let base = unsafe {
                                (*st).act_data.as_ptr().add((align as usize) * 4)
                            };
                            ret += unsafe { *base.add(3) } as u32;
                        }
                    }
                }
            }
        }
    }
    ret
}

fn check_air_direct_total(port: u32, slot: u32, act_data: *mut u8) -> u32 {
    let mut total = act_direct_total(port, slot);
    let st = pstate(port as usize, slot as usize);
    for i in 0..6 {
        let a = unsafe { *(*st).ee_act_align_data.as_ptr().add(i) };
        if a != 0xFF && unsafe { *act_data.add(a as usize) } != 0 {
            let base = unsafe { (*st).act_data.as_ptr().add((a as usize) * 4) };
            total += unsafe { *base.add(3) } as u32;
            if total >= 0x3D {
                unsafe { *act_data.add(a as usize) = 0 };
            }
        }
    }
    1
}

/// `padSetActDirect` (exported).
#[no_mangle]
pub extern "C" fn padSetActDirect(port: u32, slot: u32, act_data: *mut u8) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } == TASK_UPDATE_PAD {
        if check_air_direct_total(port, slot, act_data) != 0 {
            for i in 0..6 {
                unsafe {
                    *(*st).ee_act_direct_data.as_mut_ptr().add(i) =
                        *act_data.add(i);
                }
            }
            unsafe { (*st).ee_act_direct_size = 6 };
            return 1;
        }
    }
    0
}

/// `padSetActAlign` (exported).
#[no_mangle]
pub extern "C" fn padSetActAlign(port: u32, slot: u32, act_data: *const u8) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).mode_config } < MODE_CONFIG_READY
    {
        return 0;
    }
    if unsafe { (*st).req_state } != PAD_RSTAT_BUSY {
        for i in 0..6 {
            unsafe {
                *(*st).ee_act_align_data.as_mut_ptr().add(i) = *act_data.add(i)
            };
        }
        unsafe {
            (*st).req_state = PAD_RSTAT_BUSY;
            (*st).run_task = TASK_SET_ACT_ALIGN;
            (*st).task_tid = (*st).setactalign_tid as u32;
        }
        return 1;
    }
    0
}

/// `padGetButtonMask` (exported).
#[no_mangle]
pub extern "C" fn padGetButtonMask(port: u32, slot: u32) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).mode_config } < MODE_CONFIG_READY
    {
        return 0;
    }
    if unsafe { (*st).model } < 2 {
        return 0;
    }
    let m = unsafe { (*st).button_mask };
    (m[0] as u32) | ((m[1] as u32) << 8) | ((m[2] as u32) << 16) | ((m[3] as u32) << 24)
}

/// `padSetButtonInfo` (exported).
#[no_mangle]
pub extern "C" fn padSetButtonInfo(port: u32, slot: u32, info_in: u32) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).mode_config } < MODE_CONFIG_READY
    {
        return 0;
    }
    if unsafe { (*st).model } < 2 {
        return 0;
    }
    if unsafe { (*st).req_state } != PAD_RSTAT_BUSY {
        let info = (info_in << 6) | 0x3F;
        unsafe {
            (*st).button_info[0] = info as u8;
            (*st).button_info[1] = (info >> 8) as u8;
            (*st).button_info[2] = (info >> 16) as u8;
            (*st).button_info[3] = (info >> 24) as u8;
            for i in 0..11 {
                (*st).mode_param[i] = 0x2;
            }
            (*st).req_state = PAD_RSTAT_BUSY;
            (*st).run_task = TASK_SET_BUTTON_INFO;
            (*st).task_tid = (*st).setbuttoninfo_tid as u32;
        }
        return 1;
    }
    0
}

/// `padSetVrefParam` (internal; reached via RPC).
pub extern "C" fn padSetVrefParam(port: u32, slot: u32, vparam: *const u8) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    if unsafe { (*st).current_task } != TASK_UPDATE_PAD
        || unsafe { (*st).mode_config } < MODE_CONFIG_READY
    {
        return 0;
    }
    if unsafe { (*st).model } < 2 {
        return 0;
    }
    if unsafe { (*st).req_state } != PAD_RSTAT_BUSY {
        for i in 0..12 {
            unsafe {
                let v = *vparam.add(i);
                (*st).mode_param[i] = v;
            }
        }
        unsafe {
            (*st).run_task = TASK_SET_VREF_PARAM;
            (*st).req_state = PAD_RSTAT_BUSY;
            (*st).task_tid = (*st).setvrefparam_tid as u32;
        }
        return 1;
    }
    0
}

fn pad_get_port_max() -> u32 {
    2
}

fn pad_get_slot_max(port: u32) -> u32 {
    unsafe { sio2_mtap_get_slot_max(port as i32) as u32 }
}

fn pad_get_mod_version() -> u32 {
    (3 << 8) | 6
}

/// `padGetInBuffer` (exported).
#[no_mangle]
pub extern "C" fn padGetInBuffer(port: u32, slot: u32, buf: *mut u8) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    let st = pstate(port as usize, slot as usize);
    for i in 0..32 {
        unsafe { *buf.add(i) = (*st).inbuffer[i] };
    }
    32
}

/// `padGetModeConfig` (exported).
#[no_mangle]
pub extern "C" fn padGetModeConfig(port: u32, slot: u32) -> u32 {
    if !valid_ps(port, slot) {
        return 0;
    }
    (unsafe { (*pstate(port as usize, slot as usize)).mode_config }) as u32
}


// ============================================================
// rpcserver.c + freepad.c entry.
// ============================================================

/// NEW main server sid (`PAD_BIND_RPC_ID1`).
const SID_NEW1: i32 = 0x8000_0100u32 as i32;
/// NEW ext server sid (`PAD_BIND_RPC_ID2`).
const SID_NEW2: i32 = 0x8000_0101u32 as i32;
/// OLD main server sid (`PAD_BIND_OLD_RPC_ID1`).
const SID_OLD1: i32 = 0x8000_010fu32 as i32;
/// OLD ext server sid (`PAD_BIND_OLD_RPC_ID2`).
const SID_OLD2: i32 = 0x8000_011fu32 as i32;

#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct ServerBuf([u8; 128]);

static mut QD: SifRpcDataQueue = SifRpcDataQueue::new();
static mut QD_EXT: SifRpcDataQueue = SifRpcDataQueue::new();
static mut SD: [SifRpcServerData; 2] = [SifRpcServerData::new(), SifRpcServerData::new()];
static mut SDEXT: [SifRpcServerData; 2] = [SifRpcServerData::new(), SifRpcServerData::new()];
static mut SB: [ServerBuf; 2] = [ServerBuf([0; 128]); 2];
static mut SBEXT: [ServerBuf; 2] = [ServerBuf([0; 128]); 2];
static mut RPC_TID: i32 = 0;
static mut RPC_TID_EXT: i32 = 0;

#[inline(never)]
fn qd_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(QD))
}

#[inline(never)]
fn qd_ext_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(QD_EXT))
}

#[inline(never)]
fn sd_ptr(i: usize) -> *mut SifRpcServerData {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SD)) as *mut SifRpcServerData;
    unsafe { b.add(i) }
}

#[inline(never)]
fn sdext_ptr(i: usize) -> *mut SifRpcServerData {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SDEXT)) as *mut SifRpcServerData;
    unsafe { b.add(i) }
}

#[inline(never)]
fn sb_ptr(i: usize) -> *mut u8 {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SB)) as *mut ServerBuf;
    unsafe { (*b.add(i)).0.as_mut_ptr() }
}

#[inline(never)]
fn sbext_ptr(i: usize) -> *mut u8 {
    let b = core::hint::black_box(core::ptr::addr_of_mut!(SBEXT)) as *mut ServerBuf;
    unsafe { (*b.add(i)).0.as_mut_ptr() }
}

#[inline(never)]
fn rpc_tid_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_TID))
}

#[inline(never)]
fn rpc_tid_ext_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_TID_EXT))
}

extern "C" fn rpc_server(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    let data = buffer as *mut u32;
    let mut command = unsafe { *data };
    if command & 0x100 != 0 {
        if command & 0x8000_0000 != 0 {
            command = (command & 0xff).wrapping_add(1);
        } else if command == 0x100 {
            return buffer;
        }
    }
    let w = |i: usize| unsafe { *data.add(i) };
    match command {
        0x10 => unsafe {
            // PAD_RPCCMD_INIT
            *data.add(3) = padInit(w(4) as *mut c_void) as u32;
        },
        0x0f => unsafe {
            *data.add(3) = padEnd() as u32;
        },
        0x12 => unsafe {
            *data.add(3) = pad_get_mod_version();
        },
        0x01 => unsafe {
            *data.add(3) = padPortOpen(w(1) as i32, w(2) as i32, w(4) as i32, data.add(5)) as u32;
        },
        0x0e => unsafe {
            *data.add(3) = padPortClose(w(1) as i32, w(2) as i32, w(4) as i32) as u32;
        },
        0x03 => unsafe {
            *data.add(5) = padInfoAct(w(1), w(2), w(3) as i32, w(4)) as u32;
        },
        0x04 => unsafe {
            *data.add(5) = padInfoComb(w(1), w(2), w(3) as i32, w(4)) as u32;
        },
        0x05 => unsafe {
            *data.add(5) = padInfoMode(w(1), w(2), w(3) as i32, w(4)) as u32;
        },
        0x06 => unsafe {
            *data.add(5) = padSetMainMode(w(1), w(2), w(3), w(4));
        },
        0x07 => unsafe {
            *data.add(5) = padSetActDirect(w(1), w(2), data.add(3) as *mut u8);
        },
        0x08 => unsafe {
            *data.add(5) = padSetActAlign(w(1), w(2), data.add(3) as *const u8);
        },
        0x09 => unsafe {
            *data.add(3) = padGetButtonMask(w(1), w(2));
        },
        0x0a => unsafe {
            *data.add(4) = padSetButtonInfo(w(1), w(2), w(3));
        },
        0x0b => unsafe {
            *data.add(7) = padSetVrefParam(w(1), w(2), data.add(3) as *const u8);
        },
        0x0c => unsafe {
            *data.add(3) = pad_get_port_max();
        },
        0x0d => unsafe {
            *data.add(3) = pad_get_slot_max(w(1));
        },
        _ => {}
    }
    buffer
}

extern "C" fn rpc_server_ext(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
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
    let qd = qd_ptr();
    unsafe {
        sceSifSetRpcQueue(qd, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = rpc_server;
        #[cfg(not(feature = "padman1300"))]
        sceSifRegisterRpc(sd_ptr(0), SID_NEW1, f, sb_ptr(0) as *mut c_void, None, core::ptr::null_mut(), qd);
        sceSifRegisterRpc(sd_ptr(1), SID_OLD1, f, sb_ptr(1) as *mut c_void, None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
}

extern "C" fn rpc_thread_ext(_arg: *mut c_void) {
    ensure_sif();
    let qd = qd_ext_ptr();
    unsafe {
        sceSifSetRpcQueue(qd, prussia_iop_kernel::thread::current_id());
        let f: SifRpcFunc = rpc_server_ext;
        #[cfg(not(feature = "padman1300"))]
        sceSifRegisterRpc(sdext_ptr(0), SID_NEW2, f, sbext_ptr(0) as *mut c_void, None, core::ptr::null_mut(), qd);
        sceSifRegisterRpc(sdext_ptr(1), SID_OLD2, f, sbext_ptr(1) as *mut c_void, None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
}

fn init_rpc_servers(prio_in: i32) -> i32 {
    let prio = if prio_in == 0 { THPRI_LO_DFLT } else { prio_in };
    let tid = create_thread(rpc_thread, 0, 0x800, prio);
    unsafe { *rpc_tid_ptr() = tid };
    if tid == 0 {
        return 0;
    }
    start_thread(tid);
    let tid = create_thread(rpc_thread_ext, 0, 0x800, prio);
    unsafe { *rpc_tid_ext_ptr() = tid };
    if tid == 0 {
        return 0;
    }
    start_thread(tid);
    1
}

/// `ParseParams` (freepad.c): `thpri=hi,lo` argv parsing.
fn parse_params(argc: i32, argv: *mut *mut u8) -> i32 {
    let mut new_hi = THPRI_HI_DFLT;
    let mut new_lo = THPRI_LO_DFLT;
    if argc > 1 {
        let mut ap = unsafe { argv.add(1) };
        let mut i = 1i32;
        while i < argc {
            let arg = unsafe { *ap };
            if cstr_ncmp(arg, b"thpri=\0".as_ptr(), 6) == 0 {
                let mut param = unsafe { arg.add(6) };
                if unsafe { *param }.is_ascii_digit() {
                    new_hi = strtol10(param);
                }
                while unsafe { *param }.is_ascii_digit() {
                    param = unsafe { param.add(1) };
                }
                if new_hi - 9 < 115 {
                    if unsafe { *param } == b',' {
                        param = unsafe { param.add(1) };
                        if unsafe { *param }.is_ascii_digit() {
                            new_lo = strtol10(param);
                        }
                        if new_lo - 9 >= 115 {
                            return 0;
                        }
                    }
                } else {
                    return 0;
                }
            }
            ap = unsafe { ap.add(1) };
            i += 1;
        }
    }
    unsafe {
        *thpri_hi_ptr() = new_hi;
        *thpri_lo_ptr() = new_lo;
    }
    1
}

/// Empty export slot (`_retonly` in exports.tab).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `padman` v1.2 export table (asm below).
    static _exp_padman: IrxExportTable;
}

#[inline(never)]
fn exp_padman_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_padman))
}

#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    padman_init_set(false);
    unsafe { *vblank_end_ptr() = 0 };
    unsafe {
        *thpri_hi_ptr() = THPRI_HI_DFLT;
        *thpri_lo_ptr() = THPRI_LO_DFLT;
    }
    if argc >= 2 {
        parse_params(argc, argv as *mut *mut u8);
    }
    if unsafe { prussia_iop_kernel::imports::RegisterLibraryEntries(exp_padman_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if init_rpc_servers(unsafe { *thpri_lo_ptr() }) == 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}

// Export table (`padman` v1.2, XPADMAN build), generated from
// ps2sdk's exports.tab: header (magic 0x41c00000, version 1.2,
// name "padman") then one .word per entry.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_padman\n",
    "_exp_padman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"padman\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word padInit\n",
    ".word padEnd\n",
    ".word padPortOpen\n",
    ".word padPortClose\n",
    ".word padGetInBuffer\n",
    ".word padSetupEEButtonData\n",
    ".word padGetModeConfig\n",
    ".word padInfoAct\n",
    ".word padInfoComb\n",
    ".word padInfoMode\n",
    ".word padSetMainMode\n",
    ".word padSetActDirect\n",
    ".word padSetActAlign\n",
    ".word padGetButtonMask\n",
    ".word padSetButtonInfo\n",
    ".word 0\n",
);
