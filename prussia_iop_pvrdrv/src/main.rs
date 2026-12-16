//! `pvrdrv` IOP module (ps2sdk `iop/dev9/pvrdrv` port):
//! DESR/PSX DVR basic driver over the DEV9 SPD interface —
//! command/ack mailbox at SPD 0x4200-0x4230, DMA direction and
//! transfer helpers, interrupt dispatch to registered handlers,
//! and the ExecCmdAck* phase sequencers. Transliteration of
//! `dvrdrv.c` (based on DESR DVR system software 1.31).
//!
//! Documented deviations (upstream null derefs guarded):
//! - `ClearItrSidTbl` is skipped when `SetItrSidTbl` failed
//!   (upstream clears through the null pointer).
//! - `DvrdrvWaitDmaEnd`/`INTR_DMAACK_TO_HANDLER` guard a null
//!   `GetItrSidTbl` result instead of dereferencing it.
//! - Discarded-status drains into an uninitialised stack
//!   scratch upstream use a zeroed local buffer here.
//! - `module_start`'s `mi->newflags` tweak is skipped (our
//!   `iop_main` ABI has no ModuleInfo pointer).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! pvrdrv.irx target/iop/release/prussia_iop_pvrdrv`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports as imp;
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports as rt_imp;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("DVR_Basic_driver", 1, 1);

/// `struct_itr_sid_tbl` (dvrdrv.c).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ItrSidTbl {
    /// Command word the entry waits for.
    pub command: u16,
    /// Padding.
    pub gap2: [u8; 2],
    /// Semaphore signalled on completion.
    pub sema: i32,
    /// Accumulated interrupt error bits.
    pub error: u16,
    /// Timeout flag set by the TO handlers.
    pub timed_out: u8,
    /// Padding byte.
    pub byte_b: u8,
}

const _: () = assert!(core::mem::size_of::<ItrSidTbl>() == 12);

/// `struct_itr_sema` (aligned(4) upstream).
#[repr(C, align(4))]
#[derive(Clone, Copy)]
pub struct ItrSema {
    /// Kernel semaphore id.
    pub sema: i32,
    /// Allocation flag.
    pub used: u8,
}

/// `struct_dvrdrv`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DvrDrv {
    /// Thread id released by the DVRRDY timeout handler path.
    pub mainthread_id: i32,
    /// DVR ready bits.
    pub dvr_ready: u16,
}

/// `drvdrv_exec_cmd_ack` (pvrdrv.h) — the ExecCmdAck workhorse
/// struct. Field offsets match upstream (aligned(4)); note the
/// ack-status fields overflow into following words by design
/// upstream (see `DvrdrvSendCmdAck`).
#[repr(C, align(4))]
#[derive(Clone, Copy)]
pub struct ExecCmdAck {
    /// Command word.
    pub command: u16,
    /// Phase-1 input words.
    pub input_word: [u16; 64],
    /// Input word count.
    pub input_word_count: u32,
    /// Ack-phase status (SPD 0x4220).
    pub status_4220_ack: u16,
    /// Ack-phase status array head.
    pub ack_status_ack: u16,
    /// Overflow area for ack words (upstream layout abuse).
    pub output_word: [u16; 64],
    /// Ack-phase status-4228.
    pub status_4228_ack: u32,
    /// Completion-phase status (SPD 0x4220).
    pub status_4220_comp: u16,
    /// Completion status array head.
    pub comp_status: u16,
    /// Completion overflow area.
    pub return_result_word: [u16; 64],
    /// Completion-phase status-4228.
    pub status_4228_comp: u32,
    /// Command timeout (usec for alarm conversion upstream).
    pub timeout: u32,
    /// DMA input buffer.
    pub input_buffer: *mut u8,
    /// DMA input length.
    pub input_buffer_length: u32,
    /// DMA output buffer.
    pub output_buffer: *mut u8,
    /// Second ack word (DMA recv length pair).
    pub ack_status_ack2: i32,
    /// Current phase (1 ack, 2 dma-send, 3 dma-recv, 4 comp).
    pub phase: i32,
}

const _: () = assert!(core::mem::size_of::<ExecCmdAck>() == 432);

/// DVR interrupt callback (`void (*)(int intrnr, void *arg)`).
pub type IntrHandlerCb = extern "C" fn(i32, *mut c_void);

struct State {
    dvrdrv: DvrDrv,
    api_sema_id: i32,
    phase_sema_id: i32,
    callbacks: [Option<IntrHandlerCb>; 32],
    intrnum: [i32; 32],
    callbacksarg: [usize; 32],
    itrsid_table: [[ItrSidTbl; 32]; 3],
    itr_sema_table: [ItrSema; 32],
}

static mut STATE: State = State {
    dvrdrv: DvrDrv { mainthread_id: 0, dvr_ready: 0 },
    api_sema_id: 0,
    phase_sema_id: 0,
    callbacks: [None; 32],
    intrnum: [0; 32],
    callbacksarg: [0; 32],
    itrsid_table: [[ItrSidTbl { command: 0, gap2: [0; 2], sema: 0, error: 0, timed_out: 0, byte_b: 0 }; 32]; 3],
    itr_sema_table: [ItrSema { sema: 0, used: 0 }; 32],
};

#[inline(never)]
fn state_ptr() -> *mut State {
    core::hint::black_box(core::ptr::addr_of_mut!(STATE))
}

/// Alarm handler type (`SetAlarm`/`CancelAlarm` callback).
type AlarmCb = extern "C" fn(*mut c_void) -> u32;

#[inline(never)]
fn h_ack_to() -> AlarmCb {
    core::hint::black_box(intr_cmd_ack_to_handler)
}
#[inline(never)]
fn h_dmaack_to() -> AlarmCb {
    core::hint::black_box(intr_dmaack_to_handler)
}
#[inline(never)]
fn h_cmd_comp_to() -> AlarmCb {
    core::hint::black_box(intr_cmd_comp_to_handler)
}
#[inline(never)]
fn h_dvrrdy_to() -> AlarmCb {
    core::hint::black_box(intr_dvrrdy_to_handler)
}
#[inline(never)]
fn h_dvrrdy() -> IntrHandlerCb {
    core::hint::black_box(intr_dvrrdy_handler)
}
#[inline(never)]
fn h_cmd_ack() -> IntrHandlerCb {
    core::hint::black_box(intr_cmd_ack_handler)
}
#[inline(never)]
fn h_cmd_comp() -> IntrHandlerCb {
    core::hint::black_box(intr_cmd_comp_handler)
}
#[inline(never)]
fn h_dmaack() -> IntrHandlerCb {
    core::hint::black_box(intr_dmaack_handler)
}
#[inline(never)]
fn h_dmaend() -> IntrHandlerCb {
    core::hint::black_box(intr_dmaend_handler)
}
#[inline(never)]
fn h_dvr_intr() -> rt_imp::Dev9IntrCb {
    core::hint::black_box(dvr_intr_handler)
}
#[inline(never)]
fn h_pre_dma() -> rt_imp::Dev9DmaCb {
    core::hint::black_box(dvr_pre_dma_handler)
}
#[inline(never)]
fn h_post_dma() -> rt_imp::Dev9DmaCb {
    core::hint::black_box(dvr_post_dma_handler)
}
#[inline(never)]
fn dvrdrv_arg() -> *mut c_void {
    core::hint::black_box(state_ptr() as *mut c_void)
}

const SPD_BASE: usize = 0xb000_0000;

#[inline(never)]
fn spd8(off: usize) -> u8 {
    unsafe { core::ptr::read_volatile((SPD_BASE + off) as *const u8) }
}
#[inline(never)]
fn spd16(off: usize) -> u16 {
    unsafe { core::ptr::read_volatile((SPD_BASE + off) as *const u16) }
}
#[inline(never)]
fn set_spd8(off: usize, v: u8) {
    unsafe { core::ptr::write_volatile((SPD_BASE + off) as *mut u8, v) }
}
#[inline(never)]
fn set_spd16(off: usize, v: u16) {
    unsafe { core::ptr::write_volatile((SPD_BASE + off) as *mut u16, v) }
}

fn block_api() -> i32 {
    unsafe { imp::WaitSema((*state_ptr()).api_sema_id) };
    0
}

fn unblock_api() -> i32 {
    unsafe { imp::SignalSema((*state_ptr()).api_sema_id) };
    0
}

/// `SetItrSidTbl(index, command, sema)`.
fn set_itr_sid_tbl(index: usize, command: u16, sema: i32) -> Option<*mut ItrSidTbl> {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        let st = state_ptr();
        let mut found: Option<*mut ItrSidTbl> = None;
        for i in 0..32 {
            let e = &mut (*st).itrsid_table[index][i];
            if e.sema == -1 || e.command == command {
                e.command = command;
                e.sema = sema;
                e.error = 0;
                found = Some(e);
                break;
            }
        }
        imp::CpuResumeIntr(state);
        match found {
            Some(p) => Some(p),
            None => {
                imp::Kprintf(core::hint::black_box(b"SetItrSidTbl : Error!\n\0".as_ptr()));
                None
            }
        }
    }
}

/// `GetItrSidTbl(index, command)`.
fn get_itr_sid_tbl(index: usize, command: u16) -> Option<*mut ItrSidTbl> {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        let st = state_ptr();
        let mut found: Option<*mut ItrSidTbl> = None;
        for i in 0..32 {
            let e = &mut (*st).itrsid_table[index][i];
            if e.command == command && e.sema != -1 {
                found = Some(e);
                break;
            }
        }
        imp::CpuResumeIntr(state);
        if found.is_none() {
            imp::Kprintf(core::hint::black_box(b"GetItrSidTbl : Error!\n\0".as_ptr()));
        }
        found
    }
}

fn clear_itr_sid_tbl(a1: *mut ItrSidTbl) {
    if a1.is_null() {
        return;
    }
    unsafe {
        let mut state: i32 = 0;
        imp::CpuSuspendIntr(&mut state);
        (*a1).timed_out = 0;
        (*a1).command = 0;
        (*a1).sema = -1;
        (*a1).error = 0;
        imp::CpuResumeIntr(state);
    }
}

fn alloc_itr_sema() -> Option<*mut ItrSema> {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        let st = state_ptr();
        let mut result: Option<*mut ItrSema> = None;
        for i in 0..32 {
            if (*st).itr_sema_table[i].used == 0 {
                (*st).itr_sema_table[i].used = 1;
                result = Some(&mut (*st).itr_sema_table[i]);
                break;
            }
        }
        imp::CpuResumeIntr(state);
        if result.is_none() {
            imp::Kprintf(core::hint::black_box(b"AllocItrSema : empty\n\0".as_ptr()));
        }
        result
    }
}

fn release_itr_sema(itrsema: *const ItrSema) -> i32 {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        let st = state_ptr();
        let mut i = 0usize;
        while i < 32 {
            if core::ptr::addr_of!((*st).itr_sema_table[i]) as *const ItrSema == itrsema {
                (*st).itr_sema_table[i].used = 0;
                break;
            }
            i += 1;
        }
        imp::CpuResumeIntr(state);
        if i != 32 {
            return 0;
        }
    }
    unsafe { imp::Kprintf(core::hint::black_box(b"ReleaseItrSema : full\n\0".as_ptr())); }
    -1
}

extern "C" fn intr_dvrrdy_handler(_a1: i32, a2v: *mut c_void) {
    unsafe {
        let a2 = a2v as *mut DvrDrv;
        (*a2).dvr_ready |= 1;
        if (*a2).mainthread_id >= 0 {
            imp::iWakeupThread((*a2).mainthread_id);
        }
    }
}

extern "C" fn intr_dvrrdy_to_handler(a1: *mut c_void) -> u32 {
    let v1 = unsafe { *(a1 as *const i32) };
    if v1 >= 0 {
        unsafe {
            imp::iReleaseWaitThread(v1);
        }
    }
    0
}

extern "C" fn intr_cmd_ack_handler(_a1: i32, _a2: *mut c_void) {
    unsafe {
        let cmd = spd16(0x4220);
        match get_itr_sid_tbl(0, cmd) {
            Some(v2) => {
                let v6 = (*v2).sema;
                (*v2).error |= 2;
                if v6 < 0 {
                    imp::Kprintf(core::hint::black_box(b"Illegal Sema ID : %d\n\0".as_ptr()), v6);
                } else {
                    imp::iSignalSema(v6);
                }
            }
            None => {
                imp::Kprintf(core::hint::black_box(b"ACK:GetItrSidTbl(%04Xh) error\n\0".as_ptr()), cmd as u32);
                imp::Kprintf(core::hint::black_box(b"Clear \"Reply FIFO\"\n\0".as_ptr()));
                let mut v3: u32 = 64;
                if spd16(0x4228) & 1 == 0 {
                    v3 = ((spd16(0x4228) & 0xfc) >> 2) as u32;
                }
                let mut scratch = [0u8; 128];
                let mut v4 = 0u32;
                while v4 < v3 {
                    let w = spd16(0x4224);
                    scratch[(v4 * 2) as usize..(v4 * 2) as usize + 2].copy_from_slice(&w.to_ne_bytes());
                    v4 += 1;
                }
            }
        }
    }
}

extern "C" fn intr_cmd_ack_to_handler(arg: *mut c_void) -> u32 {
    unsafe {
        let a1 = arg as *mut ItrSidTbl;
        let mut clock = imp::SysClock { lo: 0, hi: 0 };
        imp::GetSystemTime(&mut clock);
        imp::Kprintf(core::hint::black_box(b"CMDACK_TO:[%u]\n\0".as_ptr()), clock.lo);
        let v3 = (*a1).sema;
        (*a1).timed_out = 1;
        imp::iSignalSema(v3);
    }
    0
}

extern "C" fn intr_cmd_comp_handler(_a1: i32, _a2: *mut c_void) {
    unsafe {
        let cmd = spd16(0x4220);
        match get_itr_sid_tbl(2, cmd) {
            Some(v2) => {
                let v6 = (*v2).sema;
                (*v2).error |= 4;
                if v6 < 0 {
                    imp::Kprintf(core::hint::black_box(b"Illegal thread ID : %d\n\0".as_ptr()), v6);
                } else {
                    imp::iSignalSema(v6);
                }
            }
            None => {
                imp::Kprintf(core::hint::black_box(b"COMP:GetItrSidTbl(%04Xh) error\n\0".as_ptr()), cmd as u32);
                imp::Kprintf(core::hint::black_box(b"Clear \"Reply FIFO\"\n\0".as_ptr()));
                let mut v3: u32 = 64;
                if spd16(0x4228) & 1 == 0 {
                    v3 = ((spd16(0x4228) & 0xfc) >> 2) as u32;
                }
                let mut scratch = [0u8; 128];
                let mut v4 = 0u32;
                while v4 < v3 {
                    let w = spd16(0x4224);
                    scratch[(v4 * 2) as usize..(v4 * 2) as usize + 2].copy_from_slice(&w.to_ne_bytes());
                    v4 += 1;
                }
            }
        }
    }
}

extern "C" fn intr_cmd_comp_to_handler(arg: *mut c_void) -> u32 {
    unsafe {
        let a1 = arg as *mut ItrSidTbl;
        let mut clock = imp::SysClock { lo: 0, hi: 0 };
        imp::GetSystemTime(&mut clock);
        imp::Kprintf(core::hint::black_box(b"COMP TO:[%u]\n\0".as_ptr()), clock.lo);
        let v3 = (*a1).sema;
        (*a1).timed_out = 1;
        imp::iSignalSema(v3);
    }
    0
}

extern "C" fn intr_dmaack_handler(_a1: i32, _a2: *mut c_void) {
    unsafe {
        let cmd = spd16(0x4220);
        match get_itr_sid_tbl(0, cmd) {
            Some(v2) => {
                let v3 = (*v2).sema;
                (*v2).error |= 8;
                if v3 < 0 {
                    imp::Kprintf(core::hint::black_box(b"Illegal thread ID : %d\n\0".as_ptr()), v3);
                } else {
                    imp::iSignalSema(v3);
                }
            }
            None => {
                imp::Kprintf(core::hint::black_box(b"GetItrSidTbl(%04Xh) error\n\0".as_ptr()), cmd as u32);
            }
        }
    }
}

extern "C" fn intr_dmaack_to_handler(arg: *mut c_void) -> u32 {
    unsafe {
        let a1 = arg as *mut ItrSidTbl;
        let mut clock = imp::SysClock { lo: 0, hi: 0 };
        imp::GetSystemTime(&mut clock);
        imp::Kprintf(core::hint::black_box(b"DMAACK_TO:[%u]\n\0".as_ptr()), clock.lo);
        // Upstream dereferences the lookup result unchecked;
        // guarded here (documented deviation).
        if let Some(tbl) = get_itr_sid_tbl(0, (*a1).command) {
            (*tbl).timed_out = 1;
        }
        imp::iSignalSema((*a1).sema);
    }
    0
}

extern "C" fn intr_dmaend_handler(_a1: i32, _a2: *mut c_void) {
    unsafe {
        let cmd = spd16(0x4220);
        match get_itr_sid_tbl(1, cmd) {
            Some(v2) => {
                let v3 = (*v2).sema;
                (*v2).error |= 0x10;
                if v3 < 0 {
                    imp::Kprintf(core::hint::black_box(b"Illegal thread ID : %d\n\0".as_ptr()), v3);
                } else {
                    imp::iSignalSema(v3);
                }
            }
            None => {
                imp::Kprintf(core::hint::black_box(b"GetItrSidTbl(%04Xh) error\n\0".as_ptr()), cmd as u32);
            }
        }
    }
}

extern "C" fn dvr_intr_handler(_flag: i32) -> i32 {
    unsafe {
        let st = state_ptr();
        let mut v1: i16 = 0;
        let v4 = spd16(0x4200) as i32;
        for i in 0..32 {
            if ((*st).intrnum[i] & v4) != 0 {
                if let Some(cb) = (*st).callbacks[i] {
                    cb(v4, (*st).callbacksarg[i] as *mut c_void);
                    v1 |= (*st).intrnum[i] as i16;
                }
            }
        }
        set_spd16(0x4204, v1 as u16);
    }
    1
}

extern "C" fn dvr_pre_dma_handler(_bcr: i32, _dir: i32) {
    set_spd16(0x4100, spd16(0x4100) | 2);
}

extern "C" fn dvr_post_dma_handler(_bcr: i32, _dir: i32) {
    while spd16(0x4100) & 2 != 0 {}
}

fn dvrdrv_init() -> i32 {
    unsafe {
        let st = state_ptr();
        (*st).dvrdrv.mainthread_id = -1;
        let api = IopSema { attr: 0, option: 0, initial: 1, max: 1 };
        let v0 = imp::CreateSema(&api as *const IopSema as *const c_void);
        if v0 < 0 {
            return -1;
        }
        (*st).api_sema_id = v0;
        let v1 = imp::CreateSema(&api as *const IopSema as *const c_void);
        if v1 < 0 {
            return -1;
        }
        (*st).phase_sema_id = v1;
        let zero = IopSema { attr: 0, option: 0, initial: 0, max: 1 };
        for i in 0..32 {
            (*st).itr_sema_table[i].sema = imp::CreateSema(&zero as *const IopSema as *const c_void);
            (*st).itr_sema_table[i].used = 0;
        }
        for i in 0..32 {
            (*st).callbacks[i] = None;
            (*st).intrnum[i] = 0;
        }
        for i in 0..3 {
            for j in 0..32 {
                let e = core::ptr::addr_of_mut!((*st).itrsid_table[i][j]);
                clear_itr_sid_tbl(e);
            }
        }
        rt_imp::SpdRegisterIntrHandler(9, Some(h_dvr_intr()));
        DvrdrvRegisterIntrHandler(1, dvrdrv_arg(), h_dvrrdy());
        DvrdrvRegisterIntrHandler(2, dvrdrv_arg(), h_cmd_ack());
        DvrdrvRegisterIntrHandler(4, dvrdrv_arg(), h_cmd_comp());
        DvrdrvRegisterIntrHandler(8, dvrdrv_arg(), h_dmaack());
        DvrdrvRegisterIntrHandler(16, dvrdrv_arg(), h_dmaend());
        DvrdrvEnableIntr(0x1f);
        rt_imp::dev9RegisterPreDmaCb(2, Some(h_pre_dma()));
        rt_imp::dev9RegisterPostDmaCb(2, Some(h_post_dma()));
    }
    0
}

#[no_mangle]
pub extern "C" fn DvrdrvResetSystem() -> i32 {
    unsafe {
        block_api();
        set_spd8(0x4008, spd8(0x4008) & 0xfe);
        imp::DelayThread(100000);
        set_spd8(0x4008, spd8(0x4008) | 1);
        let st = state_ptr();
        (*st).dvrdrv.mainthread_id = imp::GetThreadId();
        let mut v4 = imp::SysClock { lo: 0, hi: 0 };
        imp::USec2SysClock(0x1c9c380, &mut v4);
        imp::SetAlarm(&v4, h_dvrrdy_to(), dvrdrv_arg());
        let v0 = imp::SleepThread();
        imp::CancelAlarm(core::hint::black_box(intr_dvrrdy_to_handler), dvrdrv_arg());
        let mut v2: i32 = -2;
        if v0 == 0 {
            v2 = -1;
            if (*st).dvrdrv.dvr_ready & 1 != 0 {
                v2 = 0;
            }
            (*st).dvrdrv.dvr_ready = 0;
        }
        DvrdrvDisableIntr(1);
        unblock_api();
        v2
    }
}

fn dvrdrv_send_cmd_ack(
    itrsema: *mut ItrSema,
    command: u16,
    input_word: *const u16,
    input_word_count: i32,
    status_4220: *mut u16,
    ack_status: *mut u16,
    status_4228: *mut u32,
) -> i32 {
    unsafe {
        let mut v11: i32 = -1;
        let mut v12 = 0;
        loop {
            if spd16(0x4230) & 2 != 0 {
                break;
            }
            imp::DelayThread(1000);
            v12 += 1;
            if v12 >= 100 {
                break;
            }
        }
        if v12 == 100 {
            imp::Kprintf(core::hint::black_box(b"DvrdrvSendCmdAck -> Command is running... (Time out)\n\0".as_ptr()));
            return -2;
        }
        block_api();
        let v14 = match set_itr_sid_tbl(0, command, (*itrsema).sema) {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvSendCmdAck() -> SetItrSidTbl Error\n\0".as_ptr()));
                unblock_api();
                return -1;
            }
        };
        set_spd16(0x4218, spd16(0x4218) | 0x80);
        while spd16(0x4218) & 0x80 != 0 {}
        if input_word_count > 0 {
            let mut v16 = input_word;
            let mut v15 = 0;
            loop {
                let w = *v16;
                v16 = v16.add(1);
                v15 += 1;
                set_spd16(0x4214, w);
                if v15 >= input_word_count {
                    break;
                }
            }
        }
        let mut v28 = imp::SysClock { lo: 0, hi: 0 };
        imp::USec2SysClock(0x1c9c380, &mut v28);
        let v18 = ((command & 0xf00) >> 8) as i32;
        if v18 == 1 {
            imp::SetAlarm(&v28, h_ack_to(), v14 as *mut c_void);
        } else if v18 != 0 && v18 < 4 {
            imp::SetAlarm(&v28, h_dmaack_to(), v14 as *mut c_void);
        }
        let v20 = (*itrsema).sema;
        set_spd16(0x4210, command);
        imp::WaitSema(v20);
        let v21 = ((command & 0xf00) >> 8) as i32;
        if v21 == 1 {
            imp::CancelAlarm(h_ack_to(), v14 as *mut c_void);
        } else if v21 == 0 || v21 >= 4 {
            imp::Kprintf(core::hint::black_box(b"DvrdrvSendCmdAck() -> Error!\n\0".as_ptr()));
        } else {
            imp::CancelAlarm(h_dmaack_to(), v14 as *mut c_void);
        }
        if (*v14).timed_out == 0 || (*v14).error != 0 {
            let v23 = (*v14).error as i16;
            let v24 = (command & 0xf00) as u32;
            if (v23 as u16) & 0x8000 == 0 {
                if (v24 >> 8) == 1 {
                    v11 = 0;
                    if v23 & 2 == 0 {
                        v11 = -1;
                        rt_imp::printf(
                            b"DvrdrvSendCmdAck -> Interrupt Flag Error!,%04X\n\0".as_ptr(),
                            (*v14).error as u32,
                        );
                    }
                } else if (v24 >> 8) != 0 && (v24 >> 8) < 4 {
                    v11 = 0;
                    if (*v14).error & 8 == 0 {
                        v11 = -1;
                    }
                }
                if v11 == -1 && (v24 >> 8) == 1 {
                    // LABEL_44 with no status read (flag error path).
                } else if v11 == -1 && (v24 >> 8) != 0 && (v24 >> 8) < 4 && ((*v14).error & 8) == 0 {
                    // LABEL_44 likewise.
                } else {
                    let mut v25: u32 = 64;
                    if spd16(0x4228) & 1 == 0 {
                        v25 = ((spd16(0x4228) & 0xfc) >> 2) as u32;
                    }
                    *status_4228 = v25;
                    let mut p = ack_status;
                    let mut i = 0u32;
                    while i < *status_4228 {
                        i += 1;
                        *p = spd16(0x4224);
                        p = p.add(1);
                    }
                    *status_4220 = spd16(0x4220);
                }
            } else {
                v11 = -3;
            }
        } else {
            v11 = -2;
            imp::Kprintf(core::hint::black_box(b"DvrdrvSendCmdAck() -> TO!\n\0".as_ptr()));
        }
        clear_itr_sid_tbl(v14);
        unblock_api();
        v11
    }
}

fn dvrdrv_set_dma_direction(arg: u32) -> i32 {
    if arg < 2 && spd16(0x4100) & 2 != 0 {
        while spd16(0x4100) & 2 != 0 {}
    }
    if (spd8(0x4004) & 7) as u32 == arg {
        return 0;
    }
    set_spd8(0x4004, (arg as u8) | (spd8(0x4004) & 0xf8));
    set_spd16(0x4100, spd16(0x4100) | 1);
    while spd16(0x4100) & 1 != 0 {}
    0
}

fn dvrdrv_transfer_dma(output_buffer: *mut u8, a2: i32) -> i32 {
    unsafe {
        if (output_buffer as usize) & 3 != 0 {
            return -1;
        }
        block_api();
        let v6 = a2 / 128;
        let mut v7 = a2 % 128;
        set_spd16(0x4108, (a2 / 128) as u16);
        set_spd16(0x410c, 32);
        let mut v8 = output_buffer.add(128 * ((a2 / 128) as u16) as usize) as *mut u32;
        let v4: i32 = match spd8(0x4004) & 7 {
            0 | 2 | 7 => 0,
            1 | 3 => 1,
            4 | 5 | 6 => {
                unblock_api();
                return -1;
            }
            _ => 0,
        };
        rt_imp::SpdDmaTransfer(2, output_buffer as *mut c_void, (v6 << 16) | 0x20, v4);
        if v7 > 0 {
            loop {
                v7 -= 4;
                let w = *v8;
                set_spd16(0x4120, (w & 0xffff) as u16);
                set_spd16(0x4122, ((w & 0xffff_0000) >> 16) as u16);
                v8 = v8.add(1);
                if v7 <= 0 {
                    break;
                }
            }
        }
        unblock_api();
    }
    0
}

fn dvrdrv_prepare_wait_dma_end(itrsema: *mut ItrSema, command: u16) -> i32 {
    block_api();
    let v4 = if !itrsema.is_null() {
        set_itr_sid_tbl(1, command, unsafe { (*itrsema).sema });
        0
    } else {
        unsafe { imp::Kprintf(core::hint::black_box(b"DvrdrvPrepareWaitDmaEnd : itrsema==NULL\n\0".as_ptr())); }
        -1
    };
    unblock_api();
    v4
}

fn dvrdrv_cancel_wait_dma_end(command: u16) -> i32 {
    block_api();
    let v3 = match get_itr_sid_tbl(1, command) {
        Some(v2) => {
            clear_itr_sid_tbl(v2);
            0
        }
        None => {
            unsafe { imp::Kprintf(core::hint::black_box(b"DvrdrvCancelWaitDmaEnd -> Cannot found Sid!!\n\0".as_ptr())); }
            -1
        }
    };
    unblock_api();
    v3
}

fn dvrdrv_wait_dma_end(itrsema: *mut ItrSema, command: u16) -> i32 {
    unsafe {
        imp::WaitSema((*itrsema).sema);
        let v3 = match get_itr_sid_tbl(1, command) {
            Some(p) => p,
            None => return -1,
        };
        let v4 = (*v3).error as i16;
        let mut v5: i32 = -3;
        if (v4 as u16) & 0x8000 == 0 {
            if v4 & 0x10 != 0 {
                v5 = 0;
                let mut v6: u8 = 64;
                if spd16(0x4228) & 1 == 0 {
                    v6 = ((spd16(0x4228) & 0xfc) >> 2) as u8;
                }
                // Upstream drains into an uninitialised stack
                // scratch and discards it (zeroed local here).
                let mut scratch = [0u8; 128];
                let mut v7 = 0u32;
                if v6 != 0 {
                    let mut p = scratch.as_mut_ptr();
                    loop {
                        v7 += 1;
                        let w = spd16(0x4224);
                        core::ptr::write(p as *mut u16, w);
                        p = p.add(2);
                        if v7 >= v6 as u32 {
                            break;
                        }
                    }
                }
            } else {
                v5 = -1;
                rt_imp::printf(
                    b"DvrdrvWaitDmaEnd -> Interrupt Flag Error!,%04X\n\0".as_ptr(),
                    (*v3).error as u32,
                );
            }
        }
        clear_itr_sid_tbl(v3);
        v5
    }
}

fn dvrdrv_prepare_wait_cmd_comp(itrsema: *mut ItrSema, command: u16, timeout: u32) -> i32 {
    block_api();
    let v6 = if !itrsema.is_null() {
        let sema = unsafe { (*itrsema).sema };
        let v8 = set_itr_sid_tbl(2, command, sema);
        let mut v10 = imp::SysClock { lo: 0, hi: 0 };
        unsafe {
            imp::USec2SysClock(timeout, &mut v10);
            imp::SetAlarm(
                &v10,
                h_cmd_comp_to(),
                v8.map(|p| p as *mut c_void).unwrap_or(core::ptr::null_mut()),
            );
        }
        0
    } else {
        unsafe { imp::Kprintf(core::hint::black_box(b"DvrdrvPrepareWaitCmdComp : itrsema==NULL\n\0".as_ptr())); }
        -1
    };
    unblock_api();
    v6
}

fn dvrdrv_cancel_wait_cmd_comp(command: u16) -> i32 {
    block_api();
    let v4 = match get_itr_sid_tbl(2, command) {
        Some(v2) => {
            unsafe {
                imp::CancelAlarm(h_cmd_comp_to(), v2 as *mut c_void);
            }
            clear_itr_sid_tbl(v2);
            0
        }
        None => {
            unsafe { imp::Kprintf(core::hint::black_box(b"DvrdrvCancelWaitCmdComp -> Cannot found Sid!!\n\0".as_ptr())); }
            -1
        }
    };
    unblock_api();
    v4
}

fn dvrdrv_wait_cmd_comp(
    itrsema: *mut ItrSema,
    command: u16,
    status_4220: *mut u16,
    comp_status: *mut u16,
    status_4228: *mut u32,
) -> i32 {
    unsafe {
        imp::WaitSema((*itrsema).sema);
        let v8 = match get_itr_sid_tbl(2, command) {
            Some(p) => p,
            None => return -2,
        };
        imp::CancelAlarm(h_cmd_comp_to(), v8 as *mut c_void);
        let mut v9: i32 = -2;
        if (*v8).timed_out == 0 {
            let v10 = (*v8).error as i16;
            v9 = -3;
            if (v10 as u16) & 0x8000 == 0 {
                if v10 & 4 != 0 {
                    v9 = 0;
                    let mut v11: u32 = 64;
                    if spd16(0x4228) & 1 == 0 {
                        v11 = ((spd16(0x4228) & 0xfc) >> 2) as u32;
                    }
                    *status_4228 = v11;
                    let mut v12: u32 = 0;
                    if *status_4228 > 0 {
                        let mut p = comp_status;
                        loop {
                            v12 += 1;
                            *p = spd16(0x4224);
                            p = p.add(1);
                            if v12 >= *status_4228 {
                                break;
                            }
                        }
                    }
                    *status_4220 = spd16(0x4220);
                } else {
                    v9 = -1;
                    rt_imp::printf(
                        b"DvrdrvWaitCmdComp -> Interrupt Flag Error!,%04X\n\0".as_ptr(),
                        (*v8).error as u32,
                    );
                }
            }
        }
        clear_itr_sid_tbl(v8);
        v9
    }
}

fn dvrdrv_block_phase() -> i32 {
    unsafe { imp::WaitSema((*state_ptr()).phase_sema_id) }
}

fn dvrdrv_unblock_phase() -> i32 {
    unsafe { imp::SignalSema((*state_ptr()).phase_sema_id) }
}

#[no_mangle]
pub extern "C" fn DvrdrvEnableIntr(a1: u16) -> i32 {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        set_spd16(0x4208, spd16(0x4208) | a1);
        rt_imp::SpdIntrEnable(0x200);
        imp::CpuResumeIntr(state);
    }
    0
}

#[no_mangle]
pub extern "C" fn DvrdrvDisableIntr(a1: i16) -> i32 {
    let mut state: i32 = 0;
    unsafe {
        imp::CpuSuspendIntr(&mut state);
        set_spd16(0x4208, spd16(0x4208) & !(a1 as u16));
        set_spd16(0x4204, a1 as u16);
        if spd16(0x4208) == 0 {
            rt_imp::SpdIntrDisable(0x200);
        }
        imp::CpuResumeIntr(state);
    }
    0
}

#[no_mangle]
pub extern "C" fn DvrdrvRegisterIntrHandler(a1: i32, arg: *mut c_void, a3: IntrHandlerCb) -> i32 {
    unsafe {
        block_api();
        let st = state_ptr();
        for i in 0..32 {
            if (*st).callbacks[i].is_none() {
                (*st).callbacks[i] = Some(a3);
                (*st).intrnum[i] = a1;
                (*st).callbacksarg[i] = arg as usize;
                unblock_api();
                return 0;
            }
        }
        unblock_api();
    }
    -1
}

#[no_mangle]
pub extern "C" fn DvrdrvUnregisterIntrHandler(a1: IntrHandlerCb) -> i32 {
    unsafe {
        block_api();
        let st = state_ptr();
        for i in 0..32 {
            let same = match (*st).callbacks[i] {
                Some(cb) => cb as usize == a1 as usize,
                None => false,
            };
            if same {
                (*st).callbacks[i] = None;
                (*st).intrnum[i] = 0;
                (*st).callbacksarg[i] = 0;
                unblock_api();
                return 0;
            }
        }
        unblock_api();
    }
    -1
}

fn dvrdrv_end() -> i32 {
    unsafe {
        let st = state_ptr();
        if (*st).api_sema_id < 0 {
            return -1;
        }
        if (*st).phase_sema_id < 0 {
            return -1;
        }
        DvrdrvDisableIntr(0x801fu16 as i16);
        DvrdrvUnregisterIntrHandler(intr_dvrrdy_handler);
        DvrdrvUnregisterIntrHandler(intr_cmd_ack_handler);
        DvrdrvUnregisterIntrHandler(intr_cmd_comp_handler);
        DvrdrvUnregisterIntrHandler(intr_dmaack_handler);
        DvrdrvUnregisterIntrHandler(intr_dmaend_handler);
        imp::DeleteSema((*st).api_sema_id);
        imp::DeleteSema((*st).phase_sema_id);
        (*st).api_sema_id = -1;
        (*st).phase_sema_id = -1;
    }
    0
}

#[no_mangle]
pub extern "C" fn DvrdrvExecCmdAck(a1: *mut ExecCmdAck) -> i32 {
    unsafe {
        let v2 = match alloc_itr_sema() {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvExecCmdAck : Cannot alloc sema\n\0".as_ptr()));
                return -1;
            }
        };
        dvrdrv_block_phase();
        let v3 = (*a1).command;
        (*a1).phase = 1;
        let v4 = dvrdrv_send_cmd_ack(
            v2,
            v3,
            (*a1).input_word.as_ptr(),
            (*a1).input_word_count as i32,
            &mut (*a1).status_4220_ack,
            &mut (*a1).ack_status_ack,
            &mut (*a1).status_4228_ack,
        );
        dvrdrv_unblock_phase();
        release_itr_sema(v2);
        v4
    }
}

#[no_mangle]
pub extern "C" fn DvrdrvExecCmdAckComp(a1: *mut ExecCmdAck) -> i32 {
    unsafe {
        let v2 = match alloc_itr_sema() {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvExecCmdAck : Cannot alloc sema\n\0".as_ptr()));
                return -1;
            }
        };
        dvrdrv_prepare_wait_cmd_comp(v2, (*a1).command, (*a1).timeout);
        dvrdrv_block_phase();
        let v5 = (*a1).command;
        (*a1).phase = 1;
        let mut v6 = dvrdrv_send_cmd_ack(
            v2,
            v5,
            (*a1).input_word.as_ptr(),
            (*a1).input_word_count as i32,
            &mut (*a1).status_4220_ack,
            &mut (*a1).ack_status_ack,
            &mut (*a1).status_4228_ack,
        );
        if v6 != 0 {
            dvrdrv_cancel_wait_cmd_comp((*a1).command);
            dvrdrv_unblock_phase();
        } else {
            dvrdrv_unblock_phase();
            let v7 = (*a1).command;
            (*a1).phase = 4;
            v6 = dvrdrv_wait_cmd_comp(
                v2,
                v7,
                &mut (*a1).status_4220_comp,
                &mut (*a1).comp_status,
                &mut (*a1).status_4228_comp,
            );
        }
        release_itr_sema(v2);
        v6
    }
}

#[no_mangle]
pub extern "C" fn DvrdrvExecCmdAckDmaSendComp(a1: *mut ExecCmdAck) -> i32 {
    unsafe {
        let v3 = match alloc_itr_sema() {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvExecCmdAck : Cannot alloc sema\n\0".as_ptr()));
                return -1;
            }
        };
        dvrdrv_prepare_wait_cmd_comp(v3, (*a1).command, (*a1).timeout);
        (*a1).phase = 1;
        dvrdrv_block_phase();
        let mut v6 = dvrdrv_send_cmd_ack(
            v3,
            (*a1).command,
            (*a1).input_word.as_ptr(),
            (*a1).input_word_count as i32,
            &mut (*a1).status_4220_ack,
            &mut (*a1).ack_status_ack,
            &mut (*a1).status_4228_ack,
        );
        if v6 != 0 {
            rt_imp::printf(core::hint::black_box(b"Phase1 error -> %d\n\0".as_ptr()), v6);
            let v7 = (*a1).command;
            dvrdrv_cancel_wait_cmd_comp(v7);
            dvrdrv_unblock_phase();
            release_itr_sema(v3);
            return v6;
        }
        dvrdrv_unblock_phase();
        (*a1).phase = 2;
        dvrdrv_block_phase();
        dvrdrv_set_dma_direction(1);
        let v8 = (*a1).input_buffer_length as i32;
        let v18: i32 = if v8 & 0x7f != 0 {
            (v8 / 128 + 1) << 7
        } else {
            (*a1).input_buffer_length as i32
        };
        let v9 = (*a1).command as i16;
        let v12: u16 = ((v9 as u16 & 0xf0ff) | 0x200) as u16;
        let mut v13 = [0u16; 65];
        v13[0] = ((v18 as u32 & 0xffff_0000) >> 16) as u16;
        v13[1] = v18 as u16;
        let v10 = alloc_itr_sema().unwrap_or(core::ptr::null_mut());
        dvrdrv_prepare_wait_dma_end(v10, v12);
        let mut v15: u16 = 0;
        let mut ack_status = [0u16; 65];
        let mut v17 = [0u32; 37];
        v6 = dvrdrv_send_cmd_ack(
            v3,
            v12,
            v13.as_ptr(),
            2,
            &mut v15,
            ack_status.as_mut_ptr(),
            v17.as_mut_ptr(),
        );
        let mut cancel_cmd = (*a1).command;
        if v6 == 0 && ack_status[0] == 0 {
            v6 = -1;
            if v18 <= 0 {
                dvrdrv_cancel_wait_dma_end(v12);
            } else {
                dvrdrv_transfer_dma((*a1).input_buffer, v18);
                dvrdrv_wait_dma_end(v10, v12);
            }
            release_itr_sema(v10);
            dvrdrv_unblock_phase();
            let v11 = (*a1).command;
            (*a1).phase = 4;
            let r = dvrdrv_wait_cmd_comp(
                v3,
                v11,
                &mut (*a1).status_4220_comp,
                &mut (*a1).comp_status,
                &mut (*a1).status_4228_comp,
            );
            release_itr_sema(v3);
            return r;
        }
        dvrdrv_cancel_wait_cmd_comp(cancel_cmd);
        dvrdrv_unblock_phase();
        release_itr_sema(v3);
        v6
    }
}

#[no_mangle]
pub extern "C" fn DvrdrvExecCmdAckDmaRecvComp(a1: *mut ExecCmdAck) -> i32 {
    unsafe {
        let v3 = match alloc_itr_sema() {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvExecCmdAck : Cannot alloc sema\n\0".as_ptr()));
                return -1;
            }
        };
        dvrdrv_prepare_wait_cmd_comp(v3, (*a1).command, (*a1).timeout);
        (*a1).phase = 1;
        dvrdrv_block_phase();
        let mut v5 = dvrdrv_send_cmd_ack(
            v3,
            (*a1).command,
            (*a1).input_word.as_ptr(),
            (*a1).input_word_count as i32,
            &mut (*a1).status_4220_ack,
            &mut (*a1).ack_status_ack,
            &mut (*a1).status_4228_ack,
        );
        let mut cancel_cmd = (*a1).command;
        if v5 == 0 {
            dvrdrv_unblock_phase();
            (*a1).phase = 3;
            dvrdrv_block_phase();
            dvrdrv_set_dma_direction(0);
            let v11: u16 = (((*a1).command & 0xf0ff) | 0x300) as u16;
            let v8 = alloc_itr_sema().unwrap_or(core::ptr::null_mut());
            dvrdrv_prepare_wait_dma_end(v8, v11);
            let v12 = [0u16; 65];
            let mut v14: u16 = 0;
            let mut ack_status = [0u16; 65];
            let mut v16 = [0u32; 41];
            v5 = dvrdrv_send_cmd_ack(
                v3,
                v11,
                v12.as_ptr(),
                0,
                &mut v14,
                ack_status.as_mut_ptr(),
                v16.as_mut_ptr(),
            );
            if v5 == 0 && ack_status[0] == 0 {
                let v9 = ((ack_status[1] as i32) << 16) + ack_status[2] as i32;
                (*a1).ack_status_ack2 = v9;
                if v9 <= 0 {
                    dvrdrv_cancel_wait_dma_end(v11);
                } else {
                    dvrdrv_transfer_dma((*a1).output_buffer, v9);
                    dvrdrv_wait_dma_end(v8, v11);
                }
                release_itr_sema(v8);
                dvrdrv_unblock_phase();
                let v10 = (*a1).command;
                (*a1).phase = 4;
                let r = dvrdrv_wait_cmd_comp(
                    v3,
                    v10,
                    &mut (*a1).status_4220_comp,
                    &mut (*a1).comp_status,
                    &mut (*a1).status_4228_comp,
                );
                release_itr_sema(v3);
                return r;
            }
        }
        dvrdrv_cancel_wait_cmd_comp(cancel_cmd);
        dvrdrv_unblock_phase();
        release_itr_sema(v3);
        v5
    }
}

#[no_mangle]
pub extern "C" fn DvrdrvExecCmdAckDma2Comp(a1: *mut ExecCmdAck) -> i32 {
    unsafe {
        let v3 = match alloc_itr_sema() {
            Some(p) => p,
            None => {
                imp::Kprintf(core::hint::black_box(b"DvrdrvExecCmdAck : Cannot alloc sema\n\0".as_ptr()));
                return -1;
            }
        };
        dvrdrv_prepare_wait_cmd_comp(v3, (*a1).command, (*a1).timeout);
        (*a1).phase = 1;
        dvrdrv_block_phase();
        let mut v5 = dvrdrv_send_cmd_ack(
            v3,
            (*a1).command,
            (*a1).input_word.as_ptr(),
            (*a1).input_word_count as i32,
            &mut (*a1).status_4220_ack,
            &mut (*a1).ack_status_ack,
            &mut (*a1).status_4228_ack,
        );
        let mut cancel_cmd = (*a1).command;
        if v5 != 0 {
            dvrdrv_cancel_wait_cmd_comp(cancel_cmd);
            dvrdrv_unblock_phase();
            release_itr_sema(v3);
            return v5;
        }
        dvrdrv_unblock_phase();
        (*a1).phase = 2;
        dvrdrv_block_phase();
        dvrdrv_set_dma_direction(1);
        let v6len = (*a1).input_buffer_length as i32;
        let v20: i32 = if v6len & 0x7f != 0 {
            (v6len / 128 + 1) << 7
        } else {
            v6len
        };
        let v14: u16 = (((*a1).command & 0xf0ff) | 0x200) as u16;
        let mut v15 = [0u16; 65];
        v15[0] = ((v20 as u32 & 0xffff_0000) >> 16) as u16;
        v15[1] = v20 as u16;
        let v8 = alloc_itr_sema().unwrap_or(core::ptr::null_mut());
        dvrdrv_prepare_wait_dma_end(v8, v14);
        let mut v17: u16 = 0;
        let mut ack_status = [0u16; 65];
        let mut v19 = [0u32; 37];
        v5 = dvrdrv_send_cmd_ack(
            v3,
            v14,
            v15.as_ptr(),
            2,
            &mut v17,
            ack_status.as_mut_ptr(),
            v19.as_mut_ptr(),
        );
        if v5 != 0 || ack_status[0] != 0 {
            dvrdrv_cancel_wait_cmd_comp(cancel_cmd);
            dvrdrv_unblock_phase();
            release_itr_sema(v3);
            return v5;
        }
        v5 = -1;
        if v20 <= 0 {
            dvrdrv_cancel_wait_dma_end(v14);
        } else {
            dvrdrv_transfer_dma((*a1).input_buffer, v20);
            dvrdrv_wait_dma_end(v8, v14);
        }
        release_itr_sema(v8);
        dvrdrv_unblock_phase();
        (*a1).phase = 3;
        dvrdrv_block_phase();
        dvrdrv_set_dma_direction(0);
        let v21: u16 = (((*a1).command & 0xf0ff) | 0x300) as u16;
        let v22 = [0u16; 65];
        let v11 = alloc_itr_sema().unwrap_or(core::ptr::null_mut());
        dvrdrv_prepare_wait_dma_end(v11, v21);
        let mut v24: u16 = 0;
        let mut v25 = [0u16; 65];
        let mut v26 = [0u32; 41];
        v5 = dvrdrv_send_cmd_ack(v3, v21, v22.as_ptr(), 0, &mut v24, v25.as_mut_ptr(), v26.as_mut_ptr());
        if v5 == 0 && v25[0] == 0 {
            let v12 = ((v25[1] as i32) << 16) + v25[2] as i32;
            (*a1).ack_status_ack2 = v12;
            if v12 <= 0 {
                dvrdrv_cancel_wait_dma_end(v21);
            } else {
                dvrdrv_transfer_dma((*a1).output_buffer, v12);
                dvrdrv_wait_dma_end(v11, v21);
            }
            release_itr_sema(v11);
            dvrdrv_unblock_phase();
            let v13 = (*a1).command;
            (*a1).phase = 4;
            let r = dvrdrv_wait_cmd_comp(
                v3,
                v13,
                &mut (*a1).status_4220_comp,
                &mut (*a1).comp_status,
                &mut (*a1).status_4228_comp,
            );
            release_itr_sema(v3);
            return r;
        }
        dvrdrv_cancel_wait_cmd_comp(cancel_cmd);
        dvrdrv_unblock_phase();
        release_itr_sema(v3);
        v5
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, _argv: *mut u8) -> i32 {
    if argc >= 0 {
        if dvrdrv_init() != -1 {
            unsafe {
                if imp::RegisterLibraryEntries(exp_pvrdrv_ptr()) == 0 {
                    return MODULE_RESIDENT_END;
                }
            }
        }
        MODULE_NO_RESIDENT_END
    } else {
        unsafe {
            imp::ReleaseLibraryEntries(exp_pvrdrv_ptr());
        }
        if dvrdrv_end() == 0 {
            MODULE_REMOVABLE_END
        } else {
            MODULE_NO_RESIDENT_END
        }
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `pvrdrv` v1.1 export table (defined in asm below).
    static _exp_pvrdrv: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_pvrdrv_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_pvrdrv))
}

// pvrdrv v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_pvrdrv\n",
    "_exp_pvrdrv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"pvrdrv\\0\\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word DvrdrvResetSystem\n",
    ".word DvrdrvEnableIntr\n",
    ".word DvrdrvDisableIntr\n",
    ".word DvrdrvRegisterIntrHandler\n",
    ".word DvrdrvUnregisterIntrHandler\n",
    ".word DvrdrvExecCmdAck\n",
    ".word DvrdrvExecCmdAckComp\n",
    ".word DvrdrvExecCmdAckDmaSendComp\n",
    ".word DvrdrvExecCmdAckDmaRecvComp\n",
    ".word DvrdrvExecCmdAckDma2Comp\n",
    ".word 0\n",
);
