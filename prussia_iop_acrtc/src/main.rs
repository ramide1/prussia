//! `acrtc` IOP module (ps2sdk `iop/arcade/acrtc` port): arcade RTC/ID
//! test RPC server. Starts a thread that serves RPC `0xFFFF` with
//! commands 1..4: read clock, write clock, read ID (`sceCdRI`), write ID
//! (`sceCdWI`), backed by cdvdman. No export table (upstream has none).
//!
//! Transliteration of `iopmain.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load,
//! not runtime behaviour. On PCSX2 `-elf` the late-loaded entry never
//! executes, so the RPC server is not started there.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CreateThread, DeleteThread, GetThreadId, StartThread};
use prussia_iop_rt::imports::{
    sceCdRI, sceCdReadClock, sceCdWI, sceCdWriteClock, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRpcLoop, sceSifSetRpcQueue, CdClock, SifRpcDataQueue, SifRpcServerData,
};

/// `union acValue` (`sceCdCLOCK rtc` / `u8 id[8]`).
#[repr(C)]
#[derive(Clone, Copy)]
struct AcValue {
    id: [u8; 8],
}

/// `struct acData`.
#[repr(C)]
#[derive(Clone, Copy)]
struct AcData {
    ret: i32,
    data: AcValue,
}

/// Mutable state: the RPC queue/server descriptors and the shared buffer.
struct State {
    qd: SifRpcDataQueue,
    sd: SifRpcServerData,
    buffer: AcData,
}

impl State {
    const fn new() -> Self {
        // SAFETY: all-zero is the valid initial state for the opaque
        // kernel descriptors (they are filled by the SIF calls).
        unsafe {
            State {
                qd: core::mem::zeroed(),
                sd: core::mem::zeroed(),
                buffer: AcData {
                    ret: 0,
                    data: AcValue { id: [0; 8] },
                },
            }
        }
    }
}

static mut STATE: State = State::new();

/// `black_box` accessor for the module state.
#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

/// `iop_thread_t` (thbase.h field order).
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: Option<extern "C" fn(*mut c_void)>,
    stacksize: u32,
    priority: u32,
}

/// `start_thread`.
fn start_thread(
    func: extern "C" fn(*mut c_void),
    size: u32,
    attr: u32,
    prio: u32,
    argp: *mut c_void,
) -> i32 {
    let thread_param = IopThread {
        attr,
        option: 0,
        thread: Some(func),
        stacksize: size,
        priority: prio,
    };
    unsafe {
        let thid = CreateThread(&thread_param as *const IopThread as *mut c_void);
        if thid <= 0 {
            print_msg(b"CreateThread (%d)\n\0", thid);
            return -1;
        }
        let r = StartThread(thid, argp);
        if r != 0 {
            print_msg(b"StartThread (%d)\n\0", r);
            DeleteThread(thid);
            return -1;
        }
    }
    0
}

/// `printf` helper for a message + one integer argument.
unsafe fn print_msg(fmt: &[u8], v: i32) {
    prussia_iop_rt::imports::printf(fmt.as_ptr(), v);
}

/// `sce_actest`: RPC handler.
extern "C" fn sce_actest(fno: i32, data: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let datat = data as *mut AcData;
        let ret: i32;
        match fno {
            1 => {
                ret = sceCdReadClock(core::ptr::addr_of_mut!((*datat).data) as *mut CdClock);
            }
            2 => {
                ret = sceCdWriteClock(core::ptr::addr_of_mut!((*datat).data) as *mut CdClock);
            }
            3 => {
                ret = sceCdRI(
                    (*datat).data.id.as_mut_ptr(),
                    core::ptr::addr_of_mut!((*datat).ret) as *mut u32,
                );
            }
            4 => {
                ret = sceCdWI(
                    (*datat).data.id.as_mut_ptr(),
                    core::ptr::addr_of_mut!((*datat).ret) as *mut u32,
                );
            }
            _ => {
                print_msg(b"sce_hddtest: unrecognized code %x\n\0", fno);
                ret = -1;
            }
        }
        *(data as *mut u32) = ret as u32;
        data
    }
}

/// `sce_hddtest_loop`.
extern "C" fn sce_hddtest_loop(_arg: *mut c_void) {
    unsafe {
        sceSifInitRpc(0);
        let s = st();
        sceSifSetRpcQueue(core::ptr::addr_of_mut!((*s).qd), GetThreadId());
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*s).sd),
            0xFFFF,
            sce_actest,
            core::ptr::addr_of_mut!((*s).buffer) as *mut c_void,
            None,
            core::ptr::null_mut(),
            core::ptr::addr_of_mut!((*s).qd),
        );
        sceSifRpcLoop(core::ptr::addr_of_mut!((*s).qd));
    }
}

/// `int _start(int argc, char **argv)`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut *mut u8) -> i32 {
    // attr 0x2000000 (TH_C), priority 32, stack 0x1000
    (start_thread(sce_hddtest_loop, 0x1000, 0x0200_0000, 32, core::ptr::null_mut()) < 0) as i32
}