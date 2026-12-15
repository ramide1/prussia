//! `Poweroff_Handler` IOP module (ps2sdk `iop/dev9/poweroff`
//! port, Academic Free License 2.0 upstream): chains the CDVD
//! interrupt handler (kernel handler table at IOP `0x480`,
//! slot `IOP_IRQ_CDVD` = 2, upstream TYPE_C encoding) so a
//! power-button press in the CDVD registers
//! (`0xBF402008` bits clear/4) invokes the registered
//! power-button callback, then chains to the previous handler.
//! It also serves the `PWROFF_IRX` (`0x9090900`) RPC: shutdown
//! (run the callback table in reverse, then power-off register
//! writes) and enable-auto-shutoff (installs either the local
//! shutdown callback or the EE-notifying `SendCmd` callback,
//! which wakes the power-off thread to call
//! `POFF_RPC_BUTTON` on the EE-side client).
//!
//! Exports (`poweroff` v1.1): `SetPowerButtonHandler` (4),
//! `AddPowerOffHandler` (5), `RemovePowerOffHandler` (6),
//! `PoweroffShutdown` (7). Entry refuses residency when the
//! exports are already registered, when no CDVD handler is
//! installed ("Run CDVDMAN first"), or when the installed
//! handler is not a C (TYPE_C) handler — exactly upstream.
//! The RPC/power-off threads use upstream parameters
//! (option field = `PWROFF_IRX`, priorities `0x27`, stacks
//! `0x400`/`0x1000`).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! poweroff.irx target/iop/release/prussia_iop_poweroff`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateThread, DelayThread, GetThreadId, Kprintf, RegisterLibraryEntries, SleepThread,
    StartThread, iWakeupThread,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifBindRpc, sceSifCallRpc, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop,
    sceSifSetRpcQueue, IrxExportTable, SifRpcClientData, SifRpcDataQueue, SifRpcFunc,
    SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("Poweroff_Handler", 1, 1);

/// `PWROFF_IRX` RPC service id (pwroff_rpc.h).
const PWROFF_IRX: i32 = 0x9090900;
/// `PWROFF_SHUTDOWN` RPC command.
const PWROFF_SHUTDOWN: i32 = 0x01;
/// `PWROFF_ENABLE_AUTO_SHUTOFF` RPC command.
const PWROFF_ENABLE_AUTO_SHUTOFF: i32 = 0x02;
/// `POFF_RPC_BUTTON` callback command (EE direction).
const POFF_RPC_BUTTON: i32 = 1;
/// Handler-type tag for C handlers (upstream `TYPE_C`).
const TYPE_C: u32 = 1;
/// `IOP_IRQ_CDVD` handler-table slot.
const IOP_IRQ_CDVD: usize = 2;
/// CDVD power-off status register.
const CDVD_PWOFF_REG: u32 = 0xBF40_2008;
/// Power-off control registers written by shutdown.
const PWROFF_REG_LO: u32 = 0xBF40_2016;
const PWROFF_REG_HI: u32 = 0xBF40_2017;
/// Max shutdown callbacks (upstream `MAX_CALLBACKS`).
const MAX_CALLBACKS: usize = 8;
/// Thread priority for both poweroff threads (upstream 0x27).
const THREAD_PRIORITY: u32 = 0x27;

/// Power-button / shutdown callback (`pwoffcb` upstream).
pub type PwoffCb = extern "C" fn(*mut c_void);

/// `struct CallbackEntry` (upstream).
#[derive(Clone, Copy)]
struct CallbackEntry {
    cb: Option<PwoffCb>,
    data: *mut c_void,
}

/// `struct handlerTableEntry` in IOP kernel memory at 0x480.
#[repr(C)]
struct HandlerEntry {
    handler: u32,
    param: *mut c_void,
}

struct Inner {
    old_cd_handler: u32,
    callbacks: [CallbackEntry; MAX_CALLBACKS],
    cmd_data: [u8; 16],
    poweroff_button_cb: Option<PwoffCb>,
    poweroff_button_data: *mut c_void,
    qd: SifRpcDataQueue,
    sd0: SifRpcServerData,
    poweroff_thread_id: i32,
    client: SifRpcClientData,
}

static mut DATA: Inner = Inner {
    old_cd_handler: 0,
    callbacks: [CallbackEntry {
        cb: None,
        data: core::ptr::null_mut(),
    }; MAX_CALLBACKS],
    cmd_data: [0; 16],
    poweroff_button_cb: None,
    poweroff_button_data: core::ptr::null_mut(),
    qd: SifRpcDataQueue::new(),
    sd0: SifRpcServerData::new(),
    poweroff_thread_id: -1,
    client: SifRpcClientData {
        pkt_addr: core::ptr::null_mut(),
        rpc_id: 0,
        sema_id: 0,
        mode: 0,
        command: 0,
        buf: core::ptr::null_mut(),
        cbuf: core::ptr::null_mut(),
        end_function: None,
        end_param: core::ptr::null_mut(),
        server: core::ptr::null_mut(),
    },
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// `Shutdown` (upstream): callbacks in reverse order, then
/// the power-off register writes.
extern "C" fn shutdown_cb(_data: *mut c_void) {
    unsafe {
        let d = data();
        let mut i = MAX_CALLBACKS as i32 - 1;
        while i >= 0 {
            let ent = (*d).callbacks.as_ptr().add(i as usize);
            if let Some(cb) = (*ent).cb {
                cb((*ent).data);
            }
            i -= 1;
        }
        (PWROFF_REG_HI as *mut u8).write_volatile(0);
        (PWROFF_REG_LO as *mut u8).write_volatile(0xF);
    }
}

/// `SendCmd` (upstream): wake the power-off thread (it issues
/// the EE `POFF_RPC_BUTTON` call from thread context).
extern "C" fn send_cmd_cb(_data: *mut c_void) {
    unsafe {
        iWakeupThread((*data()).poweroff_thread_id);
    }
}

/// `PowerOffThread` (upstream).
extern "C" fn poweroff_thread(_arg: *mut c_void) {
    unsafe {
        SleepThread();
        let d = data();
        sceSifCallRpc(
            core::ptr::addr_of_mut!((*d).client),
            POFF_RPC_BUTTON,
            0,
            core::ptr::null(),
            0,
            core::ptr::null_mut(),
            0,
            None,
            core::ptr::null_mut(),
        );
    }
}

/// `InitPowerOffThread` (upstream): create/start the notify
/// thread and bind the EE callback server (spin with
/// `DelayThread(500)`).
#[inline(never)]
fn init_poweroff_thread() {
    unsafe {
        let d = data();
        if (*d).poweroff_thread_id < 0 {
            let param = IopThread {
                attr: 0x0200_0000, // TH_C
                option: PWROFF_IRX as u32,
                func: poweroff_thread as *const c_void,
                stack_size: 0x400,
                priority: THREAD_PRIORITY,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            (*d).poweroff_thread_id = tid;
            StartThread(tid, core::ptr::null_mut());
            (*d).client.server = core::ptr::null_mut();
            while sceSifBindRpc(core::ptr::addr_of_mut!((*d).client), PWROFF_IRX, 0) < 0
                || (*d).client.server.is_null()
            {
                DelayThread(500);
            }
        }
    }
}

/// `myCdHandler` (upstream): power-button interrupt chaining.
extern "C" fn my_cd_handler(param: *mut c_void) -> i32 {
    unsafe {
        let reg = (CDVD_PWOFF_REG as *const u8).read_volatile();
        if (reg & 1) == 0 && (reg & 4) != 0 {
            (CDVD_PWOFF_REG as *mut u8).write_volatile(4);
            let d = data();
            if let Some(cb) = (*d).poweroff_button_cb {
                cb((*d).poweroff_button_data);
            }
        }
        let old: extern "C" fn(*mut c_void) -> i32 =
            core::mem::transmute::<u32, extern "C" fn(*mut c_void) -> i32>((*data()).old_cd_handler);
        old(param)
    }
}

/// `SetPowerButtonHandler` (poweroff ordinal 4).
#[no_mangle]
pub extern "C" fn SetPowerButtonHandler(func: Option<PwoffCb>, param: *mut c_void) {
    unsafe {
        let d = data();
        (*d).poweroff_button_cb = func;
        (*d).poweroff_button_data = param;
    }
}

/// `AddPowerOffHandler` (poweroff ordinal 5).
#[no_mangle]
pub extern "C" fn AddPowerOffHandler(func: Option<PwoffCb>, param: *mut c_void) {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < MAX_CALLBACKS {
            let ent = (*d).callbacks.as_mut_ptr().add(i);
            if (*ent).cb.is_none() {
                (*ent).cb = func;
                (*ent).data = param;
                return;
            }
            i += 1;
        }
        Kprintf(b"Poweroff_Handler: Could not add poweroff callback\n\0".as_ptr());
    }
}

/// `RemovePowerOffHandler` (poweroff ordinal 6).
#[no_mangle]
pub extern "C" fn RemovePowerOffHandler(func: Option<PwoffCb>) {
    unsafe {
        let d = data();
        let mut i = 0usize;
        while i < MAX_CALLBACKS {
            let ent = (*d).callbacks.as_ptr().add(i);
            if (*ent).cb == func {
                break;
            }
            i += 1;
        }
        if i < MAX_CALLBACKS {
            while i < MAX_CALLBACKS - 1 {
                let dst = (*d).callbacks.as_mut_ptr().add(i);
                let src = (*d).callbacks.as_ptr().add(i + 1);
                *dst = *src;
                i += 1;
            }
            let last = (*d).callbacks.as_mut_ptr().add(i);
            (*last).cb = None;
            (*last).data = core::ptr::null_mut();
        }
    }
}

/// `PoweroffShutdown` (poweroff ordinal 7).
#[no_mangle]
pub extern "C" fn PoweroffShutdown() {
    shutdown_cb(core::ptr::null_mut());
}

/// `poweroff_rpc_server` (upstream).
extern "C" fn poweroff_rpc_server(fno: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    match fno {
        PWROFF_SHUTDOWN => {
            shutdown_cb(core::ptr::null_mut());
            core::ptr::null_mut()
        }
        PWROFF_ENABLE_AUTO_SHUTOFF => {
            init_poweroff_thread();
            unsafe {
                let sbuff = data_ as *mut i32;
                if *sbuff != 0 {
                    SetPowerButtonHandler(Some(shutdown_cb), core::ptr::null_mut());
                } else {
                    SetPowerButtonHandler(Some(send_cmd_cb), core::ptr::null_mut());
                }
                *sbuff = 1;
            }
            data_
        }
        _ => core::ptr::null_mut(),
    }
}

/// `poweroff_rpc_Thread` (upstream).
extern "C" fn poweroff_rpc_thread(_param: *mut c_void) {
    unsafe {
        let d = data();
        sceSifInitRpc(0);
        let qd = core::ptr::addr_of_mut!((*d).qd);
        sceSifSetRpcQueue(qd, GetThreadId());
        let handler: SifRpcFunc = poweroff_rpc_server;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*d).sd0),
            PWROFF_IRX,
            handler,
            (*d).cmd_data.as_mut_ptr() as *mut c_void,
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
    /// `poweroff` v1.1 export table (defined in asm below).
    static _exp_poweroff: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_poweroff))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            Kprintf(b"Poweroff_Handler: Poweroff already registered\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        SetPowerButtonHandler(Some(shutdown_cb), core::ptr::null_mut());

        // Kernel handler table lives at IOP 0x480 (upstream).
        let handlers = 0x480usize as *mut HandlerEntry;
        let cdvd_entry = handlers.add(IOP_IRQ_CDVD);
        if (*cdvd_entry).handler == 0 {
            Kprintf(b"Poweroff_Handler: No CDROM handler. Run CDVDMAN first\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        if ((*cdvd_entry).handler & 3) != TYPE_C {
            Kprintf(b"Poweroff_Handler: Cannot chain to non-C handler\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        (*data()).old_cd_handler = (*cdvd_entry).handler & !3;
        (*cdvd_entry).handler = (my_cd_handler as usize as u32) | TYPE_C;

        let d = data();
        let mut i = 0usize;
        while i < MAX_CALLBACKS {
            let ent = (*d).callbacks.as_mut_ptr().add(i);
            (*ent).cb = None;
            (*ent).data = core::ptr::null_mut();
            i += 1;
        }

        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: PWROFF_IRX as u32,
            func: poweroff_rpc_thread as *const c_void,
            stack_size: 0x1000,
            priority: THREAD_PRIORITY,
        };
        let pid = CreateThread(&param as *const IopThread as *mut c_void);
        if pid > 0 {
            let r = StartThread(pid, core::ptr::null_mut());
            if r < 0 {
                Kprintf(b"Poweroff_Handler: StartThread failed (%d)\n\0".as_ptr(), r);
                return MODULE_NO_RESIDENT_END;
            }
        } else {
            Kprintf(b"Poweroff_Handler: CreateThread failed (%d)\n\0".as_ptr(), pid);
            return MODULE_NO_RESIDENT_END;
        }
        Kprintf(b"Poweroff_Handler: Poweroff installed\n\0".as_ptr());
    }
    MODULE_RESIDENT_END
}

// poweroff v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_poweroff\n",
    "_exp_poweroff:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"poweroff\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word SetPowerButtonHandler\n",
    ".word AddPowerOffHandler\n",
    ".word RemovePowerOffHandler\n",
    ".word PoweroffShutdown\n",
    ".word 0\n",
);
