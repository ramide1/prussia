//! `poffsim` IOP module (ps2sdk `iop/cdvd/poffsim` port):
//! simulates the CDVD power-off callback for systems that do
//! not support it (DTL-T `POWEROFF` equivalent). Loading it
//! arms a one-shot kernel alarm (~0x90000 sysclock ticks);
//! when it fires, the alarm callback sets the cdvdman
//! interrupt eventflag bits 4 and 0x10 and invokes the
//! callback (+userdata) previously registered with
//! `sceCdPOffCallback` — retrieved at load time through the
//! `sceCdSC(-26)` query when the cdvdman version word allows
//! (upstream >= 0x222, ours reports 2.38). The module then
//! returns `MODULE_NO_RESIDENT_END` like upstream (the alarm
//! callback lives in the freed module text — upstream quirk
//! preserved verbatim).
//!
//! Module name/version: upstream carries no `IRX_ID` in
//! `poweroff.c`; the version word here (1.0) is a placeholder.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! poffsim.irx target/iop/release/prussia_iop_poffsim`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    iSetEventFlag, iSignalSema, CreateSema, DeleteSema, Kprintf, SetAlarm, SysClock, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::sceCdSC;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END};

irx_id!("poffsim", 1, 0);

/// Alarm/sim state (`struct poffemu_param_stru` upstream).
struct PoffParam {
    intr_efid: i32,
    cb: u32,
    cbarg: u32,
    sema_id: i32,
}

static mut PARAM: PoffParam = PoffParam {
    intr_efid: 0,
    cb: 0,
    cbarg: 0,
    sema_id: -1,
};

#[inline(never)]
fn param_ptr() -> *mut PoffParam {
    core::hint::black_box(core::ptr::addr_of_mut!(PARAM))
}

extern "C" fn poff_emu(userdata: *mut c_void) -> u32 {
    unsafe {
        let arg = userdata as *mut PoffParam;
        Kprintf(b"PowerOff Simulation Start\n\0".as_ptr());
        iSetEventFlag((*arg).intr_efid, 4);
        iSetEventFlag((*arg).intr_efid, 0x10);
        if (*arg).cb != 0 {
            let cb: extern "C" fn(*mut c_void) =
                core::mem::transmute::<u32, extern "C" fn(*mut c_void)>((*arg).cb);
            cb((*arg).cbarg as *mut c_void);
        }
        iSignalSema((*arg).sema_id);
    }
    0
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let p = param_ptr();
        let sp = IopSema {
            attr: 1,
            initial: 0,
            max: 1,
            option: 0,
        };
        (*p).sema_id = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        let mut unused: i32 = 0;
        (*p).intr_efid = sceCdSC(-11, &mut unused);
        (*p).cb = 0;
        if (sceCdSC(-9, &mut unused) as u32) < 0x222 {
            Kprintf(
                b"This cdvdman.irx doesn't support the simulation of PowerOff_Callback of IOP\n\0"
                    .as_ptr(),
            );
        } else {
            let r = sceCdSC(-26, &mut (*p).cb as *mut u32 as *mut i32);
            (*p).cbarg = r as u32;
        }
        let t = SysClock { lo: 0x90000, hi: 0 };
        SetAlarm(&t, poff_emu, p as *mut c_void);
        WaitSema((*p).sema_id);
        DeleteSema((*p).sema_id);
    }
    MODULE_NO_RESIDENT_END
}
