//! `Sec_Checker` IOP daemon (ps2sdk
//! `iop/security/daemon` port, Academic Free License
//! 2.0 upstream): one-shot thread that loops forever
//! calling `McDetectCard2(0, 0)` then sleeping ~60 s
//! (`DelayThread(1000000)` × 0x3c). No export table.
//! The entry enables interrupts, creates the checker
//! thread at `LOWEST_PRIORITY` (126, stack 0x800,
//! TH_C) and returns `thid < 1` (0 = resident-end on
//! success, upstream semantics preserved verbatim).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o sec_checker.irx target/iop/release/prussia_iop_sec_checker`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{CpuEnableIntr, CreateThread, DelayThread, Kprintf, StartThread};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::McDetectCard2;
use prussia_iop_rt::irx_id;

irx_id!("Sec_Checker", 1, 1);

extern "C" fn sec_checker(_arg: *mut c_void) -> ! {
    unsafe {
        Kprintf(b"check card routine start\n\0".as_ptr());
        loop {
            McDetectCard2(0, 0);
            let mut x = 0x3c;
            while x > 0 {
                DelayThread(1_000_000);
                x -= 1;
            }
        }
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        CpuEnableIntr();
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: sec_checker as *const c_void,
            stack_size: 0x800,
            priority: 126, // LOWEST_PRIORITY
        };
        let thid = CreateThread(&param as *const IopThread as *mut c_void);
        let fail = thid < 1;
        if !fail {
            StartThread(thid, core::ptr::null_mut());
        }
        fail as i32
    }
}
