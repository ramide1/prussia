#![no_std]
#![no_main]

use core::ffi::c_void;
use core::fmt::Write;

extern crate panic_halt;

use prussia_kernel::sema::{Sema, SemaConfig};
use prussia_kernel::thread::{self, Thread};

#[repr(align(16))]
struct WorkerStack([u8; 8192]);

static mut WORKER_STACK: WorkerStack = WorkerStack([0; 8192]);

extern "C" fn worker(arg: *mut c_void) -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[thread_sema] worker running");
    // SAFETY: main passes its live Sema pointer as the start argument and
    // keeps it alive until this thread signals and exits.
    let sema = unsafe { &*(arg as *const Sema) };
    let _ = sema.signal();
    thread::exit_thread()
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let sema = match Sema::create(SemaConfig::signalling()) {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[thread_sema] CreateSema failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(WORKER_STACK)).0 };
    let worker = match Thread::create(worker, stack, 0x50) {
        Ok(t) => t,
        Err(e) => {
            let _ = writeln!(out, "[thread_sema] CreateThread failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    match worker.start(&sema as *const Sema as *mut c_void) {
        Ok(()) => {}
        Err(e) => {
            let _ = writeln!(out, "[thread_sema] StartThread failed: {:?}", e);
            prussia_kernel::exit(3);
        }
    }
    let _ = writeln!(out, "[thread_sema] main waiting");
    match sema.wait() {
        Ok(_) => {
            let _ = writeln!(out, "[thread_sema] main woke: OK");
        }
        Err(e) => {
            let _ = writeln!(out, "[thread_sema] WaitSema failed: {:?}", e);
            prussia_kernel::exit(4);
        }
    }
    prussia_kernel::exit(0);
}
