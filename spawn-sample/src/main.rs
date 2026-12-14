#![no_std]
#![no_main]

use core::fmt::Write;

extern crate alloc;
extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

static mut COUNTER: u32 = 0;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[spawn] start");

    let handle = match prussia_kernel::thread::spawn(|| {
        // SAFETY: single spawned thread writes; main reads after join.
        unsafe {
            COUNTER = 40 + 2;
        }
    }) {
        Ok(h) => h,
        Err(e) => {
            let _ = writeln!(out, "[spawn] spawn failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    match handle.join() {
        Ok(()) => {
            let v = unsafe { COUNTER };
            let _ = writeln!(out, "[spawn] joined, counter={}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[spawn] join failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    }
    let _ = writeln!(out, "[spawn] OK");
    prussia_kernel::exit(0);
}
