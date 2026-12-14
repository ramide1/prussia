//! Per-thread errno: 16-slot table indexed by kernel thread id
//! (ps2sdk libcglue keeps a single global; per-thread is safer for
//! the threaded samples and costs nothing here).

use core::sync::atomic::{AtomicI32, Ordering};

static ERRNO_TABLE: [AtomicI32; 16] = [const { AtomicI32::new(0) }; 16];

fn slot() -> usize {
    (prussia_kernel::thread::current_id() as u32 & 15) as usize
}

/// Current thread's errno value.
pub fn get() -> i32 {
    ERRNO_TABLE[slot()].load(Ordering::SeqCst)
}

/// Set current thread's errno value.
pub fn set(code: i32) {
    ERRNO_TABLE[slot()].store(code, Ordering::SeqCst);
}

/// Address of current thread's errno (newlib `__errno_location` ABI).
#[no_mangle]
pub extern "C" fn __errno_location() -> *mut i32 {
    let s = slot();
    // SAFETY: table is static for the program lifetime; newlib-style
    // callers use the pointer only for load/store of one i32.
    unsafe { &*(&ERRNO_TABLE[s] as *const AtomicI32 as *const i32) as *const i32 as *mut i32 }
}
