//! C `exit`/`atexit`/`abort` subset.
//!
//! `atexit` registers cleanup handlers (max
//! [`ATEXIT_MAX`]); `exit` runs them in LIFO order and then
//! terminates the program through the EE kernel
//! (`KExit`); `abort` terminates immediately (code 134)
//! without running handlers, per C semantics.
//!
//! Deviations: `prussia_rt` has no crtbegin/crtend, so
//! `__attribute__((constructor))`/`(destructor)` functions
//! (upstream `exit_lifecycle` sample's init path) never run
//! on a Prussia binary — registration must happen explicitly
//! from `main`. Rust `main`s that call
//! `prussia_kernel::exit` directly bypass these handlers;
//! C-ABI code linked against this crate gets the standard
//! behaviour through `exit`.

/// Maximum number of registered `atexit` handlers.
pub const ATEXIT_MAX: usize = 32;

static mut ATEXIT_HANDLERS: [Option<extern "C" fn()>; ATEXIT_MAX] = [None; ATEXIT_MAX];
static mut ATEXIT_COUNT: usize = 0;

/// Register `f` to run at `exit` (LIFO). Returns 0 on
/// success, -1 when the table is full or `f` is null.
#[no_mangle]
pub extern "C" fn atexit(f: extern "C" fn()) -> i32 {
    prussia_rt::interrupts::free(|| unsafe {
        if ATEXIT_COUNT >= ATEXIT_MAX {
            return -1;
        }
        ATEXIT_HANDLERS[ATEXIT_COUNT] = Some(f);
        ATEXIT_COUNT += 1;
        0
    })
}

/// Run registered handlers in LIFO order and clear the
/// table (a second call does nothing, as handlers are
/// consumed). Called by [`exit`] before termination.
pub fn run_atexit_handlers() {
    loop {
        let handler = prussia_rt::interrupts::free(|| unsafe {
            if ATEXIT_COUNT == 0 {
                None
            } else {
                ATEXIT_COUNT -= 1;
                ATEXIT_HANDLERS[ATEXIT_COUNT].take()
            }
        });
        match handler {
            Some(f) => f(),
            None => break,
        }
    }
}

/// C `exit`: flush stdio, run `atexit` handlers, then exit
/// the program with `code` through the EE kernel.
#[no_mangle]
pub extern "C" fn exit(code: i32) -> ! {
    crate::stdio::fflush(core::ptr::null_mut());
    run_atexit_handlers();
    prussia_kernel::exit(code)
}

/// C `abort`: terminate immediately (exit code 134) without
/// running `atexit` handlers.
#[no_mangle]
pub extern "C" fn abort() -> ! {
    prussia_kernel::exit(134)
}
