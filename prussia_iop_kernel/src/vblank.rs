//! IOP vertical-blank callbacks (`vblank` import group,
//! `RegisterVblankHandler`/`ReleaseVblankHandler` ordinals 8/9
//! in `prussia_iop_rt::imports`). Handlers run in interrupt
//! context at the start or end of each vblank, in priority
//! order. First homebrew consumer: `prussia_iop_padman`
//! (start/end handlers at priority 16).

use crate::{check, Result};
use core::ffi::c_void;
use prussia_iop_rt::imports as rt_imp;

/// Vblank phase: handler fires at the start of vblank.
pub const VBLANK_START: i32 = 0;
/// Vblank phase: handler fires at the end of vblank.
pub const VBLANK_END: i32 = 1;

/// Vblank handler: C int-returning callback with user arg,
/// invoked in interrupt context.
pub type VblankHandler = extern "C" fn(*mut c_void) -> i32;

/// Block until the next vblank start (`WaitVblankStart`,
/// vblank ordinal 4).
pub fn wait_start() {
    unsafe { rt_imp::WaitVblankStart() }
}

/// Block until the end of the current vblank (`WaitVblankEnd`,
/// vblank ordinal 5).
pub fn wait_end() {
    unsafe { rt_imp::WaitVblankEnd() }
}

/// Block until the next vblank (full cycle, `WaitVblank`,
/// vblank ordinal 6).
pub fn wait() {
    unsafe { rt_imp::WaitVblank() }
}

/// Block until vblank ends (`WaitNonVblank`, vblank ordinal 7).
pub fn wait_non_vblank() {
    unsafe { rt_imp::WaitNonVblank() }
}

/// Register a vblank handler (`RegisterVblankHandler`,
/// vblank ordinal 8). `startend` is [`VBLANK_START`] or
/// [`VBLANK_END`]; lower priority values run first.
pub fn register_handler(
    startend: i32,
    priority: i32,
    handler: VblankHandler,
    arg: *mut c_void,
) -> Result<()> {
    check(unsafe { rt_imp::RegisterVblankHandler(startend, priority, handler, arg) })
        .map(|_| ())
}

/// Release a previously registered handler
/// (`ReleaseVblankHandler`, vblank ordinal 9). The kernel
/// returns nonzero until the handler is gone, so callers that
/// must guarantee removal retry while it errors (padman's
/// shutdown path does exactly that).
pub fn release_handler(startend: i32, handler: VblankHandler) -> Result<()> {
    check(unsafe { rt_imp::ReleaseVblankHandler(startend, handler) }).map(|_| ())
}
