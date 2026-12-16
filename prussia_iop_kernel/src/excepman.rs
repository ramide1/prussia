//! IOP exception handlers (`excepman`: `RegisterExceptionHandler`
//! family). Handlers are `exception_handler_struct_t` nodes
//! whose trailing `funccode[]` holds the handler machine code
//! (the kernel calls through it with the register frame in
//! `$a0`); the struct is therefore only ever built as raw
//! memory by the caller — this module exposes the registration
//! calls over opaque pointers, exactly like the C API.

use crate::imports as imp;
use crate::Result;
use core::ffi::c_void;

/// `exception_handler_struct_t` header (excepman.h): the
/// handler code itself is the flexible `funccode[]` tail.
#[repr(C)]
pub struct ExceptionHandler {
    /// Next handler in the per-exception chain.
    pub next: *mut ExceptionHandler,
    /// Info word (kernel-managed).
    pub info: i32,
}

/// Exception numbers (`IOP_EXCEPTION_*` in excepman.h).
pub mod exception {
    /// Interrupt.
    pub const INTERRUPT: i32 = 0;
    /// TLB modification.
    pub const TBLMOD: i32 = 1;
    /// TLB load miss.
    pub const TLBLOAD: i32 = 2;
    /// TLB store miss.
    pub const TLBSTORE: i32 = 3;
    /// Address error (load/store).
    pub const ADEL: i32 = 4;
    /// Address error (store).
    pub const ADES: i32 = 5;
    /// Bus error (instruction fetch).
    pub const IBE: i32 = 6;
    /// Bus error (data).
    pub const DBE: i32 = 7;
    /// Syscall.
    pub const SYSCALL: i32 = 8;
    /// Breakpoint.
    pub const BREAK: i32 = 9;
    /// Reserved (RI).
    pub const RI: i32 = 10;
    /// Coprocessor unusable.
    pub const CPU: i32 = 11;
    /// Overflow.
    pub const OVF: i32 = 12;
    /// Trap.
    pub const TRAP: i32 = 13;
    /// FPE (reserved on IOP).
    pub const FPE: i32 = 14;
    /// Hardware debug breakpoint.
    pub const HDB: i32 = 15;
}

/// Exception handlers table pointer (`GetExHandlersTable`,
/// excepman ordinal 3; opaque layout).
pub fn handlers_table() -> *mut c_void {
    unsafe { imp::GetExHandlersTable() }
}

/// Register an exception handler (`RegisterExceptionHandler`,
/// ordinal 4; priority 2 upstream).
///
/// # Safety
/// `handler` must point to a valid `ExceptionHandler` whose
/// `funccode` tail stays alive and executable while registered.
pub unsafe fn register_exception_handler(exception: i32, handler: *mut ExceptionHandler) -> Result<()> {
    crate::check(imp::RegisterExceptionHandler(exception, handler as *mut c_void)).map(|_| ())
}

/// Register with explicit priority (`RegisterPriorityExceptionHandler`,
/// ordinal 5; lower runs first upstream).
///
/// # Safety
/// Same requirements as [`register_exception_handler`].
pub unsafe fn register_priority_exception_handler(
    exception: i32,
    priority: i32,
    handler: *mut ExceptionHandler,
) -> Result<()> {
    crate::check(imp::RegisterPriorityExceptionHandler(exception, priority, handler as *mut c_void))
        .map(|_| ())
}

/// Register the default handler (all exceptions).
///
/// # Safety
/// Same requirements as [`register_exception_handler`].
pub unsafe fn register_default_exception_handler(handler: *mut ExceptionHandler) -> Result<()> {
    crate::check(imp::RegisterDefaultExceptionHandler(handler as *mut c_void)).map(|_| ())
}

/// Release a registered handler (`ReleaseExceptionHandler`, 7).
///
/// # Safety
/// `handler` must be currently registered for `exception`.
pub unsafe fn release_exception_handler(exception: i32, handler: *mut ExceptionHandler) -> Result<()> {
    crate::check(imp::ReleaseExceptionHandler(exception, handler as *mut c_void)).map(|_| ())
}

/// Release the default handler (`ReleaseDefaultExceptionHandler`, 8).
///
/// # Safety
/// `handler` must be the currently registered default handler.
pub unsafe fn release_default_exception_handler(handler: *mut ExceptionHandler) -> Result<()> {
    crate::check(imp::ReleaseDefaultExceptionHandler(handler as *mut c_void)).map(|_| ())
}
