//! IOP interrupts (`intrman`: `RegisterIntrHandler`/
//! `ReleaseIntrHandler`/`EnableIntr`/`DisableIntr`/`CpuSuspendIntr`/
//! `CpuResumeIntr`), plus the `interrupts::{enable,disable,free}`
//! helpers mirroring the EE `prussia_rt::interrupts` shape.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// IOP interrupt numbers (`IOP_IRQ_*` in intrman.h).
pub mod irq {
    /// VBlank.
    pub const VBLANK: i32 = 0;
    /// SBUS.
    pub const SBUS: i32 = 1;
    /// CDVD.
    pub const CDVD: i32 = 2;
    /// DMA (generic).
    pub const DMA: i32 = 3;
    /// RTC0.
    pub const RTC0: i32 = 4;
    /// RTC1.
    pub const RTC1: i32 = 5;
    /// RTC2.
    pub const RTC2: i32 = 6;
    /// SIO0.
    pub const SIO0: i32 = 7;
    /// SIO1.
    pub const SIO1: i32 = 8;
    /// SPU.
    pub const SPU: i32 = 9;
    /// PIO.
    pub const PIO: i32 = 10;
    /// External vertical blank.
    pub const EVBLANK: i32 = 11;
    /// USB.
    pub const USB: i32 = 20;
}

/// Interrupt handler: C int-returning callback with user arg.
pub type IntrHandler = extern "C" fn(*mut c_void) -> i32;

/// Register an interrupt handler (`RegisterIntrHandler`, intrman
/// ordinal 4). `mode` is passed to the kernel (0 in ps2sdk samples).
pub fn register_handler(irq_no: i32, mode: i32, handler: IntrHandler, arg: *mut c_void) -> Result<()> {
    check(unsafe {
        imp::RegisterIntrHandler(irq_no, mode, handler as *const c_void, arg)
    })
    .map(|_| ())
}

/// Release a registered handler (`ReleaseIntrHandler`, ordinal 5).
pub fn release_handler(irq_no: i32, handler: IntrHandler, arg: *mut c_void) -> Result<()> {
    check(unsafe {
        imp::ReleaseIntrHandler(irq_no, handler as *const c_void, arg)
    })
    .map(|_| ())
}

/// Unmask an interrupt source (`EnableIntr`, ordinal 6).
pub fn enable(irq_no: i32) -> Result<()> {
    check(unsafe { imp::EnableIntr(irq_no) }).map(|_| ())
}

/// Mask an interrupt source (`DisableIntr`, ordinal 7).
pub fn disable(irq_no: i32) -> Result<()> {
    check(unsafe { imp::DisableIntr(irq_no) }).map(|_| ())
}

/// Suspend interrupts (`CpuSuspendIntr`, ordinal 17) and hand out the
/// saved state token; pair with [`resume`]/[`interrupts_free`].
pub fn suspend() -> InInterrupt {
    let mut state: i32 = 0;
    unsafe {
        let _ = imp::CpuSuspendIntr(&mut state);
    }
    InInterrupt::new(state)
}

/// Resume interrupts from `state` (`CpuResumeIntr`, ordinal 18).
pub fn resume(token: InInterrupt) {
    unsafe {
        let _ = imp::CpuResumeIntr(token.state());
    }
}

/// Intrman internal data pointer (`GetIntrmanInternalData`,
/// intrman ordinal 3; opaque layout).
pub fn internal_data() -> *mut c_void {
    unsafe { imp::GetIntrmanInternalData() }
}

/// Invoke `function` in kernel mode (`CpuInvokeInKmode`,
/// intrman ordinal 14). Upstream is variadic; this form passes
/// the single `arg`.
pub fn cpu_invoke_in_kmode(function: *const c_void, arg: *mut c_void) -> i32 {
    unsafe { imp::CpuInvokeInKmode(function, arg) }
}

/// Disable dispatch interrupts for `irq` (`DisableDispatchIntr`,
/// intrman ordinal 15; void upstream).
pub fn disable_dispatch(irq_no: i32) {
    unsafe { imp::DisableDispatchIntr(irq_no) }
}

/// Enable dispatch interrupts for `irq` (`EnableDispatchIntr`,
/// intrman ordinal 16; void upstream).
pub fn enable_dispatch(irq_no: i32) {
    unsafe { imp::EnableDispatchIntr(irq_no) }
}

/// Query the interrupt stack (`QueryIntrStack`, intrman ordinal
/// 24): upstream takes a `void *sp` out-parameter in some builds
/// and returns the stack top; we pass `sp` through and return
/// the kernel result.
pub fn query_intr_stack(sp: *mut c_void) -> i32 {
    unsafe { imp::QueryIntrStack(sp) }
}

/// Catch a pending multi-interrupt (`iCatchMultiIntr`, intrman
/// ordinal 25), callable from interrupt context.
pub fn i_catch_multi_intr() -> i32 {
    unsafe { imp::iCatchMultiIntr() }
}

/// Install the new-context callback (`SetNewCtxCb`, intrman
/// ordinal 28; void upstream, `cb` opaque kernel callback).
pub fn set_new_ctx_cb(cb: *mut c_void) {
    unsafe { imp::SetNewCtxCb(cb) }
}

/// Remove the new-context callback (`ResetNewCtxCb`, ordinal 29).
pub fn reset_new_ctx_cb() {
    unsafe { imp::ResetNewCtxCb() }
}

/// Install the should-preempt callback (`SetShouldPreemptCb`,
/// intrman ordinal 30).
pub fn set_should_preempt_cb(cb: *mut c_void) {
    unsafe { imp::SetShouldPreemptCb(cb) }
}

/// Remove the should-preempt callback (`ResetShouldPreemptCb`,
/// ordinal 31).
pub fn reset_should_preempt_cb() {
    unsafe { imp::ResetShouldPreemptCb() }
}

/// Whether the CPU is currently in an interrupt handler
/// (`QueryIntrContext`, intrman ordinal 23, nonzero = in intr).
pub fn in_interrupt_context() -> bool {
    unsafe { imp::QueryIntrContext() != 0 }
}

/// Run `f` with interrupts suspended, passing it the interrupt token
/// for `i*` kernel calls (`CpuSuspendIntr`/`CpuResumeIntr` pair).
pub fn interrupts_free<R>(f: impl FnOnce(&mut InInterrupt) -> R) -> R {
    let mut token = suspend();
    let r = f(&mut token);
    resume(token);
    r
}
