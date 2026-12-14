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

/// Run `f` with interrupts suspended, passing it the interrupt token
/// for `i*` kernel calls (`CpuSuspendIntr`/`CpuResumeIntr` pair).
pub fn interrupts_free<R>(f: impl FnOnce(&mut InInterrupt) -> R) -> R {
    let mut token = suspend();
    let r = f(&mut token);
    resume(token);
    r
}
