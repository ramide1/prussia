//! Interrupt enables and INTC/DMAC handler registration.
//!
//! Causes/channels are plain `i32`s matching ps2sdk's `INTC_*` / `DMAC_*`
//! enums (GS=0, SBUS=1, VBLANK_S=2, VBLANK_E=3, VIF0=4, VIF1=5, VU0=6,
//! VU1=7, IPU=8, TIM0=9, TIM1=10, TIM2=11, SFIFO=13, VU0WD=14;
//! DMAC: VIF0=0, VIF1=1, GIF=2, FROM_IPU=3, TO_IPU=4, SIF0=5, SIF1=6,
//! SIF2=7, FROM_SPR=8, TO_SPR=9).

use crate::syscall::*;
use crate::{check, InInterrupt, Result};

/// Enable an INTC source (`_EnableIntc`).
pub fn enable_intc(cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_ENABLE_INTC, cause) })
}

/// Disable an INTC source (`_DisableIntc`).
pub fn disable_intc(cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_DISABLE_INTC, cause) })
}

/// `iEnableIntc`: from interrupt context.
pub fn i_enable_intc(_token: &InInterrupt, cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_ENABLE_INTC, cause) })
}

/// `iDisableIntc`: from interrupt context.
pub fn i_disable_intc(_token: &InInterrupt, cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_DISABLE_INTC, cause) })
}

/// Enable a DMAC channel interrupt (`_EnableDmac`).
pub fn enable_dmac(channel: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_ENABLE_DMAC, channel) })
}

/// Disable a DMAC channel interrupt (`_DisableDmac`).
pub fn disable_dmac(channel: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_DISABLE_DMAC, channel) })
}

/// `iEnableDmac`: from interrupt context.
pub fn i_enable_dmac(_token: &InInterrupt, channel: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_ENABLE_DMAC, channel) })
}

/// `iDisableDmac`: from interrupt context.
pub fn i_disable_dmac(_token: &InInterrupt, channel: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_DISABLE_DMAC, channel) })
}

/// Safe INTC handler: cause plus the user argument from registration.
pub type IntcHandler = fn(&mut InInterrupt, cause: i32, user: *mut core::ffi::c_void) -> i32;

/// Registration handle for an INTC handler; pass to [`remove_intc_handler`].
#[derive(Clone, Copy)]
pub struct IntcHandlerRegistration {
    /// INTC cause.
    pub cause: i32,
    /// Kernel handler id.
    pub handler_id: i32,
    /// Trampoline slot (bookkeeping for removal).
    pub slot: usize,
}

const SLOTS: usize = 8;

#[derive(Clone, Copy)]
struct IntcSlot {
    handler: Option<IntcHandler>,
    user: *mut core::ffi::c_void,
}

// SAFETY: slots are only touched inside `prussia_rt::interrupts::free`.
static mut INTC_SLOTS: [IntcSlot; SLOTS] = [IntcSlot {
    handler: None,
    user: core::ptr::null_mut(),
}; SLOTS];

extern "C" fn intc_trampoline(cause: i32, arg: *mut core::ffi::c_void, _addr: *mut core::ffi::c_void) -> i32 {
    let idx = arg as usize;
    if idx >= SLOTS {
        return 0;
    }
    // SAFETY: handler+user were stored before registration under
    // interrupts::free and the slot stays valid until removal, which
    // unregisters from the kernel first (same discipline).
    let (handler, user) = unsafe {
        match INTC_SLOTS[idx].handler {
            Some(h) => (h, INTC_SLOTS[idx].user),
            None => return 0,
        }
    };
    let mut token = InInterrupt::new();
    handler(&mut token, cause, user)
}

/// Register a safe INTC handler (`AddIntcHandler2` under the hood).
/// `next` chains after existing handlers on this cause (0 = head, as in
/// ps2sdk usage). The handler stays registered until
/// [`remove_intc_handler`]; `user` is passed through verbatim.
pub fn add_intc_handler(cause: i32, handler: IntcHandler, next: i32, user: *mut core::ffi::c_void) -> Result<IntcHandlerRegistration> {
    let mut slot = usize::MAX;
    prussia_rt::interrupts::free(|| {
        for (i, s) in unsafe { INTC_SLOTS.iter_mut() }.enumerate() {
            if s.handler.is_none() {
                s.handler = Some(handler);
                s.user = user;
                slot = i;
                break;
            }
        }
    });
    if slot == usize::MAX {
        return Err(crate::KernelError(-1));
    }
    let id = unsafe {
        syscall4(
            NR_ADD_INTC_HANDLER,
            cause,
            intc_trampoline as usize as i32,
            next,
            slot as i32,
        )
    };
    match check(id) {
        Ok(id) => Ok(IntcHandlerRegistration {
            cause,
            handler_id: id,
            slot,
        }),
        Err(e) => {
            prussia_rt::interrupts::free(|| unsafe {
                INTC_SLOTS[slot].handler = None;
            });
            Err(e)
        }
    }
}

/// Remove an INTC handler previously returned by [`add_intc_handler`].
pub fn remove_intc_handler(reg: IntcHandlerRegistration) -> Result<i32> {
    let ret = check(unsafe { syscall2(NR_REMOVE_INTC_HANDLER, reg.cause, reg.handler_id) })?;
    if reg.slot < SLOTS {
        prussia_rt::interrupts::free(|| unsafe {
            INTC_SLOTS[reg.slot].handler = None;
        });
    }
    Ok(ret)
}

/// Safe DMAC handler: channel plus the user argument from registration.
pub type DmacHandler = fn(&mut InInterrupt, channel: i32, user: *mut core::ffi::c_void) -> i32;

/// Registration handle for a DMAC handler.
#[derive(Clone, Copy)]
pub struct DmacHandlerRegistration {
    /// DMAC channel.
    pub channel: i32,
    /// Kernel handler id.
    pub handler_id: i32,
    /// Trampoline slot (bookkeeping for removal).
    pub slot: usize,
}

#[derive(Clone, Copy)]
struct DmacSlot {
    handler: Option<DmacHandler>,
    user: *mut core::ffi::c_void,
}

static mut DMAC_SLOTS: [DmacSlot; SLOTS] = [DmacSlot {
    handler: None,
    user: core::ptr::null_mut(),
}; SLOTS];

extern "C" fn dmac_trampoline(channel: i32, arg: *mut core::ffi::c_void, _addr: *mut core::ffi::c_void) -> i32 {
    let idx = arg as usize;
    if idx >= SLOTS {
        return 0;
    }
    let (handler, user) = unsafe {
        match DMAC_SLOTS[idx].handler {
            Some(h) => (h, DMAC_SLOTS[idx].user),
            None => return 0,
        }
    };
    let mut token = InInterrupt::new();
    handler(&mut token, channel, user)
}

/// Register a safe DMAC handler (`AddDmacHandler2` under the hood).
pub fn add_dmac_handler(channel: i32, handler: DmacHandler, next: i32, user: *mut core::ffi::c_void) -> Result<DmacHandlerRegistration> {
    let mut slot = usize::MAX;
    prussia_rt::interrupts::free(|| {
        for (i, s) in unsafe { DMAC_SLOTS.iter_mut() }.enumerate() {
            if s.handler.is_none() {
                s.handler = Some(handler);
                s.user = user;
                slot = i;
                break;
            }
        }
    });
    if slot == usize::MAX {
        return Err(crate::KernelError(-1));
    }
    let id = unsafe {
        syscall4(
            NR_ADD_DMAC_HANDLER,
            channel,
            dmac_trampoline as usize as i32,
            next,
            slot as i32,
        )
    };
    match check(id) {
        Ok(id) => Ok(DmacHandlerRegistration {
            channel,
            handler_id: id,
            slot,
        }),
        Err(e) => {
            prussia_rt::interrupts::free(|| unsafe {
                DMAC_SLOTS[slot].handler = None;
            });
            Err(e)
        }
    }
}

/// Remove a DMAC handler previously returned by [`add_dmac_handler`].
pub fn remove_dmac_handler(reg: DmacHandlerRegistration) -> Result<i32> {
    let ret = check(unsafe { syscall2(NR_REMOVE_DMAC_HANDLER, reg.channel, reg.handler_id) })?;
    if reg.slot < SLOTS {
        prussia_rt::interrupts::free(|| unsafe {
            DMAC_SLOTS[reg.slot].handler = None;
        });
    }
    Ok(ret)
}
