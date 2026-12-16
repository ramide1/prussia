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

/// SBUS interrupt handler (`void (*)(int cause)`), raw kernel
/// registration (`AddSbusIntcHandler`): unlike INTC/DMAC there
/// is no user argument or chaining slot in the kernel ABI.
pub type SbusHandler = extern "C" fn(i32);

/// Register an SBUS interrupt handler (`AddSbusIntcHandler`).
pub fn add_sbus_intc_handler(cause: i32, handler: SbusHandler) -> Result<i32> {
    check(unsafe { syscall2(NR_ADD_SBUS_INTC_HANDLER, cause, handler as usize as i32) })
}

/// Remove an SBUS interrupt handler (`RemoveSbusIntcHandler`).
pub fn remove_sbus_intc_handler(cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_REMOVE_SBUS_INTC_HANDLER, cause) })
}

/// Signal an interrupt to the IOP (`Interrupt2Iop`).
pub fn interrupt2_iop(cause: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_INTERRUPT2_IOP, cause) })
}

/// Replace a kernel syscall handler (`SetSyscall`/`setup`):
/// patches the BIOS syscall table entry for `syscall_no` to
/// point at `handler`. Upstream returns void.
pub fn set_syscall(syscall_no: i32, handler: usize) {
    unsafe { syscall2(NR_SET_SYSCALL, syscall_no, handler as i32) };
}

/// Enter PS mode (`PSMode` syscall 0x7d; DESR/PSX-related kernel
/// mode switch). Upstream returns void.
pub fn ps_mode() {
    unsafe { syscall0(NR_PS_MODE) };
}

// ---------------------------------------------------------------------
// Kernel table introspection (ps2sdk `ee/kernel/src/getkernel.c`,
// Academic Free License 2.0): reads the BIOS syscall/exception/
// interrupt handler tables directly, in kernel opmode with
// interrupts off, exactly like the C originals.

static mut SYSCALL_TABLE: usize = 0;

fn kread32(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn syscall_table() -> usize {
    let cached = unsafe { *core::ptr::addr_of!(SYSCALL_TABLE) };
    if cached != 0 {
        return cached;
    }
    let table = prussia_rt::interrupts::free(|| {
        let oldop = crate::ee_set_opmode(0);
        let p0 = kread32(0x8000_02f0);
        let p2 = kread32(0x8000_02f8);
        crate::ee_set_opmode(oldop);
        ((p0 << 16) | (p2 & 0xffff)) as usize
    });
    unsafe { *core::ptr::addr_of_mut!(SYSCALL_TABLE) = table };
    table
}

/// Address of an EE syscall handler (`GetSyscallHandler`); 0 if the
/// table is unavailable or the number is negative (upstream indexes
/// the table unchecked; the negative guard is our safety deviation).
pub fn get_syscall_handler(syscall_no: i32) -> usize {
    if syscall_no < 0 {
        return 0;
    }
    let table = syscall_table();
    if table == 0 {
        return 0;
    }
    prussia_rt::interrupts::free(|| {
        let oldop = crate::ee_set_opmode(0);
        let addr = kread32(table + syscall_no as usize * 4) as usize;
        crate::ee_set_opmode(oldop);
        addr
    })
}

/// Deprecated alias of [`get_syscall_handler`] (`GetSyscall`).
pub fn get_syscall(syscall_no: i32) -> usize {
    get_syscall_handler(syscall_no)
}

/// Entry address of a syscall handler (`GetEntryAddress`):
/// alias of [`get_syscall_handler`].
pub fn get_entry_address(syscall_no: i32) -> usize {
    get_syscall_handler(syscall_no)
}

/// Address of an EE exception handler (`GetExceptionHandler`, causes
/// 1..=15); 0 outside that range or if the table is unavailable.
pub fn get_exception_handler(ex_cause_no: i32) -> usize {
    if !(1..=15).contains(&ex_cause_no) {
        return 0;
    }
    let addr = get_syscall_handler(13); // SetVTLBRefillHandler
    if addr == 0 {
        return 0;
    }
    prussia_rt::interrupts::free(|| {
        let oldop = crate::ee_set_opmode(0);
        let lo16 = kread32(addr + 0x20) as u16 as usize;
        let hi16 = kread32(addr + 0x14) as u16 as usize;
        let table = (hi16 << 16) | lo16;
        let ret = kread32(table + ex_cause_no as usize * 4) as usize;
        crate::ee_set_opmode(oldop);
        ret
    })
}

/// Address of an EE interrupt handler (`GetInterruptHandler`,
/// interrupt numbers 0..=7); 0 outside that range or if the table
/// is unavailable.
pub fn get_interrupt_handler(intr_cause_no: i32) -> usize {
    if !(0..=7).contains(&intr_cause_no) {
        return 0;
    }
    let addr = get_syscall_handler(15); // SetVInterruptHandler
    if addr == 0 {
        return 0;
    }
    prussia_rt::interrupts::free(|| {
        let oldop = crate::ee_set_opmode(0);
        let hi16 = kread32(addr + 0x10) as u16 as usize;
        let lo16 = kread32(addr + 0x1c) as u16 as usize;
        let table = (hi16 << 16) | lo16;
        let ret = kread32(table + intr_cause_no as usize * 4) as usize;
        crate::ee_set_opmode(oldop);
        ret
    })
}
