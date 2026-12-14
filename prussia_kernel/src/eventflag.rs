//! EE event flags (`CreateEventFlag` family).
//!
//! ps2sdk's EE headers expose only create/delete/set; waiting is done
//! with semaphores in EE programs (there is no EE `WaitEventFlag`
//! wrapper in ps2sdk). This mirrors that surface.

use crate::syscall::*;
use crate::{check, InInterrupt, Result};

/// Attributes for [`EventFlag::create`]: single-waiter mode.
pub const ATTR_SINGLE: u32 = 0x1;
/// Attributes: multi-waiter mode.
pub const ATTR_MULTI: u32 = 0x2;

/// Creation parameters (`iop_event_t`-shaped input struct, 12 bytes;
/// the EE kernel consumes the same field layout).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct EventFlagConfig {
    /// Attributes (`ATTR_SINGLE`/`ATTR_MULTI`).
    pub attr: u32,
    /// Option word (unused by the kernel for EE eventflags).
    pub option: u32,
    /// Initial bits.
    pub bits: u32,
}

const _: () = assert!(core::mem::size_of::<EventFlagConfig>() == 12);

/// An EE event flag. Dropping deletes it.
pub struct EventFlag {
    id: i32,
}

impl EventFlag {
    /// Create an event flag with the given config.
    pub fn create(config: EventFlagConfig) -> Result<Self> {
        let mut cfg = config;
        let id = unsafe { syscall1(NR_CREATE_EVENT_FLAG, &mut cfg as *mut EventFlagConfig as i32) };
        check(id).map(|id| Self { id })
    }

    /// Raw event flag id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Set bits (`SetEventFlag`).
    pub fn set(&self, bits: u32) -> Result<i32> {
        check(unsafe { syscall2(NR_SET_EVENT_FLAG, self.id, bits as i32) })
    }

    /// `iSetEventFlag`: from interrupt context.
    pub fn i_set(&self, _token: &InInterrupt, bits: u32) -> Result<i32> {
        check(unsafe { syscall2(NR_I_SET_EVENT_FLAG, self.id, bits as i32) })
    }
}

impl Drop for EventFlag {
    fn drop(&mut self) {
        unsafe { syscall1(NR_DELETE_EVENT_FLAG, self.id) };
    }
}
