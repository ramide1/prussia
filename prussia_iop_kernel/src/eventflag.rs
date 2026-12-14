//! IOP eventflags (`thevent`: `CreateEventFlag`/`SetEventFlag`/
//! `WaitEventFlag`/`PollEventFlag`/`ClearEventFlag` + `i*` variants).
//! Layout mirrors `iop_event_t` in ps2sdk's `thevent.h`.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};

/// Eventflag attribute (`EA_SINGLE`): only one thread may wait.
pub const EA_SINGLE: u32 = 0;
/// Eventflag attribute (`EA_MULTI`): multiple threads may wait.
pub const EA_MULTI: u32 = 2;

/// Wait mode (`WEF_AND`): wait until all `bits` are set.
pub const WEF_AND: i32 = 0;
/// Wait mode (`WEF_OR`): wait until any of `bits` is set.
pub const WEF_OR: i32 = 1;
/// Wait-mode modifier (`WEF_CLEAR`): clear waited bits on wakeup.
pub const WEF_CLEAR: i32 = 0x10;

/// `iop_event_t` — creation parameters handed to `CreateEventFlag`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopEvent {
    /// Attributes (`EA_SINGLE`/`EA_MULTI`).
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
    /// Initial bits.
    pub bits: u32,
}

const _: () = assert!(core::mem::size_of::<IopEvent>() == 12);

/// Eventflag creation parameters.
#[derive(Clone, Copy)]
pub struct EventFlagConfig {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Initial bits.
    pub bits: u32,
}

impl EventFlagConfig {
    /// Multi-waiter flag with no bits initially set.
    pub fn multi() -> Self {
        Self {
            attr: EA_MULTI,
            option: 0,
            bits: 0,
        }
    }
}

/// An IOP eventflag. Dropping deletes it (`DeleteEventFlag`).
pub struct EventFlag {
    id: i32,
}

impl EventFlag {
    /// Create an eventflag (`CreateEventFlag`, thevent ordinal 4).
    pub fn create(cfg: EventFlagConfig) -> Result<Self> {
        let param = IopEvent {
            attr: cfg.attr,
            option: cfg.option,
            bits: cfg.bits,
        };
        let id = unsafe {
            imp::CreateEventFlag(&param as *const IopEvent as *const core::ffi::c_void)
        };
        check(id).map(|id| Self { id })
    }

    /// Raw kernel eventflag id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Set bits (`SetEventFlag`, ordinal 6).
    pub fn set(&self, bits: u32) -> Result<()> {
        check(unsafe { imp::SetEventFlag(self.id, bits) }).map(|_| ())
    }

    /// `iSetEventFlag` (ordinal 7), from interrupt context.
    pub fn i_set(&self, _token: &InInterrupt, bits: u32) -> Result<()> {
        check(unsafe { imp::iSetEventFlag(self.id, bits) }).map(|_| ())
    }

    /// Clear bits (`ClearEventFlag`, ordinal 8).
    pub fn clear(&self, bits: u32) -> Result<()> {
        check(unsafe { imp::ClearEventFlag(self.id, bits) }).map(|_| ())
    }

    /// `iClearEventFlag` (ordinal 9), from interrupt context.
    pub fn i_clear(&self, _token: &InInterrupt, bits: u32) -> Result<()> {
        check(unsafe { imp::iClearEventFlag(self.id, bits) }).map(|_| ())
    }

    /// Wait for `bits` per `wait_type` (`WaitEventFlag`, ordinal 10);
    /// returns the resulting bits.
    pub fn wait(&self, bits: u32, wait_type: i32) -> Result<u32> {
        let mut res: u32 = 0;
        check(unsafe { imp::WaitEventFlag(self.id, bits, wait_type, &mut res) })?;
        Ok(res)
    }

    /// Non-blocking wait (`PollEventFlag`, ordinal 11).
    pub fn poll(&self, bits: u32, wait_type: i32) -> Result<u32> {
        let mut res: u32 = 0;
        check(unsafe { imp::PollEventFlag(self.id, bits, wait_type, &mut res) })?;
        Ok(res)
    }

    /// Delete the eventflag now (`DeleteEventFlag`, ordinal 5).
    pub fn delete(self) -> Result<()> {
        let id = self.id;
        core::mem::forget(self);
        check(unsafe { imp::DeleteEventFlag(id) }).map(|_| ())
    }
}

impl Drop for EventFlag {
    fn drop(&mut self) {
        unsafe {
            let _ = imp::DeleteEventFlag(self.id);
        }
    }
}
