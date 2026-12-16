//! IOP counting semaphores (`thsemap`: `CreateSema`/`WaitSema`/
//! `PollSema`/`SignalSema` + `i*` variants). Layout mirrors
//! `iop_sema_t` in ps2sdk's `thsemap.h`.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// Semaphore attribute (`SA_THFIFO`): FIFO wakeup order.
pub const SA_THFIFO: u32 = 0x000;
/// Semaphore attribute (`SA_THPRI`): priority wakeup order.
pub const SA_THPRI: u32 = 0x001;

/// `iop_sema_t` — creation parameters handed to `CreateSema`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopSema {
    /// Attributes (`SA_THFIFO`/`SA_THPRI`).
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
    /// Initial count.
    pub initial: i32,
    /// Maximum count.
    pub max: i32,
}

const _: () = assert!(core::mem::size_of::<IopSema>() == 16);

/// `iop_sema_info_t` — `ReferSemaStatus` result (thsemap.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IopSemaInfo {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Initial count.
    pub initial: i32,
    /// Maximum count.
    pub max: i32,
    /// Current count.
    pub current: i32,
    /// Threads currently waiting.
    pub num_wait_threads: i32,
    /// Reserved.
    pub reserved: [i32; 2],
}

const _: () = assert!(core::mem::size_of::<IopSemaInfo>() == 32);

/// Mutex initial state: locked (count 0).
pub const IOP_MUTEX_LOCKED: i32 = 0;
/// Mutex initial state: unlocked (count 1).
pub const IOP_MUTEX_UNLOCKED: i32 = 1;

/// Semaphore creation parameters.
#[derive(Clone, Copy)]
pub struct SemaConfig {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Initial count.
    pub initial: i32,
    /// Maximum count.
    pub max: i32,
}

impl SemaConfig {
    /// Binary-ish semaphore: initial 0, max 1 (signal/wait handshake).
    pub fn signalling() -> Self {
        Self {
            attr: SA_THFIFO,
            option: 0,
            initial: 0,
            max: 1,
        }
    }

    /// Counting semaphore with the given initial/max counts.
    pub fn counting(initial: i32, max: i32) -> Self {
        Self {
            attr: SA_THFIFO,
            option: 0,
            initial,
            max,
        }
    }
}

/// An IOP counting semaphore. Dropping deletes it (`DeleteSema`).
pub struct Sema {
    id: i32,
}

impl Sema {
    /// Create a semaphore (`CreateSema`, thsemap ordinal 4).
    pub fn create(cfg: SemaConfig) -> Result<Self> {
        let param = IopSema {
            attr: cfg.attr,
            option: cfg.option,
            initial: cfg.initial,
            max: cfg.max,
        };
        let id = unsafe { imp::CreateSema(&param as *const IopSema as *const core::ffi::c_void) };
        check(id).map(|id| Self { id })
    }

    /// Wrap a kernel semaphore id (ownership transfer, like
    /// the EE-side `Sema::from_id`): dropping the handle
    /// deletes the semaphore, so `mem::forget` temporary
    /// signalling handles.
    ///
    /// # Safety
    /// `id` must be a live semaphore id whose ownership
    /// transfers to the returned handle.
    pub unsafe fn from_id(id: i32) -> Self {
        Self { id }
    }

    /// Raw kernel semaphore id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Decrement, blocking while zero (`WaitSema`, ordinal 8).
    pub fn wait(&self) -> Result<()> {
        check(unsafe { imp::WaitSema(self.id) }).map(|_| ())
    }

    /// Decrement only if nonzero (`PollSema`, ordinal 9);
    /// returns whether it decremented.
    pub fn poll(&self) -> Result<bool> {
        let r = unsafe { imp::PollSema(self.id) };
        if r >= 0 {
            Ok(true)
        } else {
            Err(crate::IopError(r))
        }
    }

    /// Increment, waking a waiter (`SignalSema`, ordinal 6).
    pub fn signal(&self) -> Result<()> {
        check(unsafe { imp::SignalSema(self.id) }).map(|_| ())
    }

    /// `iSignalSema` (ordinal 7), from interrupt context.
    pub fn i_signal(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { imp::iSignalSema(self.id) }).map(|_| ())
    }

    /// `iSignalSema` by raw id, for kernel callbacks that receive no
    /// token (e.g. alarm handlers registered with `timer::set_alarm`).
    pub fn i_signal_id(id: i32) -> Result<()> {
        check(unsafe { imp::iSignalSema(id) }).map(|_| ())
    }

    /// `CreateMutex(state)` upstream inline: a binary semaphore
    /// (attr 0, max 1, initial = `state`:
    /// [`IOP_MUTEX_LOCKED`]/[`IOP_MUTEX_UNLOCKED`]).
    pub fn create_mutex(state: i32) -> Result<Self> {
        Self::create(SemaConfig {
            attr: 0,
            option: 0,
            initial: state,
            max: 1,
        })
    }

    /// Semaphore status (`ReferSemaStatus`, ordinal 11).
    pub fn refer_status(&self) -> Result<IopSemaInfo> {
        let mut info = IopSemaInfo::default();
        check(unsafe { imp::ReferSemaStatus(self.id, &mut info as *mut IopSemaInfo as *mut c_void) })?;
        Ok(info)
    }

    /// `iReferSemaStatus` (ordinal 12), from interrupt context.
    pub fn i_refer_status(&self, _token: &InInterrupt) -> Result<IopSemaInfo> {
        let mut info = IopSemaInfo::default();
        check(unsafe { imp::iReferSemaStatus(self.id, &mut info as *mut IopSemaInfo as *mut c_void) })?;
        Ok(info)
    }

    /// Delete the semaphore now (`DeleteSema`, ordinal 5); also
    /// called on Drop. Returns the kernel result.
    pub fn delete(self) -> Result<()> {
        let id = self.id;
        core::mem::forget(self);
        check(unsafe { imp::DeleteSema(id) }).map(|_| ())
    }
}

impl Drop for Sema {
    fn drop(&mut self) {
        unsafe {
            let _ = imp::DeleteSema(self.id);
        }
    }
}
