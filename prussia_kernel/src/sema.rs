//! EE kernel counting semaphores (`CreateSema` family) and a `Mutex`
//! built on a binary semaphore.
//!
//! Layout mirrors `ee_sema_t` in ps2sdk's `kernel.h`.

use crate::syscall::*;
use crate::{check, InInterrupt, Result};

/// `ee_sema_t` — creation parameters handed to `CreateSema`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct EeSema {
    /// Current count.
    pub count: i32,
    /// Maximum count.
    pub max_count: i32,
    /// Initial count.
    pub init_count: i32,
    /// Threads currently waiting (filled by the kernel).
    pub wait_threads: i32,
    /// Attributes.
    pub attr: u32,
    /// Option (often a debug name pointer).
    pub option: u32,
}

const _: () = assert!(core::mem::size_of::<EeSema>() == 0x18);

/// Parameters for [`Sema::create`].
#[derive(Clone, Copy)]
pub struct SemaConfig {
    /// Maximum count.
    pub max_count: i32,
    /// Initial count.
    pub init_count: i32,
}

impl SemaConfig {
    /// A config with the given max/initial counts.
    pub const fn new(max_count: i32, init_count: i32) -> Self {
        Self {
            max_count,
            init_count,
        }
    }

    /// Binary semaphore config (max 1, initially available).
    pub const fn binary() -> Self {
        Self::new(1, 1)
    }

    /// Signalling semaphore config (max 1, initially unavailable) —
    ///64 waiters block until signalled, as ps2sdk's `DelayThread` uses.
    pub const fn signalling() -> Self {
        Self::new(1, 0)
    }
}

/// An EE kernel semaphore. Dropping deletes it.
pub struct Sema {
    id: i32,
}

impl Sema {
    /// Create a semaphore from `config`.
    pub fn create(config: SemaConfig) -> Result<Self> {
        let mut ee = EeSema {
            count: config.init_count,
            max_count: config.max_count,
            init_count: config.init_count,
            wait_threads: 0,
            attr: 0,
            option: 0,
        };
        let id = unsafe { syscall1(NR_CREATE_SEMA, &mut ee as *mut EeSema as i32) };
        check(id).map(|id| Self { id })
    }

    /// Wrap a kernel semaphore id (ownership transfer, like
    /// `Thread::from_id`): dropping the handle deletes the semaphore.
    ///
    /// # Safety
    /// `id` must be a live semaphore id whose ownership transfers;
    /// for temporary signalling handles, `mem::forget` the wrapper
    /// to avoid deleting the semaphore on drop.
    pub unsafe fn from_id(id: i32) -> Self {
        Self { id }
    }

    /// Raw semaphore id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Decrement, sleeping while the count is zero. Returns the count
    /// before decrement (0 on the awakened path is not distinguishable;
    /// errors are negative kernel codes).
    pub fn wait(&self) -> Result<i32> {
        check(unsafe { syscall1(NR_WAIT_SEMA, self.id) })
    }

    /// Decrement without sleeping: `Ok` if acquired, `Err` if the count
    /// was zero (`PollSema` returns `< 0` in that case, e.g. `SEMA_ZERO`).
    pub fn try_wait(&self) -> Result<()> {
        let ret = unsafe { syscall1(NR_POLL_SEMA, self.id) };
        if ret < 0 {
            Err(crate::KernelError(ret))
        } else {
            Ok(())
        }
    }

    /// Increment the count, waking one waiter. Returns the count before
    /// increment.
    pub fn signal(&self) -> Result<i32> {
        check(unsafe { syscall1(NR_SIGNAL_SEMA, self.id) })
    }

    /// `iSignalSema`: from interrupt context (e.g. timer handlers).
    pub fn i_signal(&self, _token: &InInterrupt) -> Result<i32> {
        check(unsafe { syscall1(NR_I_SIGNAL_SEMA, self.id) })
    }

    /// `iPollSema`: from interrupt context.
    pub fn i_try_wait(&self, _token: &InInterrupt) -> Result<()> {
        let ret = unsafe { syscall1(NR_I_POLL_SEMA, self.id) };
        if ret < 0 {
            Err(crate::KernelError(ret))
        } else {
            Ok(())
        }
    }

    /// Query the semaphore status (also used with `wait_threads`).
    pub fn status(&self) -> Result<EeSema> {
        let mut ee = EeSema {
            count: 0,
            max_count: 0,
            init_count: 0,
            wait_threads: 0,
            attr: 0,
            option: 0,
        };
        check(unsafe { syscall2(NR_REFER_SEMA_STATUS, self.id, &mut ee as *mut EeSema as i32) })?;
        Ok(ee)
    }
}

impl Drop for Sema {
    fn drop(&mut self) {
        unsafe { syscall1(NR_DELETE_SEMA, self.id) };
    }
}

/// `WaitSemaEx_callback` (`kernel_util.c`): release the waiting
/// thread when the timeout alarm fires.
extern "C" fn wait_sema_ex_callback(
    _id: i32,
    _scheduled: u64,
    _actual: u64,
    arg: *mut core::ffi::c_void,
    _pc: *mut core::ffi::c_void,
) -> u64 {
    unsafe { syscall1(NR_I_RELEASE_WAIT_THREAD, arg as i32) };
    0
}

/// `WaitSemaEx` (`kernel_util.h`): semaphore wait with an
/// optional microsecond timeout. `signal` must be 1 (other
/// values are NYI upstream and return -100). `timeout_us`:
/// `None` waits unbounded; `Some(0)` polls (returns the
/// semaphore id on success, the negative poll code otherwise,
/// exactly upstream); `Some(us)` arms a timer alarm that
/// releases the wait after `us` microseconds (the wait then
/// returns whatever `WaitSema` yields on release, as upstream).
pub fn wait_sema_ex(sema: &Sema, signal: i32, timeout_us: Option<&u64>) -> i32 {
    if signal != 1 {
        return -100;
    }
    let mut timer_id: i32 = -1;
    if let Some(&t) = timeout_us {
        if t == 0 {
            return match sema.try_wait() {
                Ok(()) => sema.id(),
                Err(e) => e.0,
            };
        }
        timer_id = crate::timers::set_timer_alarm(
            crate::timers::usec_to_busclock_approx(t),
            wait_sema_ex_callback,
            crate::thread::current_id() as *mut core::ffi::c_void,
        )
        .unwrap_or(-1);
    }
    let ret = match sema.wait() {
        Ok(v) => v,
        Err(e) => e.0,
    };
    if timer_id >= 0 {
        let _ = crate::timers::release_timer_alarm(timer_id);
    }
    ret
}

/// `iSignalSema` by raw id, for interrupt handlers that only know the id
/// (e.g. SIF RPC completion dispatch).
pub fn i_signal_sema(_token: &InInterrupt, id: i32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_SIGNAL_SEMA, id) })
}

/// A mutual-exclusion lock on top of a binary semaphore.
pub struct Mutex {
    sema: Sema,
}

impl Mutex {
    /// Create an unlocked mutex.
    pub fn new() -> Result<Self> {
        Ok(Self {
            sema: Sema::create(SemaConfig::binary())?,
        })
    }

    /// Acquire the lock, sleeping until available.
    pub fn lock(&self) -> MutexGuard<'_> {
        // WaitSema errors at this point are unrecoverable kernel faults
        // (bad id); panic=abort build: spin is the only sane fallback.
        loop {
            match self.sema.wait() {
                Ok(_) => break,
                Err(_) => loop {},
            }
        }
        MutexGuard { mutex: self }
    }

    /// Release the lock (for C-ABI pthread glue that cannot hold a
    /// Rust guard across calls; pair with a prior [`Mutex::lock`]).
    pub fn unlock(&self) {
        let _ = self.sema.signal();
    }

    /// Acquire without sleeping; `None` if already held.
    pub fn try_lock(&self) -> Option<MutexGuard<'_>> {
        match self.sema.try_wait() {
            Ok(()) => Some(MutexGuard { mutex: self }),
            Err(_) => None,
        }
    }
}

/// RAII guard for [`Mutex`]; dropping unlocks.
pub struct MutexGuard<'a> {
    mutex: &'a Mutex,
}

impl Drop for MutexGuard<'_> {
    fn drop(&mut self) {
        let _ = self.mutex.sema.signal();
    }
}
