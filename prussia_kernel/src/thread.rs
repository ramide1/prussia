//! EE kernel threads (`CreateThread` family).
//!
//! Layouts mirror `ee_thread_t` / `ee_thread_status_t` in ps2sdk's
//! `kernel.h`. A created thread must end via [`exit_thread`] (or
//! [`exit_delete_thread`]); returning from the entry function runs off
//! into undefined memory, as on the real kernel.

use crate::syscall::*;
use crate::{check, current_gp, InInterrupt, KernelError, Result};

/// Thread entry point: receives the `StartThread` argument. Must diverge
/// (typically via [`exit_thread`]).
pub type ThreadEntry = extern "C" fn(*mut core::ffi::c_void) -> !;

/// `ee_thread_t` — creation parameters handed to `CreateThread`.
#[repr(C)]
pub struct EeThread {
    /// Thread status (filled by the kernel).
    pub status: i32,
    /// Entry function.
    pub func: *const core::ffi::c_void,
    /// Stack base.
    pub stack: *mut u8,
    /// Stack size in bytes.
    pub stack_size: i32,
    /// `$gp` value for the thread.
    pub gp_reg: *mut u8,
    /// Initial priority (lower is higher priority; 1 is the highest
    /// user priority below the kernel's).
    pub initial_priority: i32,
    /// Current priority (filled by the kernel).
    pub current_priority: i32,
    /// Attributes.
    pub attr: u32,
    /// Option (documented as not working; keep 0).
    pub option: u32,
}

const _: () = assert!(core::mem::size_of::<EeThread>() == 0x24);

/// `ee_thread_status_t` — result of `ReferThreadStatus` (0x30 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ThreadStatus {
    /// Status flags (`THS_*`).
    pub status: i32,
    /// Entry function.
    pub func: *const core::ffi::c_void,
    /// Stack base.
    pub stack: *mut u8,
    /// Stack size in bytes.
    pub stack_size: i32,
    /// Thread `$gp`.
    pub gp_reg: *mut u8,
    /// Initial priority.
    pub initial_priority: i32,
    /// Current priority.
    pub current_priority: i32,
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Wait type (`TSW_*`).
    pub wait_type: u32,
    /// Wait object id.
    pub wait_id: u32,
    /// Wakeup count.
    pub wakeup_count: u32,
}

const _: () = assert!(core::mem::size_of::<ThreadStatus>() == 0x30);

/// An EE kernel thread. Dropping deletes it (`DeleteThread`); the stack
/// slice passed to [`Thread::create`] must outlive the thread.
pub struct Thread {
    id: i32,
}

impl Thread {
    /// Wrap a kernel thread id (ownership transfer).
    ///
    /// # Safety
    /// `id` must be a live thread id whose ownership the caller
    /// transfers to the returned handle (it will be deleted on Drop).
    /// For wakeup-only use without ownership, wrap and `mem::forget`.
    pub unsafe fn from_id(id: i32) -> Self {
        Self { id }
    }

    /// Create a dormant thread with `entry` running on `stack`
    /// (16-byte aligned recommended; the kernel sets SP to the top).
    pub fn create(entry: ThreadEntry, stack: &mut [u8], priority: i32) -> Result<Self> {
        if stack.is_empty() {
            return Err(KernelError(-1));
        }
        let mut ee = EeThread {
            status: 0,
            func: entry as *const core::ffi::c_void,
            stack: stack.as_mut_ptr(),
            stack_size: stack.len() as i32,
            gp_reg: current_gp(),
            initial_priority: priority,
            current_priority: 0,
            attr: 0,
            option: 0,
        };
        let id = unsafe { syscall1(NR_CREATE_THREAD, &mut ee as *mut EeThread as i32) };
        check(id).map(|id| Self { id })
    }

    /// Raw thread id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Start (or restart) the thread with argument `arg`.
    pub fn start(&self, arg: *mut core::ffi::c_void) -> Result<()> {
        check(unsafe { syscall2(NR_START_THREAD, self.id, arg as i32) }).map(|_| ())
    }

    /// Terminate without running its cleanup.
    pub fn terminate(&self) -> Result<()> {
        check(unsafe { syscall1(NR_TERMINATE_THREAD, self.id) }).map(|_| ())
    }

    /// `iTerminateThread`: from interrupt context.
    pub fn i_terminate(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { syscall1(NR_I_TERMINATE_THREAD, self.id) }).map(|_| ())
    }

    /// Change the thread's priority.
    pub fn change_priority(&self, priority: i32) -> Result<()> {
        check(unsafe { syscall2(NR_CHANGE_THREAD_PRIORITY, self.id, priority) }).map(|_| ())
    }

    /// Wake a sleeping thread once.
    pub fn wakeup(&self) -> Result<()> {
        check(unsafe { syscall1(NR_WAKEUP_THREAD, self.id) }).map(|_| ())
    }

    /// `iWakeupThread`: from interrupt context.
    pub fn i_wakeup(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { syscall1(NR_I_WAKEUP_THREAD, self.id) }).map(|_| ())
    }

    /// Cancel pending wakeups; returns the cancelled wakeup count.
    pub fn cancel_wakeup(&self) -> Result<i32> {
        check(unsafe { syscall1(NR_CANCEL_WAKEUP_THREAD, self.id) })
    }

    /// Suspend the thread.
    pub fn suspend(&self) -> Result<()> {
        check(unsafe { syscall1(NR_SUSPEND_THREAD, self.id) }).map(|_| ())
    }

    /// `iSuspendThread`: from interrupt context.
    pub fn i_suspend(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { syscall1(NR_I_SUSPEND_THREAD, self.id) }).map(|_| ())
    }

    /// Resume a suspended thread.
    pub fn resume(&self) -> Result<()> {
        check(unsafe { syscall1(NR_RESUME_THREAD, self.id) }).map(|_| ())
    }

    /// Query status into a fresh [`ThreadStatus`].
    pub fn status(&self) -> Result<ThreadStatus> {
        let mut st = ThreadStatus {
            status: 0,
            func: core::ptr::null(),
            stack: core::ptr::null_mut(),
            stack_size: 0,
            gp_reg: core::ptr::null_mut(),
            initial_priority: 0,
            current_priority: 0,
            attr: 0,
            option: 0,
            wait_type: 0,
            wait_id: 0,
            wakeup_count: 0,
        };
        check(unsafe {
            syscall2(NR_REFER_THREAD_STATUS, self.id, &mut st as *mut ThreadStatus as i32)
        })?;
        Ok(st)
    }
}

impl Drop for Thread {
    fn drop(&mut self) {
        unsafe { syscall1(NR_DELETE_THREAD, self.id) };
    }
}

/// Id of the calling thread (`GetThreadId`).
pub fn current_id() -> i32 {
    unsafe { syscall0(NR_GET_THREAD_ID) }
}

/// Put the calling thread to sleep until [`Thread::wakeup`].
pub fn sleep_current() -> Result<()> {
    check(unsafe { syscall0(NR_SLEEP_THREAD) }).map(|_| ())
}

/// Exit the calling thread (it remains dormant, deletable).
pub fn exit_thread() -> ! {
    // NR_EXIT_THREAD returns never in practice; loop guardedly.
    unsafe { syscall0(NR_EXIT_THREAD) };
    loop {}
}

/// Exit the calling thread and delete it.
pub fn exit_delete_thread() -> ! {
    unsafe { syscall0(NR_EXIT_DELETE_THREAD) };
    loop {}
}

/// Rotate the ready queue at `priority` (`RotateThreadReadyQueue`).
pub fn rotate_ready_queue(priority: i32) -> Result<()> {
    check(unsafe { syscall1(NR_ROTATE_THREAD_READY_QUEUE, priority) }).map(|_| ())
}

/// Release a thread waiting on a kernel object (`ReleaseWaitThread`).
pub fn release_wait(thread_id: i32) -> Result<()> {
    check(unsafe { syscall1(NR_RELEASE_WAIT_THREAD, thread_id) }).map(|_| ())
}

#[cfg(feature = "spawn")]
struct SpawnInner<F: FnOnce()> {
    func: Option<F>,
    done_sema_id: i32,
}

#[cfg(feature = "spawn")]
extern "C" fn spawn_trampoline<F: FnOnce()>(arg: *mut core::ffi::c_void) -> ! {
    // SAFETY: arg points to the Box leaked by spawn(); ownership is
    // reclaimed here exactly once.
    let mut inner = unsafe { alloc::boxed::Box::from_raw(arg as *mut SpawnInner<F>) };
    if let Some(f) = inner.func.take() {
        f();
    }
    unsafe { syscall1(NR_SIGNAL_SEMA, inner.done_sema_id) };
    exit_thread()
}

/// Handle to a spawned thread (see [`spawn`]).
#[cfg(feature = "spawn")]
pub struct JoinHandle {
    thread: Thread,
    done: crate::sema::Sema,
}

#[cfg(feature = "spawn")]
impl JoinHandle {
    /// Wait for the spawned closure to finish.
    pub fn join(self) -> Result<()> {
        let JoinHandle { thread, done } = self;
        done.wait()?;
        drop(thread);
        Ok(())
    }

    /// Detach: let the thread run without joining (its stack leaks).
    pub fn detach(self) {
        core::mem::forget(self);
    }
}

/// Spawn a thread running `f` on a freshly allocated 8 KiB stack with
/// priority 64. The stack allocation is intentionally leaked (the
/// kernel thread owns it for its lifetime; freeing it safely would
/// need thread-exit hooks the EE kernel does not provide). Requires
/// the `alloc` global allocator to be installed by the binary.
#[cfg(feature = "spawn")]
pub fn spawn<F: FnOnce() + Send + 'static>(f: F) -> Result<JoinHandle> {
    let done = crate::sema::Sema::create(crate::sema::SemaConfig::signalling())?;
    let inner = alloc::boxed::Box::new(SpawnInner {
        func: Some(f),
        done_sema_id: done.id(),
    });
    let inner_ptr = alloc::boxed::Box::into_raw(inner) as *mut core::ffi::c_void;
    let stack: &'static mut [u8] = alloc::boxed::Box::leak(alloc::boxed::Box::new([0u8; 8192]));
    match Thread::create(spawn_trampoline::<F>, stack, 64) {
        Ok(thread) => match thread.start(inner_ptr) {
            Ok(()) => Ok(JoinHandle { thread, done }),
            Err(e) => {
                let _ = unsafe { alloc::boxed::Box::from_raw(inner_ptr as *mut SpawnInner<F>) };
                Err(e)
            }
        },
        Err(e) => {
            let _ = unsafe { alloc::boxed::Box::from_raw(inner_ptr as *mut SpawnInner<F>) };
            Err(e)
        }
    }
}
