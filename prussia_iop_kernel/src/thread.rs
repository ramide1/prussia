//! IOP threads (`thbase`: `CreateThread`/`StartThread`/`SleepThread`/
//! `WakeupThread`/`ChangeThreadPriority`/`GetThreadId`/`ExitThread`).
//!
//! Layout mirrors `iop_thread_t` in ps2sdk's `thbase.h`.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// Thread attributes flag (`TH_C` in thbase.h): thread has a coprocessor.
pub const TH_C: u32 = 0x0200_0000;
/// Thread attributes flag (`TH_CLEAR_STACK`): zero the stack at creation.
pub const TH_CLEAR_STACK: u32 = 0x0020_0000;
/// Highest thread priority (`HIGHEST_PRIORITY`).
pub const HIGHEST_PRIORITY: i32 = 1;
/// Highest user priority (`USER_HIGHEST_PRIORITY`, 9).
pub const USER_HIGHEST_PRIORITY: i32 = 9;
/// Lowest user priority (`USER_LOWEST_PRIORITY`, 123).
pub const USER_LOWEST_PRIORITY: i32 = 123;
/// Lowest thread priority (`LOWEST_PRIORITY`, 126).
pub const LOWEST_PRIORITY: i32 = 126;

/// Thread entry point: receives the `StartThread` argument. Returning
/// from the entry exits the thread, as in C.
pub type ThreadEntry = extern "C" fn(*mut c_void);

/// `iop_thread_t` — creation parameters handed to `CreateThread`.
#[repr(C)]
pub struct IopThread {
    /// Attributes (`TH_C`/`TH_CLEAR_STACK` bits).
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
    /// Entry function.
    pub func: *const c_void,
    /// Stack size in bytes.
    pub stack_size: u32,
    /// Initial priority (lower is higher priority).
    pub priority: u32,
}

const _: () = assert!(core::mem::size_of::<IopThread>() == 20);

impl IopThread {
    /// Creation parameters for `entry` with `priority` and a
    /// kernel-allocated stack of `stack_size` bytes.
    pub fn new(entry: ThreadEntry, priority: i32, stack_size: u32) -> Self {
        Self {
            attr: TH_C,
            option: 0,
            func: entry as *const c_void,
            stack_size,
            priority: priority as u32,
        }
    }
}

/// An IOP kernel thread. Dropping deletes it (`DeleteThread`); the
/// kernel owns its stack (`stack_size` from creation).
pub struct Thread {
    id: i32,
}

impl Thread {
    /// Create a dormant thread (`CreateThread`, thbase ordinal 4).
    pub fn create(param: &IopThread) -> Result<Self> {
        let id = unsafe { imp::CreateThread(param as *const IopThread as *mut c_void) };
        check(id).map(|id| Self { id })
    }

    /// Create a dormant thread with `entry` at `priority` with a
    /// `stack_size`-byte kernel stack (`TH_C` attributes).
    pub fn spawn_with_stack(entry: ThreadEntry, priority: i32, stack_size: u32) -> Result<Self> {
        Self::create(&IopThread::new(entry, priority, stack_size))
    }

    /// Raw kernel thread id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Start the thread with argument `arg` (`StartThread`, ordinal 6).
    pub fn start(&self, arg: *mut c_void) -> Result<()> {
        check(unsafe { imp::StartThread(self.id, arg) }).map(|_| ())
    }

    /// Wake a sleeping thread once (`WakeupThread`, ordinal 25).
    pub fn wakeup(&self) -> Result<()> {
        check(unsafe { imp::WakeupThread(self.id) }).map(|_| ())
    }

    /// `iWakeupThread` (ordinal 26), from interrupt context.
    pub fn i_wakeup(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { imp::iWakeupThread(self.id) }).map(|_| ())
    }

    /// Change priority (`ChangeThreadPriority`, ordinal 14).
    pub fn change_priority(&self, priority: i32) -> Result<()> {
        check(unsafe { imp::ChangeThreadPriority(self.id, priority) }).map(|_| ())
    }

    /// Start with the separate-args form (`StartThreadArgs`,
    /// ordinal 7): `args` is the `argc`-style word, `arg` the
    /// argument block (thread entry receives both upstream).
    pub fn start_args(&self, args: i32, arg: *mut c_void) -> Result<()> {
        check(unsafe { imp::StartThreadArgs(self.id, args, arg) }).map(|_| ())
    }

    /// Suspend the thread (`SuspendThread`, ordinal 29).
    pub fn suspend(&self) -> Result<()> {
        check(unsafe { imp::SuspendThread(self.id) }).map(|_| ())
    }

    /// `iSuspendThread` (ordinal 30), from interrupt context.
    pub fn i_suspend(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { imp::iSuspendThread(self.id) }).map(|_| ())
    }

    /// Resume a suspended thread (`ResumeThread`, ordinal 31).
    pub fn resume(&self) -> Result<()> {
        check(unsafe { imp::ResumeThread(self.id) }).map(|_| ())
    }

    /// `iResumeThread` (ordinal 32), from interrupt context.
    pub fn i_resume(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { imp::iResumeThread(self.id) }).map(|_| ())
    }

    /// Cancel pending wakeups (`CancelWakeupThread`, ordinal 27):
    /// returns the discarded wakeup count in the kernel result.
    pub fn cancel_wakeup(&self) -> Result<i32> {
        check(unsafe { imp::CancelWakeupThread(self.id) })
    }

    /// Terminate without running cleanup (`TerminateThread`,
    /// ordinal 10 — fixed from the previous ordinal-7 stub in
    /// the 2026-12-16 mechanical audit).
    pub fn terminate(&self) -> Result<()> {
        check(unsafe { imp::TerminateThread(self.id) }).map(|_| ())
    }

    /// `iTerminateThread` (ordinal 11), from interrupt context.
    pub fn i_terminate(&self, _token: &InInterrupt) -> Result<()> {
        check(unsafe { imp::iTerminateThread(self.id) }).map(|_| ())
    }
}

/// Disable thread dispatch (`DisableDispatchThread`, ordinal 12):
/// no context switch away from the calling thread until
/// [`enable_dispatch_thread`].
pub fn disable_dispatch_thread() -> Result<()> {
    check(unsafe { imp::DisableDispatchThread() }).map(|_| ())
}

/// Enable thread dispatch (`EnableDispatchThread`, ordinal 13).
pub fn enable_dispatch_thread() -> Result<()> {
    check(unsafe { imp::EnableDispatchThread() }).map(|_| ())
}

/// Force a waiting thread runnable (`ReleaseWaitThread`,
/// ordinal 18).
pub fn release_wait_thread(thread_id: i32) -> Result<()> {
    check(unsafe { imp::ReleaseWaitThread(thread_id) }).map(|_| ())
}

/// `iReleaseWaitThread` (ordinal 19), from interrupt context.
pub fn i_release_wait_thread(_token: &InInterrupt, thread_id: i32) -> Result<()> {
    check(unsafe { imp::iReleaseWaitThread(thread_id) }).map(|_| ())
}

/// Move the highest-priority thread at `priority` to the head of
/// its ready queue (`RotateThreadReadyQueue`, ordinal 16).
pub fn rotate_ready_queue(priority: i32) -> Result<()> {
    check(unsafe { imp::RotateThreadReadyQueue(priority) }).map(|_| ())
}

/// `iRotateThreadReadyQueue` (ordinal 17), from interrupt context.
pub fn i_rotate_ready_queue(_token: &InInterrupt, priority: i32) -> Result<()> {
    check(unsafe { imp::iRotateThreadReadyQueue(priority) }).map(|_| ())
}

/// Current priority of the calling thread
/// (`GetThreadCurrentPriority`, ordinal 42, xthbase).
pub fn current_priority() -> i32 {
    unsafe { imp::GetThreadCurrentPriority() }
}

/// Low 32 bits of the kernel system clock (`GetSystemTimeLow`,
/// ordinal 43, xthbase).
pub fn system_time_low() -> u32 {
    unsafe { imp::GetSystemTimeLow() }
}

/// System status snapshot (`ReferSystemStatus`, ordinal 44,
/// xthbase): fills `info` (size bytes, kernel-version dependent
/// layout `iop_sys_status_t`) and returns the kernel result.
pub fn refer_system_status(info: *mut c_void, size: usize) -> Result<()> {
    check(unsafe { imp::ReferSystemStatus(info, size) }).map(|_| ())
}

impl Drop for Thread {
    fn drop(&mut self) {
        // DeleteThread on a running thread is a kernel error; callers
        // must ensure the thread has exited (EE `Thread` contract).
        unsafe {
            let _ = imp::DeleteThread(self.id);
        }
    }
}

/// Thread status flag (`THS_DORMANT` in thbase.h): thread not running.
pub const THS_DORMANT: i32 = 0x10;

/// `iop_thread_info_t` — `ReferThreadStatus` result (thbase.h), 68 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopThreadInfo {
    /// Thread attributes.
    pub attr: u32,
    /// Creation option word.
    pub option: u32,
    /// Current status (`THS_*` bits).
    pub status: i32,
    /// Entry function.
    pub entry: *const c_void,
    /// Kernel stack base.
    pub stack: *const c_void,
    /// Stack size.
    pub stack_size: i32,
    /// GP register value.
    pub gp_reg: *const c_void,
    /// Initial priority.
    pub init_priority: i32,
    /// Current priority.
    pub current_priority: i32,
    /// Waiting type (0 when running).
    pub wait_type: i32,
    /// Waiting object id.
    pub wait_id: i32,
    /// Wakeup count.
    pub wakeup_count: i32,
    /// Register context (iReferThreadStatus only).
    pub reg_context: *const c_void,
    /// Reserved.
    pub reserved: [u32; 4],
}

const _: () = assert!(core::mem::size_of::<IopThreadInfo>() == 68);

/// `ReferThreadStatus` (thbase ordinal 22).
pub fn refer_status(thread_id: i32, info: *mut IopThreadInfo) -> Result<()> {
    check(unsafe { imp::ReferThreadStatus(thread_id, info as *mut c_void) }).map(|_| ())
}

/// `iReferThreadStatus` (thbase ordinal 23, interrupt context).
pub fn i_refer_status(thread_id: i32, info: *mut IopThreadInfo) -> Result<()> {
    check(unsafe { imp::iReferThreadStatus(thread_id, info as *mut c_void) }).map(|_| ())
}

/// Threadman internal context block (`GetThreadCtx`, thbase
/// ordinal 3, xthbase): kernel-owned opaque pointer.
pub fn thread_ctx() -> *mut c_void {
    unsafe { imp::GetThreadCtx() }
}

/// Id of the calling thread (`GetThreadId`, thbase ordinal 20).
pub fn current_id() -> i32 {
    unsafe { imp::GetThreadId() }
}

/// Put the calling thread to sleep until [`Thread::wakeup`]
/// (`SleepThread`, ordinal 24).
pub fn sleep_current() -> Result<()> {
    check(unsafe { imp::SleepThread() }).map(|_| ())
}

/// Delay the calling thread for `usec` microseconds (`DelayThread`, 33).
pub fn delay(usec: u32) -> Result<()> {
    check(unsafe { imp::DelayThread(usec) }).map(|_| ())
}

/// Exit the calling thread, remaining dormant and deletable
/// (`ExitThread`, ordinal 8). Never returns.
pub fn exit_thread() -> ! {
    unsafe { imp::ExitThread() }
}

/// Exit the calling thread and delete it (`ExitDeleteThread`, 9).
/// Never returns.
pub fn exit_delete_thread() -> ! {
    unsafe { imp::ExitDeleteThread() }
}

#[cfg(feature = "spawn")]
struct SpawnInner<F: FnOnce()> {
    func: Option<F>,
}

#[cfg(feature = "spawn")]
extern "C" fn spawn_trampoline<F: FnOnce()>(arg: *mut c_void) {
    // SAFETY: arg points to the Box leaked by spawn(); reclaimed here.
    let mut inner = unsafe { alloc::boxed::Box::from_raw(arg as *mut SpawnInner<F>) };
    if let Some(f) = inner.func.take() {
        f();
    }
    exit_thread();
}

/// Handle to a spawned thread (see [`spawn`]).
#[cfg(feature = "spawn")]
pub struct JoinHandle {
    thread: Thread,
    done: crate::sema::Sema,
}

#[cfg(feature = "spawn")]
impl JoinHandle {
    /// Wait for the spawned closure's completion semaphore, then
    /// delete the thread. (Threads cannot be joined by id on IOP;
    /// completion is signalled explicitly by the trampoline.)
    pub fn join(self) -> Result<()> {
        let JoinHandle { thread, done } = self;
        done.wait()?;
        drop(thread);
        Ok(())
    }

    /// Detach: forget the handle (thread + completion sema leak).
    pub fn detach(self) {
        core::mem::forget(self);
    }
}

/// Spawn a thread running `f` at priority 40 with an 8 KiB kernel
/// stack. Mirrors the EE `thread::spawn` shape. Requires the `alloc`
/// crate (this crate's `spawn` feature) and a global allocator
/// installed by the module binary.
#[cfg(feature = "spawn")]
pub fn spawn<F: FnOnce() + 'static>(f: F) -> Result<JoinHandle> {
    #[derive(Clone, Copy)]
    struct DoneSema(i32);
    // Trampoline signals completion through a thread-local-less slot:
    // keep the sema id next to the closure in the leaked box.
    struct SpawnBox<F: FnOnce()> {
        func: Option<F>,
        done_id: i32,
    }
    extern "C" fn trampoline<F: FnOnce()>(arg: *mut c_void) {
        let mut inner = unsafe { alloc::boxed::Box::from_raw(arg as *mut SpawnBox<F>) };
        if let Some(f) = inner.func.take() {
            f();
        }
        unsafe {
            let _ = imp::SignalSema(inner.done_id);
        }
        exit_thread();
    }
    let _ = DoneSema(0);
    let done = crate::sema::Sema::create(crate::sema::SemaConfig::signalling())?;
    let inner = alloc::boxed::Box::new(SpawnBox {
        func: Some(f),
        done_id: done.id(),
    });
    let inner_ptr = alloc::boxed::Box::into_raw(inner) as *mut c_void;
    let thread = Thread::spawn_with_stack(trampoline::<F>, 40, 0x2000);
    match thread {
        Ok(thread) => match thread.start(inner_ptr) {
            Ok(()) => Ok(JoinHandle { thread, done }),
            Err(e) => {
                let _ = unsafe { alloc::boxed::Box::from_raw(inner_ptr as *mut SpawnBox<F>) };
                Err(e)
            }
        },
        Err(e) => {
            let _ = unsafe { alloc::boxed::Box::from_raw(inner_ptr as *mut SpawnBox<F>) };
            Err(e)
        }
    }
}
