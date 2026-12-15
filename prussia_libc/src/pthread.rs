//! pthread subset over the EE kernel: `pthread_create`,
//! `pthread_join`, `pthread_detach`, mutex init/lock/trylock/
//! unlock/destroy (on `prussia_kernel::sema::Mutex`), condition
//! variables (`init`/`wait`/`timedwait`/`signal`/`broadcast`/
//! `destroy`), and thread-specific data (`pthread_key_*` /
//! `pthread_getspecific` / `pthread_setspecific`).
//!
//! Layouts follow the ps2dev newlib header ABI: `pthread_t`,
//! `pthread_mutex_t`, `pthread_cond_t`, `pthread_attr_t` and
//! `pthread_key_t` are opaque pointers, so the functions take
//! pointers to the caller's handle variables (e.g.
//! `pthread_mutex_lock(&m)`), exactly as upstream C code does.
//! The `-1` static-initializer sentinels (`PTHREAD_MUTEX_INITIALIZER`
//! / `_PTHREAD_COND_INITIALIZER`) are lazily initialized on first
//! locking/waiting use.
//!
//! Condition variables use one kernel semaphore per waiter plus an
//! internal mutex protecting the waiter queue: `wait` enqueues the
//! caller's node before releasing the user mutex, so a concurrent
//! `signal`/`broadcast` can never be lost (the counting semaphore
//! holds the wakeup until the waiter blocks). Note the EE
//! `EventFlag` syscalls have no wait operation in ps2sdk, so the
//! sema queue is the wait mechanism (the V3 spec's "over
//! eventflags" is not realizable on this kernel; documented here).

use crate::errno;
use core::ffi::c_void;
use prussia_kernel::sema::{Mutex, Sema, SemaConfig};
use prussia_kernel::thread::Thread;

/// Opaque thread handle (`pthread_t` in our ABI: pointer-sized).
#[allow(non_camel_case_types)]
pub type pthread_t = *mut PthreadInner;

/// Thread start routine (C ABI).
pub type PthreadStart = extern "C" fn(*mut c_void) -> *mut c_void;

/// Opaque attributes handle (pointer, upstream newlib layout).
#[allow(non_camel_case_types)]
pub type pthread_attr_t = *mut PthreadAttrInner;

/// Attribute storage behind [`pthread_attr_t`].
#[doc(hidden)]
pub struct PthreadAttrInner {
    /// Requested stack size in bytes (0 in a hand-made attr = default).
    pub stack_size: usize,
    /// Kernel priority (0 = default 64).
    pub priority: i32,
    /// Detach state (`PTHREAD_CREATE_JOINABLE` = 1 by default).
    pub detachstate: i32,
}

impl Default for PthreadAttrInner {
    fn default() -> Self {
        Self {
            stack_size: 8192,
            priority: 0,
            detachstate: 1,
        }
    }
}

/// Internal join state behind `pthread_t`.
pub struct PthreadInner {
    thread: Thread,
    done: Sema,
    retval_slot: *mut *mut c_void,
}

struct StartArgs {
    start: PthreadStart,
    arg: *mut c_void,
    retval_slot: *mut *mut c_void,
    done_id: i32,
}

extern "C" fn pthread_trampoline(arg: *mut c_void) -> ! {
    // SAFETY: arg is the Box leaked by pthread_create, reclaimed here.
    let args = unsafe { alloc::boxed::Box::from_raw(arg as *mut StartArgs) };
    let r = (args.start)(args.arg);
    unsafe {
        *args.retval_slot = r;
    }
    // Run TLS destructors for this thread before signalling joiners.
    tls_thread_exit();
    let done_id = args.done_id;
    let done = unsafe { Sema::from_id(done_id) };
    let _ = done.signal();
    core::mem::forget(done);
    prussia_kernel::thread::exit_thread();
}

/// `pthread_create`: spawn `start(arg)` on a new kernel thread.
/// Returns 0 on success (newlib-style), nonzero errno on failure.
#[no_mangle]
pub extern "C" fn pthread_create(
    thread: *mut pthread_t,
    attr: *const pthread_attr_t,
    start: PthreadStart,
    arg: *mut c_void,
) -> i32 {
    if thread.is_null() {
        errno::set(22);
        return 22;
    }
    let (stack_size, priority) = if attr.is_null() {
        (8192usize, 64i32)
    } else {
        let inner = unsafe { *attr };
        if inner.is_null() {
            (8192, 64)
        } else {
            let a = unsafe { &*inner };
            let ss = if a.stack_size == 0 {
                8192
            } else {
                a.stack_size.clamp(4096, 1024 * 1024)
            };
            let pr = if (1..=255).contains(&a.priority) {
                a.priority
            } else {
                64
            };
            (ss, pr)
        }
    };
    let done = match Sema::create(SemaConfig::signalling()) {
        Ok(s) => s,
        Err(_) => return 12,
    };
    let retval_slot: *mut *mut c_void =
        alloc::boxed::Box::into_raw(alloc::boxed::Box::new(core::ptr::null_mut::<c_void>()));
    let args = alloc::boxed::Box::new(StartArgs {
        start,
        arg,
        retval_slot,
        done_id: done.id(),
    });
    let args_ptr = alloc::boxed::Box::into_raw(args);
    // Round the stack to 16 bytes; the allocation is leaked for the
    // thread's lifetime (no safe reclamation point on this kernel).
    let rounded = (stack_size + 15) & !15usize;
    let stack_vec: alloc::vec::Vec<u8> = alloc::vec![0u8; rounded];
    let stack: &'static mut [u8] = alloc::boxed::Box::leak(stack_vec.into_boxed_slice());
    let joined = Thread::create(pthread_trampoline, stack, priority).and_then(|th| {
        th.start(args_ptr as *mut c_void).map(|()| th)
    });
    match joined {
        Ok(handle) => {
            let inner = alloc::boxed::Box::new(PthreadInner {
                thread: handle,
                done,
                retval_slot,
            });
            unsafe {
                *thread = alloc::boxed::Box::into_raw(inner);
            }
            0
        }
        Err(e) => {
            let _ = unsafe { alloc::boxed::Box::from_raw(args_ptr) };
            let _ = unsafe { alloc::boxed::Box::from_raw(retval_slot) };
            errno::set(core::cmp::max(-e.0, 0));
            1
        }
    }
}

/// `pthread_join`: wait for the thread and reclaim its handle.
/// `retval` (when non-null) receives the start routine's return.
#[no_mangle]
pub extern "C" fn pthread_join(thread: pthread_t, retval: *mut *mut c_void) -> i32 {
    if thread.is_null() {
        errno::set(22);
        return 22;
    }
    let inner = unsafe { alloc::boxed::Box::from_raw(thread) };
    match inner.done.wait() {
        Ok(_) => {
            if !retval.is_null() {
                unsafe {
                    *retval = *inner.retval_slot;
                }
            }
            let _ = unsafe { alloc::boxed::Box::from_raw(inner.retval_slot) };
            0
        }
        Err(_) => 22,
    }
}

/// `pthread_detach`: abandon the thread (handle leaked by design,
/// matching newlib detach semantics for our thread lifetimes).
#[no_mangle]
pub extern "C" fn pthread_detach(thread: pthread_t) -> i32 {
    if thread.is_null() {
        errno::set(22);
        return 22;
    }
    let inner = unsafe { alloc::boxed::Box::from_raw(thread) };
    core::mem::forget(inner.thread);
    0
}

/// Opaque mutex (`pthread_mutex_t` in our ABI: pointer to a slot).
#[allow(non_camel_case_types)]
pub type pthread_mutex_t = *mut MutexSlot;

#[doc(hidden)]
pub struct MutexSlot {
    mutex: Option<Mutex>,
}

static mut MUTEX_SLOTS: [Option<MutexSlot>; 16] = [const { None }; 16];

fn mutex_slot_find(p: pthread_mutex_t) -> Option<usize> {
    if p.is_null() {
        return None;
    }
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    slots.iter().position(|s| {
        matches!(s, Some(slot) if core::ptr::eq(slot as *const MutexSlot, p as *const MutexSlot))
    })
}

/// Deref the caller's mutex variable, lazily initializing the `-1`
/// static-initializer sentinel. Returns the slot pointer.
fn mutex_resolve(mutex: *mut pthread_mutex_t) -> Option<pthread_mutex_t> {
    if mutex.is_null() {
        return None;
    }
    let value = unsafe { *mutex };
    if value as usize == usize::MAX {
        let _ = pthread_mutex_init(mutex, core::ptr::null());
        return if unsafe { (*mutex).is_null() } {
            None
        } else {
            Some(unsafe { *mutex })
        };
    }
    if value.is_null() {
        None
    } else {
        Some(value)
    }
}

fn mutex_get(mutex: *mut pthread_mutex_t) -> Option<*const Mutex> {
    let value = mutex_resolve(mutex)?;
    let idx = mutex_slot_find(value)?;
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    slots[idx].as_ref().and_then(|s| s.mutex.as_ref().map(|m| m as *const Mutex))
}

/// `pthread_mutex_init` (attr ignored).
#[no_mangle]
pub extern "C" fn pthread_mutex_init(
    mutex: *mut pthread_mutex_t,
    _attr: *const c_void,
) -> i32 {
    if mutex.is_null() {
        errno::set(22);
        return 22;
    }
    prussia_rt::interrupts::free(|| unsafe {
        let slots = &mut *core::ptr::addr_of_mut!(MUTEX_SLOTS);
        match slots.iter().position(|s| s.is_none()) {
            Some(i) => match Mutex::new() {
                Ok(m) => {
                    slots[i] = Some(MutexSlot { mutex: Some(m) });
                    let slot_ptr = &raw mut slots[i];
                    *mutex = (*slot_ptr).as_mut().unwrap() as *mut MutexSlot;
                    0
                }
                Err(_) => 12,
            },
            None => 12,
        }
    })
}

/// `pthread_mutex_lock` (`mutex` points at the caller's handle).
#[no_mangle]
pub extern "C" fn pthread_mutex_lock(mutex: *mut pthread_mutex_t) -> i32 {
    let mptr = match mutex_get(mutex) {
        Some(p) => p,
        None => {
            errno::set(22);
            return 22;
        }
    };
    let m = unsafe { &*mptr };
    let guard = m.lock();
    core::mem::forget(guard);
    0
}

/// `pthread_mutex_trylock`: 0 on acquire, EBUSY (16) if held.
#[no_mangle]
pub extern "C" fn pthread_mutex_trylock(mutex: *mut pthread_mutex_t) -> i32 {
    let mptr = match mutex_get(mutex) {
        Some(p) => p,
        None => return 22,
    };
    let m = unsafe { &*mptr };
    match m.try_lock() {
        Some(guard) => {
            core::mem::forget(guard);
            0
        }
        None => 16,
    }
}

/// `pthread_mutex_unlock`.
#[no_mangle]
pub extern "C" fn pthread_mutex_unlock(mutex: *mut pthread_mutex_t) -> i32 {
    let mptr = match mutex_get(mutex) {
        Some(p) => p,
        None => {
            errno::set(22);
            return 22;
        }
    };
    let m = unsafe { &*mptr };
    m.unlock();
    0
}

/// `pthread_mutex_destroy`.
#[no_mangle]
pub extern "C" fn pthread_mutex_destroy(mutex: *mut pthread_mutex_t) -> i32 {
    if mutex.is_null() {
        return 22;
    }
    let p = unsafe { *mutex };
    match mutex_slot_find(p) {
        Some(i) => {
            unsafe {
                let slots = &mut *core::ptr::addr_of_mut!(MUTEX_SLOTS);
                slots[i] = None;
            }
            unsafe {
                *mutex = core::ptr::null_mut();
            }
            0
        }
        None => 22,
    }
}

/// `pthread_mutexattr_init` (no-op stub for source compatibility).
#[no_mangle]
pub extern "C" fn pthread_mutexattr_init(_attr: *mut c_void) -> i32 {
    0
}

/// `pthread_mutexattr_destroy` (no-op stub).
#[no_mangle]
pub extern "C" fn pthread_mutexattr_destroy(_attr: *mut c_void) -> i32 {
    0
}

/// `pthread_attr_init` (allocates default attributes).
#[no_mangle]
pub extern "C" fn pthread_attr_init(attr: *mut pthread_attr_t) -> i32 {
    if attr.is_null() {
        return 22;
    }
    let inner = alloc::boxed::Box::into_raw(alloc::boxed::Box::new(PthreadAttrInner::default()));
    unsafe {
        *attr = inner;
    }
    0
}

/// `pthread_attr_destroy` (frees attributes allocated by init).
#[no_mangle]
pub extern "C" fn pthread_attr_destroy(attr: *mut pthread_attr_t) -> i32 {
    if attr.is_null() {
        return 22;
    }
    let inner = unsafe { *attr };
    if inner.is_null() {
        return 22;
    }
    let _ = unsafe { alloc::boxed::Box::from_raw(inner) };
    unsafe {
        *attr = core::ptr::null_mut();
    }
    0
}

/// `pthread_attr_setstacksize` (upstream signature).
#[no_mangle]
pub extern "C" fn pthread_attr_setstacksize(attr: *mut pthread_attr_t, stacksize: usize) -> i32 {
    if attr.is_null() || unsafe { *attr }.is_null() {
        return 22;
    }
    if stacksize == 0 || stacksize > 1024 * 1024 {
        return 22;
    }
    unsafe {
        (**attr).stack_size = stacksize;
    }
    0
}

/// `pthread_attr_getstacksize`.
#[no_mangle]
pub extern "C" fn pthread_attr_getstacksize(
    attr: *const pthread_attr_t,
    stacksize: *mut usize,
) -> i32 {
    if attr.is_null() || stacksize.is_null() || unsafe { *attr }.is_null() {
        return 22;
    }
    unsafe {
        *stacksize = (**attr).stack_size;
    }
    0
}

// --- Condition variables ---------------------------------------------------

/// Opaque condition variable (`pthread_cond_t`: pointer to a slot).
#[allow(non_camel_case_types)]
pub type pthread_cond_t = *mut CondSlot;

/// One waiter node (lives on the waiting thread's stack).
struct WaiterNode {
    sema: Option<Sema>,
    next: *mut WaiterNode,
    signalled: bool,
}

#[doc(hidden)]
pub struct CondSlot {
    internal: Option<Mutex>,
    head: Option<*mut WaiterNode>,
    waiters: u32,
}

static mut COND_SLOTS: [Option<CondSlot>; 16] = [const { None }; 16];

fn cond_slot_find(p: pthread_cond_t) -> Option<usize> {
    if p.is_null() {
        return None;
    }
    let slots = unsafe { &*core::ptr::addr_of!(COND_SLOTS) };
    slots.iter().position(|s| {
        matches!(s, Some(slot) if core::ptr::eq(slot as *const CondSlot, p as *const CondSlot))
    })
}

/// Deref the caller's cond variable, lazily initializing the `-1`
/// static-initializer sentinel.
fn cond_resolve(cond: *mut pthread_cond_t) -> Option<pthread_cond_t> {
    if cond.is_null() {
        return None;
    }
    let value = unsafe { *cond };
    if value as usize == usize::MAX {
        let _ = pthread_cond_init(cond, core::ptr::null());
        let v2 = unsafe { *cond };
        return if v2.is_null() { None } else { Some(v2) };
    }
    if value.is_null() {
        None
    } else {
        Some(value)
    }
}

unsafe fn cond_internal_lock(c: pthread_cond_t) -> prussia_kernel::sema::MutexGuard<'static> {
    let m: &'static Mutex = (*c).internal.as_ref().unwrap();
    m.lock()
}

/// Unlink `node` from the queue (caller holds the internal mutex).
unsafe fn cond_unlink(c: pthread_cond_t, node: *mut WaiterNode) {
    let mut cur = (*c).head;
    let mut prev: *mut WaiterNode = core::ptr::null_mut();
    while let Some(n) = cur {
        if core::ptr::eq(n, node) {
            let next = (*n).next;
            if prev.is_null() {
                (*c).head = if next.is_null() { None } else { Some(next) };
            } else {
                (*prev).next = next;
            }
            (*n).next = core::ptr::null_mut();
            return;
        }
        prev = n;
        cur = if (*n).next.is_null() {
            None
        } else {
            Some((*n).next)
        };
    }
}

/// `pthread_cond_init`.
#[no_mangle]
pub extern "C" fn pthread_cond_init(cond: *mut pthread_cond_t, _attr: *const c_void) -> i32 {
    if cond.is_null() {
        errno::set(22);
        return 22;
    }
    if cond_slot_find(unsafe { *cond }).is_some() {
        return 16; // EBUSY: already initialized
    }
    prussia_rt::interrupts::free(|| unsafe {
        let slots = &mut *core::ptr::addr_of_mut!(COND_SLOTS);
        match slots.iter().position(|s| s.is_none()) {
            Some(i) => match Mutex::new() {
                Ok(m) => {
                    slots[i] = Some(CondSlot {
                        internal: Some(m),
                        head: None,
                        waiters: 0,
                    });
                    let slot_ptr = &raw mut slots[i];
                    *cond = (*slot_ptr).as_mut().unwrap() as *mut CondSlot;
                    0
                }
                Err(_) => 12,
            },
            None => 12,
        }
    })
}

/// `pthread_cond_destroy`.
#[no_mangle]
pub extern "C" fn pthread_cond_destroy(cond: *mut pthread_cond_t) -> i32 {
    if cond.is_null() {
        return 22;
    }
    let value = match cond_resolve(cond) {
        Some(v) => v,
        None => return 22,
    };
    let idx = match cond_slot_find(value) {
        Some(i) => i,
        None => return 22,
    };
    {
        let _guard = unsafe { cond_internal_lock(value) };
        let slot = unsafe { &*core::ptr::addr_of!(COND_SLOTS) };
        if slot[idx].as_ref().map(|s| s.waiters).unwrap_or(0) > 0 {
            return 16; // EBUSY
        }
    }
    unsafe {
        let slots = &mut *core::ptr::addr_of_mut!(COND_SLOTS);
        slots[idx] = None;
        *cond = core::ptr::null_mut();
    }
    0
}

fn cond_wait_inner(
    cond: pthread_cond_t,
    mutex: *mut pthread_mutex_t,
    deadline_us: Option<i64>,
) -> i32 {
    // Validate the user mutex slot before touching anything.
    if mutex_get(mutex).is_none() {
        errno::set(22);
        return 22;
    }
    let mut node = WaiterNode {
        sema: None,
        next: core::ptr::null_mut(),
        signalled: false,
    };
    let node_ptr = &mut node as *mut WaiterNode;
    {
        let _guard = unsafe { cond_internal_lock(cond) };
        let sema = match Sema::create(SemaConfig::signalling()) {
            Ok(s) => s,
            Err(_) => return 12,
        };
        node.sema = Some(sema);
        unsafe {
            node.next = (*cond).head.unwrap_or(core::ptr::null_mut());
            (*cond).head = Some(node_ptr);
            (*cond).waiters += 1;
        }
        // Enqueued before releasing the user mutex: a signal that
        // lands now finds our node under the internal lock.
        let _ = pthread_mutex_unlock(mutex);
    }
    // Block (or poll) on our own semaphore.
    let mut timed_out = false;
    match deadline_us {
        None => {
            let _ = node.sema.as_ref().unwrap().wait();
        }
        Some(deadline) => {
            let sema = node.sema.as_ref().unwrap();
            loop {
                if sema.try_wait().is_ok() {
                    break;
                }
                let now = crate::time::wall_now_us();
                if now >= deadline {
                    // Final check after the deadline: a signal that
                    // raced the timeout still counts as a wakeup.
                    timed_out = sema.try_wait().is_err();
                    break;
                }
                let _ = crate::time::usleep(1000);
            }
        }
    }
    {
        let _guard = unsafe { cond_internal_lock(cond) };
        unsafe {
            if !node.signalled {
                cond_unlink(cond, node_ptr);
            }
            (*cond).waiters = (*cond).waiters.saturating_sub(1);
        }
        if node.signalled {
            timed_out = false;
        }
    }
    // Delete our semaphore only after the internal lock is released:
    // signalers touch the node only while holding it.
    node.sema = None;
    let _ = pthread_mutex_lock(mutex);
    if timed_out {
        errno::set(116); // ETIMEDOUT (ps2dev newlib)
        116
    } else {
        0
    }
}

/// `pthread_cond_wait`.
#[no_mangle]
pub extern "C" fn pthread_cond_wait(
    cond: *mut pthread_cond_t,
    mutex: *mut pthread_mutex_t,
) -> i32 {
    let c = match cond_resolve(cond) {
        Some(v) => v,
        None => {
            errno::set(22);
            return 22;
        }
    };
    if cond_slot_find(c).is_none() {
        errno::set(22);
        return 22;
    }
    cond_wait_inner(c, mutex, None)
}

/// `pthread_cond_timedwait` (`abstime` is a wall-clock timespec with
/// the crate's `Timespec` layout: i64 seconds + i64 nanoseconds;
/// the nanosecond field's low 32 bits are what a 32-bit `long`
/// caller writes at offset 8, so both ABIs are accepted).
#[no_mangle]
pub extern "C" fn pthread_cond_timedwait(
    cond: *mut pthread_cond_t,
    mutex: *mut pthread_mutex_t,
    abstime: *const crate::time::Timespec,
) -> i32 {
    if abstime.is_null() {
        errno::set(22);
        return 22;
    }
    let c = match cond_resolve(cond) {
        Some(v) => v,
        None => {
            errno::set(22);
            return 22;
        }
    };
    if cond_slot_find(c).is_none() {
        errno::set(22);
        return 22;
    }
    let (sec, nsec) = unsafe { ((*abstime).tv_sec, (*abstime).tv_nsec) };
    if !(0..1_000_000_000).contains(&nsec) {
        errno::set(22);
        return 22;
    }
    let deadline_us = sec
        .saturating_mul(1_000_000)
        .saturating_add(nsec / 1000);
    cond_wait_inner(c, mutex, Some(deadline_us))
}

/// `pthread_cond_signal`: wake one waiter (no-op when none).
#[no_mangle]
pub extern "C" fn pthread_cond_signal(cond: *mut pthread_cond_t) -> i32 {
    let c = match cond_resolve(cond) {
        Some(v) => v,
        None => return 22,
    };
    if cond_slot_find(c).is_none() {
        return 22;
    }
    let _guard = unsafe { cond_internal_lock(c) };
    unsafe {
        if let Some(head) = (*c).head {
            (*c).head = if (*head).next.is_null() {
                None
            } else {
                Some((*head).next)
            };
            (*head).signalled = true;
            if let Some(s) = (*head).sema.as_ref() {
                let _ = s.signal();
            }
        }
    }
    0
}

/// `pthread_cond_broadcast`: wake every current waiter.
#[no_mangle]
pub extern "C" fn pthread_cond_broadcast(cond: *mut pthread_cond_t) -> i32 {
    let c = match cond_resolve(cond) {
        Some(v) => v,
        None => return 22,
    };
    if cond_slot_find(c).is_none() {
        return 22;
    }
    let _guard = unsafe { cond_internal_lock(c) };
    unsafe {
        let mut cur = (*c).head;
        (*c).head = None;
        while let Some(n) = cur {
            let next = (*n).next;
            (*n).signalled = true;
            if let Some(s) = (*n).sema.as_ref() {
                let _ = s.signal();
            }
            cur = if next.is_null() { None } else { Some(next) };
        }
    }
    0
}

/// `pthread_condattr_init` (stub; clock is always CLOCK_REALTIME here).
#[no_mangle]
pub extern "C" fn pthread_condattr_init(_attr: *mut c_void) -> i32 {
    0
}

/// `pthread_condattr_destroy` (stub).
#[no_mangle]
pub extern "C" fn pthread_condattr_destroy(_attr: *mut c_void) -> i32 {
    0
}

// --- Thread-specific data --------------------------------------------------

/// Opaque TLS key (`pthread_key_t`: pointer to a slot).
#[allow(non_camel_case_types)]
pub type pthread_key_t = *mut TlsKeySlot;

#[doc(hidden)]
pub struct TlsKeySlot {
    dtor: Option<extern "C" fn(*mut c_void)>,
}

const TLS_KEYS_MAX: usize = 32;
const TLS_ROWS_MAX: usize = 128;

static mut TLS_KEYS: [Option<TlsKeySlot>; TLS_KEYS_MAX] = [const { None }; TLS_KEYS_MAX];

struct TlsRow {
    tid: i32,
    values: [*mut c_void; TLS_KEYS_MAX],
}

static mut TLS_ROWS: [TlsRow; TLS_ROWS_MAX] = [const {
    TlsRow {
        tid: 0,
        values: [core::ptr::null_mut(); TLS_KEYS_MAX],
    }
}; TLS_ROWS_MAX];

fn tls_key_index(key: pthread_key_t) -> Option<usize> {
    if key.is_null() {
        return None;
    }
    let keys = unsafe { &*core::ptr::addr_of!(TLS_KEYS) };
    keys.iter().position(|s| {
        matches!(s, Some(slot) if core::ptr::eq(slot as *const TlsKeySlot, key as *const TlsKeySlot))
    })
}

fn tls_row_for(tid: i32, create: bool) -> Option<usize> {
    let rows = unsafe { &mut *core::ptr::addr_of_mut!(TLS_ROWS) };
    for (i, r) in rows.iter().enumerate() {
        if r.tid == tid {
            return Some(i);
        }
    }
    if !create {
        return None;
    }
    for (i, r) in rows.iter_mut().enumerate() {
        if r.tid == 0 {
            r.tid = tid;
            for v in r.values.iter_mut() {
                *v = core::ptr::null_mut();
            }
            return Some(i);
        }
    }
    None
}

fn tls_thread_exit() {
    let tid = prussia_kernel::thread::current_id();
    let row = match tls_row_for(tid, false) {
        Some(r) => r,
        None => return,
    };
    loop {
        let mut progressed = false;
        let mut i = 0;
        while i < TLS_KEYS_MAX {
            let value = unsafe {
                let rows = &mut *core::ptr::addr_of_mut!(TLS_ROWS);
                let v = rows[row].values[i];
                rows[row].values[i] = core::ptr::null_mut();
                v
            };
            if !value.is_null() {
                progressed = true;
                let keys = unsafe { &*core::ptr::addr_of!(TLS_KEYS) };
                if let Some(slot) = keys[i].as_ref() {
                    if let Some(dtor) = slot.dtor {
                        dtor(value);
                    }
                }
            }
            i += 1;
        }
        if !progressed {
            break;
        }
    }
    let rows = unsafe { &mut *core::ptr::addr_of_mut!(TLS_ROWS) };
    rows[row].tid = 0;
}

/// `pthread_key_create`.
#[no_mangle]
pub extern "C" fn pthread_key_create(
    key: *mut pthread_key_t,
    dtor: Option<extern "C" fn(*mut c_void)>,
) -> i32 {
    if key.is_null() {
        errno::set(22);
        return 22;
    }
    prussia_rt::interrupts::free(|| unsafe {
        let keys = &mut *core::ptr::addr_of_mut!(TLS_KEYS);
        match keys.iter().position(|s| s.is_none()) {
            Some(i) => {
                keys[i] = Some(TlsKeySlot { dtor });
                let slot_ptr = &raw mut keys[i];
                *key = (*slot_ptr).as_mut().unwrap() as *mut TlsKeySlot;
                0
            }
            None => 12,
        }
    })
}

/// `pthread_key_delete` (destructors are not run by deletion).
#[no_mangle]
pub extern "C" fn pthread_key_delete(key: pthread_key_t) -> i32 {
    let idx = match tls_key_index(key) {
        Some(i) => i,
        None => return 22,
    };
    unsafe {
        let keys = &mut *core::ptr::addr_of_mut!(TLS_KEYS);
        keys[idx] = None;
        let rows = &mut *core::ptr::addr_of_mut!(TLS_ROWS);
        for r in rows.iter_mut() {
            r.values[idx] = core::ptr::null_mut();
        }
    }
    0
}

/// `pthread_setspecific`.
#[no_mangle]
pub extern "C" fn pthread_setspecific(key: pthread_key_t, value: *const c_void) -> i32 {
    // Lock-free under interrupts-off: table updates are tiny and the
    // per-thread row is only touched by its owner thread. The
    // GetThreadId syscall is kept outside the critical section.
    let tid = prussia_kernel::thread::current_id();
    prussia_rt::interrupts::free(|| {
        let idx = match tls_key_index(key) {
            Some(i) => i,
            None => return 22,
        };
        match tls_row_for(tid, true) {
            Some(row) => {
                let rows = unsafe { &mut *core::ptr::addr_of_mut!(TLS_ROWS) };
                rows[row].values[idx] = value as *mut c_void;
                0
            }
            None => 12,
        }
    })
}

/// `pthread_getspecific`.
#[no_mangle]
pub extern "C" fn pthread_getspecific(key: pthread_key_t) -> *mut c_void {
    let idx = match tls_key_index(key) {
        Some(i) => i,
        None => return core::ptr::null_mut(),
    };
    let tid = prussia_kernel::thread::current_id();
    match tls_row_for(tid, false) {
        Some(row) => {
            let rows = unsafe { &*core::ptr::addr_of!(TLS_ROWS) };
            rows[row].values[idx]
        }
        None => core::ptr::null_mut(),
    }
}
