//! Minimal pthread subset over the EE kernel: `pthread_create`,
//! `pthread_join`, `pthread_detach`, and mutex init/lock/trylock/
//! unlock/destroy (on `prussia_kernel::sema::Mutex`).
//!
//! Layouts are this crate's own C ABI (opaque handles): `pthread_t`
//! is a pointer to a leaked join handle, `pthread_mutex_t` points
//! to a mutex slot in a static table. Condition variables are
//! intentionally not provided.

use crate::errno;
use core::ffi::c_void;
use prussia_kernel::sema::{Mutex, Sema, SemaConfig};
use prussia_kernel::thread::Thread;

/// Opaque thread handle (`pthread_t` in our ABI: pointer-sized).
#[allow(non_camel_case_types)]
pub type pthread_t = *mut PthreadInner;

/// Thread start routine (C ABI).
pub type PthreadStart = extern "C" fn(*mut c_void) -> *mut c_void;

/// Thread attributes (subset: stack size in bytes, priority).
/// Zero-initialized means defaults (8 KiB stack, priority 64).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct pthread_attr_t {
    /// Stack size in bytes (0 = default).
    pub stack_size: u32,
    /// Kernel priority (0 = default 64).
    pub priority: i32,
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
    let (stack_size, _priority) = if attr.is_null() {
        (0u32, 0i32)
    } else {
        let a = unsafe { &*attr };
        (a.stack_size, a.priority)
    };
    let _ = stack_size; // thread::spawn uses a fixed 8 KiB stack (EE parity)
    let done = match Sema::create(SemaConfig::signalling()) {
        Ok(s) => s,
        Err(_) => return 12,
    };
    let retval_slot: *mut *mut c_void = alloc::boxed::Box::into_raw(alloc::boxed::Box::new(
        core::ptr::null_mut::<c_void>(),
    ));
    let args = alloc::boxed::Box::new(StartArgs {
        start,
        arg,
        retval_slot,
        done_id: done.id(),
    });
    let args_ptr = alloc::boxed::Box::into_raw(args);
    let stack: &'static mut [u8] = alloc::boxed::Box::leak(alloc::boxed::Box::new([0u8; 8192]));
    let joined = Thread::create(pthread_trampoline, stack, 64).and_then(|th| {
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
            errno::set(-e.0.max(0));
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
    // retval slot intentionally leaked with the detached thread's
    // StartArgs box (reclaimed by the trampoline's writer side only
    // for the pointer cell; the cell itself leaks 4 bytes — accepted
    // for this subset, documented).
    0
}

/// Opaque mutex (`pthread_mutex_t` in our ABI: pointer to a slot).
#[allow(non_camel_case_types)]
pub type pthread_mutex_t = *mut MutexSlot;

#[doc(hidden)]
pub struct MutexSlot {
    mutex: Option<Mutex>,
}

static mut MUTEX_SLOTS: [Option<MutexSlot>; 8] = [const { None }; 8];

fn mutex_slot_find(p: pthread_mutex_t) -> Option<usize> {
    if p.is_null() {
        return None;
    }
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    slots.iter().position(|s| {
        matches!(s, Some(slot) if core::ptr::eq(slot as *const MutexSlot, p as *const MutexSlot))
    })
}

/// `pthread_mutex_init` (attr ignored).
#[no_mangle]
pub extern "C" fn pthread_mutex_init(mutex: *mut pthread_mutex_t, _attr: *const c_void) -> i32 {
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

/// `pthread_mutex_lock`.
#[no_mangle]
pub extern "C" fn pthread_mutex_lock(mutex: pthread_mutex_t) -> i32 {
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    let idx = match mutex_slot_find(mutex) {
        Some(i) => i,
        None => {
            errno::set(22);
            return 22;
        }
    };
    let m = slots[idx].as_ref().and_then(|s| s.mutex.as_ref());
    match m {
        Some(m) => {
            let _guard = m.lock();
            // Guard dropped at end of scope would unlock immediately;
            // real ownership is tracked by the caller discipline
            // (unlock must be called). Leak the guard via forget and
            // unlock manually in pthread_mutex_unlock.
            core::mem::forget(_guard);
            0
        }
        None => 22,
    }
}

/// `pthread_mutex_trylock`: 0 on acquire, EBUSY (16) if held.
#[no_mangle]
pub extern "C" fn pthread_mutex_trylock(mutex: pthread_mutex_t) -> i32 {
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    let idx = match mutex_slot_find(mutex) {
        Some(i) => i,
        None => return 22,
    };
    match slots[idx].as_ref().and_then(|s| s.mutex.as_ref()) {
        Some(m) => match m.try_lock() {
            Some(guard) => {
                core::mem::forget(guard);
                0
            }
            None => 16,
        },
        None => 22,
    }
}

/// `pthread_mutex_unlock`.
#[no_mangle]
pub extern "C" fn pthread_mutex_unlock(mutex: pthread_mutex_t) -> i32 {
    let slots = unsafe { &*core::ptr::addr_of!(MUTEX_SLOTS) };
    let idx = match mutex_slot_find(mutex) {
        Some(i) => i,
        None => {
            errno::set(22);
            return 22;
        }
    };
    match slots[idx].as_ref().and_then(|s| s.mutex.as_ref()) {
        Some(m) => {
            let _ = m.unlock();
            0
        }
        None => 22,
    }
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

/// `pthread_attr_init` (zeroes the attr).
#[no_mangle]
pub extern "C" fn pthread_attr_init(attr: *mut pthread_attr_t) -> i32 {
    if attr.is_null() {
        return 22;
    }
    unsafe {
        *attr = pthread_attr_t::default();
    }
    0
}

/// `pthread_attr_destroy` (no-op).
#[no_mangle]
pub extern "C" fn pthread_attr_destroy(_attr: *mut pthread_attr_t) -> i32 {
    0
}