//! Global allocator over a static BSS heap region registered with the
//! EE kernel (`SetupHeap`/`EndOfHeap`), ps2sdk's heap model: the program
//! owns the region, the runtime manages it (cf. `_sbrk` in libcglue).
//!
//! First-fit free list with splitting and address-ordered coalescing.
//! Mutual exclusion comes from running every heap operation inside
//! `prussia_rt::interrupts::free`: thread switches on EE require an
//! interrupt, so heap ops are atomic w.r.t. other threads and handlers
//! (no LL/SC atomics — PCSX2's R5900 recompiler rejects them).

#![no_std]
#![deny(missing_docs)]

use core::alloc::{GlobalAlloc, Layout};
use core::ptr;

/// Size of the static heap region in bytes.
///
/// Constraint: `_start` sets SP to `0x20_0000` (2 MiB) and programs load
/// at `0x10_0000`, so heap BSS + other BSS must stay well below that —
/// a 1 MiB region was verified to overlap the stack (zero_bss wiped its
/// own frames). 512 KiB heap leaves ~512 KiB of stack. Raising SP in
/// `prussia_rt/src/routines.S` would allow a larger heap (V2).
pub const HEAP_SIZE: usize = 512 * 1024;

const HEADER_SIZE: usize = 16;
const MIN_BLOCK: usize = 32;

/// Block header at the start of every block (16 bytes).
#[repr(C, align(16))]
struct BlockHeader {
    size: u32,
    _reserved: u32,
    next: *mut u8,
}

#[repr(align(16))]
struct Region([u8; HEAP_SIZE]);

static mut REGION: Region = Region([0; HEAP_SIZE]);
static mut FREE_HEAD: *mut u8 = ptr::null_mut();
static mut INITED: bool = false;

fn region_base() -> *mut u8 {
    unsafe { ptr::addr_of_mut!(REGION.0) as *mut u8 }
}

fn header(base: *mut u8) -> *mut BlockHeader {
    base as *mut BlockHeader
}

fn block_size(base: *mut u8) -> usize {
    unsafe { (*header(base)).size as usize }
}

fn block_next(base: *mut u8) -> *mut u8 {
    unsafe { (*header(base)).next }
}

fn set_block(base: *mut u8, size: usize, next: *mut u8) {
    unsafe {
        let h = header(base);
        (*h).size = size as u32;
        (*h).next = next;
    }
}

fn align_up(addr: usize, align: usize) -> usize {
    (addr + align - 1) & !(align - 1)
}

/// Caller runs inside `interrupts::free`.
fn ensure_init() {
    if unsafe { INITED } {
        return;
    }
    let base = region_base();
    prussia_kernel::setup_heap(base, HEAP_SIZE as i32);
    unsafe {
        FREE_HEAD = base;
        INITED = true;
    }
    set_block(base, HEAP_SIZE, ptr::null_mut());
}

/// Caller runs inside `interrupts::free`.
fn alloc_locked(layout: Layout) -> *mut u8 {
    ensure_init();
    let align = layout.align().max(16);
    let mut cur = unsafe { FREE_HEAD };
    while !cur.is_null() {
        let bsize = block_size(cur);
        let user = align_up(cur as usize + HEADER_SIZE, align);
        let total = user + layout.size() - cur as usize;
        let consumed = align_up(total, 16);
        let next = block_next(cur);
        if consumed <= bsize {
            let remainder = bsize - consumed;
            let (final_size, new_head_next) = if remainder >= MIN_BLOCK {
                let rem_base = unsafe { cur.add(consumed) };
                set_block(rem_base, remainder, next);
                (consumed, rem_base)
            } else {
                (bsize, next)
            };
            set_block(cur, final_size, ptr::null_mut());
            if align > 16 {
                // Stash the block base just before the user pointer;
                // padding is >= 16 bytes because align >= 32 here.
                unsafe { ptr::write_unaligned((user - 8) as *mut usize, cur as usize) };
            }
            // Splice: free list head entry `cur` is replaced by remainder.
            unsafe {
                let mut link = &mut FREE_HEAD;
                while !(*link).is_null() && *link != cur {
                    link = &mut (*header(*link)).next;
                }
                *link = new_head_next;
            }
            return user as *mut u8;
        }
        cur = next;
    }
    ptr::null_mut()
}

/// Caller runs inside `interrupts::free`.
fn dealloc_locked(ptr: *mut u8, layout: Layout) {
    let align = layout.align().max(16);
    let base = if align > 16 {
        // SAFETY: written by alloc_locked just before the user pointer.
        unsafe { ptr::read_unaligned((ptr as usize - 8) as *const usize) as *mut u8 }
    } else {
        unsafe { ptr.sub(HEADER_SIZE) }
    };
    let mut size = block_size(base);
    // Find neighbours in address order.
    let mut prev: *mut u8 = ptr::null_mut();
    let mut cur = unsafe { FREE_HEAD };
    while !cur.is_null() && (cur as usize) < (base as usize) {
        prev = cur;
        cur = block_next(cur);
    }
    let mut next = cur;
    if !cur.is_null() && unsafe { base.add(size) } == cur {
        size += block_size(cur);
        next = block_next(cur);
    }
    if !prev.is_null() && unsafe { prev.add(block_size(prev)) } == base {
        set_block(prev, block_size(prev) + size, next);
    } else {
        set_block(base, size, next);
        if prev.is_null() {
            unsafe {
                FREE_HEAD = base;
            }
        } else {
            set_block(prev, block_size(prev), base);
        }
    }
}

/// The global allocator type. Use as
/// `#[global_allocator] static ALLOCATOR: EeHeap = EeHeap;`
pub struct EeHeap;

static C_HEAP: EeHeap = EeHeap;

/// C ABI `malloc` over the EE heap.
#[no_mangle]
pub extern "C" fn malloc(size: usize) -> *mut core::ffi::c_void {
    let layout = match Layout::from_size_align(size.max(1), 8) {
        Ok(l) => l,
        Err(_) => return core::ptr::null_mut(),
    };
    unsafe { C_HEAP.alloc(layout) as *mut core::ffi::c_void }
}

/// C ABI `calloc`.
#[no_mangle]
pub extern "C" fn calloc(count: usize, size: usize) -> *mut core::ffi::c_void {
    let total = match count.checked_mul(size) {
        Some(t) => t,
        None => return core::ptr::null_mut(),
    };
    let layout = match Layout::from_size_align(total.max(1), 8) {
        Ok(l) => l,
        Err(_) => return core::ptr::null_mut(),
    };
    let p = unsafe { C_HEAP.alloc(layout) };
    if !p.is_null() {
        unsafe { ptr::write_bytes(p, 0, total) };
    }
    p as *mut core::ffi::c_void
}

/// C ABI `realloc`: old capacity is recovered from the block header
/// (allocations here always use align <= 16 for C pointers).
#[no_mangle]
pub extern "C" fn realloc(ptr: *mut core::ffi::c_void, size: usize) -> *mut core::ffi::c_void {
    if ptr.is_null() {
        return malloc(size);
    }
    if size == 0 {
        free(ptr);
        return core::ptr::null_mut();
    }
    let base = unsafe { (ptr as *mut u8).sub(HEADER_SIZE) };
    let old_cap = block_size(base) - HEADER_SIZE;
    let layout = match Layout::from_size_align(size, 8) {
        Ok(l) => l,
        Err(_) => return core::ptr::null_mut(),
    };
    let new_ptr = unsafe { C_HEAP.alloc(layout) };
    if new_ptr.is_null() {
        return core::ptr::null_mut();
    }
    let n = core::cmp::min(old_cap, size);
    unsafe { ptr::copy_nonoverlapping(ptr as *const u8, new_ptr, n) };
    free(ptr);
    new_ptr as *mut core::ffi::c_void
}

/// C ABI `free` (pointer must come from malloc/calloc/realloc/aligned_alloc
/// or any EeHeap allocation with align <= 16).
#[no_mangle]
pub extern "C" fn free(ptr: *mut core::ffi::c_void) {
    if ptr.is_null() {
        return;
    }
    // SAFETY: caller guarantees ptr came from this heap (C contract).
    // Layout size is unused by dealloc_locked except the size==0 guard in
    // GlobalAlloc::dealloc, so drive dealloc_locked directly.
    let layout = Layout::from_size_align(1024, 8).expect("valid layout");
    prussia_rt::interrupts::free(|| unsafe { dealloc_locked(ptr as *mut u8, layout) });
}

/// C ABI `aligned_alloc` / POSIX `memalign` semantics.
#[no_mangle]
pub extern "C" fn aligned_alloc(alignment: usize, size: usize) -> *mut core::ffi::c_void {
    let layout = match Layout::from_size_align(size.max(1), alignment) {
        Ok(l) => l,
        Err(_) => return core::ptr::null_mut(),
    };
    unsafe { C_HEAP.alloc(layout) as *mut core::ffi::c_void }
}

/// C ABI `memalign`.
#[no_mangle]
pub extern "C" fn memalign(alignment: usize, size: usize) -> *mut core::ffi::c_void {
    aligned_alloc(alignment, size)
}

unsafe impl GlobalAlloc for EeHeap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if layout.size() == 0 {
            return layout.align() as *mut u8;
        }
        prussia_rt::interrupts::free(|| alloc_locked(layout))
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        if layout.size() == 0 {
            return;
        }
        prussia_rt::interrupts::free(|| dealloc_locked(ptr, layout));
    }
}
