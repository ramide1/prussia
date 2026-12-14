//! "Blink" IOP module, rewritten on `prussia_iop_kernel`: the module
//! entry spawns a worker thread that arms a kernel alarm, waits on a
//! semaphore signalled by the alarm handler, then DMAs a magic marker
//! word to EE RAM at `0x1800000` and stays resident. The EE-side
//! sample (`iop_blink_sample`) verifies the marker landed.

#![no_std]
#![no_main]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_rt::imports::{sceSifDmaStat, sceSifSetDma, SifDmaTransfer};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};
use prussia_iop_kernel::sema::{Sema, SemaConfig};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_kernel::timer;

irx_id!("PrussiaBlink", 1, 1);

/// EE RAM address the marker is DMA'd to (read back uncached by the EE).
const EE_MARKER_DEST: *mut u8 = 0x0180_0000 as *mut u8;
/// Marker value written on alarm expiry.
const MARKER: u32 = 0xB1B1_B1B1;

static mut MARKER_WORD: u32 = MARKER;
static mut ALARM_SEMA_ID: i32 = -1;
static mut DONE_SEMA_ID: i32 = -1;

/// Alarm handler (interrupt context): signal the worker's semaphore.
extern "C" fn on_alarm(_arg: *mut c_void) -> u32 {
    let id = unsafe { ALARM_SEMA_ID };
    if id >= 0 {
        let _ = Sema::i_signal_id(id);
    }
    0
}

fn dma_marker(value: u32) {
    unsafe {
        let word = core::hint::black_box(&raw mut MARKER_WORD);
        *word = value;
        let dmat = SifDmaTransfer {
            src: word as *mut u8,
            dest: EE_MARKER_DEST,
            size: 4,
            attr: 0,
        };
        let mut qid = sceSifSetDma(&dmat, 1);
        while qid == 0 {
            qid = sceSifSetDma(&dmat, 1);
        }
        while sceSifDmaStat(qid) >= 0 {}
    }
}

extern "C" fn worker(_arg: *mut c_void) {
    // Binary semaphore the alarm handler signals after 500 ms.
    let sema = match Sema::create(SemaConfig::signalling()) {
        Ok(s) => s,
        Err(_) => return,
    };
    unsafe {
        ALARM_SEMA_ID = sema.id();
    }

    // Arm the alarm at now + 500 ms (kernel system-clock units).
    let mut when = timer::get_system_time();
    let delta = timer::usec_to_sysclock(500_000);
    let (lo, carry) = when.lo.overflowing_add(delta.lo);
    when.lo = lo;
    when.hi = when.hi.wrapping_add(delta.hi).wrapping_add(carry as u32);
    let _ = timer::set_alarm(&when, on_alarm, core::ptr::null_mut());

    // Sleep until the alarm fires, then blink the marker to EE RAM.
    let _ = sema.wait();
    dma_marker(MARKER);

    let done = unsafe { DONE_SEMA_ID };
    if done >= 0 {
        let _ = Sema::i_signal_id(done);
    }
    // Thread returns here; the IOP kernel exits it. Semaphore object
    // is deleted by Drop (after return would be too late to matter).
    core::mem::forget(sema);
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    // Completion semaphore so _start returns only after the blink.
    let done = match Sema::create(SemaConfig::signalling()) {
        Ok(s) => s,
        Err(_) => return MODULE_RESIDENT_END,
    };
    unsafe {
        DONE_SEMA_ID = done.id();
    }

    match Thread::spawn_with_stack(worker, 40, 0x2000) {
        Ok(thread) => {
            if thread.start(core::ptr::null_mut()).is_ok() {
                let _ = done.wait();
            }
            core::mem::forget(thread);
        }
        Err(_) => {}
    }
    core::mem::forget(done);
    MODULE_RESIDENT_END
}
