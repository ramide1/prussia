//! Minor EE clients sample: SIOR serial server thread, poweroff
//! callback thread, ps2snd (libsd over RPC), USB camera and SECR
//! security clients. On PCSX2 `-elf` the late-loaded IOP servers
//! (ps2snd/camera/secr/poweroff) do not register (see capability
//! map), so their inits fail with typed bind errors; the EE-local
//! SIOR server thread always starts. Everything is exercised
//! gracefully -- no shutdown/poweroff call is ever issued.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::camera::Ps2Cam;
use prussia_devices::poweroff::Poweroff;
use prussia_devices::secr::Secr;
use prussia_ps2snd::Ps2Snd;

static mut SIOR_STACK: [u8; 4096] = [0; 4096];
static mut POFF_COUNT: i32 = 0;

fn on_power_button(arg: *mut core::ffi::c_void) {
    unsafe {
        let v = core::ptr::read_volatile(core::ptr::addr_of!(POFF_COUNT));
        core::ptr::write_volatile(core::ptr::addr_of_mut!(POFF_COUNT), v + 1);
    }
    let _ = arg;
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[devices3] start");

    // SIOR EE server (local thread; always succeeds).
    let stack = unsafe { &mut *core::ptr::addr_of_mut!(SIOR_STACK) };
    match prussia_devices::sior::init(0x50, stack) {
        Ok(tid) => {
            let _ = writeln!(out, "[devices3] sior thread={}", tid);
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] sior init err {}", e.0);
        }
    }
    // Second init is a no-op Ok(0) upstream.
    let stack = unsafe { &mut *core::ptr::addr_of_mut!(SIOR_STACK) };
    match prussia_devices::sior::init(0x50, stack) {
        Ok(tid) => {
            let _ = writeln!(out, "[devices3] sior reinit={} (0 expected)", tid);
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] sior reinit err {}", e.0);
        }
    }

    // Poweroff: bind + callback thread. Never shutdown.
    match Poweroff::init() {
        Ok(mut poff) => {
            let _ = writeln!(
                out,
                "[devices3] poweroff bound={} cb_thread={}",
                poff.bound(),
                poff.thread_id()
            );
            let _old = poff.set_callback(
                Some(on_power_button),
                core::ptr::null_mut(),
            );
            match poff.change_thread_priority(0x70) {
                Ok(()) => {
                    let _ = writeln!(out, "[devices3] poweroff prio ok");
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] poweroff prio err {}", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] poweroff init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    // ps2snd: libsd-compatible accessors + stubs + stream queries.
    match Ps2Snd::init(0) {
        Ok(mut snd) => {
            match snd.get_param(0) {
                Ok(v) => {
                    let _ = writeln!(out, "[devices3] ps2snd param0=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] ps2snd get_param err {}", e.0);
                }
            }
            match snd.query_max_free_mem_size() {
                Ok(v) => {
                    let _ = writeln!(out, "[devices3] ps2snd maxfree={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] ps2snd maxfree err {}", e.0);
                }
            }
            // Upstream stubs: note/pitch return 0, batch/block return -1.
            let pitch = snd.note_to_pitch(60, 0, 60, 0);
            let _ = writeln!(out, "[devices3] ps2snd note2pitch stub={}", pitch);
            match snd.block_trans(0, 0, 0, 0) {
                Ok(v) => {
                    let _ = writeln!(out, "[devices3] ps2snd block_trans={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] ps2snd block_trans err {} (stub)", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] ps2snd init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    // USB camera client.
    match Ps2Cam::init(0) {
        Ok(mut cam) => {
            match cam.get_irx_version() {
                Ok(v) => {
                    let _ = writeln!(out, "[devices3] cam irxver=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] cam version err {}", e.0);
                }
            }
            match cam.get_device_count() {
                Ok(v) => {
                    let _ = writeln!(out, "[devices3] cam count={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices3] cam count err {}", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] cam init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    // SECR security client (seven secrman binds).
    match Secr::init() {
        Ok(_secr) => {
            let _ = writeln!(out, "[devices3] secr bound");
        }
        Err(e) => {
            let _ = writeln!(out, "[devices3] secr init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[devices3] OK");
    prussia_kernel::exit(0);
}
