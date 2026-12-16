//! libprofglue smoke: `gprof_start`, direct `__mcount` records
//! plus one real `_mcount` asm-stub call, a short busy spin so
//! the 1 kHz sampling alarm fires, then `gprof_stop` without
//! dump. Finite and self-terminating.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[inline(never)]
fn busy(x: u32) -> u32 {
    let mut v = x;
    for _ in 0..1000 {
        v = v.wrapping_mul(1664525).wrapping_add(1013904223);
    }
    v
}

extern "C" {
    fn _mcount();
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[prof] start");

    prussia_libc::prof::gprof_start();
    let r1 = busy(12345);
    // Direct C-handler records (frompc=selfpc=busy addr).
    let f = busy as usize as u32;
    prussia_libc::prof::__mcount(f, f);
    prussia_libc::prof::__mcount(f, f);
    // Real _mcount stub call: $at = caller pc (busy), jal _mcount.
    unsafe {
        core::arch::asm!(
            "move $at, {t}; jal _mcount; nop",
            t = in(reg) f as usize,
            out("$2") _, out("$3") _, out("$4") _, out("$5") _, out("$6") _, out("$7") _,
            out("$8") _, out("$9") _, out("$10") _, out("$11") _,
            out("$12") _, out("$13") _, out("$14") _, out("$15") _,
            out("$24") _, out("$25") _,
            options(nostack),
        );
    }
    let r2 = busy(r1);
    // Spin ~50 ms so timer samples accumulate (pc stays 0 in
    // gp until __mcount sets it; histogram bucket may stay 0 —
    // what matters is no crash and clean stop).
    let t0 = prussia_rt::cop0::TimerCount::load().value();
    while prussia_rt::cop0::TimerCount::load().value().wrapping_sub(t0) < 14_700_000 {
        core::hint::spin_loop();
    }
    prussia_libc::prof::gprof_stop(core::ptr::null(), 0);
    let _ = writeln!(out, "[prof] r2={} OK", r2);
    prussia_kernel::exit(0);
}
