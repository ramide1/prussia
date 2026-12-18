//! Minimal std sample: proves that `std` links and runs on the EE
//! (F0) and exercises the first PAL pieces (F1): stdio, args, time,
//! sleep and the panic handler.

#![no_std]
#![no_main]
#![feature(restricted_std)]

extern crate std;
// Runtime hooks for the PS2 PAL of std (timer + sleep).
extern crate prussia_std_support;

use core::fmt::Write;
use std::time::{Duration, Instant, SystemTime};

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[std_sample] start");

    std::println!("[std_sample] println via std::io::stdout");

    for (i, a) in std::env::args().enumerate() {
        let _ = writeln!(out, "[std_sample] arg[{}]={}", i, a);
    }

    let t0 = Instant::now();
    std::thread::sleep(Duration::from_millis(50));
    let elapsed = t0.elapsed();
    let _ = writeln!(
        out,
        "[std_sample] sleep 50ms -> {:?} (>= 50ms: {})",
        elapsed,
        elapsed >= Duration::from_millis(50)
    );

    let sys = SystemTime::now();
    let _ = writeln!(
        out,
        "[std_sample] SystemTime since epoch {:?}",
        sys.duration_since(std::time::UNIX_EPOCH)
    );

    let mut v: std::vec::Vec<u8> = std::vec::Vec::new();
    v.push(1);
    v.push(2);
    let _ = writeln!(out, "[std_sample] vec={:?} len={}", v.as_slice(), v.len());

    let _ = writeln!(out, "[std_sample] OK");
    // Deliberate: exercises the std panic handler (the sample has no
    // panic_halt; std's runtime prints and aborts).
    std::panic!("std panic path");
}
