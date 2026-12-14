#![no_std]
#![no_main]

use core::fmt::Write;

extern crate alloc;
extern crate panic_halt;

use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[repr(align(64))]
struct Aligned64(u8);

#[no_mangle]
fn main() -> ! {
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[alloc_sample] start");

    let mut v: Vec<u32> = Vec::new();
    for i in 0..1000u32 {
        v.push(i);
    }
    let sum: u32 = v.iter().sum();
    let _ = writeln!(out, "[alloc_sample] vec len={} sum={}", v.len(), sum);

    let mut s = String::from("hello ");
    s.push_str("heap");
    let _ = writeln!(out, "[alloc_sample] string={} len={}", s, s.len());

    let b = Box::new(42u32);
    let _ = writeln!(out, "[alloc_sample] box={}", *b);

    // Reuse pattern: repeated alloc/free must not exhaust the heap.
    let mut rounds_ok = 0;
    for _ in 0..200 {
        let mut tmp: Vec<u8> = Vec::with_capacity(4096);
        tmp.resize(4096, 0xAB);
        if tmp[4095] == 0xAB {
            rounds_ok += 1;
        }
    }
    let _ = writeln!(out, "[alloc_sample] rounds_ok={}/200", rounds_ok);

    // Alignment: 64-byte aligned allocation must really be 64-aligned.
    let a = Box::new(Aligned64(7));
    let addr = &*a as *const Aligned64 as usize;
    let _ = writeln!(out, "[alloc_sample] align64 addr={} mod64={} val={}", addr, addr % 64, a.0);

    let _ = writeln!(out, "[alloc_sample] OK");
    prussia_kernel::exit(0);
}
