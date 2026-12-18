//! Step-by-step std probe: each marker tells how far the EE got.

#![no_std]
#![no_main]
#![feature(restricted_std)]

extern crate std;
extern crate prussia_std_support;

use core::fmt::Write;
use std::time::Duration;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "M1 start");
    let raw = unsafe { core::ptr::read_volatile(0x1000_1800usize as *const u32) };
    let _ = writeln!(out, "M2a t3 raw {}", raw);
    let _ = writeln!(out, "M2b mode {:08x}", unsafe { core::ptr::read_volatile(0x1000_1810usize as *const u32) });
    let x: u64 = 123456789;
    let y = x / 147456;
    let _ = writeln!(out, "M2b1 div {} mod {}", y, x % 147456);
    let c = unsafe { core::ptr::read_volatile(0x1000_1800usize as *const u32) } as u64;
    let secs = (c / 147456000) as i64;
    let rem = c % 147456000;
    let n = ((rem * 1_000_000_000) / 147456000) as u32;
    let _ = writeln!(out, "M2b2 manual secs {} rem {} n {}", secs, rem, n);
    unsafe { core::ptr::write_volatile(0x1000_1810usize as *mut u32, 0x80) };
    let _ = writeln!(out, "M2b3 after mode write");
    let mut k = 0;
    while k < 6 {
        let raw = unsafe { core::ptr::read_volatile(0x1000_1800usize as *const u32) };
        let mode = unsafe { core::ptr::read_volatile(0x1000_1810usize as *const u32) };
        let _ = writeln!(out, "C{} raw {} mode {:08x}", k, raw, mode);
        let mut x: u64 = 0;
        let mut j = 0u32;
        while j < 3_000_000 {
            x = x.wrapping_add(j as u64);
            j += 1;
        }
        core::hint::black_box(x);
        k += 1;
    }
    let inst = std::time::Instant::now();
    let _ = writeln!(out, "M2c instant {:?}", inst);
    let _ = writeln!(out, "M3 sleep");
    std::thread::sleep(Duration::from_millis(10));
    let _ = writeln!(out, "M4 sleep done");
    let _ = writeln!(out, "M5 args count {}", std::env::args().count());
    let _ = writeln!(out, "M6 direct stdout write");
    {
        use std::io::Write;
        let mut so = std::io::stdout();
        let _ = so.write_all(b"[direct stdout]\n");
        let _ = so.flush();
    }
    let _ = writeln!(out, "M7 println");
    std::println!("[println]");
    let _ = writeln!(out, "M8 done");
    prussia_kernel::exit(0);
}
