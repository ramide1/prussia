//! Step-by-step std probe: each marker tells how far the EE got.
//!
//! Useful when a std feature regresses: the last printed marker is the
//! failing step. Run it in PCSX2 with the EE console log enabled.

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
    let inst = std::time::Instant::now();
    let _ = writeln!(out, "M2 instant {:?}", inst);
    let _ = writeln!(out, "M3 sleep");
    std::thread::sleep(Duration::from_millis(10));
    let _ = writeln!(out, "M4 sleep done {:?}", inst.elapsed());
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
