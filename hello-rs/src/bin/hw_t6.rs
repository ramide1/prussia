//! FileIo write-path bisect (single HW run, then exits):
//!   A: open+close mc0:/T6A.TXT            (no write)
//!   B: open+write(0 bytes)+close mc0:/T6B.TXT
//!   C: open+write 16B from align(16) static+close mc0:/T6C.TXT
//!   D: open+write 16B from misaligned literal+close mc0:/T6D.TXT
//! The last file created (empty) marks the hanging step; earlier
//! files holding "HW_T6 OK\n" (8 bytes) passed. EEOut mirrors steps.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};

#[repr(align(16))]
struct Aligned16([u8; 16]);

static mut ALIGNED_DATA: Aligned16 = Aligned16(*b"HW_T6 OK\n\0\0\0\0\0\0\0");

fn say(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t6] {}", s);
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn step(io: &FileIo, tag: &str, path: &str, data: Option<&[u8]>) {
    say(tag);
    let mut f = match io.open(path, O_RDWR | O_CREAT | O_TRUNC) {
        Ok(f) => f,
        Err(_) => {
            say("open err");
            return;
        }
    };
    if let Some(data) = data {
        match f.write(data) {
            Ok(n) => {
                let _ = writeln!(prussia_debug::EEOut, "[hw_t6] wrote {}", n);
            }
            Err(_) => say("write err"),
        }
    }
    match f.close() {
        Ok(_) => say("close ok"),
        Err(_) => say("close err"),
    }
    delay_ms(1000);
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    say("start");
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(_) => {
            say("fileio init err");
            prussia_kernel::exit(1);
        }
    };
    say("fileio ok");

    step(&io, "A open+close", "mc0:/T6A.TXT", None);
    step(&io, "B write0", "mc0:/T6B.TXT", Some(&[]));
    let aligned = unsafe { &(*core::ptr::addr_of_mut!(ALIGNED_DATA)).0 };
    step(&io, "C aligned write", "mc0:/T6C.TXT", Some(aligned));
    step(&io, "D misaligned write", "mc0:/T6D.TXT", Some(b"HW_T6 OK\n"));

    say("exit");
    prussia_kernel::exit(0);
}
