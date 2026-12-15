//! ExecOSD probe (V3 `iop-kernel-complete` task 3): prints a
//! marker, then calls `prussia_kernel::exec_osd(&[])`
//! (`_ExecOSD(0, NULL)`), which never returns on a real kernel.
//! On PCSX2 the HLE kernel's handling is the documented PCSX2
//! limitation under test here; the HW campaign confirms the
//! browser launch. If the syscall ever returned, the wrapper
//! would spin forever, so reaching `OK` is impossible by
//! construction — the marker line is the observable.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[exec_osd] pre-exec-osd argc=0");
    prussia_kernel::exec_osd(&[]);
}
