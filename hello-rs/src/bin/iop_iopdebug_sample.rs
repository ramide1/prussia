//! Rust iopdebug/ppctty IOP sample: load `iopdebug-rs.irx`
//! (IOP debugging library) and `ppctty-rs.irx` (PPC UART tty
//! device) and report the loader result. On PCSX2 `-elf`
//! module entries never execute, so the excepman handler
//! registration and the export table never happen there; the
//! load (`modres`) is what gets verified. `ppctty` exits
//! non-resident on a non-Deckard console by design (upstream
//! checks GM_IF bit 31), so `modres=1` is the expected PCSX2
//! result. Behaviour needs real hardware (a client module such
//! as ioptrap/thmon calling iop_dbg_set_handler, and a Deckard
//! for the PPC tty).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_iopdebug] start");

    for (tag, bytes) in [
        ("iopdebug", include_bytes!("../../assets/iopdebug-rs.irx").as_slice()),
        ("ppctty", include_bytes!("../../assets/ppctty-rs.irx").as_slice()),
        ("ioptrap", include_bytes!("../../assets/ioptrap-rs.irx").as_slice()),
        ("thmon", include_bytes!("../../assets/thmon-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_iopdebug] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_iopdebug] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_iopdebug] OK");
    prussia_kernel::exit(0);
}