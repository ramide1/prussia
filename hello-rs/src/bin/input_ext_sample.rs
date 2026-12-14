//! Input-extended smoke check: mouse/keyboard/multitap/remote
//! clients must fail gracefully (typed errors, no hangs) when their
//! IOP servers/devices are absent — the expected state on PCSX2
//! `-elf` boot — and multitap port count must come from padman when
//! available.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_pad::keyboard::Keyboard;
use prussia_pad::mouse::Mouse;
use prussia_pad::multitap;
use prussia_pad::remote::Remote;
use prussia_pad::Pad;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[input_ext] start");

    match Mouse::init() {
        Ok(mut mouse) => match mouse.read() {
            Ok(d) => {
                let _ = writeln!(out, "[input_ext] mouse x={} y={} wheel={} buttons=0x{:x}", d.x, d.y, d.wheel, d.buttons);
            }
            Err(e) => {
                let _ = writeln!(out, "[input_ext] mouse read err: {:?}", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[input_ext] mouse unavailable (expected on PCSX2): {:?}", e);
        }
    }

    match prussia_fileio::FileIo::init() {
        Ok(io) => match Keyboard::init(&io) {
            Ok(mut kbd) => match kbd.read_char() {
                Ok(Some(c)) => {
                    let _ = writeln!(out, "[input_ext] kbd char={:?}", c as char);
                }
                Ok(None) => {
                    let _ = writeln!(out, "[input_ext] kbd EOF");
                }
                Err(e) => {
                    let _ = writeln!(out, "[input_ext] kbd read err: {:?}", e);
                }
            },
            Err(e) => {
                let _ = writeln!(out, "[input_ext] keyboard unavailable (expected): {:?}", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[input_ext] fileio init err: {:?}", e);
        }
    }

    match Pad::init() {
        Ok(mut pad) => match multitap::max_port(&mut pad) {
            Ok(max) => {
                let _ = writeln!(out, "[input_ext] multitap max_port={}", max);
            }
            Err(e) => {
                let _ = writeln!(out, "[input_ext] multitap err: {:?}", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[input_ext] pad unavailable (expected on PCSX2): {:?}", e);
        }
    }

    match Remote::init() {
        Ok(mut remote) => {
            let _ = writeln!(out, "[input_ext] remote type={}", remote.module_type());
            match remote.open(0) {
                Ok(()) => {
                    let d = remote.read();
                    let _ = writeln!(out, "[input_ext] remote status=0x{:x} button=0x{:x} front=0x{:x}", d.status, d.button, d.front_button);
                }
                Err(e) => {
                    let _ = writeln!(out, "[input_ext] remote open err: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[input_ext] remote unavailable (expected): {:?}", e);
        }
    }

    let _ = writeln!(out, "[input_ext] OK");
    prussia_kernel::exit(0);
}
