//! Hardware smoke test (SCPH-7700x slim and other real PS2s): proves the
//! on-screen console, SIF execution of a tiny IOP module (blink marker),
//! and the Rust fileio server path. Output is on-screen (EEOut is not
//! visible on standalone hardware); the sample parks at the end — reset
//! the console to exit.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_fileio::{FileIo, SeekFrom, O_RDONLY};

const BLINK_IRX: &[u8] = include_bytes!("../../assets/blink.irx");
const MARKER_ADDR_UNCACHED: *const u32 = 0x2018_0000 as *const u32;
const EXPECTED_MARKER: u32 = 0xB1B1_B1B1;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW SMOKE");
    screen.say("SCPH-7700x SLIM BASELINE");
    screen.say("SCREEN+FONTS OK IF READABLE");

    // blink.irx DMAs a marker to EE RAM when its entry actually runs:
    // on real hardware this proves late-module execution end to end.
    let blink_loaded = load_irx(&mut screen, "blink", BLINK_IRX);
    for _ in 0..50 {
        hw_delay_ms(20);
    }
    let marker = unsafe { core::ptr::read_volatile(MARKER_ADDR_UNCACHED) };
    screen.sayf(format_args!(
        "BLINK marker=0x{:08x} {}",
        marker,
        if marker == EXPECTED_MARKER { "OK" } else { "FAIL" }
    ));

    // Rust fileio server over the resident fileio client.
    let fileio_loaded = load_irx(
        &mut screen,
        "fileio",
        include_bytes!("../../assets/fileio-rs.irx"),
    );
    hw_delay_ms(300);

    let mut fileio_ok = false;
    match FileIo::init() {
        Ok(io) => match io.open("rom0:ROMVER", O_RDONLY) {
            Ok(mut f) => {
                let mut buf = [0u8; 16];
                match f.read(&mut buf) {
                    Ok(n) => {
                        let s = core::str::from_utf8(&buf[..n.min(16)]).unwrap_or("<bad>");
                        screen.sayf(format_args!("ROMVER n={} {:?}", n, s));
                        fileio_ok = n == 16;
                        let _ = f.seek(0, SeekFrom::Start);
                    }
                    Err(e) => screen.sayf(format_args!("ROMVER READ ERR {:?}", e)),
                }
            }
            Err(e) => screen.sayf(format_args!("ROMVER OPEN ERR {:?}", e)),
        },
        Err(e) => screen.sayf(format_args!("FILEIO INIT ERR {:?}", e)),
    }

    screen.sayf(format_args!(
        "SUMMARY blink_load={} fileio_load={} fileio_read={}",
        blink_loaded as u8, fileio_loaded as u8, fileio_ok as u8
    ));
    screen.park();
}
