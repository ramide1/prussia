//! Hardware pad baseline: loads Rust sio2man + padman, binds the EE pad
//! client and polls port 0 for about 6 seconds. Press buttons/sticks
//! during that window; changes are shown on screen. Parks at the end.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_pad::{ButtonStatus, Pad};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW PAD");
    screen.say("PRESS BUTTONS NOW");

    let sio2_ok = load_irx(&mut screen, "sio2man", include_bytes!("../../assets/sio2man-rs.irx"));
    let pad_ok = load_irx(&mut screen, "padman", include_bytes!("../../assets/padman-rs.irx"));
    hw_delay_ms(500);

    let mut init_ok = false;
    let mut read_ok = false;
    match Pad::init() {
        Ok(mut pad) => {
            init_ok = true;
            match pad.port_max() {
                Ok(n) => screen.sayf(format_args!("PAD port_max={}", n)),
                Err(e) => screen.sayf(format_args!("PAD port_max ERR {}", e.0)),
            }
            match pad.open(0, 0) {
                Ok(port) => {
                    screen.sayf(format_args!(
                        "PAD open0 state={:?} req={:?}",
                        port.state(),
                        port.req_state()
                    ));
                    let mut status = ButtonStatus::default();
                    let mut last_pressed: u16 = 0xffff;
                    for _ in 0..60 {
                        let n = port.read(&mut status);
                        read_ok = n > 0 || status.ok != 0;
                        let pressed = status.pressed();
                        if pressed != last_pressed {
                            last_pressed = pressed;
                            screen.sayf(format_args!(
                                "PAD read={} ok={} pressed=0x{:04x} L{} {} R{} {}",
                                n,
                                status.ok,
                                pressed,
                                status.ljoy_h,
                                status.ljoy_v,
                                status.rjoy_h,
                                status.rjoy_v
                            ));
                        }
                        hw_delay_ms(100);
                        screen.wait_vsync();
                    }
                    match port.close() {
                        Ok(r) => screen.sayf(format_args!("PAD close r={}", r)),
                        Err(e) => screen.sayf(format_args!("PAD close ERR {}", e.0)),
                    }
                }
                Err(e) => screen.sayf(format_args!("PAD open0 ERR {}", e.0)),
            }
        }
        Err(e) => screen.sayf(format_args!("PAD INIT ERR {:?}", e)),
    }

    screen.sayf(format_args!(
        "SUMMARY loads sio2={} pad={} init={} read={}",
        sio2_ok as u8, pad_ok as u8, init_ok as u8, read_ok as u8
    ));
    screen.park();
}
