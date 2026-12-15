//! Hardware memory-card baseline (read-only): loads Rust sio2man, mcman
//! and mcserv, binds libmc and reports card info for slots 0 and 1.
//! Does not write to any card. Parks at the end.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_devices::mc_rpc::McCard;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW MC (READ-ONLY)");

    let sio2_ok = load_irx(&mut screen, "sio2man", include_bytes!("../../assets/sio2man-rs.irx"));
    let mcman_ok = load_irx(&mut screen, "mcman", include_bytes!("../../assets/mcman-rs.irx"));
    let mcserv_ok = load_irx(&mut screen, "mcserv", include_bytes!("../../assets/mcserv-rs.irx"));
    hw_delay_ms(500);

    let mut init_ok = false;
    match McCard::init() {
        Ok(mut mc) => {
            init_ok = true;
            screen.sayf(format_args!(
                "MC proto={:?} serv=0x{:x} man=0x{:x}",
                mc.proto(),
                mc.mcserv_version(),
                mc.mcman_version()
            ));
            for slot in 0..2 {
                match mc.get_info(0, slot) {
                    Ok(info) => screen.sayf(format_args!(
                        "MC slot{} type={} free={} fmt={} res={}",
                        slot, info.card_type, info.free_blocks, info.formatted, info.result
                    )),
                    Err(e) => screen.sayf(format_args!("MC slot{} INFO ERR {}", slot, e.0)),
                }
            }
        }
        Err(e) => screen.sayf(format_args!("MC INIT ERR {}", e.0)),
    }

    screen.sayf(format_args!(
        "SUMMARY loads sio2={} mcman={} mcserv={} init={}",
        sio2_ok as u8, mcman_ok as u8, mcserv_ok as u8, init_ok as u8
    ));
    screen.park();
}
