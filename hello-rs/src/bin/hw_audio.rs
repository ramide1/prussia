//! Hardware audio baseline: loads Rust libsd + sdrdrv, binds SDR,
//! transfers a silent ADPCM block to SPU2 RAM and key-on/key-off
//! voice 0 (silent). Proves the EE<->IOP audio path without sound.
//! Parks at the end.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_sdr::{switch, vparam, Sdr};

const SDRAM_VOICE_ADDR: u32 = 0x501000;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW AUDIO (SILENT)");

    let libsd_ok = load_irx(&mut screen, "libsd", include_bytes!("../../assets/libsd-rs.irx"));
    let sdr_ok = load_irx(&mut screen, "sdrdrv", include_bytes!("../../assets/sdrdrv-rs.irx"));
    hw_delay_ms(500);

    let mut init_ok = false;
    let mut trans_ok = false;
    match Sdr::init() {
        Ok(mut sdr) => {
            init_ok = true;
            let r = sdr.remote(prussia_sdr::CMD_INIT, [0, 0, 0, 0, 0, 0]);
            screen.sayf(format_args!("SDR remote INIT ret={}", r));

            let silence = [0u8; 128];
            match sdr.trans_to_iop(&silence, SDRAM_VOICE_ADDR) {
                Ok(()) => {
                    trans_ok = true;
                    screen.say("SDR silence transferred");
                }
                Err(e) => screen.sayf(format_args!("SDR TRANS ERR {:?}", e)),
            }

            sdr.set_addr(0, SDRAM_VOICE_ADDR as i32);
            sdr.set_param(vparam::VOLL, 0x3fff);
            sdr.set_param(vparam::VOLR, 0x3fff);
            sdr.set_param(vparam::PITCH, 0x1000);
            let adsr1 = (0 << 15) | (0x1f << 8) | (0xf << 4) | 0xf;
            sdr.set_param(vparam::ADSR1, adsr1);
            let on_ret = sdr.set_switch(switch::KON, 1);
            hw_delay_ms(500);
            let off_ret = sdr.set_switch(switch::KOFF, 1);
            screen.sayf(format_args!("SDR keyon={} keyoff={}", on_ret, off_ret));
        }
        Err(e) => screen.sayf(format_args!("SDR INIT ERR {:?}", e)),
    }

    screen.sayf(format_args!(
        "SUMMARY loads libsd={} sdrdrv={} init={} trans={}",
        libsd_ok as u8, sdr_ok as u8, init_ok as u8, trans_ok as u8
    ));
    screen.park();
}
