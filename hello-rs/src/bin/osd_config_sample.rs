//! OSD config (`prussia_kernel::osd_config`), kernel-table
//! introspection, timer base time/prescale and machine info:
//! prints the live values, round-trips setters with the current
//! values (no-ops), and checks the BCD clock conversion against
//! the known JST->GMT result. PCSX2 HLE answers the syscalls
//! with its defaults; on HW these read the real OSD NVRAM block.

#![no_std]
#![no_main]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_debug::EEOut;
use prussia_kernel::handlers::{
    get_exception_handler, get_syscall_handler,
};
use prussia_kernel::osd_config as osd;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();

    let mut param = osd::ConfigParam::default();
    osd::get_config_param(&mut param);
    let _ = writeln!(EEOut, "osd bits=0x{:08x} ver={} early_jap={}", param.bits(), param.version(), param.is_early_jap());
    let _ = writeln!(EEOut, "language={} (field {})", osd::language(), param.language());
    let _ = writeln!(EEOut, "timezone={} min screen={} spdif={}", osd::timezone(), osd::tv_screen_type(), osd::is_spdif_enabled());
    let _ = writeln!(EEOut, "datefmt={} timefmt={} dst={}", osd::date_format(), osd::time_format(), osd::is_daylight_saving_enabled());

    // Setter round-trips with current values (no-op writes).
    osd::set_tv_screen_type(osd::tv_screen_type());
    osd::set_timezone(osd::timezone());
    osd::set_spdif_enabled(osd::is_spdif_enabled());
    let lang = osd::language();
    osd::set_language(lang);
    let _ = writeln!(EEOut, "roundtrip language={} tz={}", osd::language(), osd::timezone());

    // BCD clock: 2026-12-15 12:34:56 JST -> GMT (-9h) = 03:34:56.
    let mut clock = osd::OsdClock {
        stat: 0,
        second: 0x56,
        minute: 0x34,
        hour: 0x12,
        pad: 0,
        day: 0x15,
        month: 0x12,
        year: 0x26,
    };
    osd::convert_to_gmt_time(&mut clock);
    let ok = clock.hour == 0x03 && clock.minute == 0x34 && clock.second == 0x56 && clock.day == 0x15;
    let _ = writeln!(
        EEOut,
        "gmt clock {:04x} {:02x}:{:02x}:{:02x} {}",
        clock.year, clock.hour, clock.minute, clock.second, if ok { "PASS" } else { "FAIL" }
    );

    // Kernel introspection + machine info (values are informational).
    let _ = writeln!(EEOut, "SetGsCrt handler=0x{:08x}", get_syscall_handler(2));
    let _ = writeln!(EEOut, "exception handler[0]=0x{:08x}", get_exception_handler(0));
    let _ = writeln!(EEOut, "gp=0x{:08x} machine={} memsize={}", prussia_kernel::get_gp(), prussia_kernel::machine_type(), prussia_kernel::get_memory_size());
    let _ = writeln!(EEOut, "prescale(uninit)=0x{:08x}", prussia_kernel::timers::get_timer_pre_scale_factor() as u32);

    // Timer counter lifecycle + base time.
    if prussia_kernel::timers::init_timer(0).is_ok() {
        let _ = prussia_kernel::timers::start_timer_system_time();
        match prussia_kernel::timers::alloc_counter() {
            Ok(id) => {
                let started = prussia_kernel::timers::start_counter(id);
                let count = prussia_kernel::timers::get_timer_count(id);
                let base = prussia_kernel::timers::get_timer_base_time(id);
                let _ = writeln!(EEOut, "counter id={} started={:?} count>0={} base=0x{:x}", id, started, count > 0, base);
                let _ = prussia_kernel::timers::stop_counter(id);
                let _ = prussia_kernel::timers::free_counter(id);
            }
            Err(e) => {
                let _ = writeln!(EEOut, "alloc_counter err {:?}", e);
            }
        }
        let _ = prussia_kernel::timers::end_timer();
    }

    let _ = writeln!(EEOut, "osd_config_sample {}", if ok { "OK" } else { "FAIL" });
    prussia_kernel::exit(0);
}
