//! Hardware CDVD baseline: loads Rust cdvdman + cdvdfsv + cdfs, drives
//! the EE CDVD client. Insert a PS disc before running for a full pass;
//! with no disc it still reports init/disk state. Parks at the end.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_fileio::{FileIo, O_RDONLY};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW CDVD");

    let man_ok = load_irx(&mut screen, "cdvdman", include_bytes!("../../assets/cdvdman-rs.irx"));
    let fsv_ok = load_irx(&mut screen, "cdvdfsv", include_bytes!("../../assets/cdvdfsv-rs.irx"));
    let cdfs_ok = load_irx(&mut screen, "cdfs", include_bytes!("../../assets/cdfs-rs.irx"));
    hw_delay_ms(500);

    let mut init_ok = false;
    match prussia_devices::cdvd::Cdvd::init() {
        Ok(mut cd) => {
            init_ok = true;
            screen.sayf(format_args!(
                "CDVD fsv={} man={}",
                cd.cdvdfsv_version(),
                cd.cdvdman_version()
            ));
            screen.sayf(format_args!("CDVD disk_ready={:?}", cd.disk_ready(1)));
            screen.sayf(format_args!("CDVD type={:?}", cd.get_disk_type()));
            match cd.search_file("\\SYSTEM.CNF;1") {
                Ok(Some(f)) => screen.sayf(format_args!(
                    "CDVD SYSTEM.CNF lsn={} size={}",
                    f.lsn, f.size
                )),
                Ok(None) => screen.say("CDVD SYSTEM.CNF NOT FOUND"),
                Err(e) => screen.sayf(format_args!("CDVD SEARCH ERR {:?}", e)),
            }
        }
        Err(e) => screen.sayf(format_args!("CDVD INIT ERR {:?}", e)),
    }

    match FileIo::init() {
        Ok(io) => match io.open("cdfs:/SYSTEM.CNF", O_RDONLY) {
            Ok(mut f) => {
                let mut buf = [0u8; 32];
                match f.read(&mut buf) {
                    Ok(n) => screen.sayf(format_args!("CDFS read n={}", n)),
                    Err(e) => screen.sayf(format_args!("CDFS READ ERR {:?}", e)),
                }
            }
            Err(e) => screen.sayf(format_args!("CDFS OPEN ERR {:?}", e)),
        },
        Err(e) => screen.sayf(format_args!("FILEIO INIT ERR {:?}", e)),
    }

    screen.sayf(format_args!(
        "SUMMARY loads man={} fsv={} cdfs={} init={}",
        man_ok as u8, fsv_ok as u8, cdfs_ok as u8, init_ok as u8
    ));
    screen.park();
}
