//! Hardware USB-storage baseline: loads Rust usbd + bdm + bdmfs_fatfs +
//! usbhdfsd, then (on a FAT32 stick) stats the volume, writes/reads back
//! PRUSSIA_HW.TXT at the stick root and finally flushes the full screen
//! log to that file. The stick must be FAT32 (exFAT not supported yet).
//! Parks at the end; reset the console to exit.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

use prussia_fileio::{FileIo, SeekFrom, O_CREAT, O_RDWR, O_TRUNC};

static mut READBACK: [u8; 64] = [0; 64];

fn try_stat(screen: &mut Screen, io: &FileIo) -> bool {
    for path in ["mass:/", "mass:", "usb:/", "usb:"] {
        match io.getstat(path) {
            Ok(st) => {
                screen.sayf(format_args!(
                    "STAT {} mode=0x{:x} size={} dir={}",
                    path,
                    st.mode,
                    st.size_bytes(),
                    st.is_dir() as u8
                ));
                return true;
            }
            Err(e) => screen.sayf(format_args!("STAT {} ERR {:?}", path, e)),
        }
    }
    false
}

/// Try the write/read-back test; on success returns the path that worked.
fn try_write_test(screen: &mut Screen, io: &FileIo) -> Option<&'static str> {
    const TEXT: &[u8] = b"PRUSSIA HW USB OK\n";
    for path in [
        "mass:/PRUSSIA_HW.TXT",
        "mass:PRUSSIA_HW.TXT",
        "usb:/PRUSSIA_HW.TXT",
        "usb:PRUSSIA_HW.TXT",
    ] {
        match io.open(path, O_RDWR | O_CREAT | O_TRUNC) {
            Ok(mut f) => match f.write(TEXT) {
                Ok(n) => {
                    screen.sayf(format_args!("WRITE {} n={}", path, n));
                    let _ = f.seek(0, SeekFrom::Start);
                    let buf = unsafe { &mut *core::ptr::addr_of_mut!(READBACK) };
                    match f.read(buf) {
                        Ok(m) => {
                            let ok = m >= TEXT.len() && &buf[..TEXT.len()] == TEXT;
                            screen.sayf(format_args!(
                                "READBACK {} n={} {}",
                                path,
                                m,
                                if ok { "OK" } else { "FAIL" }
                            ));
                            let _ = f.close();
                            if ok {
                                return Some(path);
                            }
                        }
                        Err(e) => screen.sayf(format_args!("READBACK ERR {:?}", e)),
                    }
                }
                Err(e) => screen.sayf(format_args!("WRITE {} ERR {:?}", path, e)),
            },
            Err(e) => screen.sayf(format_args!("OPEN {} ERR {:?}", path, e)),
        }
    }
    None
}

fn write_full_log(screen: &mut Screen, io: &FileIo, path: &str) -> bool {
    match io.open(path, O_RDWR | O_CREAT | O_TRUNC) {
        Ok(mut f) => {
            let data = hw_log_data();
            match f.write(data) {
                Ok(n) => {
                    screen.sayf(format_args!("LOG -> {} n={}", path, n));
                    n == data.len()
                }
                Err(e) => {
                    screen.sayf(format_args!("LOG WRITE ERR {:?}", e));
                    false
                }
            }
        }
        Err(e) => {
            screen.sayf(format_args!("LOG OPEN ERR {:?}", e));
            false
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW USB STORAGE");

    let usbd_ok = load_irx(&mut screen, "usbd", include_bytes!("../../assets/usbd-rs.irx"));
    let bdm_ok = load_irx(&mut screen, "bdm", include_bytes!("../../assets/bdm-rs.irx"));
    let fat_ok = load_irx(
        &mut screen,
        "bdmfs",
        include_bytes!("../../assets/bdmfs_fatfs-rs.irx"),
    );
    let mass_ok = load_irx(
        &mut screen,
        "usbhdfsd",
        include_bytes!("../../assets/usbhdfsd-rs.irx"),
    );
    hw_delay_ms(1000);

    let mut stat_ok = false;
    let mut write_path: Option<&'static str> = None;
    for attempt in 0..5 {
        screen.sayf(format_args!("USB attempt {}", attempt + 1));
        if let Ok(io) = FileIo::init() {
            stat_ok = try_stat(&mut screen, &io) || stat_ok;
            if let Some(p) = try_write_test(&mut screen, &io) {
                write_path = Some(p);
                break;
            }
        } else {
            screen.say("FILEIO INIT ERR");
        }
        hw_delay_ms(500);
    }

    let mut log_ok = false;
    if let (Some(path), Ok(io)) = (write_path, FileIo::init()) {
        log_ok = write_full_log(&mut screen, &io, path);
    }

    screen.sayf(format_args!(
        "SUMMARY loads usbd={} bdm={} fat={} mass={} stat={} write={} log={}",
        usbd_ok as u8,
        bdm_ok as u8,
        fat_ok as u8,
        mass_ok as u8,
        stat_ok as u8,
        (write_path.is_some()) as u8,
        log_ok as u8
    ));
    screen.park();
}
