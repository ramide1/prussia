//! HDD sample: bind fileXio, check HDD presence/formatting and
//! list APA filesystems. Requires the IOP HDD stack loaded and
//! a DEV9 HDD; on PCSX2 `-elf` without those modules (and no
//! DEV9 HDD configured) the bind/status fails gracefully with
//! a typed result instead of hanging.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::hdd::{Filesystem, Hdd};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[hdd] start");

    match Hdd::init() {
        Ok(mut hdd) => {
            match hdd.check_present() {
                Ok(p) => {
                    let _ = writeln!(out, "[hdd] present={}", p);
                }
                Err(e) => {
                    let _ = writeln!(out, "[hdd] check_present err {}", e.0);
                }
            }
            match hdd.check_formatted() {
                Ok(f) => {
                    let _ = writeln!(out, "[hdd] formatted={}", f);
                }
                Err(e) => {
                    let _ = writeln!(out, "[hdd] check_formatted err {}", e.0);
                }
            }
            match hdd.info() {
                Ok(info) => {
                    let _ = writeln!(
                        out,
                        "[hdd] size={}MB free={}MB maxpart={}MB",
                        info.size_mb, info.free_mb, info.max_partition_mb
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[hdd] info err {}", e.0);
                }
            }
            let mut list = [Filesystem::default(); 8];
            match hdd.get_filesystem_list(&mut list) {
                Ok(n) => {
                    for fs in &list[..n] {
                        let _ = writeln!(
                            out,
                            "[hdd] fs {} file={} size={}MB formatted={} free={}MB group={}",
                            fs.name_str(),
                            fs.filename_str(),
                            fs.size_mb,
                            fs.formatted,
                            fs.free_space_mb,
                            fs.group
                        );
                    }
                    let _ = writeln!(out, "[hdd] {} filesystems", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[hdd] list err {}", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[hdd] init err {} (expected without HDD IOP stack loaded)", e.0);
        }
    }

    let _ = writeln!(out, "[hdd] OK");
    prussia_kernel::exit(0);
}
