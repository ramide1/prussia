//! std::fs sample over the IOP fileio service (host: device).

#![no_std]
#![no_main]
#![feature(restricted_std)]

extern crate std;
extern crate prussia_std_support;

use core::fmt::Write;
use std::io::{Read as _, Write as _};

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[std_fs] start");
    let path = "host:std_test.txt";
    let _ = writeln!(out, "[std_fs] host metadata {:?}", std::fs::metadata("host:std_fs").map(|m| (m.len(), m.is_file())));

    match std::fs::File::create(path) {
        Ok(mut f) => {
            let w = f.write_all(b"prussia");
            let _ = writeln!(out, "[std_fs] write_all {:?}", w);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] create err {:?}", e);
        }
    }

    match std::fs::metadata(path) {
        Ok(m) => {
            let _ = writeln!(
                out,
                "[std_fs] meta len={} is_file={} is_dir={}",
                m.len(),
                m.is_file(),
                m.is_dir()
            );
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] meta err {:?}", e);
        }
    }

    match std::fs::read(path) {
        Ok(v) => {
            let _ = writeln!(out, "[std_fs] read {:?} as {:?}", v, core::str::from_utf8(&v));
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] read err {:?}", e);
        }
    }

    for devpath in ["host:", "host:/", "host:."] {
        match std::fs::read_dir(devpath) {
            Ok(rd) => {
                let mut n = 0;
                for e in rd {
                    if e.is_ok() {
                        n += 1;
                    }
                }
                let _ = writeln!(out, "[std_fs] read_dir {} entries={}", devpath, n);
            }
            Err(e) => {
                let _ = writeln!(out, "[std_fs] read_dir {} err {:?}", devpath, e);
            }
        }
    }
    match std::fs::File::open("host:std_fs") {
        Ok(mut f) => {
            let mut b = [0u8; 4];
            let _ = writeln!(out, "[std_fs] open host:std_fs read {:?}", f.read_exact(&mut b).map(|_| b));
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] open host:std_fs err {:?}", e);
        }
    }
    match std::fs::read_dir("host:") {
        Ok(rd) => {
            let mut n = 0;
            for e in rd {
                if e.is_ok() {
                    n += 1;
                }
            }
            let _ = writeln!(out, "[std_fs] read_dir entries={}", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] read_dir err {:?}", e);
        }
    }

    match std::fs::File::open("host:no_such_file_xyz") {
        Ok(_) => {
            let _ = writeln!(out, "[std_fs] unexpected open");
        }
        Err(e) => {
            let _ = writeln!(
                out,
                "[std_fs] missing file kind={:?} notfound={}",
                e.kind(),
                e.kind() == std::io::ErrorKind::NotFound
            );
        }
    }

    match std::fs::remove_file(path) {
        Ok(()) => {
            let _ = writeln!(out, "[std_fs] removed");
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] remove err {:?}", e);
        }
    }
    let _ = writeln!(out, "[std_fs] exists after remove: {:?}", std::fs::exists(path));

    // Same sequence on the memory card (root file only).
    let mcpath = "mc0:std_test.txt";
    match std::fs::File::create(mcpath) {
        Ok(mut f) => {
            let _ = writeln!(out, "[std_fs] mc write_all {:?}", f.write_all(b"prussia-mc"));
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] mc create err {:?}", e);
        }
    }
    let _ = writeln!(
        out,
        "[std_fs] mc read {:?}",
        std::fs::read(mcpath).map(|v| std::string::String::from_utf8_lossy(&v).into_owned())
    );
    match std::fs::read_dir("mc0:") {
        Ok(rd) => {
            let mut n = 0;
            for e in rd {
                if e.is_ok() {
                    n += 1;
                }
            }
            let _ = writeln!(out, "[std_fs] mc read_dir entries={}", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] mc read_dir err {:?}", e);
        }
    }
    match std::fs::File::open("mc0:no_such_file_xyz") {
        Ok(_) => {
            let _ = writeln!(out, "[std_fs] mc unexpected open");
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] mc missing kind={:?} notfound={}", e.kind(), e.kind() == std::io::ErrorKind::NotFound);
        }
    }
    let _ = writeln!(out, "[std_fs] mc remove {:?}", std::fs::remove_file(mcpath));

    // rom0: is read-only but fully available in PCSX2 -elf: it exercises
    // dopen/dread/getstat and open/read on a second device.
    match std::fs::read_dir("rom0:") {
        Ok(rd) => {
            let mut n = 0;
            for e in rd {
                if e.is_ok() {
                    n += 1;
                }
            }
            let _ = writeln!(out, "[std_fs] rom0 read_dir entries={}", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] rom0 read_dir err {:?}", e);
        }
    }
    match std::fs::File::open("rom0:ROMVER") {
        Ok(mut f) => {
            let _ = writeln!(out, "[std_fs] rom0 open ok");
            // f.metadata() hangs on PCSX2's HLE rom0 (getstat), so only read.
            let mut b = [0u8; 4];
            let _ = writeln!(out, "[std_fs] rom0 read {:?}", f.read_exact(&mut b).map(|_| b));
        }
        Err(e) => {
            let _ = writeln!(out, "[std_fs] rom0 open err {:?}", e);
        }
    }

    let _ = writeln!(out, "[std_fs] OK");
    prussia_kernel::exit(0);
}
