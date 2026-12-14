//! Loads the Rust IOP `ramfs` driver and exercises it through the
//! normal EE fileio client (`ramfs:hello.txt` create/write/seek/read).
//!
//! NOTE: on PCSX2 `-elf` boot, late-loaded IOP module entry points do
//! not execute (same limitation as `iop_blink_sample`), so the
//! `ramfs:` device will not register there and opens will fail.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::{FileIo, SeekFrom, O_CREAT, O_RDWR};

const RAMFS_IRX: &[u8] = include_bytes!("../../assets/ramfs.irx");

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[ramdrv] start, irx {} bytes", RAMFS_IRX.len());

    match prussia_sif::bootstrap::exec_module_buffer(RAMFS_IRX, b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[ramdrv] exec result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[ramdrv] exec failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    }

    let mut io = match FileIo::init() {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[ramdrv] fileio init failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };

    let mut ok = false;
    match io.open("ramfs:hello.txt", O_RDWR | O_CREAT) {
        Ok(mut file) => {
            match file.write(b"hello ramfs") {
                Ok(n) => {
                    let _ = writeln!(out, "[ramdrv] wrote {} bytes", n);
                }
                Err(e) => {
                    let _ = writeln!(out, "[ramdrv] write failed: {:?}", e);
                }
            }
            match file.seek(0, SeekFrom::Start) {
                Ok(p) => {
                    let _ = writeln!(out, "[ramdrv] seek0 -> {}", p);
                }
                Err(e) => {
                    let _ = writeln!(out, "[ramdrv] seek failed: {:?}", e);
                }
            }
            let mut buf = [0u8; 32];
            match file.read(&mut buf) {
                Ok(n) => {
                    let s = core::str::from_utf8(&buf[..n.min(buf.len())]).unwrap_or("<bad>");
                    let _ = writeln!(out, "[ramdrv] read {} bytes: {:?}", n, s);
                    ok = s == "hello ramfs";
                }
                Err(e) => {
                    let _ = writeln!(out, "[ramdrv] read failed: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[ramdrv] open ramfs:hello.txt failed: {:?}", e);
        }
    }

    match io.getstat("ramfs:hello.txt") {
        Ok(st) => {
            let _ = writeln!(out, "[ramdrv] stat size={} mode=0x{:x}", st.size_bytes(), st.mode);
        }
        Err(e) => {
            let _ = writeln!(out, "[ramdrv] stat failed: {:?}", e);
        }
    }

    if ok {
        let _ = writeln!(out, "[ramdrv] OK");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[ramdrv] FAIL (see PCSX2 note)");
    prussia_kernel::exit(3);
}
