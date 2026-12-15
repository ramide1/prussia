//! Rust fs-extras IOP sample: load `subfile-rs.irx`,
//! `eromdrv-rs.irx`, `adddrv-rs.irx` and `addrom2-rs.irx`,
//! then probe the EE fileio client against the new devices:
//! a windowed read of `rom0:ROMVER` through
//! `subfile:rom0:ROMVER,0,10` and an `erom:` open attempt.
//! On PCSX2 `-elf` module entries never execute, so the
//! devices never register and the operations fail with typed
//! errors there; loads must succeed. NOTE for HW: the
//! adddrv/addrom2 entries execute on load and reprogram the
//! SSBUSC dev1 window (upstream behavior) — they are loaded
//! last; run this sample standalone on hardware.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_RDONLY};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_fs_extras] start");

    for (tag, bytes) in [
        ("subfile", include_bytes!("../../assets/subfile-rs.irx").as_slice()),
        ("eromdrv", include_bytes!("../../assets/eromdrv-rs.irx").as_slice()),
        ("adddrv", include_bytes!("../../assets/adddrv-rs.irx").as_slice()),
        ("addrom2", include_bytes!("../../assets/addrom2-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_fs_extras] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_fs_extras] {}.irx load err {:?}", tag, e);
            }
        }
    }

    match FileIo::init() {
        Ok(io) => {
            match io.open("subfile:rom0:ROMVER,0,10", O_RDONLY) {
                Ok(mut file) => {
                    let _ = writeln!(out, "[iop_fs_extras] subfile window opened fd={}", file.fd());
                    let mut buf = [0u8; 16];
                    match file.read(&mut buf) {
                        Ok(n) => {
                            let shown = core::str::from_utf8(&buf[..core::cmp::min(n, 16)])
                                .unwrap_or("<bad utf8>");
                            let _ = writeln!(out, "[iop_fs_extras] window read {} bytes: {:?}", n, shown);
                        }
                        Err(e) => {
                            let _ = writeln!(out, "[iop_fs_extras] window read err {:?}", e);
                        }
                    }
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_fs_extras] subfile open err {:?} (expected on PCSX2 -elf)", e);
                }
            }
            match io.open("erom:RESET", O_RDONLY) {
                Ok(_) => {
                    let _ = writeln!(out, "[iop_fs_extras] erom:RESET opened (unexpected without probe)");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_fs_extras] erom open err {:?} (expected on PCSX2 -elf)", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_fs_extras] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_fs_extras] OK");
    prussia_kernel::exit(0);
}
