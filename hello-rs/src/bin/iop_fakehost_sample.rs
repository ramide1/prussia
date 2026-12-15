//! Rust fakehost IOP sample: load `fakehost-rs.irx` with base
//! argument `mass:` (argv[1]; upstream requires exactly one
//! argument), then attempt to open/read `host:HELLO.TXT`
//! through the EE fileio client and probe an invalid
//! `host:` path. On PCSX2 `-elf` the module entry never
//! executes (its `host:` driver and naplink RPC thread never
//! register), so the file operations fail with typed errors
//! there; the load must succeed. Runtime redirect proof
//! needs HW with a mounted `mass:` backend (plus the
//! naplink RPC SID `0x014d704e` answering).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_RDONLY};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_fakehost] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/fakehost-rs.irx"),
        b"mass:",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_fakehost] fakehost.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_fakehost] fakehost.irx load err {:?}", e);
        }
    }

    match FileIo::init() {
        Ok(io) => {
            match io.open("host:HELLO.TXT", O_RDONLY) {
                Ok(mut file) => {
                    let _ = writeln!(out, "[iop_fakehost] host:HELLO.TXT opened fd={}", file.fd());
                    let mut buf = [0u8; 32];
                    match file.read(&mut buf) {
                        Ok(n) => {
                            let shown = core::str::from_utf8(&buf[..core::cmp::min(n, 16)])
                                .unwrap_or("<bad utf8>");
                            let _ = writeln!(out, "[iop_fakehost] read {} bytes: {:?}", n, shown);
                        }
                        Err(e) => {
                            let _ = writeln!(out, "[iop_fakehost] read err {:?}", e);
                        }
                    }
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_fakehost] host:HELLO.TXT open err {:?} (expected on PCSX2 -elf)", e);
                }
            }
            match io.open("host:NO_SUCH_FILE_9Z", O_RDONLY) {
                Ok(_) => {
                    let _ = writeln!(out, "[iop_fakehost] invalid path unexpectedly opened");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_fakehost] invalid path err {:?} (typed expected)", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_fakehost] init err {:?} (expected on PCSX2 -elf)", e);
        }
    }

    let _ = writeln!(out, "[iop_fakehost] OK");
    prussia_kernel::exit(0);
}
