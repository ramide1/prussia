#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::cdvd::{CdRMode, Cdvd};
use prussia_devices::{mc, poweroff::Poweroff};
use prussia_fileio::FileIo;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[devices] start");

    match Cdvd::init() {
        Ok(mut cd) => {
            let _ = writeln!(
                out,
                "[devices] cdvd init OK bound={} fsv={} man={}",
                cd.init_client_bound(),
                cd.cdvdfsv_version(),
                cd.cdvdman_version()
            );
            match cd.disk_ready(0) {
                Ok(r) => {
                    let _ = writeln!(out, "[devices] disk_ready={} (2=ready 6=notready)", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices] disk_ready err: {:?}", e);
                }
            }
            match cd.get_disk_type() {
                Ok(t) => {
                    let _ = writeln!(out, "[devices] disk_type=0x{:x}", t);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices] get_disk_type err: {:?}", e);
                }
            }
            match cd.search_file("SYSTEM.CNF") {
                Ok(Some(f)) => {
                    let _ = writeln!(out, "[devices] SYSTEM.CNF lsn={} size={}", f.lsn, f.size);
                    // Read the first sector of the file back.
                    #[repr(C, align(64))]
                    struct SectorBuf([u8; 2048]);
                    static mut SECTOR: SectorBuf = SectorBuf([0; 2048]);
                    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(SECTOR)).0 };
                    match cd.read_sync(f.lsn, 1, buf, &CdRMode::default()) {
                        Ok(_) => {
                            let _ = writeln!(out, "[devices] read sector0 first8={:02x?}", &buf[..8]);
                        }
                        Err(e) => {
                            let _ = writeln!(out, "[devices] read_sync err: {:?}", e);
                        }
                    }
                }
                Ok(None) => {
                    let _ = writeln!(out, "[devices] SYSTEM.CNF not found (no disc?)");
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices] search err: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices] cdvd init unavailable: {:?}", e);
        }
    }

    match Poweroff::init() {
        Ok(po) => {
            let _ = writeln!(out, "[devices] poweroff bound={}", po.bound());
        }
        Err(e) => {
            let _ = writeln!(out, "[devices] poweroff unavailable: {:?}", e);
        }
    }

    // PCSX2 -elf boot does not preload mcman/mcserv: load them via SIF.
    match prussia_sif::rpc::init() {
        Ok(()) => {}
        Err(e) => {
            let _ = writeln!(out, "[devices] rpc init failed: {:?}", e);
        }
    }
    for (name, irx) in [
        ("mcserv", include_bytes!("../../assets/mcserv.irx").as_slice()),
        ("mcman", include_bytes!("../../assets/mcman.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(irx, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[devices] loaded {} result={} modres={}", name, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[devices] load {} failed: {:?}", name, e);
            }
        }
    }

    match FileIo::init() {
        Ok(io) => {
            match mc::getstat(&io, "") {
                Ok(st) => {
                    let _ = writeln!(out, "[devices] mc0: stat size={} dir={}", st.size_bytes(), st.is_dir());
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices] mc0: unavailable here: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices] fileio init failed: {:?}", e);
        }
    }

    let _ = writeln!(out, "[devices] OK");
    prussia_kernel::exit(0);
}
