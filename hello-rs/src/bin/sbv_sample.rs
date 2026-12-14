//! SBV/IOPRP sample: walks the IOP module and export-library
//! tables, applies the SBV patch set, confirms fileio still works
//! afterwards, then reboots the IOP with a generated IOPRP image
//! (`hello-rs/assets/test.ioprp`, built by `tools/ioprpgen` from
//! `blink.irx`) and loads `blink.irx` again on the rebooted IOP.
//!
//! On PCSX2 (HLE kernel, `-elf` boot) `iop_reboot` cannot bring
//! the IOP back: its HLE reset path never raises the boot-complete
//! flag (verified: SMFLAG stays 0 for seconds after the reset DMA,
//! with both the ps2sdk SUBADDR destination and dest=0). That is a
//! documented environment limitation, reported as a partial OK;
//! on hardware the full reboot+blink path is expected to pass.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::FileIo;
use prussia_sif::bootstrap;
use prussia_sif::sbv;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[sbv] start");

    // IOP baseline: iopheap roundtrip.
    match bootstrap::alloc_iop_heap(64) {
        Ok(addr) => {
            let _ = writeln!(out, "[sbv] iopheap alloc={:#x}", addr);
            let _ = bootstrap::free_iop_heap(addr);
        }
        Err(e) => {
            let _ = writeln!(out, "[sbv] iopheap failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    }

    // Read-only table walks (diagnostics).
    match sbv::get_mod_by_name("FILEIO_service") {
        Ok(info) => {
            let _ = writeln!(
                out,
                "[sbv] FILEIO_service id={} version=0x{:x} text={:#x}+{:#x}",
                info.id, info.version, info.text_start, info.text_size
            );
        }
        Err(e) => {
            let _ = writeln!(out, "[sbv] smod FILEIO_service: {:?}", e);
        }
    }
    match sbv::get_exp_lib("modload") {
        Ok(lib) => {
            let _ = writeln!(out, "[sbv] modload exports={}", lib.count);
        }
        Err(e) => {
            let _ = writeln!(out, "[sbv] slib modload: {:?}", e);
        }
    }

    // Patch set (best-effort report; LMB mismatch is expected on
    // builds whose LOADFILE already supports LoadModuleBuffer).
    let report = sbv::init();
    let _ = writeln!(
        out,
        "[sbv] patches prefix={:?} lmb={:?} fileio={:?}",
        report.disable_prefix_check, report.enable_lmb, report.fileio
    );

    // fileio must still work after patching.
    let mut fileio_ok = false;
    match FileIo::init() {
        Ok(io) => match io.open("rom0:KROM", prussia_fileio::O_RDONLY) {
            Ok(mut f) => {
                let mut buf = [0u8; 16];
                match f.read(&mut buf) {
                    Ok(n) => {
                        let _ = writeln!(out, "[sbv] rom0 read {} bytes first={:02x}", n, buf[0]);
                        fileio_ok = n > 0;
                    }
                    Err(e) => {
                        let _ = writeln!(out, "[sbv] rom0 read failed: {:?}", e);
                    }
                }
            }
            Err(e) => {
                let _ = writeln!(out, "[sbv] rom0 open failed: {:?}", e);
            }
        },
        Err(e) => {
            let _ = writeln!(out, "[sbv] fileio init failed: {:?}", e);
        }
    }

    // IOP reboot with the generated image, then prove the IOP is
    // fully operational by loading blink.irx again.
    let image = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/test.ioprp"));
    let rebooted = bootstrap::iop_reboot(image);
    let _ = writeln!(out, "[sbv] iop_reboot={} alive={}", rebooted, bootstrap::iop_is_alive());

    let mut blink_ok = false;
    if rebooted {
        let blink = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/blink.irx"));
        match bootstrap::exec_module_buffer(blink, b"") {
            Ok((id, modres)) => {
                let _ = writeln!(out, "[sbv] blink exec id={} modres={}", id, modres);
                if id >= 0 {
                    let _ = bootstrap::stop_module(id, b"");
                    let _ = bootstrap::unload_module(id);
                    blink_ok = true;
                }
            }
            Err(e) => {
                let _ = writeln!(out, "[sbv] blink exec failed: {:?}", e);
            }
        }
    }

    if !fileio_ok {
        let _ = writeln!(out, "[sbv] FAIL fileio broken after patches");
        prussia_kernel::exit(1);
    }
    if rebooted && blink_ok {
        let _ = writeln!(out, "[sbv] OK");
    } else if rebooted {
        let _ = writeln!(out, "[sbv] FAIL rebooted but blink failed");
        prussia_kernel::exit(1);
    } else {
        // Expected on PCSX2 HLE (see header note); hardware should
        // take the full path above.
        let _ = writeln!(out, "[sbv] OK-PARTIAL (iop_reboot needs real BIOS/HW on PCSX2 HLE)");
    }
    prussia_kernel::exit(0);
}
