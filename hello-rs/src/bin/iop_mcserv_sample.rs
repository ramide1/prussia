//! Rust mcserv sample: load the Rust `mcserv-rs.irx` (XMCSERV RPC
//! layer, no-card backend) and drive it with the EE libmc client
//! (`prussia_devices::mc_rpc`). On PCSX2 `-elf` the module entry
//! never executes (see capability map), so `McCard::init` fails
//! with a typed bind error there; on hardware the client binds,
//! detects the XMCMAN protocol (versions 0x208/0x206) and
//! get_info reports no card (type 0, result -12).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::mc_rpc::McCard;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_mcserv] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/mcserv-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[iop_mcserv] mcserv-rs loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mcserv] mcserv-rs load err {:?}", e);
        }
    }

    match McCard::init() {
        Ok(mut mc) => {
            let _ = writeln!(
                out,
                "[iop_mcserv] mc proto={:?} serv=0x{:x} man=0x{:x}",
                mc.proto(),
                mc.mcserv_version(),
                mc.mcman_version()
            );
            match mc.get_info(0, 0) {
                Ok(info) => {
                    let _ = writeln!(
                        out,
                        "[iop_mcserv] mc0 type={} free={} formatted={} result={}",
                        info.card_type, info.free_blocks, info.formatted, info.result
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mcserv] mc get_info err {}", e.0);
                }
            }
            match mc.open(0, 0, "BISLPM-12345", prussia_devices::mc_rpc::OPEN_READ) {
                Ok(_f) => {
                    let _ = writeln!(out, "[iop_mcserv] open unexpectedly ok (no card backend)");
                }
                Err(e) => {
                    let _ = writeln!(out, "[iop_mcserv] open err {} (no card, expected)", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[iop_mcserv] mc init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[iop_mcserv] OK");
    prussia_kernel::exit(0);
}
