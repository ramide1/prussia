//! Devices-complete sample: CDVD init/disk-ready/disk-type,
//! the EE callback thread (`sceCdInitEeCB` equivalent), and the
//! libmc RPC client. On PCSX2 `-elf` boots the late-loaded
//! mcman IOP entry point never runs (see capability map), so
//! `McCard::init` fails with a typed bind error there; on
//! hardware the ROM mcman registers and get_info proceeds.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::cdvd::Cdvd;
use prussia_devices::mc_rpc::McCard;

static mut CB_STACK: [u8; 8192] = [0; 8192];
static mut CB_COUNT: i32 = 0;

fn on_cdvd(reason: i32) {
    unsafe {
        let v = core::ptr::read_volatile(core::ptr::addr_of!(CB_COUNT));
        core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_COUNT), v + 1);
        let _ = reason;
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[devices2] start");

    match Cdvd::init() {
        Ok(mut cdvd) => {
            let _ = writeln!(out, "[devices2] cdvd versions fsv=0x{:x} man=0x{:x}", cdvd.cdvdfsv_version(), cdvd.cdvdman_version());
            match cdvd.disk_ready(0) {
                Ok(v) => {
                    let _ = writeln!(out, "[devices2] disk_ready={}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices2] disk_ready err {}", e.0);
                }
            }
            match cdvd.get_disk_type() {
                Ok(v) => {
                    let _ = writeln!(out, "[devices2] disk_type=0x{:x}", v);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices2] disk_type err {}", e.0);
                }
            }
            // Callback thread: registration must succeed regardless
            // of disc presence; no read is issued (no disc in this
            // environment), so the callback simply never fires.
            let stack = unsafe { &mut *core::ptr::addr_of_mut!(CB_STACK) };
            match cdvd.init_callback_thread(60, stack) {
                Ok(tid) => {
                    let _ = writeln!(out, "[devices2] cb thread={}", tid);
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices2] cb thread err {}", e.0);
                }
            }
            let _old = cdvd.set_callback(Some(on_cdvd));
            match cdvd.search_file("SYSTEM.CNF") {
                Ok(Some(f)) => {
                    let _ = writeln!(out, "[devices2] SYSTEM.CNF lsn={} size={}", f.lsn, f.size);
                }
                Ok(None) => {
                    let _ = writeln!(out, "[devices2] SYSTEM.CNF not found (no disc)");
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices2] search err {}", e.0);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[devices2] cdvd init err {}", e.0);
        }
    }

    match McCard::init() {
        Ok(mut mc) => {
            let _ = writeln!(out, "[devices2] mc proto={:?} serv=0x{:x} man=0x{:x}", mc.proto(), mc.mcserv_version(), mc.mcman_version());
            match mc.get_info(0, 0) {
                Ok(info) => {
                    let _ = writeln!(
                        out,
                        "[devices2] mc0 type={} free={} formatted={} result={}",
                        info.card_type, info.free_blocks, info.formatted, info.result
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[devices2] mc get_info err {}", e.0);
                }
            }
        }
        Err(e) => {
            // Expected on PCSX2 -elf (late IOP entry limitation).
            let _ = writeln!(out, "[devices2] mc init err {} (expected on PCSX2 -elf)", e.0);
        }
    }

    let _ = writeln!(out, "[devices2] OK");
    prussia_kernel::exit(0);
}
