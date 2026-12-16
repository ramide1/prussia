//! Port of ps2sdk `ee/rpc/multitap/samples/mtap_sample`:
//! load SIO2MAN/MTAPMAN/PADMAN, init multitap + pad, then
//! scan both ports (and multitap slots) for controllers,
//! printing connect/disconnect transitions and newly
//! pressed buttons, once per vsync.
//!
//! Deviations: finite loop (600 vsyncs) instead of forever;
//! loads the Rust module assets instead of `host:`/ROM
//! modules (the upstream `free` path loads host: irx files,
//! the default path relies on ROM-resident ones — same
//! modules either way); pads are opened/closed per slot per
//! frame instead of held open (`prussia_pad`'s `PadPort`
//! borrows the pad subsystem mutably and all ports share one
//! DMA pad area, so only one pad can be open at a time —
//! connect/button detection semantics are unchanged).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::multitap::Multitap;
use prussia_pad::{btn, ButtonStatus, Pad, PadState};

const FRAMES: u32 = 600;

/// Upstream `wait_vsync`: clear the CSR VSINT flag (bit 3,
/// write-1-to-clear) and poll it back.
fn wait_vsync() {
    use prussia_gs::regs;
    regs::write_reg(regs::REG_CSR, 8);
    while regs::read_reg(regs::REG_CSR) & 8 == 0 {}
}

fn load_all(out: &mut prussia_debug::EEOut) {
    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("mtapman", include_bytes!("../../assets/mtapman-rs.irx").as_slice()),
        ("padman", include_bytes!("../../assets/padman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[mtap] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[mtap] {}.irx load err {:?}", tag, e);
            }
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[mtap] start");
    let _ = prussia_sif::rpc::init();
    load_all(&mut out);

    let mut mtap = match Multitap::init() {
        Ok(m) => m,
        Err(e) => {
            let _ = writeln!(out, "[mtap] mtapInit failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let mut pad = match Pad::init() {
        Ok(p) => p,
        Err(e) => {
            let _ = writeln!(out, "[mtap] padInit failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(out, "libmtap sample");

    let mut mtap_connected = [0u32; 2];
    let mut pad_connected = [[0u32; 4]; 2];
    let mut old_pad = [[0u32; 4]; 2];

    let _ = mtap.port_open(0);
    let _ = mtap.port_open(1);

    for _frame in 0..FRAMES {
        // find_controllers + button scan (upstream structure).
        for port in 0..2u32 {
            let mtapcon = mtap.get_connection(port).unwrap_or(0) as u32;
            if mtapcon == 1 && mtap_connected[port as usize] == 0 {
                let _ = writeln!(out, "Multitap ({}) connected", port);
            }
            if mtapcon == 0 && mtap_connected[port as usize] == 1 {
                let _ = writeln!(out, "Multitap ({}) disconnected", port);
            }
            mtap_connected[port as usize] = mtapcon;
            let maxslot: u32 = if mtap_connected[port as usize] == 1 { 4 } else { 1 };
            let p = port as usize;

            for slot in 0..maxslot {
                let s = slot as usize;
                let opened = pad.open(port, slot);
                match opened {
                    Ok(pp) => {
                        let state = pp.state();
                        if state == PadState::Stable {
                            if pad_connected[p][s] == 0 {
                                let _ = writeln!(out, "Controller ({},{}) connected", port, slot);
                            }
                            pad_connected[p][s] = 1;
                            let mut buttons = ButtonStatus::default();
                            if pp.read(&mut buttons) != 0 {
                                let paddata = buttons.pressed() as u32;
                                let new_pad = paddata & !old_pad[p][s];
                                old_pad[p][s] = paddata;
                                if new_pad != 0 {
                                    let _ = write!(out, "Controller ({},{}) button(s) pressed: ", port, slot);
                                    for (bit, name) in [
                                        (btn::LEFT, "LEFT "),
                                        (btn::RIGHT, "RIGHT "),
                                        (btn::UP, "UP "),
                                        (btn::DOWN, "DOWN "),
                                        (btn::START, "START "),
                                        (btn::SELECT, "SELECT "),
                                        (btn::SQUARE, "SQUARE "),
                                        (btn::TRIANGLE, "TRIANGLE "),
                                        (btn::CIRCLE, "CIRCLE "),
                                        (btn::CROSS, "CROSS "),
                                        (btn::L1, "L1 "),
                                        (btn::L2, "L2 "),
                                        (btn::L3, "L3 "),
                                        (btn::R1, "R1 "),
                                        (btn::R2, "R2 "),
                                        (btn::R3, "R3 "),
                                    ] {
                                        if new_pad & bit as u32 != 0 {
                                            let _ = write!(out, "{}", name);
                                        }
                                    }
                                    let _ = writeln!(out);
                                }
                            }
                        } else if state == PadState::Disconnected && pad_connected[p][s] == 1 {
                            let _ = writeln!(out, "Controller ({},{}) disconnected", port, slot);
                            pad_connected[p][s] = 0;
                        }
                        let _ = pp.close();
                    }
                    Err(_) => {
                        if pad_connected[p][s] == 1 {
                            pad_connected[p][s] = 0;
                        }
                    }
                }
            }
        }
        wait_vsync();
    }

    let _ = writeln!(out, "[mtap] OK");
    prussia_kernel::exit(0);
}
