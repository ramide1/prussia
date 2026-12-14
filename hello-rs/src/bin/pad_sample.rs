#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_pad::{ButtonStatus, Pad};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[pad] start");

    // PCSX2 -elf boot does not preload padman/sio2man: load them via SIF.
    match prussia_sif::rpc::init() {
        Ok(()) => {}
        Err(e) => {
            let _ = writeln!(out, "[pad] rpc init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    }
    for (name, irx) in [
        ("sio2man", include_bytes!("../../assets/sio2man.irx").as_slice()),
        ("padman", include_bytes!("../../assets/padman.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(irx, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[pad] loaded {} result={} modres={}", name, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[pad] load {} failed: {:?}", name, e);
            }
        }
    }

    let mut pad = match Pad::init() {
        Ok(p) => p,
        Err(e) => {
            let _ = writeln!(out, "[pad] init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    match pad.port_max() {
        Ok(n) => {
            let _ = writeln!(out, "[pad] init OK, port_max={}", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[pad] init OK (port_max err {:?})", e);
        }
    }

    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[pad] timer init failed: {:?}", e);
    }

    let mut port = match pad.open(0, 0) {
        Ok(p) => p,
        Err(e) => {
            let _ = writeln!(out, "[pad] open failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(out, "[pad] opened port0");

    let mut status = ButtonStatus::default();
    for i in 0..60u32 {
        let st = port.state();
        let n = port.read(&mut status);
        if i % 10 == 0 {
            let _ = writeln!(
                out,
                "[pad] t={} state={:?} req={:?} read={} ok={} btns_pressed=0x{:04x} lx={} ly={} rx={} ry={}",
                i,
                st,
                port.req_state(),
                n,
                status.ok,
                status.pressed(),
                status.ljoy_h,
                status.ljoy_v,
                status.rjoy_h,
                status.rjoy_v
            );
        }
        let _ = prussia_kernel::timers::delay_thread(100_000);
    }

    match port.close() {
        Ok(r) => {
            let _ = writeln!(out, "[pad] close result={}", r);
        }
        Err(e) => {
            let _ = writeln!(out, "[pad] close err: {:?}", e);
        }
    }
    let _ = writeln!(out, "[pad] OK");
    prussia_kernel::exit(0);
}
