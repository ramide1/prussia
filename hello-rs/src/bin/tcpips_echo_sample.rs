//! Port of ps2sdk `ee/rpc/tcpips/samples/echo`: load ps2ips,
//! init the stack, then run a TCP echo server on port 12
//! (accept, recv up to 100 bytes, send them back).
//!
//! Deviations: finite (up to 3 clients handled sequentially,
//! no `select` multiplexing — `prussia_net` has no select;
//! upstream's fd_set loop collapses to blocking accepts
//! since clients are handled one at a time anyway). Same
//! load chain as `net_sample` (C smap/ps2ips assets) and the
//! same PCSX2 `-elf` limitation: late-loaded IOP entries do
//! not execute there, so `ps2ip_init` fails with a typed
//! error (upstream prints "ERROR: ps2ip_init falied!" —
//! kept verbatim — then sleeps; here it exits).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_net::{IpInfo, Ipv4Addr, SockAddrIn, AF_INET, IPPROTO_TCP, SOCK_STREAM};

fn load(out: &mut prussia_debug::EEOut, name: &str, image: &[u8]) -> bool {
    match prussia_sif::bootstrap::exec_module_buffer(image, b"") {
        Ok((id, modres)) => {
            let _ = writeln!(out, "[echo] {} loaded id={} modres={}", name, id, modres);
            true
        }
        Err(e) => {
            let _ = writeln!(out, "[echo] {} load failed: {:?}", name, e);
            false
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[echo] start");

    let _ = prussia_sif::rpc::init();
    let dev9 = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/ps2dev9.irx"));
    let netman = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/netman.irx"));
    let smap = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/smap-ps2ip.irx"));
    let ps2ips = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/ps2ips.irx"));
    let mut ok = true;
    ok &= load(&mut out, "ps2dev9", dev9);
    ok &= load(&mut out, "netman", netman);
    ok &= load(&mut out, "smap", smap);
    ok &= load(&mut out, "ps2ips", ps2ips);

    match prussia_net::netman::init() {
        Ok(()) => {
            let _ = writeln!(out, "[echo] netman init ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[echo] netman init failed: {:?}", e);
            ok = false;
        }
    }
    if prussia_net::init().is_err() {
        // Upstream message kept verbatim (sic).
        let _ = writeln!(out, "ERROR: ps2ip_init falied!");
        prussia_kernel::exit(2);
    }
    let _ = writeln!(out, "[echo] ps2ip init ok");
    let info = IpInfo::static_sm0(
        Ipv4Addr([192, 168, 0, 80]),
        Ipv4Addr([255, 255, 255, 0]),
        Ipv4Addr([192, 168, 0, 1]),
    );
    if let Err(e) = prussia_net::set_config(&info) {
        let _ = writeln!(out, "[echo] set_config failed: {:?}", e);
        prussia_kernel::exit(3);
    }
    let _ = ok;

    let _ = writeln!(out, "PS2ECHO: Server Thread Started.");
    let sh = match prussia_net::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP) {
        Ok(fd) => fd,
        Err(e) => {
            let _ = writeln!(out, "PS2ECHO: Socket failed to create. {:?}", e);
            prussia_kernel::exit(4);
        }
    };
    let _ = writeln!(out, "PS2ECHO: Got socket.. {}", sh);

    let addr = SockAddrIn::new(Ipv4Addr([0, 0, 0, 0]), 12);
    if let Err(e) = prussia_net::bind(sh, &addr) {
        let _ = writeln!(out, "PS2ECHO: Socket failed to bind. {:?}", e);
        prussia_kernel::exit(5);
    }
    let _ = writeln!(out, "PS2ECHO: bind returned 0");
    match prussia_net::listen(sh, 2) {
        Ok(()) => {
            let _ = writeln!(out, "PS2ECHO: listen returned 0");
        }
        Err(e) => {
            let _ = writeln!(out, "PS2ECHO: listen failed. {:?}", e);
            prussia_kernel::exit(6);
        }
    }

    let mut buffer = [0u8; 100];
    for _ in 0..3 {
        match prussia_net::accept(sh) {
            Ok((cs, _peer)) => {
                let _ = writeln!(out, "PS2ECHO: accept returned {}.", cs);
                match prussia_net::recv(cs, &mut buffer, 0) {
                    Ok(n) if n > 0 => {
                        let _ = writeln!(out, "PS2ECHO: recv {} bytes, echoing", n);
                        let _ = prussia_net::send(cs, &buffer[..n], 0);
                    }
                    Ok(n) => {
                        let _ = writeln!(out, "PS2ECHO: recv returned {}", n as i32);
                    }
                    Err(e) => {
                        let _ = writeln!(out, "PS2ECHO: recv returned {:?}", e);
                    }
                }
                // Upstream `disconnect(cs)` (ps2ip close-with-reset
                // semantics); prussia_net exposes plain close.
                let _ = prussia_net::close(cs);
            }
            Err(e) => {
                let _ = writeln!(out, "PS2ECHO: accept failed. {:?}", e);
                break;
            }
        }
    }
    let _ = writeln!(out, "[echo] OK");
    prussia_kernel::exit(0);
}
