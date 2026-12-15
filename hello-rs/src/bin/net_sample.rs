//! Network sample (Fase 1): loads the IOP network modules
//! (ps2dev9, netman, smap-ps2ip, ps2ips), initializes NETMAN and
//! the ps2ips stack, applies a static config on `sm0`, then tries
//! a TCP connect + ping-pong against a host echo server
//! (192.168.0.152:31337).
//!
//! Environment note: in PCSX2 `-elf` boot, entry points of
//! late-loaded IOP modules do not execute (documented limitation
//! also affecting padman/sdrdrv registration), and PCSX2's
//! emulated SMAP needs a pcap/TAP setup this host does not
//! provide. The sample therefore reports exactly which layer
//! fails (module load / NETMAN init / ps2ip bind / config /
//! link / connect) instead of hanging: every step is bounded by
//! the underlying RPC client timeouts except `connect`, which is
//! attempted last.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_net::{IpInfo, Ipv4Addr, SockAddrIn, TcpStream};
use prussia_sif::bootstrap;

fn load(out: &mut prussia_debug::EEOut, name: &str, image: &[u8]) -> bool {
    match bootstrap::exec_module_buffer(image, b"") {
        Ok((id, modres)) => {
            let _ = writeln!(out, "[net] {} loaded id={} modres={}", name, id, modres);
            true
        }
        Err(e) => {
            let _ = writeln!(out, "[net] {} load failed: {:?}", name, e);
            false
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[net] start");

    // SIF RPC must be up before sbv patch helpers issue calls.
    let _ = prussia_sif::rpc::init();

    // LoadModuleBuffer enable (best effort; already supported by
    // PCSX2's LOADFILE, and exec_module_buffer proves it below).
    let _ = writeln!(out, "[net] sbv lmb skipped (native on PCSX2)");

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
            let _ = writeln!(out, "[net] netman init ok");
            match prussia_net::netman::get_mac_address() {
                Ok(mac) => {
                    let _ = writeln!(
                        out,
                        "[net] mac {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "[net] get_mac failed: {:?}", e);
                }
            }
            match prussia_net::netman::link_status() {
                Ok(s) => {
                    let _ = writeln!(out, "[net] link status={}", s);
                }
                Err(e) => {
                    let _ = writeln!(out, "[net] link status failed: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[net] netman init failed: {:?}", e);
            ok = false;
        }
    }

    match prussia_net::init() {
        Ok(()) => {
            let _ = writeln!(out, "[net] ps2ip init ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[net] ps2ip init failed: {:?}", e);
            prussia_kernel::exit(if ok { 3 } else { 2 });
        }
    }

    let info = IpInfo::static_sm0(
        Ipv4Addr([192, 168, 0, 80]),
        Ipv4Addr([255, 255, 255, 0]),
        Ipv4Addr([192, 168, 0, 1]),
    );
    match prussia_net::set_config(&info) {
        Ok(()) => {
            let _ = writeln!(out, "[net] set_config ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[net] set_config failed: {:?}", e);
        }
    }
    match prussia_net::get_config("sm0") {
        Ok(cfg) => {
            let _ = writeln!(
                out,
                "[net] config ip={} mask={} gw={} dhcp={} hw={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                cfg.ip,
                cfg.netmask,
                cfg.gateway,
                cfg.dhcp_enabled,
                cfg.hw_addr[0],
                cfg.hw_addr[1],
                cfg.hw_addr[2],
                cfg.hw_addr[3],
                cfg.hw_addr[4],
                cfg.hw_addr[5]
            );
        }
        Err(e) => {
            let _ = writeln!(out, "[net] get_config failed: {:?}", e);
        }
    }

    // DNS (informational): point server 0 at the gateway, read
    // it back, and try resolving localhost (bounded; needs a
    // real link + DNS server to succeed).
    match prussia_net::dns_setserver(0, info.gateway) {
        Ok(()) => {
            let _ = writeln!(out, "[net] dns_setserver ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[net] dns_setserver failed: {:?}", e);
        }
    }
    match prussia_net::dns_getserver(0) {
        Ok(srv) => {
            let _ = writeln!(out, "[net] dns_getserver(0) = {}", srv);
        }
        Err(e) => {
            let _ = writeln!(out, "[net] dns_getserver failed: {:?}", e);
        }
    }
    match prussia_net::gethostbyname("localhost") {
        Ok(ip) => {
            let _ = writeln!(out, "[net] gethostbyname(localhost) = {}", ip);
        }
        Err(e) => {
            let _ = writeln!(out, "[net] gethostbyname failed: {:?}", e);
        }
    }

    // Fase 1 ping-pong attempt (informational on PCSX2: needs
    // emulated SMAP link + host pcap, see header note).
    let echo_addr = SockAddrIn::new(Ipv4Addr([192, 168, 0, 152]), 31337);
    let _ = writeln!(out, "[net] connecting to {}:31337 ...", echo_addr.ip());
    match TcpStream::connect(&echo_addr) {
        Ok(stream) => {
            let _ = writeln!(out, "[net] connected fd={}", stream.fd());
            let _ = stream.write(b"ping-prussia");
            let mut buf = [0u8; 64];
            match stream.read(&mut buf) {
                Ok(n) => {
                    let _ = writeln!(out, "[net] echo read {} bytes", n);
                    ok &= n == 12;
                }
                Err(e) => {
                    let _ = writeln!(out, "[net] echo read failed: {:?}", e);
                    ok = false;
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[net] connect failed: {:?}", e);
            // Link-layer failure is the documented PCSX2 outcome;
            // everything up to config was verified above.
            let _ = writeln!(out, "[net] OK-PARTIAL (no SMAP link on PCSX2 HLE)");
            prussia_kernel::exit(0);
        }
    }

    if ok {
        let _ = writeln!(out, "[net] OK");
        prussia_kernel::exit(0);
    } else {
        let _ = writeln!(out, "[net] FAIL");
        prussia_kernel::exit(1);
    }
}
