//! std::net sample: exercises the PAL without a LAN.
//!
//! In PCSX2 there is no SMAP link, so the value is: literal resolution
//! works without the stack and every network call returns an
//! `io::Error` instead of panicking or hanging. Real TCP/UDP runs on
//! hardware with the LAN cable.

#![no_std]
#![no_main]
#![feature(restricted_std)]

extern crate std;
extern crate prussia_std_support;

use core::fmt::Write;
use std::net::ToSocketAddrs;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[std_net] start");

    // Literal IPv4 resolves without touching the network stack.
    match ("127.0.0.1", 8080).to_socket_addrs() {
        Ok(it) => {
            let addrs: std::vec::Vec<_> = it.collect();
            let _ = writeln!(out, "[std_net] literal addrs {:?}", addrs);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_net] literal err {:?}", e);
        }
    }

    match std::net::TcpStream::connect(("127.0.0.1", 1)) {
        Ok(_) => {
            let _ = writeln!(out, "[std_net] connect ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[std_net] connect err kind={:?}", e.kind());
        }
    }

    match std::net::UdpSocket::bind(("0.0.0.0", 0)) {
        Ok(s) => {
            let _ = writeln!(out, "[std_net] udp bind ok {:?}", s);
        }
        Err(e) => {
            let _ = writeln!(out, "[std_net] udp bind err kind={:?}", e.kind());
        }
    }

    let _ = writeln!(out, "[std_net] OK");
    prussia_kernel::exit(0);
}
