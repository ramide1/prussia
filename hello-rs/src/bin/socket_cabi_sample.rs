//! C ABI socket-layer smoke (`prussia_libc::socket` over
//! `prussia_net`): pure `inet_*`/byte-order helpers must be
//! exact; `socket()` without `prussia_net::init` fails typed
//! (-1) instead of hanging. Runtime socket traffic needs the
//! ps2ips stack + link (see `net_sample` for the Rust API).

#![no_std]
#![no_main]

use core::ffi::c_char;
use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[sockcabi] start");

    // inet_addr("192.168.0.1") -> bytes [192,168,0,1] as a
    // little-endian word = 0x0100a8c0.
    let v = prussia_libc::socket::inet_addr(b"192.168.0.1\0".as_ptr() as *const c_char);
    let _ = writeln!(out, "[sockcabi] inet_addr=0x{:08x} (expect 0x0100a8c0)", v);

    let s = unsafe { core::ffi::CStr::from_bytes_with_nul(b"10.0.0.254\0").unwrap() };
    let ntoa = prussia_libc::socket::inet_ntoa(prussia_libc::socket::inet_addr(s.as_ptr()));
    let ntoa_str = unsafe { core::ffi::CStr::from_ptr(ntoa) }.to_str().unwrap_or("?");
    let _ = writeln!(out, "[sockcabi] inet_ntoa={} (expect 10.0.0.254)", ntoa_str);

    let mut abuf = [0u8; 4];
    let ok = prussia_libc::socket::inet_pton(
        prussia_net::AF_INET,
        b"172.16.0.9\0".as_ptr() as *const c_char,
        abuf.as_mut_ptr() as *mut core::ffi::c_void,
    );
    let _ = writeln!(out, "[sockcabi] inet_pton={} bytes={:?}", ok, abuf);

    let mut nbuf = [0u8; 16];
    let p = prussia_libc::socket::inet_ntop(
        prussia_net::AF_INET,
        abuf.as_ptr() as *const core::ffi::c_void,
        nbuf.as_mut_ptr() as *mut c_char,
        nbuf.len(),
    );
    let ntop_str = if p.is_null() {
        "null"
    } else {
        unsafe { core::ffi::CStr::from_ptr(p) }.to_str().unwrap_or("?")
    };
    let _ = writeln!(out, "[sockcabi] inet_ntop={} (expect 172.16.0.9)", ntop_str);

    let _ = writeln!(
        out,
        "[sockcabi] htons(0x1234)=0x{:04x} htonl(0x12345678)=0x{:08x}",
        prussia_libc::socket::htons(0x1234),
        prussia_libc::socket::htonl(0x1234_5678)
    );

    // gethostbyname over dotted quad (no RPC needed) via the
    // netdb C ABI in prussia_net.
    let he = prussia_net::netdb::gethostbyname(b"192.168.1.50\0".as_ptr() as *const c_char);
    if he.is_null() {
        let _ = writeln!(out, "[sockcabi] gethostbyname null");
    } else {
        let h = unsafe { &*he };
        let name = unsafe { core::ffi::CStr::from_ptr(h.h_name) }.to_str().unwrap_or("?");
        let addr_ptr = unsafe { *h.h_addr_list } as *const u8;
        let addr = unsafe { *(addr_ptr as *const [u8; 4]) };
        let _ = writeln!(out, "[sockcabi] gethostbyname {} -> {}.{}.{}.{}", name, addr[0], addr[1], addr[2], addr[3]);
    }

    // socket() before prussia_net::init: typed -1, errno set.
    let fd = prussia_libc::socket::socket(prussia_net::AF_INET, 1, 0);
    let _ = writeln!(out, "[sockcabi] socket(uninit)={} errno={}", fd, prussia_libc::errno::get());

    let _ = writeln!(out, "[sockcabi] OK");
    prussia_kernel::exit(0);
}
