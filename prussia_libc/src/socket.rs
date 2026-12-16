//! C ABI socket layer (`socket`/`bind`/`connect`/… plus
//! `inet_*` and byte-order helpers), transliterating the
//! ps2sdk `libcglue` socket surface over the `prussia_net`
//! Rust client (ps2ips RPC). `sockaddr_in` layout is lwIP's
//! (`sin_len`, `sin_family`, BE port, BE addr, zero[8]) —
//! identical to `prussia_net::SockAddrIn`.
//!
//! Deviations (documented):
//! - `shutdown`/`setsockopt`/`getsockopt`/`getsockname`/
//!   `getpeername` have no ps2ips RPC in our client: they
//!   return -1 with `errno = ENOSYS` (52) instead of upstream
//!   lwIP behaviour. `close(fd)` here closes `prussia_net`
//!   socket fds only (stdio files use `fclose`).
//! - Errors map the IOP negative result code to a positive
//!   errno (`errno = -code`); upstream transforms lwIP
//!   errnos through `__transform_errno` similarly.

use core::ffi::{c_char, c_void};
use prussia_net::{Ipv4Addr, NetError, SockAddrIn};

/// `ENOSYS`.
const ENOSYS: i32 = 52;
/// `EINVAL`.
const EINVAL: i32 = 22;
/// `EAFNOSUPPORT`.
const EAFNOSUPPORT: i32 = 47;

fn set_errno_from(e: NetError) {
    let code = if e.0 < 0 { -e.0 } else if e.0 == 0 { 5 } else { e.0 };
    crate::errno::set(code);
}

fn fail() -> i32 {
    -1
}

fn read_sockaddr(name: *const c_void, namelen: u32) -> Option<SockAddrIn> {
    if name.is_null() || namelen < 16 {
        crate::errno::set(EINVAL);
        return None;
    }
    let addr = unsafe { *(name as *const SockAddrIn) };
    if addr.sin_family as i32 != prussia_net::AF_INET {
        crate::errno::set(EAFNOSUPPORT);
        return None;
    }
    Some(addr)
}

fn write_sockaddr(addr: SockAddrIn, dst: *mut c_void, addrlen: *mut u32) {
    if !addrlen.is_null() {
        let cap = unsafe { *addrlen };
        if cap < 16 {
            crate::errno::set(EINVAL);
            return;
        }
        unsafe { *addrlen = 16 };
    }
    if !dst.is_null() {
        unsafe { *(dst as *mut SockAddrIn) = addr };
    }
}

/// `socket(domain, type, protocol)`.
#[no_mangle]
pub extern "C" fn socket(domain: i32, type_: i32, protocol: i32) -> i32 {
    match prussia_net::socket(domain, type_, protocol) {
        Ok(fd) => fd,
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `bind(fd, addr, len)`.
#[no_mangle]
pub extern "C" fn bind(fd: i32, name: *const c_void, namelen: u32) -> i32 {
    let Some(addr) = read_sockaddr(name, namelen) else {
        return fail();
    };
    match prussia_net::bind(fd, &addr) {
        Ok(()) => 0,
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `listen(fd, backlog)`.
#[no_mangle]
pub extern "C" fn listen(fd: i32, backlog: i32) -> i32 {
    match prussia_net::listen(fd, backlog) {
        Ok(()) => 0,
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `accept(fd, addr, addrlen)`.
#[no_mangle]
pub extern "C" fn accept(fd: i32, addr: *mut c_void, addrlen: *mut u32) -> i32 {
    match prussia_net::accept(fd) {
        Ok((newfd, peer)) => {
            write_sockaddr(peer, addr, addrlen);
            newfd
        }
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `connect(fd, addr, len)`.
#[no_mangle]
pub extern "C" fn connect(fd: i32, name: *const c_void, namelen: u32) -> i32 {
    let Some(addr) = read_sockaddr(name, namelen) else {
        return fail();
    };
    match prussia_net::connect(fd, &addr) {
        Ok(()) => 0,
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `send(fd, buf, len, flags)`.
#[no_mangle]
pub extern "C" fn send(fd: i32, buf: *const c_void, len: usize, flags: i32) -> isize {
    if buf.is_null() && len > 0 {
        crate::errno::set(EINVAL);
        return -1;
    }
    let data = if len == 0 {
        &[]
    } else {
        unsafe { core::slice::from_raw_parts(buf as *const u8, len) }
    };
    match prussia_net::send(fd, data, flags) {
        Ok(n) => n as isize,
        Err(e) => {
            set_errno_from(e);
            -1
        }
    }
}

/// `recv(fd, buf, len, flags)`.
#[no_mangle]
pub extern "C" fn recv(fd: i32, buf: *mut c_void, len: usize, flags: i32) -> isize {
    if buf.is_null() && len > 0 {
        crate::errno::set(EINVAL);
        return -1;
    }
    let data = if len == 0 {
        &mut []
    } else {
        unsafe { core::slice::from_raw_parts_mut(buf as *mut u8, len) }
    };
    match prussia_net::recv(fd, data, flags) {
        Ok(n) => n as isize,
        Err(e) => {
            set_errno_from(e);
            -1
        }
    }
}

/// `sendto(fd, buf, len, flags, dest, addrlen)`.
#[no_mangle]
pub extern "C" fn sendto(
    fd: i32,
    buf: *const c_void,
    len: usize,
    flags: i32,
    dest: *const c_void,
    addrlen: u32,
) -> isize {
    let Some(addr) = read_sockaddr(dest, addrlen) else {
        return -1;
    };
    if buf.is_null() && len > 0 {
        crate::errno::set(EINVAL);
        return -1;
    }
    let data = if len == 0 {
        &[]
    } else {
        unsafe { core::slice::from_raw_parts(buf as *const u8, len) }
    };
    match prussia_net::send_to(fd, data, flags, &addr) {
        Ok(n) => n as isize,
        Err(e) => {
            set_errno_from(e);
            -1
        }
    }
}

/// `recvfrom(fd, buf, len, flags, src, addrlen)`.
#[no_mangle]
pub extern "C" fn recvfrom(
    fd: i32,
    buf: *mut c_void,
    len: usize,
    flags: i32,
    src: *mut c_void,
    addrlen: *mut u32,
) -> isize {
    if buf.is_null() && len > 0 {
        crate::errno::set(EINVAL);
        return -1;
    }
    let data = if len == 0 {
        &mut []
    } else {
        unsafe { core::slice::from_raw_parts_mut(buf as *mut u8, len) }
    };
    match prussia_net::recv_from(fd, data, flags) {
        Ok((n, peer)) => {
            write_sockaddr(peer, src, addrlen);
            n as isize
        }
        Err(e) => {
            set_errno_from(e);
            -1
        }
    }
}

/// `close(fd)` for socket fds (see module deviations).
#[no_mangle]
pub extern "C" fn close(fd: i32) -> i32 {
    match prussia_net::close(fd) {
        Ok(()) => 0,
        Err(e) => {
            set_errno_from(e);
            fail()
        }
    }
}

/// `shutdown(fd, how)`: no ps2ips RPC — `ENOSYS` (documented).
#[no_mangle]
pub extern "C" fn shutdown(_fd: i32, _how: i32) -> i32 {
    crate::errno::set(ENOSYS);
    fail()
}

/// `setsockopt(...)`: no ps2ips RPC — `ENOSYS` (documented).
#[no_mangle]
pub extern "C" fn setsockopt(
    _fd: i32,
    _level: i32,
    _optname: i32,
    _optval: *const c_void,
    _optlen: u32,
) -> i32 {
    crate::errno::set(ENOSYS);
    fail()
}

/// `getsockopt(...)`: no ps2ips RPC — `ENOSYS` (documented).
#[no_mangle]
pub extern "C" fn getsockopt(
    _fd: i32,
    _level: i32,
    _optname: i32,
    _optval: *mut c_void,
    _optlen: *mut u32,
) -> i32 {
    crate::errno::set(ENOSYS);
    fail()
}

/// `getsockname(...)`: no ps2ips RPC — `ENOSYS` (documented).
#[no_mangle]
pub extern "C" fn getsockname(_fd: i32, _name: *mut c_void, _namelen: *mut u32) -> i32 {
    crate::errno::set(ENOSYS);
    fail()
}

/// `getpeername(...)`: no ps2ips RPC — `ENOSYS` (documented).
#[no_mangle]
pub extern "C" fn getpeername(_fd: i32, _name: *mut c_void, _namelen: *mut u32) -> i32 {
    crate::errno::set(ENOSYS);
    fail()
}

fn cstr(p: *const c_char) -> Option<&'static str> {
    if p.is_null() {
        return None;
    }
    let bytes = unsafe { core::ffi::CStr::from_ptr(p) }.to_bytes();
    // SAFETY: leaked-free static view helper; callers pass
    // NUL-terminated strings that outlive the call (C ABI).
    Some(core::str::from_utf8(bytes).unwrap_or(""))
}

/// `inet_addr(cp)`: dotted quad to network-order address word
/// (bytes in memory order: `a` at the lowest address); `INADDR_NONE`
/// (0xFFFFFFFF) on parse failure.
#[no_mangle]
pub extern "C" fn inet_addr(cp: *const c_char) -> u32 {
    match cstr(cp).and_then(Ipv4Addr::parse) {
        Some(ip) => u32::from_ne_bytes(ip.0),
        None => u32::MAX,
    }
}

/// `inet_aton(cp, addr)`: 1 on success (writes network-order
/// word to `*addr`), 0 on failure.
#[no_mangle]
pub extern "C" fn inet_aton(cp: *const c_char, addr: *mut u32) -> i32 {
    match cstr(cp).and_then(Ipv4Addr::parse) {
        Some(ip) => {
            if !addr.is_null() {
                unsafe { *addr = u32::from_ne_bytes(ip.0) };
            }
            1
        }
        None => 0,
    }
}

static mut NTOA_BUF: [u8; 16] = [0; 16];

fn format_ip(ip: Ipv4Addr, buf: &mut [u8]) -> usize {
    let mut pos = 0usize;
    for (i, octet) in ip.0.iter().enumerate() {
        if i > 0 {
            if pos >= buf.len() {
                break;
            }
            buf[pos] = b'.';
            pos += 1;
        }
        let mut v = *octet as u32;
        let mut digits = [0u8; 3];
        let mut d = 0usize;
        loop {
            digits[d] = b'0' + (v % 10) as u8;
            d += 1;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        while d > 0 {
            d -= 1;
            if pos < buf.len() {
                buf[pos] = digits[d];
                pos += 1;
            }
        }
    }
    pos
}

/// `inet_ntoa(addr)`: static dotted-quad buffer.
#[no_mangle]
pub extern "C" fn inet_ntoa(addr: u32) -> *mut c_char {
    let ip = Ipv4Addr(addr.to_ne_bytes());
    unsafe {
        NTOA_BUF = [0; 16];
        let n = format_ip(ip, &mut NTOA_BUF);
        NTOA_BUF[n] = 0;
        NTOA_BUF.as_mut_ptr() as *mut c_char
    }
}

/// `inet_pton(af, src, dst)`: AF_INET (2) only.
#[no_mangle]
pub extern "C" fn inet_pton(af: i32, src: *const c_char, dst: *mut c_void) -> i32 {
    if af != prussia_net::AF_INET {
        crate::errno::set(EAFNOSUPPORT);
        return -1;
    }
    match cstr(src).and_then(Ipv4Addr::parse) {
        Some(ip) => {
            if !dst.is_null() {
                unsafe { *(dst as *mut [u8; 4]) = ip.0 };
            }
            1
        }
        None => 0,
    }
}

/// `inet_ntop(af, src, dst, size)`: AF_INET (2) only; returns
/// `dst` on success, null on bad family/truncation.
#[no_mangle]
pub extern "C" fn inet_ntop(af: i32, src: *const c_void, dst: *mut c_char, size: usize) -> *mut c_char {
    if af != prussia_net::AF_INET || src.is_null() || dst.is_null() || size == 0 {
        crate::errno::set(EINVAL);
        return core::ptr::null_mut();
    }
    let ip = Ipv4Addr(unsafe { *(src as *const [u8; 4]) });
    let buf = unsafe { core::slice::from_raw_parts_mut(dst as *mut u8, size) };
    let n = format_ip(ip, buf);
    if n + 1 > size {
        crate::errno::set(34); // ERANGE
        return core::ptr::null_mut();
    }
    buf[n] = 0;
    dst
}

/// `htons(x)` (EE is little-endian: byte swap).
#[no_mangle]
pub extern "C" fn htons(x: u16) -> u16 {
    x.swap_bytes()
}

/// `ntohs(x)` (EE is little-endian: byte swap).
#[no_mangle]
pub extern "C" fn ntohs(x: u16) -> u16 {
    x.swap_bytes()
}

/// `htonl(x)` (EE is little-endian: byte swap).
#[no_mangle]
pub extern "C" fn htonl(x: u32) -> u32 {
    x.swap_bytes()
}

/// `ntohl(x)` (EE is little-endian: byte swap).
#[no_mangle]
pub extern "C" fn ntohl(x: u32) -> u32 {
    x.swap_bytes()
}
