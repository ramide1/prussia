//! C ABI netdb layer (`gethostbyname` family, ps2sdk
//! `ee/libcglue` netdb dispatch to the lwIP socket ops),
//! implemented over this crate's stub resolver
//! ([`crate::gethostbyname`]) and dotted-quad parsing.
//!
//! Layouts follow lwIP's `netdb.h` (`struct hostent` /
//! `struct addrinfo`, error codes `EAI_*`/`HOST_NOT_FOUND`…).
//!
//! Deviations from lwIP (documented):
//! - Results live in **static storage** (one outstanding
//!   `hostent` / `addrinfo` at a time, overwritten by the next
//!   call) instead of lwIP's allocation pool.
//! - `gethostbyaddr` has no reverse-DNS source in the stub
//!   resolver, so `h_name` is the dotted-quad form of the
//!   address (lwip would DNS-query PTR and fail without a
//!   server; the name is still a valid hostent).
//! - `getaddrinfo` returns a single IPv4 entry; `AI_CANONNAME`
//!   fills the canonical name from `nodename` when requested.
//! - Resolution failure is reported as `HOST_NOT_FOUND`
//!   (the stub resolver distinguishes nothing finer).

use crate::{AF_INET, Ipv4Addr};
use core::ffi::{c_char, c_void};

/// `HOST_NOT_FOUND` (lwip netdb error codes).
pub const HOST_NOT_FOUND: i32 = 210;
/// `NO_DATA`.
pub const NO_DATA: i32 = 211;
/// `NO_RECOVERY`.
pub const NO_RECOVERY: i32 = 212;
/// `TRY_AGAIN`.
pub const TRY_AGAIN: i32 = 213;

/// `EAI_NONAME`.
pub const EAI_NONAME: i32 = 200;
/// `EAI_SERVICE`.
pub const EAI_SERVICE: i32 = 201;
/// `EAI_FAIL`.
pub const EAI_FAIL: i32 = 202;
/// `EAI_MEMORY`.
pub const EAI_MEMORY: i32 = 203;
/// `EAI_FAMILY` (address family not supported).
pub const EAI_FAMILY: i32 = 204;

/// `AI_PASSIVE` hint flag.
pub const AI_PASSIVE: i32 = 0x01;
/// `AI_CANONNAME` hint flag.
pub const AI_CANONNAME: i32 = 0x02;

/// `h_errno` (lwip DNS API error variable).
#[no_mangle]
pub static mut h_errno: i32 = 0;

/// `struct hostent` (lwip `netdb.h` layout).
#[repr(C)]
pub struct Hostent {
    /// Official host name.
    pub h_name: *mut c_char,
    /// Null-terminated alias pointer array.
    pub h_aliases: *mut *mut c_char,
    /// Address type (`AF_INET`).
    pub h_addrtype: i32,
    /// Address length in bytes (4).
    pub h_length: i32,
    /// Null-terminated address pointer array.
    pub h_addr_list: *mut *mut c_char,
}

/// `struct addrinfo` (lwip `netdb.h` layout; `socklen_t` is
/// 4 bytes on this target either way).
#[repr(C)]
pub struct AddrInfo {
    /// Input flags (echoed from hints).
    pub ai_flags: i32,
    /// Address family (`AF_INET`).
    pub ai_family: i32,
    /// Socket type (from hints, else 0).
    pub ai_socktype: i32,
    /// Protocol (from hints, else 0).
    pub ai_protocol: i32,
    /// Socket address length (16).
    pub ai_addrlen: u32,
    /// `struct sockaddr_in *`.
    pub ai_addr: *mut c_void,
    /// Canonical name (only with `AI_CANONNAME`).
    pub ai_canonname: *mut c_char,
    /// Next result (always null in the stub).
    pub ai_next: *mut AddrInfo,
}

static mut HOSTENT: Hostent = Hostent {
    h_name: core::ptr::null_mut(),
    h_aliases: core::ptr::null_mut(),
    h_addrtype: 0,
    h_length: 0,
    h_addr_list: core::ptr::null_mut(),
};
static mut HOSTNAME_BUF: [u8; 256] = [0; 256];
static mut HOST_ADDR: [u8; 4] = [0; 4];
static mut HOST_ADDR_LIST: [*mut c_char; 2] = [core::ptr::null_mut(), core::ptr::null_mut()];
static mut HOST_ALIASES: [*mut c_char; 1] = [core::ptr::null_mut()];

static mut STATIC_ADDRINFO: AddrInfo = AddrInfo {
    ai_flags: 0,
    ai_family: 0,
    ai_socktype: 0,
    ai_protocol: 0,
    ai_addrlen: 0,
    ai_addr: core::ptr::null_mut(),
    ai_canonname: core::ptr::null_mut(),
    ai_next: core::ptr::null_mut(),
};
static mut STATIC_SOCKADDR: crate::SockAddrIn = crate::SockAddrIn {
    sin_len: 16,
    sin_family: 2,
    sin_port: 0,
    sin_addr: Ipv4Addr([0, 0, 0, 0]),
    sin_zero: [0; 8],
};
static mut CANONNAME_BUF: [u8; 256] = [0; 256];

fn set_h_errno(v: i32) {
    unsafe { h_errno = v };
}

fn c_str<'a>(p: *const c_char) -> Option<&'a str> {
    if p.is_null() {
        return None;
    }
    // SAFETY: caller guarantees a NUL-terminated string.
    let bytes = unsafe { core::ffi::CStr::from_ptr(p) }.to_bytes();
    Some(core::str::from_utf8(bytes).unwrap_or(""))
}

fn fill_static_hostent(name: &str, ip: Ipv4Addr) -> *mut Hostent {
    unsafe {
        HOSTNAME_BUF = [0; 256];
        let raw = name.as_bytes();
        let n = core::cmp::min(raw.len(), 255);
        HOSTNAME_BUF[..n].copy_from_slice(&raw[..n]);
        HOST_ADDR = ip.0;
        HOST_ADDR_LIST[0] = HOST_ADDR.as_mut_ptr() as *mut c_char;
        HOST_ADDR_LIST[1] = core::ptr::null_mut();
        HOST_ALIASES[0] = core::ptr::null_mut();
        HOSTENT.h_name = HOSTNAME_BUF.as_mut_ptr() as *mut c_char;
        HOSTENT.h_aliases = HOST_ALIASES.as_mut_ptr();
        HOSTENT.h_addrtype = AF_INET;
        HOSTENT.h_length = 4;
        HOSTENT.h_addr_list = HOST_ADDR_LIST.as_mut_ptr();
        &mut HOSTENT
    }
}

fn resolve(name: Option<&str>) -> Option<Ipv4Addr> {
    let name = name?;
    if let Some(ip) = Ipv4Addr::parse(name) {
        return Some(ip);
    }
    crate::gethostbyname(name).ok()
}

/// `gethostbyname(name)`: static hostent on success, null with
/// `h_errno = HOST_NOT_FOUND` on failure.
#[no_mangle]
pub extern "C" fn gethostbyname(name: *const c_char) -> *mut Hostent {
    let name_str = c_str(name);
    match resolve(name_str) {
        Some(ip) => fill_static_hostent(name_str.unwrap_or(""), ip),
        None => {
            set_h_errno(HOST_NOT_FOUND);
            core::ptr::null_mut()
        }
    }
}

/// `gethostbyname_r(name, ret, buf, buflen, result, h_errnop)`:
/// POSIX-style reentrant form filling caller storage. Returns
/// 0 with `*result` set (or null + `*h_errnop` on not-found),
/// or 34 (`ERANGE`) when `buf` is too small.
#[no_mangle]
pub extern "C" fn gethostbyname_r(
    name: *const c_char,
    ret: *mut Hostent,
    buf: *mut c_char,
    buflen: usize,
    result: *mut *mut Hostent,
    h_errnop: *mut i32,
) -> i32 {
    let name_str = c_str(name);
    let Some(ip) = resolve(name_str) else {
        if !result.is_null() {
            unsafe { *result = core::ptr::null_mut() };
        }
        if !h_errnop.is_null() {
            unsafe { *h_errnop = HOST_NOT_FOUND };
        }
        return 0;
    };
    let name = name_str.unwrap_or("");
    // Layout in buf: name\0, pad4, addr[4], pad4,
    // addr_list[2] ptrs, aliases[1] ptr.
    let name_len = core::cmp::min(name.len(), 255);
    let addr_off = (name_len + 1 + 3) & !3;
    let list_off = (addr_off + 4 + 3) & !3;
    let total = list_off + 3 * 4;
    if buf.is_null() || ret.is_null() || buflen < total {
        if !result.is_null() {
            unsafe { *result = core::ptr::null_mut() };
        }
        return 34; // ERANGE
    }
    unsafe {
        let b = buf as *mut u8;
        core::ptr::write_bytes(b, 0, total);
        core::ptr::copy_nonoverlapping(name.as_ptr(), b, name_len);
        core::ptr::copy_nonoverlapping(ip.0.as_ptr(), b.add(addr_off), 4);
        let list = b.add(list_off) as *mut *mut c_char;
        *list = b.add(addr_off) as *mut c_char;
        *list.add(1) = core::ptr::null_mut();
        *list.add(2) = core::ptr::null_mut();
        (*ret).h_name = buf;
        (*ret).h_aliases = list.add(2);
        (*ret).h_addrtype = AF_INET;
        (*ret).h_length = 4;
        (*ret).h_addr_list = list;
        if !result.is_null() {
            *result = ret;
        }
    }
    0
}

/// `gethostbyaddr(addr, len, type)`: IPv4 only in the stub;
/// `h_name` is the dotted-quad form (no reverse DNS source).
#[no_mangle]
pub extern "C" fn gethostbyaddr(addr: *const c_void, len: i32, typ: i32) -> *mut Hostent {
    if addr.is_null() || len != 4 || typ != AF_INET {
        set_h_errno(NO_RECOVERY);
        return core::ptr::null_mut();
    }
    let bytes = unsafe { *(addr as *const [u8; 4]) };
    let ip = Ipv4Addr(bytes);
    let mut name_buf = [0u8; 16];
    let mut pos = 0usize;
    for (i, octet) in bytes.iter().enumerate() {
        if i > 0 {
            name_buf[pos] = b'.';
            pos += 1;
        }
        let mut v = *octet as u32;
        let mut digits = [0u8; 3];
        let mut d = 0;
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
            name_buf[pos] = digits[d];
            pos += 1;
        }
    }
    let name = core::str::from_utf8(&name_buf[..pos]).unwrap_or("");
    fill_static_hostent(name, ip)
}

/// `getaddrinfo(nodename, servname, hints, res)`: single-entry
/// IPv4 result in static storage (see module deviations).
/// Returns 0 on success or an `EAI_*` code.
#[no_mangle]
pub extern "C" fn getaddrinfo(
    nodename: *const c_char,
    servname: *const c_char,
    hints: *const AddrInfo,
    res: *mut *mut AddrInfo,
) -> i32 {
    if res.is_null() {
        return EAI_FAIL;
    }
    // Port: decimal service, NULL/empty = 0.
    let mut port: u32 = 0;
    if let Some(s) = c_str(servname) {
        if !s.is_empty() {
            for &b in s.as_bytes() {
                if !b.is_ascii_digit() {
                    return EAI_SERVICE;
                }
                port = port * 10 + (b - b'0') as u32;
                if port > 65535 {
                    return EAI_SERVICE;
                }
            }
        }
    }
    let (flags, family, socktype, protocol) = if hints.is_null() {
        (0, 0, 0, 0)
    } else {
        let h = unsafe { &*hints };
        (h.ai_flags, h.ai_family, h.ai_socktype, h.ai_protocol)
    };
    if family != 0 && family != AF_INET {
        return EAI_FAMILY;
    }
    let node = c_str(nodename);
    let ip = match node {
        None => {
            if flags & AI_PASSIVE != 0 {
                Ipv4Addr::ANY
            } else {
                Ipv4Addr([127, 0, 0, 1])
            }
        }
        Some(n) => {
            if let Some(v) = Ipv4Addr::parse(n) {
                v
            } else {
                match resolve(Some(n)) {
                    Some(v) => v,
                    None => return EAI_NONAME,
                }
            }
        }
    };
    unsafe {
        STATIC_SOCKADDR = crate::SockAddrIn::new(ip, port as u16);
        STATIC_ADDRINFO.ai_flags = flags;
        STATIC_ADDRINFO.ai_family = AF_INET;
        STATIC_ADDRINFO.ai_socktype = socktype;
        STATIC_ADDRINFO.ai_protocol = protocol;
        STATIC_ADDRINFO.ai_addrlen = 16;
        STATIC_ADDRINFO.ai_addr = core::ptr::addr_of_mut!(STATIC_SOCKADDR) as *mut c_void;
        STATIC_ADDRINFO.ai_canonname = core::ptr::null_mut();
        if flags & AI_CANONNAME != 0 {
            if let Some(n) = node {
                CANONNAME_BUF = [0; 256];
                let raw = n.as_bytes();
                let m = core::cmp::min(raw.len(), 255);
                CANONNAME_BUF[..m].copy_from_slice(&raw[..m]);
                STATIC_ADDRINFO.ai_canonname = CANONNAME_BUF.as_mut_ptr() as *mut c_char;
            }
        }
        STATIC_ADDRINFO.ai_next = core::ptr::null_mut();
        *res = &mut STATIC_ADDRINFO;
    }
    0
}

/// `freeaddrinfo(ai)`: no-op — results live in static storage
/// (see module deviations); accepts null like lwIP.
#[no_mangle]
pub extern "C" fn freeaddrinfo(_ai: *mut AddrInfo) {}
