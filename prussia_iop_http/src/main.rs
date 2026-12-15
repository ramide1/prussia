//! `ps2http` IOP module (ps2sdk `iop/fs/http` port, v1.1):
//! read-only ioman filesystem `http:` — each open connects
//! a TCP socket through the ps2ip IOP exports, sends an
//! HTTP/1.0 GET (with `Host:` and `User-Agent: PS2IP HTTP
//! Client`), consumes the response headers, and streams the
//! body. `lseek` only tracks a virtual position (size
//! discovery via SEEK_END + Content-Length); the stream
//! cannot seek, exactly like upstream.
//!
//! URL form: `http://host[:port]/path` (the `http:` device
//! prefix is stripped by ioman; the remainder starts with
//! `//`). Hosts may be IPs or DNS names (upstream comment
//! claims IP-only, but the code resolves domains via
//! `lwip_gethostbyname` — both paths ported).
//!
//! Deviations: per-open handles come from a fixed static
//! pool of 8 slots instead of `AllocSysMemory` per open
//! (same observable behaviour at this scale); header
//! parsing guards the NULL-deref cases upstream crashes on
//! (missing `CONTENT-LENGTH:`/`HTTP/1.` substrings, URL
//! without a path slash) and bounds the `hostAddr` copy to
//! its 100-byte buffer; a header-status error leaks the
//! socket exactly like upstream (no close on that path).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o ps2http.irx target/iop/release/prussia_iop_http`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::Kprintf;
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS,
};
use prussia_iop_rt::imports::{
    ipaddr_addr, lwip_close, lwip_connect, lwip_gethostbyname, lwip_recv, lwip_send, lwip_socket,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("ps2http", 1, 1);

/// errno values.
const EPERM: i32 = 1;
/// ENOENT.
const ENOENT: i32 = 2;
/// EIO.
const EIO: i32 = 5;
/// AF_INET.
const AF_INET: i32 = 2;
/// SOCK_STREAM.
const SOCK_STREAM: i32 = 1;
/// IPPROTO_TCP.
const IPPROTO_TCP: i32 = 6;
/// SEEK_SET.
const SEEK_SET: i32 = 0;
/// SEEK_CUR.
const SEEK_CUR: i32 = 1;
/// SEEK_END.
const SEEK_END: i32 = 2;
/// Handle pool size (upstream allocates per open).
const MAX_HANDLES: usize = 8;

/// Per-open state (`t_fioPrivData`).
#[derive(Clone, Copy)]
struct PrivData {
    used: bool,
    sock_fd: i32,
    file_size: i32,
    file_pos: i32,
}

const PRIV_EMPTY: PrivData = PrivData {
    used: false,
    sock_fd: -1,
    file_size: 0,
    file_pos: 0,
};

static mut HANDLES: [PrivData; MAX_HANDLES] = [PRIV_EMPTY; MAX_HANDLES];

#[inline(never)]
fn handles() -> *mut PrivData {
    core::hint::black_box(core::ptr::addr_of_mut!(HANDLES) as *mut PrivData)
}

/// Clear a handle slot field-wise (whole-struct
/// `PRIV_EMPTY` copies become shared-lui inline loads).
#[inline(never)]
fn priv_clear(slot: *mut PrivData) {
    unsafe {
        core::ptr::write_bytes(slot as *mut u8, 0, core::mem::size_of::<PrivData>());
        (*slot).sock_fd = -1;
    }
}

/// `struct hostent` (lwIP netdb layout) for the resolver.
#[repr(C)]
struct Hostent {
    h_name: *mut u8,
    h_aliases: *mut *mut u8,
    h_addrtype: i32,
    h_length: i32,
    h_addr_list: *mut *mut u8,
}

// --- small helpers ---

#[inline(never)]
fn kprintf_str(s: *const u8) {
    unsafe {
        Kprintf(s);
    }
}

#[inline(never)]
fn send_bytes(fd: i32, data: *const u8, len: usize) -> i32 {
    unsafe { lwip_send(fd, data, len as i32, 0) }
}

#[inline(never)]
fn send_lit(fd: i32, lit: &[u8]) -> i32 {
    send_bytes(fd, lit.as_ptr(), lit.len())
}

// Per-literal send helpers: a literal materialised at a
// `send_lit` call site gets its LO16 scheduled into the
// preceding jal's delay slot, breaking HI16/LO16 adjacency.
#[inline(never)]
fn send_get(fd: i32) -> i32 {
    send_lit(fd, b"GET ")
}

#[inline(never)]
fn send_getend(fd: i32) -> i32 {
    send_lit(fd, b" HTTP/1.0\r\n")
}

#[inline(never)]
fn send_host_hdr(fd: i32) -> i32 {
    send_lit(fd, b"Host: ")
}

#[inline(never)]
fn send_user_agent(fd: i32) -> i32 {
    send_lit(fd, b"User-Agent: PS2IP HTTP Client\r\n")
}

#[inline(never)]
fn send_endheader(fd: i32) -> i32 {
    // Single materialisation site for "\r\n" (sent twice).
    send_bytes(fd, b"\r\n".as_ptr(), 2)
}

#[inline(never)]
fn find_substr(hay: *const u8, needle: &[u8]) -> *const u8 {
    unsafe {
        let mut i = 0usize;
        loop {
            let c = *hay.add(i);
            if c == 0 {
                return core::ptr::null();
            }
            let mut ok = true;
            let mut j = 0usize;
            while j < needle.len() {
                let hc = *hay.add(i + j);
                if hc == 0 || hc != needle[j] {
                    ok = false;
                    break;
                }
                j += 1;
            }
            if ok {
                return hay.add(i);
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn parse_long(s: *const u8) -> i32 {
    unsafe {
        let mut p = s;
        let mut neg = false;
        if *p == b'-' {
            neg = true;
            p = p.add(1);
        } else if *p == b'+' {
            p = p.add(1);
        }
        let mut v: i64 = 0;
        let mut any = false;
        while *p >= b'0' && *p <= b'9' {
            v = v * 10 + (*p - b'0') as i64;
            any = true;
            p = p.add(1);
        }
        if !any {
            return 0;
        }
        if neg {
            -(v as i32)
        } else {
            v as i32
        }
    }
}

/// `parseContentLength` (upstream; NULL-guarded).
#[inline(never)]
fn parse_content_length(mime: *const u8) -> i32 {
    unsafe {
        let line = find_substr(mime, b"CONTENT-LENGTH:");
        if line.is_null() {
            return 0;
        }
        let mut p = line.add(15);
        while *p == b' ' || *p == b'\t' {
            p = p.add(1);
        }
        parse_long(p)
    }
}

/// `isErrorHeader` (upstream mutates the buffer; NULL-guarded).
#[inline(never)]
fn is_error_header(mime: *mut u8) -> i32 {
    unsafe {
        let line = find_substr(mime, b"HTTP/1.");
        if line.is_null() {
            return 0;
        }
        let mut p = line.add(7) as *mut u8;
        p = p.add(1); // minor version digit
        while *p == b' ' || *p == b'\t' {
            p = p.add(1);
        }
        let mut i = 0usize;
        while *p.add(i) != b' ' && *p.add(i) != b'\t' && *p.add(i) != 0 {
            i += 1;
        }
        *p.add(i) = 0;
        let code = parse_long(p);
        if code == 200 {
            0
        } else {
            code
        }
    }
}

/// `readLine`: one byte at a time until '\n' or buffer full.
/// Returns the count excluding '\n' (upstream semantics).
#[inline(never)]
fn read_line(fd: i32, buffer: *mut u8, size: i32) -> i32 {
    unsafe {
        let mut ptr = buffer;
        let mut count: i32 = 0;
        while count < size {
            let rc = lwip_recv(fd, ptr, 1, 0);
            if rc <= 0 {
                return rc;
            }
            if *ptr == b'\n' {
                break;
            }
            count += 1;
            ptr = ptr.add(1);
        }
        *ptr = 0;
        count
    }
}

/// `_ResolveHostname`: first address of `lwip_gethostbyname`.
#[inline(never)]
fn resolve_hostname(hostname: *const u8, ip_out: *mut u8) -> bool {
    unsafe {
        let he = lwip_gethostbyname(hostname) as *const Hostent;
        if he.is_null() {
            return false;
        }
        let list = (*he).h_addr_list;
        if list.is_null() {
            return false;
        }
        let first = *list;
        if first.is_null() {
            return false;
        }
        core::ptr::copy_nonoverlapping(first, ip_out, 4);
        true
    }
}

/// `resolveAddress`: parse `//host[:port]/path` into
/// `server` (sockaddr_in bytes) + `host_addr`; returns the
/// path pointer or null. Bounds-guarded (see crate docs).
#[inline(never)]
fn resolve_address(server: *mut u8, url_in: *const u8, host_addr: *mut u8) -> *const u8 {
    unsafe {
        let mut url = url_in;
        while *url == b'/' {
            url = url.add(1);
        }
        let mut addr = [0u8; 128];
        let addr_p = addr.as_mut_ptr();
        let mut port = [0u8; 6];
        port[0] = b'8';
        port[1] = b'0';
        port[2] = 0;
        let mut is_domain = false;
        let mut i = 0usize;
        while i < 127 {
            let c = *url.add(i);
            if c == 0 || c == b'/' {
                break;
            }
            *addr_p.add(i) = c;
            if !(c >= b'0' && c <= b'9') && c != b'.' {
                if c == b':' {
                    let mut w = 0usize;
                    while w < 5 && i + 1 + w < 127 {
                        let pc = *url.add(i + 1 + w);
                        if pc == b'/' || pc == 0 {
                            break;
                        }
                        port[w] = pc;
                        w += 1;
                    }
                    port[w] = 0;
                    break;
                }
                is_domain = true;
            }
            i += 1;
        }
        *addr_p.add(i) = 0;
        // strcpy(hostAddr, addr) bounded to the 100-byte dest.
        let mut hn = 0usize;
        while hn < 99 && *addr_p.add(hn) != 0 {
            *host_addr.add(hn) = *addr_p.add(hn);
            hn += 1;
        }
        *host_addr.add(hn) = 0;
        core::ptr::write_bytes(server, 0, 16);
        core::ptr::write_unaligned(server as *mut u16, AF_INET as u16);
        if is_domain {
            if !resolve_hostname(addr_p, server.add(4)) {
                return core::ptr::null();
            }
        } else {
            let v = ipaddr_addr(addr_p);
            core::ptr::copy_nonoverlapping((&v as *const u32) as *const u8, server.add(4), 4);
        }
        let portv = parse_long(port.as_ptr());
        let be = (portv as u16).to_be_bytes();
        *server.add(2) = be[0];
        *server.add(3) = be[1];
        // GET path: first '/' from the (slash-stripped) url.
        let mut p = url;
        loop {
            let c = *p;
            if c == b'/' {
                return p;
            }
            if c == 0 {
                return b"/\0".as_ptr();
            }
            p = p.add(1);
        }
    }
}

/// `httpConnect`: socket+connect+GET+header parse.
/// Returns the socket fd, or a negative error (upstream:
/// status-code errors return `-code`, socket leaks there).
#[inline(never)]
fn http_connect(server: *const u8, host_addr: *const u8, url: *const u8, priv_: *mut PrivData) -> i32 {
    unsafe {
        let sock = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if sock < 0 {
            kprintf_str(b"PS2HTTP: SOCKET FAILED\n\0".as_ptr());
            return -1;
        }
        if lwip_connect(sock, server, 16) < 0 {
            unsafe {
                Kprintf(b"PS2HTTP: CONNECT FAILED %i\n\0".as_ptr(), sock);
            }
            return -1;
        }
        let mut url_len = 0usize;
        while *url.add(url_len) != 0 {
            url_len += 1;
        }
        let mut host_len = 0usize;
        while *host_addr.add(host_len) != 0 {
            host_len += 1;
        }
        // Single materialisation site for the failure
        // string (one literal, eight call sites).
        #[inline(never)]
        fn print_send_failed(fd: i32) {
            unsafe {
                Kprintf(b"HTTP: SEND FAILED %i\n\0".as_ptr(), fd);
            }
        }
        macro_rules! try_send {
            ($e:expr) => {
                if $e < 0 {
                    print_send_failed(sock);
                    return -1;
                }
            };
        }
        try_send!(send_get(sock));
        try_send!(send_bytes(sock, url, url_len));
        try_send!(send_getend(sock));
        try_send!(send_host_hdr(sock));
        try_send!(send_bytes(sock, host_addr, host_len));
        try_send!(send_endheader(sock));
        try_send!(send_user_agent(sock));
        try_send!(send_endheader(sock));

        let mut mime = [0u8; 100];
        let mime_p = mime.as_mut_ptr();
        loop {
            let rc = read_line(sock, mime_p, 100);
            if rc < 0 {
                return rc;
            }
            if rc == 0 {
                break;
            }
            if rc == 1 && *mime_p == b'\r' {
                break;
            }
            // uppercase in place
            let mut i = 0usize;
            while *mime_p.add(i) != 0 {
                let c = *mime_p.add(i);
                if c >= b'a' && c <= b'z' {
                    *mime_p.add(i) = c - b'a' + b'A';
                }
                i += 1;
            }
            if !find_substr(mime_p, b"HTTP/1.").is_null() {
                let rc2 = is_error_header(mime_p);
                if rc2 != 0 {
                    return -rc2;
                }
            }
            if !find_substr(mime_p, b"CONTENT-LENGTH:").is_null() {
                (*priv_).file_size = parse_content_length(mime_p);
            }
        }
        sock
    }
}

fn priv_of(f: *mut IopFile) -> *mut PrivData {
    unsafe { (*f).privdata as *mut PrivData }
}

extern "C" fn http_open(f: *mut IopFile, name: *const u8, _mode: i32) -> i32 {
    unsafe {
        let pool = handles();
        let mut slot: *mut PrivData = core::ptr::null_mut();
        let mut i = 0;
        while i < MAX_HANDLES {
            let cand = pool.add(i);
            if !(*cand).used {
                slot = cand;
                break;
            }
            i += 1;
        }
        if slot.is_null() {
            return -EPERM;
        }
        priv_clear(slot);
        (*slot).used = true;
        (*f).privdata = slot as *mut c_void;

        let mut server = [0u8; 16];
        let mut host_addr = [0u8; 100];
        let get_name = resolve_address(server.as_mut_ptr(), name, host_addr.as_mut_ptr());
        if get_name.is_null() {
            (*slot).used = false;
            (*f).privdata = core::ptr::null_mut();
            return -ENOENT;
        }
        let peer = http_connect(server.as_ptr(), host_addr.as_ptr(), get_name, slot);
        if peer < 0 {
            (*slot).used = false;
            (*f).privdata = core::ptr::null_mut();
            return peer;
        }
        (*slot).sock_fd = peer;
        0
    }
}

extern "C" fn http_close(f: *mut IopFile) -> i32 {
    unsafe {
        let priv_ = priv_of(f);
        if !priv_.is_null() {
            lwip_close((*priv_).sock_fd);
            priv_clear(priv_);
            (*f).privdata = core::ptr::null_mut();
        }
    }
    0
}

extern "C" fn http_read(f: *mut IopFile, buffer: *mut u8, size: i32) -> i32 {
    unsafe {
        let priv_ = priv_of(f);
        if priv_.is_null() {
            return -EIO;
        }
        let mut left = size;
        let mut total = 0i32;
        loop {
            let r = lwip_recv((*priv_).sock_fd, buffer.add(total as usize), left, 0);
            if r <= 0 {
                break;
            }
            left -= r;
            total += r;
            if left == 0 {
                break;
            }
        }
        total
    }
}

extern "C" fn http_lseek(f: *mut IopFile, offset: i32, mode: i32) -> i32 {
    unsafe {
        let priv_ = priv_of(f);
        if priv_.is_null() {
            return -EIO;
        }
        if mode == SEEK_SET {
            (*priv_).file_pos = offset;
        } else if mode == SEEK_CUR {
            (*priv_).file_pos += offset;
        } else if mode == SEEK_END {
            (*priv_).file_pos = (*priv_).file_size + offset;
        } else {
            return -EPERM;
        }
        (*priv_).file_pos
    }
}

extern "C" fn ret0_dev(_d: *mut IopDevice) -> i32 {
    0
}
extern "C" fn ret_eio_file(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn ret_eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_read(_f: *mut IopFile, _ptr: *mut u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_lseek(_f: *mut IopFile, _pos: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn ret_eio_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn ret_eio_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    -EIO
}
extern "C" fn ret_eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    -EIO
}
extern "C" fn ret_eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    -EIO
}

static HTTP_OPS: IopDeviceOps = IopDeviceOps {
    init: ret0_dev,
    deinit: ret0_dev,
    format: ret_eio_file,
    open: http_open,
    close: http_close,
    read: http_read,
    write: ret_eio_write,
    lseek: http_lseek,
    ioctl: ret_eio_ioctl,
    remove: ret_eio_str,
    mkdir: ret_eio_str,
    rmdir: ret_eio_str,
    dopen: ret_eio_str,
    dclose: ret_eio_file,
    dread: ret_eio_dread,
    getstat: ret_eio_getstat,
    chstat: ret_eio_chstat,
};

static mut HTTP_DEVICE: IopDevice = IopDevice {
    name: b"http\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"HTTP client file driver\0".as_ptr(),
    ops: core::ptr::addr_of!(HTTP_OPS),
};

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    kprintf_str(b"PS2HTTP: Module Loaded\n\0".as_ptr());
    kprintf_str(b"PS2HTTP: Adding 'http' driver into io system\n\0".as_ptr());
    let _ = prussia_iop_kernel::ioman::remove_driver(b"http\0");
    let _ = unsafe { prussia_iop_kernel::ioman::add_driver(core::ptr::addr_of_mut!(HTTP_DEVICE)) };
    MODULE_RESIDENT_END
}
