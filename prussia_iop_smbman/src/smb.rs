//! SMB1 (NT LM 0.12) client protocol over raw TCP, ported from
//! ps2sdk `iop/network/smbman/src/smb.c` (+ `poll.c` single-fd
//! subset). Wire layouts mirror `smb.h` packed structs field for
//! field; error mapping and quirks follow upstream (including the
//! FindNext2 response-parameter offset quirk and the LM-response
//! reuse for NTLM in `AddPassword`).
//!
//! Safety deviations: received packet sizes are bounds-checked
//! against the 4224-byte static buffer and string copies are
//! bounded (upstream trusts server lengths in a few spots).

use core::ffi::c_void;
use prussia_iop_rt::imports::{
    ipaddr_addr, lwip_close, lwip_connect, lwip_recv, lwip_select, lwip_send, lwip_setsockopt,
    lwip_shutdown, lwip_socket,
};

use crate::crypto;

const EIO: i32 = 5;
const EACCES: i32 = 13;
const EINVAL: i32 = 22;

const SMB_MAGIC: u32 = 0x424d_53ff;
const MAX_SMB_BUF: usize = 4096;
const MAX_SMB_BUF_HDR: usize = 128;
const BUF_TOTAL: usize = MAX_SMB_BUF + MAX_SMB_BUF_HDR;
const CLIENT_MAX_XFER: i32 = 65535;

const AF_INET: i32 = 2;
const SOCK_STREAM: i32 = 1;
const IPPROTO_TCP: i32 = 6;
const TCP_NODELAY: i32 = 1;
const SHUT_WR: i32 = 1;

// SMB header offsets (smb.h).
const OFF_CMD: usize = 4;
const OFF_FLAGS: usize = 9;
const OFF_FLAGS2: usize = 10;
const OFF_TID: usize = 24;
const OFF_UID: usize = 28;
const OFF_WORDCOUNT: usize = 32;

const FLAGS_CANONICAL: u8 = 0x10;
const FLAGS_CASELESS: u8 = 0x08;
const FLAGS2_UNICODE: u16 = 0x8000;
const FLAGS2_32BIT: u16 = 0x4000;
const FLAGS2_KNOWS_LONG: u16 = 0x0001;

const CAP_UNICODE: u32 = 0x0000_0004;
const CAP_LARGE_FILES: u32 = 0x0000_0008;
const CAP_NT_SMBS: u32 = 0x0000_0010;
const CAP_STATUS32: u32 = 0x0000_0040;
const CAP_NT_FIND: u32 = 0x0000_0200;
const CAP_LEVEL_II: u32 = 0x0000_0080;
const CAP_LARGE_READX: u32 = 0x0000_4000;
const CAP_LARGE_WRITEX: u32 = 0x0000_8000;
const CAP_EXT_SEC: u32 = 0x8000_0000;

const SEC_USER_LEVEL: u8 = 0x01;
const SEC_CHALLENGE: u8 = 0x02;

const STATUS_SUCCESS: u32 = 0x0000_0000;
const STATUS_ACCESS_DENIED: u32 = 0xc000_0022;
const STATUS_LOGON_FAILURE: u32 = 0xc000_006d;

const LM_AUTH: i32 = 0;
const NTLM_AUTH: i32 = 1;

const ATTR_READONLY: u16 = 0x01;
const ATTR_HIDDEN: u16 = 0x02;
const ATTR_SYSTEM: u16 = 0x04;
const ATTR_DIRECTORY: u16 = 0x10;
const ATTR_ARCHIVE: u16 = 0x20;

// ---------------------------------------------------------------------
// Shared types (ps2smb.h / smb.h).

/// `server_specs_t` (global connection state).
#[derive(Clone, Copy)]
pub struct ServerSpecs {
    /// Server IP as dotted string (from connect).
    pub server_ip: [u8; 16],
    /// Max buffer size from negotiate.
    pub max_buffer_size: u32,
    /// Session key from negotiate.
    pub session_key: u32,
    /// Raw server capabilities.
    pub capabilities: u32,
    /// Max multiplex count.
    pub max_mpx_count: u16,
    /// 0 = share level, 1 = user level.
    pub security_mode: u8,
    /// 0 = plaintext passwords, 1 = challenge/response.
    pub password_type: u8,
    /// Primary domain server name.
    pub primary_domain: [u8; 64],
    /// Encryption key (server challenge).
    pub encryption_key: [u8; 8],
}

impl Default for ServerSpecs {
    fn default() -> Self {
        Self {
            server_ip: [0; 16],
            max_buffer_size: 0,
            session_key: 0,
            capabilities: 0,
            max_mpx_count: 0,
            security_mode: 0,
            password_type: 0,
            primary_domain: [0; 64],
            encryption_key: [0; 8],
        }
    }
}

/// `PathInformation_t` (smb.h).
#[derive(Clone, Copy, Default)]
pub struct PathInfo {
    /// Creation FILETIME.
    pub created: i64,
    /// Last access FILETIME.
    pub last_access: i64,
    /// Last write FILETIME.
    pub last_write: i64,
    /// Change FILETIME.
    pub change: i64,
    /// Extended file attributes.
    pub file_attributes: u32,
    /// Allocation size.
    pub allocation_size: u64,
    /// End of file (size).
    pub end_of_file: u64,
    /// Hard link count.
    pub link_count: u32,
    /// Delete pending flag.
    pub delete_pending: u8,
    /// Is directory flag.
    pub is_directory: u8,
}

/// `SearchInfo_t` (smb.h); flexible FileName is fixed at 256 here.
pub struct SearchInfo {
    /// Search id (SID).
    pub sid: i32,
    /// End-of-search flag.
    pub eos: i32,
    /// File info of the current entry.
    pub file_info: PathInfo,
    /// Current entry name.
    pub file_name: [u8; 256],
}

impl Default for SearchInfo {
    fn default() -> Self {
        Self { sid: 0, eos: 0, file_info: PathInfo::default(), file_name: [0; 256] }
    }
}

/// `ShareEntry_t` (ps2smb.h): 512 bytes, DMAed to EE by GetShareList.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ShareEntry {
    /// Share name.
    pub share_name: [u8; 256],
    /// Share comment.
    pub share_comment: [u8; 256],
}

impl Default for ShareEntry {
    fn default() -> Self {
        Self { share_name: [0; 256], share_comment: [0; 256] }
    }
}

/// `smbQueryDiskInfo_out_t` (ps2smb.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct QueryDiskOut {
    /// Total units.
    pub total_units: i32,
    /// Blocks per unit.
    pub blocks_per_unit: i32,
    /// Block size.
    pub block_size: i32,
    /// Free units.
    pub free_units: i32,
}

#[repr(align(16))]
struct SmbBuf([u8; BUF_TOTAL + 4]);

static mut BUF: SmbBuf = SmbBuf([0; BUF_TOTAL + 4]);
static mut SPECS: ServerSpecs = ServerSpecs {
    server_ip: [0; 16],
    max_buffer_size: 0,
    session_key: 0,
    capabilities: 0,
    max_mpx_count: 0,
    security_mode: 0,
    password_type: 0,
    primary_domain: [0; 64],
    encryption_key: [0; 8],
};
static mut MAIN_SOCKET: i32 = -1;

#[inline(never)]
fn native_os_ptr() -> *const u8 {
    core::hint::black_box(b"PlayStation 2\0".as_ptr())
}

#[inline(never)]
fn native_lanman_ptr() -> *const u8 {
    core::hint::black_box(b"SMBMAN\0".as_ptr())
}

#[inline(never)]
fn dialect_ptr() -> *const u8 {
    core::hint::black_box(b"NT LM 0.12\0".as_ptr())
}

#[inline(never)]
fn specs() -> *mut ServerSpecs {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(SPECS) })
}

/// Copy of the current server specs (for the fio layer's tree names).
pub fn server_specs_snapshot() -> ServerSpecs {
    unsafe { *specs() }
}

#[inline(never)]
fn sock_get() -> i32 {
    unsafe { *core::ptr::addr_of!(MAIN_SOCKET) }
}

#[inline(never)]
fn sock_set(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(MAIN_SOCKET) = v };
}

/// Packet base (session header at 0, SMB payload at 4).
#[inline(never)]
fn base() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(BUF) }.0.as_mut_ptr())
}

#[inline(never)]
fn smb() -> *mut u8 {
    unsafe { base().add(4) }
}

// Little-endian field access on the packet (SMB is LE on the wire).
#[inline]
unsafe fn rd16(p: *const u8, off: usize) -> u16 {
    u16::from_le_bytes([*p.add(off), *p.add(off + 1)])
}

#[inline]
unsafe fn wr16(p: *mut u8, off: usize, v: u16) {
    let b = v.to_le_bytes();
    *p.add(off) = b[0];
    *p.add(off + 1) = b[1];
}

#[inline]
unsafe fn rd32(p: *const u8, off: usize) -> u32 {
    u32::from_le_bytes([*p.add(off), *p.add(off + 1), *p.add(off + 2), *p.add(off + 3)])
}

#[inline]
unsafe fn wr32(p: *mut u8, off: usize, v: u32) {
    let b = v.to_le_bytes();
    *p.add(off) = b[0];
    *p.add(off + 1) = b[1];
    *p.add(off + 2) = b[2];
    *p.add(off + 3) = b[3];
}

#[inline]
unsafe fn rd64(p: *const u8, off: usize) -> u64 {
    let lo = rd32(p, off) as u64;
    let hi = rd32(p, off + 4) as u64;
    lo | (hi << 32)
}

/// `ZERO_PKT_ALIGNED`: zero `size` rounded up to a word at payload 0.
#[inline(never)]
unsafe fn zero_pkt(size: usize) {
    core::ptr::write_bytes(smb(), 0, (size + 3) & !3);
}

/// Fill the fixed SMB header fields used by every request.
#[inline(never)]
unsafe fn fill_hdr(cmd: u8, uid: u16, tid: u16, flags: u8, flags2: u16) {
    let p = smb();
    wr32(p, 0, SMB_MAGIC);
    *p.add(OFF_CMD) = cmd;
    *p.add(OFF_FLAGS) = flags;
    wr16(p, OFF_FLAGS2, flags2);
    wr16(p, OFF_TID, tid);
    wr16(p, OFF_UID, uid);
}

/// Response sanity: magic + (optional) NT status check.
/// Returns the raw NT status word (bytes 5..9 as u32).
#[inline(never)]
unsafe fn rsp_status() -> u32 {
    let p = smb();
    if rd32(p, 0) != SMB_MAGIC {
        return u32::MAX;
    }
    rd32(p, 5)
}

#[inline(never)]
fn nb_set_session(size: usize) {
    let v = (((size & 0xff0000) >> 8) | ((size & 0xff00) << 8) | ((size & 0xff) << 24)) as u32;
    unsafe {
        let b = v.to_le_bytes();
        let p = base();
        *p = b[0];
        *p.add(1) = b[1];
        *p.add(2) = b[2];
        *p.add(3) = b[3];
    }
}

#[inline(never)]
fn nb_session_len() -> i32 {
    let v = unsafe { rd32(base(), 0) };
    (((v << 8) & 0xff0000) | ((v >> 8) & 0xff00) | ((v >> 24) & 0xff)) as i32
}

#[inline(never)]
fn nb_packet_type() -> u8 {
    (unsafe { rd32(base(), 0) } & 0xff) as u8
}

// ---------------------------------------------------------------------
// Transport (OpenTCPSession / SendData / RecvData / poll.c subset).

#[inline(never)]
fn poll_readable(fd: i32, timeout_ms: i32) -> i32 {
    // Single-fd POLLIN poll via lwip_select (poll.c semantics:
    // <0 error, 0 timeout, >0 ready).
    let mut rset = [0u8; 16];
    let mut wset = [0u8; 16];
    let mut eset = [0u8; 16];
    rset[(fd as usize) / 8] |= 1 << ((fd as usize) % 8);
    let mut tv = [timeout_ms / 1000, (timeout_ms % 1000) * 1000];
    let timeout_ptr = if timeout_ms >= 0 { tv.as_mut_ptr() } else { core::ptr::null_mut() };
    let r = unsafe {
        lwip_select(
            fd + 1,
            rset.as_mut_ptr(),
            wset.as_mut_ptr(),
            eset.as_mut_ptr(),
            timeout_ptr,
        )
    };
    if r < 0 {
        -1
    } else if r == 0 {
        0
    } else {
        1
    }
}

#[inline(never)]
fn recv_timeout(fd: i32, buf: *mut u8, size: i32, timeout_ms: i32) -> i32 {
    match poll_readable(fd, timeout_ms) {
        -1 => -1,
        0 => 0,
        _ => {
            let r = unsafe { lwip_recv(fd, buf, size, 0) };
            if r < 0 {
                -2
            } else {
                r
            }
        }
    }
}

#[inline(never)]
fn send_data(fd: i32, mut ptr: *const u8, size: i32) -> i32 {
    let mut remaining = size;
    while remaining > 0 {
        let r = unsafe { lwip_send(fd, ptr, remaining, 0) };
        if r <= 0 {
            return r;
        }
        unsafe { ptr = ptr.add(r as usize) };
        remaining -= r;
    }
    size
}

#[inline(never)]
fn recv_data(fd: i32, mut ptr: *mut u8, size: i32, timeout_ms: i32) -> i32 {
    let mut remaining = size;
    while remaining > 0 {
        let r = recv_timeout(fd, ptr, remaining, timeout_ms);
        if r <= 0 {
            return r;
        }
        unsafe { ptr = ptr.add(r as usize) };
        remaining -= r;
    }
    size
}

/// Send the queued request and receive the reply (upstream
/// `GetSMBServerReply`). `shdrlen` > 0 sends header+payload in two
/// writes; `rhdrlen` > 0 reads only that many payload bytes.
#[inline(never)]
fn get_reply(shdrlen: i32, spayload: *const u8, rhdrlen: i32) -> i32 {
    let fd = sock_get();
    let mut totalpkt = nb_session_len() + 4;
    if shdrlen == 0 {
        if send_data(fd, base() as *const u8, totalpkt) <= 0 {
            return -1;
        }
    } else {
        let size = shdrlen + 4;
        if send_data(fd, base() as *const u8, size) <= 0 {
            return -1;
        }
        if send_data(fd, spayload, totalpkt - size) <= 0 {
            return -1;
        }
    }
    loop {
        if recv_data(fd, base(), 4, 10000) <= 0 {
            return -2;
        }
        if nb_packet_type() == 0 {
            break;
        }
    }
    totalpkt = nb_session_len();
    let size = if rhdrlen == 0 { totalpkt } else { rhdrlen };
    if size < 0 || size as usize > BUF_TOTAL {
        return -2;
    }
    if recv_data(fd, smb(), size, 3000) <= 0 {
        return -2;
    }
    totalpkt
}

// ---------------------------------------------------------------------
// String fields (unicode-aware, as upstream).

#[inline(never)]
unsafe fn ascii_to_utf16(out: *mut u8, inp: *const u8) -> usize {
    let mut len = 0usize;
    loop {
        let c = *inp.add(len);
        *out.add(len * 2) = c;
        *out.add(len * 2 + 1) = 0;
        len += 1;
        if c == 0 {
            break;
        }
    }
    len * 2
}

/// Convert UTF-16LE to ASCII into `out`; bounded by `cap`
/// (upstream `utf16ToAscii` has no output bound — safety deviation).
#[inline(never)]
unsafe fn utf16_to_ascii(out: *mut u8, inp: *const u8, inbytes: i32, cap: usize) -> usize {
    let mut len = 0usize;
    let mut processed = 0usize;
    loop {
        if inbytes != 0 && processed >= inbytes as usize {
            break;
        }
        if len + 1 >= cap {
            break;
        }
        if processed + 2 > BUF_TOTAL {
            break;
        }
        let wchar = inp.add(processed).read() as u16 | ((inp.add(processed + 1).read() as u16) << 8);
        if wchar == 0 {
            break;
        }
        if (0xd800..0xdc00).contains(&wchar) {
            *out.add(len) = b'?';
            processed += 4;
            len += 1;
        } else {
            *out.add(len) = if wchar > 128 { b'?' } else { wchar as u8 };
            processed += 2;
            len += 1;
        }
    }
    if len < cap {
        *out.add(len) = 0;
    }
    len + 1
}

#[inline(never)]
unsafe fn set_string_field(out: *mut u8, inp: *const u8) -> usize {
    if (*specs()).capabilities & CAP_UNICODE != 0 {
        ascii_to_utf16(out, inp)
    } else {
        let mut n = 0usize;
        loop {
            let c = *inp.add(n);
            *out.add(n) = c;
            n += 1;
            if c == 0 {
                break;
            }
        }
        n
    }
}

#[inline(never)]
unsafe fn get_string_field(out: *mut u8, inp: *const u8, inbytes: i32, cap: usize) -> usize {
    if (*specs()).capabilities & CAP_UNICODE != 0 {
        utf16_to_ascii(out, inp, inbytes, cap)
    } else if inbytes != 0 {
        let n = core::cmp::min(inbytes as usize, cap - 1);
        let mut i = 0;
        while i < n {
            *out.add(i) = *inp.add(i);
            i += 1;
        }
        *out.add(i) = 0;
        cstrlen_of(out, cap) + 1
    } else {
        let mut n = 0usize;
        loop {
            let c = *inp.add(n);
            *out.add(n) = c;
            n += 1;
            if c == 0 || n >= cap {
                break;
            }
        }
        if n >= cap {
            *out.add(cap - 1) = 0;
        }
        cstrlen_of(out, cap) + 1
    }
}

#[inline(never)]
unsafe fn cstrlen_of(p: *const u8, cap: usize) -> usize {
    let mut n = 0;
    while n < cap && *p.add(n) != 0 {
        n += 1;
    }
    n
}

// ---------------------------------------------------------------------
// Connection / negotiation / session.

/// `smb_Connect`: resolve + TCP connect (upstream `OpenTCPSession`).
pub fn connect(server_ip: *const u8, port: i32) -> i32 {
    let addr = unsafe { ipaddr_addr(server_ip) };
    disconnect();
    let sck = unsafe { lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP) };
    if sck < 0 {
        return -1;
    }
    sock_set(sck);
    let opt: i32 = 1;
    unsafe {
        lwip_setsockopt(sck, IPPROTO_TCP, TCP_NODELAY, &opt as *const i32 as *const u8, 4);
    }
    let mut sa = [0u8; 16];
    sa[0] = AF_INET as u8;
    let pb = (port as u16).to_be_bytes();
    sa[2] = pb[0];
    sa[3] = pb[1];
    sa[4..8].copy_from_slice(&addr.to_le_bytes());
    if unsafe { lwip_connect(sck, sa.as_ptr(), 16) } < 0 {
        return -1;
    }
    unsafe {
        let sp = specs();
        let mut i = 0;
        while i < 15 && *server_ip.add(i) != 0 {
            (*sp).server_ip[i] = *server_ip.add(i);
            i += 1;
        }
        (*sp).server_ip[i] = 0;
    }
    0
}

/// `smb_Disconnect`: half-close, drain, close.
pub fn disconnect() -> i32 {
    let fd = sock_get();
    if fd != -1 {
        unsafe {
            lwip_shutdown(fd, SHUT_WR);
            let mut dummy: u8 = 0;
            while lwip_recv(fd, &mut dummy, 1, 0) > 0 {}
            lwip_close(fd);
        }
        sock_set(-1);
    }
    0
}

/// `smb_NegotiateProtocol` (up to 3 attempts, as upstream).
pub fn negotiate(capabilities_out: &mut u32) -> i32 {
    const DIALECT_LEN: usize = 10;
    // Request: hdr(32) wc(1) bytecount(2) format(1) name...
    // Size without name = 36; total = 36 + 10 + 1 = 47.
    let mut retry = 0;
    loop {
        unsafe {
            zero_pkt(36);
            let p = smb();
            fill_hdr(0x72, 0, 0, FLAGS_CASELESS, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
            *p.add(OFF_WORDCOUNT) = 0;
            wr16(p, 33, (DIALECT_LEN + 1 + 1) as u16);
            *p.add(35) = 0x02;
            let d = dialect_ptr();
            let mut i = 0;
            while i < DIALECT_LEN {
                *p.add(36 + i) = *d.add(i);
                i += 1;
            }
            *p.add(36 + DIALECT_LEN) = 0;
            nb_set_session(36 + DIALECT_LEN + 1);
        }
        if get_reply(0, core::ptr::null(), 0) <= 0 {
            retry += 1;
            if retry < 3 {
                continue;
            }
            return -1;
        }
        let p = unsafe { smb() };
        let bad = unsafe {
            rd32(p, 0) != SMB_MAGIC
                || rd16(p, 5) != 0
                || *p.add(OFF_WORDCOUNT) != 17
        };
        if bad {
            retry += 1;
            if retry < 3 {
                continue;
            }
            return -1;
        }
        unsafe {
            let caps = rd32(p, 52);
            *capabilities_out = caps
                & (CAP_LARGE_WRITEX | CAP_LARGE_READX | CAP_UNICODE | CAP_LARGE_FILES | CAP_STATUS32);
            let sp = specs();
            (*sp).capabilities = caps;
            let secmode = *p.add(35);
            (*sp).security_mode = if secmode & SEC_USER_LEVEL != 0 { 1 } else { 0 };
            (*sp).password_type = if secmode & SEC_CHALLENGE != 0 { 1 } else { 0 };
            (*sp).max_buffer_size = rd32(p, 40);
            (*sp).max_mpx_count = rd16(p, 36);
            (*sp).session_key = rd32(p, 48);
            let klen = (*p.add(66) as usize).min(8);
            let mut i = 0;
            while i < klen {
                (*sp).encryption_key[i] = *p.add(69 + i);
                i += 1;
            }
            get_string_field(
                (*sp).primary_domain.as_mut_ptr(),
                p.add(69 + *p.add(66) as usize),
                0,
                64,
            );
        }
        return 0;
    }
}

/// `AddPassword` from smb.c; writes the length words through the
/// given pointers (Ansi/Unicode fields in the request).
#[inline(never)]
unsafe fn add_password(
    password: *const u8,
    password_type: i32,
    auth_type: i32,
    ansi_len: *mut u16,
    unicode_len: *mut u16,
    buffer: *mut u8,
) -> usize {
    let mut passwordlen: usize = 0;
    if !password.is_null() && password_type != -1 {
        if (*specs()).password_type == 1 {
            passwordlen = 24;
            let mut hash = [0u8; 16];
            match password_type {
                1 => {
                    // HASHED_PASSWORD: LM hash at 0, NTLM hash at 16.
                    if auth_type == LM_AUTH {
                        let mut i = 0;
                        while i < 16 {
                            hash[i] = *password.add(i);
                            i += 1;
                        }
                        *ansi_len = 24;
                    }
                    if auth_type == NTLM_AUTH {
                        let mut i = 0;
                        while i < 16 {
                            hash[i] = *password.add(16 + i);
                            i += 1;
                        }
                        *unicode_len = 24;
                    }
                }
                _ => {
                    if auth_type == LM_AUTH {
                        crypto::lm_password_hash(password, hash.as_mut_ptr());
                        *ansi_len = 24;
                    } else if auth_type == NTLM_AUTH {
                        crypto::ntlm_password_hash(password, hash.as_mut_ptr());
                        *unicode_len = 24;
                    }
                }
            }
            let chal: [u8; 8] = (*specs()).encryption_key;
            let mut resp = [0u8; 24];
            crypto::lm_response(hash.as_ptr(), chal.as_ptr(), resp.as_mut_ptr());
            let mut i = 0;
            while i < passwordlen {
                *buffer.add(i) = resp[i];
                i += 1;
            }
        } else {
            // Plaintext (upstream caps at 14, empty becomes 1).
            let mut n = cstrlen_of(password, 256);
            if n > 14 {
                n = 14;
            } else if n == 0 {
                n = 1;
            }
            passwordlen = n;
            *ansi_len = n as u16;
            let mut i = 0;
            while i < n {
                *buffer.add(i) = *password.add(i);
                i += 1;
            }
        }
    } else if (*specs()).security_mode == 0 {
        passwordlen = 1;
        *ansi_len = 1;
        *buffer = 0;
    }
    passwordlen
}

/// `smb_SessionSetupAndX`: returns UID or negative errno.
pub fn session_setup(
    user: *const u8,
    password: *const u8,
    password_type: i32,
    capabilities: u32,
) -> i32 {
    let mut auth_type = NTLM_AUTH;
    loop {
        unsafe {
            zero_pkt(61);
            let p = smb();
            fill_hdr(0x73, 0, 0, FLAGS_CASELESS, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
            let use_unicode = (*specs()).capabilities & CAP_UNICODE != 0;
            if use_unicode {
                wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
            }
            *p.add(OFF_WORDCOUNT) = 13;
            *p.add(33) = 0xff;
            wr16(p, 37, 65535);
            let mpx = (*specs()).max_mpx_count;
            wr16(p, 39, if mpx >= 2 { 2 } else { mpx });
            wr16(p, 41, 1);
            wr32(p, 43, (*specs()).session_key);
            wr32(p, 55, capabilities);
            let mut offset = 0usize;
            let mut passwordlen = 0usize;
            if (*specs()).security_mode == 1 {
                passwordlen = add_password(
                    password,
                    password_type,
                    auth_type,
                    p.add(47) as *mut u16,
                    p.add(49) as *mut u16,
                    p.add(61),
                );
                offset += passwordlen;
            }
            if use_unicode && passwordlen & 1 == 0 {
                *p.add(61 + offset) = 0;
                offset += 1;
            }
            offset += set_string_field(p.add(61 + offset), user);
            offset += set_string_field(p.add(61 + offset), (*specs()).primary_domain.as_ptr());
            if use_unicode && offset & 1 != 0 {
                *p.add(61 + offset) = 0;
                offset += 1;
            }
            offset += set_string_field(p.add(61 + offset), native_os_ptr());
            if use_unicode && offset & 1 != 0 {
                *p.add(61 + offset) = 0;
                offset += 1;
            }
            offset += set_string_field(p.add(61 + offset), native_lanman_ptr());
            wr16(p, 59, offset as u16);
            nb_set_session(61 + offset);
        }
        if get_reply(0, core::ptr::null(), 0) <= 0 {
            return -EIO;
        }
        let status = unsafe { rsp_status() };
        if status == u32::MAX {
            return -EIO;
        }
        match status {
            STATUS_SUCCESS => {
                return unsafe { rd16(smb(), OFF_UID) as i32 };
            }
            STATUS_LOGON_FAILURE => {
                if unsafe { (*specs()).security_mode } == 1 && auth_type == NTLM_AUTH {
                    auth_type = LM_AUTH;
                    continue;
                }
                return -EACCES;
            }
            _ => return -EIO,
        }
    }
}

/// `smb_TreeConnectAndX`: returns TID or negative errno.
pub fn tree_connect(uid: i32, share: *const u8, password: *const u8, password_type: i32) -> i32 {
    let mut auth_type = NTLM_AUTH;
    loop {
        unsafe {
            zero_pkt(43);
            let p = smb();
            fill_hdr(
                0x75,
                uid as u16,
                0,
                FLAGS_CASELESS,
                FLAGS2_KNOWS_LONG | FLAGS2_32BIT,
            );
            if (*specs()).capabilities & CAP_UNICODE != 0 {
                wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
            }
            *p.add(OFF_WORDCOUNT) = 4;
            *p.add(33) = 0xff;
            let mut offset = 0usize;
            let passwordlen;
            if (*specs()).security_mode == 0 {
                passwordlen = add_password(
                    password,
                    password_type,
                    auth_type,
                    p.add(39) as *mut u16,
                    p.add(39) as *mut u16,
                    p.add(43),
                );
            } else {
                passwordlen = 1;
                wr16(p, 39, 1);
            }
            offset += passwordlen;
            if (*specs()).capabilities & CAP_UNICODE != 0 && passwordlen & 1 == 0 {
                *p.add(43 + offset) = 0;
                offset += 1;
            }
            offset += set_string_field(p.add(43 + offset), share);
            let mut i = 0;
            while i < 5 {
                *p.add(43 + offset + i) = b'?';
                i += 1;
            }
            *p.add(43 + offset + 5) = 0;
            offset += 6;
            wr16(p, 41, offset as u16);
            nb_set_session(43 + offset);
        }
        if get_reply(0, core::ptr::null(), 0) <= 0 {
            return -EIO;
        }
        let status = unsafe { rsp_status() };
        if status == u32::MAX {
            return -EIO;
        }
        match status {
            STATUS_SUCCESS => {
                return unsafe { rd16(smb(), OFF_TID) as i32 };
            }
            STATUS_LOGON_FAILURE => {
                if unsafe { (*specs()).security_mode } == 1 && auth_type == NTLM_AUTH {
                    auth_type = LM_AUTH;
                    continue;
                }
                return -EACCES;
            }
            _ => return -EIO,
        }
    }
}

/// `smb_NetShareEnum` (RAP over \PIPE\LANMAN).
pub fn net_share_enum(uid: i32, tid: i32, out: *mut ShareEntry, index: i32, max_entries: i32) -> i32 {
    unsafe {
        zero_pkt(63);
        let p = smb();
        fill_hdr(0x25, uid as u16, tid as u16, 0, 0);
        *p.add(OFF_WORDCOUNT) = 14;
        // Trans request at +33.
        wr16(p, 33, 19);
        wr16(p, 35, 19);
        wr16(p, 37, 1024);
        wr16(p, 39, (MAX_SMB_BUF as u32 - 1024) as u16);
        wr16(p, 51, 19);
        wr16(p, 53, 76);
        wr16(p, 57, 95);
        wr16(p, 61, 32);
        let raw: [u8; 32] = [
            b'\\', b'P', b'I', b'P', b'E', b'\\', b'L', b'A', b'N', b'M', b'A', b'N', 0, 0, 0,
            b'W', b'r', b'L', b'e', b'h', 0, b'B', b'1', b'3', b'B', b'W', b'z', 0, 0x01, 0, 0xa0,
            0x1f,
        ];
        let mut i = 0;
        while i < 32 {
            *p.add(63 + i) = raw[i];
            i += 1;
        }
        nb_set_session(63 + 32);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let p = unsafe { smb() };
    let status = unsafe { rsp_status() };
    if status == u32::MAX {
        return -EIO;
    }
    match status {
        STATUS_SUCCESS => {}
        STATUS_ACCESS_DENIED => return -EACCES,
        _ => return -EIO,
    }
    let (param_off, data_off) = unsafe { (rd16(p, 41) as usize, rd16(p, 47) as usize) };
    if param_off + 8 > BUF_TOTAL {
        return -EIO;
    }
    if unsafe { rd16(p, param_off) } != 0 {
        return -EIO;
    }
    let available = unsafe { rd16(p, param_off + 6) as i16 } as i32;
    let mut count: i32 = 0;
    let mut pos = data_off;
    let mut i = 0;
    while i < available {
        // Bounded strlen within the buffer (upstream unbounded).
        let mut slen = 0usize;
        while pos + slen < BUF_TOTAL && unsafe { *p.add(pos + slen) } != 0 {
            slen += 1;
        }
        if pos + slen >= BUF_TOTAL {
            break;
        }
        let padding = match (slen + 1 + 2) % 16 {
            0 => 0,
            r => 16 - r,
        };
        let type_off = pos + slen + 1 + padding - 2;
        if type_off + 2 > BUF_TOTAL {
            break;
        }
        if unsafe { rd16(p, type_off) } == 0 {
            if max_entries > 0 {
                if count < max_entries && i >= index {
                    let entry = unsafe { &mut *out.add(count as usize) };
                    unsafe { copy_cstr_bounded(entry.share_name.as_mut_ptr(), p.add(pos), 256) };
                    let coff = pos + slen + 1 + padding;
                    if coff + 2 <= BUF_TOTAL {
                        let cptr_value = unsafe { rd16(p, coff) } as usize;
                        if data_off + cptr_value < BUF_TOTAL {
                            unsafe {
                                copy_cstr_bounded(
                                    entry.share_comment.as_mut_ptr(),
                                    p.add(data_off + cptr_value),
                                    256,
                                )
                            };
                        }
                    }
                    count += 1;
                }
            } else {
                count += 1;
            }
        }
        pos += slen + 1 + padding + 4;
        if pos >= BUF_TOTAL {
            break;
        }
        i += 1;
    }
    count
}

#[inline(never)]
unsafe fn copy_cstr_bounded(dst: *mut u8, src: *const u8, cap: usize) {
    let mut i = 0;
    while i + 1 < cap {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return;
        }
        i += 1;
    }
    *dst.add(cap - 1) = 0;
}

/// `smb_QueryInformationDisk`.
pub fn query_disk(uid: i32, tid: i32, out: *mut QueryDiskOut) -> i32 {
    unsafe {
        zero_pkt(35);
        let p = smb();
        fill_hdr(0x80, uid as u16, tid as u16, 0, 0);
        *p.add(OFF_WORDCOUNT) = 0;
        nb_set_session(35);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let p = unsafe { smb() };
    let status = unsafe { rsp_status() };
    if status == u32::MAX {
        return -EIO;
    }
    match status {
        STATUS_SUCCESS => {}
        STATUS_ACCESS_DENIED => return -EACCES,
        _ => return -EIO,
    }
    unsafe {
        (*out).total_units = rd16(p, 33) as i32;
        (*out).blocks_per_unit = rd16(p, 35) as i32;
        (*out).block_size = rd16(p, 37) as i32;
        (*out).free_units = rd16(p, 39) as i32;
    }
    0
}

/// `smb_QueryPathInformation` (two TRANS2 queries: basic + standard).
pub fn query_path(uid: i32, tid: i32, info: &mut PathInfo, path: *const u8) -> i32 {
    const QUERY_BASIC: u16 = 0x101;
    const QUERY_STANDARD: u16 = 0x102;
    let mut qtype = QUERY_BASIC;
    loop {
        unsafe {
            zero_pkt(68);
            let p = smb();
            fill_hdr(0x32, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
            if (*specs()).capabilities & CAP_UNICODE != 0 {
                wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
            }
            *p.add(OFF_WORDCOUNT) = 15;
            *p.add(59) = 1;
            wr16(p, 61, 0x05);
            wr16(p, 53, 68);
            wr16(p, 37, 256);
            wr16(p, 39, (MAX_SMB_BUF as u32 - 256) as u16);
            wr16(p, 68, qtype);
            let plen = set_string_field(p.add(68 + 2 + 4), path);
            let total_params = (2 + 4 + plen) as u16;
            wr16(p, 33, total_params);
            wr16(p, 51, total_params);
            wr16(p, 63, 3 + total_params);
            wr16(p, 57, 68 + total_params);
            nb_set_session(68 + total_params as usize);
        }
        if get_reply(0, core::ptr::null(), 0) <= 0 {
            return -EIO;
        }
        let p = unsafe { smb() };
        let status = unsafe { rsp_status() };
        if status == u32::MAX {
            return -EIO;
        }
        match status {
            STATUS_SUCCESS => {}
            STATUS_ACCESS_DENIED => return -EACCES,
            _ => return -EIO,
        }
        let data_off = unsafe { rd16(p, 47) as usize };
        if data_off + 40 > BUF_TOTAL {
            return -EIO;
        }
        if qtype == QUERY_BASIC {
            unsafe {
                info.created = rd64(p, data_off) as i64;
                info.last_access = rd64(p, data_off + 8) as i64;
                info.last_write = rd64(p, data_off + 16) as i64;
                info.change = rd64(p, data_off + 24) as i64;
                info.file_attributes = rd32(p, data_off + 32);
            }
            qtype = QUERY_STANDARD;
            continue;
        } else {
            unsafe {
                info.allocation_size = rd64(p, data_off);
                info.end_of_file = rd64(p, data_off + 8);
                info.link_count = rd32(p, data_off + 16);
                info.delete_pending = *p.add(data_off + 20);
                info.is_directory = *p.add(data_off + 21);
            }
        }
        return 0;
    }
}

#[inline(never)]
fn status_or_err() -> i32 {
    let status = unsafe { rsp_status() };
    if status == u32::MAX {
        return -EIO;
    }
    match status {
        STATUS_SUCCESS => 0,
        STATUS_ACCESS_DENIED => -EACCES,
        _ => -EIO,
    }
}

/// `smb_OpenAndX` (NTCreateAndX when the server advertises NT SMBs).
pub fn open_andx(uid: i32, tid: i32, filename: *const u8, filesize: &mut i64, mode: i32) -> i32 {
    if unsafe { (*specs()).capabilities } & CAP_NT_SMBS != 0 {
        return nt_create_andx(uid, tid, filename, filesize, mode);
    }
    unsafe {
        // OpenAndXRequest_t is 65 bytes; ByteField at 65.
        zero_pkt(65);
        let p = smb();
        fill_hdr(0x2d, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        let unicode = (*specs()).capabilities & CAP_UNICODE != 0;
        if unicode {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(OFF_WORDCOUNT) = 15;
        *p.add(33) = 0xff;
        let write_access = mode & 0x03 == 0x03 || mode & 0x02 != 0;
        // Flags@37, AccessMask@39, SearchAttributes@41,
        // FileAttributes@43, Created[4]@45, CreateOptions@49.
        wr16(p, 39, if write_access { 0x02 } else { 0x00 });
        wr16(p, 43, if write_access { 0x0080 } else { 0x0001 });
        let mut create_opts: u16 = 0;
        if mode & 0x0200 != 0 {
            create_opts |= 0x10;
        }
        if mode & 0x0400 != 0 {
            create_opts |= 0x02;
        } else {
            create_opts |= 0x01;
        }
        wr16(p, 49, create_opts);
        let mut offset = 0usize;
        if unicode {
            *p.add(65 + offset) = 0;
            offset += 1;
        }
        offset += set_string_field(p.add(65 + offset), filename);
        wr16(p, 63, offset as u16);
        nb_set_session(65 + offset + 1);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let e = status_or_err();
    if e < 0 {
        return e;
    }
    let p = unsafe { smb() };
    let fid = unsafe { rd16(p, 37) as i32 };
    let mut info = PathInfo::default();
    if query_path(uid, tid, &mut info, filename) >= 0 {
        *filesize = info.end_of_file as i64;
    } else {
        return -1;
    }
    fid
}

#[inline(never)]
fn nt_create_andx(uid: i32, tid: i32, filename: *const u8, filesize: &mut i64, mode: i32) -> i32 {
    unsafe {
        // NTCreateAndXRequest_t is 83 bytes; ByteField at 83.
        // Layout: NameLength@38, AccessMask@48, FileAttributes@60,
        // ShareAccess@64, CreateDisposition@68, CreateOptions@72,
        // ImpersonationLevel@76, SecurityFlags@80, ByteCount@81.
        zero_pkt(83);
        let p = smb();
        fill_hdr(0xa2, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        let unicode = (*specs()).capabilities & CAP_UNICODE != 0;
        if unicode {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(OFF_WORDCOUNT) = 24;
        *p.add(33) = 0xff;
        let write_access = mode & 0x03 == 0x03 || mode & 0x02 != 0;
        wr32(p, 48, if write_access { 0x2019f } else { 0x20089 });
        wr32(p, 60, if write_access { 0x0080 } else { 0x0001 });
        wr32(p, 64, 0x01);
        let mut disp: u32 = 0;
        if mode & 0x0200 != 0 {
            disp |= 0x02;
        }
        if mode & 0x0400 != 0 {
            disp |= 0x04;
        } else {
            disp |= 0x01;
        }
        if disp == 0x06 {
            disp = 0x05;
        }
        wr32(p, 68, disp);
        wr32(p, 76, 2);
        *p.add(80) = 0x03;
        let mut offset = 0usize;
        if unicode {
            *p.add(83 + offset) = 0;
            offset += 1;
        }
        let nl = set_string_field(p.add(83 + offset), filename);
        wr16(p, 38, nl as u16);
        offset += nl;
        wr16(p, 81, offset as u16);
        nb_set_session(83 + offset + 1);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let e = status_or_err();
    if e < 0 {
        return e;
    }
    let p = unsafe { smb() };
    // NTCreateAndXResponse: FID@38, FileSize@88 (from smb.h layout).
    *filesize = unsafe { rd64(p, 88) as i64 };
    unsafe { rd16(p, 38) as i32 }
}

/// `smb_ReadAndX` (single request; header-only first read).
#[inline(never)]
fn read_andx(uid: i32, tid: i32, fid: i32, fileoffset: i64, readbuf: *mut u8, nbytes: i32) -> i32 {
    // ReadAndXRequest_t size: hdr32 wc1 andx(1+1+2) fid2 offlow4
    // maxcountlow2 mincount2 maxcounthigh2 remaining2 offhigh4
    // bytecount2 = 57.
    const REQ_SIZE: usize = 57;
    unsafe {
        zero_pkt(REQ_SIZE);
        let p = smb();
        wr32(p, 0, SMB_MAGIC);
        wr16(p, OFF_FLAGS2, FLAGS2_32BIT);
        *p.add(OFF_CMD) = 0x2e;
        wr16(p, OFF_UID, uid as u16);
        wr16(p, OFF_TID, tid as u16);
        *p.add(OFF_WORDCOUNT) = 12;
        *p.add(33) = 0xff;
        wr16(p, 37, fid as u16);
        wr32(p, 39, (fileoffset & 0xffff_ffff) as u32);
        wr16(p, 43, nbytes as u16);
        wr16(p, 47, (nbytes >> 16) as u16);
        wr32(p, 51, (fileoffset >> 32) as u32);
        nb_set_session(REQ_SIZE);
    }
    if get_reply(0, core::ptr::null(), 57 + 2) <= 0 {
        return -EIO;
    }
    let p = unsafe { smb() };
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    // Response: Remaining@37, DataCompaction@39, reserved@41,
    // DataLengthLow@43, DataOffset@45, DataLengthHigh@47.
    let data_offset = unsafe { rd16(p, 45) as i32 };
    let padding = data_offset - 59;
    if padding > 0 {
        if padding > (BUF_TOTAL as i32 - 59) {
            return -EIO;
        }
        if recv_data(sock_get(), unsafe { p.add(59) }, padding, 3000) <= 0 {
            return -2;
        }
    }
    let data_len = (((unsafe { rd32(p, 47) }) << 16) | unsafe { rd16(p, 43) } as u32) as i32;
    if data_len < 0 || data_len > nbytes {
        return -EIO;
    }
    if data_len > 0 && recv_data(sock_get(), readbuf, data_len, 3000) <= 0 {
        return -2;
    }
    data_len
}

/// `smb_ReadFile`: chunked reads at CLIENT_MAX_XFER_SIZE.
pub fn read_file(uid: i32, tid: i32, fid: i32, fileoffset: i64, readbuf: *mut u8, nbytes: i32) -> i32 {
    let mut remaining = nbytes;
    let mut ptr = readbuf;
    let mut pos = fileoffset;
    while remaining > 0 {
        let toread = core::cmp::min(remaining, CLIENT_MAX_XFER);
        let result = read_andx(uid, tid, fid, pos, ptr, toread);
        if result <= 0 {
            return result;
        }
        pos += result as i64;
        unsafe { ptr = ptr.add(result as usize) };
        remaining -= result;
    }
    nbytes
}

/// `smb_WriteAndX` (single request with 1 pad byte).
#[inline(never)]
fn write_andx(uid: i32, tid: i32, fid: i32, fileoffset: i64, writebuf: *const u8, nbytes: i32) -> i32 {
    // WriteAndXRequest_t size 63 (see smb.h); padding 1.
    const REQ_SIZE: usize = 63;
    const PADDING: usize = 1;
    unsafe {
        zero_pkt(REQ_SIZE + PADDING);
        let p = smb();
        wr32(p, 0, SMB_MAGIC);
        wr16(p, OFF_FLAGS2, FLAGS2_32BIT);
        *p.add(OFF_CMD) = 0x2f;
        wr16(p, OFF_UID, uid as u16);
        wr16(p, OFF_TID, tid as u16);
        *p.add(OFF_WORDCOUNT) = 14;
        *p.add(33) = 0xff;
        wr16(p, 37, fid as u16);
        wr32(p, 39, (fileoffset & 0xffff_ffff) as u32);
        wr16(p, 47, 0x0001);
        wr16(p, 49, nbytes as u16);
        wr16(p, 51, (nbytes >> 16) as u16);
        wr16(p, 53, nbytes as u16);
        wr16(p, 55, (REQ_SIZE + PADDING) as u16);
        wr32(p, 57, (fileoffset >> 32) as u32);
        wr16(p, 61, (nbytes as u16).wrapping_add(PADDING as u16));
        nb_set_session(REQ_SIZE + PADDING + nbytes as usize);
    }
    if get_reply((REQ_SIZE + PADDING) as i32, writebuf, 0) <= 0 {
        return -EIO;
    }
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    nbytes
}

/// `smb_WriteFile`: chunked writes.
pub fn write_file(uid: i32, tid: i32, fid: i32, fileoffset: i64, writebuf: *const u8, nbytes: i32) -> i32 {
    let mut remaining = nbytes;
    let mut ptr = writebuf;
    let mut pos = fileoffset;
    while remaining > 0 {
        let towrite = core::cmp::min(remaining, CLIENT_MAX_XFER);
        let result = write_andx(uid, tid, fid, pos, ptr, towrite);
        if result <= 0 {
            return result;
        }
        pos += result as i64;
        unsafe { ptr = ptr.add(result as usize) };
        remaining -= result;
    }
    nbytes
}

/// `smb_Close`.
pub fn close_file(uid: i32, tid: i32, fid: i32) -> i32 {
    unsafe {
        // CloseRequest_t is 41 bytes (FID@33, LastWrite@35, ByteCount@39).
        zero_pkt(41);
        let p = smb();
        fill_hdr(0x04, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        *p.add(OFF_WORDCOUNT) = 3;
        wr16(p, 33, fid as u16);
        nb_set_session(41);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    0
}

/// `smb_Delete`.
pub fn delete(uid: i32, tid: i32, path: *const u8) -> i32 {
    unsafe {
        zero_pkt(38);
        let p = smb();
        fill_hdr(0x06, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        if (*specs()).capabilities & CAP_UNICODE != 0 {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(OFF_WORDCOUNT) = 1;
        *p.add(37) = 0x04;
        let plen = set_string_field(p.add(38), path);
        wr16(p, 35, (plen + 1) as u16);
        nb_set_session(38 + plen);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    0
}

/// `smb_ManageDirectory` (create/delete directory by cmd byte).
pub fn manage_directory(uid: i32, tid: i32, path: *const u8, cmd: i32) -> i32 {
    unsafe {
        zero_pkt(36);
        let p = smb();
        fill_hdr(cmd as u8, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        if (*specs()).capabilities & CAP_UNICODE != 0 {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(35) = 0x04;
        let plen = set_string_field(p.add(36), path);
        wr16(p, 33, (plen + 1) as u16);
        nb_set_session(36 + plen);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    status_or_err()
}

/// `smb_Rename`.
pub fn rename(uid: i32, tid: i32, old_path: *const u8, new_path: *const u8) -> i32 {
    unsafe {
        zero_pkt(37);
        let p = smb();
        fill_hdr(0x07, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        let unicode = (*specs()).capabilities & CAP_UNICODE != 0;
        if unicode {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(OFF_WORDCOUNT) = 1;
        let mut offset = 0usize;
        *p.add(37 + offset) = 0x04;
        offset += 1;
        offset += set_string_field(p.add(37 + offset), old_path);
        *p.add(37 + offset) = 0x04;
        offset += 1;
        if unicode {
            *p.add(37 + offset) = 0;
            offset += 1;
        }
        offset += set_string_field(p.add(37 + offset), new_path);
        wr16(p, 35, offset as u16);
        nb_set_session(37 + offset);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    status_or_err()
}

/// `smb_FindFirstNext2` (TRANS2_FIND_FIRST2 / FIND_NEXT2).
pub fn find_first_next2(uid: i32, tid: i32, path: Option<*const u8>, cmd: i32, info: &mut SearchInfo) -> i32 {
    const SUB_FIRST: u8 = 0x01;
    const SUB_NEXT: u8 = 0x02;
    // FindFirstNext2Request_t: hdr32 wc1 trans(28) subcmd2 bytecount2
    // bytefield@65; size 65. ParamOffset = (65+3)&~3 = 68.
    unsafe {
        zero_pkt(68);
        let p = smb();
        fill_hdr(0x32, uid as u16, tid as u16, FLAGS_CANONICAL, FLAGS2_KNOWS_LONG | FLAGS2_32BIT);
        let unicode = (*specs()).capabilities & CAP_UNICODE != 0;
        if unicode {
            wr16(p, OFF_FLAGS2, rd16(p, OFF_FLAGS2) | FLAGS2_UNICODE);
        }
        *p.add(OFF_WORDCOUNT) = 15;
        *p.add(59) = 1;
        *p.add(61) = cmd as u8;
        wr16(p, 53, 68);
        wr16(p, 37, 256);
        wr16(p, 39, (MAX_SMB_BUF as u32 - 256) as u16);
        let total_params;
        if cmd == SUB_FIRST as i32 {
            // FindFirst2RequestParam_t at 68: SearchAttributes(2)
            // SearchCount(2) Flags(2) LevelOfInterest(2) StorageType(4)
            // = 12 bytes, then pattern.
            wr16(p, 68, ATTR_READONLY | ATTR_HIDDEN | ATTR_SYSTEM | ATTR_DIRECTORY | ATTR_ARCHIVE);
            wr16(p, 70, 1);
            wr16(p, 72, 0x02 | 0x04);
            wr16(p, 74, 0x104);
            wr32(p, 76, 0);
            let spath = path.unwrap_or(b"\0".as_ptr());
            let plen = set_string_field(p.add(80), spath);
            total_params = 12 + plen;
        } else {
            // FindNext2RequestParam_t: SearchID(2) SearchCount(2)
            // LevelOfInterest(2) ResumeKey(4) Flags(2) = 12 bytes.
            wr16(p, 68, info.sid as u16);
            wr16(p, 70, 1);
            wr16(p, 72, 0x104);
            wr32(p, 74, 0);
            wr16(p, 78, 0x02 | 0x04 | 0x08);
            let plen = set_string_field(p.add(80), b"\0".as_ptr());
            total_params = 12 + plen;
        }
        wr16(p, 33, total_params as u16);
        wr16(p, 51, total_params as u16);
        wr16(p, 63, (3 + total_params) as u16);
        nb_set_session(68 + total_params);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let e = status_or_err();
    if e < 0 {
        return e;
    }
    let p = unsafe { smb() };
    let param_off = unsafe { rd16(p, 41) as usize };
    let data_off = unsafe { rd16(p, 47) as usize };
    let resp_param_off = if cmd == SUB_FIRST as i32 {
        if param_off + 10 > BUF_TOTAL {
            return -EIO;
        }
        unsafe { info.sid = rd16(p, param_off) as i32 };
        param_off
    } else {
        param_off - 2
    };
    if resp_param_off + 10 > BUF_TOTAL || data_off + 94 > BUF_TOTAL {
        return -EIO;
    }
    unsafe {
        info.eos = rd16(p, resp_param_off + 4) as i32;
        let search_count = rd16(p, resp_param_off + 2);
        if search_count == 0 {
            return -EINVAL;
        }
        info.file_info.created = rd64(p, data_off + 8) as i64;
        info.file_info.last_access = rd64(p, data_off + 16) as i64;
        info.file_info.last_write = rd64(p, data_off + 24) as i64;
        info.file_info.change = rd64(p, data_off + 32) as i64;
        info.file_info.end_of_file = rd64(p, data_off + 40);
        info.file_info.allocation_size = rd64(p, data_off + 48);
        info.file_info.file_attributes = rd32(p, data_off + 56);
        if info.file_info.file_attributes & 0x10 != 0 {
            info.file_info.is_directory = 1;
        }
        let name_len = rd32(p, data_off + 60) as i32;
        get_string_field(
            info.file_name.as_mut_ptr(),
            p.add(data_off + 94),
            name_len,
            256,
        );
    }
    0
}

/// `smb_TreeDisconnect`.
pub fn tree_disconnect(uid: i32, tid: i32) -> i32 {
    unsafe {
        zero_pkt(35);
        let p = smb();
        fill_hdr(0x71, uid as u16, tid as u16, 0, 0);
        *p.add(OFF_WORDCOUNT) = 0;
        nb_set_session(35);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    0
}

/// `smb_LogOffAndX`.
pub fn logoff_andx(uid: i32) -> i32 {
    unsafe {
        zero_pkt(39);
        let p = smb();
        fill_hdr(0x74, uid as u16, 0, 0, 0);
        *p.add(OFF_WORDCOUNT) = 2;
        *p.add(33) = 0xff;
        nb_set_session(39);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    0
}

/// `smb_Echo`.
pub fn echo(data: *const u8, len: i32) -> i32 {
    unsafe {
        zero_pkt(37);
        let p = smb();
        fill_hdr(0x2b, 0, 0, 0, 0);
        *p.add(OFF_WORDCOUNT) = 1;
        wr16(p, 33, 1);
        let mut i = 0;
        while i < len as usize && i < 4096 {
            *p.add(37 + i) = *data.add(i);
            i += 1;
        }
        wr16(p, 35, len as u16);
        nb_set_session(37 + len as usize);
    }
    if get_reply(0, core::ptr::null(), 0) <= 0 {
        return -EIO;
    }
    let p = unsafe { smb() };
    if unsafe { rsp_status() } != STATUS_SUCCESS {
        return -EIO;
    }
    let mut i = 0;
    while i < len as usize {
        if unsafe { *p.add(37 + i) } != unsafe { *data.add(i) } {
            return -EIO;
        }
        i += 1;
    }
    0
}
