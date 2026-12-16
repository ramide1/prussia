//! TCP/IP client for the EE: BSD sockets over SIF RPC to the
//! ps2ips IOP module (ps2sdk `ee/rpc/tcpips` client, AFL 2.0),
//! plus a minimal netman client for MAC/link queries.
//!
//! The IP stack itself lives on the IOP (`ps2ips.irx`, loaded by
//! the application together with `ps2dev9.irx`, `netman.irx` and
//! `smap-ps2ip.irx` — see `net_sample`). This crate is the EE
//! side: [`init`] binds the ps2ips RPC server, configuration goes
//! through [`set_config`]/[`get_config`], and sockets are owned
//! by [`TcpStream`]/[`UdpSocket`] with `read`/`write` delegating
//! to `recv`/`send` RPCs. Payloads are DMA'd between EE buffers
//! and the IOP by the RPC layer, so buffers must stay alive for
//! the call (the synchronous `Client::call` guarantees that) and
//! are cache-synced around transfers.
//!
//! All operations are serialized behind one lock semaphore and
//! share static packet buffers, exactly like ps2sdk's `ps2ipc`:
//! one in-flight RPC at a time, from any thread.

#![no_std]
#![deny(missing_docs)]

use core::fmt;
use core::ptr;
use prussia_kernel::sema::{Sema, SemaConfig};
use prussia_sif::rpc::Client;
use prussia_sif::SifError;

/// NETMAN IOP client (MAC address, link status, ioctls).
pub mod netman;
/// C ABI netdb (`gethostbyname`/`getaddrinfo` family) over the
/// stub resolver, for libc-style consumers.
pub mod netdb;
/// PS2 `netcnf` config-file reader (plain format) + stack apply.
pub mod netcnf;

/// Network error: the IOP's negative errno-style result, or a
/// transport failure (-1) when the RPC itself failed.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct NetError(pub i32);

impl fmt::Debug for NetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "NetError({})", self.0)
    }
}

impl fmt::Display for NetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "network error {}", self.0)
    }
}

/// Result of a network operation.
pub type Result<T> = core::result::Result<T, NetError>;

fn map_err<T>(r: core::result::Result<T, SifError>) -> Result<T> {
    r.map_err(|e| NetError(e.0))
}

/// `AF_INET` address family.
pub const AF_INET: i32 = 2;
/// `SOCK_STREAM` socket type (TCP).
pub const SOCK_STREAM: i32 = 1;
/// `SOCK_DGRAM` socket type (UDP).
pub const SOCK_DGRAM: i32 = 2;
/// `IPPROTO_TCP`.
pub const IPPROTO_TCP: i32 = 6;
/// `IPPROTO_UDP`.
pub const IPPROTO_UDP: i32 = 17;

/// ps2ips RPC service id (`PS2IP_IRX` in `ps2ip_rpc.h`).
pub const PS2IP_IRX: i32 = 0x0b01_25_f2;

const RPC_ACCEPT: i32 = 1;
const RPC_BIND: i32 = 2;
const RPC_DISCONNECT: i32 = 3;
const RPC_CONNECT: i32 = 4;
const RPC_LISTEN: i32 = 5;
const RPC_RECV: i32 = 6;
const RPC_RECVFROM: i32 = 7;
const RPC_SEND: i32 = 8;
const RPC_SENDTO: i32 = 9;
const RPC_SOCKET: i32 = 10;
const RPC_SETCONFIG: i32 = 11;
const RPC_GETCONFIG: i32 = 12;
const RPC_GETHOSTBYNAME: i32 = 19;
const RPC_DNS_SETSERVER: i32 = 20;
const RPC_DNS_GETSERVER: i32 = 21;

/// An IPv4 address in network byte order (display order).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Ipv4Addr(pub [u8; 4]);

impl Ipv4Addr {
    /// The 0.0.0.0 address.
    pub const ANY: Self = Self([0, 0, 0, 0]);
    /// The 255.255.255.255 broadcast address.
    pub const BROADCAST: Self = Self([255, 255, 255, 255]);

    /// Parse `"a.b.c.d"` decimal dotted notation.
    pub fn parse(s: &str) -> Option<Self> {
        let mut out = [0u8; 4];
        let mut idx = 0usize;
        let mut val: u32 = 0;
        let mut digits = 0u32;
        for &b in s.as_bytes() {
            if b == b'.' {
                if digits == 0 || idx >= 3 {
                    return None;
                }
                out[idx] = val as u8;
                idx += 1;
                val = 0;
                digits = 0;
            } else if b.is_ascii_digit() {
                val = val * 10 + (b - b'0') as u32;
                if val > 255 {
                    return None;
                }
                digits += 1;
                if digits > 3 {
                    return None;
                }
            } else {
                return None;
            }
        }
        if idx != 3 || digits == 0 {
            return None;
        }
        out[3] = val as u8;
        Some(Self(out))
    }

    /// Host-order 32-bit value (first octet most significant).
    pub fn to_host_bits(self) -> u32 {
        ((self.0[0] as u32) << 24)
            | ((self.0[1] as u32) << 16)
            | ((self.0[2] as u32) << 8)
            | (self.0[3] as u32)
    }
}

impl fmt::Display for Ipv4Addr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}.{}.{}.{}",
            self.0[0], self.0[1], self.0[2], self.0[3]
        )
    }
}

/// `struct sockaddr_in` on the wire (16 bytes, lwIP layout).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SockAddrIn {
    /// `sin_len` (16 for IPv4; lwIP/BSD style leading length byte).
    pub sin_len: u8,
    /// `sin_family` (AF_INET = 2).
    pub sin_family: u8,
    /// `sin_port` in network byte order (stored big-endian).
    pub sin_port: u16,
    /// `sin_addr` in network byte order.
    pub sin_addr: Ipv4Addr,
    /// `sin_zero` padding.
    pub sin_zero: [u8; 8],
}

impl SockAddrIn {
    /// Build an IPv4 socket address (port given in host order).
    pub fn new(ip: Ipv4Addr, port: u16) -> Self {
        Self {
            sin_len: 16,
            sin_family: AF_INET as u8,
            sin_port: port.to_be(),
            sin_addr: ip,
            sin_zero: [0; 8],
        }
    }

    /// Peer IPv4 address.
    pub fn ip(&self) -> Ipv4Addr {
        self.sin_addr
    }

    /// Peer port in host order.
    pub fn port(&self) -> u16 {
        u16::from_be(self.sin_port)
    }
}

/// Interface configuration (`t_ip_info` in `tcpip.h`).
#[derive(Clone, Copy, Debug)]
pub struct IpInfo {
    /// Interface name (`"sm0"` for SMAP).
    pub interface: [u8; 4],
    /// IPv4 address.
    pub ip: Ipv4Addr,
    /// Subnet mask.
    pub netmask: Ipv4Addr,
    /// Default gateway.
    pub gateway: Ipv4Addr,
    /// DHCP enabled (1) or static configuration (0).
    pub dhcp_enabled: u32,
    /// DHCP state/code reported by the stack.
    pub dhcp_status: u32,
    /// Interface hardware (MAC) address bytes.
    pub hw_addr: [u8; 8],
}

#[repr(C)]
struct IpInfoWire {
    interface: [u8; 4],
    ip: [u8; 4],
    netmask: [u8; 4],
    gateway: [u8; 4],
    dhcp_enabled: u32,
    dhcp_status: u32,
    hw_addr: [u8; 8],
}

impl IpInfo {
    fn to_wire(&self) -> IpInfoWire {
        IpInfoWire {
            interface: self.interface,
            ip: self.ip.0,
            netmask: self.netmask.0,
            gateway: self.gateway.0,
            dhcp_enabled: self.dhcp_enabled,
            dhcp_status: self.dhcp_status,
            hw_addr: self.hw_addr,
        }
    }

    fn from_wire(w: &IpInfoWire) -> Self {
        Self {
            interface: w.interface,
            ip: Ipv4Addr(w.ip),
            netmask: Ipv4Addr(w.netmask),
            gateway: Ipv4Addr(w.gateway),
            dhcp_enabled: w.dhcp_enabled,
            dhcp_status: w.dhcp_status,
            hw_addr: w.hw_addr,
        }
    }

    /// Static-configuration constructor for the SMAP interface.
    pub fn static_sm0(ip: Ipv4Addr, netmask: Ipv4Addr, gateway: Ipv4Addr) -> Self {
        Self {
            interface: *b"sm0\0",
            ip,
            netmask,
            gateway,
            dhcp_enabled: 0,
            dhcp_status: 0,
            hw_addr: [0; 8],
        }
    }
}

#[repr(C)]
struct SocketPkt {
    domain: i32,
    type_: i32,
    protocol: i32,
}

#[repr(C)]
struct CmdPkt {
    socket: i32,
    sockaddr: [u8; 16],
    len: i32,
}

#[repr(C)]
struct RetPkt {
    retval: i32,
    sockaddr: [u8; 16],
}

#[repr(C)]
struct ListenPkt {
    s: i32,
    backlog: i32,
}

#[repr(C)]
struct SendPkt {
    socket: i32,
    length: i32,
    flags: i32,
    ee_addr: *mut u8,
    sockaddr: [u8; 16],
    malign: i32,
    malign_buff: [u8; 64],
}

#[repr(C)]
struct SRecvPkt {
    socket: i32,
    length: i32,
    flags: i32,
    ee_addr: *mut u8,
    intr_data: *mut u8,
}

#[repr(C)]
struct RRecvPkt {
    ret: i32,
    sockaddr: [u8; 16],
}

/// `rests_pkt`: head/tail fragments the IOP could not DMA into the
/// caller's (misaligned) receive buffer, delivered via the RPC
/// end callback into this static area.
#[repr(C, align(64))]
struct IntrData {
    ssize: i32,
    esize: i32,
    sbuf: *mut u8,
    ebuf: *mut u8,
    sbuffer: [u8; 64],
    ebuffer: [u8; 64],
}

static mut CLIENT: Option<Client> = None;
static mut LOCK: Option<Sema> = None;
static mut SOCKET_PKT: SocketPkt = SocketPkt {
    domain: 0,
    type_: 0,
    protocol: 0,
};
static mut CMD_PKT: CmdPkt = CmdPkt {
    socket: 0,
    sockaddr: [0; 16],
    len: 0,
};
static mut RET_PKT: RetPkt = RetPkt {
    retval: 0,
    sockaddr: [0; 16],
};
static mut LISTEN_PKT: ListenPkt = ListenPkt { s: 0, backlog: 0 };
static mut SEND_PKT: SendPkt = SendPkt {
    socket: 0,
    length: 0,
    flags: 0,
    ee_addr: ptr::null_mut(),
    sockaddr: [0; 16],
    malign: 0,
    malign_buff: [0; 64],
};
static mut SRECV_PKT: SRecvPkt = SRecvPkt {
    socket: 0,
    length: 0,
    flags: 0,
    ee_addr: ptr::null_mut(),
    intr_data: ptr::null_mut(),
};
static mut RRECV_PKT: RRecvPkt = RRecvPkt {
    ret: 0,
    sockaddr: [0; 16],
};
/// `gethostbyname` hostname request buffer (256 bytes).
#[repr(C)]
struct HostnamePkt {
    name: [u8; 256],
}

/// `gethostbyname_res_pkt` (`ps2ip_rpc.h`, PS2IP_DNS builds).
#[repr(C)]
struct HostByNameRes {
    result: i32,
    addrtype: i16,
    length: i16,
    addr: [u8; 4],
}

/// `dns_setserver_pkt` (`ps2ip_rpc.h`).
#[repr(C)]
struct DnsSetPkt {
    server: [u8; 4],
    numdns: u8,
    pad: [u8; 3],
}

static mut HOSTNAME_PKT: HostnamePkt = HostnamePkt { name: [0; 256] };
static mut HOSTBYNAME_RES: HostByNameRes = HostByNameRes {
    result: 0,
    addrtype: 0,
    length: 0,
    addr: [0; 4],
};
static mut DNS_SET_PKT: DnsSetPkt = DnsSetPkt {
    server: [0; 4],
    numdns: 0,
    pad: [0; 3],
};
static mut DNS_GET_PKT: [u8; 4] = [0; 4];
static mut DNS_RES: [u8; 4] = [0; 4];

static mut RESULT: i32 = 0;
static mut IP_INFO: Option<IpInfoWire> = None;
static mut NETIF_NAME: [u8; 8] = [0; 8];
static mut INTR_DATA: IntrData = IntrData {
    ssize: 0,
    esize: 0,
    sbuf: ptr::null_mut(),
    ebuf: ptr::null_mut(),
    sbuffer: [0; 64],
    ebuffer: [0; 64],
};

fn uncached(p: *mut u8) -> *mut u8 {
    (p as usize | 0x2000_0000) as *mut u8
}

fn sockaddr_bytes(addr: &SockAddrIn) -> [u8; 16] {
    let mut out = [0u8; 16];
    out[0] = addr.sin_len;
    out[1] = addr.sin_family;
    out[2..4].copy_from_slice(&addr.sin_port.to_be_bytes());
    out[4..8].copy_from_slice(&addr.sin_addr.0);
    out
}

fn sockaddr_from_bytes(bytes: &[u8; 16]) -> SockAddrIn {
    SockAddrIn {
        sin_len: bytes[0],
        sin_family: bytes[1],
        sin_port: u16::from_be_bytes([bytes[2], bytes[3]]),
        sin_addr: Ipv4Addr([bytes[4], bytes[5], bytes[6], bytes[7]]),
        sin_zero: [bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]],
    }
}

struct Guard;
impl Drop for Guard {
    fn drop(&mut self) {
        let lock = unsafe { &*ptr::addr_of!(LOCK) };
        if let Some(sema) = lock.as_ref() {
            let _ = sema.signal();
        }
    }
}

fn with_client<R>(f: impl FnOnce(&mut Client) -> Result<R>) -> Result<R> {
    let lock = unsafe { &*ptr::addr_of!(LOCK) };
    let sema = lock.as_ref().ok_or(NetError(-1))?;
    let _ = sema.wait().map_err(|e| NetError(e.0))?;
    let _guard = Guard;
    let client = unsafe { (*ptr::addr_of_mut!(CLIENT)).as_mut().ok_or(NetError(-1))? };
    f(client)
}

fn check_result(v: i32) -> Result<i32> {
    if v < 0 {
        Err(NetError(v))
    } else {
        Ok(v)
    }
}

/// Bind the ps2ips RPC server and create the call lock
/// (`ps2ip_init`). Retries while the server is not yet bound.
pub fn init() -> Result<()> {
    let already = unsafe { (*ptr::addr_of!(CLIENT)).is_some() };
    if already {
        return Ok(());
    }
    prussia_sif::rpc::init().map_err(|e| NetError(e.0))?;
    let mut client = None;
    for _ in 0..2000 {
        match Client::bind(PS2IP_IRX) {
            Ok(c) if c.server_bound() => {
                client = Some(c);
                break;
            }
            _ => {
                let mut spin = 0u32;
                while spin < 100_000 {
                    spin += 1;
                    core::hint::spin_loop();
                }
            }
        }
    }
    let client = client.ok_or(NetError(-1))?;
    let sema = Sema::create(SemaConfig::new(1, 1)).map_err(|e| NetError(e.0))?;
    unsafe {
        *ptr::addr_of_mut!(CLIENT) = Some(client);
        *ptr::addr_of_mut!(LOCK) = Some(sema);
    }
    Ok(())
}

/// Drop the RPC client and lock (`ps2ip_deinit`).
pub fn deinit() {
    unsafe {
        *ptr::addr_of_mut!(CLIENT) = None;
        *ptr::addr_of_mut!(LOCK) = None;
    }
}

/// `socket(domain, type, protocol)` on the IOP stack.
pub fn socket(domain: i32, type_: i32, protocol: i32) -> Result<i32> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(SOCKET_PKT) };
        pkt.domain = domain;
        pkt.type_ = type_;
        pkt.protocol = protocol;
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const SocketPkt as *const u8, core::mem::size_of::<SocketPkt>())
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_SOCKET, send, recv))?;
        check_result(*result)
    })
}

/// `bind(fd, addr)` on the IOP stack.
pub fn bind(fd: i32, addr: &SockAddrIn) -> Result<()> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(CMD_PKT) };
        pkt.socket = fd;
        pkt.sockaddr = sockaddr_bytes(addr);
        pkt.len = 16;
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const CmdPkt as *const u8, core::mem::size_of::<CmdPkt>())
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_BIND, send, recv))?;
        check_result(*result)?;
        Ok(())
    })
}

/// `listen(fd, backlog)` on the IOP stack.
pub fn listen(fd: i32, backlog: i32) -> Result<()> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(LISTEN_PKT) };
        pkt.s = fd;
        pkt.backlog = backlog;
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const ListenPkt as *const u8, core::mem::size_of::<ListenPkt>())
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_LISTEN, send, recv))?;
        check_result(*result)?;
        Ok(())
    })
}

/// `accept(fd)` on the IOP stack; address length is fixed at
/// `sizeof(sockaddr_in)` like the ps2sdk client.
pub fn accept(fd: i32) -> Result<(i32, SockAddrIn)> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(CMD_PKT) };
        pkt.socket = fd;
        let send = unsafe {
            core::slice::from_raw_parts(ptr::addr_of_mut!(CMD_PKT.socket) as *const u8, 4)
        };
        let ret = unsafe { &mut *ptr::addr_of_mut!(RET_PKT) };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(ret as *mut RetPkt as *mut u8, core::mem::size_of::<RetPkt>())
        };
        map_err(client.call(RPC_ACCEPT, send, recv))?;
        let fd = check_result(ret.retval)?;
        Ok((fd, sockaddr_from_bytes(&ret.sockaddr)))
    })
}

/// `connect(fd, addr)` on the IOP stack.
pub fn connect(fd: i32, addr: &SockAddrIn) -> Result<()> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(CMD_PKT) };
        pkt.socket = fd;
        pkt.sockaddr = sockaddr_bytes(addr);
        pkt.len = 16;
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const CmdPkt as *const u8, core::mem::size_of::<CmdPkt>())
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_CONNECT, send, recv))?;
        check_result(*result)?;
        Ok(())
    })
}

/// `close(fd)` on the IOP stack (`ps2ipc_disconnect`).
pub fn close(fd: i32) -> Result<()> {
    with_client(|client| {
        let slot = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        *slot = fd;
        let send = unsafe { core::slice::from_raw_parts(slot as *const i32 as *const u8, 4) };
        let recv = unsafe { core::slice::from_raw_parts_mut(slot as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_DISCONNECT, send, recv))?;
        check_result(*slot)?;
        Ok(())
    })
}

fn send_common(
    client: &mut Client,
    fd: i32,
    buf: &[u8],
    flags: i32,
    to: Option<&SockAddrIn>,
    rpc: i32,
) -> Result<i32> {
    let pkt = unsafe { &mut *ptr::addr_of_mut!(SEND_PKT) };
    pkt.socket = fd;
    pkt.length = buf.len() as i32;
    pkt.flags = flags;
    pkt.ee_addr = buf.as_ptr() as *mut u8;
    if let Some(addr) = to {
        pkt.sockaddr = sockaddr_bytes(addr);
    }
    let addr = buf.as_ptr() as usize;
    let miss = if addr & 0x3f != 0 {
        core::cmp::min(64 - (addr & 0x3f), buf.len())
    } else {
        0
    };
    pkt.malign = miss as i32;
    if miss > 0 {
        let src = uncached(buf.as_ptr() as *mut u8);
        unsafe {
            ptr::copy_nonoverlapping(src, pkt.malign_buff.as_mut_ptr(), miss);
        }
    }
    prussia_kernel::sync_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
    let send = unsafe {
        core::slice::from_raw_parts(pkt as *const SendPkt as *const u8, core::mem::size_of::<SendPkt>())
    };
    let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
    let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
    map_err(client.call(rpc, send, recv))?;
    check_result(*result)
}

/// `send(fd, buf, flags)` on the IOP stack.
pub fn send(fd: i32, buf: &[u8], flags: i32) -> Result<usize> {
    with_client(|client| {
        let n = send_common(client, fd, buf, flags, None, RPC_SEND)?;
        Ok(n as usize)
    })
}

/// `sendto(fd, buf, flags, addr)` on the IOP stack.
pub fn send_to(
    fd: i32,
    buf: &[u8],
    flags: i32,
    addr: &SockAddrIn,
) -> Result<usize> {
    with_client(|client| {
        let n = send_common(client, fd, buf, flags, Some(addr), RPC_SENDTO)?;
        Ok(n as usize)
    })
}

fn recv_intr(_: &mut prussia_kernel::InInterrupt, data: *mut core::ffi::c_void) {
    let rests = data as *mut IntrData;
    let base = uncached(rests as *mut u8);
    let ssize = unsafe { ptr::read_volatile(base as *const i32) };
    let esize = unsafe { ptr::read_volatile(base.add(4) as *const i32) };
    if ssize > 0 {
        let sbuf = unsafe { ptr::read_volatile(base.add(8) as *const *mut u8) };
        let src = unsafe { base.add(16) };
        let n = core::cmp::min(ssize as usize, 64);
        unsafe { ptr::copy_nonoverlapping(src, sbuf, n) };
    }
    if esize > 0 {
        let ebuf = unsafe { ptr::read_volatile(base.add(12) as *const *mut u8) };
        let src = unsafe { base.add(16 + 64) };
        let n = core::cmp::min(esize as usize, 64);
        unsafe { ptr::copy_nonoverlapping(src, ebuf, n) };
    }
}

fn recv_common(
    client: &mut Client,
    fd: i32,
    buf: &mut [u8],
    flags: i32,
    rpc: i32,
) -> Result<(i32, [u8; 16])> {
    let pkt = unsafe { &mut *ptr::addr_of_mut!(SRECV_PKT) };
    pkt.socket = fd;
    pkt.length = buf.len() as i32;
    pkt.flags = flags;
    pkt.ee_addr = buf.as_mut_ptr();
    pkt.intr_data = unsafe { ptr::addr_of_mut!(INTR_DATA) as *mut u8 };
    // Clear the fragment counters (uncached: the IOP DMAs the
    // rests area back through this pointer).
    unsafe {
        let base = uncached(pkt.intr_data);
        ptr::write_volatile(base as *mut i32, 0);
        ptr::write_volatile(base.add(4) as *mut i32, 0);
    }
    prussia_kernel::sync_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
    let send = unsafe {
        core::slice::from_raw_parts(pkt as *const SRecvPkt as *const u8, core::mem::size_of::<SRecvPkt>())
    };
    let ret = unsafe { &mut *ptr::addr_of_mut!(RRECV_PKT) };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(ret as *mut RRecvPkt as *mut u8, core::mem::size_of::<RRecvPkt>())
    };
    let intr = unsafe { ptr::addr_of_mut!(INTR_DATA) as *mut core::ffi::c_void };
    map_err(client.call_with_end(rpc, send, recv, recv_intr, intr))?;
    // The IOP DMA'd payload bytes into buf bypassing the cache.
    prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
    let n = check_result(ret.ret)?;
    Ok((n, ret.sockaddr))
}

/// `recv(fd, buf, flags)` on the IOP stack.
pub fn recv(fd: i32, buf: &mut [u8], flags: i32) -> Result<usize> {
    with_client(|client| {
        let (n, _) = recv_common(client, fd, buf, flags, RPC_RECV)?;
        Ok(n as usize)
    })
}

/// `recvfrom(fd, buf, flags)` on the IOP stack.
pub fn recv_from(
    fd: i32,
    buf: &mut [u8],
    flags: i32,
) -> Result<(usize, SockAddrIn)> {
    with_client(|client| {
        let (n, from) = recv_common(client, fd, buf, flags, RPC_RECVFROM)?;
        Ok((n as usize, sockaddr_from_bytes(&from)))
    })
}

/// Apply interface configuration (`ps2ipc_ps2ip_setconfig`).
pub fn set_config(info: &IpInfo) -> Result<()> {
    with_client(|client| {
        let slot = unsafe { &mut *ptr::addr_of_mut!(IP_INFO) };
        *slot = Some(info.to_wire());
        let wire = slot.as_ref().unwrap();
        let send = unsafe {
            core::slice::from_raw_parts(wire as *const IpInfoWire as *const u8, core::mem::size_of::<IpInfoWire>())
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_SETCONFIG, send, recv))?;
        check_result(*result)?;
        Ok(())
    })
}

/// Read interface configuration (`ps2ipc_ps2ip_getconfig`); the
/// ps2sdk client always returns 1 on transport success, mirrored
/// here by returning the (possibly zeroed) info.
pub fn get_config(interface: &str) -> Result<IpInfo> {
    with_client(|client| {
        let name = unsafe { &mut *ptr::addr_of_mut!(NETIF_NAME) };
        for b in name.iter_mut() {
            *b = 0;
        }
        let bytes = interface.as_bytes();
        let n = core::cmp::min(bytes.len(), name.len() - 1);
        name[..n].copy_from_slice(&bytes[..n]);
        let send = unsafe { core::slice::from_raw_parts(name.as_ptr(), name.len()) };
        let slot = unsafe { &mut *ptr::addr_of_mut!(IP_INFO) };
        if slot.is_none() {
            *slot = Some(IpInfoWire {
                interface: [0; 4],
                ip: [0; 4],
                netmask: [0; 4],
                gateway: [0; 4],
                dhcp_enabled: 0,
                dhcp_status: 0,
                hw_addr: [0; 8],
            });
        }
        let wire = slot.as_mut().unwrap();
        let recv = unsafe {
            core::slice::from_raw_parts_mut(wire as *mut IpInfoWire as *mut u8, core::mem::size_of::<IpInfoWire>())
        };
        map_err(client.call(RPC_GETCONFIG, send, recv))?;
        Ok(IpInfo::from_wire(wire))
    })
}

/// Resolve a hostname to an IPv4 address via the IOP stack's
/// stub resolver (`ps2ipc_gethostbyname` equivalent). The IOP
/// side queries the configured DNS server (see
/// [`dns_setserver`]); names that are already dotted quads are
/// returned as-is by the resolver. Errors are the IOP result
/// code (`-1` when unresolvable).
pub fn gethostbyname(name: &str) -> Result<Ipv4Addr> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(HOSTNAME_PKT) };
        pkt.name = [0; 256];
        let bytes = name.as_bytes();
        let n = core::cmp::min(bytes.len(), 255);
        pkt.name[..n].copy_from_slice(&bytes[..n]);
        let send = unsafe {
            core::slice::from_raw_parts(
                pkt as *const HostnamePkt as *const u8,
                core::mem::size_of::<HostnamePkt>(),
            )
        };
        let res = unsafe { &mut *ptr::addr_of_mut!(HOSTBYNAME_RES) };
        res.result = 0;
        res.length = 0;
        let recv = unsafe {
            core::slice::from_raw_parts_mut(
                res as *mut HostByNameRes as *mut u8,
                core::mem::size_of::<HostByNameRes>(),
            )
        };
        map_err(client.call(RPC_GETHOSTBYNAME, send, recv))?;
        check_result(res.result)?;
        if res.length != 4 {
            return Err(NetError(-1));
        }
        Ok(Ipv4Addr(res.addr))
    })
}

/// Configure DNS server `numdns` (0 or 1) on the IOP stack
/// (`ps2ipc_dns_setserver` equivalent). There is no default
/// server: resolution fails until one is set here (the
/// `t_ip_info` wire config has no DNS field, upstream either).
pub fn dns_setserver(numdns: u8, server: Ipv4Addr) -> Result<()> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(DNS_SET_PKT) };
        pkt.server = server.0;
        pkt.numdns = numdns;
        pkt.pad = [0; 3];
        let send = unsafe {
            core::slice::from_raw_parts(
                pkt as *const DnsSetPkt as *const u8,
                core::mem::size_of::<DnsSetPkt>(),
            )
        };
        let result = unsafe { &mut *ptr::addr_of_mut!(RESULT) };
        let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
        map_err(client.call(RPC_DNS_SETSERVER, send, recv))?;
        Ok(())
    })
}

/// Read configured DNS server `numdns` (0.0.0.0 when unset).
pub fn dns_getserver(numdns: u8) -> Result<Ipv4Addr> {
    with_client(|client| {
        let pkt = unsafe { &mut *ptr::addr_of_mut!(DNS_GET_PKT) };
        *pkt = [0; 4];
        pkt[0] = numdns;
        let send = unsafe { core::slice::from_raw_parts(pkt.as_ptr(), 4) };
        let res = unsafe { &mut *ptr::addr_of_mut!(DNS_RES) };
        let recv = unsafe { core::slice::from_raw_parts_mut(res.as_mut_ptr(), 4) };
        map_err(client.call(RPC_DNS_GETSERVER, send, recv))?;
        Ok(Ipv4Addr(*res))
    })
}

/// Owned TCP stream on the IOP stack. Dropping closes it.
pub struct TcpStream {
    fd: i32,
}

impl TcpStream {
    /// Connect to `addr` (`socket` + `connect`).
    pub fn connect(addr: &SockAddrIn) -> Result<Self> {
        let fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)?;
        match connect(fd, addr) {
            Ok(()) => Ok(Self { fd }),
            Err(e) => {
                let _ = close(fd);
                Err(e)
            }
        }
    }

    /// Raw IOP file descriptor.
    pub fn fd(&self) -> i32 {
        self.fd
    }

    /// Receive into `buf`; returns bytes read (0 = orderly EOF
    /// as reported by the stack).
    pub fn read(&self, buf: &mut [u8]) -> Result<usize> {
        recv(self.fd, buf, 0)
    }

    /// Send all of `buf` (single RPC; short counts are returned
    /// to the caller to retry, like `send(2)`).
    pub fn write(&self, buf: &[u8]) -> Result<usize> {
        send(self.fd, buf, 0)
    }

    /// Close the stream (`disconnect` on the IOP).
    pub fn close(self) -> Result<()> {
        let fd = self.fd;
        core::mem::forget(self);
        close(fd)
    }
}

impl Drop for TcpStream {
    fn drop(&mut self) {
        let _ = close(self.fd);
    }
}

/// Owned UDP socket on the IOP stack. Dropping closes it.
pub struct UdpSocket {
    fd: i32,
}

impl UdpSocket {
    /// Create and bind a UDP socket to `addr`.
    pub fn bind(addr: &SockAddrIn) -> Result<Self> {
        let fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)?;
        match bind(fd, addr) {
            Ok(()) => Ok(Self { fd }),
            Err(e) => {
                let _ = close(fd);
                Err(e)
            }
        }
    }

    /// Raw IOP file descriptor.
    pub fn fd(&self) -> i32 {
        self.fd
    }

    /// Send a datagram to `addr`.
    pub fn send_to(&self, buf: &[u8], addr: &SockAddrIn) -> Result<usize> {
        send_to(self.fd, buf, 0, addr)
    }

    /// Receive a datagram and its source address.
    pub fn recv_from(&self, buf: &mut [u8]) -> Result<(usize, SockAddrIn)> {
        recv_from(self.fd, buf, 0)
    }

    /// Close the socket.
    pub fn close(self) -> Result<()> {
        let fd = self.fd;
        core::mem::forget(self);
        close(fd)
    }
}

impl Drop for UdpSocket {
    fn drop(&mut self) {
        let _ = close(self.fd);
    }
}
