//! `TCP/IP_Stack_RPC` IOP module (ps2sdk `iop/tcpip/tcpips`
//! port, v1.1) + the `ps2ip` stack init (tcpip/tcpip): the
//! EE socket RPC server (SID `0x0B0125F2`) behind
//! `prussia_net`. The upstream module forwards every call to
//! lwIP (an external dependency not vendored in ps2sdk); this
//! port transliterates the RPC dispatch (including the
//! rests_pkt head/tail DMA protocol) over a self-contained
//! IPv4 stack in this crate — ARP, ICMP echo, UDP, and a
//! TCP-lite stream engine — driven through the modular SMAP
//! hook table. Documented simplifications vs lwIP: ARP
//! misses drop the triggering frame instead of queueing,
//! TCP close does not linger, select waits only up to its
//! timeout on readiness polls, and only one stack hook
//! registration is active at a time (load either netman or
//! ps2ips, not both). DNS is a stub resolver in this crate:
//! A records only, up to 2 configured servers (set via the
//! `dns_setserver` RPC, no default — unset means resolution
//! fails), a 4-entry cache honoring TTLs, and CNAME following
//! within/across responses. AAAA is not queried (the stack
//! is IPv4-only; the EE hostent answer is always AF_INET).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! ps2ips.irx target/iop/release/prussia_iop_ps2ips`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateSema, CreateThread, CpuResumeIntr, CpuSuspendIntr, DelayThread, GetThreadId,
    RegisterLibraryEntries, SignalSema, StartThread, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::{
    sceSifDmaStat, sceSifGetOtherData, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop,
    sceSifSetDma, sceSifSetRpcQueue, SifDmaTransfer, SifRpcDataQueue, SifRpcFunc, SifRpcReceiveData,
    IrxExportTable, SifRpcServerData, SmapModularExportTable, SmapModularHookTable,
    SmapModularGetExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("TCP/IP_Stack_RPC", 1, 1);

/// ps2ips RPC service id.
const PS2IP_IRX: i32 = 0x0B01_25F2;
/// RPC buffer chunk.
const BUFF_SIZE: usize = 1024;
/// Max sockets.
const MAX_SOCKETS: usize = 16;
/// TCP MSS.
const TCP_MSS: usize = 1460;
/// Per-socket buffers.
const SOCK_BUF: usize = 8192;
/// TX queue slots.
const TX_SLOTS: usize = 16;
/// RX pool slots.
const RX_SLOTS: usize = 8;
/// ARP cache entries.
const ARP_ENTRIES: usize = 8;
/// Frame pool slot size.
const FRAME_SIZE: usize = 1600;

/// MSG_DONTWAIT.
const MSG_DONTWAIT: i32 = 0x40;

/// Socket protocols.
const PROTO_TCP: u8 = 6;
/// UDP.
const PROTO_UDP: u8 = 17;

/// TCP states.
const TS_CLOSED: u8 = 0;
/// LISTEN.
const TS_LISTEN: u8 = 1;
/// SYN_SENT.
const TS_SYN_SENT: u8 = 2;
/// SYN_RECEIVED.
const TS_SYN_RECEIVED: u8 = 3;
/// ESTABLISHED.
const TS_ESTABLISHED: u8 = 4;
/// FIN_WAIT1.
const TS_FIN_WAIT1: u8 = 5;
/// FIN_WAIT2.
const TS_FIN_WAIT2: u8 = 6;
/// CLOSE_WAIT.
const TS_CLOSE_WAIT: u8 = 7;
/// LAST_ACK.
const TS_LAST_ACK: u8 = 8;
/// UDP idle/bound.
const TS_UDP: u8 = 9;

/// Socket slot.
struct Sock {
    used: bool,
    proto: u8,
    state: u8,
    nonblock: bool,
    local_port: u16,
    local_ip: [u8; 4],
    peer_ip: [u8; 4],
    peer_port: u16,
    connected: bool,
    // UDP RX datagram queue (one datagram buffer + metadata)
    udp_rx: [[u8; FRAME_SIZE]; 4],
    udp_rx_len: [u16; 4],
    udp_rx_from_ip: [[u8; 4]; 4],
    udp_rx_from_port: [u16; 4],
    udp_rx_head: u8,
    udp_rx_tail: u8,
    // TCP buffers (linear queues)
    snd_buf: [u8; SOCK_BUF],
    snd_len: usize,
    rcv_buf: [u8; SOCK_BUF],
    rcv_len: usize,
    snd_una: u32,
    snd_nxt: u32,
    rcv_nxt: u32,
    peer_wnd: u16,
    fin_sent: bool,
    fin_received: bool,
    rst_received: bool,
    accept_fd: i32,
    last_tick: u32,
    syn_tick: u32,
}

impl Sock {
    const fn new() -> Self {
        Self {
            used: false,
            proto: 0,
            state: TS_CLOSED,
            nonblock: false,
            local_port: 0,
            local_ip: [0; 4],
            peer_ip: [0; 4],
            peer_port: 0,
            connected: false,
            udp_rx: [[0; FRAME_SIZE]; 4],
            udp_rx_len: [0; 4],
            udp_rx_from_ip: [[0; 4]; 4],
            udp_rx_from_port: [0; 4],
            udp_rx_head: 0,
            udp_rx_tail: 0,
            snd_buf: [0; SOCK_BUF],
            snd_len: 0,
            rcv_buf: [0; SOCK_BUF],
            rcv_len: 0,
            snd_una: 0,
            snd_nxt: 0,
            rcv_nxt: 0,
            peer_wnd: 1460,
            fin_sent: false,
            fin_received: false,
            rst_received: false,
            accept_fd: -1,
            last_tick: 0,
            syn_tick: 0,
        }
    }
    fn reset(&mut self) {
        *self = Sock::new();
    }
}

/// ARP cache entry.
#[derive(Clone, Copy)]
struct ArpEntry {
    valid: bool,
    ip: [u8; 4],
    mac: [u8; 6],
}

/// RX pool slot (smap payload token).
struct RxSlot {
    used: bool,
    len: u16,
    buf: [u8; FRAME_SIZE],
}

impl RxSlot {
    const fn new() -> Self {
        Self {
            used: false,
            len: 0,
            buf: [0; FRAME_SIZE],
        }
    }
}

/// TX queue slot (pulled by smap via hooks).
struct TxSlot {
    used: bool,
    len: u16,
    buf: [u8; FRAME_SIZE],
}

impl TxSlot {
    const fn new() -> Self {
        Self {
            used: false,
            len: 0,
            buf: [0; FRAME_SIZE],
        }
    }
}

/// `rests_pkt` (ps2ip_rpc.h), 144 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct RestsPkt {
    ssize: i32,
    esize: i32,
    sbuf: *mut c_void,
    ebuf: *mut c_void,
    sbuffer: [u8; 64],
    ebuffer: [u8; 64],
}

struct Inner {
    // config (t_ip_info wire layout, 32 bytes)
    iface: [u8; 4],
    ip: [u8; 4],
    netmask: [u8; 4],
    gateway: [u8; 4],
    dhcp_enabled: u32,
    dhcp_status: u32,
    hw_addr: [u8; 8],
    mac: [u8; 6],
    socks: [Sock; MAX_SOCKETS],
    arp: [ArpEntry; ARP_ENTRIES],
    rx_pool: [RxSlot; RX_SLOTS],
    tx_queue: [TxSlot; TX_SLOTS],
    tx_head: usize,
    tx_tail: usize,
    lock_sema: i32,
    ip_id: u16,
    tick: u32,
    ephemeral: u16,
    smap_export: *const SmapModularExportTable,
    rests: RestsPkt,
    lwip_buffer: [u8; 64 + BUFF_SIZE],
    /// DNS servers by index (`dns_setserver`); 0.0.0.0 = unset.
    dns: [[u8; 4]; 2],
    /// DNS answer cache (4 entries, hashed by name bytes).
    dns_cache: [DnsCacheEntry; 4],
}

/// One DNS cache entry (`inserted`/`ttl` in stack ticks, 20/s).
#[derive(Clone, Copy)]
struct DnsCacheEntry {
    used: bool,
    name: [u8; 64],
    ip: [u8; 4],
    inserted: u32,
    ttl_ticks: u32,
}

const DNS_CACHE_EMPTY: DnsCacheEntry = DnsCacheEntry {
    used: false,
    name: [0; 64],
    ip: [0; 4],
    inserted: 0,
    ttl_ticks: 0,
};

const ARP_EMPTY: ArpEntry = ArpEntry {
    valid: false,
    ip: [0; 4],
    mac: [0; 6],
};

const RESTS_EMPTY: RestsPkt = RestsPkt {
    ssize: 0,
    esize: 0,
    sbuf: core::ptr::null_mut(),
    ebuf: core::ptr::null_mut(),
    sbuffer: [0; 64],
    ebuffer: [0; 64],
};

static mut DATA: Inner = Inner {
    iface: *b"sm0\0",
    ip: [192, 168, 0, 80],
    netmask: [255, 255, 255, 0],
    gateway: [192, 168, 0, 1],
    dhcp_enabled: 0,
    dhcp_status: 0,
    hw_addr: [0; 8],
    mac: [0; 6],
    socks: [
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
        Sock::new(),
    ],
    arp: [ARP_EMPTY; ARP_ENTRIES],
    rx_pool: [
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
        RxSlot::new(),
    ],
    tx_queue: [
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
        TxSlot::new(),
    ],
    tx_head: 0,
    tx_tail: 0,
    lock_sema: -1,
    ip_id: 0,
    tick: 0,
    ephemeral: 0xC000,
    smap_export: core::ptr::null(),
    rests: RESTS_EMPTY,
    lwip_buffer: [0; 64 + BUFF_SIZE],
    dns: [[0; 4]; 2],
    dns_cache: [DNS_CACHE_EMPTY; 4],
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn stack_lock() {
    unsafe {
        let d = inner();
        if (*d).lock_sema >= 0 {
            WaitSema((*d).lock_sema);
        }
    }
}
#[inline(never)]
fn stack_unlock() {
    unsafe {
        let d = inner();
        if (*d).lock_sema >= 0 {
            SignalSema((*d).lock_sema);
        }
    }
}

#[inline(always)]
fn be16(p: *const u8) -> u16 {
    unsafe { ((*p as u16) << 8) | (*p.add(1) as u16) }
}
#[inline(always)]
fn be32(p: *const u8) -> u32 {
    unsafe {
        ((*p as u32) << 24)
            | ((*p.add(1) as u32) << 16)
            | ((*p.add(2) as u32) << 8)
            | (*p.add(3) as u32)
    }
}
#[inline(always)]
fn put16(p: *mut u8, v: u16) {
    unsafe {
        *p = (v >> 8) as u8;
        *p.add(1) = v as u8;
    }
}
#[inline(always)]
fn put32(p: *mut u8, v: u32) {
    unsafe {
        *p = (v >> 24) as u8;
        *p.add(1) = (v >> 16) as u8;
        *p.add(2) = (v >> 8) as u8;
        *p.add(3) = v as u8;
    }
}

#[inline(never)]
fn cksum(data: *const u8, len: usize) -> u16 {
    unsafe {
        let mut sum: u32 = 0;
        let mut i = 0;
        while i + 1 < len {
            sum += be16(data.add(i)) as u32;
            i += 2;
        }
        if i < len {
            sum += (*data.add(i) as u32) << 8;
        }
        while sum >> 16 != 0 {
            sum = (sum & 0xFFFF) + (sum >> 16);
        }
        !(sum as u16)
    }
}

#[inline(always)]
fn ip_eq(a: &[u8; 4], b: &[u8; 4]) -> bool {
    a[0] == b[0] && a[1] == b[1] && a[2] == b[2] && a[3] == b[3]
}
#[inline(always)]
fn ip_zero(a: &[u8; 4]) -> bool {
    a[0] == 0 && a[1] == 0 && a[2] == 0 && a[3] == 0
}
#[inline(always)]
fn on_link(d: *mut Inner, ip: &[u8; 4]) -> bool {
    unsafe {
        (ip[0] & (*d).netmask[0]) == ((*d).ip[0] & (*d).netmask[0])
            && (ip[1] & (*d).netmask[1]) == ((*d).ip[1] & (*d).netmask[1])
            && (ip[2] & (*d).netmask[2]) == ((*d).ip[2] & (*d).netmask[2])
            && (ip[3] & (*d).netmask[3]) == ((*d).ip[3] & (*d).netmask[3])
    }
}

// --- ARP ---

#[inline(never)]
fn arp_learn(ip: [u8; 4], mac: [u8; 6]) {
    unsafe {
        let d = inner();
        let mut slot = 0usize;
        while slot < ARP_ENTRIES {
            if (*d).arp[slot].valid && ip_eq(&(*d).arp[slot].ip, &ip) {
                (*d).arp[slot].mac = mac;
                return;
            }
            slot += 1;
        }
        let mut slot = 0usize;
        while slot < ARP_ENTRIES {
            if !(*d).arp[slot].valid {
                (*d).arp[slot] = ArpEntry {
                    valid: true,
                    ip,
                    mac,
                };
                return;
            }
            slot += 1;
        }
        (*d).arp[0] = ArpEntry {
            valid: true,
            ip,
            mac,
        };
    }
}

#[inline(never)]
fn arp_lookup(ip: &[u8; 4], mac_out: *mut u8) -> bool {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < ARP_ENTRIES {
            if (*d).arp[i].valid && ip_eq(&(*d).arp[i].ip, ip) {
                core::ptr::copy_nonoverlapping((*d).arp[i].mac.as_ptr(), mac_out, 6);
                return true;
            }
            i += 1;
        }
    }
    false
}

// --- TX path ---

/// Queue a raw Ethernet frame for smap pulling (hooks).
#[inline(never)]
fn send_frame(frame: *const u8, len: usize) -> i32 {
    unsafe {
        let d = inner();
        let slot = (*d).tx_queue.as_mut_ptr().add((*d).tx_tail);
        if (*slot).used || len > FRAME_SIZE {
            return -1;
        }
        core::ptr::copy_nonoverlapping(frame, (*slot).buf.as_mut_ptr(), len);
        (*slot).len = len as u16;
        (*slot).used = true;
        (*d).tx_tail = ((*d).tx_tail + 1) % TX_SLOTS;
        if !(*d).smap_export.is_null() {
            let f = (*(*d).smap_export).xmit;
            f();
        }
        0
    }
}

#[inline(never)]
fn resolve_mac(ip: &[u8; 4], mac_out: *mut u8) -> bool {
    unsafe {
        let d = inner();
        let target: [u8; 4] = if on_link(d, ip) {
            *ip
        } else {
            (*d).gateway
        };
        if arp_lookup(&target, mac_out) {
            return true;
        }
        // send ARP request (frame dropped otherwise)
        let mut frame = [0u8; 42];
        frame[0..6].copy_from_slice(&[0xFF; 6]);
        frame[6..12].copy_from_slice(&(*d).mac);
        put16(frame.as_mut_ptr().add(12), 0x0806);
        put16(frame.as_mut_ptr().add(14), 1); // htype
        put16(frame.as_mut_ptr().add(16), 0x0800); // ptype
        frame[18] = 6;
        frame[19] = 4;
        put16(frame.as_mut_ptr().add(20), 1); // op request
        frame[22..28].copy_from_slice(&(*d).mac);
        frame[28..32].copy_from_slice(&(*d).ip);
        frame[32..38].copy_from_slice(&[0; 6]);
        frame[38..42].copy_from_slice(&target);
        let _ = send_frame(frame.as_ptr(), 42);
    }
    false
}

#[inline(never)]
fn send_ip_packet(dst_ip: &[u8; 4], proto: u8, payload: *const u8, payload_len: usize) -> i32 {
    unsafe {
        let d = inner();
        let mut mac = [0u8; 6];
        if !resolve_mac(dst_ip, mac.as_mut_ptr()) {
            return -1;
        }
        let total_len = 20 + payload_len;
        if total_len > FRAME_SIZE - 14 {
            return -1;
        }
        let mut frame = [0u8; FRAME_SIZE];
        frame[0..6].copy_from_slice(&mac);
        frame[6..12].copy_from_slice(&(*d).mac);
        put16(frame.as_mut_ptr().add(12), 0x0800);
        let ip = frame.as_mut_ptr().add(14);
        *ip = 0x45;
        *ip.add(1) = 0;
        put16(ip.add(2), total_len as u16);
        (*d).ip_id += 1;
        put16(ip.add(4), (*d).ip_id);
        put16(ip.add(6), 0x4000);
        *ip.add(8) = 64;
        *ip.add(9) = proto;
        core::ptr::copy_nonoverlapping((*d).ip.as_ptr(), ip.add(12), 4);
        core::ptr::copy_nonoverlapping(dst_ip.as_ptr(), ip.add(16), 4);
        put16(ip.add(10), 0);
        let c = cksum(ip, 20);
        put16(ip.add(10), c);
        core::ptr::copy_nonoverlapping(payload, ip.add(20), payload_len);
        send_frame(frame.as_ptr(), 14 + total_len)
    }
}


// --- input path ---

#[inline(never)]
fn input_frame(frame: *const u8, len: usize) {
    unsafe {
        if len < 14 {
            return;
        }
        let ethertype = be16(frame.add(12));
        match ethertype {
            0x0806 => {
                // ARP
                if len < 42 {
                    return;
                }
                let op = be16(frame.add(20));
                let mut sender_ip = [0u8; 4];
                let mut sender_mac = [0u8; 6];
                let mut target_ip = [0u8; 4];
                core::ptr::copy_nonoverlapping(frame.add(28), sender_ip.as_mut_ptr(), 4);
                core::ptr::copy_nonoverlapping(frame.add(22), sender_mac.as_mut_ptr(), 6);
                core::ptr::copy_nonoverlapping(frame.add(38), target_ip.as_mut_ptr(), 4);
                let d = inner();
                arp_learn(sender_ip, sender_mac);
                if op == 1 && ip_eq(&target_ip, &(*d).ip) {
                    let mut reply = [0u8; 42];
                    reply[0..6].copy_from_slice(&sender_mac);
                    reply[6..12].copy_from_slice(&(*d).mac);
                    put16(reply.as_mut_ptr().add(12), 0x0806);
                    put16(reply.as_mut_ptr().add(14), 1);
                    put16(reply.as_mut_ptr().add(16), 0x0800);
                    reply[18] = 6;
                    reply[19] = 4;
                    put16(reply.as_mut_ptr().add(20), 2);
                    reply[22..28].copy_from_slice(&(*d).mac);
                    reply[28..32].copy_from_slice(&(*d).ip);
                    reply[32..38].copy_from_slice(&sender_mac);
                    reply[38..42].copy_from_slice(&sender_ip);
                    let _ = send_frame(reply.as_ptr(), 42);
                }
            }
            0x0800 => {
                input_ip(frame.add(14), len - 14);
            }
            _ => {}
        }
    }
}

#[inline(never)]
fn input_ip(ip: *const u8, len: usize) {
    unsafe {
        if len < 20 {
            return;
        }
        let ihl = ((*ip & 0x0F) as usize) * 4;
        if ihl < 20 || ihl > len {
            return;
        }
        let total = be16(ip.add(2)) as usize;
        if total < ihl || total > len {
            return;
        }
        let d = inner();
        let mut dst = [0u8; 4];
        let mut src = [0u8; 4];
        core::ptr::copy_nonoverlapping(ip.add(16), dst.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(ip.add(12), src.as_mut_ptr(), 4);
        let broadcast = dst == [255, 255, 255, 255];
        if !ip_eq(&dst, &(*d).ip) && !broadcast {
            return;
        }
        let payload = ip.add(ihl);
        let plen = total - ihl;
        match *ip.add(9) {
            1 => {
                // ICMP echo request -> reply
                if plen >= 8 && *payload == 8 {
                    let mut icmp = [0u8; FRAME_SIZE];
                    core::ptr::copy_nonoverlapping(payload, icmp.as_mut_ptr(), plen.min(FRAME_SIZE));
                    icmp[0] = 0;
                    put16(icmp.as_mut_ptr().add(2), 0);
                    let c = cksum(icmp.as_ptr(), plen.min(FRAME_SIZE));
                    put16(icmp.as_mut_ptr().add(2), c);
                    let _ = send_ip_packet(&src, 1, icmp.as_ptr(), plen);
                }
            }
            17 => input_udp(&src, payload, plen),
            6 => input_tcp(&src, payload, plen),
            _ => {}
        }
    }
}

#[inline(never)]
fn find_udp_socket(port: u16) -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_SOCKETS {
            let s = (*d).socks.as_ptr().add(i);
            if (*s).used && (*s).proto == PROTO_UDP && (*s).local_port == port && (*s).local_port != 0 {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn input_udp(src_ip: &[u8; 4], udp: *const u8, plen: usize) {
    unsafe {
        if plen < 8 {
            return;
        }
        let dport = be16(udp.add(2));
        let ulen = be16(udp.add(4)) as usize;
        if ulen < 8 || ulen > plen {
            return;
        }
        let idx = find_udp_socket(dport);
        if idx < 0 {
            return;
        }
        let s = (*inner()).socks.as_mut_ptr().add(idx as usize);
        let tail = (*s).udp_rx_tail as usize;
        if tail == ((*s).udp_rx_head as usize + 4) % 4 && (*s).udp_rx_len[tail] != 0 {
            return; // queue full: drop
        }
        let n = (ulen - 8).min(FRAME_SIZE);
        core::ptr::copy_nonoverlapping(udp.add(8), (*s).udp_rx[tail].as_mut_ptr(), n);
        (*s).udp_rx_len[tail] = n as u16;
        (*s).udp_rx_from_ip[tail] = *src_ip;
        (*s).udp_rx_from_port[tail] = be16(udp);
        (*s).udp_rx_from_port[tail] = be16(udp);
        (*s).udp_rx_tail = ((tail + 1) % 4) as u8;
        if (*s).udp_rx_len[tail] == 0 {
            (*s).udp_rx_tail = tail as u8;
        }
    }
}

// --- TCP ---

const TCP_FIN: u8 = 0x01;
/// SYN.
const TCP_SYN: u8 = 0x02;
/// RST.
const TCP_RST: u8 = 0x04;
/// PSH.
const TCP_PSH: u8 = 0x08;
/// ACK.
const TCP_ACK: u8 = 0x10;

#[inline(never)]
fn tcp_send_segment(
    s: *mut Sock,
    flags: u8,
    seq: u32,
    payload: *const u8,
    plen: usize,
) -> i32 {
    unsafe {
        let d = inner();
        let mut seg = [0u8; 20 + TCP_MSS];
        let sport = (*s).local_port;
        let dport = (*s).peer_port;
        put16(seg.as_mut_ptr(), sport);
        put16(seg.as_mut_ptr().add(2), dport);
        put32(seg.as_mut_ptr().add(4), seq);
        put32(seg.as_mut_ptr().add(8), (*s).rcv_nxt);
        seg[12] = 0x50;
        seg[13] = flags;
        let wnd: u32 = if (*s).rcv_len < SOCK_BUF {
            (SOCK_BUF - (*s).rcv_len).min(0xFFFF) as u32
        } else {
            0
        };
        put16(seg.as_mut_ptr().add(14), wnd as u16);
        put16(seg.as_mut_ptr().add(16), 0);
        if plen > 0 {
            core::ptr::copy_nonoverlapping(payload, seg.as_mut_ptr().add(20), plen);
        }
        // checksum with pseudo-header
        let mut sum: u32 = 0;
        let mut i = 0;
        while i < 4 {
            sum += be16((*d).ip.as_ptr().add(i * 2)) as u32;
            i += 1;
        }
        let mut i = 0;
        while i < 4 {
            sum += be16((*s).peer_ip.as_ptr().add(i * 2)) as u32;
            i += 1;
        }
        sum += 6u32;
        sum += (20 + plen) as u32;
        let seglen = 20 + plen;
        let mut i = 0;
        while i + 1 < seglen {
            sum += be16(seg.as_ptr().add(i)) as u32;
            i += 2;
        }
        if i < seglen {
            sum += (*seg.as_ptr().add(i) as u32) << 8;
        }
        while sum >> 16 != 0 {
            sum = (sum & 0xFFFF) + (sum >> 16);
        }
        put16(seg.as_mut_ptr().add(16), !(sum as u16));
        send_ip_packet(&(*s).peer_ip, 6, seg.as_ptr(), seglen)
    }
}

#[inline(never)]
fn tcp_flush_send(s_i: i32) {
    unsafe {
        let d = inner();
        let s = (*d).socks.as_mut_ptr().add(s_i as usize);
        if (*s).state != TS_ESTABLISHED && (*s).state != TS_CLOSE_WAIT {
            return;
        }
        loop {
            if (*s).snd_len == 0 {
                break;
            }
            // buf[0] corresponds to snd_una (acked bytes are dropped
            // from the front); unsent data starts at snd_nxt-snd_una.
            let unacked = (*s).snd_nxt.wrapping_sub((*s).snd_una) as usize;
            let inflight_limit = (*s).peer_wnd as usize;
            if unacked >= inflight_limit && inflight_limit > 0 {
                break;
            }
            let avail = (*s).snd_len.saturating_sub(unacked);
            if avail == 0 {
                break;
            }
            let n = avail.min(TCP_MSS).min(inflight_limit.saturating_sub(unacked).max(1));
            let seq = (*s).snd_nxt;
            let flags = TCP_ACK | TCP_PSH;
            let off = unacked;
            if tcp_send_segment(s, flags, seq, (*s).snd_buf.as_ptr().add(off), n) < 0 {
                break;
            }
            (*s).snd_nxt = (*s).snd_nxt.wrapping_add(n as u32);
            (*s).last_tick = (*d).tick;
        }
    }
}

#[inline(never)]
fn tcp_send_ack(s: *mut Sock) {
    unsafe {
        let _ = tcp_send_segment(s, TCP_ACK, (*s).snd_nxt, core::ptr::null(), 0);
    }
}

#[inline(never)]
fn find_tcp_socket(
    dst_port: u16,
    src_ip: &[u8; 4],
    src_port: u16,
) -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_SOCKETS {
            let s = (*d).socks.as_ptr().add(i);
            if (*s).used
                && (*s).proto == PROTO_TCP
                && (*s).local_port == dst_port
                && (*s).peer_port == src_port
                && ip_eq(&(*s).peer_ip, src_ip)
                && (*s).state != TS_CLOSED
                && (*s).state != TS_LISTEN
            {
                return i as i32;
            }
            i += 1;
        }
        // listener fallback
        let mut i = 0;
        while i < MAX_SOCKETS {
            let s = (*d).socks.as_ptr().add(i);
            if (*s).used && (*s).proto == PROTO_TCP && (*s).state == TS_LISTEN && (*s).local_port == dst_port {
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn alloc_socket(proto: u8) -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < MAX_SOCKETS {
            if !(*d).socks[i].used {
                (*d).socks[i].reset();
                (*d).socks[i].used = true;
                (*d).socks[i].proto = proto;
                return i as i32;
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn tcp_isn() -> u32 {
    unsafe {
        let d = inner();
        ((*d).tick.wrapping_mul(0x9E37_79B9)) ^ (((*d).ip_id as u32) << 16) ^ 0x1234_5678
    }
}

#[inline(never)]
fn input_tcp(src_ip: &[u8; 4], tcp: *const u8, plen: usize) {
    unsafe {
        if plen < 20 {
            return;
        }
        let dport = be16(tcp.add(2));
        let sport = be16(tcp);
        let seq = be32(tcp.add(4));
        let ack = be32(tcp.add(8));
        let doff = ((*tcp.add(12) >> 4) as usize) * 4;
        if doff < 20 || doff > plen {
            return;
        }
        let flags = *tcp.add(13);
        let seg_payload_len = plen - doff;
        let idx = find_tcp_socket(dport, src_ip, sport);
        if idx < 0 {
            return;
        }
        let d = inner();
        let s = (*d).socks.as_mut_ptr().add(idx as usize);
        if (*s).state == TS_LISTEN {
            if flags & TCP_SYN == 0 || flags & TCP_RST != 0 {
                return;
            }
            // retransmitted SYN for an existing pending child: resend SYN+ACK
            {
                let mut ci = 0;
                while ci < MAX_SOCKETS {
                    let c = (*d).socks.as_mut_ptr().add(ci);
                    if (*c).used
                        && (*c).accept_fd == idx
                        && (*c).state == TS_SYN_RECEIVED
                        && ip_eq(&(*c).peer_ip, src_ip)
                        && (*c).peer_port == sport
                        && (*c).rcv_nxt == seq.wrapping_add(1)
                    {
                        let isn = (*c).snd_una;
                        tcp_send_segment(c, TCP_SYN | TCP_ACK, isn, core::ptr::null(), 0);
                        return;
                    }
                    ci += 1;
                }
            }
            // create child
            let child = alloc_socket(PROTO_TCP);
            if child < 0 {
                return;
            }
            let c = (*d).socks.as_mut_ptr().add(child as usize);
            (*c).local_port = dport;
            (*c).local_ip = (*s).local_ip;
            (*c).peer_ip = *src_ip;
            (*c).peer_port = sport;
            (*c).state = TS_SYN_RECEIVED;
            (*c).accept_fd = idx;
            (*c).snd_una = tcp_isn();
            (*c).snd_nxt = (*c).snd_una.wrapping_add(1);
            (*c).rcv_nxt = seq.wrapping_add(1);
            (*c).syn_tick = (*d).tick;
            let isn = (*c).snd_una;
            tcp_send_segment(c, TCP_SYN | TCP_ACK, isn, core::ptr::null(), 0);
            return;
        }
        if flags & TCP_RST != 0 {
            (*s).rst_received = true;
            (*s).state = TS_CLOSED;
            return;
        }
        match (*s).state {
            TS_SYN_SENT => {
                if flags & TCP_SYN != 0 && flags & TCP_ACK != 0 && ack == (*s).snd_una.wrapping_add(1) {
                    (*s).rcv_nxt = seq.wrapping_add(1);
                    (*s).state = TS_ESTABLISHED;
                    (*s).peer_wnd = be16(tcp.add(14));
                    tcp_send_ack(s);
                    tcp_flush_send(idx);
                }
            }
            TS_SYN_RECEIVED => {
                if flags & TCP_ACK != 0 && ack == (*s).snd_una.wrapping_add(1) {
                    (*s).snd_una = ack;
                    (*s).state = TS_ESTABLISHED;
                }
            }
            TS_ESTABLISHED | TS_CLOSE_WAIT | TS_FIN_WAIT1 | TS_FIN_WAIT2 | TS_LAST_ACK => {
                // ACK processing
                if flags & TCP_ACK != 0 {
                    let wnd = be16(tcp.add(14));
                    if wnd != 0 {
                        (*s).peer_wnd = wnd;
                    }
                    if ack.wrapping_sub((*s).snd_una) < 0x8000_0000
                        && ack.wrapping_sub((*s).snd_nxt) as i32 <= 0
                    {
                        let acked = ack.wrapping_sub((*s).snd_una) as usize;
                        if acked > 0 && acked <= (*s).snd_len {
                            core::ptr::copy(
                                (*s).snd_buf.as_ptr().add(acked),
                                (*s).snd_buf.as_mut_ptr(),
                                (*s).snd_len - acked,
                            );
                            (*s).snd_len -= acked;
                            (*s).snd_una = ack;
                        }
                    }
                }
                // data
                if seg_payload_len > 0 && seq == (*s).rcv_nxt {
                    let space = SOCK_BUF - (*s).rcv_len;
                    let n = seg_payload_len.min(space);
                    if n > 0 {
                        core::ptr::copy_nonoverlapping(
                            tcp.add(doff),
                            (*s).rcv_buf.as_mut_ptr().add((*s).rcv_len),
                            n,
                        );
                        (*s).rcv_len += n;
                        (*s).rcv_nxt = (*s).rcv_nxt.wrapping_add(n as u32);
                    }
                    tcp_send_ack(s);
                }
                // FIN
                if flags & TCP_FIN != 0 {
                    let fin_seq = seq.wrapping_add(seg_payload_len as u32);
                    if fin_seq == (*s).rcv_nxt {
                        (*s).rcv_nxt = (*s).rcv_nxt.wrapping_add(1);
                        (*s).fin_received = true;
                        tcp_send_ack(s);
                        match (*s).state {
                            TS_ESTABLISHED => (*s).state = TS_CLOSE_WAIT,
                            TS_FIN_WAIT1 => (*s).state = TS_FIN_WAIT2,
                            _ => {}
                        }
                    }
                }
                if (*s).state == TS_FIN_WAIT1 && flags & TCP_ACK != 0 && (*s).fin_sent {
                    // our FIN acked if ack beyond snd_nxt-1 handled by ack math;
                    // approximate: if snd_len==0 and fin acked via seq check
                    if ack.wrapping_sub((*s).snd_nxt) == 0 && (*s).snd_len == 0 {
                        (*s).state = TS_FIN_WAIT2;
                    }
                }
                if flags & TCP_ACK != 0 {
                    tcp_flush_send(idx);
                }
            }
            _ => {}
        }
    }
}

// --- socket operations ---

#[inline(never)]
fn assign_ephemeral(s: *mut Sock) {
    unsafe {
        let d = inner();
        if (*s).local_port != 0 {
            return;
        }
        loop {
            (*d).ephemeral = (*d).ephemeral.wrapping_add(1);
            if (*d).ephemeral < 0xC000 {
                (*d).ephemeral = 0xC000;
            }
            let cand = (*d).ephemeral;
            let mut i = 0;
            let mut taken = false;
            while i < MAX_SOCKETS {
                let o = (*d).socks.as_ptr().add(i);
                if (*o).used && (*o).local_port == cand {
                    taken = true;
                    break;
                }
                i += 1;
            }
            if !taken {
                (*s).local_port = cand;
                return;
            }
        }
    }
}

#[inline(never)]
fn sock_bind(fd: i32, ip: [u8; 4], port: u16) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if (*s).local_port != 0 {
            return -1;
        }
        if port == 0 {
            (*s).local_ip = ip;
            assign_ephemeral(s);
            return 0;
        }
        // conflict check
        let mut i = 0;
        while i < MAX_SOCKETS {
            let o = (*d).socks.as_ptr().add(i);
            if (*o).used && (*o).local_port == port && (ip_zero(&ip) || ip_zero(&(*s).local_ip) || ip_eq(&ip, &(*o).local_ip)) {
                if i as i32 != fd {
                    return -1;
                }
            }
            i += 1;
        }
        (*s).local_ip = ip;
        (*s).local_port = port;
    }
    0
}

#[inline(never)]
fn sock_close_fd(fd: i32) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if (*s).proto == PROTO_TCP {
            match (*s).state {
                TS_ESTABLISHED | TS_SYN_RECEIVED => {
                    let seq = (*s).snd_nxt;
                    (*s).fin_sent = true;
                    tcp_send_segment(s, TCP_FIN | TCP_ACK, seq, core::ptr::null(), 0);
                    (*s).snd_nxt = (*s).snd_nxt.wrapping_add(1);
                    (*s).state = TS_FIN_WAIT1;
                }
                TS_CLOSE_WAIT => {
                    let seq = (*s).snd_nxt;
                    tcp_send_segment(s, TCP_FIN | TCP_ACK, seq, core::ptr::null(), 0);
                    (*s).snd_nxt = (*s).snd_nxt.wrapping_add(1);
                    (*s).fin_sent = true;
                    (*s).state = TS_LAST_ACK;
                }
                _ => {}
            }
        }
        (*s).reset();
    }
    0
}

#[inline(never)]
fn sock_connect(fd: i32, ip: [u8; 4], port: u16) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        assign_ephemeral(s);
        (*s).peer_ip = ip;
        (*s).peer_port = port;
        (*s).connected = true;
        if (*s).proto == PROTO_UDP {
            return 0;
        }
        (*s).state = TS_SYN_SENT;
        (*s).snd_una = tcp_isn();
        (*s).snd_nxt = (*s).snd_una.wrapping_add(1);
        (*s).syn_tick = (*d).tick;
        let isn = (*s).snd_una;
        tcp_send_segment(s, TCP_SYN, isn, core::ptr::null(), 0);
        // wait for ESTABLISHED (releasing lock in spin)
        let mut spins = 0;
        loop {
            stack_unlock();
            DelayThread(1000);
            stack_lock();
            let st = (*s).state;
            if st == TS_ESTABLISHED {
                return 0;
            }
            if st == TS_CLOSED || (*s).rst_received {
                return -1;
            }
            spins += 1;
            if spins > 10000 {
                return -1;
            }
        }
    }
}


// --- send/recv cores ---

#[inline(never)]
fn build_udp(s: *mut Sock, dst_ip: &[u8; 4], dst_port: u16, data: *const u8, len: usize) -> i32 {
    unsafe {
        let d = inner();
        assign_ephemeral(s);
        let mut pkt = [0u8; 8 + 1472];
        put16(pkt.as_mut_ptr(), (*s).local_port);
        put16(pkt.as_mut_ptr().add(2), dst_port);
        put16(pkt.as_mut_ptr().add(4), (8 + len) as u16);
        put16(pkt.as_mut_ptr().add(6), 0);
        let n = len.min(1472);
        core::ptr::copy_nonoverlapping(data, pkt.as_mut_ptr().add(8), n);
        // checksum
        let mut sum: u32 = 0;
        let mut i = 0;
        while i < 4 {
            sum += be16((*d).ip.as_ptr().add(i * 2)) as u32;
            sum += be16(dst_ip.as_ptr().add(i * 2)) as u32;
            i += 1;
        }
        sum += 17u32 + ((8 + n) as u32);
        let seglen = 8 + n;
        let mut i = 0;
        while i + 1 < seglen {
            sum += be16(pkt.as_ptr().add(i)) as u32;
            i += 2;
        }
        if i < seglen {
            sum += (*pkt.as_ptr().add(i) as u32) << 8;
        }
        while sum >> 16 != 0 {
            sum = (sum & 0xFFFF) + (sum >> 16);
        }
        let mut c = !(sum as u16);
        if c == 0 {
            c = 0xFFFF;
        }
        put16(pkt.as_mut_ptr().add(6), c);
        send_ip_packet(dst_ip, 17, pkt.as_ptr(), seglen)
    }
}

/// Send bytes on a socket; returns bytes accepted.
#[inline(never)]
fn sock_send(fd: i32, data: *const u8, len_in: i32, dst: Option<([u8; 4], u16)>) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if len_in <= 0 {
            return 0;
        }
        let len = len_in as usize;
        if (*s).proto == PROTO_UDP {
            let (dip, dport) = match dst {
                Some(v) => v,
                None => {
                    if !(*s).connected {
                        return -1;
                    }
                    ((*s).peer_ip, (*s).peer_port)
                }
            };
            let n = len.min(1472);
            return if build_udp(s, &dip, dport, data, n) >= 0 {
                n as i32
            } else {
                0
            };
        }
        // TCP: dst form not used by EE client for TCP (send only)
        if (*s).state != TS_ESTABLISHED && (*s).state != TS_CLOSE_WAIT {
            return -1;
        }
        let mut done = 0usize;
        // spin-append while space frees up (bounded)
        let mut spins = 0;
        loop {
            let space = SOCK_BUF - (*s).snd_len;
            if space == 0 {
                if (*s).nonblock {
                    break;
                }
                stack_unlock();
                DelayThread(1000);
                stack_lock();
                spins += 1;
                if spins > 5000 {
                    break;
                }
                continue;
            }
            let n = (len - done).min(space);
            core::ptr::copy_nonoverlapping(
                data.add(done),
                (*s).snd_buf.as_mut_ptr().add((*s).snd_len),
                n,
            );
            (*s).snd_len += n;
            done += n;
            if done >= len {
                break;
            }
            if (*s).nonblock {
                break;
            }
            tcp_flush_send(fd);
            stack_unlock();
            DelayThread(1000);
            stack_lock();
        }
        if done > 0 {
            tcp_flush_send(fd);
        }
        done as i32
    }
}

/// Recv bytes; returns (n, from_ip, from_port). n<0 = would block/error.
#[inline(never)]
fn sock_recv(
    fd: i32,
    out: *mut u8,
    len_in: i32,
    no_wait: bool,
    from_ip: *mut [u8; 4],
    from_port: *mut u16,
) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if len_in <= 0 {
            return 0;
        }
        let want = len_in as usize;
        if (*s).proto == PROTO_UDP {
            let head = (*s).udp_rx_head as usize;
            if (*s).udp_rx_len[head] == 0 {
                return -1;
            }
            let n = ((*s).udp_rx_len[head] as usize).min(want);
            core::ptr::copy_nonoverlapping(
                (*s).udp_rx[head].as_ptr(),
                out,
                n,
            );
            if !from_ip.is_null() {
                *from_ip = (*s).udp_rx_from_ip[head];
            }
            if !from_port.is_null() {
                *from_port = (*s).udp_rx_from_port[head];
            }
            // consume whole datagram (BSD semantics discard rest)
            (*s).udp_rx_len[head] = 0;
            (*s).udp_rx_head = (((head + 1) % 4) as u8);
            return n as i32;
        }
        // TCP stream
        if (*s).rcv_len > 0 {
            let n = (*s).rcv_len.min(want);
            core::ptr::copy_nonoverlapping((*s).rcv_buf.as_ptr(), out, n);
            core::ptr::copy(
                (*s).rcv_buf.as_ptr().add(n),
                (*s).rcv_buf.as_mut_ptr(),
                (*s).rcv_len - n,
            );
            (*s).rcv_len -= n;
            if (*s).state == TS_ESTABLISHED || (*s).state == TS_CLOSE_WAIT {
                tcp_send_ack(s);
            }
            return n as i32;
        }
        if (*s).fin_received || (*s).rst_received || (*s).state == TS_CLOSED {
            return 0;
        }
        let _ = no_wait;
        -1
    }
}

// --- RPC server (ps2ips.c transliteration) ---

static mut RPC_QUEUE: SifRpcDataQueue = SifRpcDataQueue::new();
static mut RPC_SERVER: SifRpcServerData = SifRpcServerData::new();
#[repr(C, align(16))]
struct RpcBuf2048([u8; 2048]);
static mut RPC_BUFFER: RpcBuf2048 = RpcBuf2048([0; 2048]);

#[inline(never)]
fn rpc_queue_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_QUEUE))
}
#[inline(never)]
fn rpc_server_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_SERVER))
}
#[inline(never)]
fn rpc_buffer_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUFFER)) as *mut u8
}

#[inline(always)]
fn pkt_word(buf: *const u8, i: usize) -> i32 {
    unsafe { core::ptr::read_unaligned(buf.add(i * 4) as *const i32) }
}
#[inline(always)]
fn pkt_put_word(buf: *mut u8, i: usize, v: i32) {
    unsafe { core::ptr::write_unaligned(buf.add(i * 4) as *mut i32, v) }
}

#[inline(always)]
fn sockaddr_parse(b: *const u8, ip: *mut [u8; 4], port: *mut u16) {
    unsafe {
        let p = be16(b.add(2));
        *port = p;
        core::ptr::copy_nonoverlapping(b.add(4), (*ip).as_mut_ptr(), 4);
    }
}
#[inline(always)]
fn sockaddr_write(b: *mut u8, ip: &[u8; 4], port: u16) {
    unsafe {
        *b = 16;
        *b.add(1) = 2;
        put16(b.add(2), port);
        core::ptr::copy_nonoverlapping(ip.as_ptr(), b.add(4), 4);
        core::ptr::write_bytes(b.add(8), 0, 8);
    }
}

#[inline(never)]
fn dma_queue(src: *mut u8, dest: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dmat = SifDmaTransfer {
            src,
            dest: dest as *mut u8,
            size,
            attr: 0,
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let id = sceSifSetDma(&mut dmat, 1);
        CpuResumeIntr(state);
        id
    }
}

/// do_recv/do_recvfrom shared body (ps2ips.c transliteration).
#[inline(never)]
fn do_recv_common(buffer: *mut u8, with_from: bool) {
    unsafe {
        let d = inner();
        let socket = pkt_word(buffer, 0);
        let length = pkt_word(buffer, 1);
        let flags = pkt_word(buffer, 2);
        let ee_addr = *(buffer.add(12) as *const *mut c_void) as u32;
        let intr_data = *(buffer.add(16) as *const *mut c_void);
        let no_wait = flags & MSG_DONTWAIT != 0;
        let lb = (*d).lwip_buffer.as_mut_ptr();
        let mut srest: i32;
        if length <= 64 {
            srest = length;
        } else if ee_addr & 0x3F == 0 {
            srest = 0;
        } else {
            srest = ((ee_addr & !0x3F).wrapping_sub(ee_addr) as i32) + 64;
        }
        let s_offset = 64 - srest;
        let recvlen = (BUFF_SIZE as i32).min(length) as usize;
        let mut from_ip = [0u8; 4];
        let mut from_port: u16 = 0;
        let mut rlen: i32;
        // blocking recv: spin (upstream blocks in lwIP)
        loop {
            stack_lock();
            rlen = sock_recv(
                socket,
                lb.add(s_offset as usize),
                recvlen as i32,
                no_wait,
                &mut from_ip,
                &mut from_port,
            );
            if rlen >= 0 || no_wait {
                // keep lock held only for the copy-out staging below
                break;
            }
            stack_unlock();
            DelayThread(1000);
            let closed = {
                let dd = inner();
                socket < 0
                    || socket as usize >= MAX_SOCKETS
                    || !(*dd).socks[socket as usize].used
            };
            if closed {
                stack_lock();
                rlen = -1;
                break;
            }
        }
        if rlen > 0 {
            if with_from {
                // ret_pkt.sockaddr at offset 4
                sockaddr_write(buffer.add(4), &from_ip, from_port);
            }
            if rlen <= 64 {
                srest = rlen;
            }
            let rests = core::ptr::addr_of_mut!((*d).rests);
            if srest > 0 {
                core::ptr::copy_nonoverlapping(lb.add(s_offset as usize), (*rests).sbuffer.as_mut_ptr(), srest as usize);
            }
            let (abuffer, aebuffer, mut asize, mut erest) = if rlen > 64 {
                let ab = ee_addr + srest as u32;
                let ae = (ee_addr + rlen as u32) & !0x3F;
                let asz = (ae.wrapping_sub(ab)) as i32;
                let er = (ee_addr + rlen as u32).wrapping_sub(ae) as i32;
                if er > 0 {
                    core::ptr::copy_nonoverlapping(
                        lb.add(64 + asz as usize),
                        (*rests).ebuffer.as_mut_ptr(),
                        er as usize,
                    );
                }
                (ab, ae, asz, er)
            } else {
                (0u32, 0u32, 0i32, 0i32)
            };
            let mut dma_id = 0;
            if asize > 0 {
                while sceSifDmaStat(dma_id) >= 0 {}
                dma_id = dma_queue(lb.add(64), abuffer as *mut c_void, asize);
            }
            (*rests).ssize = srest;
            (*rests).esize = erest;
            (*rests).sbuf = ee_addr as *mut c_void;
            (*rests).ebuf = aebuffer as *mut c_void;
            let _ = &mut asize;
            let _ = &mut erest;
            while sceSifDmaStat(dma_id) >= 0 {}
            dma_queue(rests as *mut u8, intr_data, core::mem::size_of::<RestsPkt>() as i32);
        }
        stack_unlock();
        pkt_put_word(buffer, 0, rlen);
    }
}

#[inline(never)]
fn do_send_common(buffer: *mut u8, with_to: bool) {
    unsafe {
        let d = inner();
        let socket = pkt_word(buffer, 0);
        let length = pkt_word(buffer, 1);
        let flags = pkt_word(buffer, 2);
        let ee_addr = *(buffer.add(12) as *const *const u8);
        let mut dst_ip = [0u8; 4];
        let mut dst_port: u16 = 0;
        if with_to {
            sockaddr_parse(buffer.add(16), &mut dst_ip, &mut dst_port);
        }
        let malign = pkt_word(buffer, 8 + 4);
        let lb = (*d).lwip_buffer.as_mut_ptr();
        let s_offset = if malign > 0 {
            let off = (64 - malign) as usize;
            core::ptr::copy_nonoverlapping(
                buffer.add(40),
                lb.add(off),
                malign as usize,
            );
            off
        } else {
            64
        };
        let sendlen = (BUFF_SIZE as i32).min(length);
        if sendlen > malign {
            let mut rd: SifRpcReceiveData = core::mem::zeroed();
            sceSifGetOtherData(
                &mut rd,
                ee_addr.add(malign as usize) as *mut c_void,
                lb.add(64) as *mut c_void,
                sendlen - malign,
                0,
            );
        }
        stack_lock();
        let slen = if with_to {
            sock_send(socket, lb.add(s_offset), sendlen, Some((dst_ip, dst_port)))
        } else {
            sock_send(socket, lb.add(s_offset), sendlen, None)
        };
        stack_unlock();
        pkt_put_word(buffer, 0, slen);
    }
}

// --- DNS stub resolver (cmds 19/20/21) ---

/// Outcome of one DNS response parse.
enum DnsOutcome {
    /// A record found: (ip, ttl_secs).
    Answer([u8; 4], u32),
    /// CNAME redirect target (dotted, lowercase-compared later).
    Cname([u8; 256], usize),
    /// Definitive failure (NXDOMAIN / bad response): do not retry.
    NoRetry,
    /// Retryable failure (truncated/timeout handled by caller).
    Retry,
}

/// Read a (possibly compressed) DNS name at `off` into `out`
/// as dotted ASCII (no trailing dot). Returns (bytes_written,
/// offset_after_name_in_original_stream) or None when malformed.
#[inline(never)]
fn dns_read_name(resp: *const u8, len: usize, mut off: usize, out: *mut u8) -> Option<(usize, usize)> {
    unsafe {
        let mut written = 0usize;
        let mut jumped = false;
        let mut end_off = 0usize;
        let mut hops = 0u32;
        loop {
            if off >= len {
                return None;
            }
            let lab = *resp.add(off);
            if lab == 0 {
                if !jumped {
                    end_off = off + 1;
                }
                break;
            }
            if lab & 0xC0 == 0xC0 {
                if off + 1 >= len || jumped {
                    return None;
                }
                let ptr = (((lab & 0x3F) as usize) << 8) | (*resp.add(off + 1) as usize);
                if ptr >= len {
                    return None;
                }
                if written > 0 {
                    if written >= 255 {
                        return None;
                    }
                    *out.add(written) = b'.';
                    written += 1;
                }
                if !jumped {
                    end_off = off + 2;
                }
                jumped = true;
                off = ptr;
                hops += 1;
                if hops > 8 {
                    return None;
                }
                continue;
            }
            if lab & 0xC0 != 0 || lab as usize > 63 {
                return None;
            }
            let ll = lab as usize;
            if off + 1 + ll > len {
                return None;
            }
            if written > 0 {
                if written >= 255 {
                    return None;
                }
                *out.add(written) = b'.';
                written += 1;
            }
            if written + ll > 255 {
                return None;
            }
            core::ptr::copy_nonoverlapping(resp.add(off + 1), out.add(written), ll);
            written += ll;
            off += 1 + ll;
        }
        Some((written, end_off))
    }
}

#[inline(never)]
fn dns_name_eq(a: *const u8, alen: usize, b: *const u8, blen: usize) -> bool {
    if alen != blen {
        return false;
    }
    let mut i = 0;
    while i < alen {
        let mut ca = unsafe { *a.add(i) } as u8;
        let mut cb = unsafe { *b.add(i) } as u8;
        if (b'A'..=b'Z').contains(&ca) {
            ca += 32;
        }
        if (b'A'..=b'Z').contains(&cb) {
            cb += 32;
        }
        if ca != cb {
            return false;
        }
        i += 1;
    }
    true
}

/// Parse one DNS response for an A record of `qname`
/// (following in-packet CNAME chains).
#[inline(never)]
fn dns_parse(resp: *const u8, len: usize, qid: u16, qname: *const u8, qlen: usize) -> DnsOutcome {
    unsafe {
        if len < 12 || be16(resp) != qid {
            return DnsOutcome::Retry;
        }
        let flags = be16(resp.add(2));
        if flags & 0x8000 == 0 {
            return DnsOutcome::Retry;
        }
        let rcode = flags & 0x000F;
        if rcode != 0 {
            return DnsOutcome::NoRetry;
        }
        let qd = be16(resp.add(4)) as usize;
        let an = be16(resp.add(6)) as usize;
        let mut off = 12usize;
        let mut scratch = [0u8; 256];
        let mut k = 0;
        while k < qd {
            match dns_read_name(resp, len, off, scratch.as_mut_ptr()) {
                Some((_, next)) => {
                    off = next + 4;
                }
                None => return DnsOutcome::Retry,
            }
            if off > len {
                return DnsOutcome::Retry;
            }
            k += 1;
        }
        // wanted name buffer (follows CNAME hops)
        let mut wanted = [0u8; 256];
        let mut wlen = core::cmp::min(qlen, 255);
        core::ptr::copy_nonoverlapping(qname, wanted.as_mut_ptr(), wlen);
        let mut i = 0usize;
        let mut guard = 0u32;
        while i < an && guard < 64 {
            guard += 1;
            let (olen, next) = match dns_read_name(resp, len, off, scratch.as_mut_ptr()) {
                Some(v) => v,
                None => return DnsOutcome::Retry,
            };
            off = next;
            if off + 10 > len {
                return DnsOutcome::Retry;
            }
            let rtype = be16(resp.add(off));
            let rclass = be16(resp.add(off + 2));
            let ttl = ((be16(resp.add(off + 4)) as u32) << 16) | be16(resp.add(off + 6)) as u32;
            let rdlen = be16(resp.add(off + 8)) as usize;
            let rdata = off + 10;
            if rdata + rdlen > len {
                return DnsOutcome::Retry;
            }
            let owner_match = dns_name_eq(scratch.as_ptr(), olen, wanted.as_ptr(), wlen);
            if owner_match && rclass == 1 && rtype == 1 && rdlen == 4 {
                let mut ip = [0u8; 4];
                core::ptr::copy_nonoverlapping(resp.add(rdata), ip.as_mut_ptr(), 4);
                return DnsOutcome::Answer(ip, ttl);
            }
            if owner_match && rtype == 5 {
                // CNAME: retarget within this packet, or report hop
                let mut target = [0u8; 256];
                if let Some((tlen, _)) = dns_read_name(resp, len, rdata, target.as_mut_ptr()) {
                    if tlen > 0 && !dns_name_eq(target.as_ptr(), tlen, wanted.as_ptr(), wlen) {
                        wanted = target;
                        wlen = tlen;
                        off = rdata + rdlen;
                        i += 1;
                        continue;
                    }
                }
            }
            off = rdata + rdlen;
            i += 1;
        }
        // No in-packet A: if the first answer was a CNAME to a
        // different name, report the hop to re-query. (The scan
        // above already retargets; reaching here means the A was
        // absent — report NoRetry unless wanted changed.)
        if wlen != qlen || !dns_name_eq(wanted.as_ptr(), wlen, qname, qlen) {
            return DnsOutcome::Cname(wanted, wlen);
        }
        DnsOutcome::NoRetry
    }
}

/// Build a DNS A query for `name` (dotted, no trailing dot
/// required) into `out`; returns packet length or 0 if invalid.
#[inline(never)]
fn dns_build_query(qid: u16, name: *const u8, nlen: usize, out: *mut u8) -> usize {
    unsafe {
        if nlen == 0 || nlen > 255 {
            return 0;
        }
        put16(out, qid);
        put16(out.add(2), 0x0100);
        put16(out.add(4), 1);
        put16(out.add(6), 0);
        put16(out.add(8), 0);
        put16(out.add(10), 0);
        let mut o = 12usize;
        let mut i = 0usize;
        while i < nlen {
            while i < nlen && *name.add(i) == b'.' {
                i += 1;
            }
            if i >= nlen {
                break;
            }
            let start = i;
            while i < nlen && *name.add(i) != b'.' {
                let c = *name.add(i);
                if c == 0 || c <= b' ' {
                    return 0;
                }
                i += 1;
            }
            let ll = i - start;
            if ll == 0 || ll > 63 {
                return 0;
            }
            *out.add(o) = ll as u8;
            o += 1;
            core::ptr::copy_nonoverlapping(name.add(start), out.add(o), ll);
            o += ll;
        }
        if o == 12 {
            return 0;
        }
        *out.add(o) = 0;
        o += 1;
        put16(out.add(o), 1);
        put16(out.add(o + 2), 1);
        o + 4
    }
}

#[inline(never)]
fn dns_parse_ipv4_literal(name: *const u8, nlen: usize, out: *mut u8) -> bool {
    unsafe {
        let mut idx = 0usize;
        let mut part = 0u32;
        let mut digits = 0u32;
        let mut i = 0usize;
        while i < nlen {
            let c = *name.add(i);
            if c == b'.' {
                if digits == 0 || idx >= 3 || part > 255 {
                    return false;
                }
                *out.add(idx) = part as u8;
                idx += 1;
                part = 0;
                digits = 0;
            } else if c.is_ascii_digit() {
                part = part * 10 + (c - b'0') as u32;
                digits += 1;
                if digits > 3 || part > 255 {
                    return false;
                }
            } else {
                return false;
            }
            i += 1;
        }
        if idx != 3 || digits == 0 || part > 255 {
            return false;
        }
        *out.add(3) = part as u8;
        true
    }
}

/// Resolve `name` (dotted) to IPv4. Runs in RPC handler
/// context; the stack lock is taken per socket op and dropped
/// while sleeping between polls.
#[inline(never)]
fn dns_resolve(name: *const u8, nlen: usize) -> Result<[u8; 4], i32> {
    unsafe {
        if nlen == 0 || nlen > 255 {
            return Err(-1);
        }
        // literal dotted-quad fast path (lwIP dns_gethostbyname behavior)
        let mut lit = [0u8; 4];
        if dns_parse_ipv4_literal(name, nlen, lit.as_mut_ptr()) {
            return Ok(lit);
        }
        let d = inner();
        // cache lookup
        stack_lock();
        let now = (*d).tick;
        let mut ci = 0;
        while ci < 4 {
            let e = (*d).dns_cache.as_ptr().add(ci);
            if (*e).used {
                let elen = {
                    let mut n = 0usize;
                    while n < 64 && (*e).name[n] != 0 {
                        n += 1;
                    }
                    n
                };
                if elen == nlen
                    && dns_name_eq((*e).name.as_ptr(), elen, name, nlen)
                    && now.wrapping_sub((*e).inserted) < (*e).ttl_ticks
                {
                    let ip = (*e).ip;
                    stack_unlock();
                    return Ok(ip);
                }
            }
            ci += 1;
        }
        let server0 = (*d).dns[0];
        let server1 = (*d).dns[1];
        stack_unlock();
        let mut servers = [[0u8; 4]; 2];
        servers[0] = server0;
        servers[1] = server1;
        // allocate the query socket once (reused across hops)
        stack_lock();
        let fd = alloc_socket(PROTO_UDP);
        if fd < 0 {
            stack_unlock();
            return Err(-1);
        }
        let _ = sock_bind(fd, [0; 4], 0);
        stack_unlock();
        let mut target = [0u8; 256];
        let mut tlen = core::cmp::min(nlen, 255);
        core::ptr::copy_nonoverlapping(name, target.as_mut_ptr(), tlen);
        let mut result: Result<[u8; 4], i32> = Err(-1);
        let mut done = false;
        let mut sidx = 0usize;
        while sidx < 2 && !done {
            let server = servers[sidx];
            sidx += 1;
            if server == [0; 4] || (sidx == 2 && server == servers[0]) {
                continue;
            }
            let mut hops = 0u32;
            let mut attempt = 0u32;
            while attempt < 2 && !done {
                attempt += 1;
                let qid = ((((*d).tick as u32) << 8) ^ 0xD0A5 ^ ((*d).ip_id as u32)) as u16;
                let mut query = [0u8; 512];
                let qlen = dns_build_query(qid, target.as_ptr(), tlen, query.as_mut_ptr());
                if qlen == 0 {
                    done = true;
                    break;
                }
                stack_lock();
                let _ = sock_send(fd, query.as_ptr(), qlen as i32, Some((server, 53)));
                stack_unlock();
                // poll ~1.5 s
                let mut polls = 0u32;
                let mut packet_done = false;
                while polls < 150 && !packet_done {
                    DelayThread(10_000);
                    let mut from_ip = [0u8; 4];
                    let mut from_port: u16 = 0;
                    let lb = (*d).lwip_buffer.as_mut_ptr();
                    stack_lock();
                    let n = sock_recv(fd, lb.add(64), 1024, true, &mut from_ip, &mut from_port);
                    stack_unlock();
                    if n <= 0 {
                        polls += 1;
                        continue;
                    }
                    if from_ip != server || from_port != 53 {
                        polls += 1;
                        continue;
                    }
                    match dns_parse(lb.add(64), n as usize, qid, target.as_ptr(), tlen) {
                        DnsOutcome::Answer(ip, ttl) => {
                            // cache insert (hash by name bytes)
                            let mut h: usize = 0;
                            let mut k = 0usize;
                            while k < tlen {
                                h += *target.as_ptr().add(k) as usize;
                                k += 1;
                            }
                            stack_lock();
                            let e = (*d).dns_cache.as_mut_ptr().add(h % 4);
                            (*e).used = true;
                            (*e).name = [0; 64];
                            let cn = core::cmp::min(tlen, 63);
                            core::ptr::copy_nonoverlapping(target.as_ptr(), (*e).name.as_mut_ptr(), cn);
                            (*e).ip = ip;
                            (*e).inserted = (*d).tick;
                            let ttl_capped = core::cmp::min(ttl, 3600);
                            (*e).ttl_ticks = ttl_capped.saturating_mul(20).max(20);
                            stack_unlock();
                            result = Ok(ip);
                            done = true;
                            packet_done = true;
                        }
                        DnsOutcome::Cname(newt, newlen) => {
                            if hops >= 3 || newlen == 0 {
                                done = true;
                            } else {
                                hops += 1;
                                target = newt;
                                tlen = newlen;
                            }
                            packet_done = true;
                        }
                        DnsOutcome::NoRetry => {
                            done = true;
                            packet_done = true;
                        }
                        DnsOutcome::Retry => {
                            polls += 1;
                        }
                    }
                }
                if done {
                    break;
                }
                // timeout: next attempt (resend), then next server
            }
            if hops > 0 && !done {
                // CNAME hop exhausted retries on this server: stop
                break;
            }
        }
        stack_lock();
        let _ = sock_close_fd(fd);
        stack_unlock();
        result
    }
}

extern "C" fn rpc_handler(command: i32, buffer: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let d = inner();
        let buf = buffer as *mut u8;
        match command {
            1 => {
                // ACCEPT: cmd_pkt { socket }
                let fd = pkt_word(buf, 0);
                // blocking accept (spin outside lock)
                let mut newfd = -1i32;
                let mut peer_ip = [0u8; 4];
                let mut peer_port: u16 = 0;
                loop {
                    stack_lock();
                    let mut i = 0;
                    while i < MAX_SOCKETS {
                        let s = (*d).socks.as_mut_ptr().add(i);
                        if (*s).used
                            && (*s).accept_fd == fd
                            && ((*s).state == TS_ESTABLISHED || (*s).state == TS_SYN_RECEIVED)
                        {
                            newfd = i as i32;
                            peer_ip = (*s).peer_ip;
                            peer_port = (*s).peer_port;
                            (*s).accept_fd = -1;
                            break;
                        }
                        i += 1;
                    }
                    stack_unlock();
                    if newfd >= 0 {
                        break;
                    }
                    let valid = fd >= 0
                        && (fd as usize) < MAX_SOCKETS
                        && (*d).socks[fd as usize].used
                        && (*d).socks[fd as usize].state == TS_LISTEN;
                    if !valid {
                        break;
                    }
                    DelayThread(1000);
                }
                pkt_put_word(buf, 0, newfd);
                if newfd >= 0 {
                    sockaddr_write(buf.add(4), &peer_ip, peer_port);
                    pkt_put_word(buf, 5, 16);
                }
            }
            2 => {
                // BIND: cmd_pkt { socket, sockaddr, len }
                let fd = pkt_word(buf, 0);
                let mut ip = [0u8; 4];
                let mut port: u16 = 0;
                sockaddr_parse(buf.add(4), &mut ip, &mut port);
                stack_lock();
                let r = sock_bind(fd, ip, port);
                stack_unlock();
                pkt_put_word(buf, 0, r);
            }
            3 => {
                let fd = pkt_word(buf, 0);
                stack_lock();
                let r = sock_close_fd(fd);
                stack_unlock();
                pkt_put_word(buf, 0, r);
            }
            4 => {
                // CONNECT
                let fd = pkt_word(buf, 0);
                let mut ip = [0u8; 4];
                let mut port: u16 = 0;
                sockaddr_parse(buf.add(4), &mut ip, &mut port);
                stack_lock();
                let r = sock_connect(fd, ip, port);
                stack_unlock();
                pkt_put_word(buf, 0, r);
            }
            5 => {
                // LISTEN { s, backlog }
                let fd = pkt_word(buf, 0);
                stack_lock();
                let r = if fd >= 0
                    && (fd as usize) < MAX_SOCKETS
                    && (*d).socks[fd as usize].used
                    && (*d).socks[fd as usize].proto == PROTO_TCP
                {
                    (*d).socks[fd as usize].state = TS_LISTEN;
                    (*d).socks[fd as usize].accept_fd = -1;
                    0
                } else {
                    -1
                };
                stack_unlock();
                pkt_put_word(buf, 0, r);
            }
            6 => do_recv_common(buf, false),
            7 => do_recv_common(buf, true),
            8 => do_send_common(buf, false),
            9 => do_send_common(buf, true),
            10 => {
                // SOCKET { domain, type, protocol }
                let typ = pkt_word(buf, 1);
                stack_lock();
                let fd = alloc_socket(if typ == 2 { PROTO_UDP } else { PROTO_TCP });
                stack_unlock();
                pkt_put_word(buf, 0, fd);
            }
            11 => {
                // SETCONFIG (t_ip_info wire, 32 bytes)
                core::ptr::copy_nonoverlapping(buf, (*d).iface.as_mut_ptr(), 4);
                core::ptr::copy_nonoverlapping(buf.add(4), (*d).ip.as_mut_ptr(), 4);
                core::ptr::copy_nonoverlapping(buf.add(8), (*d).netmask.as_mut_ptr(), 4);
                core::ptr::copy_nonoverlapping(buf.add(12), (*d).gateway.as_mut_ptr(), 4);
                (*d).dhcp_enabled = pkt_word(buf, 4) as u32;
                (*d).dhcp_status = pkt_word(buf, 5) as u32;
                pkt_put_word(buf, 0, 0);
            }
            12 => {
                // GETCONFIG
                core::ptr::copy_nonoverlapping((*d).iface.as_ptr(), buf, 4);
                core::ptr::copy_nonoverlapping((*d).ip.as_ptr(), buf.add(4), 4);
                core::ptr::copy_nonoverlapping((*d).netmask.as_ptr(), buf.add(8), 4);
                core::ptr::copy_nonoverlapping((*d).gateway.as_ptr(), buf.add(12), 4);
                pkt_put_word(buf, 4, (*d).dhcp_enabled as i32);
                pkt_put_word(buf, 5, (*d).dhcp_status as i32);
                core::ptr::copy_nonoverlapping((*d).hw_addr.as_ptr(), buf.add(24), 8);
            }
            13 => {
                // SELECT (poll-once with bounded wait)
                do_select(buf);
            }
            14 => {
                // IOCTL { s/result, cmd, argp, value }
                let fd = pkt_word(buf, 0);
                let cmd = pkt_word(buf, 1) as u32;
                let value = pkt_word(buf, 3);
                let r = do_ioctl(fd, cmd, value, buf);
                pkt_put_word(buf, 0, r);
            }
            15 | 16 => {
                // GETSOCKNAME / GETPEERNAME
                let fd = pkt_word(buf, 0);
                stack_lock();
                let (r, ip, port) = getsock_endpoint(fd, command == 16);
                stack_unlock();
                pkt_put_word(buf, 0, r);
                if r >= 0 {
                    sockaddr_write(buf.add(4), &ip, port);
                    pkt_put_word(buf, 5, 16);
                }
            }
            17 => {
                // GETSOCKOPT { s, level, optname } -> { result, optlen, buffer[128] }
                let _level = pkt_word(buf, 1);
                let optname = pkt_word(buf, 2);
                let (r, val) = sock_opt_get(pkt_word(buf, 0), optname);
                pkt_put_word(buf, 0, r);
                pkt_put_word(buf, 1, 4);
                core::ptr::write_unaligned(buf.add(8) as *mut i32, val);
            }
            18 => {
                // SETSOCKOPT { s, level, optname, optlen, buffer[128] }
                pkt_put_word(buf, 0, 0);
            }
            19 => {
                // GETHOSTBYNAME { hostname[256] } ->
                // gethostbyname_res_pkt { result, addrtype, length, addr }
                let mut nlen = 0usize;
                while nlen < 256 && *buf.add(nlen) != 0 {
                    nlen += 1;
                }
                match dns_resolve(buf, nlen) {
                    Ok(ip) => {
                        pkt_put_word(buf, 0, 0);
                        // word1: h_addrtype (AF_INET=2) low, h_length (4) high
                        pkt_put_word(buf, 1, (4 << 16) | 2);
                        core::ptr::copy_nonoverlapping(ip.as_ptr(), buf.add(8), 4);
                    }
                    Err(_) => {
                        pkt_put_word(buf, 0, -1);
                    }
                }
            }
            20 => {
                // DNS_SETSERVER { dnsserver[4], numdns u8 }
                let numdns = *buf.add(4) as usize;
                if numdns < 2 {
                    core::ptr::copy_nonoverlapping(buf, (*d).dns[numdns].as_mut_ptr(), 4);
                }
            }
            21 => {
                // DNS_GETSERVER { numdns u8 } -> { dnsserver[4] }
                let numdns = *buf as usize;
                let ip = if numdns < 2 {
                    (*d).dns[numdns]
                } else {
                    [0; 4]
                };
                core::ptr::copy_nonoverlapping(ip.as_ptr(), buf, 4);
            }
            _ => {}
        }
        buffer
    }
}

#[inline(never)]
fn getsock_endpoint(fd: i32, peer: bool) -> (i32, [u8; 4], u16) {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return (-1, [0; 4], 0);
        }
        let s = (*d).socks.as_ptr().add(fd as usize);
        if peer {
            ((*s).peer_ip, (*s).peer_port, 0).2;
            (0, (*s).peer_ip, (*s).peer_port)
        } else {
            (0, (*s).local_ip, (*s).local_port)
        }
    }
}

#[inline(never)]
fn sock_opt_get(_fd: i32, optname: i32) -> (i32, i32) {
    match optname {
        2 | 3 => (0, 8192), // SO_RCVBUF / SO_SNDBUF
        4 => (0, 0),        // SO_ERROR
        _ => (0, 0),
    }
}

#[inline(never)]
fn do_ioctl(fd: i32, cmd: u32, value: i32, buf: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || fd as usize >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        match cmd {
            0x8004_667E => {
                // FIONBIO
                (*s).nonblock = value != 0;
                0
            }
            0x4004_667F => {
                // FIONREAD
                let n = if (*s).proto == PROTO_UDP {
                    let h = (*s).udp_rx_head as usize;
                    (*s).udp_rx_len[h] as i32
                } else {
                    (*s).rcv_len as i32
                };
                pkt_put_word(buf, 3, n);
                0
            }
            _ => 0,
        }
    }
}

#[inline(never)]
fn select_check_set(
    set_ptr: *const c_void,
    bits: *mut u8,
    is_write: bool,
    maxfd: i32,
) -> i32 {
    unsafe {
        let d = inner();
        if set_ptr.is_null() {
            let mut zi = 0;
            while zi < 16 {
                *bits.add(zi) = 0;
                zi += 1;
            }
            return 0;
        }
        let mut out = [0u8; 16];
        let mut ready = 0i32;
        let mut fd = 0i32;
        while fd <= maxfd && fd < 128 {
            let bit = (*bits.add(fd as usize / 8) >> (fd as usize % 8)) & 1;
            if bit != 0 && (fd as usize) < MAX_SOCKETS && (*d).socks[fd as usize].used {
                let s = (*d).socks.as_ptr().add(fd as usize);
                let r = if is_write {
                    (*s).proto == PROTO_UDP
                        || (*s).state == TS_ESTABLISHED
                        || (*s).state == TS_CLOSE_WAIT
                } else {
                    (*s).rcv_len > 0
                        || (*s).fin_received
                        || ((*s).proto == PROTO_UDP
                            && (*s).udp_rx_len[(*s).udp_rx_head as usize] > 0)
                        || (*s).state == TS_SYN_RECEIVED
                };
                if r {
                    out[fd as usize / 8] |= 1 << (fd as usize % 8);
                    ready += 1;
                }
            }
            fd += 1;
        }
        core::ptr::copy_nonoverlapping(out.as_ptr(), bits, 16);
        ready
    }
}

#[inline(never)]
fn do_select(buf: *mut u8) {
    unsafe {
        let maxfd = pkt_word(buf, 0);
        let timeout_p = *(buf.add(4) as *const *const c_void);
        let sec = pkt_word(buf, 2);
        let usec = pkt_word(buf, 3);
        let readset_p = *(buf.add(16) as *const *const c_void);
        let writeset_p = *(buf.add(20) as *const *const c_void);
        let exceptset_p = *(buf.add(24) as *const *const c_void);
        let readset = buf.add(28);
        let writeset = buf.add(44);
        let exceptset = buf.add(60);
        let deadline_ms: i64 = if timeout_p.is_null() {
            -1
        } else {
            (sec as i64) * 1000 + (usec as i64) / 1000
        };
        let mut waited: i64 = 0;
        loop {
            stack_lock();
            let mut ready = 0i32;
            ready += select_check_set(readset_p, readset, false, maxfd);
            ready += select_check_set(writeset_p, writeset, true, maxfd);
            ready += select_check_set(exceptset_p, exceptset, false, maxfd);
            stack_unlock();
            if ready > 0 || deadline_ms == 0 {
                pkt_put_word(buf, 0, ready);
                pkt_put_word(buf, 2, 0);
                pkt_put_word(buf, 3, 0);
                return;
            }
            if deadline_ms > 0 && waited >= deadline_ms {
                pkt_put_word(buf, 0, 0);
                return;
            }
            DelayThread(1000);
            waited += 1;
        }
    }
}

// --- timer thread (retransmissions) ---

extern "C" fn timer_thread(_arg: *mut c_void) {
    loop {
        unsafe {
            DelayThread(50_000);
            let d = inner();
            (*d).tick += 1;
            if (*d).lock_sema < 0 {
                continue;
            }
            stack_lock();
            let mut i = 0;
            while i < MAX_SOCKETS {
                timer_tick_socket(i);
                i += 1;
            }
            stack_unlock();
        }
    }
}

#[inline(never)]
fn timer_tick_socket(i: usize) {
    unsafe {
        let d = inner();
        {
                let s = (*d).socks.as_mut_ptr().add(i);
                if !(*s).used || (*s).proto != PROTO_TCP {
                    return;
                }
                match (*s).state {
                    TS_SYN_SENT => {
                        if (*d).tick.wrapping_sub((*s).syn_tick) >= 20 {
                            (*s).syn_tick = (*d).tick;
                            tcp_send_segment(s, TCP_SYN, (*s).snd_una, core::ptr::null(), 0);
                        }
                    }
                    TS_SYN_RECEIVED => {
                        if (*d).tick.wrapping_sub((*s).syn_tick) >= 20 {
                            (*s).syn_tick = (*d).tick;
                            tcp_send_segment(s, TCP_SYN | TCP_ACK, (*s).snd_una, core::ptr::null(), 0);
                        }
                    }
                    TS_ESTABLISHED | TS_CLOSE_WAIT => {
                        if (*s).snd_len > 0
                            && (*d).tick.wrapping_sub((*s).last_tick) >= 4
                        {
                            // retransmit from snd_una
                            let off = (*s).snd_nxt.wrapping_sub((*s).snd_len as u32);
                            let una_off = (*s).snd_una.wrapping_sub(off) as usize;
                            let avail = (*s).snd_len - una_off.min((*s).snd_len);
                            if avail > 0 {
                                let n = avail.min(TCP_MSS);
                                tcp_send_segment(
                                    s,
                                    TCP_ACK | TCP_PSH,
                                    (*s).snd_una,
                                    (*s).snd_buf.as_ptr().add(una_off),
                                    n,
                                );
                                (*s).last_tick = (*d).tick;
                            }
                        }
                    }
                    _ => {}
                }
        }
    }
}

// --- smap modular hooks ---

extern "C" fn hook_tx_next(payload: *mut *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        loop {
            let slot = (*d).tx_queue.as_ptr().add((*d).tx_head);
            if (*slot).used {
                *payload = (*slot).buf.as_ptr() as *mut c_void;
                return (*slot).len as i32;
            }
            break;
        }
    }
    0
}

extern "C" fn hook_tx_deq(_data: *mut *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let slot = (*d).tx_queue.as_mut_ptr().add((*d).tx_head);
        if (*slot).used {
            (*slot).used = false;
            (*d).tx_head = ((*d).tx_head + 1) % TX_SLOTS;
            return 1;
        }
    }
    0
}

extern "C" fn hook_stack_alloc_rx_packet(_length: u16, payload: *mut *mut c_void) -> *mut c_void {
    unsafe {
        let d = inner();
        let mut i = 0;
        while i < RX_SLOTS {
            let slot = (*d).rx_pool.as_mut_ptr().add(i);
            if !(*slot).used {
                (*slot).used = true;
                (*slot).len = 0;
                *payload = (*slot).buf.as_mut_ptr() as *mut c_void;
                return slot as *mut c_void;
            }
            i += 1;
        }
    }
    core::ptr::null_mut()
}

extern "C" fn hook_enq_rx_packet(pbuf: *mut c_void) -> i32 {
    unsafe {
        let slot = pbuf as *mut RxSlot;
        if slot.is_null() {
            return 0;
        }
        // derive true length from IP total-length field
        let frame = (*slot).buf.as_ptr();
        let mut frame_len = FRAME_SIZE;
        if be16(frame.add(12)) == 0x0800 && (*slot).len > 14 + 20 {
            let tl = be16(frame.add(16)) as usize;
            if tl >= 20 {
                frame_len = 14 + tl;
            }
        }
        stack_lock();
        input_frame(frame, frame_len);
        (*slot).used = false;
        stack_unlock();
    }
    1
}

extern "C" fn hook_link_up() -> i32 {
    1
}

extern "C" fn hook_link_down() -> i32 {
    1
}

static PS2IPS_HOOKS: SmapModularHookTable = SmapModularHookTable {
    version: 1,
    tx_packet_next: Some(hook_tx_next),
    tx_packet_deq: Some(hook_tx_deq),
    link_state_down: Some(hook_link_down),
    link_state_up: Some(hook_link_up),
    stack_alloc_rx_packet: Some(hook_stack_alloc_rx_packet),
    enq_rx_packet: Some(hook_enq_rx_packet),
};

extern "C" fn rpc_thread(_arg: *mut c_void) {
    unsafe {
        sceSifInitRpc(0);
        let qd = rpc_queue_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = rpc_handler;
        sceSifRegisterRpc(
            rpc_server_ptr(),
            PS2IP_IRX,
            f,
            rpc_buffer_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
    }
}

// --- ps2ip v2.6 IOP export table (lwip_* socket surface) ---
//
// Upstream tcpip/tcpip exports the lwIP socket API for IOP
// consumers (udptty, http, netfs, smbman). This port exposes
// the same table over the crate's own stack: socket-family
// calls map onto the same primitives as the EE RPC server.
// lwIP-internal slots (pbuf_*, netif_*, etharp_output,
// tcpip_input, ps2ip_input) are `_retonly` stubs — our SMAP
// coupling uses the modular hook table instead of lwIP
// pbufs, and no in-tree consumer outside the excluded
// tcpip glue needs them; `tcpip_callback` runs the callback
// synchronously (no tcpip thread in this port). Deviations
// in `lwip_shutdown`: write-side sends FIN like `close` does
// for ESTABLISHED; read-side marks `fin_received`.

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `ps2ip` table slot 2 (`_exit`): module shutdown hook.
#[no_mangle]
pub extern "C" fn _exit() -> i32 {
    0
}

// `struct sockaddr_in` (16 bytes, IOP user layout).
#[inline(never)]
fn sockaddr_in_parse(b: *const u8, ip: *mut [u8; 4], port: *mut u16) {
    unsafe {
        *port = be16(b.add(2));
        core::ptr::copy_nonoverlapping(b.add(4), (*ip).as_mut_ptr(), 4);
    }
}

#[inline(never)]
fn sockaddr_in_write(b: *mut u8, ip: &[u8; 4], port: u16) {
    unsafe {
        core::ptr::write_unaligned(b as *mut u16, 2); // AF_INET
        put16(b.add(2), port);
        core::ptr::copy_nonoverlapping(ip.as_ptr(), b.add(4), 4);
        core::ptr::write_bytes(b.add(8), 0, 8);
    }
}

#[inline(never)]
fn recv_blocking(
    fd: i32,
    out: *mut u8,
    len: i32,
    flags: u32,
    from_ip: *mut [u8; 4],
    from_port: *mut u16,
) -> i32 {
    let no_wait = flags as i32 & MSG_DONTWAIT != 0;
    unsafe {
        let nonblock = {
            let d = inner();
            fd >= 0 && (fd as usize) < MAX_SOCKETS && (*d).socks[fd as usize].nonblock
        };
        loop {
            stack_lock();
            let r = sock_recv(fd, out, len, no_wait, from_ip, from_port);
            stack_unlock();
            if r >= 0 || no_wait || nonblock {
                return r;
            }
            let closed = {
                let d = inner();
                fd < 0
                    || (fd as usize) >= MAX_SOCKETS
                    || !(*d).socks[fd as usize].used
            };
            if closed {
                return -1;
            }
            DelayThread(1000);
        }
    }
}

#[inline(never)]
fn accept_blocking(fd: i32) -> (i32, [u8; 4], u16) {
    unsafe {
        let d = inner();
        loop {
            stack_lock();
            let mut newfd = -1i32;
            let mut peer_ip = [0u8; 4];
            let mut peer_port: u16 = 0;
            let mut i = 0;
            while i < MAX_SOCKETS {
                let s = (*d).socks.as_mut_ptr().add(i);
                if (*s).used
                    && (*s).accept_fd == fd
                    && ((*s).state == TS_ESTABLISHED || (*s).state == TS_SYN_RECEIVED)
                {
                    newfd = i as i32;
                    peer_ip = (*s).peer_ip;
                    peer_port = (*s).peer_port;
                    (*s).accept_fd = -1;
                    break;
                }
                i += 1;
            }
            stack_unlock();
            if newfd >= 0 {
                return (newfd, peer_ip, peer_port);
            }
            let valid = fd >= 0
                && (fd as usize) < MAX_SOCKETS
                && (*d).socks[fd as usize].used
                && (*d).socks[fd as usize].state == TS_LISTEN;
            if !valid {
                return (-1, peer_ip, peer_port);
            }
            DelayThread(1000);
        }
    }
}

/// `lwip_socket` (ps2ip export 13).
#[no_mangle]
pub extern "C" fn lwip_socket(domain: i32, typ: i32, _protocol: i32) -> i32 {
    if domain != 2 {
        return -1; // AF_INET only
    }
    stack_lock();
    let fd = alloc_socket(if typ == 2 { PROTO_UDP } else { PROTO_TCP });
    stack_unlock();
    fd
}

/// `lwip_bind` (export 5).
#[no_mangle]
pub extern "C" fn lwip_bind(fd: i32, name: *const u8, _namelen: i32) -> i32 {
    let mut ip = [0u8; 4];
    let mut port: u16 = 0;
    sockaddr_in_parse(name, &mut ip, &mut port);
    stack_lock();
    let r = sock_bind(fd, ip, port);
    stack_unlock();
    r
}

/// `lwip_close` (export 6).
#[no_mangle]
pub extern "C" fn lwip_close(fd: i32) -> i32 {
    stack_lock();
    let r = sock_close_fd(fd);
    stack_unlock();
    r
}

/// `lwip_connect` (export 7).
#[no_mangle]
pub extern "C" fn lwip_connect(fd: i32, name: *const u8, _namelen: i32) -> i32 {
    let mut ip = [0u8; 4];
    let mut port: u16 = 0;
    sockaddr_in_parse(name, &mut ip, &mut port);
    stack_lock();
    let r = sock_connect(fd, ip, port);
    stack_unlock();
    r
}

/// `lwip_listen` (export 8).
#[no_mangle]
pub extern "C" fn lwip_listen(fd: i32, _backlog: i32) -> i32 {
    unsafe {
        let d = inner();
        stack_lock();
        let r = if fd >= 0
            && (fd as usize) < MAX_SOCKETS
            && (*d).socks[fd as usize].used
            && (*d).socks[fd as usize].proto == PROTO_TCP
        {
            (*d).socks[fd as usize].state = TS_LISTEN;
            (*d).socks[fd as usize].accept_fd = -1;
            0
        } else {
            -1
        };
        stack_unlock();
        r
    }
}

/// `lwip_accept` (export 4).
#[no_mangle]
pub extern "C" fn lwip_accept(fd: i32, addr: *mut u8, addrlen: *mut i32) -> i32 {
    let (newfd, ip, port) = accept_blocking(fd);
    if newfd >= 0 {
        if !addr.is_null() {
            sockaddr_in_write(addr, &ip, port);
        }
        if !addrlen.is_null() {
            unsafe {
                *addrlen = 16;
            }
        }
    }
    newfd
}

/// `lwip_recv` (export 9).
#[no_mangle]
pub extern "C" fn lwip_recv(fd: i32, mem: *mut u8, len: i32, flags: u32) -> i32 {
    recv_blocking(fd, mem, len, flags, core::ptr::null_mut(), core::ptr::null_mut())
}

/// `lwip_recvfrom` (export 10).
#[no_mangle]
pub extern "C" fn lwip_recvfrom(
    fd: i32,
    mem: *mut u8,
    len: i32,
    flags: u32,
    from: *mut u8,
    fromlen: *mut i32,
) -> i32 {
    let mut ip = [0u8; 4];
    let mut port: u16 = 0;
    let r = recv_blocking(fd, mem, len, flags, &mut ip, &mut port);
    if r > 0 && !from.is_null() {
        sockaddr_in_write(from, &ip, port);
        if !fromlen.is_null() {
            unsafe {
                *fromlen = 16;
            }
        }
    }
    r
}

/// `lwip_send` (export 11).
#[no_mangle]
pub extern "C" fn lwip_send(fd: i32, dataptr: *const u8, size: i32, _flags: u32) -> i32 {
    stack_lock();
    let r = sock_send(fd, dataptr, size, None);
    stack_unlock();
    r
}

/// `lwip_sendto` (export 12).
#[no_mangle]
pub extern "C" fn lwip_sendto(
    fd: i32,
    dataptr: *const u8,
    size: i32,
    _flags: u32,
    to: *const u8,
    _tolen: i32,
) -> i32 {
    let mut ip = [0u8; 4];
    let mut port: u16 = 0;
    sockaddr_in_parse(to, &mut ip, &mut port);
    stack_lock();
    let r = sock_send(fd, dataptr, size, Some((ip, port)));
    stack_unlock();
    r
}

/// `lwip_select` (export 14); `struct timeval { i32 sec, i32 usec }`.
#[no_mangle]
pub extern "C" fn lwip_select(
    maxfdp1: i32,
    readset: *mut u8,
    writeset: *mut u8,
    exceptset: *mut u8,
    timeout: *mut i32,
) -> i32 {
    let dummy: u8 = 0;
    let deadline_ms: i64 = if timeout.is_null() {
        -1
    } else {
        unsafe { (*timeout as i64) * 1000 + (*timeout.add(1) as i64) / 1000 }
    };
    let mut waited: i64 = 0;
    loop {
        stack_lock();
        let mut ready = 0i32;
        if !readset.is_null() {
            ready += select_check_set(&dummy as *const u8 as *const c_void, readset, false, maxfdp1 - 1);
        }
        if !writeset.is_null() {
            ready += select_check_set(&dummy as *const u8 as *const c_void, writeset, true, maxfdp1 - 1);
        }
        if !exceptset.is_null() {
            ready += select_check_set(&dummy as *const u8 as *const c_void, exceptset, false, maxfdp1 - 1);
        }
        stack_unlock();
        if ready > 0 || deadline_ms == 0 {
            return ready;
        }
        if deadline_ms > 0 && waited >= deadline_ms {
            if !timeout.is_null() {
                unsafe {
                    *timeout = 0;
                    *timeout.add(1) = 0;
                }
            }
            return 0;
        }
        unsafe {
            DelayThread(1000);
        }
        waited += 1;
    }
}

/// `lwip_ioctl` (export 15): FIONBIO / FIONREAD subsets.
#[no_mangle]
pub extern "C" fn lwip_ioctl(fd: i32, cmd: i32, argp: *mut i32) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || (fd as usize) >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if cmd == 0x8004_667Eu32.cast_signed() {
            // FIONBIO
            (*s).nonblock = !argp.is_null() && *argp != 0;
            0
        } else if cmd == 0x4004_667F {
            // FIONREAD
            let n = if (*s).proto == PROTO_UDP {
                let h = (*s).udp_rx_head as usize;
                (*s).udp_rx_len[h] as i32
            } else {
                (*s).rcv_len as i32
            };
            if !argp.is_null() {
                *argp = n;
            }
            0
        } else {
            0
        }
    }
}

/// `lwip_getpeername` (export 16) / `lwip_getsockname` (17).
#[no_mangle]
pub extern "C" fn lwip_getpeername(fd: i32, name: *mut u8, namelen: *mut i32) -> i32 {
    getsockname_common(fd, true, name, namelen)
}

/// `lwip_getsockname` (export 17).
#[no_mangle]
pub extern "C" fn lwip_getsockname(fd: i32, name: *mut u8, namelen: *mut i32) -> i32 {
    getsockname_common(fd, false, name, namelen)
}

#[inline(never)]
fn getsockname_common(fd: i32, peer: bool, name: *mut u8, namelen: *mut i32) -> i32 {
    stack_lock();
    let (r, ip, port) = getsock_endpoint(fd, peer);
    stack_unlock();
    if r >= 0 {
        if !name.is_null() {
            sockaddr_in_write(name, &ip, port);
        }
        if !namelen.is_null() {
            unsafe {
                *namelen = 16;
            }
        }
    }
    r
}

/// `lwip_getsockopt` (export 18).
#[no_mangle]
pub extern "C" fn lwip_getsockopt(
    fd: i32,
    _level: i32,
    optname: i32,
    optval: *mut u8,
    optlen: *mut i32,
) -> i32 {
    let (r, val) = sock_opt_get(fd, optname);
    if r >= 0 && !optval.is_null() {
        unsafe {
            core::ptr::write_unaligned(optval as *mut i32, val);
        }
    }
    if !optlen.is_null() {
        unsafe {
            *optlen = 4;
        }
    }
    r
}

/// `lwip_setsockopt` (export 19): accepted, not stored
/// (same stub behaviour as the EE RPC setsockopt).
#[no_mangle]
pub extern "C" fn lwip_setsockopt(
    _fd: i32,
    _level: i32,
    _optname: i32,
    _optval: *const u8,
    _optlen: i32,
) -> i32 {
    0
}

/// `ps2ip_setconfig` (export 20); `t_ip_info` wire layout
/// shared with the EE RPC (32 bytes).
#[no_mangle]
pub extern "C" fn ps2ip_setconfig(ip_info: *const u8) -> i32 {
    unsafe {
        let d = inner();
        stack_lock();
        core::ptr::copy_nonoverlapping(ip_info, (*d).iface.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(ip_info.add(4), (*d).ip.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(ip_info.add(8), (*d).netmask.as_mut_ptr(), 4);
        core::ptr::copy_nonoverlapping(ip_info.add(12), (*d).gateway.as_mut_ptr(), 4);
        (*d).dhcp_enabled = core::ptr::read_unaligned(ip_info.add(16) as *const u32);
        (*d).dhcp_status = core::ptr::read_unaligned(ip_info.add(20) as *const u32);
        stack_unlock();
    }
    0
}

/// `ps2ip_getconfig` (export 21).
#[no_mangle]
pub extern "C" fn ps2ip_getconfig(netif_name: *mut u8, ip_info: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        stack_lock();
        if !netif_name.is_null() {
            // iface holds the 4-byte tag; the name is a
            // NUL-terminated string in this wire format.
            core::ptr::copy_nonoverlapping((*d).iface.as_ptr(), netif_name, 4);
            *netif_name.add(4) = 0;
        }
        core::ptr::copy_nonoverlapping((*d).iface.as_ptr(), ip_info, 4);
        core::ptr::copy_nonoverlapping((*d).ip.as_ptr(), ip_info.add(4), 4);
        core::ptr::copy_nonoverlapping((*d).netmask.as_ptr(), ip_info.add(8), 4);
        core::ptr::copy_nonoverlapping((*d).gateway.as_ptr(), ip_info.add(12), 4);
        core::ptr::write_unaligned(ip_info.add(16) as *mut u32, (*d).dhcp_enabled);
        core::ptr::write_unaligned(ip_info.add(20) as *mut u32, (*d).dhcp_status);
        core::ptr::copy_nonoverlapping((*d).hw_addr.as_ptr(), ip_info.add(24), 8);
        stack_unlock();
    }
    0
}

/// `ipaddr_addr` (export 24): dotted-quad string to the
/// network-order u32 used in `sin_addr.s_addr` memory.
#[no_mangle]
pub extern "C" fn ipaddr_addr(cp: *const u8) -> u32 {
    let mut ip = [0u8; 4];
    if ip4addr_aton(cp, ip.as_mut_ptr()) == 0 {
        return 0xFFFF_FFFF;
    }
    (ip[0] as u32) | ((ip[1] as u32) << 8) | ((ip[2] as u32) << 16) | ((ip[3] as u32) << 24)
}

/// `ip4addr_aton` (export 43): dotted-quad to 4 raw bytes.
#[no_mangle]
pub extern "C" fn ip4addr_aton(cp: *const u8, addr: *mut u8) -> i32 {
    unsafe {
        let mut p = cp;
        let mut part = 0u32;
        let mut np = 0usize;
        loop {
            let c = *p;
            if c >= b'0' && c <= b'9' {
                part = part * 10 + (c - b'0') as u32;
                if part > 255 {
                    return 0;
                }
                p = p.add(1);
            } else if c == b'.' {
                if np >= 3 {
                    return 0;
                }
                *addr.add(np) = part as u8;
                np += 1;
                part = 0;
                p = p.add(1);
            } else if c == 0 {
                if np != 3 {
                    return 0;
                }
                *addr.add(3) = part as u8;
                return 1;
            } else {
                return 0;
            }
        }
    }
}

static mut NTOA_BUF: [u8; 16] = [0; 16];

#[inline(never)]
fn ntoa_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(NTOA_BUF) as *mut u8)
}

/// `ip4addr_ntoa_r` (export 45).
#[no_mangle]
pub extern "C" fn ip4addr_ntoa_r(addr: *const u8, buf: *mut u8, buflen: i32) -> *mut u8 {
    if buf.is_null() || buflen <= 0 {
        return core::ptr::null_mut();
    }
    unsafe {
        let mut w = buf;
        let mut left = buflen as usize;
        let mut i = 0;
        while i < 4 {
            let mut v = *addr.add(i) as u32;
            let mut digits = [0u8; 3];
            let mut dn = 0usize;
            if v == 0 {
                digits[0] = b'0';
                dn = 1;
            } else {
                let mut rev = [0u8; 3];
                let mut rn = 0usize;
                while v > 0 {
                    rev[rn] = b'0' + (v % 10) as u8;
                    rn += 1;
                    v /= 10;
                }
                while rn > 0 {
                    rn -= 1;
                    digits[dn] = rev[rn];
                    dn += 1;
                }
            }
            let mut k = 0;
            while k < dn {
                if left <= 1 {
                    break;
                }
                *w = digits[k];
                w = w.add(1);
                left -= 1;
                k += 1;
            }
            if i < 3 && left > 1 {
                *w = b'.';
                w = w.add(1);
                left -= 1;
            }
            i += 1;
        }
        *w = 0;
    }
    buf
}

/// `ip4addr_ntoa` (export 44): static buffer, not reentrant.
#[no_mangle]
pub extern "C" fn ip4addr_ntoa(addr: *const u8) -> *mut u8 {
    ip4addr_ntoa_r(addr, ntoa_ptr(), 16)
}

/// `lwip_shutdown` (export 46).
#[no_mangle]
pub extern "C" fn lwip_shutdown(fd: i32, how: i32) -> i32 {
    unsafe {
        let d = inner();
        stack_lock();
        if fd < 0 || (fd as usize) >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            stack_unlock();
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if (*s).proto == PROTO_TCP && (how == 1 || how == 3) {
            if (*s).state == TS_ESTABLISHED && !(*s).fin_sent {
                let seq = (*s).snd_nxt;
                (*s).fin_sent = true;
                tcp_send_segment(s, TCP_FIN | TCP_ACK, seq, core::ptr::null(), 0);
                (*s).snd_nxt = (*s).snd_nxt.wrapping_add(1);
                (*s).state = TS_FIN_WAIT1;
            }
        }
        if how == 2 || how == 3 {
            (*s).fin_received = true;
        }
        stack_unlock();
    }
    0
}

/// `lwip_fcntl` (export 47): F_GETFL/F_SETFL nonblock subset.
#[no_mangle]
pub extern "C" fn lwip_fcntl(fd: i32, cmd: i32, val: i32) -> i32 {
    unsafe {
        let d = inner();
        if fd < 0 || (fd as usize) >= MAX_SOCKETS || !(*d).socks[fd as usize].used {
            return -1;
        }
        let s = (*d).socks.as_mut_ptr().add(fd as usize);
        if cmd == 3 {
            // F_GETFL
            if (*s).nonblock { 0x800 } else { 0 }
        } else if cmd == 4 {
            // F_SETFL
            (*s).nonblock = val & 0x800 != 0;
            0
        } else {
            -1
        }
    }
}

// `struct hostent` (lwIP netdb layout) + static storage.
#[repr(C)]
struct Hostent {
    h_name: *mut u8,
    h_aliases: *mut *mut u8,
    h_addrtype: i32,
    h_length: i32,
    h_addr_list: *mut *mut u8,
}

// One combined static + single accessor: several statics
// accessed in one function CSEs one lui across LO16s.
struct HostentState {
    name: [u8; 64],
    addr: [u8; 4],
    aliases: [*mut u8; 1],
    list: [*mut u8; 2],
    he: Hostent,
}

static mut HOSTENT_STATE: HostentState = HostentState {
    name: [0; 64],
    addr: [0; 4],
    aliases: [core::ptr::null_mut()],
    list: [core::ptr::null_mut(), core::ptr::null_mut()],
    he: Hostent {
        h_name: core::ptr::null_mut(),
        h_aliases: core::ptr::null_mut(),
        h_addrtype: 0,
        h_length: 0,
        h_addr_list: core::ptr::null_mut(),
    },
};

#[inline(never)]
fn hostent_state() -> *mut HostentState {
    core::hint::black_box(core::ptr::addr_of_mut!(HOSTENT_STATE))
}

#[inline(never)]
fn hostent_fill(name: *const u8, nlen: usize, ip: [u8; 4]) -> *mut Hostent {
    unsafe {
        let st = hostent_state();
        let nm = (*st).name.as_mut_ptr();
        let cn = core::cmp::min(nlen, 63);
        core::ptr::copy_nonoverlapping(name, nm, cn);
        *nm.add(cn) = 0;
        let ha = (*st).addr.as_mut_ptr();
        core::ptr::copy_nonoverlapping(ip.as_ptr(), ha, 4);
        (*st).aliases[0] = core::ptr::null_mut();
        (*st).list[0] = ha;
        (*st).list[1] = core::ptr::null_mut();
        let he = core::ptr::addr_of_mut!((*st).he);
        (*he).h_name = nm;
        (*he).h_aliases = (*st).aliases.as_mut_ptr();
        (*he).h_addrtype = 2; // AF_INET
        (*he).h_length = 4;
        (*he).h_addr_list = (*st).list.as_mut_ptr();
        he
    }
}

/// `lwip_gethostbyname` (export 48).
#[no_mangle]
pub extern "C" fn lwip_gethostbyname(name: *const u8) -> *mut Hostent {
    if name.is_null() {
        return core::ptr::null_mut();
    }
    let mut nlen = 0usize;
    while nlen < 256 && unsafe { *name.add(nlen) } != 0 {
        nlen += 1;
    }
    match dns_resolve(name, nlen) {
        Ok(ip) => hostent_fill(name, nlen, ip),
        Err(_) => core::ptr::null_mut(),
    }
}

/// `lwip_gethostbyname_r` (export 49).
#[no_mangle]
pub extern "C" fn lwip_gethostbyname_r(
    name: *const u8,
    ret: *mut Hostent,
    buf: *mut u8,
    buflen: usize,
    result: *mut *mut Hostent,
    h_errnop: *mut i32,
) -> i32 {
    if name.is_null() || ret.is_null() || buf.is_null() {
        return -1;
    }
    let mut nlen = 0usize;
    while nlen < 256 && unsafe { *name.add(nlen) } != 0 {
        nlen += 1;
    }
    match dns_resolve(name, nlen) {
        Ok(ip) => {
            unsafe {
                // Layout in caller buf: name bytes, then the
                // 4 address bytes, then pointer slots.
                let cn = core::cmp::min(nlen, buflen.saturating_sub(16));
                core::ptr::copy_nonoverlapping(name, buf, cn);
                *buf.add(cn) = 0;
                let addr_at = buf.add(cn + 1);
                core::ptr::copy_nonoverlapping(ip.as_ptr(), addr_at, 4);
                let mut list_at = buf.add(cn + 1 + 4);
                // align the pointer slots to 4
                let mis = (list_at as usize) % 4;
                if mis != 0 {
                    list_at = list_at.add(4 - mis);
                }
                let list = list_at as *mut *mut u8;
                *list = addr_at;
                *list.add(1) = core::ptr::null_mut();
                let aliases = list.add(2);
                *aliases = core::ptr::null_mut();
                (*ret).h_name = buf;
                (*ret).h_aliases = aliases;
                (*ret).h_addrtype = 2;
                (*ret).h_length = 4;
                (*ret).h_addr_list = list;
            }
            if !result.is_null() {
                unsafe {
                    *result = ret;
                }
            }
            0
        }
        Err(_) => {
            if !h_errnop.is_null() {
                unsafe {
                    *h_errnop = 1; // HOST_NOT_FOUND
                }
            }
            if !result.is_null() {
                unsafe {
                    *result = core::ptr::null_mut();
                }
            }
            -1
        }
    }
}

// `struct addrinfo` subset (lwIP layout) + static storage.
#[repr(C)]
struct Addrinfo {
    ai_flags: i32,
    ai_family: i32,
    ai_socktype: i32,
    ai_protocol: i32,
    ai_addrlen: u32,
    ai_canonname: *mut u8,
    ai_addr: *mut u8,
    ai_next: *mut Addrinfo,
}

struct AddrinfoState {
    sa: [u8; 16],
    ai: Addrinfo,
}

static mut ADDRINFO_STATE: AddrinfoState = AddrinfoState {
    sa: [0; 16],
    ai: Addrinfo {
        ai_flags: 0,
        ai_family: 0,
        ai_socktype: 0,
        ai_protocol: 0,
        ai_addrlen: 0,
        ai_canonname: core::ptr::null_mut(),
        ai_addr: core::ptr::null_mut(),
        ai_next: core::ptr::null_mut(),
    },
};

#[inline(never)]
fn addrinfo_state() -> *mut AddrinfoState {
    core::hint::black_box(core::ptr::addr_of_mut!(ADDRINFO_STATE))
}

/// `lwip_getaddrinfo` (export 51).
#[no_mangle]
pub extern "C" fn lwip_getaddrinfo(
    nodename: *const u8,
    servname: *const u8,
    _hints: *const u8,
    res: *mut *mut Addrinfo,
) -> i32 {
    if res.is_null() {
        return -1;
    }
    let mut port: u16 = 0;
    if !servname.is_null() {
        let mut p = servname;
        let mut v: u32 = 0;
        let mut any = false;
        unsafe {
            while *p >= b'0' && *p <= b'9' {
                v = v * 10 + (*p - b'0') as u32;
                any = true;
                p = p.add(1);
            }
            if *p != 0 || !any || v > 65535 {
                return -1;
            }
        }
        port = v as u16;
    }
    let ip: [u8; 4] = if nodename.is_null() {
        [0; 4]
    } else {
        let mut nlen = 0usize;
        while nlen < 256 && unsafe { *nodename.add(nlen) } != 0 {
            nlen += 1;
        }
        match dns_resolve(nodename, nlen) {
            Ok(ip) => ip,
            Err(_) => return -1,
        }
    };
    unsafe {
        let st = addrinfo_state();
        let sa = (*st).sa.as_mut_ptr();
        sockaddr_in_write(sa, &ip, port);
        let ai = core::ptr::addr_of_mut!((*st).ai);
        (*ai).ai_flags = 0;
        (*ai).ai_family = 2;
        (*ai).ai_socktype = 0;
        (*ai).ai_protocol = 0;
        (*ai).ai_addrlen = 16;
        (*ai).ai_canonname = core::ptr::null_mut();
        (*ai).ai_addr = sa;
        (*ai).ai_next = core::ptr::null_mut();
        *res = ai;
    }
    0
}

/// `lwip_freeaddrinfo` (export 50): static storage, no-op.
#[no_mangle]
pub extern "C" fn lwip_freeaddrinfo(_ai: *mut Addrinfo) {}

/// `dns_setserver` (export 52).
#[no_mangle]
pub extern "C" fn dns_setserver(numdns: u8, dnsserver: *const u8) {
    unsafe {
        let d = inner();
        if (numdns as usize) < 2 {
            core::ptr::copy_nonoverlapping(dnsserver, (*d).dns[numdns as usize].as_mut_ptr(), 4);
        }
    }
}

/// `dns_getserver` (export 53).
#[no_mangle]
pub extern "C" fn dns_getserver(numdns: u8) -> *const u8 {
    unsafe {
        let d = inner();
        if (numdns as usize) < 2 {
            (*d).dns.as_ptr().add(numdns as usize) as *const u8
        } else {
            (*d).dns.as_ptr() as *const u8
        }
    }
}

/// `tcpip_callback` (export 56): runs the callback
/// synchronously (no tcpip thread in this port).
#[no_mangle]
pub extern "C" fn tcpip_callback(function: extern "C" fn(*mut c_void), ctx: *mut c_void) -> i32 {
    function(ctx);
    0
}

extern "C" {
    /// `ps2ip` v2.6 export table (defined in asm below).
    static _exp_ps2ip: IrxExportTable;
}

#[inline(never)]
fn ps2ip_exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_ps2ip))
}

// ps2ip v2.6 export table (upstream exports.tab; lwIP-internal
// slots point at _retonly — see the section comment above).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_ps2ip\n",
    "_exp_ps2ip:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0206\n",
    ".short 0\n",
    ".ascii \"ps2ip\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _exit\n",
    ".word _retonly\n",
    ".word lwip_accept\n",
    ".word lwip_bind\n",
    ".word lwip_close\n",
    ".word lwip_connect\n",
    ".word lwip_listen\n",
    ".word lwip_recv\n",
    ".word lwip_recvfrom\n",
    ".word lwip_send\n",
    ".word lwip_sendto\n",
    ".word lwip_socket\n",
    ".word lwip_select\n",
    ".word lwip_ioctl\n",
    ".word lwip_getpeername\n",
    ".word lwip_getsockname\n",
    ".word lwip_getsockopt\n",
    ".word lwip_setsockopt\n",
    ".word ps2ip_setconfig\n",
    ".word ps2ip_getconfig\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word ipaddr_addr\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word ip4addr_aton\n",
    ".word ip4addr_ntoa\n",
    ".word ip4addr_ntoa_r\n",
    ".word lwip_shutdown\n",
    ".word lwip_fcntl\n",
    ".word lwip_gethostbyname\n",
    ".word lwip_gethostbyname_r\n",
    ".word lwip_freeaddrinfo\n",
    ".word lwip_getaddrinfo\n",
    ".word dns_setserver\n",
    ".word dns_getserver\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word tcpip_callback\n",
    ".word _retonly\n",
    ".word 0\n",
);

/// Module entry (upstream `_start` of tcpips + stack init).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        // stack lock
        let sp = IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).lock_sema = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        // Register the ps2ip v2.6 export table for IOP
        // consumers (udptty/http/netfs/smbman); failure
        // (already registered) is nonfatal — the EE RPC
        // server below is independent of it.
        let _ = RegisterLibraryEntries(ps2ip_exp_ptr());
        // fetch MAC via modular smap (if loaded)
        let exp = SmapModularGetExportTable();
        if !exp.is_null() && (*exp).version == 1 {
            (*d).smap_export = exp;
            let mut mac = [0u8; 6];
            ((*exp).get_mac_address)(mac.as_mut_ptr());
            (*d).mac = mac;
            core::ptr::copy_nonoverlapping(mac.as_ptr(), (*d).hw_addr.as_mut_ptr(), 6);
            let reg = (*exp).register_hook;
            let _ = reg(core::ptr::addr_of!(PS2IPS_HOOKS), 0);
        }
        // timer thread
        let tparam = prussia_iop_kernel::thread::IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: timer_thread as *const c_void,
            stack_size: 0x1000,
            priority: 0x16,
        };
        let tid = CreateThread(&tparam as *const prussia_iop_kernel::thread::IopThread as *mut c_void);
        if tid >= 0 {
            StartThread(tid, core::ptr::null_mut());
        }
        // RPC thread
        let rparam = prussia_iop_kernel::thread::IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: rpc_thread as *const c_void,
            stack_size: 0x800,
            priority: 0x1E,
        };
        let rtid = CreateThread(&rparam as *const prussia_iop_kernel::thread::IopThread as *mut c_void);
        if rtid < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(rtid, core::ptr::null_mut());
        MODULE_RESIDENT_END
    }
}
