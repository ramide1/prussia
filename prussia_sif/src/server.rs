//! EE-hosted SIF RPC servers (`sceSifRegisterRpc`/`sceSifRpcLoop`).
//! Port of the server half of ps2sdk `ee/kernel/src/sifrpc.c`.

use crate::rpc::{get_fpacket, packet_free, BindPkt, CallPkt, ClientData, OtherDataPkt, RendPkt};
use crate::{cmd, uncached, Result, SifError};
use core::ptr;
use prussia_kernel::sema::{Sema, SemaConfig};
use prussia_kernel::sifdma;
use prussia_kernel::thread::Thread;
use prussia_kernel::InInterrupt;

/// `SifRpcServerData_t` raw layout (sifrpc-common.h), 68 bytes.
#[repr(C)]
pub struct RawServerData {
    /// Service id.
    pub sid: i32,
    /// Handler function pointer (C ABI trampoline slot; see module docs).
    pub func: Option<extern "C" fn(i32, *mut core::ffi::c_void, i32) -> *mut core::ffi::c_void>,
    /// Request buffer (IOP client send data lands here via DMA).
    pub buf: *mut core::ffi::c_void,
    /// Request buffer size.
    pub size: i32,
    /// Completion callback pointer (unused in V1 server).
    pub cfunc: Option<extern "C" fn(i32, *mut core::ffi::c_void, i32) -> *mut core::ffi::c_void>,
    /// Completion buffer.
    pub cbuf: *mut core::ffi::c_void,
    /// Completion buffer size.
    pub size2: i32,
    /// Client data of the in-flight request.
    pub client: *mut ClientData,
    /// Call packet address (IOP side).
    pub pkt_addr: *mut core::ffi::c_void,
    /// RPC number of the in-flight request.
    pub rpc_number: i32,
    /// Response destination (client-provided).
    pub recvbuf: *mut core::ffi::c_void,
    /// Response size.
    pub rsize: i32,
    /// Response mode (1 = via RPC_END packet).
    pub rmode: i32,
    /// Request record id.
    pub rid: i32,
    /// Next server in the queue's list.
    pub link: *mut ServerData,
    /// Next queued request.
    pub next: *mut ServerData,
    /// Owning queue.
    pub base: *mut DataQueue,
}

const _: () = assert!(core::mem::size_of::<RawServerData>() == 68);

/// In-flight request handed to a [`RpcFunc`].
pub struct RpcRequest {
    /// RPC number from the client call.
    pub number: i32,
    /// Request data (server buffer contents).
    pub data: *mut u8,
    /// Request size in bytes.
    pub size: i32,
}

impl RpcRequest {
    /// Request payload as a byte slice.
    pub fn data_slice(&self) -> &[u8] {
        if self.data.is_null() || self.size <= 0 {
            &[]
        } else {
            unsafe { core::slice::from_raw_parts(self.data, self.size as usize) }
        }
    }
}

/// Server handler: process `req`, return pointer to response data
/// (at least `rsize` bytes readable by the IOP DMA).
pub type RpcFunc = fn(&mut RpcRequest) -> *const u8;

/// `SifRpcDataQueue_t`, 24 bytes.
#[repr(C)]
pub struct DataQueue {
    /// Loop thread id, or -1.
    pub thread_id: i32,
    /// Non-zero while a request is being executed.
    pub active: i32,
    /// Registered servers.
    pub link: *mut ServerData,
    /// Request FIFO head.
    pub start: *mut ServerData,
    /// Request FIFO tail.
    pub end: *mut ServerData,
    /// Next queue in the active list.
    pub next: *mut DataQueue,
}

const _: () = assert!(core::mem::size_of::<DataQueue>() == 24);

/// A registered EE RPC server (raw layout first for ABI compat).
#[repr(C)]
pub struct ServerData {
    /// Raw server data (layout shared with the IOP client).
    pub raw: RawServerData,
    handler: Option<RpcFunc>,
}

impl ServerData {
    /// Zero-initialised server slot (const-constructible for statics).
    pub const fn new() -> Self {
        Self {
            raw: RawServerData {
                sid: 0,
                func: None,
                buf: ptr::null_mut(),
                size: 0,
                cfunc: None,
                cbuf: ptr::null_mut(),
                size2: 0,
                client: ptr::null_mut(),
                pkt_addr: ptr::null_mut(),
                rpc_number: 0,
                recvbuf: ptr::null_mut(),
                rsize: 0,
                rmode: 0,
                rid: 0,
                link: ptr::null_mut(),
                next: ptr::null_mut(),
                base: ptr::null_mut(),
            },
            handler: None,
        }
    }
}

static mut ACTIVE_QUEUE: *mut DataQueue = ptr::null_mut();
static mut SERVER_HANDLERS_REGISTERED: bool = false;

extern "C" fn server_func_stub(_n: i32, buf: *mut core::ffi::c_void, _s: i32) -> *mut core::ffi::c_void {
    buf
}

fn ensure_handlers() {
    let done = unsafe { SERVER_HANDLERS_REGISTERED };
    if done {
        return;
    }
    cmd::add_sys_handler(9, request_bind, ptr::null_mut());
    cmd::add_sys_handler(10, request_call, ptr::null_mut());
    unsafe {
        SERVER_HANDLERS_REGISTERED = true;
    }
}

fn search_server(sid: i32) -> *mut ServerData {
    let mut queue = unsafe { ACTIVE_QUEUE };
    while !queue.is_null() {
        let mut sd = unsafe { (*queue).link };
        while !sd.is_null() {
            if unsafe { (*sd).raw.sid } == sid {
                return sd;
            }
            sd = unsafe { (*sd).raw.link };
        }
        queue = unsafe { (*queue).next };
    }
    ptr::null_mut()
}



fn request_bind(token: &mut InInterrupt, packet: *mut core::ffi::c_void, _harg: *mut core::ffi::c_void) {
    let bind = packet as *mut BindPkt;
    let rend = get_fpacket() as *mut RendPkt;
    let mut _found = false;
    unsafe {
        (*rend).hdr.pkt_addr = (*bind).hdr.pkt_addr;
        (*rend).cd = (*bind).cd;
        (*rend).cid = cmd::CMD_RPC_BIND as u32;
        let sd = search_server((*bind).sid);
        _found = !sd.is_null();
        if sd.is_null() {
            (*rend).sd = ptr::null_mut();
            (*rend).buf = ptr::null_mut();
            (*rend).cbuf = ptr::null_mut();
        } else {
            (*rend).sd = sd as *mut core::ffi::c_void;
            (*rend).buf = (*sd).raw.buf;
            (*rend).cbuf = (*sd).raw.cbuf;
        }
    }
    let _ = cmd::send_cmd(cmd::CMD_RPC_END, rend as *mut u8, 64, None, Some(token));
}

fn request_call(token: &mut InInterrupt, packet: *mut core::ffi::c_void, _harg: *mut core::ffi::c_void) {
    let req = packet as *mut CallPkt;
    let sd = unsafe { (*req).sd as *mut ServerData };
    if sd.is_null() {
        return;
    }
    let base = unsafe { (*sd).raw.base };
    if base.is_null() {
        return;
    }
    unsafe {
        if !(*base).start.is_null() {
            (*(*base).end).raw.next = sd;
        } else {
            (*base).start = sd;
        }
        (*base).end = sd;
        (*sd).raw.pkt_addr = (*req).hdr.pkt_addr;
        (*sd).raw.client = (*req).cd;
        (*sd).raw.rpc_number = (*req).rpc_number;
        (*sd).raw.size = (*req).send_size;
        (*sd).raw.recvbuf = (*req).recvbuf;
        (*sd).raw.rsize = (*req).recv_size;
        (*sd).raw.rmode = (*req).rmode;
        (*sd).raw.rid = (*req).hdr.rec_id;
    }
    let (tid, active) = unsafe { ((*base).thread_id, (*base).active) };
    if tid >= 0 && active == 0 {
        // SAFETY: tid is the request-loop thread id recorded by
        // set_rpc_queue; we only wake it (forgotten handle, no delete).
        let thread = unsafe { Thread::from_id(tid) };
        let _ = thread.i_wakeup(token);
        core::mem::forget(thread);
    }
}

/// Register `sd` on `queue` for `sid` (`sceSifRegisterRpc`), installing
/// the BIND/CALL system handlers on first use. `buf`/`buf_size` is the
/// server request buffer the IOP client DMAs its send data into.
pub fn register_rpc(
    sd: &'static mut ServerData,
    sid: i32,
    handler: RpcFunc,
    buf: *mut u8,
    buf_size: i32,
    queue: &'static mut DataQueue,
) {
    ensure_handlers();
    prussia_rt::interrupts::free(|| unsafe {
        sd.raw.sid = sid;
        sd.raw.func = Some(server_func_stub);
        sd.raw.buf = buf as *mut core::ffi::c_void;
        sd.raw.size = buf_size;
        sd.raw.cfunc = None;
        sd.raw.cbuf = ptr::null_mut();
        sd.raw.base = queue as *mut DataQueue;
        sd.raw.link = ptr::null_mut();
        sd.raw.next = ptr::null_mut();
        sd.handler = Some(handler);
        if queue.link.is_null() {
            queue.link = sd as *mut ServerData;
        } else {
            let mut cur = queue.link;
            while !(*cur).raw.link.is_null() {
                cur = (*cur).raw.link;
            }
            (*cur).raw.link = sd as *mut ServerData;
        }
    });
}

/// Attach `queue` to the active list with its loop thread id
/// (`sceSifSetRpcQueue`).
pub fn set_rpc_queue(queue: &'static mut DataQueue, thread_id: i32) {
    ensure_handlers();
    prussia_rt::interrupts::free(|| unsafe {
        queue.thread_id = thread_id;
        queue.active = 0;
        queue.link = ptr::null_mut();
        queue.start = ptr::null_mut();
        queue.end = ptr::null_mut();
        queue.next = ptr::null_mut();
        if ACTIVE_QUEUE.is_null() {
            ACTIVE_QUEUE = queue as *mut DataQueue;
        } else {
            let mut cur = ACTIVE_QUEUE;
            while !(*cur).next.is_null() {
                cur = (*cur).next;
            }
            (*cur).next = queue as *mut DataQueue;
        }
    });
}

/// Pop the next queued request (`sceSifGetNextRequest`); returns the
/// raw server pointer (servers are `'static` statics by construction).
pub fn get_next_request(queue: &'static mut DataQueue) -> Option<*mut ServerData> {
    prussia_rt::interrupts::free(|| unsafe {
        let sd = queue.start;
        if sd.is_null() {
            queue.active = 0;
            None
        } else {
            queue.active = 1;
            queue.start = (*sd).raw.next;
            Some(sd)
        }
    })
}

#[repr(align(64))]
struct ClientTable([[u8; 64]; 32]);

static mut CLIENT_TABLE: ClientTable = ClientTable([[0; 64]; 32]);

fn get_fpacket2(rid: i32) -> *mut u8 {
    // Mirrors _rpc_get_fpacket2: small rids use the ring, large use
    // the dedicated client table.
    if rid < 32 {
        return get_fpacket();
    }
    let base = uncached(unsafe { ptr::addr_of_mut!(CLIENT_TABLE.0) as *mut u8 });
    unsafe { base.add(rid as usize * 64) }
}

/// Execute one queued request (`sceSifExecRequest`).
pub fn exec_request(sd: &ServerData) {
    let mut request = RpcRequest {
        number: sd.raw.rpc_number,
        data: sd.raw.buf as *mut u8,
        size: sd.raw.size,
    };
    let handler = sd.handler.expect("registered server handler");
    let rec = handler(&mut request) as *const u8;
    if sd.raw.size > 0 {
        prussia_kernel::sync_dcache(sd.raw.buf as *const u8, unsafe {
            (sd.raw.buf as *const u8).add(sd.raw.size as usize)
        });
    }
    if sd.raw.rsize > 0 && !rec.is_null() {
        prussia_kernel::sync_dcache(rec, unsafe { rec.add(sd.raw.rsize as usize) });
    }
    let rend = if sd.raw.rid & 4 != 0 {
        get_fpacket2((sd.raw.rid >> 16) & 0xffff) as *mut RendPkt
    } else {
        get_fpacket() as *mut RendPkt
    };
    unsafe {
        (*rend).cd = sd.raw.client;
        (*rend).cid = cmd::CMD_RPC_CALL as u32;
    }
    if sd.raw.rmode != 0 {
        let extra = if sd.raw.rsize > 0 && !rec.is_null() {
            Some((rec, sd.raw.recvbuf as usize, sd.raw.rsize as usize))
        } else {
            None
        };
        let _ = cmd::send_cmd(cmd::CMD_RPC_END, rend as *mut u8, 64, extra, None);
        return;
    }
    unsafe {
        (*rend).hdr.rpc_id = 0;
        (*rend).hdr.rec_id = 0;
    }
    let dmat = if sd.raw.rsize > 0 {
        sifdma::SifDmaTransfer {
            src: rec as usize,
            dest: sd.raw.recvbuf as usize,
            size: sd.raw.rsize,
            attr: 0,
        }
    } else {
        sifdma::SifDmaTransfer {
            src: rend as usize,
            dest: sd.raw.pkt_addr as usize,
            size: 64,
            attr: 0,
        }
    };
    loop {
        match sifdma::set_dma(&[dmat]) {
            Ok(id) if id != 0 => break,
            _ => continue,
        }
    }
}

/// Run the request loop forever (`sceSifRpcLoop`); call from the queue's
/// thread. Never returns.
pub fn rpc_loop(queue: &'static mut DataQueue) -> ! {
    let qptr = queue as *mut DataQueue;
    loop {
        while let Some(sd) = get_next_request(unsafe { &mut *qptr }) {
            exec_request(unsafe { &*sd });
        }
        let _ = prussia_kernel::thread::sleep_current();
    }
}

/// `SifRpcReceiveData_t` for [`get_other_data`].
#[repr(C)]
pub struct ReceiveData {
    /// Packet header fields (pkt_addr/rpc_id/sema_id/mode).
    pub hdr: crate::rpc::RpcHeader,
    /// Source address (IOP side for EE-server pull, EE side for push).
    pub src: *mut core::ffi::c_void,
    /// Destination address.
    pub dest: *mut core::ffi::c_void,
    /// Transfer size.
    pub size: i32,
}

/// Convenience wrapper for [`get_other_data`] with a fresh
/// zeroed [`ReceiveData`] (client-side pulls such as the camera
/// packet fetch, where `src` is the IOP buffer address returned
/// by the RPC and `dest` is the EE-side buffer).
pub fn get_other_data_simple(src: *const u8, dest: *mut u8, size: usize) -> Result<()> {
    let mut rd = ReceiveData {
        hdr: crate::rpc::RpcHeader {
            pkt_addr: ptr::null_mut(),
            rpc_id: 0,
            sema_id: 0,
            mode: 0,
        },
        src: ptr::null_mut(),
        dest: ptr::null_mut(),
        size: 0,
    };
    get_other_data(&mut rd, src, dest, size)
}

/// Pull/push bulk data to the IOP client (`sceSifGetOtherData`, sync).
/// `src` is an EE address, `dest` an IOP address for EE-server handlers
/// that need to fetch larger payloads than the inline buffer.
pub fn get_other_data(rd: &mut ReceiveData, src: *const u8, dest: *mut u8, size: usize) -> Result<()> {
    let other_pkt = {
        // Reuse the client packet pool via a fresh allocation slot.
        let p = crate::rpc::alloc_packet_raw().ok_or(SifError(crate::E_PKT_ALLOC))?;
        p
    };
    let other = other_pkt as *mut OtherDataPkt;
    let sema = Sema::create(SemaConfig::signalling()).map_err(|e| SifError(e.0))?;
    unsafe {
        rd.hdr.pkt_addr = other_pkt as *mut core::ffi::c_void;
        rd.hdr.rpc_id = (*other).hdr.rpc_id as u32;
        rd.hdr.sema_id = sema.id();
        rd.src = src as *mut core::ffi::c_void;
        rd.dest = dest as *mut core::ffi::c_void;
        rd.size = size as i32;
        (*other).src = src as *mut core::ffi::c_void;
        (*other).dest = dest as *mut core::ffi::c_void;
        (*other).size = size as i32;
        (*other).recvbuf = rd as *mut ReceiveData as *mut core::ffi::c_void;
        (*other).hdr.pkt_addr = other_pkt as *mut core::ffi::c_void;
    }
    if cmd::send_cmd(cmd::CMD_RPC_RDATA, other_pkt, 64, None, None).is_err() {
        packet_free(other_pkt);
        return Err(SifError(crate::E_PKT_SEND));
    }
    // Bounded wait (see `Client::bind`): a lost RDATA reply must
    // error instead of hanging the caller forever. IOP bulk
    // replies land in milliseconds; 2 s is generous headroom.
    let deadline = prussia_kernel::timers::cpu_ticks().wrapping_add(294_912_000);
    while sema.try_wait().is_err() {
        if prussia_kernel::timers::cpu_ticks().wrapping_sub(deadline) < 0x8000_0000 {
            packet_free(other_pkt);
            return Err(SifError(crate::E_PKT_SEND));
        }
        core::hint::spin_loop();
    }
    Ok(())
}
