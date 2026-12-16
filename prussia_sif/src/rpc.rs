//! SIF RPC client (`sceSifBindRpc`/`sceSifCallRpc`, sync mode).
//! Port of ps2sdk `ee/kernel/src/sifrpc.c` client side.

use crate::cmd::{self, SifCmdHeader, CMD_RPC_BIND, CMD_RPC_CALL, CMD_RPC_END, CMD_RPC_RDATA, SREG_RPCINIT};
use crate::{uncached, Result, SifError, E_PKT_ALLOC, E_PKT_SEND, E_RPC_BIND, E_SEMA_CREATE};
use core::ptr;
use prussia_kernel::sema::{i_signal_sema, Sema, SemaConfig};
use prussia_kernel::sifdma;
use prussia_kernel::InInterrupt;

const RPC_PACKET_SIZE: usize = 64;
const PACKET_F_ALLOC: i32 = 0x01;
const PACKET_COUNT: usize = 32;

/// `SifRpcPktHeader_t` (after the embedded SifCmdHeader).
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct PktHeader {
    pub(crate) sifcmd: SifCmdHeader,
    pub(crate) rec_id: i32,
    pub(crate) pkt_addr: *mut core::ffi::c_void,
    pub(crate) rpc_id: i32,
}

const _: () = assert!(core::mem::size_of::<PktHeader>() == 28);

/// `SifRpcBindPkt_t`.
#[repr(C)]
pub(crate) struct BindPkt {
    pub(crate) hdr: PktHeader,
    pub(crate) cd: *mut ClientData,
    pub(crate) sid: i32,
}

/// `SifRpcCallPkt_t`.
#[repr(C)]
pub(crate) struct CallPkt {
    pub(crate) hdr: PktHeader,
    pub(crate) cd: *mut ClientData,
    pub(crate) rpc_number: i32,
    pub(crate) send_size: i32,
    pub(crate) recvbuf: *mut core::ffi::c_void,
    pub(crate) recv_size: i32,
    pub(crate) rmode: i32,
    pub(crate) sd: *mut core::ffi::c_void,
}

/// `SifRpcRendPkt_t` (RPC_END response).
#[repr(C)]
pub(crate) struct RendPkt {
    pub(crate) hdr: PktHeader,
    pub(crate) cd: *mut ClientData,
    pub(crate) cid: u32,
    pub(crate) sd: *mut core::ffi::c_void,
    pub(crate) buf: *mut core::ffi::c_void,
    pub(crate) cbuf: *mut core::ffi::c_void,
}

/// Completion callback invoked from `_request_end` (interrupt context)
/// before the sync semaphore is signalled.
pub type EndFunc = fn(&mut InInterrupt, *mut core::ffi::c_void);

/// `SifRpcOtherDataPkt_t` (RPC_RDATA requests from the IOP).
#[repr(C)]
pub(crate) struct OtherDataPkt {
    pub(crate) hdr: PktHeader,
    pub(crate) recvbuf: *mut core::ffi::c_void,
    pub(crate) src: *mut core::ffi::c_void,
    pub(crate) dest: *mut core::ffi::c_void,
    pub(crate) size: i32,
}

/// `SifRpcHeader_t`.
#[repr(C)]
pub(crate) struct RpcHeader {
    pub(crate) pkt_addr: *mut core::ffi::c_void,
    pub(crate) rpc_id: u32,
    pub(crate) sema_id: i32,
    pub(crate) mode: u32,
}

/// `SifRpcClientData_t`. Layout must match ps2sdk exactly: the IOP
/// dereferences `server`/`buf` through pointers we hand it, and the
/// RPC_END handler writes `server`/`buf`/`cbuf` here.
#[repr(C)]
pub(crate) struct ClientData {
    pub(crate) hdr: RpcHeader,
    pub(crate) command: u32,
    pub(crate) buf: *mut core::ffi::c_void,
    pub(crate) cbuf: *mut core::ffi::c_void,
    pub(crate) end_function: Option<EndFunc>,
    pub(crate) end_param: *mut core::ffi::c_void,
    pub(crate) server: *mut core::ffi::c_void,
}

impl ClientData {
    fn empty() -> Self {
        Self {
            hdr: RpcHeader {
                pkt_addr: ptr::null_mut(),
                rpc_id: 0,
                sema_id: -1,
                mode: 0,
            },
            command: 0,
            buf: ptr::null_mut(),
            cbuf: ptr::null_mut(),
            end_function: None,
            end_param: ptr::null_mut(),
            server: ptr::null_mut(),
        }
    }
}

#[repr(align(64))]
struct PktTable([[u8; RPC_PACKET_SIZE]; PACKET_COUNT]);

static mut PKT_TABLE: PktTable = PktTable([[0; RPC_PACKET_SIZE]; PACKET_COUNT]);
static mut RPC_PID: i32 = 1;
static mut RPC_INITED: bool = false;

fn pkt_table_uncached() -> *mut u8 {
    uncached(unsafe { ptr::addr_of_mut!(PKT_TABLE.0) as *mut u8 })
}

pub(crate) fn packet_free(p: *mut u8) {
    let h = p as *mut PktHeader;
    unsafe {
        (*h).rpc_id = 0;
        (*h).rec_id &= !PACKET_F_ALLOC;
    }
}

pub(crate) fn alloc_packet_raw() -> Option<*mut u8> {
    get_packet()
}

fn get_packet() -> Option<*mut u8> {
    prussia_rt::interrupts::free(|| {
        let base = pkt_table_uncached();
        for rid in 0..PACKET_COUNT {
            let packet = unsafe { base.add(rid * RPC_PACKET_SIZE) };
            let h = packet as *mut PktHeader;
            if unsafe { (*h).rec_id } & PACKET_F_ALLOC == 0 {
                let pid = unsafe {
                    // ps2sdk _rpc_get_packet: the stored pid is
                    // pre-incremented and that value is the packet's rpc_id.
                    let pid = RPC_PID;
                    if pid != 0 {
                        RPC_PID = pid + 1;
                        pid + 1
                    } else {
                        RPC_PID = pid + 2;
                        1
                    }
                };
                unsafe {
                    (*h).rec_id = ((rid as i32) << 16) | 0x04 | PACKET_F_ALLOC;
                    (*h).rpc_id = pid;
                    (*h).pkt_addr = packet as *mut core::ffi::c_void;
                }
                return Some(packet);
            }
        }
        None
    })
}

static mut FPKT_TABLE: PktTable = PktTable([[0; RPC_PACKET_SIZE]; PACKET_COUNT]);
static mut FPKT_IDX: usize = 0;

pub(crate) fn get_fpacket() -> *mut u8 {
    let idx = unsafe {
        let i = FPKT_IDX % PACKET_COUNT;
        FPKT_IDX = i + 1;
        i
    };
    let base = uncached(unsafe { ptr::addr_of_mut!(FPKT_TABLE.0) as *mut u8 });
    unsafe { base.add(idx * RPC_PACKET_SIZE) }
}

fn request_rdata(token: &mut InInterrupt, packet: *mut core::ffi::c_void, _harg: *mut core::ffi::c_void) {
    let other = packet as *mut OtherDataPkt;
    let rend = get_fpacket() as *mut RendPkt;
    unsafe {
        (*rend).hdr.pkt_addr = (*other).hdr.pkt_addr;
        (*rend).cd = (*other).recvbuf as *mut ClientData;
        (*rend).cid = CMD_RPC_RDATA as u32;
    }
    let (src, dest, size) = unsafe { ((*other).src as *const u8, (*other).dest as usize, (*other).size as usize) };
    let _ = cmd::send_cmd(CMD_RPC_END, rend as *mut u8, RPC_PACKET_SIZE, Some((src, dest, size)), Some(token));
}

fn request_end(token: &mut InInterrupt, packet: *mut core::ffi::c_void, _harg: *mut core::ffi::c_void) {
    let rend = packet as *mut RendPkt;
    let cd = unsafe { (*rend).cd };
    if cd.is_null() {
        return;
    }
    let cid = unsafe { (*rend).cid };
    if cid as i32 == CMD_RPC_CALL {
        let f = unsafe { (*cd).end_function };
        if let Some(f) = f {
            let param = unsafe { (*cd).end_param };
            f(token, param);
        }
    } else if cid as i32 == CMD_RPC_BIND {
        unsafe {
            (*cd).server = (*rend).sd;
            (*cd).buf = (*rend).buf;
            (*cd).cbuf = (*rend).cbuf;
        }
    }
    let sema_id = unsafe { (*cd).hdr.sema_id };
    if sema_id >= 0 {
        let _ = i_signal_sema(token, sema_id);
    }
    let pkt = unsafe { (*cd).hdr.pkt_addr } as *mut u8;
    if !pkt.is_null() {
        packet_free(pkt);
    }
    unsafe {
        (*cd).hdr.pkt_addr = ptr::null_mut();
    }
}

/// Initialise SIF RPC (`sceSifInitRpc`): SIFCMD init, packet table,
/// RPC_END handler and the RPCINIT handshake with the IOP.
pub fn init() -> Result<()> {
    if unsafe { RPC_INITED } {
        return Ok(());
    }
    cmd::init()?;
    prussia_rt::interrupts::free(|| unsafe {
        RPC_PID = 1;
        let base = pkt_table_uncached();
        for rid in 0..PACKET_COUNT {
            packet_free(base.add(rid * RPC_PACKET_SIZE));
        }
    });
    cmd::add_sys_handler(8, request_end, ptr::null_mut());
    cmd::add_sys_handler(12, request_rdata, ptr::null_mut());
    unsafe { RPC_INITED = true };
    if sifdma::get_reg(sifdma::sysreg::RPCINIT) != 0 {
        // Still send INIT_CMD: on PCSX2 the padman HLE server only
        // registers after an EE INIT_CMD, which the ELF-boot BIOS path
        // may not have delivered to it. Harmless on real hardware
        // (ps2sdk sends it whenever RPCINIT reads back clear).
        let cmdp = unsafe { pkt_table_uncached().add(RPC_PACKET_SIZE) as *mut u32 };
        unsafe {
            cmdp.add(3).write_volatile(1);
        }
        let _ = cmd::send_cmd(cmd::CMD_INIT_CMD, cmdp as *mut u8, 16, None, None);
        return Ok(());
    }
    // cmdp[3] = 1 in the second packet slot, then wait for SREG_RPCINIT.
    let cmdp = unsafe { pkt_table_uncached().add(RPC_PACKET_SIZE) as *mut u32 };
    unsafe {
        cmdp.add(3).write_volatile(1);
    }
    cmd::send_cmd(cmd::CMD_INIT_CMD, cmdp as *mut u8, 16, None, None)?;
    while cmd::get_sreg(SREG_RPCINIT) == 0 {}
    sifdma::set_reg(sifdma::sysreg::RPCINIT, 1);
    Ok(())
}

/// Tear down SIF RPC (`sceSifExitRpc`).
pub fn exit() {
    cmd::exit();
    unsafe {
        RPC_INITED = false;
    }
}

/// A bound SIF RPC client. Keep it at a stable address while calls are
/// in flight (the IOP dereferences the embedded client-data pointer).
pub struct Client {
    data: ClientData,
}

impl Client {
    fn new() -> Self {
        Self {
            data: ClientData::empty(),
        }
    }

    /// Whether the bind found a server on the IOP.
    pub fn server_bound(&self) -> bool {
        !self.data.server.is_null()
    }

    /// Bind to a service id (`sceSifBindRpc`, sync mode). Succeeds
    /// (returns a client) even if no server exists yet — check
    /// [`Client::server_bound`], mirroring ps2sdk's bind loops.
    pub fn bind(sid: i32) -> Result<Self> {
        let mut client = Self::new();
        let bind = match get_packet() {
            Some(p) => p as *mut BindPkt,
            None => return Err(SifError(E_PKT_ALLOC)),
        };
        let (rpc_id, sema) = unsafe {
            let rpc_id = (*bind).hdr.rpc_id;
            client.data.command = 0;
            client.data.server = ptr::null_mut();
            client.data.hdr.pkt_addr = bind as *mut core::ffi::c_void;
            client.data.hdr.rpc_id = rpc_id as u32;
            client.data.hdr.sema_id = -1;
            (*bind).sid = sid;
            (*bind).hdr.pkt_addr = bind as *mut core::ffi::c_void;
            (*bind).cd = &mut client.data;
            let sema = Sema::create(SemaConfig::signalling());
            (rpc_id, sema)
        };
        let _ = rpc_id;
        let sema = match sema {
            Ok(s) => s,
            Err(_) => {
                packet_free(bind as *mut u8);
                return Err(SifError(E_SEMA_CREATE));
            }
        };
        client.data.hdr.sema_id = sema.id();
        if cmd::send_cmd(CMD_RPC_BIND, bind as *mut u8, RPC_PACKET_SIZE, None, None).is_err() {
            packet_free(bind as *mut u8);
            return Err(SifError(E_PKT_SEND));
        }
        // Bounded wait: a lost RPC_END reply (observed on PCSX2
        // HLE boot paths, timing-dependent) must not hang the
        // caller forever — `bind_with_retry` callers rebind.
        // A bind reply is immediate (the IOP SIFRPC server
        // answers synchronously), so spin-poll the signalling
        // semaphore for a bounded tick window instead of
        // sleeping (SleepThread quanta are far too coarse here).
        let deadline = prussia_kernel::timers::cpu_ticks().wrapping_add(29_491_200); // ~200 ms @147.456 MHz
        while sema.try_wait().is_err() {
            if prussia_kernel::timers::cpu_ticks().wrapping_sub(deadline) < 0x8000_0000 {
                packet_free(bind as *mut u8);
                return Err(SifError(E_RPC_BIND));
            }
            core::hint::spin_loop();
        }
        Ok(client)
    }

    /// Synchronous RPC call (`sceSifCallRpc`): `send` is DMA'd to the
    /// server buffer, the response lands in `recv`.
    pub fn call(&mut self, rpc_number: i32, send: &[u8], recv: &mut [u8]) -> Result<()> {
        self.call_inner(rpc_number, send, recv, None, ptr::null_mut(), true)
    }

    /// Synchronous call with a completion callback invoked from interrupt
    /// context (before this call returns), as ps2sdk's fileio uses for
    /// read-data copying.
    pub fn call_with_end(
        &mut self,
        rpc_number: i32,
        send: &[u8],
        recv: &mut [u8],
        end: EndFunc,
        param: *mut core::ffi::c_void,
    ) -> Result<()> {
        self.call_inner(rpc_number, send, recv, Some(end), param, true)
    }

    /// Non-blocking call: returns after the packet is sent; completion
    /// runs `end` from interrupt context (which should signal its own
    /// semaphore if the caller needs to wait).
    pub fn call_async(
        &mut self,
        rpc_number: i32,
        send: &[u8],
        recv: &mut [u8],
        end: Option<EndFunc>,
        param: *mut core::ffi::c_void,
    ) -> Result<()> {
        self.call_inner(rpc_number, send, recv, end, param, false)
    }

    fn call_inner(
        &mut self,
        rpc_number: i32,
        send: &[u8],
        recv: &mut [u8],
        end: Option<EndFunc>,
        param: *mut core::ffi::c_void,
        wait: bool,
    ) -> Result<()> {
        if self.data.server.is_null() {
            return Err(SifError(E_RPC_BIND));
        }
        let call = match get_packet() {
            Some(p) => p as *mut CallPkt,
            None => return Err(SifError(E_PKT_ALLOC)),
        };
        // rmode: 1 = server returns via RPC_END packet; 0 = direct DMA
        // response to the call packet address (async without callback).
        let rmode = if wait || end.is_some() { 1 } else { 0 };
        unsafe {
            self.data.hdr.pkt_addr = call as *mut core::ffi::c_void;
            self.data.hdr.rpc_id = (*call).hdr.rpc_id as u32;
            self.data.hdr.sema_id = -1;
            self.data.end_function = end;
            self.data.end_param = param;
            (*call).rpc_number = rpc_number;
            (*call).send_size = send.len() as i32;
            (*call).recvbuf = recv.as_mut_ptr() as *mut core::ffi::c_void;
            (*call).recv_size = recv.len() as i32;
            (*call).rmode = rmode;
            (*call).hdr.pkt_addr = call as *mut core::ffi::c_void;
            (*call).cd = &mut self.data;
            (*call).sd = self.data.server;
        }
        let sema: Option<Sema> = if wait {
            match Sema::create(SemaConfig::signalling()) {
                Ok(s) => Some(s),
                Err(_) => {
                    packet_free(call as *mut u8);
                    return Err(SifError(E_SEMA_CREATE));
                }
            }
        } else {
            None
        };
        if let Some(s) = &sema {
            self.data.hdr.sema_id = s.id();
        }
        if !send.is_empty() {
            prussia_kernel::sync_dcache(send.as_ptr(), unsafe { send.as_ptr().add(send.len()) });
        }
        if !recv.is_empty() {
            prussia_kernel::sync_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(recv.len()) });
        }
        let extra = if send.is_empty() {
            None
        } else {
            Some((send.as_ptr(), self.data.buf as usize, send.len()))
        };
        if cmd::send_cmd(CMD_RPC_CALL, call as *mut u8, RPC_PACKET_SIZE, extra, None).is_err() {
            packet_free(call as *mut u8);
            return Err(SifError(E_PKT_SEND));
        }
        if let Some(s) = sema {
            let _ = s.wait();
        }
        Ok(())
    }
}
