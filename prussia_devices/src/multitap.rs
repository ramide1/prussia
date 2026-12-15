//! Multitap client (ps2sdk `ee/rpc/multitap` libmtap
//! port): five single-function IOP servers
//! (`0x80000901/02/03`, `0x800009FE/FF`), each called with
//! rpc_number 1, a 4-byte port word in, and the result in
//! word 1 of an 8-byte reply — exactly upstream.
//!
//! Deviations from the C client (documented):
//! - bind retries are bounded (2000 attempts per server,
//!   like [`super::mouse`]) instead of upstream's
//!   infinite loops; `init` returns `Err` where upstream
//!   returns -1/1.
//! - upstream `libmtap` only binds open/close/
//!   get-connection; this client also binds the
//!   slot-number and change-slot servers (their protocol
//!   mirrors the others, change-slot sends port+slot).
//! - getters return the server result word as
//!   `Result<i32>` (upstream returns it verbatim,
//!   including the -1 "not bound" sentinel, here an `Err`).

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `MTAPSERV_PORT_OPEN`.
pub const SID_PORT_OPEN: i32 = 0x8000_0901u32.cast_signed();
/// `MTAPSERV_PORT_CLOSE`.
pub const SID_PORT_CLOSE: i32 = 0x8000_0902u32.cast_signed();
/// `MTAPSERV_GET_CONNECTION`.
pub const SID_GET_CONNECTION: i32 = 0x8000_0903u32.cast_signed();
/// `MTAPSERV_GET_SLOT_NUMBER`.
pub const SID_GET_SLOT_NUMBER: i32 = 0x8000_09FEu32.cast_signed();
/// `MTAPSERV_CHANGE_SLOT`.
pub const SID_CHANGE_SLOT: i32 = 0x8000_09FFu32.cast_signed();

fn put_u32(buf: &mut [u8], idx: usize, v: u32) {
    buf[idx * 4..idx * 4 + 4].copy_from_slice(&v.to_le_bytes());
}
fn get_u32(buf: &[u8], idx: usize) -> u32 {
    let b = &buf[idx * 4..idx * 4 + 4];
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

/// Multitap client over the five mtapman RPC servers.
pub struct Multitap {
    port_open: Client,
    port_close: Client,
    get_connection: Client,
    get_slot_number: Client,
    change_slot: Client,
}

fn bind_bounded(sid: i32) -> Result<Client> {
    for _ in 0..2000 {
        let c = Client::bind(sid)?;
        if c.server_bound() {
            return Ok(c);
        }
    }
    Err(SifError(E_RPC_BIND))
}

impl Multitap {
    /// Bind all five mtapman servers (bounded retries).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        Ok(Self {
            port_open: bind_bounded(SID_PORT_OPEN)?,
            port_close: bind_bounded(SID_PORT_CLOSE)?,
            get_connection: bind_bounded(SID_GET_CONNECTION)?,
            get_slot_number: bind_bounded(SID_GET_SLOT_NUMBER)?,
            change_slot: bind_bounded(SID_CHANGE_SLOT)?,
        })
    }

    fn call1(client: &mut Client, word0: u32) -> Result<i32> {
        let mut send = [0u8; 4];
        put_u32(&mut send, 0, word0);
        let mut recv = [0u8; 8];
        // Upstream passes rpc_number 1 for every server.
        client.call(1, &send, &mut recv)?;
        Ok(get_u32(&recv, 1) as i32)
    }

    /// Open a port for multitap monitoring (`mtapPortOpen`).
    pub fn port_open(&mut self, port: u32) -> Result<i32> {
        Self::call1(&mut self.port_open, port)
    }

    /// Close a previously opened port (`mtapPortClose`).
    pub fn port_close(&mut self, port: u32) -> Result<i32> {
        Self::call1(&mut self.port_close, port)
    }

    /// Whether a multitap is connected on `port`
    /// (`mtapGetConnection`): 1 when present.
    pub fn get_connection(&mut self, port: u32) -> Result<i32> {
        Self::call1(&mut self.get_connection, port)
    }

    /// Slot count on `port` (1 = plain pad). Extension
    /// beyond upstream libmtap (server-side only there).
    pub fn get_slot_number(&mut self, port: u32) -> Result<i32> {
        Self::call1(&mut self.get_slot_number, port)
    }

    /// Select slot `slot` on `port`. Extension beyond
    /// upstream libmtap (server-side only there).
    pub fn change_slot(&mut self, port: u32, slot: u32) -> Result<i32> {
        let mut send = [0u8; 8];
        put_u32(&mut send, 0, port);
        put_u32(&mut send, 1, slot);
        let mut recv = [0u8; 8];
        self.change_slot.call(1, &send, &mut recv)?;
        Ok(get_u32(&recv, 1) as i32)
    }
}
