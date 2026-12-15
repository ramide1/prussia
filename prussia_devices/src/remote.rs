//! Remote-control client (ps2sdk `ee/rpc/remote` librm
//! port, original `rmman` variant only): bind to the
//! `0x80000C00` IOP server, INIT/OPEN/CLOSE/END/VERSION
//! over the 128-byte `rmRpcPacket`, and decode the DMA'd
//! state frames from a caller-owned [`RemoteBuffer`].
//!
//! The `rmman2`/`rmmanx` flavours (CDVD SCMD based, EE
//! data layout swapped) are not supported by the IOP
//! module; upstream's dual-SID autodetect collapses to
//! the single original SID here.
//!
//! Deviations from the C client (documented):
//! - bind retries are bounded (2000 attempts, like
//!   [`super::mouse`]) instead of upstream's search loop;
//!   `init` returns `Err` where upstream returns 0.
//! - `open`/`init` map a zero server result to
//!   `SifError(-1)` instead of returning it verbatim.
//! - Reads are pure buffer decodes ([`Remote::read`]),
//!   mirroring upstream `RMMan_Read` (which copies the
//!   first 8 data bytes for the original flavour);
//!   `connected`/`state` are exposed alongside.

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `RMMAN_RPC_ID`.
pub const RM_SID: i32 = 0x8000_0C00u32.cast_signed();

/// `RMMAN_RPCFUNC_END`.
pub const CMD_END: i32 = 1;
/// `RMMAN_RPCFUNC_INIT`.
pub const CMD_INIT: i32 = 3;
/// `RMMAN_RPCFUNC_CLOSE`.
pub const CMD_CLOSE: i32 = 4;
/// `RMMAN_RPCFUNC_OPEN`.
pub const CMD_OPEN: i32 = 5;
/// `RMMAN_RPCFUNC_VERSION`.
pub const CMD_VERSION: i32 = 7;

/// `RM_STATE_DISCONN`.
pub const STATE_DISCONN: u32 = 0;
/// `RM_STATE_FINDRM`.
pub const STATE_FINDRM: u32 = 1;
/// `RM_STATE_EXECCMD`.
pub const STATE_EXECCMD: u32 = 2;
/// `RM_STATE_STABLE`.
pub const STATE_STABLE: u32 = 3;

/// Decoded remote state (`struct remote_data`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RemoteData {
    /// Status word (first data word).
    pub status: u32,
    /// Button word (second data word).
    pub button: u32,
    /// Front-button word (third data word).
    pub front_button: u32,
}

/// One DMA'd frame (`struct rmEEData`), 48 bytes at the head
/// of each 128-byte buffer slot.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EeFrame {
    /// Raw status data (first 8 bytes decode to
    /// [`RemoteData`]).
    pub data: [u8; 32],
    /// Frame counter (newest slot has the higher value).
    pub frame: u32,
    /// Unused.
    pub unused: u32,
    /// Nonzero while the receiver is connected.
    pub connected: u32,
    /// One of the `STATE_*` values.
    pub state: u32,
}

/// Caller-owned double buffer the IOP DMAs state frames
/// into (two 128-byte slots). Keep it at a stable address
/// while the port is open: the IOP stores the pointer.
#[repr(C, align(64))]
pub struct RemoteBuffer {
    slots: [[u8; 128]; 2],
}

impl RemoteBuffer {
    /// Zeroed buffer.
    pub fn new() -> Self {
        Self {
            slots: [[0; 128]; 2],
        }
    }

    /// Frame view of slot `idx` (0 or 1).
    pub fn frame(&self, idx: usize) -> &EeFrame {
        let slot = &self.slots[idx];
        unsafe { &*(slot.as_ptr() as *const EeFrame) }
    }

    /// Newest frame (upstream `rmGetDmaStr`: the slot with
    /// the higher frame counter, slot 0 on ties).
    pub fn latest(&self) -> &EeFrame {
        prussia_kernel::sync_dcache(
            self.slots.as_ptr() as *const u8,
            unsafe { self.slots.as_ptr().add(1) } as *const u8,
        );
        if self.frame(0).frame < self.frame(1).frame {
            self.frame(1)
        } else {
            self.frame(0)
        }
    }
}

impl Default for RemoteBuffer {
    fn default() -> Self {
        Self::new()
    }
}

fn put_u32(buf: &mut [u8], idx: usize, v: u32) {
    buf[idx * 4..idx * 4 + 4].copy_from_slice(&v.to_le_bytes());
}
fn get_u32(buf: &[u8], idx: usize) -> u32 {
    let b = &buf[idx * 4..idx * 4 + 4];
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

/// Remote-control client over the `rmman` RPC server.
pub struct Remote {
    client: Client,
    port: i32,
    slot: i32,
}

impl Remote {
    /// Bind to the rmman server (bounded) and INIT it
    /// (`RMMan_Init`).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut bound = None;
        for _ in 0..2000 {
            let c = Client::bind(RM_SID)?;
            if c.server_bound() {
                bound = Some(c);
                break;
            }
        }
        let mut remote = match bound {
            Some(client) => Self {
                client,
                port: 0,
                slot: 0,
            },
            None => return Err(SifError(E_RPC_BIND)),
        };
        if remote.call_result(CMD_INIT, 0, 0, 0)? == 0 {
            return Err(SifError(-1));
        }
        Ok(remote)
    }

    fn call_result(
        &mut self,
        command: i32,
        port: i32,
        slot: i32,
        data: u32,
    ) -> Result<i32> {
        let mut send = [0u8; 128];
        put_u32(&mut send, 0, command as u32);
        put_u32(&mut send, 1, port as u32);
        put_u32(&mut send, 2, slot as u32);
        put_u32(&mut send, 4, data);
        let mut recv = [0u8; 128];
        // Upstream passes rpc_number 0 and dispatches on
        // the in-packet command field.
        self.client.call(0, &send, &mut recv)?;
        Ok(get_u32(&recv, 3) as i32)
    }

    /// Open a port/slot with `buffer` as the DMA target
    /// (`RMMan_Open`). The buffer address must stay stable
    /// until [`Remote::close`].
    pub fn open(&mut self, port: i32, slot: i32, buffer: &mut RemoteBuffer) -> Result<()> {
        let addr = buffer as *mut RemoteBuffer as u32;
        if self.call_result(CMD_OPEN, port, slot, addr)? == 0 {
            return Err(SifError(-1));
        }
        self.port = port;
        self.slot = slot;
        Ok(())
    }

    /// Close the opened port/slot (`RMMan_Close`).
    /// NOTE: upstream's close handshake only completes on
    /// the FINDRM fast path (see the IOP crate docs); this
    /// mirrors the RPC faithfully.
    pub fn close(&mut self) -> Result<()> {
        let r = self.call_result(CMD_CLOSE, self.port, self.slot, 0)?;
        Ok(if r == 0 {
            return Err(SifError(-1));
        })
    }

    /// End all remote communication (`RMMan_End`).
    pub fn end(&mut self) -> Result<()> {
        let r = self.call_result(CMD_END, 0, 0, 0)?;
        Ok(if r == 0 {
            return Err(SifError(-1));
        })
    }

    /// rmman module version word (`RMMan_GetModuleVersion`,
    /// `0x0110` for v1.16).
    pub fn version(&mut self) -> Result<u32> {
        Ok(self.call_result(CMD_VERSION, 0, 0, 0)? as u32)
    }

    /// Decode the newest DMA frame (`RMMan_Read`): the
    /// first 8 data bytes for the original flavour.
    pub fn read(&self, buffer: &RemoteBuffer) -> RemoteData {
        let d = &buffer.latest().data;
        let word = |i: usize| {
            u32::from_le_bytes([d[i * 4], d[i * 4 + 1], d[i * 4 + 2], d[i * 4 + 3]])
        };
        RemoteData {
            status: word(0),
            button: word(1),
            front_button: word(2),
        }
    }

    /// `(connected, state)` of the newest frame.
    pub fn link_state(&self, buffer: &RemoteBuffer) -> (bool, u32) {
        let f = buffer.latest();
        (f.connected != 0, f.state)
    }
}
