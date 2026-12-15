//! Remote-control client for the RMMAN2 flavor (ps2sdk
//! librm type-2 path): bind to the `0x80000C01` IOP
//! server, INIT/OPEN/CLOSE/END/VERSION with the
//! sequential RMMAN2 command numbers and the compact
//! `cmd2` packet layout (result at word 1, data pointer
//! at word 2), plus REMOTE2_6 (Mechacon SCMD 0x20).
//! Frames use the `rmEEData2` layout (data, connected,
//! state, unused, frame).
//!
//! Deviations mirror [`super::remote`]: bounded bind,
//! `Err` on zero server results, reads are pure buffer
//! decodes (upstream type-2 `RMMan_Read` decode).

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `RMMAN2_RPC_ID`.
pub const RM2_SID: i32 = 0x8000_0C01u32.cast_signed();

/// `RMMAN2_RPCFUNC_END`.
pub const CMD_END: i32 = 1;
/// `RMMAN2_RPCFUNC_INIT`.
pub const CMD_INIT: i32 = 2;
/// `RMMAN2_RPCFUNC_CLOSE`.
pub const CMD_CLOSE: i32 = 3;
/// `RMMAN2_RPCFUNC_OPEN`.
pub const CMD_OPEN: i32 = 4;
/// `RMMAN2_RPCFUNC_VERSION`.
pub const CMD_VERSION: i32 = 5;
/// `RMMAN2_RPCFUNC_REMOTE2_6`.
pub const CMD_REMOTE2_6: i32 = 6;

/// Status: no key pressed (`RM_READY`).
pub const RM_READY: u32 = 0x005A_12FF;
/// Status: key pressed (`RM_KEYPRESSED`).
pub const RM_KEYPRESSED: u32 = 0x145A_12FF;

/// Decoded remote state (type-2 `RMMan_Read` decode).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Remote2Data {
    /// `RM_READY` or `RM_KEYPRESSED`.
    pub status: u32,
    /// Button word (bytes 1..3 plus high bits of byte 3).
    pub button: u32,
    /// Front-button bits.
    pub front_button: u32,
}

/// One DMA'd frame (`struct rmEEData2`), 48 bytes at the
/// head of each 128-byte buffer slot.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EeFrame2 {
    /// Raw status data.
    pub data: [u8; 32],
    /// Nonzero while connected.
    pub connected: u32,
    /// `RM_STATE_*`.
    pub state: u32,
    /// Unused.
    pub unused: u32,
    /// Frame counter (newest slot has the higher value).
    pub frame: u32,
}

/// Caller-owned double buffer (two 128-byte slots); keep
/// at a stable address while open (see [`super::remote`]).
#[repr(C, align(64))]
pub struct Remote2Buffer {
    slots: [[u8; 128]; 2],
}

impl Remote2Buffer {
    /// Zeroed buffer.
    pub fn new() -> Self {
        Self {
            slots: [[0; 128]; 2],
        }
    }

    /// Frame view of slot `idx` (0 or 1).
    pub fn frame(&self, idx: usize) -> &EeFrame2 {
        let slot = &self.slots[idx];
        unsafe { &*(slot.as_ptr() as *const EeFrame2) }
    }

    /// Newest frame (higher frame counter wins, slot 0 on ties).
    pub fn latest(&self) -> &EeFrame2 {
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

impl Default for Remote2Buffer {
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

/// RMMAN2 remote-control client.
pub struct Remote2 {
    client: Client,
}

impl Remote2 {
    /// Bind (bounded) and INIT (`RMMan_Init` type-2 path).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut bound = None;
        for _ in 0..2000 {
            let c = Client::bind(RM2_SID)?;
            if c.server_bound() {
                bound = Some(c);
                break;
            }
        }
        let mut remote = match bound {
            Some(client) => Self { client },
            None => return Err(SifError(E_RPC_BIND)),
        };
        if remote.call_result(CMD_INIT, 0)? == 0 {
            return Err(SifError(-1));
        }
        Ok(remote)
    }

    fn call_result(&mut self, command: i32, data: u32) -> Result<i32> {
        let mut send = [0u8; 128];
        put_u32(&mut send, 0, command as u32);
        put_u32(&mut send, 2, data);
        let mut recv = [0u8; 128];
        self.client.call(0, &send, &mut recv)?;
        Ok(get_u32(&recv, 1) as i32)
    }

    /// Open the (single) port with `buffer` as DMA target
    /// (`RMMan_Open` ignores port/slot for rmman2 upstream).
    pub fn open(&mut self, buffer: &mut Remote2Buffer) -> Result<()> {
        let addr = buffer as *mut Remote2Buffer as u32;
        if self.call_result(CMD_OPEN, addr)? == 0 {
            return Err(SifError(-1));
        }
        Ok(())
    }

    /// Close (`RMMan_Close`).
    pub fn close(&mut self) -> Result<()> {
        let r = self.call_result(CMD_CLOSE, 0)?;
        if r == 0 {
            return Err(SifError(-1));
        }
        Ok(())
    }

    /// End all remote communication (`RMMan_End`).
    pub fn end(&mut self) -> Result<()> {
        let r = self.call_result(CMD_END, 0)?;
        if r == 0 {
            return Err(SifError(-1));
        }
        Ok(())
    }

    /// rmman2 module version word (`0x0204` for v2.4).
    pub fn version(&mut self) -> Result<u32> {
        Ok(self.call_result(CMD_VERSION, 0)? as u32)
    }

    /// REMOTE2_6 query (`RMMan_Remote2_6` upstream):
    /// returns `(result, byte)`; byte valid when result != 0.
    pub fn remote_2_6(&mut self) -> Result<(i32, u8)> {
        let mut send = [0u8; 128];
        put_u32(&mut send, 0, CMD_REMOTE2_6 as u32);
        let mut recv = [0u8; 128];
        self.client.call(0, &send, &mut recv)?;
        Ok((get_u32(&recv, 1) as i32, recv[8]))
    }

    /// Decode the newest frame (upstream type-2 read).
    pub fn read(&self, buffer: &Remote2Buffer) -> Remote2Data {
        let d = &buffer.latest().data;
        let status = if d[0] == 0x14 { RM_KEYPRESSED } else { RM_READY };
        let button = if status == RM_KEYPRESSED {
            d[1] as u32 | ((d[2] as u32) << 8) | (((d[3] & !7) as u32) << 16)
        } else {
            0
        };
        Remote2Data {
            status,
            button,
            front_button: (d[3] & 7) as u32 | (d[4] as u32),
        }
    }

    /// `(connected, state)` of the newest frame.
    pub fn link_state(&self, buffer: &Remote2Buffer) -> (bool, u32) {
        let f = buffer.latest();
        (f.connected != 0, f.state)
    }
}
