//! USB mouse client (ps2sdk `ee/rpc/mouse` libmouse port):
//! bind to the `PS2MOUSE_BIND_RPC_ID` (`0x0500c001`) IOP server
//! and drive the same commands as upstream `PS2Mouse*`:
//! read state, read mode, threshold, acceleration (fixed-point
//! <<16 on the wire), boundary, position, reset, enumeration,
//! double-click time and version.
//!
//! Deviations from the C client (Rust-idiomatic Result surface):
//! bind retries are bounded (2000 attempts, like
//! [`super::poweroff`]) instead of upstream's infinite loop;
//! getters return `Err` where upstream returns sentinel values
//! (`0xFF` for read mode, `-1` cast for others); a negative
//! acceleration is rejected with `SifError(-1)` before any RPC,
//! mirroring upstream's early `-1` return.

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// Mouse RPC service id (`PS2MOUSE_BIND_RPC_ID`).
pub const MOUSE_SID: i32 = 0x0500_C001;

/// `PS2MOUSE_READ`.
pub const CMD_READ: i32 = 0x1;
/// `PS2MOUSE_SETREADMODE`.
pub const CMD_SETREADMODE: i32 = 0x2;
/// `PS2MOUSE_GETREADMODE`.
pub const CMD_GETREADMODE: i32 = 0x3;
/// `PS2MOUSE_SETTHRES`.
pub const CMD_SETTHRES: i32 = 0x4;
/// `PS2MOUSE_GETTHRES`.
pub const CMD_GETTHRES: i32 = 0x5;
/// `PS2MOUSE_SETACCEL`.
pub const CMD_SETACCEL: i32 = 0x6;
/// `PS2MOUSE_GETACCEL`.
pub const CMD_GETACCEL: i32 = 0x7;
/// `PS2MOUSE_SETBOUNDARY`.
pub const CMD_SETBOUNDARY: i32 = 0x8;
/// `PS2MOUSE_GETBOUNDARY`.
pub const CMD_GETBOUNDARY: i32 = 0x9;
/// `PS2MOUSE_SETPOSITION`.
pub const CMD_SETPOSITION: i32 = 0xA;
/// `PS2MOUSE_RESET`.
pub const CMD_RESET: i32 = 0xB;
/// `PS2MOUSE_ENUM`.
pub const CMD_ENUM: i32 = 0xC;
/// `PS2MOUSE_SETDBLCLICKTIME`.
pub const CMD_SETDBLCLICKTIME: i32 = 0xD;
/// `PS2MOUSE_GETDBLCLICKTIME`.
pub const CMD_GETDBLCLICKTIME: i32 = 0xE;
/// `PS2MOUSE_GETVERSION`.
pub const CMD_GETVERSION: i32 = 0x20;

/// Differential read mode (`PS2MOUSE_READMODE_DIFF`).
pub const READMODE_DIFF: u32 = 0;
/// Absolute read mode (`PS2MOUSE_READMODE_ABS`).
pub const READMODE_ABS: u32 = 1;

/// Button 1 (`PS2MOUSE_BTN1`).
pub const BTN1: u32 = 1;
/// Button 2 (`PS2MOUSE_BTN2`).
pub const BTN2: u32 = 2;
/// Button 3 (`PS2MOUSE_BTN3`).
pub const BTN3: u32 = 4;
/// Button 1 double-click (`PS2MOUSE_BTN1DBL`).
pub const BTN1DBL: u32 = BTN1 << 8;
/// Button 2 double-click (`PS2MOUSE_BTN2DBL`).
pub const BTN2DBL: u32 = BTN2 << 8;
/// Button 3 double-click (`PS2MOUSE_BTN3DBL`).
pub const BTN3DBL: u32 = BTN3 << 8;

/// Mouse state (`mouse_data`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MouseData {
    /// X position/delta.
    pub x: i32,
    /// Y position/delta.
    pub y: i32,
    /// Wheel delta.
    pub wheel: i32,
    /// Buttons bitfield (+ double-click flags at <<8).
    pub buttons: u32,
}

fn put_u32(buf: &mut [u8], idx: usize, v: u32) {
    buf[idx * 4..idx * 4 + 4].copy_from_slice(&v.to_le_bytes());
}
fn put_i32(buf: &mut [u8], idx: usize, v: i32) {
    put_u32(buf, idx, v as u32);
}
fn get_u32(buf: &[u8], idx: usize) -> u32 {
    let b = &buf[idx * 4..idx * 4 + 4];
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}
fn get_i32(buf: &[u8], idx: usize) -> i32 {
    get_u32(buf, idx) as i32
}

/// USB mouse RPC client.
pub struct Mouse {
    client: Client,
}

impl Mouse {
    /// Bind to the mouse server (bounded retry loop mirroring
    /// upstream `PS2MouseInit`).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut bound = None;
        for _ in 0..2000 {
            let c = Client::bind(MOUSE_SID)?;
            if c.server_bound() {
                bound = Some(c);
                break;
            }
        }
        match bound {
            Some(client) => Ok(Self { client }),
            None => Err(SifError(E_RPC_BIND)),
        }
    }

    /// Whether the server was found at bind time.
    pub fn bound(&self) -> bool {
        self.client.server_bound()
    }

    fn call(&mut self, cmd: i32, send: &[u8], recv: &mut [u8]) -> Result<()> {
        self.client.call(cmd, send, recv)
    }

    fn send_word(&mut self, cmd: i32, word: u32) -> Result<()> {
        let mut send = [0u8; 128];
        put_u32(&mut send, 0, word);
        let mut recv = [0u8; 128];
        self.call(cmd, &send, &mut recv)
    }

    fn get_word(&mut self, cmd: i32) -> Result<u32> {
        let send = [0u8; 128];
        let mut recv = [0u8; 128];
        self.call(cmd, &send, &mut recv)?;
        Ok(get_u32(&recv, 0))
    }

    /// Read current mouse state (`PS2MouseRead`); in diff mode
    /// the deltas are consumed by the read, as upstream.
    pub fn read(&mut self) -> Result<MouseData> {
        let send = [0u8; 128];
        let mut recv = [0u8; 128];
        self.call(CMD_READ, &send, &mut recv)?;
        Ok(MouseData {
            x: get_i32(&recv, 0),
            y: get_i32(&recv, 1),
            wheel: get_i32(&recv, 2),
            buttons: get_u32(&recv, 3),
        })
    }

    /// Set read mode (`PS2MouseSetReadMode`).
    pub fn set_read_mode(&mut self, mode: u32) -> Result<()> {
        self.send_word(CMD_SETREADMODE, mode)
    }
    /// Get read mode (`PS2MouseGetReadMode`).
    pub fn get_read_mode(&mut self) -> Result<u32> {
        self.get_word(CMD_GETREADMODE)
    }
    /// Set acceleration threshold (`PS2MouseSetThres`).
    pub fn set_thres(&mut self, thres: u32) -> Result<()> {
        self.send_word(CMD_SETTHRES, thres)
    }
    /// Get acceleration threshold (`PS2MouseGetThres`).
    pub fn get_thres(&mut self) -> Result<u32> {
        self.get_word(CMD_GETTHRES)
    }
    /// Set acceleration factor (`PS2MouseSetAccel`); negative
    /// values are rejected before any RPC, as upstream.
    pub fn set_accel(&mut self, accel: f32) -> Result<()> {
        if accel < 0.0 {
            return Err(SifError(-1));
        }
        self.send_word(CMD_SETACCEL, (accel * 65536.0) as u32)
    }
    /// Get acceleration factor (`PS2MouseGetAccel`).
    pub fn get_accel(&mut self) -> Result<f32> {
        let fixed = self.get_word(CMD_GETACCEL)?;
        Ok(fixed as f32 / 65536.0)
    }
    /// Set absolute-mode boundary (`PS2MouseSetBoundary`).
    pub fn set_boundary(&mut self, minx: i32, maxx: i32, miny: i32, maxy: i32) -> Result<()> {
        let mut send = [0u8; 128];
        put_i32(&mut send, 0, minx);
        put_i32(&mut send, 1, maxx);
        put_i32(&mut send, 2, miny);
        put_i32(&mut send, 3, maxy);
        let mut recv = [0u8; 128];
        self.call(CMD_SETBOUNDARY, &send, &mut recv)
    }
    /// Get absolute-mode boundary (`PS2MouseGetBoundary`).
    pub fn get_boundary(&mut self) -> Result<(i32, i32, i32, i32)> {
        let send = [0u8; 128];
        let mut recv = [0u8; 128];
        self.call(CMD_GETBOUNDARY, &send, &mut recv)?;
        Ok((
            get_i32(&recv, 0),
            get_i32(&recv, 1),
            get_i32(&recv, 2),
            get_i32(&recv, 3),
        ))
    }
    /// Set absolute position, clamped server-side
    /// (`PS2MouseSetPosition`).
    pub fn set_position(&mut self, x: i32, y: i32) -> Result<()> {
        let mut send = [0u8; 128];
        put_i32(&mut send, 0, x);
        put_i32(&mut send, 1, y);
        let mut recv = [0u8; 128];
        self.call(CMD_SETPOSITION, &send, &mut recv)
    }
    /// Reset accumulated state (`PS2MouseReset`).
    pub fn reset(&mut self) -> Result<()> {
        let send = [0u8; 128];
        let mut recv = [0u8; 128];
        self.call(CMD_RESET, &send, &mut recv)
    }
    /// Number of connected mice (`PS2MouseEnum`).
    pub fn enum_devices(&mut self) -> Result<u32> {
        self.get_word(CMD_ENUM)
    }
    /// Set double-click window in ms (`PS2MouseSetDblClickTime`).
    pub fn set_dbl_click_time(&mut self, msec: u32) -> Result<()> {
        self.send_word(CMD_SETDBLCLICKTIME, msec)
    }
    /// Get double-click window in ms (`PS2MouseGetDblClickTIme`).
    pub fn get_dbl_click_time(&mut self) -> Result<u32> {
        self.get_word(CMD_GETDBLCLICKTIME)
    }
    /// Driver library version (`PS2MouseGetVersion`).
    pub fn get_version(&mut self) -> Result<u32> {
        self.get_word(CMD_GETVERSION)
    }
}
