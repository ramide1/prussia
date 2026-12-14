//! DualShock pad client over SIF RPC (ps2sdk `libpad` equivalent).
//!
//! Supports both padman protocol generations: OLD (rom0 padman,
//! sids 0x8000010f/0x8000011f) and NEW (padman.irx, sids
//! 0x80000100/0x80000101), auto-detected at init exactly like libpad.
//! Frame data arrives via IOP DMA into the caller-owned pad area
//! (double-buffered by the IOP), so buffers here are static/owned
//! 64-byte-aligned storage, never stack DMA targets from the IOP side
//! beyond the pad area the IOP itself manages.

#![no_std]
#![deny(missing_docs)]

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError};

const BIND1_NEW: i32 = 0x8000_0100u32 as i32;
const BIND2_NEW: i32 = 0x8000_0101u32 as i32;
const BIND1_OLD: i32 = 0x8000_010fu32 as i32;
const BIND2_OLD: i32 = 0x8000_011fu32 as i32;

/// Pad connection state (`PAD_STATE_*`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum PadState {
    /// No pad present.
    Disconnected = 0,
    /// Searching for a pad.
    FindPad = 1,
    /// Analog mode detection in progress.
    FindCtp1 = 2,
    /// Executing a command.
    ExecCmd = 5,
    /// Stable / ready.
    Stable = 6,
    /// Error.
    Error = 7,
    /// Unrecognised state byte (raw value preserved by caller if needed).
    Unknown = 0xff,
}

impl PadState {
    fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::Disconnected,
            1 => Self::FindPad,
            2 => Self::FindCtp1,
            5 => Self::ExecCmd,
            6 => Self::Stable,
            7 => Self::Error,
            _ => Self::Unknown,
        }
    }
    /// Raw byte value.
    pub fn raw(self) -> u8 {
        self as u8
    }
}

/// Pad request state (`PAD_RSTAT_*`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum PadReqState {
    /// Complete.
    Complete = 0,
    /// Failed.
    Failed = 1,
    /// Busy.
    Busy = 2,
    /// Unrecognised.
    Unknown = 0xff,
}

impl PadReqState {
    fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::Complete,
            1 => Self::Failed,
            2 => Self::Busy,
            _ => Self::Unknown,
        }
    }
}

/// Button bits (active-low on the wire, as in libpad's `PAD_*` defines).
pub mod btn {
    /// SELECT
    pub const SELECT: u16 = 0x0001;
    /// L3
    pub const L3: u16 = 0x0002;
    /// R3
    pub const R3: u16 = 0x0004;
    /// START
    pub const START: u16 = 0x0008;
    /// UP
    pub const UP: u16 = 0x0010;
    /// RIGHT
    pub const RIGHT: u16 = 0x0020;
    /// DOWN
    pub const DOWN: u16 = 0x0040;
    /// LEFT
    pub const LEFT: u16 = 0x0080;
    /// L2
    pub const L2: u16 = 0x0100;
    /// R2
    pub const R2: u16 = 0x0200;
    /// L1
    pub const L1: u16 = 0x0400;
    /// R1
    pub const R1: u16 = 0x0800;
    /// TRIANGLE
    pub const TRIANGLE: u16 = 0x1000;
    /// CIRCLE
    pub const CIRCLE: u16 = 0x2000;
    /// CROSS
    pub const CROSS: u16 = 0x4000;
    /// SQUARE
    pub const SQUARE: u16 = 0x8000;
}

/// `struct padButtonStatus` (packed, 32 bytes as transferred).
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
pub struct ButtonStatus {
    /// Data-valid flag.
    pub ok: u8,
    /// Pad mode/type byte.
    pub mode: u8,
    /// Button bits (active-low).
    pub btns: u16,
    /// Right stick horizontal.
    pub rjoy_h: u8,
    /// Right stick vertical.
    pub rjoy_v: u8,
    /// Left stick horizontal.
    pub ljoy_h: u8,
    /// Left stick vertical.
    pub ljoy_v: u8,
    /// Pressure: right.
    pub right_p: u8,
    /// Pressure: left.
    pub left_p: u8,
    /// Pressure: up.
    pub up_p: u8,
    /// Pressure: down.
    pub down_p: u8,
    /// Pressure: triangle.
    pub triangle_p: u8,
    /// Pressure: circle.
    pub circle_p: u8,
    /// Pressure: cross.
    pub cross_p: u8,
    /// Pressure: square.
    pub square_p: u8,
    /// Pressure: L1.
    pub l1_p: u8,
    /// Pressure: R1.
    pub r1_p: u8,
    /// Pressure: L2.
    pub l2_p: u8,
    /// Pressure: R2.
    pub r2_p: u8,
    /// Unknown bytes.
    pub unkn16: [u8; 12],
}

impl ButtonStatus {
    /// Buttons currently pressed (active bits converted to set = pressed).
    pub fn pressed(&self) -> u16 {
        !self.btns
    }
    /// Whether a given `btn::*` mask is pressed.
    pub fn is_pressed(&self, mask: u16) -> bool {
        self.pressed() & mask != 0
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Proto {
    Old,
    New,
}

#[repr(C, align(64))]
struct OpenSlot {
    frame: u32,
    open_slots: [u32; 2],
    padding: [u8; 116],
}

static mut OPEN_SLOT: OpenSlot = OpenSlot {
    frame: 0,
    open_slots: [0; 2],
    padding: [0; 116],
};

/// Initialised pad subsystem (both RPC clients bound).
pub struct Pad {
    client0: Client,
    #[allow(dead_code)]
    client1: Client,
    proto: Proto,
}

fn buf_word(buf: &[u8; 128], word: usize) -> i32 {
    i32::from_ne_bytes([buf[word * 4], buf[word * 4 + 1], buf[word * 4 + 2], buf[word * 4 + 3]])
}

fn buf_set_word(buf: &mut [u8; 128], word: usize, v: i32) {
    buf[word * 4..word * 4 + 4].copy_from_slice(&v.to_ne_bytes());
}

impl Pad {
    /// Detect padman protocol and bind both RPC clients (`padInit`).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut proto = None;
        let mut client0 = None;
        for _ in 0..2000 {
            for (sid, p) in [(BIND1_NEW, Proto::New), (BIND1_OLD, Proto::Old)] {
                let c = Client::bind(sid)?;
                if c.server_bound() {
                    proto = Some(p);
                    client0 = Some(c);
                    break;
                }
            }
            if client0.is_some() {
                break;
            }
        }
        let (proto, mut client0) = match (proto, client0) {
            (Some(p), Some(c)) => (p, c),
            _ => return Err(SifError(-1)),
        };
        let sid2 = match proto {
            Proto::New => BIND2_NEW,
            Proto::Old => BIND2_OLD,
        };
        let mut client1 = None;
        for _ in 0..2000 {
            let c = Client::bind(sid2)?;
            if c.server_bound() {
                client1 = Some(c);
                break;
            }
        }
        let client1 = match client1 {
            Some(c) => c,
            None => return Err(SifError(-3)),
        };
        let mut pad = Self {
            client0,
            client1,
            proto,
        };
        if proto == Proto::New {
            // PAD_RPCCMD_INIT with statBuf = openSlot.
            let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
            buf_set_word(&mut buffer, 0, 0x10);
            let stat_buf = unsafe { core::ptr::addr_of_mut!(OPEN_SLOT) as usize };
            buffer[16..20].copy_from_slice(&(stat_buf as i32).to_ne_bytes());
            let send = unsafe {
                core::slice::from_raw_parts(buffer.as_ptr(), 128)
            };
            let recv = unsafe {
                core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128)
            };
            let _ = pad.client0.call(1, send, recv);
            let _ = buf_word(&buffer, 3);
        }
        Ok(pad)
    }

    fn call_buffer(&mut self, buffer: &mut [u8; 128]) -> Result<i32> {
        let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
        self.client0.call(1, send, recv)?;
        Ok(buf_word(buffer, 3))
    }

    /// Maximum number of ports (1 or 2 typical).
    pub fn port_max(&mut self) -> Result<i32> {
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        let cmd = match self.proto {
            Proto::Old => 0x8000_010bu32 as i32,
            Proto::New => 0x0c,
        };
        buf_set_word(&mut buffer, 0, cmd);
        self.call_buffer(&mut buffer)
    }

    /// Open a pad port/slot. The returned [`PadPort`] owns the 256-byte
    /// double-buffered pad area the IOP DMAs frame data into.
    pub fn open(&mut self, port: u32, slot: u32) -> Result<PadPort<'_>> {
        if port >= 2 || slot >= 8 {
            return Err(SifError(-1));
        }
        let proto = self.proto;
        init_pad_area(proto);
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        let cmd = match proto {
            Proto::Old => 0x8000_0100u32 as i32,
            Proto::New => 0x01,
        };
        buf_set_word(&mut buffer, 0, cmd);
        buf_set_word(&mut buffer, 1, port as i32);
        buf_set_word(&mut buffer, 2, slot as i32);
        // padArea pointer at word 4 (offset 16), per padOpenArgs layout:
        // command@0, port@4, slot@8, unknown@12, padArea@16.
        let area_ptr =
            unsafe { core::ptr::addr_of_mut!(PAD_AREA) as *mut u8 as i32 };
        buffer[16..20].copy_from_slice(&area_ptr.to_ne_bytes());
        let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
        self.client0.call(1, send, recv)?;
        let result = buf_word(&buffer, 3);
        if result == 0 {
            return Err(SifError(result));
        }
        Ok(PadPort {
            pad: self,
            port,
            slot,
        })
    }
}

/// 256-byte pad area (2x128B double buffers), 64-aligned.
#[repr(C, align(64))]
struct PadArea {
    data: [u8; 256],
}

// Single-instance DMA target area (IOP DMA must not target EE stack).
static mut PAD_AREA: PadArea = PadArea { data: [0; 256] };
static mut RPC_BUF: AlignedBuf128 = AlignedBuf128([0; 128]);

#[repr(C, align(64))]
struct AlignedBuf128([u8; 128]);

impl PadArea {
    fn as_ptr(&self) -> *mut u8 {
        self.data.as_ptr() as *mut u8
    }
    fn init_for(&mut self, proto: Proto) {
        for_half(&mut self.data[..128], proto);
        for_half(&mut self.data[128..], proto);
    }
}

fn init_pad_area(proto: Proto) {
    let area = unsafe { &mut *core::ptr::addr_of_mut!(PAD_AREA) };
    area.data = [0; 256];
    area.init_for(proto);
}

fn for_half(half: &mut [u8], proto: Proto) {
    // data[] = 0xff (no buttons), frame=0, state=EXECCMD(5), reqState=BUSY(2)
    match proto {
        Proto::New => {
            for b in &mut half[0..32] {
                *b = 0xff;
            }
            // frame@88, findRetries@92, length@96 zeroed already; state@112, reqState@113
            half[112] = 5;
            half[113] = 2;
        }
        Proto::Old => {
            // frame@0 zeroed; state@4, reqState@5, ok@6; data@8..40 = 0xff
            half[4] = 5;
            half[5] = 2;
            half[6] = 0;
            for b in &mut half[8..40] {
                *b = 0xff;
            }
        }
    }
}

/// An opened pad port.
pub struct PadPort<'a> {
    pad: &'a mut Pad,
    port: u32,
    slot: u32,
}

impl<'a> PadPort<'a> {
    fn init_area(&mut self) {
        init_pad_area(self.pad.proto);
    }
    fn area_data(&self) -> &[u8; 256] {
        unsafe { &(*core::ptr::addr_of!(PAD_AREA)).data }
    }
}

impl<'a> PadPort<'a> {
    fn newest(&self) -> &[u8; 128] {
        // SyncDCache equivalent (whole-cache invalidate), then pick the
        // buffer with the larger frame counter.
        let data = self.area_data();
        prussia_kernel::invalid_dcache(data.as_ptr(), unsafe { data.as_ptr().add(256) });
        let frame = |off: usize| -> u32 {
            let base = match self.pad.proto {
                Proto::New => off + 88,
                Proto::Old => off,
            };
            u32::from_ne_bytes([
                data[base],
                data[base + 1],
                data[base + 2],
                data[base + 3],
            ])
        };
        let off = if frame(0) < frame(128) { 128 } else { 0 };
        unsafe { &*(data.as_ptr().add(off) as *const [u8; 128]) }
    }

    fn state_byte(&self) -> u8 {
        let half = self.newest();
        match self.pad.proto {
            Proto::New => half[112],
            Proto::Old => half[4],
        }
    }

    fn req_state_byte(&self) -> u8 {
        let half = self.newest();
        match self.pad.proto {
            Proto::New => half[113],
            Proto::Old => half[5],
        }
    }

    /// Current pad state.
    pub fn state(&self) -> PadState {
        let st = PadState::from_raw(self.state_byte());
        if st == PadState::Stable && self.req_state() == PadReqState::Busy {
            return PadState::ExecCmd;
        }
        if st == PadState::Error {
            if let Proto::New = self.pad.proto {
                let half = self.newest();
                if half[92] != 0 {
                    // findPadRetries nonzero -> FINDPAD (libpad rule)
                    return PadState::FindPad;
                }
            }
        }
        st
    }

    /// Current request state.
    pub fn req_state(&self) -> PadReqState {
        PadReqState::from_raw(self.req_state_byte())
    }

    /// Read the latest button data; returns bytes copied into `out`.
    pub fn read(&self, out: &mut ButtonStatus) -> usize {
        let half = self.newest();
        let (data_off, len_off) = match self.pad.proto {
            Proto::New => (0usize, 96usize),
            Proto::Old => (8usize, 40usize),
        };
        let len = u32::from_ne_bytes([
            half[len_off],
            half[len_off + 1],
            half[len_off + 2],
            half[len_off + 3],
        ]) as usize;
        let n = core::cmp::min(len, core::mem::size_of::<ButtonStatus>());
        if n == 0 {
            return 0;
        }
        unsafe {
            core::ptr::copy_nonoverlapping(
                half.as_ptr().add(data_off) as *const u8,
                out as *mut ButtonStatus as *mut u8,
                n,
            );
        }
        n
    }

    /// `PAD_MODETABLE`-style info selectors for [`PadPort::info_mode`].
    pub const MODE_CUR_ID: i32 = 1;
    /// Info selector: current extended mode id.
    pub const MODE_CUR_EXID: i32 = 2;
    /// Info selector: current mode offset.
    pub const MODE_CUR_OFFS: i32 = 3;
    /// Info selector: mode table entry.
    pub const MODE_TABLE: i32 = 4;

    fn rpc_words(&mut self, words: &[(usize, i32)]) -> Result<i32> {
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        for b in buffer.iter_mut() {
            *b = 0;
        }
        for &(idx, v) in words {
            buf_set_word(&mut buffer, idx, v);
        }
        self.pad.call_buffer(&mut buffer)
    }

    /// Button mask (`padGetButtonMask`): bits for buttons supporting
    /// pressure mode; see [`PadPort::enter_press_mode`].
    pub fn get_button_mask(&mut self) -> Result<i32> {
        let cmd = match self.pad.proto {
            Proto::Old => 0x8000_0108u32 as i32,
            Proto::New => 0x09,
        };
        self.rpc_words(&[(0, cmd), (1, self.port as i32), (2, self.slot as i32)])
    }

    /// Set pressure-button info mask (`padSetButtonInfo`).
    pub fn set_button_info(&mut self, info: i32) -> Result<i32> {
        let cmd = match self.pad.proto {
            Proto::Old => 0x8000_0109u32 as i32,
            Proto::New => 0x0a,
        };
        // Result lives at word 4 for this call (padSetButtonInfoResult).
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        for b in buffer.iter_mut() {
            *b = 0;
        }
        buf_set_word(&mut buffer, 0, cmd);
        buf_set_word(&mut buffer, 1, self.port as i32);
        buf_set_word(&mut buffer, 2, self.slot as i32);
        buf_set_word(&mut buffer, 3, info);
        let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
        self.pad.client0.call(1, send, recv)?;
        Ok(buf_word(&buffer, 4))
    }

    /// Enter pressure mode for all buttons (`padEnterPressMode`).
    pub fn enter_press_mode(&mut self) -> Result<i32> {
        self.set_button_info(0xfff)
    }

    /// Exit pressure mode (`padExitPressMode`).
    pub fn exit_press_mode(&mut self) -> Result<i32> {
        self.set_button_info(0)
    }

    /// Whether pressure mode is active for all buttons (`padInfoPressMode`).
    pub fn info_press_mode(&mut self) -> Result<bool> {
        Ok(self.get_button_mask()? ^ 0x3ffff == 0)
    }

    /// Set main mode (`padSetMainMode`): 0 = digital, 1 = dualshock.
    pub fn set_main_mode(&mut self, mode: i32, lock: i32) -> Result<i32> {
        let cmd = match self.pad.proto {
            Proto::Old => 0x8000_0105u32 as i32,
            Proto::New => 0x06,
        };
        self.rpc_words(&[
            (0, cmd),
            (1, self.port as i32),
            (2, self.slot as i32),
            (3, mode),
            (4, lock),
        ])
    }

    /// Mode information (`padInfoMode`): NEW reads the shared pad area,
    /// OLD goes through RPC and marks reqState busy on success.
    pub fn info_mode(&mut self, info_mode: i32, index: i32) -> i32 {
        match self.pad.proto {
            Proto::Old => {
                let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
                for b in buffer.iter_mut() {
                    *b = 0;
                }
                buf_set_word(&mut buffer, 0, 0x8000_0104u32 as i32);
                buf_set_word(&mut buffer, 1, self.port as i32);
                buf_set_word(&mut buffer, 2, self.slot as i32);
                buf_set_word(&mut buffer, 3, info_mode);
                buf_set_word(&mut buffer, 4, index);
                let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
                let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
                match self.pad.client0.call(1, send, recv) {
                    Ok(()) => {
                        let r = buf_word(&buffer, 5);
                        if r == 1 {
                            self.set_req_state_busy();
                        }
                        r
                    }
                    Err(_) => 0,
                }
            }
            Proto::New => {
                let half = self.newest();
                let mode_cur_id = half[101];
                let mode_config = half[100];
                let nr_of_modes = half[104];
                let mode_cur_offs = half[105];
                let current_task = half[114];
                let req_state = half[113];
                if current_task != 1 || req_state == 2 {
                    return 0;
                }
                match info_mode {
                    Self::MODE_CUR_ID => {
                        if mode_cur_id == 0xf3 {
                            0
                        } else {
                            (mode_cur_id >> 4) as i32
                        }
                    }
                    Self::MODE_CUR_EXID => {
                        if mode_config == current_task || mode_cur_offs >= 4 {
                            0
                        } else {
                            let off = 80 + mode_cur_offs as usize * 2;
                            u16::from_ne_bytes([half[off], half[off + 1]]) as i32
                        }
                    }
                    Self::MODE_CUR_OFFS => {
                        if mode_config == 0 {
                            0
                        } else {
                            mode_cur_offs as i32
                        }
                    }
                    Self::MODE_TABLE => {
                        if mode_config != 0 {
                            if index == -1 {
                                return nr_of_modes as i32;
                            } else if index >= 0
                                && (index as u32) < nr_of_modes as u32
                                && index <= 4
                            {
                                let off = 80 + index as usize * 2;
                                return u16::from_ne_bytes([half[off], half[off + 1]]) as i32;
                            }
                        }
                        0
                    }
                    _ => 0,
                }
            }
        }
    }

    fn set_req_state_busy(&mut self) {
        // Write reqState=BUSY(2) into the newest pad-area half.
        let off = {
            let data = self.area_data();
            let frame = |o: usize| -> u32 {
                let base = match self.pad.proto {
                    Proto::New => o + 88,
                    Proto::Old => o,
                };
                u32::from_ne_bytes([data[base], data[base + 1], data[base + 2], data[base + 3]])
            };
            if frame(0) < frame(128) {
                128
            } else {
                0
            }
        };
        let area = unsafe { &mut *core::ptr::addr_of_mut!(PAD_AREA) };
        match self.pad.proto {
            Proto::New => area.data[off + 113] = 2,
            Proto::Old => area.data[off + 5] = 2,
        }
    }

    /// Close this port (`padPortClose`).
    pub fn close(mut self) -> Result<i32> {
        self.do_close()
    }

    fn do_close(&mut self) -> Result<i32> {
        let _ = self.port;
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        let cmd = match self.pad.proto {
            Proto::Old => 0x8000_010du32 as i32,
            Proto::New => 0x0e,
        };
        buf_set_word(&mut buffer, 0, cmd);
        buf_set_word(&mut buffer, 1, self.port as i32);
        buf_set_word(&mut buffer, 2, self.slot as i32);
        buf_set_word(&mut buffer, 4, 1);
        self.pad.call_buffer(&mut buffer)
    }
}

impl Drop for PadPort<'_> {
    fn drop(&mut self) {
        let _ = self.do_close();
    }
}
