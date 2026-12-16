//! DualShock pad client over SIF RPC (ps2sdk `libpad` equivalent).
//!
//! Legacy `input`/`inputx` (ps2sdk `ee/input`, a pre-libpad API
//! surface over this same client) are shimmed in the `legacy`
//! module (`LegacyPad`, transliteration of `input.c`; the
//! multitap `_XINPUT` variant collapses onto the same code
//! path here — slot handling goes through `PadPort`).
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

pub mod legacy;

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

/// `padStateInt2String`: name of a pad-state raw value (indices
/// 3 and 4 are empty upstream; out-of-range yields `""`).
pub fn state_int_to_string(state: i32) -> &'static str {
    match state {
        0 => "DISCONNECT",
        1 => "FINDPAD",
        2 => "FINDCTP1",
        5 => "EXECCMD",
        6 => "STABLE",
        7 => "ERROR",
        _ => "",
    }
}

/// `padReqStateInt2String`: name of a pad-request-state raw value.
pub fn req_state_int_to_string(state: i32) -> &'static str {
    match state {
        0 => "COMPLETE",
        1 => "FAILED",
        2 => "BUSY",
        _ => "",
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

    /// Pad connection query (`padGetConnection`): NEW protocol
    /// reads the shared open-slot bitmap; OLD (and any
    /// out-of-range query) reports connected (1), as upstream.
    pub fn connection(&self, port: u32, slot: u32) -> i32 {
        if self.proto != Proto::New || port >= 2 || slot >= 32 {
            return 1;
        }
        let open = unsafe { &*core::ptr::addr_of!(OPEN_SLOT) };
        ((open.open_slots[port as usize] >> slot) & 1) as i32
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

    /// Actuator information (`padInfoAct`): OLD goes through RPC
    /// (result at word 5, reqState marked busy on success); NEW
    /// reads the pad area (`actData[actuator][cmd]` at offset 48,
    /// actuator -1 = actuator count). Returns 0 on any invalid
    /// query, exactly upstream.
    pub fn info_act(&mut self, actuator: i32, cmd: i32) -> i32 {
        match self.pad.proto {
            Proto::Old => {
                let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
                for b in buffer.iter_mut() {
                    *b = 0;
                }
                buf_set_word(&mut buffer, 0, 0x8000_0102u32 as i32);
                buf_set_word(&mut buffer, 1, self.port as i32);
                buf_set_word(&mut buffer, 2, self.slot as i32);
                buf_set_word(&mut buffer, 3, actuator);
                buf_set_word(&mut buffer, 4, cmd);
                let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
                let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
                if self.pad.client0.call(1, send, recv).is_err() {
                    return 0;
                }
                let result = buf_word(&buffer, 5);
                if result == 1 {
                    self.set_req_state_busy();
                }
                result
            }
            Proto::New => {
                let half = self.newest();
                if half[114] != 1 {
                    return 0;
                }
                if half[100] < 2 {
                    return 0;
                }
                let nr = half[106] as i32;
                if actuator >= nr {
                    return 0;
                }
                if actuator == -1 {
                    return nr;
                }
                if !(0..8).contains(&actuator) || !(0..4).contains(&cmd) {
                    return 0;
                }
                half[48 + actuator as usize * 4 + cmd as usize] as i32
            }
        }
    }

    fn set_act(&mut self, align: &[i8; 6], direct: bool) -> Result<i32> {
        // PAD_RPCCMD_SET_ACTDIR/SET_ACTALIGN (NEW 0x07/0x08,
        // OLD 0x80000106/0x80000107); align bytes at offset 12,
        // result at word 5. Only align marks reqState busy
        // upstream (direct does not) — preserved.
        let cmd = match (self.pad.proto, direct) {
            (Proto::New, true) => 0x07,
            (Proto::New, false) => 0x08,
            (Proto::Old, true) => 0x8000_0106u32 as i32,
            (Proto::Old, false) => 0x8000_0107u32 as i32,
        };
        let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(RPC_BUF)).0 };
        for b in buffer.iter_mut() {
            *b = 0;
        }
        buf_set_word(&mut buffer, 0, cmd);
        buf_set_word(&mut buffer, 1, self.port as i32);
        buf_set_word(&mut buffer, 2, self.slot as i32);
        for (i, &v) in align.iter().enumerate() {
            buffer[12 + i] = v as u8;
        }
        let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
        self.pad.client0.call(1, send, recv)?;
        let result = buf_word(&buffer, 5);
        if !direct && result == 1 {
            self.set_req_state_busy();
        }
        Ok(result)
    }

    /// Set actuator alignment (`padSetActAlign`): 6 status bytes
    /// describing the actuator combination to configure.
    pub fn set_act_align(&mut self, align: &[i8; 6]) -> Result<i32> {
        self.set_act(align, false)
    }

    /// Set actuator direct values (`padSetActDirect`): 6 status
    /// bytes driven to the pad immediately.
    pub fn set_act_direct(&mut self, align: &[i8; 6]) -> Result<i32> {
        self.set_act(align, true)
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

/// USB mouse client (`PS2Mouse*` in ps2sdk `ee/rpc/mouse`, sid
/// `PS2MOUSE_BIND_RPC_ID` 0x0500C001).
pub mod mouse {
    use super::{buf_set_word, buf_word, Client, Result, SifError};

    /// Mouse RPC service id (`PS2MOUSE_BIND_RPC_ID`).
    pub const BIND_RPC_ID: i32 = 0x0500_C001;
    /// Left button bit (`PS2MOUSE_BTN1`).
    pub const BTN1: u32 = 1;
    /// Right button bit (`PS2MOUSE_BTN2`).
    pub const BTN2: u32 = 2;
    /// Middle button bit (`PS2MOUSE_BTN3`).
    pub const BTN3: u32 = 4;
    /// Left double-click bit (`PS2MOUSE_BTN1DBL`).
    pub const BTN1DBL: u32 = 1 << 8;
    /// Right double-click bit (`PS2MOUSE_BTN2DBL`).
    pub const BTN2DBL: u32 = 2 << 8;
    /// Middle double-click bit (`PS2MOUSE_BTN3DBL`).
    pub const BTN3DBL: u32 = 4 << 8;
    /// Differential read mode (`PS2MOUSE_READMODE_DIFF`).
    pub const READMODE_DIFF: u32 = 0;
    /// Absolute read mode (`PS2MOUSE_READMODE_ABS`).
    pub const READMODE_ABS: u32 = 1;

    /// Mouse state (`mouse_data` in ps2mouse.h).
    #[derive(Clone, Copy, Debug, Default)]
    #[repr(C)]
    pub struct MouseData {
        /// X position/delta (mode dependent).
        pub x: i32,
        /// Y position/delta (mode dependent).
        pub y: i32,
        /// Wheel delta.
        pub wheel: i32,
        /// Button bits (`BTN*`).
        pub buttons: u32,
    }

    /// Bound mouse client. Use [`Mouse::init`]; if no mouse server is
    /// loaded, init fails with a typed `SifError` (bounded retries).
    pub struct Mouse {
        client: Client,
    }

    impl Mouse {
        /// Bind the mouse server with bounded retries (`PS2MouseInit`).
        pub fn init() -> Result<Self> {
            prussia_sif::rpc::init()?;
            for _ in 0..200 {
                let client = Client::bind(BIND_RPC_ID)?;
                if client.server_bound() {
                    return Ok(Self { client });
                }
            }
            Err(SifError(-1))
        }

        fn call(&mut self, cmd: i32, word0: i32) -> Result<[u8; 128]> {
            let mut buffer = unsafe { &mut (*core::ptr::addr_of_mut!(super::RPC_BUF)).0 };
            buf_set_word(&mut buffer, 0, word0);
            let send = unsafe { core::slice::from_raw_parts(buffer.as_ptr(), 128) };
            let recv = unsafe { core::slice::from_raw_parts_mut(buffer.as_mut_ptr(), 128) };
            self.client.call(cmd, send, recv)?;
            Ok(*buffer)
        }

        /// Read current mouse state (`PS2MouseRead`, RPC cmd 1).
        pub fn read(&mut self) -> Result<MouseData> {
            let buf = self.call(1, 0)?;
            Ok(MouseData {
                x: buf_word(&buf, 0),
                y: buf_word(&buf, 1),
                wheel: buf_word(&buf, 2),
                buttons: buf_word(&buf, 3) as u32,
            })
        }

        /// Set read mode (`PS2MouseSetReadMode`, cmd 2).
        pub fn set_read_mode(&mut self, mode: u32) -> Result<()> {
            self.call(2, mode as i32)?;
            Ok(())
        }

        /// Get read mode (`PS2MouseGetReadMode`, cmd 3).
        pub fn get_read_mode(&mut self) -> Result<u32> {
            let buf = self.call(3, 0)?;
            Ok(buf_word(&buf, 0) as u32)
        }
    }
}

/// Multitap helpers (`libmtap`): the EE multitap library speaks pad
/// RPC directly, so this delegates to [`Pad`] (port count and
/// per-slot opens), matching `mtapGetConnection` semantics via
/// [`Pad::port_max`] + [`Pad::open`].
pub mod multitap {
    use super::{Pad, PadPort, Result};

    /// Maximum number of pad ports (`mtapGetMaxPort` equivalent via
    /// `Pad::port_max`): 1 without a multitap, up to 8 with one.
    pub fn max_port(pad: &mut Pad) -> Result<i32> {
        pad.port_max()
    }

    /// Open a multitap slot (`mtapPortOpen` equivalent).
    pub fn port_open<'a>(pad: &'a mut Pad, port: u32) -> Result<PadPort<'a>> {
        pad.open(port, 0)
    }

    /// Open a specific multitap slot on `port`.
    pub fn slot_open<'a>(pad: &'a mut Pad, port: u32, slot: u32) -> Result<PadPort<'a>> {
        pad.open(port, slot)
    }
}

/// DVD remote control client (`librm`/`RMMan_*`, rmman sids
/// 0x80000C00/0x80000C01/0x80000C02). Button data arrives by IOP DMA
/// into a registered EE double buffer (64-byte aligned statics).
pub mod remote {
    use super::{buf_set_word, Client, Result, SifError};

    /// rmman v1 service id (`RMMAN_RPC_ID`).
    pub const RMMAN_RPC_ID: i32 = 0x8000_0C00u32 as i32;
    /// rmman2 service id (`RMMAN2_RPC_ID`).
    pub const RMMAN2_RPC_ID: i32 = 0x8000_0C01u32 as i32;
    /// rmmanx service id (`RMMANX_RPC_ID`).
    pub const RMMANX_RPC_ID: i32 = 0x8000_0C02u32 as i32;

    /// Remote status (`RM_READY`).
    pub const RM_READY: u32 = 0x005A_12FF;
    /// Remote status (`RM_KEYPRESSED`).
    pub const RM_KEYPRESSED: u32 = 0x145A_12FF;
    /// Remote status (`RM_INIT`).
    pub const RM_INIT: u32 = 0x0000_12FF;
    /// No remote (`RM_NOREMOTE`).
    pub const RM_NOREMOTE: u32 = 0xFFFF_FFFF;
    /// Button released (`RM_RELEASED`).
    pub const RM_RELEASED: u32 = 0x0000_0000;
    /// Remote idle (`RM_IDLE`).
    pub const RM_IDLE: u32 = 0x00FF_FFFF;

    /// One decoded remote sample (`remote_data` in librm.h).
    #[derive(Clone, Copy, Debug, Default)]
    pub struct RemoteData {
        /// Status word (`RM_READY`/`RM_KEYPRESSED`/connected state).
        pub status: u32,
        /// Main button code (`RM_DVD_*` values for type-2 modules).
        pub button: u32,
        /// Front-panel button code.
        pub front_button: u32,
    }

    // rmEEData (type1): data[32], frame, unused, connected, state.
    // rmEEData2 (type2): data[32], connected, state, unused, frame.
    #[repr(C, align(64))]
    struct RmFrames {
        data: [u8; 512],
    }
    static mut RM_FRAMES: RmFrames = RmFrames { data: [0; 512] };
    #[repr(C, align(64))]
    struct RmPacket([u8; 128]);
    static mut RM_PACKET: RmPacket = RmPacket([0; 128]);

    /// Bound remote client (one active port buffer at a time).
    pub struct Remote {
        client: Client,
        /// 1 = rmman v1 layout, 2 = rmman2/rmmanx layout.
        ty: u8,
        port: u32,
    }

    impl Remote {
        /// Bind rmman (any generation) and INIT it (`RMMan_Init`),
        /// bounded retries.
        pub fn init() -> Result<Self> {
            prussia_sif::rpc::init()?;
            let mut found: Option<(Client, u8)> = None;
            for _ in 0..200 {
                for (sid, ty) in [
                    (RMMANX_RPC_ID, 2u8),
                    (RMMAN2_RPC_ID, 2u8),
                    (RMMAN_RPC_ID, 1u8),
                ] {
                    let c = Client::bind(sid)?;
                    if c.server_bound() {
                        found = Some((c, ty));
                        break;
                    }
                }
                if found.is_some() {
                    break;
                }
            }
            let (mut client, ty) = match found {
                Some(v) => v,
                None => return Err(SifError(-1)),
            };
            // INIT rpc (rpc number 0, rmRpcPacket.command).
            let init_cmd = if ty == 2 { 2 } else { 3 };
            let packet = unsafe { &mut *core::ptr::addr_of_mut!(RM_PACKET) };
            packet.0 = [0; 128];
            buf_set_word(&mut packet.0, 0, init_cmd);
            let send = unsafe { core::slice::from_raw_parts(packet.0.as_ptr(), 128) };
            let recv = unsafe { core::slice::from_raw_parts_mut(packet.0.as_mut_ptr(), 128) };
            client.call(0, send, recv)?;
            Ok(Self {
                client,
                ty,
                port: 0,
            })
        }

        /// rmman generation: 1 (v1) or 2 (rmman2/rmmanx).
        pub fn module_type(&self) -> u8 {
            self.ty
        }

        /// Register the EE double buffer for `port` (`RMMan_Open`).
        pub fn open(&mut self, port: u32) -> Result<()> {
            if (self.ty == 1 && port > 1) || port > 1 {
                return Err(SifError(-1));
            }
            let packet = unsafe { &mut *core::ptr::addr_of_mut!(RM_PACKET) };
            packet.0 = [0; 128];
            let frames_ptr = unsafe { core::ptr::addr_of_mut!(RM_FRAMES) as usize };
            if self.ty == 2 {
                buf_set_word(&mut packet.0, 0, 4); // RMMAN2_RPCFUNC_OPEN
                packet.0[8..12].copy_from_slice(&(frames_ptr as i32).to_ne_bytes());
            } else {
                buf_set_word(&mut packet.0, 0, 5); // RMMAN_RPCFUNC_OPEN
                buf_set_word(&mut packet.0, 1, port as i32);
                buf_set_word(&mut packet.0, 2, 0);
                packet.0[16..20].copy_from_slice(&(frames_ptr as i32).to_ne_bytes());
            }
            let send = unsafe { core::slice::from_raw_parts(packet.0.as_ptr(), 128) };
            let recv = unsafe { core::slice::from_raw_parts_mut(packet.0.as_mut_ptr(), 128) };
            self.client.call(0, send, recv)?;
            self.port = port;
            Ok(())
        }

        /// Read the newest remote sample for the opened port
        /// (`RMMan_Read`). IOP DMA target is a static buffer, never stack.
        pub fn read(&self) -> RemoteData {
            let frames = unsafe { &*core::ptr::addr_of!(RM_FRAMES) };
            let data = &frames.data;
            prussia_kernel::invalid_dcache(data.as_ptr(), unsafe { data.as_ptr().add(512) });
            let word = |off: usize| -> u32 {
                u32::from_ne_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
            };
            if self.ty == 2 {
                // rmEEData2 frames are 48 bytes; frame counter @44.
                let f0 = word(44);
                let f1 = word(48 + 44);
                let base = if f0 < f1 { 48 } else { 0 };
                let b = |i: usize| data[base + i] as u32;
                let status = if b(0) == 0x14 { RM_KEYPRESSED } else { RM_READY };
                let button = if status == RM_KEYPRESSED {
                    b(1) | (b(2) << 8) | ((b(3) & !7) << 16)
                } else {
                    0
                };
                let front_button = (b(3) & 7) | (b(4) << 3);
                RemoteData {
                    status,
                    button,
                    front_button,
                }
            } else {
                // rmEEData frames are 48 bytes; frame counter @32.
                let f0 = word(32);
                let f1 = word(48 + 32);
                let base = if f0 < f1 { 48 } else { 0 };
                RemoteData {
                    status: word(base),
                    button: word(base + 4),
                    front_button: 0,
                }
            }
        }
    }
}

/// USB keyboard client (`libkbd`): reads the `usbkbd:dev` fileio
/// device (created by the usbkbd IOP driver). Without the driver or
/// a keyboard, init/open fails with a typed error.
pub mod keyboard {
    use super::Result;
    use prussia_fileio::{File, FileIo, O_RDONLY};

    /// Modifier-key bits (`PS2KBD_LEFT_CTRL` etc.).
    pub const LEFT_CTRL: u8 = 1 << 0;
    /// Modifier-key bits (`PS2KBD_LEFT_SHIFT`).
    pub const LEFT_SHIFT: u8 = 1 << 1;
    /// Modifier-key bits (`PS2KBD_LEFT_ALT`).
    pub const LEFT_ALT: u8 = 1 << 2;
    /// Modifier-key bits (`PS2KBD_LEFT_GUI`).
    pub const LEFT_GUI: u8 = 1 << 3;
    /// Modifier-key bits (`PS2KBD_RIGHT_CTRL`).
    pub const RIGHT_CTRL: u8 = 1 << 4;
    /// Modifier-key bits (`PS2KBD_RIGHT_SHIFT`).
    pub const RIGHT_SHIFT: u8 = 1 << 5;
    /// Modifier-key bits (`PS2KBD_RIGHT_ALT`).
    pub const RIGHT_ALT: u8 = 1 << 6;
    /// Modifier-key bits (`PS2KBD_RIGHT_GUI`).
    pub const RIGHT_GUI: u8 = 1 << 7;
    /// Raw-key event: key released (`PS2KBD_RAWKEY_UP` state byte).
    pub const RAWKEY_UP: u8 = 0xF0;
    /// Raw-key event: key pressed (`PS2KBD_RAWKEY_DOWN` state byte).
    pub const RAWKEY_DOWN: u8 = 0xF1;

    /// One raw keyboard event (`kbd_rawkey` in ps2kbd.h).
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct RawKey {
        /// Event state (`RAWKEY_UP`/`RAWKEY_DOWN`).
        pub state: u8,
        /// USB HID usage code of the key.
        pub key: u8,
    }

    /// Open keyboard client over the `usbkbd:dev` fileio device.
    pub struct Keyboard<'a> {
        file: File<'a>,
    }

    impl<'a> Keyboard<'a> {
        /// Open `usbkbd:dev` read-only (`PS2KbdInit` analog).
        pub fn init(io: &'a FileIo) -> Result<Self> {
            let file = io.open("usbkbd:dev", O_RDONLY)?;
            Ok(Self { file })
        }

        /// Read one character in normal (keymapped) mode; `None` at EOF.
        pub fn read_char(&mut self) -> Result<Option<u8>> {
            let mut buf = [0u8; 1];
            let n = self.file.read(&mut buf)?;
            Ok(if n == 0 { None } else { Some(buf[0]) })
        }

        /// Read one raw key event (2-byte read); `None` at EOF.
        pub fn read_raw(&mut self) -> Result<Option<RawKey>> {
            let mut buf = [0u8; 2];
            let n = self.file.read(&mut buf)?;
            if n < 2 {
                return Ok(None);
            }
            Ok(Some(RawKey {
                state: buf[0],
                key: buf[1],
            }))
        }
    }
}
