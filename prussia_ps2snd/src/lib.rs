//! PS2SND RPC client (ps2sdk `ee/rpc/ps2snd` port): the
//! `libsd`-compatible parameter/switch/address accessors, voice
//! transfers, effect attributes, sample loading over the IOP heap,
//! and the file-streaming API, against the `0x80068000` server.
//!
//! Parity notes (upstream behaviour kept): `note_to_pitch`,
//! `pitch_to_note`, `proc_batch`/`proc_batch_ex` and `block_trans`
//! are unimplemented stubs in ps2sdk's `ps2snd.c` (returning 0 / -1);
//! here they return `0` / typed `SifError(-1)` respectively
//! instead of silently succeeding.
//!
//! All calls share one statically allocated, 16-byte aligned RPC
//! buffer (SIF DMA transfers are qword granular), so a `Ps2Snd`
//! must not be used concurrently from multiple threads.

#![no_std]
#![deny(missing_docs)]


use core::convert::TryInto;

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// PS2SND service id (`BINDID_PS2SND`).
pub const BINDID_PS2SND: i32 = 0x8006_8000u32 as i32;

/// `PS2SND_Init`.
pub const CMD_INIT: i32 = 4;
/// `PS2SND_SetParam`.
pub const CMD_SET_PARAM: i32 = 5;
/// `PS2SND_GetParam`.
pub const CMD_GET_PARAM: i32 = 6;
/// `PS2SND_SetSwitch`.
pub const CMD_SET_SWITCH: i32 = 7;
/// `PS2SND_GetSwitch`.
pub const CMD_GET_SWITCH: i32 = 8;
/// `PS2SND_SetAddr`.
pub const CMD_SET_ADDR: i32 = 9;
/// `PS2SND_GetAddr`.
pub const CMD_GET_ADDR: i32 = 10;
/// `PS2SND_SetCoreAttr`.
pub const CMD_SET_CORE_ATTR: i32 = 11;
/// `PS2SND_GetCoreAttr`.
pub const CMD_GET_CORE_ATTR: i32 = 12;
/// `PS2SND_Note2Pitch`.
pub const CMD_NOTE2_PITCH: i32 = 13;
/// `PS2SND_Pitch2Note`.
pub const CMD_PITCH2_NOTE: i32 = 14;
/// `PS2SND_ProcBatch`.
pub const CMD_PROC_BATCH: i32 = 15;
/// `PS2SND_ProcBatchEx`.
pub const CMD_PROC_BATCH_EX: i32 = 16;
/// `PS2SND_VoiceTrans`.
pub const CMD_VOICE_TRANS: i32 = 17;
/// `PS2SND_BlockTrans`.
pub const CMD_BLOCK_TRANS: i32 = 18;
/// `PS2SND_VoiceTransStatus`.
pub const CMD_VOICE_TRANS_STATUS: i32 = 19;
/// `PS2SND_BlockTransStatus`.
pub const CMD_BLOCK_TRANS_STATUS: i32 = 20;
/// `PS2SND_SetTransCallback`.
pub const CMD_SET_TRANS_CALLBACK: i32 = 21;
/// `PS2SND_SetIRQCallback`.
pub const CMD_SET_IRQ_CALLBACK: i32 = 22;
/// `PS2SND_SetEffectAttr`.
pub const CMD_SET_EFFECT_ATTR: i32 = 23;
/// `PS2SND_GetEffectAttr`.
pub const CMD_GET_EFFECT_ATTR: i32 = 24;
/// `PS2SND_ClearEffectWorkArea`.
pub const CMD_CLEAR_EFFECT_WORK_AREA: i32 = 25;
/// `PS2SND_SetTransIntrHandler`.
pub const CMD_SET_TRANS_INTR_HANDLER: i32 = 26;
/// `PS2SND_SetSpu2IntrHandler`.
pub const CMD_SET_SPU2_INTR_HANDLER: i32 = 27;
/// `PS2SND_StreamOpen`.
pub const CMD_STREAM_OPEN: i32 = 64;
/// `PS2SND_StreamClose`.
pub const CMD_STREAM_CLOSE: i32 = 65;
/// `PS2SND_StreamPlay`.
pub const CMD_STREAM_PLAY: i32 = 66;
/// `PS2SND_StreamPause`.
pub const CMD_STREAM_PAUSE: i32 = 67;
/// `PS2SND_StreamSetPosition`.
pub const CMD_STREAM_SET_POSITION: i32 = 68;
/// `PS2SND_StreamGetPosition`.
pub const CMD_STREAM_GET_POSITION: i32 = 69;
/// `PS2SND_StreamSetVolume`.
pub const CMD_STREAM_SET_VOLUME: i32 = 70;
/// `PS2SND_QueryMaxFreeMemSize`.
pub const CMD_QUERY_MAX_FREE_MEM: i32 = 99;

/// Stream flag: stereo.
pub const STREAM_STEREO: u32 = 1;
/// Stream end behaviour: close.
pub const STREAM_END_CLOSE: u32 = 0x0000;
/// Stream end behaviour: repeat.
pub const STREAM_END_REPEAT: u32 = 0x1000;

/// Voice transfer mode: write EE/IOP -> SPU2 (`SD_TRANS_WRITE`).
pub const TRANS_WRITE: u16 = 0;
/// Voice transfer mode: read SPU2 -> IOP (`SD_TRANS_READ`).
pub const TRANS_READ: u16 = 1;
/// Voice transfer mode: stop (`SD_TRANS_STOP`).
pub const TRANS_STOP: u16 = 2;

/// `sceSdEffectAttr` (libsd-common.h), 20 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct EffectAttr {
    /// Core (0 or 1).
    pub core: i32,
    /// Effect mode.
    pub mode: i32,
    /// Left depth.
    pub depth_l: i16,
    /// Right depth.
    pub depth_r: i16,
    /// Delay.
    pub delay: i32,
    /// Feedback.
    pub feedback: i32,
}

const _: () = assert!(core::mem::size_of::<EffectAttr>() == 20);

/// One `sceSdBatch` entry (libsd-common.h), 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct BatchEntry {
    /// Operation (`SD_BATCH_*`).
    pub func: u16,
    /// Entry / parameter id.
    pub entry: u16,
    /// Value.
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<BatchEntry>() == 8);

#[repr(C, align(16))]
struct CallBuf([u8; 128]);
static mut CALL_BUF: CallBuf = CallBuf([0; 128]);

/// PS2SND client.
pub struct Ps2Snd {
    client: Option<Client>,
}

impl Ps2Snd {
    /// Bind to the PS2SND server and initialise it with `flag`
    /// (`sceSdInit`, bounded bind retries instead of upstream's
    /// endless loop).
    pub fn init(flag: i32) -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(BINDID_PS2SND)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut snd = Self {
            client: Some(match client {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            }),
        };
        snd.set_word(0, flag as u32);
        snd.call(CMD_INIT, 4, 4)?;
        Ok(snd)
    }

    fn set_word(&mut self, off: usize, val: u32) {
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(CALL_BUF) };
        buf.0[off..off + 4].copy_from_slice(&val.to_ne_bytes());
    }

    fn word(&self, off: usize) -> u32 {
        let buf = unsafe { &*core::ptr::addr_of!(CALL_BUF) };
        u32::from_ne_bytes(buf.0[off..off + 4].try_into().unwrap())
    }

    fn call(&mut self, cmd: i32, send_len: usize, recv_len: usize) -> Result<()> {
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(CALL_BUF) };
        prussia_kernel::sync_dcache(buf.0.as_ptr(), unsafe { buf.0.as_ptr().add(send_len) });
        let send = unsafe { core::slice::from_raw_parts(buf.0.as_ptr(), send_len) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buf.0.as_mut_ptr(), recv_len) };
        let client = self.client.as_mut().expect("Ps2Snd not initialised");
        client.call(cmd, send, recv)?;
        prussia_kernel::invalid_dcache(buf.0.as_ptr(), unsafe { buf.0.as_ptr().add(recv_len) });
        Ok(())
    }

    /// Zero the shared call buffer (fields not set by the caller
    /// must read as zero on the IOP side).
    fn zero_buf(&mut self) {
        unsafe { (*core::ptr::addr_of_mut!(CALL_BUF)).0.fill(0) };
    }

    fn get_u16(&mut self, cmd: i32, entry: u16) -> Result<u16> {
        self.zero_buf();
        self.set_word(0, entry as u32);
        self.call(cmd, 4, 4)?;
        Ok(self.word(0) as u16)
    }

    fn get_u32(&mut self, cmd: i32, entry: u16) -> Result<u32> {
        self.zero_buf();
        self.set_word(0, entry as u32);
        self.call(cmd, 4, 4)?;
        Ok(self.word(0))
    }

    fn set_pair(&mut self, cmd: i32, entry: u16, value: u32) -> Result<()> {
        self.zero_buf();
        self.set_word(0, entry as u32);
        self.set_word(4, value);
        self.call(cmd, 8, 0)
    }

    /// Set a voice/core parameter (`sceSdSetParam`).
    pub fn set_param(&mut self, entry: u16, value: u16) -> Result<()> {
        self.set_pair(CMD_SET_PARAM, entry, value as u32)
    }

    /// Get a voice/core parameter (`sceSdGetParam`).
    pub fn get_param(&mut self, entry: u16) -> Result<u16> {
        self.get_u16(CMD_GET_PARAM, entry)
    }

    /// Set a switch mask (`sceSdSetSwitch`).
    pub fn set_switch(&mut self, entry: u16, value: u32) -> Result<()> {
        self.set_pair(CMD_SET_SWITCH, entry, value)
    }

    /// Get a switch mask (`sceSdGetSwitch`).
    pub fn get_switch(&mut self, entry: u16) -> Result<u32> {
        self.get_u32(CMD_GET_SWITCH, entry)
    }

    /// Set a voice start address in SPU2 RAM (`sceSdSetAddr`).
    pub fn set_addr(&mut self, entry: u16, value: u32) -> Result<()> {
        self.set_pair(CMD_SET_ADDR, entry, value)
    }

    /// Get a voice start address (`sceSdGetAddr`).
    pub fn get_addr(&mut self, entry: u16) -> Result<u32> {
        self.get_u32(CMD_GET_ADDR, entry)
    }

    /// Set a core attribute (`sceSdSetCoreAttr`).
    pub fn set_core_attr(&mut self, entry: u16, value: u16) -> Result<()> {
        self.set_pair(CMD_SET_CORE_ATTR, entry, value as u32)
    }

    /// Get a core attribute (`sceSdGetCoreAttr`).
    pub fn get_core_attr(&mut self, entry: u16) -> Result<u16> {
        self.get_u16(CMD_GET_CORE_ATTR, entry)
    }

    /// Note -> pitch (`sceSdNote2Pitch`): unimplemented stub
    /// upstream (returns 0); kept in parity.
    pub fn note_to_pitch(&mut self, _center_note: u16, _center_fine: u16, _note: u16, _fine: i16) -> u16 {
        0
    }

    /// Pitch -> note (`sceSdPitch2Note`): unimplemented stub
    /// upstream (returns 0); kept in parity.
    pub fn pitch_to_note(&mut self, _center_note: u16, _center_fine: u16, _pitch: u16) -> u16 {
        0
    }

    /// Batch processing (`sceSdProcBatch`): unimplemented stub
    /// upstream (returns -1); reported as a typed error here.
    pub fn proc_batch(&mut self, _batch: &[BatchEntry], _rets: &mut [u32]) -> Result<i32> {
        Err(SifError(-1))
    }

    /// Batch processing, per-voice (`sceSdProcBatchEx`): stub,
    /// see [`Ps2Snd::proc_batch`].
    pub fn proc_batch_ex(
        &mut self,
        _batch: &[BatchEntry],
        _rets: &mut [u32],
        _voice: u32,
    ) -> Result<i32> {
        Err(SifError(-1))
    }

    /// Voice transfer between IOP memory and SPU2 RAM
    /// (`sceSdVoiceTrans`): `iop_addr` is an IOP-side address,
    /// `spu_addr` an SPU2 RAM offset.
    pub fn voice_trans(
        &mut self,
        channel: i16,
        mode: u16,
        iop_addr: u32,
        spu_addr: u32,
        size: u32,
    ) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, channel as i32 as u32);
        self.set_word(4, mode as u32);
        self.set_word(8, iop_addr);
        self.set_word(12, spu_addr);
        self.set_word(16, size);
        self.call(CMD_VOICE_TRANS, 20, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Block transfer (`sceSdBlockTrans`): unimplemented stub
    /// upstream (returns -1); reported as a typed error here.
    pub fn block_trans(&mut self, _channel: i16, _mode: u16, _iop_addr: u32, _size: u32) -> Result<i32> {
        Err(SifError(-1))
    }

    /// Voice transfer status (`sceSdVoiceTransStatus`).
    pub fn voice_trans_status(&mut self, channel: i16, flag: i16) -> Result<u32> {
        self.zero_buf();
        self.set_word(0, channel as i32 as u32);
        self.set_word(4, flag as i32 as u32);
        self.call(CMD_VOICE_TRANS_STATUS, 8, 4)?;
        Ok(self.word(0))
    }

    /// Block transfer status (`sceSdBlockTransStatus`).
    pub fn block_trans_status(&mut self, channel: i16, flag: i16) -> Result<u32> {
        self.zero_buf();
        self.set_word(0, channel as i32 as u32);
        self.set_word(4, flag as i32 as u32);
        self.call(CMD_BLOCK_TRANS_STATUS, 8, 4)?;
        Ok(self.word(0))
    }

    /// Set effect attributes (`sceSdSetEffectAttr`).
    pub fn set_effect_attr(&mut self, core: i32, attr: &EffectAttr) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, core as u32);
        let bytes = unsafe {
            core::slice::from_raw_parts(
                attr as *const EffectAttr as *const u8,
                core::mem::size_of::<EffectAttr>(),
            )
        };
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(CALL_BUF) };
        buf.0[4..4 + bytes.len()].copy_from_slice(bytes);
        self.call(
            CMD_SET_EFFECT_ATTR,
            4 + core::mem::size_of::<EffectAttr>(),
            4,
        )?;
        Ok(self.word(0) as i32)
    }

    /// Get effect attributes (`sceSdGetEffectAttr`).
    pub fn get_effect_attr(&mut self, core: i32, attr: &mut EffectAttr) -> Result<()> {
        self.zero_buf();
        self.set_word(0, core as u32);
        self.call(CMD_GET_EFFECT_ATTR, 4, core::mem::size_of::<EffectAttr>())?;
        let buf = unsafe { &*core::ptr::addr_of!(CALL_BUF) };
        let bytes = &buf.0[..core::mem::size_of::<EffectAttr>()];
        let mut tmp = [0u8; 20];
        tmp.copy_from_slice(bytes);
        *attr = unsafe { core::ptr::read(tmp.as_ptr() as *const EffectAttr) };
        Ok(())
    }

    /// Clear an effect work area (`sceSdClearEffectWorkArea`).
    pub fn clear_effect_work_area(&mut self, core: i32, channel: i32, effect_mode: i32) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, core as u32);
        self.set_word(4, channel as u32);
        self.set_word(8, effect_mode as u32);
        self.call(CMD_CLEAR_EFFECT_WORK_AREA, 12, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Maximum free IOP heap size (`sndQueryMaxFreeMemSize`).
    pub fn query_max_free_mem_size(&mut self) -> Result<u32> {
        self.zero_buf();
        self.call(CMD_QUERY_MAX_FREE_MEM, 0, 4)?;
        Ok(self.word(0))
    }

    /// Load a sample into SPU2 RAM (`sndLoadSample` port):
    /// allocates IOP heap, DMAs the EE buffer there, voice-
    /// transfers it to `spu_addr`, waits, frees. Returns the
    /// number of bytes loaded.
    pub fn load_sample(&mut self, buf: &[u8], spu_addr: u32) -> Result<i32> {
        let iop_free = self.query_max_free_mem_size()? / 2;
        if (buf.len() as u32) > iop_free {
            return Err(SifError(-1));
        }
        let iop_addr = prussia_sif::bootstrap::alloc_iop_heap(buf.len())?;
        prussia_kernel::sync_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
        let dmat = prussia_kernel::sifdma::SifDmaTransfer {
            src: buf.as_ptr() as usize,
            dest: iop_addr,
            size: buf.len() as i32,
            attr: 0,
        };
        let qid = prussia_kernel::sifdma::set_dma(&[dmat]).map_err(|e| SifError(e.0))?;
        if qid == 0 {
            let _ = prussia_sif::bootstrap::free_iop_heap(iop_addr);
            return Err(SifError(-1));
        }
        while prussia_kernel::sifdma::dma_stat(qid) >= 0 {}
        prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
        let r = self.voice_trans(0, TRANS_WRITE, iop_addr as u32, spu_addr, buf.len() as u32);
        let _ = self.voice_trans_status(0, 1);
        let _ = prussia_sif::bootstrap::free_iop_heap(iop_addr);
        r?;
        Ok(buf.len() as i32)
    }

    /// Open a stream file on the IOP (`sndStreamOpen`); `file` is
    /// truncated to upstream's 108-byte field.
    pub fn stream_open(
        &mut self,
        file: &str,
        voices: u32,
        flags: u32,
        buf_addr: u32,
        buf_size: u32,
    ) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, voices);
        self.set_word(4, flags);
        self.set_word(8, buf_addr);
        self.set_word(12, buf_size);
        let bytes = file.as_bytes();
        let n = core::cmp::min(bytes.len(), 107);
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(CALL_BUF) };
        buf.0[16..16 + n].copy_from_slice(&bytes[..n]);
        buf.0[16 + n] = 0;
        self.call(CMD_STREAM_OPEN, 128, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Close the stream (`sndStreamClose`).
    pub fn stream_close(&mut self) -> Result<i32> {
        self.zero_buf();
        self.call(CMD_STREAM_CLOSE, 0, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Start stream playback (`sndStreamPlay`).
    pub fn stream_play(&mut self) -> Result<i32> {
        self.zero_buf();
        self.call(CMD_STREAM_PLAY, 0, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Pause stream playback (`sndStreamPause`).
    pub fn stream_pause(&mut self) -> Result<i32> {
        self.zero_buf();
        self.call(CMD_STREAM_PAUSE, 0, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Seek the stream to `block` (`sndStreamSetPosition`).
    pub fn stream_set_position(&mut self, block: i32) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, block as u32);
        self.call(CMD_STREAM_SET_POSITION, 4, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Current stream block position (`sndStreamGetPosition`).
    pub fn stream_get_position(&mut self) -> Result<i32> {
        self.zero_buf();
        self.call(CMD_STREAM_GET_POSITION, 0, 4)?;
        Ok(self.word(0) as i32)
    }

    /// Set stream volume (`sndStreamSetVolume`).
    pub fn stream_set_volume(&mut self, left: i32, right: i32) -> Result<i32> {
        self.zero_buf();
        self.set_word(0, left as u32);
        self.set_word(4, right as u32);
        self.call(CMD_STREAM_SET_VOLUME, 8, 4)?;
        Ok(self.word(0) as i32)
    }
}

