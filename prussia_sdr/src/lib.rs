//! SPU2 sound driver RPC client (ps2sdk `libsdr` subset).
//!
//! `sceSdRemoteInit` (bind), `sceSdTransToIOP` (direct SIF DMA),
//! `sceSdRemote` default-branch commands (init/set-param/set-switch/
//! set-addr), voice key on/off helpers, and batch processing
//! (`rSdProcBatch2`/`Ex2`). EE callback registration is deferred.

#![no_std]
#![deny(missing_docs)]

use core::ptr;
use prussia_kernel::sifdma;
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// SDR service id (`sce_SDR_DEV`).
pub const SDR_DEV: i32 = 0x8000_0701u32 as i32;

/// `rSdInit`
pub const CMD_INIT: i32 = 0x8000;
/// `rSdSetParam`
pub const CMD_SET_PARAM: i32 = 0x8010;
/// `rSdSetSwitch`
pub const CMD_SET_SWITCH: i32 = 0x8030;
/// `rSdSetAddr`
pub const CMD_SET_ADDR: i32 = 0x8050;
/// `rSdProcBatch2` (libsdr-common.h)
pub const CMD_PROC_BATCH2: i32 = 0x81C0;
/// `rSdProcBatchEx2`
pub const CMD_PROC_BATCH_EX2: i32 = 0x81D0;

/// Batch operation codes (`SD_BATCH_*`, libsd-common.h).
pub mod batch_op {
    /// Set voice parameter.
    pub const SET_PARAM: u16 = 0x1;
    /// Set switch mask.
    pub const SET_SWITCH: u16 = 0x2;
    /// Set voice address.
    pub const SET_ADDR: u16 = 0x3;
    /// Set core attribute.
    pub const SET_CORE: u16 = 0x4;
    /// Write to an IOP address taken from `value`.
    pub const WRITE_IOP: u16 = 0x5;
    /// DMA a word to an EE address taken from `value`.
    pub const WRITE_EE: u16 = 0x6;
    /// Return accumulated results to EE at `value`.
    pub const EE_RETURN: u16 = 0x7;
    /// Get voice parameter.
    pub const GET_PARAM: u16 = 0x11;
    /// Get switch mask.
    pub const GET_SWITCH: u16 = 0x12;
    /// Get voice address.
    pub const GET_ADDR: u16 = 0x13;
    /// Get core attribute.
    pub const GET_CORE: u16 = 0x14;
}

/// One batch entry (`sceSdBatch` in libsd-common.h).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SdrBatch {
    /// Operation (`batch_op::*`).
    pub func: u16,
    /// Entry/parameter id (param id, voice, switch id, address...).
    pub entry: u16,
    /// Value (written/read-back depending on `func`).
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<SdrBatch>() == 8);

/// Voice parameter ids (`SD_VPARAM_*`, libsd-common.h).
pub mod vparam {
    /// Master volume L parameter id (without core bit).
    pub const VOLL: i32 = 0x00 << 8;
    /// Master volume R parameter id.
    pub const VOLR: i32 = 0x01 << 8;
    /// Pitch parameter id.
    pub const PITCH: i32 = 0x02 << 8;
    /// ADSR1 parameter id.
    pub const ADSR1: i32 = 0x03 << 8;
    /// ADSR2 parameter id.
    pub const ADSR2: i32 = 0x04 << 8;
    /// Envelope X parameter id.
    pub const ENVX: i32 = 0x05 << 8;
}

/// Switch ids (`SD_SWITCH_*`, libsd-common.h).
pub mod switch {
    /// Key-on switch id.
    pub const KON: i32 = 0x15 << 8;
    /// Key-off switch id.
    pub const KOFF: i32 = 0x16 << 8;
}

#[repr(align(64))]
struct Sbuff([i32; 16]);

static mut SBUFF: Sbuff = Sbuff([0; 16]);

/// SDR client.
pub struct Sdr {
    client: Option<Client>,
}

impl Sdr {
    /// Bind to the SDR server and run `rSdInit` (`sceSdRemoteInit`
    /// plus core init, args zeroed as in minimal ps2sdk usage).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(SDR_DEV)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut sdr = Self {
            client: Some(match client {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            }),
        };
        sdr.remote(CMD_INIT, [0; 6]);
        Ok(sdr)
    }

    /// Generic `sceSdRemote` default-branch call: args land in
    /// sbuff[1..7], result returned in sbuff[0].
    pub fn remote(&mut self, cmd: i32, args: [i32; 6]) -> i32 {
        let sbuff = unsafe { ptr::addr_of_mut!(SBUFF) };
        unsafe {
            let words = sbuff as *mut i32;
            ptr::write(words, sbuff as i32);
            for i in 0..6 {
                ptr::write(words.add(1 + i), args[i]);
            }
            for i in 7..16 {
                ptr::write(words.add(i), 0);
            }
            prussia_kernel::sync_dcache(words as *const u8, words.add(16) as *const u8);
        }
        let send = unsafe {
            core::slice::from_raw_parts(sbuff as *const i32 as *const u8, 64)
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(sbuff as *mut i32 as *mut u8, 16)
        };
        let client = self.client.as_mut().expect("Sdr not initialised");
        match client.call(cmd, send, recv) {
            Ok(()) => unsafe {
                prussia_kernel::invalid_dcache(sbuff as *const u8, (sbuff as *const u8).add(64));
                ptr::read(sbuff as *const i32)
            },
            Err(_) => -1,
        }
    }

    /// Transfer EE memory to IOP (SPU2 SDRAM) (`sceSdTransToIOP`, blocking).
    pub fn trans_to_iop(&mut self, ee: &[u8], iop_addr: u32) -> Result<()> {
        prussia_kernel::sync_dcache(ee.as_ptr(), unsafe { ee.as_ptr().add(ee.len()) });
        let dmat = sifdma::SifDmaTransfer {
            src: ee.as_ptr() as usize,
            dest: iop_addr as usize,
            size: ee.len() as i32,
            attr: 0,
        };
        let qid = sifdma::set_dma(&[dmat]).map_err(|e| SifError(e.0))?;
        if qid == 0 {
            return Err(SifError(-1));
        }
        while sifdma::dma_stat(qid) >= 0 {}
        Ok(())
    }

    /// Set a voice/core parameter (`rSdSetParam`).
    pub fn set_param(&mut self, param: i32, value: i32) -> i32 {
        self.remote(CMD_SET_PARAM, [param, value, 0, 0, 0, 0])
    }

    /// Set a voice switch mask (`rSdSetSwitch`).
    pub fn set_switch(&mut self, switch_id: i32, voice_mask: i32) -> i32 {
        self.remote(CMD_SET_SWITCH, [switch_id, voice_mask, 0, 0, 0, 0])
    }

    /// Set a voice start address in SDRAM (`rSdSetAddr`).
    pub fn set_addr(&mut self, voice: i32, addr: i32) -> i32 {
        self.remote(CMD_SET_ADDR, [voice, addr, 0, 0, 0, 0])
    }

    /// Key on for `voice` (0..47).
    pub fn key_on(&mut self, voice: u32) -> i32 {
        self.set_switch(switch::KON, 1i32 << voice)
    }

    /// Key off for `voice`.
    pub fn key_off(&mut self, voice: u32) -> i32 {
        self.set_switch(switch::KOFF, 1i32 << voice)
    }

    /// Note number -> pitch (`rSdNote2Pitch`).
    pub fn note_to_pitch(&mut self, note: i32) -> i32 {
        self.remote(0x8090, [note, 0, 0, 0, 0, 0])
    }

    /// Pitch -> note number (`rSdPitch2Note`).
    pub fn pitch_to_note(&mut self, pitch: i32) -> i32 {
        self.remote(0x80a0, [pitch, 0, 0, 0, 0, 0])
    }

    /// Process a batch of SDR operations in one RPC
    /// (`sceSdProcBatch`/`rSdProcBatch2`): header word0 carries the
    /// entry count in its high half, word1 the voice for Ex2, then
    /// the `SdrBatch` entries follow (layout of the IOP sdrdrv
    /// handler in `sdd_com.c`). Returns `(executed_count, results)`
    /// where results[i] is entry i's read/return value.
    pub fn proc_batch(&mut self, batch: &[SdrBatch], voice: Option<u32>) -> Result<(i32, [u32; 16])> {
        const MAX_BATCH: usize = 16;
        if batch.is_empty() || batch.len() > MAX_BATCH {
            return Err(SifError(-1));
        }
        #[repr(C, align(64))]
        struct BatchBuf([u8; 8 + MAX_BATCH * 8]);
        static mut SEND: BatchBuf = BatchBuf([0; 8 + MAX_BATCH * 8]);
        static mut RECV: [u32; 17] = [0; 17];
        let send = unsafe { &mut *ptr::addr_of_mut!(SEND) };
        let recv = unsafe { &mut *ptr::addr_of_mut!(RECV) };
        // Header: word0 = (num << 16) | func0(=0), word1 = voice.
        send.0[0..4].copy_from_slice(&((batch.len() as u32) << 16).to_ne_bytes());
        send.0[4..8].copy_from_slice(&voice.unwrap_or(0).to_ne_bytes());
        for (i, e) in batch.iter().enumerate() {
            let off = 8 + i * 8;
            send.0[off..off + 2].copy_from_slice(&e.func.to_ne_bytes());
            send.0[off + 2..off + 4].copy_from_slice(&e.entry.to_ne_bytes());
            send.0[off + 4..off + 8].copy_from_slice(&e.value.to_ne_bytes());
        }
        let send_len = 8 + batch.len() * 8;
        prussia_kernel::sync_dcache(send.0.as_ptr(), unsafe { send.0.as_ptr().add(send_len) });
        let cmd = if voice.is_some() { CMD_PROC_BATCH_EX2 } else { CMD_PROC_BATCH2 };
        let send_slice = unsafe { core::slice::from_raw_parts(send.0.as_ptr(), send_len) };
        let recv_slice =
            unsafe { core::slice::from_raw_parts_mut(recv.as_mut_ptr() as *mut u8, 4 * (batch.len() + 1)) };
        let client = self.client.as_mut().ok_or(SifError(E_RPC_BIND))?;
        client.call(cmd, send_slice, recv_slice)?;
        prussia_kernel::invalid_dcache(recv.as_ptr() as *const u8, unsafe {
            (recv.as_ptr() as *const u8).add(4 * (batch.len() + 1))
        });
        let count = recv[0] as i32;
        let mut results = [0u32; 16];
        for i in 0..batch.len() {
            results[i] = recv[1 + i];
        }
        Ok((count, results))
    }

    /// Batch-set a voice parameter (`SD_BATCH_SETPARAM` entry).
    pub fn batch_set_param(&mut self, param: i32, value: i32) -> Result<(i32, [u32; 16])> {
        self.proc_batch(
            &[SdrBatch {
                func: batch_op::SET_PARAM,
                entry: (param >> 8) as u16,
                value: value as u32,
            }],
            None,
        )
        .map(|(c, r)| (c, r))
    }
}
