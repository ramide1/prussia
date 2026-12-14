//! SPU2 sound driver RPC client (ps2sdk `libsdr` subset).
//!
//! `sceSdRemoteInit` (bind), `sceSdTransToIOP` (direct SIF DMA),
//! `sceSdRemote` default-branch commands (init/set-param/set-switch/
//! set-addr) and voice key on/off helpers. Batch processing
//! (`rSdProcBatch2`) and EE callback registration are deferred.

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
}
