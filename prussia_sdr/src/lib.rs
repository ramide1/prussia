//! SPU2 sound driver RPC client (ps2sdk `libsdr`).
//!
//! `sceSdRemoteInit` (bind), `sceSdTransToIOP` (direct SIF DMA),
//! `sceSdRemote` default-branch commands (init/set-param/set-switch/
//! set-addr), voice key on/off helpers, batch processing
//! (`rSdProcBatch2`/`Ex2`), and the EE callback server
//! (`sceSdRemoteCallbackInit` equivalent: trans/IRQ callbacks and
//! intr handlers dispatched from an RPC loop thread).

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
/// EE callback server service id (`sce_SDRST_CB`).
pub const CB_SID: i32 = 0x8000_0704u32 as i32;
/// `SDR_CMD_CB_INIT`
pub const CMD_CB_INIT: i32 = 0xE620;
/// `SDR_CMD_CB_DEINIT`
pub const CMD_CB_DEINIT: i32 = 0xE630;
/// `rSdSetTransCallback`
pub const CMD_SET_TRANS_CB: i32 = 0x8110;
/// `rSdSetIRQCallback`
pub const CMD_SET_IRQ_CB: i32 = 0x8120;
/// `rSdSetTransIntrHandler`
pub const CMD_SET_TRANS_INTR: i32 = 0x8160;
/// `rSdSetSpu2IntrHandler`
pub const CMD_SET_SPU2_INTR: i32 = 0x8170;

/// Callback mode bit: transfer 0 done (`SDR_CB_DMA0`).
pub const CB_DMA0: i32 = 1 << 0;
/// Callback mode bit: transfer 1 done (`SDR_CB_DMA1`).
pub const CB_DMA1: i32 = 1 << 1;
/// Callback mode bit: IRQ (`SDR_CB_IRQ`).
pub const CB_IRQ: i32 = 1 << 2;
/// Callback mode bit: transfer-0 intr handler (`SDR_CB_DMA0INT`).
pub const CB_DMA0INT: i32 = 1 << 8;
/// Callback mode bit: transfer-1 intr handler (`SDR_CB_DMA1INT`).
pub const CB_DMA1INT: i32 = 1 << 9;
/// Callback mode bit: SPU2 intr handler (`SDR_CB_IRQINT`).
pub const CB_IRQINT: i32 = 1 << 10;

/// `SdrEECBData` (libsdr-common.h), 64 bytes: IOP→EE callback payload.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SdrEeCbData {
    /// Mode bits (`CB_*`).
    pub mode: i32,
    /// Voice bitmask for IRQINT.
    pub voice_bit: i32,
    /// Status.
    pub status: i32,
    /// Option.
    pub opt: i32,
    /// Padding.
    pub pad: [i32; 12],
}

const _: () = assert!(core::mem::size_of::<SdrEeCbData>() == 64);

/// Transfer/IRQ callback (`SdIntrCallback`): invoked with a null
/// argument, as in sdr_cb.c.
pub type IntrCallback = fn(*mut core::ffi::c_void) -> i32;
/// Transfer interrupt handler (`sceSdTransIntrHandler`): (core, userdata).
pub type TransIntrHandler = fn(i32, *mut core::ffi::c_void) -> i32;
/// SPU2 interrupt handler (`sceSdSpu2IntrHandler`): (voice_bit, userdata).
pub type Spu2IntrHandler = fn(i32, *mut core::ffi::c_void) -> i32;

static mut CB_SERVER: prussia_sif::server::ServerData = prussia_sif::server::ServerData::new();
static mut CB_QUEUE: prussia_sif::server::DataQueue = prussia_sif::server::DataQueue {
    thread_id: -1,
    active: 0,
    link: core::ptr::null_mut(),
    start: core::ptr::null_mut(),
    end: core::ptr::null_mut(),
    next: core::ptr::null_mut(),
};
static mut CB_BUF: SdrEeCbData = SdrEeCbData {
    mode: 0,
    voice_bit: 0,
    status: 0,
    opt: 0,
    pad: [0; 12],
};
static mut TRANS_CB: [Option<IntrCallback>; 2] = [None, None];
static mut IRQ_CB: Option<IntrCallback> = None;
static mut TRANS_INTR: [(Option<TransIntrHandler>, *mut core::ffi::c_void); 2] =
    [(None, core::ptr::null_mut()), (None, core::ptr::null_mut())];
static mut SPU2_INTR: (Option<Spu2IntrHandler>, *mut core::ffi::c_void) =
    (None, core::ptr::null_mut());
static mut CB_THREAD_ID: i32 = 0;

fn cb_rpc_proc(req: &mut prussia_sif::server::RpcRequest) -> *const u8 {
    let data = req.data_slice();
    if data.len() < 16 {
        return req.data;
    }
    let word = |off: usize| {
        i32::from_ne_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
    };
    let mode = word(0);
    let voice_bit = word(4);
    unsafe {
        if mode & CB_DMA0 != 0 {
            if let Some(f) = *core::ptr::addr_of!(TRANS_CB[0]) {
                f(core::ptr::null_mut());
            }
        }
        if mode & CB_DMA1 != 0 {
            if let Some(f) = *core::ptr::addr_of!(TRANS_CB[1]) {
                f(core::ptr::null_mut());
            }
        }
        if mode & CB_IRQ != 0 {
            if let Some(f) = *core::ptr::addr_of!(IRQ_CB) {
                f(core::ptr::null_mut());
            }
        }
        if mode & CB_DMA0INT != 0 {
            let (f, ud) = *core::ptr::addr_of!(TRANS_INTR[0]);
            if let Some(f) = f {
                f(0, ud);
            }
        }
        if mode & CB_DMA1INT != 0 {
            let (f, ud) = *core::ptr::addr_of!(TRANS_INTR[1]);
            if let Some(f) = f {
                f(1, ud);
            }
        }
        if mode & CB_IRQINT != 0 {
            let (f, ud) = *core::ptr::addr_of!(SPU2_INTR);
            if let Some(f) = f {
                f(voice_bit, ud);
            }
        }
    }
    req.data
}

extern "C" fn cb_thread_main(_arg: *mut core::ffi::c_void) -> ! {
    let _ = prussia_sif::rpc::init();
    let queue = || -> &'static mut prussia_sif::server::DataQueue {
        unsafe { &mut *core::ptr::addr_of_mut!(CB_QUEUE) }
    };
    prussia_sif::server::set_rpc_queue(queue(), prussia_kernel::thread::current_id());
    let server = unsafe { &mut *core::ptr::addr_of_mut!(CB_SERVER) };
    let buf = unsafe { core::ptr::addr_of_mut!(CB_BUF) as *mut u8 };
    prussia_sif::server::register_rpc(
        server,
        CB_SID,
        cb_rpc_proc,
        buf,
        core::mem::size_of::<SdrEeCbData>() as i32,
        queue(),
    );
    prussia_sif::server::rpc_loop(queue())
}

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

    /// Initialise the EE callback server thread
    /// (`sceSdRemoteCallbackInit`): sends `SDR_CMD_CB_INIT` to the
    /// IOP and starts the RPC loop thread on `stack`. Returns the
    /// thread id; -1 via Err if already initialised (as upstream).
    pub fn init_callbacks(&mut self, priority: i32, stack: &'static mut [u8]) -> Result<i32> {
        unsafe {
            if core::ptr::read_volatile(core::ptr::addr_of!(CB_THREAD_ID)) != 0 {
                return Err(SifError(-1));
            }
        }
        self.remote(CMD_CB_INIT, [0; 6]);
        let thread = prussia_kernel::thread::Thread::create(cb_thread_main, stack, priority)
            .map_err(|e| SifError(e.0))?;
        let tid = thread.id();
        thread
            .start(core::ptr::null_mut())
            .map_err(|e| SifError(e.0))?;
        core::mem::forget(thread);
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_THREAD_ID), tid);
        }
        Ok(tid)
    }

    /// Tear down the EE callback server (`sceSdRemoteCallbackQuit`):
    /// clears all handlers (remote calls), sends `SDR_CMD_CB_DEINIT`
    /// and terminates the loop thread. Note the EE server slot
    /// stays registered (prussia_sif has no remove-rpc); the IOP
    /// stops sending callbacks after the clears/deinit.
    pub fn quit_callbacks(&mut self) -> Result<()> {
        self.set_irq_callback(None);
        self.set_trans_callback(0, None);
        self.set_trans_callback(1, None);
        self.set_spu2_intr_handler(None, core::ptr::null_mut());
        self.set_trans_intr_handler(0, None, core::ptr::null_mut());
        self.set_trans_intr_handler(1, None, core::ptr::null_mut());
        self.remote(CMD_CB_DEINIT, [0; 6]);
        let tid = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(CB_THREAD_ID)) };
        if tid != 0 {
            let thread = unsafe { prussia_kernel::thread::Thread::from_id(tid) };
            let _ = thread.terminate();
            // Drop deletes the thread (Terminate+Delete, as upstream).
            drop(thread);
            unsafe {
                core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_THREAD_ID), 0);
            }
        }
        Ok(())
    }

    /// Register a transfer-completion callback for `core` (0/1)
    /// (`SdrSetTransInterruptCallback` + `rSdSetTransCallback`);
    /// returns the previous handler.
    pub fn set_trans_callback(&mut self, core: i32, handler: Option<IntrCallback>) -> Option<IntrCallback> {
        let idx = if core != 0 { 1 } else { 0 };
        let old = unsafe {
            let old = (*core::ptr::addr_of_mut!(TRANS_CB))[idx];
            (*core::ptr::addr_of_mut!(TRANS_CB))[idx] = handler;
            old
        };
        let addr = handler.map(|f| f as usize as i32).unwrap_or(0);
        self.remote(CMD_SET_TRANS_CB, [idx as i32, addr, 0, 0, 0, 0]);
        old
    }

    /// Register the IRQ callback (`SdrSetIRQInterruptCallback` +
    /// `rSdSetIRQCallback`); returns the previous handler.
    pub fn set_irq_callback(&mut self, handler: Option<IntrCallback>) -> Option<IntrCallback> {
        let old = unsafe {
            let old = *core::ptr::addr_of!(IRQ_CB);
            *core::ptr::addr_of_mut!(IRQ_CB) = handler;
            old
        };
        let addr = handler.map(|f| f as usize as i32).unwrap_or(0);
        self.remote(CMD_SET_IRQ_CB, [addr, 0, 0, 0, 0, 0]);
        old
    }

    /// Register a transfer interrupt handler
    /// (`SdrSetTransInterruptHandler` + `rSdSetTransIntrHandler`);
    /// returns the previous handler.
    pub fn set_trans_intr_handler(
        &mut self,
        core: i32,
        handler: Option<TransIntrHandler>,
        userdata: *mut core::ffi::c_void,
    ) -> Option<TransIntrHandler> {
        let idx = if core != 0 { 1 } else { 0 };
        let old = unsafe {
            let old = (*core::ptr::addr_of_mut!(TRANS_INTR))[idx].0;
            (*core::ptr::addr_of_mut!(TRANS_INTR))[idx] = (handler, userdata);
            old
        };
        let addr = handler.map(|f| f as usize as i32).unwrap_or(0);
        self.remote(CMD_SET_TRANS_INTR, [idx as i32, addr, userdata as i32, 0, 0, 0]);
        old
    }

    /// Register the SPU2 interrupt handler
    /// (`SdrSetIRQInterruptHandler` + `rSdSetSpu2IntrHandler`);
    /// returns the previous handler.
    pub fn set_spu2_intr_handler(
        &mut self,
        handler: Option<Spu2IntrHandler>,
        userdata: *mut core::ffi::c_void,
    ) -> Option<Spu2IntrHandler> {
        let old = unsafe {
            let old = (*core::ptr::addr_of_mut!(SPU2_INTR)).0;
            *core::ptr::addr_of_mut!(SPU2_INTR) = (handler, userdata);
            old
        };
        let addr = handler.map(|f| f as usize as i32).unwrap_or(0);
        self.remote(CMD_SET_SPU2_INTR, [addr, userdata as i32, 0, 0, 0, 0]);
        old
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
