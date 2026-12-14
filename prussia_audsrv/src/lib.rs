//! Audio streaming client (ps2sdk `audsrv` port, GPL LGPL-2.1 as
//! upstream): bind to the IOP audsrv server, set the output
//! format, stream PCM chunks to it, control volume, play CDDA
//! tracks, and upload/play ADPCM samples through the IOP heap.
//! An EE callback server thread (same service id, as upstream)
//! dispatches fill-buffer and CDDA-stop notifications.
//!
//! The IOP-side `audsrv.irx` module plus `rom0:LIBSD` must be
//! loaded first (see the sample, mirroring ps2sdk's playback
//! samples). Return values are the audsrv error codes
//! (`ERR_*`); transport failures are `Err(SifError)`.

#![no_std]
#![deny(missing_docs)]

use core::convert::TryInto;
use core::ptr;
use prussia_kernel::sifdma;
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `AUDSRV_IRX` service id.
pub const AUDSRV_IRX: i32 = 0x870_884e;

/// `AUDSRV_ERR_NOERROR`.
pub const ERR_NOERROR: i32 = 0x0000;
/// `AUDSRV_ERR_NOT_INITIALIZED`.
pub const ERR_NOT_INITIALIZED: i32 = 0x0001;
/// `AUDSRV_ERR_RPC_FAILED`.
pub const ERR_RPC_FAILED: i32 = 0x0002;
/// `AUDSRV_ERR_FORMAT_NOT_SUPPORTED`.
pub const ERR_FORMAT_NOT_SUPPORTED: i32 = 0x0003;
/// `AUDSRV_ERR_OUT_OF_MEMORY`.
pub const ERR_OUT_OF_MEMORY: i32 = 0x0004;
/// `AUDSRV_ERR_ARGS`.
pub const ERR_ARGS: i32 = 0x0005;
/// `AUDSRV_ERR_NO_DISC`.
pub const ERR_NO_DISC: i32 = 0x0006;
/// `AUDSRV_ERR_NO_MORE_CHANNELS`.
pub const ERR_NO_MORE_CHANNELS: i32 = 0x0007;
/// `AUDSRV_ERR_FAILED_TO_LOAD_ADPCM`.
pub const ERR_FAILED_TO_LOAD_ADPCM: i32 = 0x0010;
/// `AUDSRV_ERR_FAILED_TO_CREATE_SEMA`.
pub const ERR_FAILED_TO_CREATE_SEMA: i32 = 0x0011;

/// Minimum volume percentage (`MIN_VOLUME`).
pub const MIN_VOLUME: i32 = 0;
/// Maximum volume percentage (`MAX_VOLUME`).
pub const MAX_VOLUME: i32 = 100;

const CMD_INIT: i32 = 0x0000;
const CMD_QUIT: i32 = 0x0001;
const CMD_SET_FORMAT: i32 = 0x0003;
const CMD_PLAY_AUDIO: i32 = 0x0004;
const CMD_WAIT_AUDIO: i32 = 0x0005;
const CMD_STOP_AUDIO: i32 = 0x0006;
const CMD_SET_VOLUME: i32 = 0x0007;
const CMD_SET_THRESHOLD: i32 = 0x0008;
const CMD_PLAY_CD: i32 = 0x0009;
const CMD_STOP_CD: i32 = 0x000A;
const CMD_GET_CDPOS: i32 = 0x000B;
const CMD_GET_TRACKPOS: i32 = 0x000C;
const CMD_GET_NUMTRACKS: i32 = 0x000D;
const CMD_GET_TRACKOFFSET: i32 = 0x000E;
const CMD_PAUSE_CD: i32 = 0x0011;
const CMD_RESUME_CD: i32 = 0x0012;
const CMD_PLAY_SECTORS: i32 = 0x0013;
const CMD_GET_CD_STATUS: i32 = 0x0014;
const CMD_GET_CD_TYPE: i32 = 0x0015;
const CMD_INIT_ADPCM: i32 = 0x0016;
const CMD_ADPCM_SET_VOLUME: i32 = 0x0019;
const CMD_AVAILABLE: i32 = 0x001A;
const CMD_QUEUED: i32 = 0x001B;
const CMD_FREE_ADPCM: i32 = 0x001C;
const CMD_IS_ADPCM_PLAYING: i32 = 0x001D;
const CMD_PLAY_ADPCM: i32 = 0x0018;
const CMD_LOAD_ADPCM: i32 = 0x0017;

const CB_FILLBUF: i32 = 0x0001;
const CB_CDDA_STOP: i32 = 0x0002;

const VOL_VALUES: [i32; 26] = [
    0x0000, 0x0000, 0x0096, 0x0190, 0x0230, 0x0320, 0x042E, 0x0532, 0x05FA, 0x06C2, 0x088E,
    0x09F6, 0x0BC2, 0x0DC0, 0x0FF0, 0x118A, 0x1482, 0x1752, 0x1B4E, 0x1F40, 0x2378, 0x28D2,
    0x2EFE, 0x34F8, 0x3A5C, 0x3FFF,
];

/// Output format (`audsrv_fmt_t`).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Fmt {
    /// Output frequency in Hz.
    pub freq: i32,
    /// Bits per sample (8 or 16).
    pub bits: i32,
    /// Output channels (1 or 2).
    pub channels: i32,
}

/// ADPCM sample descriptor (`audsrv_adpcm_t`).
#[repr(C)]
pub struct Adpcm {
    /// Playback pitch (filled by load).
    pub pitch: i32,
    /// Loop flag (filled by load; C field `loop`).
    pub loop_count: i32,
    /// Channel count (filled by load).
    pub channels: i32,
    /// EE sample buffer (set by load; null on failure).
    pub buffer: *mut u8,
    /// Sample size in bytes (set by load).
    pub size: i32,
}

impl Default for Adpcm {
    fn default() -> Self {
        Self {
            pitch: 0,
            loop_count: 0,
            channels: 0,
            buffer: ptr::null_mut(),
            size: 0,
        }
    }
}

/// Fill-buffer / CDDA-stop callback (`audsrv_callback_t`).
pub type Callback = fn(*mut core::ffi::c_void) -> i32;

#[repr(C, align(16))]
struct Sbuff([u8; 16384]);
#[repr(C, align(16))]
struct SmallBuf([u8; 64]);
#[repr(C, align(16))]
struct RecvBuf([u8; 16]);

static mut SBUFF: Sbuff = Sbuff([0; 16384]);
static mut ARGS: SmallBuf = SmallBuf([0; 64]);
static mut RECV: RecvBuf = RecvBuf([0; 16]);
static mut CB_SERVER: prussia_sif::server::ServerData = prussia_sif::server::ServerData::new();
static mut CB_QUEUE: prussia_sif::server::DataQueue = prussia_sif::server::DataQueue {
    thread_id: -1,
    active: 0,
    link: ptr::null_mut(),
    start: ptr::null_mut(),
    end: ptr::null_mut(),
    next: ptr::null_mut(),
};
#[repr(C, align(16))]
struct CbBuf([u8; 64]);
static mut CB_RPC_BUF: CbBuf = CbBuf([0; 64]);
#[repr(C, align(16))]
struct CbStack([u8; 0x1800]);
static mut CB_STACK: CbStack = CbStack([0; 0x1800]);
static mut CB_THREAD_ID: i32 = 0;
static mut ON_FILLBUF: Option<Callback> = None;
static mut ON_FILLBUF_ARG: *mut core::ffi::c_void = ptr::null_mut();
static mut ON_CDDA_STOP: Option<Callback> = None;
static mut ON_CDDA_STOP_ARG: *mut core::ffi::c_void = ptr::null_mut();

fn cb_rpc_proc(req: &mut prussia_sif::server::RpcRequest) -> *const u8 {
    unsafe {
        match req.number {
            CB_FILLBUF => {
                if let Some(f) = *ptr::addr_of!(ON_FILLBUF) {
                    f(*ptr::addr_of!(ON_FILLBUF_ARG));
                }
            }
            CB_CDDA_STOP => {
                if let Some(f) = *ptr::addr_of!(ON_CDDA_STOP) {
                    f(*ptr::addr_of!(ON_CDDA_STOP_ARG));
                }
            }
            _ => {}
        }
    }
    req.data
}

extern "C" fn cb_thread_main(_arg: *mut core::ffi::c_void) -> ! {
    let queue = || -> &'static mut prussia_sif::server::DataQueue {
        unsafe { &mut *ptr::addr_of_mut!(CB_QUEUE) }
    };
    prussia_sif::server::set_rpc_queue(queue(), prussia_kernel::thread::current_id());
    let server = unsafe { &mut *ptr::addr_of_mut!(CB_SERVER) };
    let buf = unsafe { ptr::addr_of_mut!(CB_RPC_BUF) as *mut u8 };
    prussia_sif::server::register_rpc(server, AUDSRV_IRX, cb_rpc_proc, buf, 64, queue());
    prussia_sif::server::rpc_loop(queue())
}

/// audsrv streaming client.
pub struct Audsrv {
    client: Option<Client>,
    error: i32,
}

impl Audsrv {
    /// Bind, start the callback thread and `AUDSRV_INIT`
    /// (`audsrv_init` equivalent). The IOP heap binds lazily on
    /// first ADPCM use (upstream's `SifInitIopHeap` step).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(AUDSRV_IRX)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        let mut me = Self {
            client: Some(client),
            error: ERR_NOERROR,
        };
        // Callback server thread (upstream priority 0x60).
        me.start_cb_thread()?;
        // AUDSRV_INIT: 64-byte send/recv through sbuff.
        let ret = unsafe {
            let sbuff = &mut *ptr::addr_of_mut!(SBUFF);
            sbuff.0[..64].fill(0);
            prussia_kernel::sync_dcache(sbuff.0.as_ptr(), sbuff.0.as_ptr().add(64));
            let send = core::slice::from_raw_parts(sbuff.0.as_ptr(), 64);
            let recv = core::slice::from_raw_parts_mut(sbuff.0.as_mut_ptr(), 64);
            let cl = me.client.as_mut().unwrap();
            match cl.call(CMD_INIT, send, recv) {
                Ok(()) => {
                    prussia_kernel::invalid_dcache(sbuff.0.as_ptr(), sbuff.0.as_ptr().add(64));
                    i32::from_ne_bytes([sbuff.0[0], sbuff.0[1], sbuff.0[2], sbuff.0[3]])
                }
                Err(e) => {
                    me.error = ERR_RPC_FAILED;
                    return Err(e);
                }
            }
        };
        if ret != 0 {
            me.error = ret;
            return Err(SifError(ret));
        }
        me.error = ERR_NOERROR;
        Ok(me)
    }

    fn start_cb_thread(&mut self) -> Result<()> {
        unsafe {
            if *ptr::addr_of!(CB_THREAD_ID) != 0 {
                return Ok(());
            }
        }
        let stack = unsafe { &mut (*ptr::addr_of_mut!(CB_STACK)).0 };
        let thread = prussia_kernel::thread::Thread::create(cb_thread_main, stack, 0x60)
            .map_err(|e| SifError(e.0))?;
        let tid = thread.id();
        thread
            .start(ptr::null_mut())
            .map_err(|e| SifError(e.0))?;
        core::mem::forget(thread);
        unsafe {
            *ptr::addr_of_mut!(CB_THREAD_ID) = tid;
        }
        Ok(())
    }

    /// Shut down (`audsrv_quit`): sends `AUDSRV_QUIT`, clears
    /// callbacks and terminates the callback thread. The EE
    /// server slot stays registered (no remove-rpc in
    /// prussia_sif); the IOP stops sending after quit.
    pub fn quit(&mut self) -> Result<()> {
        let _ = self.call1(CMD_QUIT, 0);
        self.error = ERR_NOERROR;
        unsafe {
            *ptr::addr_of_mut!(ON_FILLBUF) = None;
            *ptr::addr_of_mut!(ON_CDDA_STOP) = None;
            *ptr::addr_of_mut!(ON_FILLBUF_ARG) = ptr::null_mut();
            *ptr::addr_of_mut!(ON_CDDA_STOP_ARG) = ptr::null_mut();
            let tid = *ptr::addr_of!(CB_THREAD_ID);
            if tid != 0 {
                let thread = prussia_kernel::thread::Thread::from_id(tid);
                let _ = thread.terminate();
                drop(thread);
                *ptr::addr_of_mut!(CB_THREAD_ID) = 0;
            }
        }
        Ok(())
    }

    /// Last audsrv error code (`audsrv_get_error`).
    pub fn get_error(&self) -> i32 {
        self.error
    }

    /// Error code to string (`audsrv_get_error_string`).
    pub fn error_string(&self) -> &'static str {
        match self.error {
            ERR_NOERROR => "No error",
            ERR_NOT_INITIALIZED => "Not initialized",
            ERR_OUT_OF_MEMORY => "Out of IOP memory",
            ERR_RPC_FAILED => "RPC operation failed",
            ERR_FORMAT_NOT_SUPPORTED => "Format not supported",
            ERR_NO_DISC => "No disc in drive",
            _ => "Unknown error",
        }
    }

    fn call_raw(&mut self, func: i32, nargs: usize) -> Result<i32> {
        unsafe {
            let args = &mut *ptr::addr_of_mut!(ARGS);
            let recv = &mut *ptr::addr_of_mut!(RECV);
            prussia_kernel::sync_dcache(args.0.as_ptr(), args.0.as_ptr().add(nargs * 4));
            let send = core::slice::from_raw_parts(args.0.as_ptr(), nargs * 4);
            let recv_slice = core::slice::from_raw_parts_mut(recv.0.as_mut_ptr(), 4);
            let client = self.client.as_mut().expect("Audsrv not initialised");
            client.call(func, send, recv_slice)?;
            prussia_kernel::invalid_dcache(recv.0.as_ptr(), recv.0.as_ptr().add(4));
        }
        let ret = i32::from_ne_bytes(unsafe { (&(*ptr::addr_of!(RECV)).0)[..4].try_into().unwrap() });
        self.error = ret;
        Ok(ret)
    }

    fn call1(&mut self, func: i32, arg: i32) -> Result<i32> {
        unsafe {
            (&mut (*ptr::addr_of_mut!(ARGS)).0)[..4].copy_from_slice(&arg.to_ne_bytes());
        }
        self.call_raw(func, 1)
    }

    fn call2(&mut self, func: i32, arg1: i32, arg2: i32) -> Result<i32> {
        unsafe {
            let a = &mut (*ptr::addr_of_mut!(ARGS)).0;
            a[0..4].copy_from_slice(&arg1.to_ne_bytes());
            a[4..8].copy_from_slice(&arg2.to_ne_bytes());
        }
        self.call_raw(func, 2)
    }

    fn call3(&mut self, func: i32, arg1: i32, arg2: i32, arg3: i32) -> Result<i32> {
        unsafe {
            let a = &mut (*ptr::addr_of_mut!(ARGS)).0;
            a[0..4].copy_from_slice(&arg1.to_ne_bytes());
            a[4..8].copy_from_slice(&arg2.to_ne_bytes());
            a[8..12].copy_from_slice(&arg3.to_ne_bytes());
        }
        self.call_raw(func, 3)
    }

    /// Set the output format (`audsrv_set_format`).
    pub fn set_format(&mut self, fmt: &Fmt) -> Result<i32> {
        self.call3(CMD_SET_FORMAT, fmt.freq, fmt.bits, fmt.channels)
    }

    /// Block until `bytes` can be queued (`audsrv_wait_audio`).
    pub fn wait_audio(&mut self, bytes: i32) -> Result<i32> {
        self.call1(CMD_WAIT_AUDIO, bytes)
    }

    /// Set output volume 0..100 (`audsrv_set_volume`, clamped).
    pub fn set_volume(&mut self, volume: i32) -> Result<i32> {
        let volume = volume.clamp(MIN_VOLUME, MAX_VOLUME);
        self.call1(CMD_SET_VOLUME, VOL_VALUES[(volume / 4) as usize])
    }

    /// Stream a PCM chunk (`audsrv_play_audio`): sends in
    /// <=16380-byte RPC packets; returns total bytes sent. On a
    /// server error the chunk send stops and `Err` carries the
    /// (negated, as upstream) server code.
    pub fn play_audio(&mut self, chunk: &[u8]) -> Result<usize> {
        self.error = ERR_NOERROR;
        let mut sent = 0usize;
        let mut rest = chunk;
        while !rest.is_empty() {
            let copy = core::cmp::min(rest.len(), 16380);
            let copied = unsafe {
                let sbuff = &mut *ptr::addr_of_mut!(SBUFF);
                sbuff.0[0..4].copy_from_slice(&(copy as i32).to_ne_bytes());
                sbuff.0[4..4 + copy].copy_from_slice(&rest[..copy]);
                prussia_kernel::sync_dcache(sbuff.0.as_ptr(), sbuff.0.as_ptr().add(copy + 4));
                let send = core::slice::from_raw_parts(sbuff.0.as_ptr(), copy + 4);
                let recv = core::slice::from_raw_parts_mut(sbuff.0.as_mut_ptr(), 4);
                let client = self.client.as_mut().expect("Audsrv not initialised");
                client.call(CMD_PLAY_AUDIO, send, recv)?;
                prussia_kernel::invalid_dcache(sbuff.0.as_ptr(), sbuff.0.as_ptr().add(4));
                i32::from_ne_bytes([sbuff.0[0], sbuff.0[1], sbuff.0[2], sbuff.0[3]])
            };
            if copied < 0 {
                self.error = -copied;
                return Err(SifError(copied));
            }
            sent += copy;
            rest = &rest[copy..];
        }
        Ok(sent)
    }

    /// Stop streamed audio (`audsrv_stop_audio`).
    pub fn stop_audio(&mut self) -> Result<i32> {
        self.call1(CMD_STOP_AUDIO, 0)
    }

    /// Bytes that can still be queued (`audsrv_available`).
    pub fn available(&mut self) -> Result<i32> {
        self.call1(CMD_AVAILABLE, 0)
    }

    /// Bytes already queued (`audsrv_queued`).
    pub fn queued(&mut self) -> Result<i32> {
        self.call1(CMD_QUEUED, 0)
    }

    /// Install the fill-buffer callback (`audsrv_on_fillbuf`):
    /// sets the IOP threshold first; stored only on success.
    pub fn on_fillbuf(&mut self, amount: i32, cb: Option<Callback>, arg: *mut core::ffi::c_void) -> Result<()> {
        let ret = self.call1(CMD_SET_THRESHOLD, amount)?;
        if ret != 0 {
            return Err(SifError(ret));
        }
        unsafe {
            *ptr::addr_of_mut!(ON_FILLBUF) = cb;
            *ptr::addr_of_mut!(ON_FILLBUF_ARG) = arg;
        }
        Ok(())
    }

    /// Install the CDDA-stop callback (`audsrv_on_cdda_stop`).
    pub fn on_cdda_stop(&mut self, cb: Option<Callback>, arg: *mut core::ffi::c_void) {
        unsafe {
            *ptr::addr_of_mut!(ON_CDDA_STOP) = cb;
            *ptr::addr_of_mut!(ON_CDDA_STOP_ARG) = arg;
        }
    }

    /// Play a CDDA track (`audsrv_play_cd`).
    pub fn play_cd(&mut self, track: i32) -> Result<i32> {
        self.call1(CMD_PLAY_CD, track)
    }

    /// Stop CDDA (`audsrv_stop_cd`).
    pub fn stop_cd(&mut self) -> Result<i32> {
        self.call1(CMD_STOP_CD, 0)
    }

    /// Current CDDA sector (`audsrv_get_cdpos`).
    pub fn get_cdpos(&mut self) -> Result<i32> {
        self.call1(CMD_GET_CDPOS, 0)
    }

    /// Current track position in sectors (`audsrv_get_trackpos`).
    pub fn get_trackpos(&mut self) -> Result<i32> {
        self.call1(CMD_GET_TRACKPOS, 0)
    }

    /// Number of CD tracks (`audsrv_get_numtracks`).
    pub fn get_numtracks(&mut self) -> Result<i32> {
        self.call1(CMD_GET_NUMTRACKS, 0)
    }

    /// First sector of `track` (`audsrv_get_track_offset`).
    pub fn get_track_offset(&mut self, track: i32) -> Result<i32> {
        self.call1(CMD_GET_TRACKOFFSET, track)
    }

    /// Pause CDDA (`audsrv_pause_cd`).
    pub fn pause_cd(&mut self) -> Result<i32> {
        self.call1(CMD_PAUSE_CD, 0)
    }

    /// Resume CDDA (`audsrv_resume_cd`).
    pub fn resume_cd(&mut self) -> Result<i32> {
        self.call1(CMD_RESUME_CD, 0)
    }

    /// Play a sector range (`audsrv_play_sectors`).
    pub fn play_sectors(&mut self, start: i32, end: i32) -> Result<i32> {
        self.call2(CMD_PLAY_SECTORS, start, end)
    }

    /// CD tray status (`audsrv_get_cd_status`).
    pub fn get_cd_status(&mut self) -> Result<i32> {
        self.call1(CMD_GET_CD_STATUS, 0)
    }

    /// Disc type in tray (`audsrv_get_cd_type`).
    pub fn get_cd_type(&mut self) -> Result<i32> {
        self.call1(CMD_GET_CD_TYPE, 0)
    }

    /// Initialise the ADPCM unit (`audsrv_adpcm_init`).
    pub fn adpcm_init(&mut self) -> Result<i32> {
        self.call1(CMD_INIT_ADPCM, 0)
    }

    /// ADPCM channel volume/pan (`audsrv_adpcm_set_volume_and_pan`).
    pub fn adpcm_set_volume_and_pan(&mut self, ch: i32, volume: i32, pan: i32) -> Result<i32> {
        let volume = volume.clamp(MIN_VOLUME, MAX_VOLUME);
        let pan = pan.clamp(-100, 100);
        let mut volumel = volume;
        let mut volumer = volume;
        if pan < 0 {
            volumer = volumer * (100 + pan) / 100;
        } else if pan > 0 {
            volumel = volumel * (100 - pan) / 100;
        }
        self.call3(
            CMD_ADPCM_SET_VOLUME,
            ch,
            VOL_VALUES[(volumel / 4) as usize],
            VOL_VALUES[(volumer / 4) as usize],
        )
    }

    /// Upload an ADPCM sample (`audsrv_load_adpcm`): copies the
    /// data to IOP heap memory over SIF DMA, registers it, and
    /// fills `adpcm` (pitch/loop/channels from the server).
    pub fn load_adpcm(&mut self, adpcm: &mut Adpcm, data: &[u8]) -> Result<i32> {
        let iop_addr = prussia_sif::bootstrap::alloc_iop_heap(data.len())?;
        let dmat = sifdma::SifDmaTransfer {
            src: data.as_ptr() as usize,
            dest: iop_addr,
            size: data.len() as i32,
            attr: 0,
        };
        prussia_kernel::sync_dcache(data.as_ptr(), unsafe { data.as_ptr().add(data.len()) });
        let qid = sifdma::set_dma(&[dmat]).map_err(|e| SifError(e.0))?;
        while sifdma::dma_stat(qid) >= 0 {}
        let result = (|| -> Result<i32> {
            unsafe {
                let a = &mut (*ptr::addr_of_mut!(ARGS)).0;
                a[0..4].copy_from_slice(&(iop_addr as i32).to_ne_bytes());
                a[4..8].copy_from_slice(&(data.len() as i32).to_ne_bytes());
                a[8..12].copy_from_slice(&(adpcm as *const Adpcm as i32).to_ne_bytes());
                prussia_kernel::sync_dcache(a.as_ptr(), a.as_ptr().add(12));
                let send = core::slice::from_raw_parts(a.as_ptr(), 12);
                let recv_buf = &mut *ptr::addr_of_mut!(RECV);
                let recv = core::slice::from_raw_parts_mut(recv_buf.0.as_mut_ptr(), 16);
                let client = self.client.as_mut().expect("Audsrv not initialised");
                client.call(CMD_LOAD_ADPCM, send, recv)?;
                prussia_kernel::invalid_dcache(recv_buf.0.as_ptr(), recv_buf.0.as_ptr().add(16));
            }
            let w = |i: usize| i32::from_ne_bytes(unsafe { (&(*ptr::addr_of!(RECV)).0)[i * 4..i * 4 + 4].try_into().unwrap() });
            let ret = w(0);
            self.error = ret;
            if ret != 0 {
                adpcm.buffer = ptr::null_mut();
                return Ok(ret);
            }
            adpcm.buffer = data.as_ptr() as *mut u8;
            adpcm.size = data.len() as i32;
            adpcm.pitch = w(1);
            adpcm.loop_count = w(2);
            adpcm.channels = w(3);
            Ok(ret)
        })();
        let _ = prussia_sif::bootstrap::free_iop_heap(iop_addr);
        result
    }

    /// Play an uploaded ADPCM sample on `ch` (-1 = any free
    /// channel) (`audsrv_ch_play_adpcm`).
    pub fn ch_play_adpcm(&mut self, ch: i32, adpcm: &Adpcm) -> Result<i32> {
        self.call2(CMD_PLAY_ADPCM, ch, adpcm as *const Adpcm as i32)
    }

    /// Whether a sample is playing (`audsrv_is_adpcm_playing`).
    pub fn is_adpcm_playing(&mut self, ch: i32, adpcm: &Adpcm) -> Result<i32> {
        self.call2(CMD_IS_ADPCM_PLAYING, ch, adpcm as *const Adpcm as i32)
    }

    /// Remove an uploaded sample (`audsrv_free_adpcm`).
    pub fn free_adpcm(&mut self, adpcm: &Adpcm) -> Result<i32> {
        self.call1(CMD_FREE_ADPCM, adpcm as *const Adpcm as i32)
    }
}
