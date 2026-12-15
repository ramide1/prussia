//! `audsrv` IOP audio server (ps2sdk
//! `iop/sound/audsrv` port, LGPL-2.1 upstream): PCM
//! streaming through a ring buffer into SPU2 core 1
//! block transfers with format upsampling to 48 kHz
//! ([`upsamplers`]), CDDA playback from core 0 fed by
//! `sceCdReadCDDA`, and ADPCM voice uploads into SPU2
//! memory. RPC service `0x870884e` (commands per
//! `audsrv.h`); reverse callbacks to the EE (fill-buffer
//! 1, CDDA-stop 2) go through an IOP-side RPC client
//! bound on INIT. Exports `audsrv` v1.4 (ordinals 4–29).
//! The entry parses `thpri=N` (9..=123, default 40) for
//! the RPC thread priority, as upstream.
//!
//! `wmemcpy` (upstream `hw.S`) and the mutex helper
//! (`CreateMutex` = binary sema, `thsemap.h`) are
//! reimplemented in Rust; `DPRINTF` logging is compiled
//! out (upstream gates it behind `DEBUG`).
//!
//! Faithfully preserved upstream quirks (documented):
//! - `audsrv_quit` never clears `initialized`, so a later
//!   INIT returns success without restarting anything.
//! - `audsrv_play_cd(1)` always fails: it asks
//!   `get_track_offset(0)`, which rejects track 0.
//! - `audsrv_set_volume`/`set_threshold`/`wait_audio`
//!   return `+AUDSRV_ERR_ARGS` (positive) on bad args,
//!   while other entry points negate their errors.
//! - `stop_cd` from the CDDA thread terminates itself
//!   before the end callback fires.
//! - Every INIT RPC re-creates the callback mutex and
//!   rebinds the EE callback server (spin `DelayThread
//!   (500)` until bound, unbounded upstream).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o audsrv.irx target/iop/release/prussia_iop_audsrv`.
//! Load `libsd` (`rom0:LIBSD` upstream) before this
//! module so its imports resolve.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

mod upsamplers;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CpuEnableIntr, CpuResumeIntr, CpuSuspendIntr, CreateSema, CreateThread,
    DeleteSema, DeleteThread, DelayThread, FlushDcache, FreeSysMemory, GetThreadId, Kprintf,
    RegisterLibraryEntries, SignalSema, StartThread, TerminateThread, WaitSema, iSignalSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceCdDiskReady, sceCdGetDiskType, sceCdGetToc, sceCdInit, sceCdReadCDDA, sceCdStatus,
    sceCdSync, sceCdTrayReq, sceSdBlockTrans, sceSdBlockTransStatus, sceSdGetAddr, sceSdGetSwitch,
    sceSdInit, sceSdSetAddr, sceSdSetParam, sceSdSetSwitch, sceSdSetTransCallback, sceSdVoiceTrans,
    sceSdVoiceTransStatus, sceSifBindRpc, sceSifCallRpc, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRpcLoop, sceSifSetRpcQueue, CdRMode, IrxExportTable, SdIntrCallback, SifRpcClientData,
    SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};
use upsamplers::{find_upsampler, Upsample};

irx_id!("audsrv", 1, 4);

const AUDSRV_IRX: i32 = 0x870_884e;
const VOICE_DMA_CH: i16 = 0;
const BLOCK_DMA_CH: i16 = 1;

const ERR_NOERROR: i32 = 0;
const ERR_NOT_INITIALIZED: i32 = 1;
const ERR_FORMAT_NOT_SUPPORTED: i32 = 3;
const ERR_OUT_OF_MEMORY: i32 = 4;
const ERR_ARGS: i32 = 5;
const ERR_NO_DISC: i32 = 6;
const ERR_NO_MORE_CHANNELS: i32 = 7;

const MAX_VOLUME: i32 = 0x3fff;

const SD_CORE_0: u16 = 0;
const SD_CORE_1: u16 = 1;
const SD_INIT_COLD: i32 = 0;

const SD_TRANS_WRITE: u16 = 0;
const SD_TRANS_STOP: u16 = 2;
const SD_TRANS_LOOP: u16 = 0x10;
const SD_TRANS_MODE_DMA: u16 = 0;

const P_AVOLL: u16 = (0x0D << 8) | 0x80;
const P_AVOLR: u16 = (0x0E << 8) | 0x80;
const P_BVOLL: u16 = (0x0F << 8) | 0x80;
const P_BVOLR: u16 = (0x10 << 8) | 0x80;
const P_MVOLL: u16 = (0x09 << 8) | 0x80;
const P_MVOLR: u16 = (0x0A << 8) | 0x80;
const VP_VOLL: u16 = 0x00 << 8;
const VP_VOLR: u16 = 0x01 << 8;
const VP_PITCH: u16 = 0x02 << 8;
const SW_KON: u16 = 0x15 << 8;
const SW_KOFF: u16 = 0x16 << 8;
const SW_ENDX: u16 = 0x17 << 8;
const VOICE_START: u16 = (0x20 << 8) | (1 << 6);

const CB_FILLBUF: i32 = 0x0001;
const CB_CDDA_STOP: i32 = 0x0002;
const SIF_NOWAIT: i32 = 0x01;

const SECTOR_SIZE: i32 = 2352;

/// `struct adpcm_list_t` (IOP-heap node), 28 bytes.
#[repr(C)]
struct AdpcmNode {
    next: *mut AdpcmNode,
    id: i32,
    pitch: i32,
    loop_count: i32,
    channels: i32,
    size: i32,
    spu2_addr: i32,
}

/// TOC entry (`sceCdlLOCCD`), 4 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct LocCd {
    minute: u8,
    second: u8,
    sector: u8,
    track: u8,
}

/// `cdda_toc`, 404 bytes.
#[repr(C)]
struct CddaToc {
    num_tracks: i32,
    tracks: [LocCd; 100],
}

#[repr(C, align(16))]
struct AlignedBuf<const N: usize>([u8; N]);

struct Inner {
    // streaming core1 state
    core1_volume: i32,
    core1_freq: i32,
    core1_bits: i32,
    core1_channels: i32,
    core1_sample_shift: i32,
    initialized: i32,
    playing: i32,
    ringbuf: [u8; 20480],
    ringbuf_size: i32,
    readpos: i32,
    writepos: i32,
    play_tid: i32,
    queue_sema: i32,
    transfer_sema: i32,
    fillbuf_threshold: i32,
    format_changed: i32,
    core1_buf: AlignedBuf<0x1000>,
    rendered_left: [i16; 512],
    rendered_right: [i16; 512],
    // rpc server
    qd: SifRpcDataQueue,
    sd0: SifRpcServerData,
    rpc_buffer: [i32; 4500],
    // rpc client (EE callbacks)
    client: SifRpcClientData,
    rpc_sema: i32,
    // adpcm
    adpcm_head: *mut AdpcmNode,
    adpcm_tail: *mut AdpcmNode,
    sbuffer: [u32; 16],
    // cdda
    cdda_initialized: i32,
    cd_playing: i32,
    cd_paused: i32,
    cdda_play_tid: i32,
    cdda_pos: i32,
    cdda_play_start: i32,
    cdda_play_end: i32,
    toc: CddaToc,
    raw_toc: [u8; 3000],
    cd_transfer_sema: i32,
    cd_ringbuf: AlignedBuf<18816>,
    cd_sparebuf: AlignedBuf<1880>,
    core0_buf: AlignedBuf<0x1000>,
    cd_rendered_left: [i16; 512],
    cd_rendered_right: [i16; 512],
}

static mut DATA: Inner = Inner {
    core1_volume: MAX_VOLUME,
    core1_freq: 0,
    core1_bits: 0,
    core1_channels: 0,
    core1_sample_shift: 0,
    initialized: 0,
    playing: 0,
    ringbuf: [0; 20480],
    ringbuf_size: 20480,
    readpos: 0,
    writepos: 0,
    play_tid: 0,
    queue_sema: 0,
    transfer_sema: 0,
    fillbuf_threshold: 0,
    format_changed: 0,
    core1_buf: AlignedBuf([0; 0x1000]),
    rendered_left: [0; 512],
    rendered_right: [0; 512],
    qd: SifRpcDataQueue::new(),
    sd0: SifRpcServerData::new(),
    rpc_buffer: [0; 4500],
    client: SifRpcClientData {
        pkt_addr: core::ptr::null_mut(),
        rpc_id: 0,
        sema_id: 0,
        mode: 0,
        command: 0,
        buf: core::ptr::null_mut(),
        cbuf: core::ptr::null_mut(),
        end_function: None,
        end_param: core::ptr::null_mut(),
        server: core::ptr::null_mut(),
    },
    rpc_sema: 0,
    adpcm_head: core::ptr::null_mut(),
    adpcm_tail: core::ptr::null_mut(),
    sbuffer: [0; 16],
    cdda_initialized: 0,
    cd_playing: 0,
    cd_paused: 0,
    cdda_play_tid: -1,
    cdda_pos: 0,
    cdda_play_start: 0,
    cdda_play_end: 0,
    toc: CddaToc {
        num_tracks: 0,
        tracks: [LocCd {
            minute: 0,
            second: 0,
            sector: 0,
            track: 0,
        }; 100],
    },
    raw_toc: [0; 3000],
    cd_transfer_sema: -1,
    cd_ringbuf: AlignedBuf([0; 18816]),
    cd_sparebuf: AlignedBuf([0; 1880]),
    core0_buf: AlignedBuf([0; 0x1000]),
    cd_rendered_left: [0; 512],
    cd_rendered_right: [0; 512],
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// `create_thread` (common.c): TH_C, 4096 stack, started;
/// 0 on failure (upstream never returns negative).
#[inline(never)]
fn create_thread(entry: extern "C" fn(*mut c_void), priority: i32, param: *mut c_void) -> i32 {
    unsafe {
        let param_rec = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: entry as *const c_void,
            stack_size: 4096,
            priority: priority as u32,
        };
        let tid = CreateThread(&param_rec as *const IopThread as *mut c_void);
        if tid < 0 {
            return 0;
        }
        StartThread(tid, param);
        tid
    }
}

/// `CreateMutex` (thsemap.h): binary sema, initial=state.
#[inline(never)]
fn create_mutex(state: i32) -> i32 {
    let s = IopSema {
        attr: 0,
        option: 0,
        initial: state,
        max: 1,
    };
    unsafe { CreateSema(&s as *const IopSema as *const c_void) }
}

/// `wmemcpy` (hw.S): copy `size` bytes in whole words.
#[inline(never)]
fn wmemcpy(dest: *mut u8, src: *const u8, size: i32) {
    let words = size >> 2;
    if words <= 0 {
        return;
    }
    unsafe {
        let mut d = dest;
        let mut s = src;
        let mut i = 0;
        while i < words {
            let w = core::ptr::read_unaligned(s as *const u32);
            core::ptr::write_unaligned(d as *mut u32, w);
            s = s.add(4);
            d = d.add(4);
            i += 1;
        }
    }
}

#[inline(never)]
fn min_i(a: i32, b: i32) -> i32 {
    if a <= b { a } else { b }
}

// ---- streaming core ----

extern "C" fn transfer_complete(_arg: *mut c_void) -> i32 {
    unsafe { iSignalSema((*data()).transfer_sema) };
    1
}

#[inline(never)]
fn update_volume() {
    unsafe {
        let d = data();
        sceSdSetParam(SD_CORE_1 | P_AVOLL, 0x7fff);
        sceSdSetParam(SD_CORE_1 | P_AVOLR, 0x7fff);
        sceSdSetParam(SD_CORE_0 | P_BVOLL, 0);
        sceSdSetParam(SD_CORE_0 | P_BVOLR, 0);
        let vol = if (*d).playing != 0 {
            (*d).core1_volume
        } else {
            0
        };
        sceSdSetParam(SD_CORE_1 | P_BVOLL, vol as u16);
        sceSdSetParam(SD_CORE_1 | P_BVOLR, vol as u16);
        sceSdSetParam(SD_CORE_0 | P_MVOLL, 0);
        sceSdSetParam(SD_CORE_0 | P_MVOLR, 0);
        sceSdSetParam(SD_CORE_1 | P_MVOLL, MAX_VOLUME as u16);
        sceSdSetParam(SD_CORE_1 | P_MVOLR, MAX_VOLUME as u16);
    }
}

/// `audsrv_stop_audio` (ordinal 10).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_stop_audio() -> i32 {
    unsafe {
        let d = data();
        (*d).playing = 0;
        update_volume();
        (*d).fillbuf_threshold = 0;
        ERR_NOERROR
    }
}

/// `audsrv_format_ok` (ordinal 6).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_format_ok(freq: i32, bits: i32, channels: i32) -> i32 {
    (find_upsampler(freq, bits, channels).is_some()) as i32
}

/// `audsrv_set_format` (ordinal 7).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_set_format(freq: i32, bits: i32, channels: i32) -> i32 {
    unsafe {
        let d = data();
        if audsrv_format_ok(freq, bits, channels) == 0 {
            return -ERR_FORMAT_NOT_SUPPORTED;
        }
        (*d).core1_sample_shift = 0;
        if bits == 16 {
            (*d).core1_sample_shift += 1;
        }
        if channels == 2 {
            (*d).core1_sample_shift += 1;
        }
        (*d).core1_freq = freq;
        (*d).core1_bits = bits;
        (*d).core1_channels = channels;
        let feed_size = ((512 * freq) / 48000) << (*d).core1_sample_shift;
        (*d).ringbuf_size = feed_size * 10;
        (*d).writepos = 0;
        (*d).readpos = (feed_size * 5) & !3;
        (*d).format_changed = 1;
        ERR_NOERROR
    }
}

/// `audsrv_available` (ordinal 28).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_available() -> i32 {
    unsafe {
        let d = data();
        if (*d).writepos <= (*d).readpos {
            (*d).readpos - (*d).writepos
        } else {
            (*d).ringbuf_size - ((*d).writepos - (*d).readpos)
        }
    }
}

/// `audsrv_queued` (ordinal 29).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_queued() -> i32 {
    unsafe {
        let d = data();
        if (*d).writepos < (*d).readpos {
            (*d).ringbuf_size - ((*d).readpos - (*d).writepos)
        } else {
            (*d).writepos - (*d).readpos
        }
    }
}

/// `audsrv_wait_audio` (ordinal 8).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_wait_audio(buflen: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).ringbuf_size < buflen {
            return ERR_ARGS;
        }
        loop {
            if audsrv_available() >= buflen {
                return ERR_NOERROR;
            }
            WaitSema((*d).queue_sema);
        }
    }
}

/// `audsrv_play_audio` (ordinal 9).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_play_audio(buf_in: *const u8, buflen_in: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).initialized == 0 {
            return -ERR_NOT_INITIALIZED;
        }
        if (*d).playing == 0 {
            (*d).playing = 1;
            update_volume();
        }
        let mut buflen = min_i(buflen_in, audsrv_available());
        let mut buf = buf_in;
        let mut sent = 0;
        while buflen > 0 {
            let mut copy = buflen;
            if (*d).writepos >= (*d).readpos {
                copy = min_i((*d).ringbuf_size - (*d).writepos, buflen);
            }
            core::ptr::copy_nonoverlapping(
                buf,
                (*d).ringbuf.as_mut_ptr().add((*d).writepos as usize),
                copy as usize,
            );
            buf = buf.add(copy as usize);
            buflen -= copy;
            sent += copy;
            (*d).writepos += copy;
            if (*d).writepos >= (*d).ringbuf_size {
                (*d).writepos = 0;
            }
        }
        sent
    }
}

/// `audsrv_set_volume` (ordinal 11).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_set_volume(vol: i32) -> i32 {
    if vol < 0 || vol > MAX_VOLUME {
        return ERR_ARGS;
    }
    unsafe {
        (*data()).core1_volume = vol;
        update_volume();
    }
    ERR_NOERROR
}

/// `audsrv_set_threshold` (ordinal 14).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_set_threshold(amount: i32) -> i32 {
    unsafe {
        let d = data();
        if amount > (*d).ringbuf_size / 2 {
            return ERR_ARGS;
        }
        (*d).fillbuf_threshold = amount;
        0
    }
}

extern "C" fn play_thread(_arg: *mut c_void) {
    unsafe {
        let d = data();
        let mut upsampler: Option<upsamplers::UpsamplerFn> = None;
        loop {
            if (*d).format_changed != 0 {
                upsampler = find_upsampler(
                    (*d).core1_freq,
                    (*d).core1_bits,
                    (*d).core1_channels,
                );
                (*d).format_changed = 0;
            }
            if (*d).playing != 0 && upsampler.is_some() {
                let up = Upsample {
                    left: (*d).rendered_left.as_mut_ptr(),
                    right: (*d).rendered_right.as_mut_ptr(),
                    src: (*d).ringbuf.as_ptr().add((*d).readpos as usize),
                };
                let step = upsampler.unwrap()(&up as *const Upsample as *mut Upsample);
                (*d).readpos += step;
                if (*d).readpos >= (*d).ringbuf_size {
                    (*d).readpos = 0;
                }
            } else {
                core::ptr::write_bytes((*d).rendered_left.as_mut_ptr(), 0, 512);
                core::ptr::write_bytes((*d).rendered_right.as_mut_ptr(), 0, 512);
            }
            WaitSema((*d).transfer_sema);
            let mut intr_state: i32 = 0;
            CpuSuspendIntr(&mut intr_state);
            let block = 1 - (sceSdBlockTransStatus(BLOCK_DMA_CH, 0) >> 24) as i32;
            let bufptr = (*d).core1_buf.0.as_mut_ptr().add((block << 11) as usize);
            wmemcpy(bufptr, (*d).rendered_left.as_ptr() as *const u8, 512);
            wmemcpy(bufptr.add(512), (*d).rendered_right.as_ptr() as *const u8, 512);
            wmemcpy(
                bufptr.add(1024),
                (*d).rendered_left.as_ptr().add(256) as *const u8,
                512,
            );
            wmemcpy(
                bufptr.add(1536),
                (*d).rendered_right.as_ptr().add(256) as *const u8,
                512,
            );
            CpuResumeIntr(intr_state);
            let available = audsrv_available();
            if available >= (*d).ringbuf_size / 10 {
                SignalSema((*d).queue_sema);
            }
            if (*d).fillbuf_threshold > 0 && available >= (*d).fillbuf_threshold {
                call_client_callback(CB_FILLBUF);
            }
        }
    }
}

/// `audsrv_init` (ordinal 4).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_init() -> i32 {
    unsafe {
        let d = data();
        if (*d).initialized != 0 {
            return 0;
        }
        if sceSdInit(SD_INIT_COLD) < 0 {
            return -1;
        }
        (*d).readpos = 0;
        (*d).writepos = 0;
        (*d).transfer_sema = create_mutex(0);
        if (*d).transfer_sema < 0 {
            return ERR_OUT_OF_MEMORY;
        }
        (*d).queue_sema = create_mutex(0);
        if (*d).queue_sema < 0 {
            DeleteSema((*d).transfer_sema);
            return ERR_OUT_OF_MEMORY;
        }
        audsrv_stop_audio();
        let cb: SdIntrCallback = transfer_complete;
        sceSdSetTransCallback(BLOCK_DMA_CH as i32, Some(cb));
        sceSdBlockTrans(
            BLOCK_DMA_CH,
            SD_TRANS_LOOP,
            (*d).core1_buf.0.as_mut_ptr(),
            core::mem::size_of::<AlignedBuf<0x1000>>() as u32,
            core::ptr::null_mut(),
        );
        audsrv_set_format(48000, 16, 2);
        (*d).play_tid = create_thread(play_thread, 39, core::ptr::null_mut());
        (*d).initialized = 1;
        ERR_NOERROR
    }
}

/// `audsrv_quit` (ordinal 5). Upstream never clears
/// `initialized` (see module docs).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_quit() -> i32 {
    unsafe {
        let d = data();
        audsrv_stop_audio();
        audsrv_stop_cd();
        audsrv_adpcm_init();
        sceSdSetTransCallback(BLOCK_DMA_CH as i32, None);
        sceSdBlockTrans(
            BLOCK_DMA_CH,
            SD_TRANS_STOP,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
        );
        if (*d).play_tid > 0 {
            TerminateThread((*d).play_tid);
            DeleteThread((*d).play_tid);
            (*d).play_tid = 0;
        }
        deinitialize_rpc_client();
        if (*d).transfer_sema > 0 {
            DeleteSema((*d).transfer_sema);
            (*d).transfer_sema = 0;
        }
        if (*d).queue_sema > 0 {
            DeleteSema((*d).queue_sema);
            (*d).queue_sema = 0;
        }
        0
    }
}

// ---- RPC client (EE callbacks) ----

extern "C" fn call_end_callback(_end_param: *mut c_void) {
    unsafe { iSignalSema((*data()).rpc_sema) };
}

#[inline(never)]
fn initialize_rpc_client() {
    unsafe {
        let d = data();
        (*d).rpc_sema = create_mutex(1); // IOP_MUTEX_UNLOCKED
        (*d).client.server = core::ptr::null_mut();
        // Upstream: unbounded spin until the EE callback
        // server binds (DelayThread(500) between tries).
        while sceSifBindRpc(core::ptr::addr_of_mut!((*d).client), AUDSRV_IRX, 0) < 0
            || (*d).client.server.is_null()
        {
            DelayThread(500);
        }
    }
}

#[inline(never)]
fn deinitialize_rpc_client() {
    unsafe {
        let d = data();
        (*d).client = SifRpcClientData {
            pkt_addr: core::ptr::null_mut(),
            rpc_id: 0,
            sema_id: 0,
            mode: 0,
            command: 0,
            buf: core::ptr::null_mut(),
            cbuf: core::ptr::null_mut(),
            end_function: None,
            end_param: core::ptr::null_mut(),
            server: core::ptr::null_mut(),
        };
        DeleteSema((*d).rpc_sema);
    }
}

#[inline(never)]
fn call_client_callback(id: i32) {
    unsafe {
        let d = data();
        WaitSema((*d).rpc_sema);
        sceSifCallRpc(
            core::ptr::addr_of_mut!((*d).client),
            id,
            SIF_NOWAIT,
            core::ptr::null(),
            0,
            core::ptr::null_mut(),
            0,
            Some(call_end_callback),
            core::ptr::null_mut(),
        );
    }
}

// ---- ADPCM ----

#[inline(never)]
unsafe fn adpcm_loaded(id: i32) -> *mut AdpcmNode {
    let mut cur = (*data()).adpcm_head;
    while !cur.is_null() {
        if (*cur).id == id {
            return cur;
        }
        cur = (*cur).next;
    }
    core::ptr::null_mut()
}

#[inline(never)]
unsafe fn free_all_samples() {
    let d = data();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut p = (*d).adpcm_head;
    while !p.is_null() {
        let q = (*p).next;
        FreeSysMemory(p as *mut c_void);
        p = q;
    }
    (*d).adpcm_head = core::ptr::null_mut();
    (*d).adpcm_tail = core::ptr::null_mut();
    CpuResumeIntr(state);
}

/// `free_sample` (RPC FREE_ADPCM; not exported upstream).
#[inline(never)]
pub extern "C" fn free_sample(id: u32) -> i32 {
    unsafe {
        let d = data();
        let mut adpcm = (*d).adpcm_head;
        let mut parent: *mut AdpcmNode = core::ptr::null_mut();
        while !adpcm.is_null() {
            if (*adpcm).id == id as i32 {
                break;
            }
            parent = adpcm;
            adpcm = (*adpcm).next;
        }
        if adpcm.is_null() {
            return ERR_NOERROR;
        }
        if !parent.is_null() {
            (*parent).next = (*adpcm).next;
        }
        if (*d).adpcm_head == adpcm {
            (*d).adpcm_head = (*adpcm).next;
        }
        if (*d).adpcm_tail == adpcm {
            (*d).adpcm_tail = parent;
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        FreeSysMemory(adpcm as *mut c_void);
        CpuResumeIntr(state);
        ERR_NOERROR
    }
}

/// `audsrv_load_adpcm` (ordinal 25): returns the reply
/// words in the static sbuffer (upstream RPC payload).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_load_adpcm(buffer: *mut u32, size: i32, id: i32) -> *mut c_void {
    unsafe {
        let d = data();
        let mut adpcm = adpcm_loaded(id);
        if adpcm.is_null() {
            let mut spu2_addr: i32 = 0x5010;
            if !(*d).adpcm_tail.is_null() {
                spu2_addr = (*(*d).adpcm_tail).spu2_addr + (*(*d).adpcm_tail).size;
            }
            if spu2_addr + size - 16 > 2097152 {
                *(*d).sbuffer.as_mut_ptr() = (-ERR_OUT_OF_MEMORY) as u32;
                return (*d).sbuffer.as_mut_ptr() as *mut c_void;
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let node = AllocSysMemory(0, core::mem::size_of::<AdpcmNode>() as i32, core::ptr::null_mut())
                as *mut AdpcmNode;
            CpuResumeIntr(state);
            adpcm = node;
            (*adpcm).id = id;
            (*adpcm).spu2_addr = spu2_addr;
            (*adpcm).size = size - 16;
            (*adpcm).next = core::ptr::null_mut();
            (*adpcm).pitch = *buffer.add(2) as i32;
            (*adpcm).loop_count = ((*buffer.add(1) >> 16) & 0xFF) as i32;
            (*adpcm).channels = ((*buffer.add(1) >> 8) & 0xFF) as i32;
            if (*d).adpcm_head.is_null() {
                (*d).adpcm_head = adpcm;
                (*d).adpcm_tail = adpcm;
            } else {
                (*(*d).adpcm_tail).next = adpcm;
                (*d).adpcm_tail = adpcm;
            }
            sceSdVoiceTrans(
                VOICE_DMA_CH,
                SD_TRANS_WRITE | SD_TRANS_MODE_DMA,
                (buffer as *mut u8).add(16),
                adpcm.cast::<u8>().add(core::mem::offset_of!(AdpcmNode, spu2_addr)) as *mut u32,
                (*adpcm).size as u32,
            );
            sceSdVoiceTransStatus(VOICE_DMA_CH, 1);
        }
        *(*d).sbuffer.as_mut_ptr() = 0;
        *(*d).sbuffer.as_mut_ptr().add(1) = (*adpcm).pitch as u32;
        *(*d).sbuffer.as_mut_ptr().add(2) = (*adpcm).loop_count as u32;
        *(*d).sbuffer.as_mut_ptr().add(3) = (*adpcm).channels as u32;
        (*d).sbuffer.as_mut_ptr() as *mut c_void
    }
}

#[inline(never)]
fn adpcm_alloc_channel() -> i32 {
    unsafe {
        let endx = sceSdGetSwitch(SD_CORE_1 | SW_ENDX);
        if endx == 0 {
            return -ERR_NO_MORE_CHANNELS;
        }
        let mut i = 1u32;
        let mut channel: i32 = -1;
        while channel < 0 && i < 24 {
            if endx & (1 << i) != 0 {
                channel = i as i32;
            }
            i += 1;
        }
        if channel == -1 {
            return -ERR_NO_MORE_CHANNELS;
        }
        channel
    }
}

/// `audsrv_ch_play_adpcm` (ordinal 26).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_ch_play_adpcm(ch: i32, id: u32) -> i32 {
    unsafe {
        let a = adpcm_loaded(id as i32);
        if a.is_null() {
            return ERR_ARGS;
        }
        let channel;
        if ch >= 0 && ch < 24 {
            let endx = sceSdGetSwitch(SD_CORE_1 | SW_ENDX);
            if endx & (1u32 << ch) == 0 {
                return -ERR_NO_MORE_CHANNELS;
            }
            channel = ch;
        } else {
            channel = adpcm_alloc_channel();
            if channel < 0 {
                return channel;
            }
        }
        sceSdSetParam(
            SD_CORE_1 | ((channel as u16) << 1) | VP_PITCH,
            (*a).pitch as u16,
        );
        sceSdSetAddr(
            SD_CORE_1 | ((channel as u16) << 1) | VOICE_START,
            (*a).spu2_addr as u32,
        );
        sceSdSetSwitch(SD_CORE_1 | SW_KON, 1u32 << channel);
        channel
    }
}

/// `audsrv_is_adpcm_playing` (RPC only; not exported).
#[inline(never)]
pub extern "C" fn audsrv_is_adpcm_playing(ch: i32, id: u32) -> i32 {
    unsafe {
        if ch > 24 {
            return 0;
        }
        let endx = sceSdGetSwitch(SD_CORE_1 | SW_ENDX);
        if endx & (1u32 << (ch as u32)) != 0 {
            return 0;
        }
        let a = adpcm_loaded(id as i32);
        if a.is_null() {
            return ERR_ARGS;
        }
        ((*a).spu2_addr as u32
            == sceSdGetAddr(SD_CORE_1 | ((ch as u16) << 1) | VOICE_START)) as i32
    }
}

/// `audsrv_adpcm_init` (ordinal 24).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_adpcm_init() -> i32 {
    unsafe {
        let d = data();
        Kprintf(b"audsrv_adpcm_init()\n\0".as_ptr());
        let mut voice = 0u32;
        while voice < 24 {
            sceSdSetSwitch(SD_CORE_1 | SW_KOFF, 1u32 << voice);
            sceSdSetParam(SD_CORE_1 | ((voice as u16) << 1) | VP_VOLL, 0x3fff);
            sceSdSetParam(SD_CORE_1 | ((voice as u16) << 1) | VP_VOLR, 0x3fff);
            voice += 1;
        }
        if !(*d).adpcm_head.is_null() {
            free_all_samples();
        }
        ERR_NOERROR
    }
}

/// `audsrv_adpcm_set_volume` (ordinal 27).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_adpcm_set_volume(ch: i32, voll: i32, volr: i32) -> i32 {
    if voll < 0 || voll > MAX_VOLUME || volr < 0 || volr > MAX_VOLUME {
        return ERR_ARGS;
    }
    unsafe {
        sceSdSetParam(SD_CORE_1 | ((ch as u16) << 1) | VP_VOLL, voll as u16);
        sceSdSetParam(SD_CORE_1 | ((ch as u16) << 1) | VP_VOLR, volr as u16);
    }
    ERR_NOERROR
}

// ---- CDDA ----

#[inline(never)]
fn btoi(b: u8) -> i32 {
    (((b >> 4) & 0xF) * 10 + (b & 0xF)) as i32
}

extern "C" fn cd_transfer_complete(_arg: *mut c_void) -> i32 {
    unsafe { iSignalSema((*data()).cd_transfer_sema) };
    1
}

#[inline(never)]
fn cd_init() -> i32 {
    unsafe {
        let d = data();
        (*d).toc.num_tracks = 0;
        if (*d).cd_transfer_sema < 0 {
            (*d).cd_transfer_sema = create_mutex(0);
            if (*d).cd_transfer_sema < 0 {
                return ERR_OUT_OF_MEMORY;
            }
        }
        0
    }
}

/// `audsrv_get_cd_type` (ordinal 23).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_cd_type() -> i32 {
    let t = unsafe { sceCdGetDiskType() };
    if t == 0 {
        -ERR_NO_DISC
    } else {
        t
    }
}

/// `audsrv_get_cd_status` (ordinal 22).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_cd_status() -> i32 {
    unsafe { sceCdStatus() }
}

#[inline(never)]
fn process_toc() -> i32 {
    unsafe {
        let d = data();
        sceCdGetToc((*d).raw_toc.as_mut_ptr());
        let raw = (*d).raw_toc.as_ptr();
        (*d).toc.num_tracks = btoi(*raw.add(17));
        let mut track = 0i32;
        while track < (*d).toc.num_tracks {
            let ptr = raw.add(37 + (10 * track) as usize);
            let e = (*d).toc.tracks.as_mut_ptr().add(track as usize);
            (*e).track = track as u8;
            (*e).minute = btoi(*ptr) as u8;
            (*e).second = btoi(*ptr.add(1)) as u8;
            (*e).sector = btoi(*ptr.add(2)) as u8;
            track += 1;
        }
        let e = (*d)
            .toc
            .tracks
            .as_mut_ptr()
            .add((*d).toc.num_tracks as usize);
        (*e).track = (*d).toc.num_tracks as u8;
        (*e).minute = btoi(*raw.add(34)) as u8;
        (*e).second = btoi(*raw.add(35)) as u8;
        (*e).sector = btoi(*raw.add(36)) as u8;
        0
    }
}

#[inline(never)]
fn initialize_cdda() -> i32 {
    unsafe {
        let d = data();
        if (*d).cdda_initialized != 0 {
            return 0;
        }
        Kprintf(b"initializing cdda\n\0".as_ptr());
        let err = cd_init();
        if err < 0 {
            return err;
        }
        sceCdInit(0);
        let mut dummy: u32 = 0;
        sceCdTrayReq(2, &mut dummy);
        Kprintf(b"TrayReq returned %d\n\0".as_ptr(), dummy as i32);
        sceCdDiskReady(0);
        sceCdSync(0);
        let t = audsrv_get_cd_type();
        if t != 0x11 && t != 0x13 && t != 0xfd {
            return -ERR_ARGS;
        }
        process_toc();
        (*d).cdda_initialized = 1;
        0
    }
}

/// `audsrv_get_numtracks` (ordinal 17).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_numtracks() -> i32 {
    let err = initialize_cdda();
    if err < 0 {
        return err;
    }
    unsafe { (*data()).toc.num_tracks }
}

/// `audsrv_get_track_offset` (ordinal 18).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_track_offset(track: i32) -> i32 {
    unsafe {
        let d = data();
        if initialize_cdda() < 0 {
            return -ERR_NOT_INITIALIZED;
        }
        if track < 1 || track > (*d).toc.num_tracks {
            return -ERR_ARGS;
        }
        let e = (*d).toc.tracks.as_ptr().add(track as usize);
        let mut offset = ((*e).minute as i32) * 60 + (*e).second as i32;
        offset = offset * 75 + (*e).sector as i32 - 150;
        offset
    }
}

#[inline(never)]
unsafe fn read_sectors(dest: *mut u8, sector: i32, count: i32) -> i32 {
    let mut mode = CdRMode {
        trycount: 32,
        spindlctrl: 1, // SCECdSpinNom
        datapattern: 0, // SCECdSecS2048
        pad: 0,
    };
    let max_retries = 32;
    let mut tries = 0;
    while tries < max_retries {
        sceCdDiskReady(0);
        if sceCdReadCDDA(sector as u32, count as u32, dest as *mut c_void, &mut mode) != 0 {
            break;
        }
        tries += 1;
    }
    sceCdSync(0);
    if tries == max_retries {
        -1
    } else {
        count
    }
}

#[inline(never)]
fn stop_cd_stream() {
    unsafe {
        let d = data();
        (*d).cd_playing = 0;
        (*d).cdda_pos = 0;
        (*d).cdda_play_start = 0;
        (*d).cdda_play_end = 0;
        sceSdSetTransCallback(SD_CORE_0 as i32, None);
        sceSdBlockTrans(
            SD_CORE_0 as i16,
            SD_TRANS_STOP,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
        );
    }
}

/// `audsrv_cd_pause` (ordinal 19).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_cd_pause() -> i32 {
    unsafe { (*data()).cd_paused = 1 };
    ERR_NOERROR
}

/// `audsrv_cd_resume` (ordinal 20).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_cd_resume() -> i32 {
    unsafe { (*data()).cd_paused = 0 };
    ERR_NOERROR
}

extern "C" fn cdda_procedure(_arg: *mut c_void) {
    unsafe {
        let d = data();
        Kprintf(
            b"cdda_procedure started with %d, %d\n\0".as_ptr(),
            (*d).cdda_play_start,
            (*d).cdda_play_end,
        );
        if (*d).cdda_play_start >= (*d).cdda_play_end {
            return;
        }
        let up44k1 = find_upsampler(44100, 16, 2).unwrap();
        let ring_size = core::mem::size_of::<AlignedBuf<18816>>() as i32;
        (*d).cdda_pos = (*d).cdda_play_start;
        Kprintf(
            b"playing sectors %d - %d (%d sectors)\n\0".as_ptr(),
            (*d).cdda_play_start,
            (*d).cdda_play_end,
            (*d).cdda_play_end - (*d).cdda_play_start,
        );
        let mut offset: i32 = 0;
        let nsectors = ring_size / SECTOR_SIZE;
        Kprintf(b"filling buffer with nsectors %d..\n\0".as_ptr(), nsectors);
        if read_sectors((*d).cd_ringbuf.0.as_mut_ptr(), (*d).cdda_pos, nsectors) != nsectors {
            Kprintf(b"failed to read %d sectors..\n\0".as_ptr(), nsectors);
            return;
        }
        (*d).cdda_pos += nsectors;
        Kprintf(b"sectors read.. now setting callbacks\n\0".as_ptr());
        let cb: SdIntrCallback = cd_transfer_complete;
        sceSdSetTransCallback(SD_CORE_0 as i32, Some(cb));
        sceSdBlockTrans(
            SD_CORE_0 as i16,
            SD_TRANS_LOOP,
            (*d).core0_buf.0.as_mut_ptr(),
            core::mem::size_of::<AlignedBuf<0x1000>>() as u32,
            core::ptr::null_mut(),
        );
        Kprintf(b"callbacks kicked, starting loop\n\0".as_ptr());
        let mut last_read: i32 = 0;
        core::ptr::write_bytes((*d).cd_rendered_left.as_mut_ptr(), 0, 512);
        core::ptr::write_bytes((*d).cd_rendered_right.as_mut_ptr(), 0, 512);
        while (*d).cdda_pos < (*d).cdda_play_end {
            WaitSema((*d).cd_transfer_sema);
            let mut intr_state: i32 = 0;
            CpuSuspendIntr(&mut intr_state);
            let block = 1 - (sceSdBlockTransStatus(SD_CORE_0 as i16, 0) >> 24) as i32;
            let bufptr = (*d).core0_buf.0.as_mut_ptr().add((block << 11) as usize);
            if (*d).cd_paused == 0 {
                let mut up = Upsample {
                    left: (*d).cd_rendered_left.as_mut_ptr(),
                    right: (*d).cd_rendered_right.as_mut_ptr(),
                    src: core::ptr::null(),
                };
                if ((offset + 1880) as u32) < ring_size as u32 {
                    up.src = (*d).cd_ringbuf.0.as_ptr().add(offset as usize);
                    offset += up44k1(&mut up);
                } else {
                    let sz = ring_size - offset;
                    wmemcpy(
                        (*d).cd_sparebuf.0.as_mut_ptr(),
                        (*d).cd_ringbuf.0.as_ptr().add(offset as usize),
                        sz,
                    );
                    wmemcpy(
                        (*d).cd_sparebuf.0.as_mut_ptr().add(sz as usize),
                        (*d).cd_ringbuf.0.as_ptr(),
                        1880 - sz,
                    );
                    offset = 1880 - sz;
                    up.src = (*d).cd_sparebuf.0.as_ptr();
                    up44k1(&mut up);
                }
                wmemcpy(bufptr, (*d).cd_rendered_left.as_ptr() as *const u8, 512);
                wmemcpy(
                    bufptr.add(512),
                    (*d).cd_rendered_right.as_ptr() as *const u8,
                    512,
                );
                wmemcpy(
                    bufptr.add(1024),
                    (*d).cd_rendered_left.as_ptr().add(256) as *const u8,
                    512,
                );
                wmemcpy(
                    bufptr.add(1536),
                    (*d).cd_rendered_right.as_ptr().add(256) as *const u8,
                    512,
                );
            } else {
                core::ptr::write_bytes(bufptr, 0, 2048);
            }
            CpuResumeIntr(intr_state);
            if offset / SECTOR_SIZE != last_read {
                if read_sectors(
                    (*d).cd_ringbuf.0.as_mut_ptr().add((last_read * SECTOR_SIZE) as usize),
                    (*d).cdda_pos,
                    1,
                ) != 1
                {
                    Kprintf(b"failed to read 1 sector\n\0".as_ptr());
                    break;
                }
                last_read = offset / SECTOR_SIZE;
                (*d).cdda_pos += 1;
            }
        }
        audsrv_stop_cd();
        call_client_callback(CB_CDDA_STOP);
    }
}

/// `audsrv_get_cdpos` (ordinal 15).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_cdpos() -> i32 {
    unsafe {
        let d = data();
        if (*d).cd_playing == 0 {
            0
        } else {
            (*d).cdda_pos
        }
    }
}

/// `audsrv_get_trackpos` (ordinal 16).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_get_trackpos() -> i32 {
    unsafe {
        let d = data();
        if (*d).cd_playing == 0 {
            0
        } else {
            (*d).cdda_pos - (*d).cdda_play_start
        }
    }
}

/// `audsrv_cd_play_sectors` (ordinal 21).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_cd_play_sectors(start: i32, end: i32) -> i32 {
    unsafe {
        let d = data();
        if initialize_cdda() < 0 {
            return ERR_NOT_INITIALIZED;
        }
        audsrv_stop_cd();
        (*d).cdda_play_start = start;
        (*d).cdda_play_end = end;
        (*d).cdda_pos = start;
        (*d).cdda_play_tid = create_thread(cdda_procedure, 48, core::ptr::null_mut());
        if (*d).cdda_play_tid < 0 {
            return ERR_OUT_OF_MEMORY;
        }
        Kprintf(b"cdda thread 0x%x started\n\0".as_ptr(), (*d).cdda_play_tid);
        (*d).cd_playing = 1;
        ERR_NOERROR
    }
}

/// `audsrv_play_cd` (ordinal 12).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_play_cd(track: i32) -> i32 {
    unsafe {
        let d = data();
        Kprintf(b"request to play track %d\n\0".as_ptr(), track);
        if initialize_cdda() < 0 {
            return ERR_NOT_INITIALIZED;
        }
        if track < 1 || track > (*d).toc.num_tracks {
            return ERR_ARGS;
        }
        let t = sceCdGetDiskType();
        if track == 1 && (t == 11 || t == 0x13) {
            return ERR_ARGS;
        }
        let start = audsrv_get_track_offset(track - 1);
        let end = audsrv_get_track_offset(track);
        if start < 0 || end < 0 || end < start {
            return ERR_ARGS;
        }
        let ret = audsrv_cd_play_sectors(start, end);
        sceSdSetParam(SD_CORE_0 | P_BVOLL, 0x7fff);
        sceSdSetParam(SD_CORE_0 | P_BVOLR, 0x7fff);
        sceSdSetParam(SD_CORE_0 | P_MVOLL, MAX_VOLUME as u16);
        sceSdSetParam(SD_CORE_0 | P_MVOLR, MAX_VOLUME as u16);
        ret
    }
}

/// `audsrv_stop_cd` (ordinal 13).
#[no_mangle]
#[inline(never)]
pub extern "C" fn audsrv_stop_cd() -> i32 {
    unsafe {
        let d = data();
        stop_cd_stream();
        if (*d).cdda_play_tid >= 0 {
            TerminateThread((*d).cdda_play_tid);
            DeleteThread((*d).cdda_play_tid);
            (*d).cdda_play_tid = -1;
        }
        0
    }
}

// ---- RPC server ----

#[inline(never)]
fn rpc_command(func: i32, data_: *mut c_void) -> *mut c_void {
    unsafe {
        let buf = data_ as *mut u32;
        let w = |i: usize| *buf.add(i) as i32;
        let ret = match func {
            0x00 => {
                let r = audsrv_init();
                initialize_rpc_client();
                r
            }
            0x02 => audsrv_format_ok(w(0), w(1), w(2)),
            0x03 => audsrv_set_format(w(0), w(1), w(2)),
            0x05 => audsrv_wait_audio(w(0)),
            0x04 => audsrv_play_audio(buf.add(1) as *const u8, w(0)),
            0x06 => audsrv_stop_audio(),
            0x07 => audsrv_set_volume(w(0)),
            0x01 => audsrv_quit(),
            0x09 => audsrv_play_cd(w(0)),
            0x0A => audsrv_stop_cd(),
            0x0B => audsrv_get_cdpos(),
            0x0C => audsrv_get_trackpos(),
            0x08 => audsrv_set_threshold(w(0)),
            0x0D => audsrv_get_numtracks(),
            0x0E => audsrv_get_track_offset(w(0)),
            0x13 => audsrv_cd_play_sectors(w(0), w(1)),
            0x14 => audsrv_get_cd_status(),
            0x15 => audsrv_get_cd_type(),
            0x11 => audsrv_cd_pause(),
            0x12 => audsrv_cd_resume(),
            0x16 => audsrv_adpcm_init(),
            // Upstream returns the sbuffer reply directly.
            0x17 => return audsrv_load_adpcm(w(0) as *mut u32, w(1), w(2)),
            0x18 => audsrv_ch_play_adpcm(w(0), *buf.add(1)),
            0x1D => audsrv_is_adpcm_playing(w(0), *buf.add(1)),
            0x1C => free_sample(*buf),
            0x19 => audsrv_adpcm_set_volume(w(0), w(1), w(2)),
            0x1A => audsrv_available(),
            0x1B => audsrv_queued(),
            _ => -1,
        };
        *buf = ret as u32;
        data_
    }
}

extern "C" fn rpc_command_entry(func: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    rpc_command(func, data_)
}

extern "C" fn rpc_server_thread(_arg: *mut c_void) {
    unsafe {
        let d = data();
        sceSifInitRpc(0);
        let qd = core::ptr::addr_of_mut!((*d).qd);
        sceSifSetRpcQueue(qd, GetThreadId());
        let handler: SifRpcFunc = rpc_command_entry;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*d).sd0),
            AUDSRV_IRX,
            handler,
            (*d).rpc_buffer.as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
    }
}

#[inline(never)]
fn initialize_rpc_thread(priority: i32) -> i32 {
    (create_thread(rpc_server_thread, priority, core::ptr::null_mut()) > 0) as i32
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `audsrv` v1.4 export table (defined in asm below).
    static _exp_audsrv: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_audsrv))
}

#[inline(never)]
fn strtol10(s: *const u8) -> (i32, usize) {
    unsafe {
        let mut p = s;
        let mut neg = false;
        while *p == b' ' || *p == b'\t' {
            p = p.add(1);
        }
        if *p == b'-' {
            neg = true;
            p = p.add(1);
        } else if *p == b'+' {
            p = p.add(1);
        }
        let start = p;
        let mut v: i32 = 0;
        while *p >= b'0' && *p <= b'9' {
            v = v * 10 + (*p - b'0') as i32;
            p = p.add(1);
        }
        if p == start {
            return (0, 0);
        }
        (if neg { -v } else { v }, p.offset_from(s) as usize)
    }
}

#[inline(never)]
fn parse_thpri(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let mut rpc_thpri = 40;
        let args = argv as *const *const u8;
        let mut i = 1;
        while i < argc {
            let arg = *args.add(i as usize);
            if !arg.is_null() {
                let mut j = 0usize;
                let mut eq = true;
                while j < 6 {
                    if *arg.add(j) != b"thpri="[j] {
                        eq = false;
                        break;
                    }
                    j += 1;
                }
                if eq {
                    let (prio, used) = strtol10(arg.add(6));
                    let end_ok = *arg.add(6 + used) == 0;
                    if used > 0 && end_ok && prio >= 9 && prio <= 123 {
                        rpc_thpri = prio;
                    } else {
                        Kprintf(b"audsrv: ignoring invalid argument '%s'\n\0".as_ptr(), arg);
                    }
                }
            }
            i += 1;
        }
        rpc_thpri
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let rpc_thpri = parse_thpri(argc, argv);
        FlushDcache();
        CpuEnableIntr();
        Kprintf(b"greetings from version 0.93 !\n\0".as_ptr());
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        audsrv_adpcm_init();
        initialize_rpc_thread(rpc_thpri);
        MODULE_RESIDENT_END
    }
}

// audsrv v1.4 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_audsrv\n",
    "_exp_audsrv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0104\n",
    ".short 0\n",
    ".ascii \"audsrv\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word audsrv_init\n",
    ".word audsrv_quit\n",
    ".word audsrv_format_ok\n",
    ".word audsrv_set_format\n",
    ".word audsrv_wait_audio\n",
    ".word audsrv_play_audio\n",
    ".word audsrv_stop_audio\n",
    ".word audsrv_set_volume\n",
    ".word audsrv_play_cd\n",
    ".word audsrv_stop_cd\n",
    ".word audsrv_set_threshold\n",
    ".word audsrv_get_cdpos\n",
    ".word audsrv_get_trackpos\n",
    ".word audsrv_get_numtracks\n",
    ".word audsrv_get_track_offset\n",
    ".word audsrv_cd_pause\n",
    ".word audsrv_cd_resume\n",
    ".word audsrv_cd_play_sectors\n",
    ".word audsrv_get_cd_status\n",
    ".word audsrv_get_cd_type\n",
    ".word audsrv_adpcm_init\n",
    ".word audsrv_load_adpcm\n",
    ".word audsrv_ch_play_adpcm\n",
    ".word audsrv_adpcm_set_volume\n",
    ".word audsrv_available\n",
    ".word audsrv_queued\n",
    ".word 0\n",
);
