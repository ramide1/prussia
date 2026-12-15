//! `ps2snd` IOP server (ps2sdk `iop/sound/ps2snd`
//! port, Academic Free License 2.0 upstream): a thin
//! SIF RPC proxy (`0x80068000`, commands per
//! `ps2snd.h`) forwarding libsd calls to the `libsd`
//! module, plus ADPCM file streaming (`sndStream*`)
//! from IOP-side files into SPU2 voices with double
//! buffering driven by the SPU2 IRQ handler. There is
//! **no export table** upstream; the entry only applies
//! the optional debug-level argument (`e/w/i/d` first
//! letter of arg 1) and spawns the RPC thread
//! (priority 40, stack 0x800).
//!
//! Faithfully preserved upstream quirks (documented):
//! - Void RPCs (SetParam/SetSwitch/SetAddr/
//!   SetCoreAttr/GetEffectAttr) never write the reply
//!   word, so the EE sees the previous call's result in
//!   `rpc_buffer[1][0]`; unknown commands return a null
//!   response buffer (and log at warning level).
//! - `sndStreamOpen`'s header-read failure returns -1
//!   leaking the buffer and fd; EOF and read errors are
//!   treated identically by the stream thread.
//! - Reply results for `PS2SND_Init` etc. go to the
//!   response buffer, mirroring upstream's `rs`/`ru`
//!   aliasing of `rpc_buffer[1]`.
//!
//! Safety deviation: the debug-arg deref is null-guarded
//! (upstream reads `argv[1][0]` whenever `argc >= 1`),
//! and `sndStreamSetPosition` rejects a zero chunk
//! instead of dividing by it.
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o ps2snd.irx target/iop/release/prussia_iop_ps2snd`.
//! Load `libsd` first so the imports resolve.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateSema, CreateThread, CpuEnableIntr, DeleteThread, FlushDcache,
    FreeSysMemory, GetThreadId, Kprintf, QueryMaxFreeMemSize, SignalSema, StartThread, WaitSema,
    iSignalSema, io_close, io_lseek, io_open, io_read,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSdBlockTrans, sceSdBlockTransStatus, sceSdClearEffectWorkArea, sceSdGetAddr,
    sceSdGetCoreAttr, sceSdGetEffectAttr, sceSdGetParam, sceSdGetSwitch, sceSdInit, sceSdNote2Pitch,
    sceSdPitch2Note, sceSdProcBatch, sceSdProcBatchEx, sceSdSetAddr, sceSdSetCoreAttr,
    sceSdSetEffectAttr, sceSdSetParam, sceSdSetSwitch, sceSdSetSpu2IntrHandler, sceSdVoiceTrans,
    sceSdVoiceTransStatus, sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue,
    SdBatch, SdEffectAttr, SdSpu2IntrHandler, SifRpcDataQueue, SifRpcFunc, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("ps2snd", 0, 1);

const BINDID_PS2SND: i32 = 0x8006_8000u32.cast_signed();

const OUT_ERROR: i32 = 0;
const OUT_WARNING: i32 = 1;
const OUT_INFO: i32 = 2;
const OUT_DEBUG: i32 = 3;

const SD_TRANS_WRITE: u16 = 0;
const SD_TRANS_MODE_DMA: u16 = 0;
const VP_VOLL: u16 = 0x00 << 8;
const VP_VOLR: u16 = 0x01 << 8;
const VP_PITCH: u16 = 0x02 << 8;
const VP_ADSR1: u16 = 0x03 << 8;
const VP_ADSR2: u16 = 0x04 << 8;
const SW_KEYDOWN: u16 = 0x15 << 8;
const SW_KEYUP: u16 = 0x16 << 8;
const ADDR_IRQA: u16 = 0x1F << 8;
const VADDR_SSA: u16 = 0x20 << 8;
const VADDR_NAX: u16 = 0x22 << 8;
const CORE_IRQ_ENABLE: u16 = 0x4;

const FLAG_STEREO: u32 = 0x1;
const STATUS_CLOSED: i32 = 0;
const STATUS_OPEN: i32 = 1;
const STATUS_PLAYING: i32 = 2;

struct Inner {
    queue: SifRpcDataQueue,
    server: SifRpcServerData,
    rpc_buffer: [[u32; 32]; 2],
    debug_level: i32,
    // stream state
    stream_flags: u32,
    stream_sema: i32,
    stream_thid: i32,
    stream_fd: i32,
    stream_bufid: u32,
    stream_cur: i32,
    stream_status: i32,
    stream_buf: *mut u8,
    stream_chans: u32,
    stream_buflen: u32,
    stream_bufspu: [u32; 2],
    stream_voice: [u32; 2],
}

static mut DATA: Inner = Inner {
    queue: SifRpcDataQueue::new(),
    server: SifRpcServerData::new(),
    rpc_buffer: [[0; 32]; 2],
    debug_level: OUT_WARNING,
    stream_flags: 0,
    stream_sema: -1,
    stream_thid: -1,
    stream_fd: 0,
    stream_bufid: 0,
    stream_cur: 0,
    stream_status: 0,
    stream_buf: core::ptr::null_mut(),
    stream_chans: 0,
    stream_buflen: 0,
    stream_bufspu: [0; 2],
    stream_voice: [0; 2],
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// Log guard (`dprintf(level, ...)`): prints when
/// `level <= debug_level`.
#[inline(never)]
fn log_enabled(level: i32) -> bool {
    unsafe { level <= (*data()).debug_level }
}

// ---- ADPCM streaming ----

#[inline(never)]
unsafe fn set_loop_flags(id: u32, buf: *mut u8, len: i32) {
    let mut i = 0i32;
    while i < len {
        let off = if id == 0 && i == 0 {
            6
        } else if id == 1 && i + 16 >= len {
            3
        } else {
            2
        };
        *buf.add(i as usize + 1) = off;
        i += 16;
    }
}

#[inline(never)]
unsafe fn fillbuf(id: u32, chan: u32) -> i32 {
    let d = data();
    let id = id & 1;
    let buf = (*d).stream_buf;
    let size = io_read((*d).stream_fd, buf as *mut c_void, (*d).stream_buflen);
    if size < 0 {
        if log_enabled(OUT_ERROR) {
            Kprintf(
                b"ps2snd(fillbuf): Channel%d: error: %d\n\0".as_ptr(),
                chan as i32,
                size,
            );
        }
        return -1;
    }
    if size == 0 {
        return 0;
    }
    if (*d).stream_chans > 1 && (size as u32) < (*d).stream_buflen {
        if log_enabled(OUT_ERROR) {
            Kprintf(
                b"ps2snd(fillbuf): Channel%d: failed to read entire chunk (read %d bytes)\n\0"
                    .as_ptr(),
                chan as i32,
                size,
            );
        }
        return -1;
    }
    set_loop_flags(id, buf, size);
    sceSdVoiceTrans(
        0,
        SD_TRANS_WRITE | SD_TRANS_MODE_DMA,
        buf,
        ((*d).stream_bufspu.as_ptr().add(chan as usize) as usize
            + (id as usize) * ((*d).stream_buflen as usize)) as *mut u32,
        size as u32,
    );
    sceSdVoiceTransStatus(0, 1);
    size
}

extern "C" fn stream_thread(_a: *mut c_void) {
    unsafe {
        let d = data();
        loop {
            WaitSema((*d).stream_sema);
            (*d).stream_bufid = 1 - (*d).stream_bufid;
            (*d).stream_cur += ((*d).stream_buflen / 16) as i32;
            let safe = 1 - (*d).stream_bufid;
            let mut i = 0u32;
            let mut done = false;
            while i < (*d).stream_chans {
                let r = fillbuf(safe, i);
                if (r as u32) < (*d).stream_buflen {
                    done = true;
                    break;
                }
                i += 1;
            }
            if done {
                snd_stream_close();
                return;
            }
            sceSdSetAddr(
                ADDR_IRQA,
                (*d).stream_bufspu[0] + safe * (*d).stream_buflen,
            );
            sceSdSetCoreAttr(CORE_IRQ_ENABLE, 1);
        }
    }
}

extern "C" fn stream_handler(_core: i32, _data: *mut c_void) -> i32 {
    unsafe { iSignalSema((*data()).stream_sema) };
    0
}

#[inline(never)]
pub extern "C" fn snd_stream_open(
    file: *const u8,
    voices: u32,
    flags: u32,
    bufaddr: u32,
    bufsize: u32,
) -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status != 0 {
            if log_enabled(OUT_WARNING) {
                Kprintf(b"ps2snd(sndStreamOpen): There's a stream already open\n\0".as_ptr());
            }
            return -1;
        }
        *(*d).stream_voice.as_mut_ptr() = voices & 0xFFFF;
        *(*d).stream_voice.as_mut_ptr().add(1) = (voices >> 16) & 0xFFFF;
        let v0 = *(*d).stream_voice.as_ptr();
        let v1 = *(*d).stream_voice.as_ptr().add(1);
        if v0 & 1 != v1 & 1 {
            if log_enabled(OUT_ERROR) {
                Kprintf(b"ps2snd(sndStreamOpen): Stream voices arn't on the same core!!!!\n\0".as_ptr());
            }
            return -1;
        }
        if (*d).stream_sema < 0 {
            let s = IopSema {
                attr: 0,
                option: 0,
                initial: 0,
                max: 1,
            };
            (*d).stream_sema = CreateSema(&s as *const IopSema as *const c_void);
            if (*d).stream_sema < 0 && log_enabled(OUT_ERROR) {
                Kprintf(b"ps2snd(sndStreamOpen): Failed to get a semaphore\n\0".as_ptr());
            }
        }
        (*d).stream_buflen = bufsize * 16;
        (*d).stream_flags = flags & 0xFFFF;
        (*d).stream_buf = AllocSysMemory(0, (*d).stream_buflen as i32, core::ptr::null_mut()) as *mut u8;
        if (*d).stream_buf.is_null() {
            if log_enabled(OUT_ERROR) {
                Kprintf(
                    b"ps2snd(sndStreamOpen): malloc failed (%u bytes)\n\0".as_ptr(),
                    (*d).stream_buflen,
                );
            }
            return -2;
        }
        (*d).stream_fd = io_open(file, 1); // O_RDONLY
        if (*d).stream_fd < 0 {
            if log_enabled(OUT_ERROR) {
                Kprintf(
                    b"ps2snd(sndStreamOpen): open failed (%d)\n\0".as_ptr(),
                    (*d).stream_fd,
                );
            }
            FreeSysMemory((*d).stream_buf as *mut c_void);
            return -3;
        }
        *(*d).stream_bufspu.as_mut_ptr() = bufaddr;
        *(*d).stream_bufspu.as_mut_ptr().add(1) = bufaddr + (*d).stream_buflen * 2;
        let mut header = [0u32; 3];
        let size = io_read(
            (*d).stream_fd,
            header.as_mut_ptr() as *mut c_void,
            12,
        );
        if size < 0 {
            // Upstream leaks buffer + fd on this path.
            return -1;
        }
        let pitch = header[2] as i32;
        (*d).stream_chans = (header[1] >> 8) & 0xFF;
        if (*d).stream_chans == 2 {
            sceSdSetParam((v0 as u16) | VP_VOLL, 0x1fff);
            sceSdSetParam((v0 as u16) | VP_VOLR, 0);
            sceSdSetParam((v1 as u16) | VP_VOLL, 0);
            sceSdSetParam((v1 as u16) | VP_VOLR, 0x1fff);
        } else {
            sceSdSetParam((v0 as u16) | VP_VOLL, 0x1fff);
            sceSdSetParam((v0 as u16) | VP_VOLR, 0x1fff);
        }
        let mut i = 0u32;
        while i < (*d).stream_chans {
            let voice = *(*d).stream_voice.as_ptr().add(i as usize) as u16;
            sceSdSetParam(voice | VP_PITCH, pitch as u16);
            // SD_SET_ADSR1(EXPi, 0, 0xf, 0xf)
            sceSdSetParam(voice | VP_ADSR1, ((1u16 << 15) | (0xfu16 << 4) | 0xf) as u16);
            // SD_SET_ADSR2(SR_EXPd, 127, RR_EXPd, 0)
            sceSdSetParam(
                voice | VP_ADSR2,
                (((6u16) << 13) | ((127u16) << 6) | (1u16 << 5)) as u16,
            );
            i += 1;
        }
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: stream_thread as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        (*d).stream_thid = CreateThread(&param as *const IopThread as *mut c_void);
        if (*d).stream_thid < 0 {
            snd_stream_close();
            return -1;
        }
        StartThread((*d).stream_thid, core::ptr::null_mut());
        sceSdSetCoreAttr(CORE_IRQ_ENABLE, 0);
        let handler: SdSpu2IntrHandler = stream_handler;
        sceSdSetSpu2IntrHandler(Some(handler), 1 as *mut c_void);
        (*d).stream_status = STATUS_OPEN;
        (*d).stream_cur = 0;
        if snd_stream_set_position(0) < 0 {
            snd_stream_close();
            return -1;
        }
        0
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_close() -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status == STATUS_PLAYING {
            snd_stream_pause();
        }
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        if (*d).stream_thid >= 0 {
            DeleteThread((*d).stream_thid);
        }
        io_close((*d).stream_fd);
        FreeSysMemory((*d).stream_buf as *mut c_void);
        sceSdSetSpu2IntrHandler(None, core::ptr::null_mut());
        (*d).stream_status = STATUS_CLOSED;
        0
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_play() -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        if (*d).stream_status == STATUS_PLAYING {
            return 0;
        }
        let v0 = *(*d).stream_voice.as_ptr();
        let v1 = *(*d).stream_voice.as_ptr().add(1);
        if (*d).stream_chans > 1 {
            sceSdSetSwitch(
                (v0 as u16 & 1) | SW_KEYDOWN,
                (1u32 << (v0 >> 1)) | (1u32 << (v1 >> 1)),
            );
        } else {
            sceSdSetSwitch((v0 as u16 & 1) | SW_KEYDOWN, 1u32 << (v0 >> 1));
        }
        sceSdSetCoreAttr(CORE_IRQ_ENABLE, 1);
        (*d).stream_status = STATUS_PLAYING;
        1
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_pause() -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        if (*d).stream_status == STATUS_OPEN {
            return 0;
        }
        let v0 = *(*d).stream_voice.as_ptr();
        let v1 = *(*d).stream_voice.as_ptr().add(1);
        if (*d).stream_chans > 1 {
            sceSdSetSwitch(
                (v0 as u16 & 1) | SW_KEYUP,
                (1u32 << (v0 >> 1)) | (1u32 << (v1 >> 1)),
            );
        } else {
            sceSdSetSwitch((v0 as u16 & 1) | SW_KEYUP, 1u32 << (v0 >> 1));
        }
        sceSdSetCoreAttr(CORE_IRQ_ENABLE, 0);
        (*d).stream_status = STATUS_OPEN;
        1
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_set_position(block_in: i32) -> i32 {
    unsafe {
        let d = data();
        let mut r = 0;
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        if (*d).stream_status == STATUS_PLAYING {
            r = snd_stream_pause();
        }
        if block_in < 0 {
            return -2;
        }
        let chunk = (((*d).stream_buflen / 16) * (*d).stream_chans) as i32;
        // Safety deviation: upstream divides by chunk == 0.
        if chunk == 0 {
            return -2;
        }
        let block = (block_in / chunk) * chunk;
        (*d).stream_cur = block;
        io_lseek((*d).stream_fd, block * 16 * (*d).stream_chans as i32, 0);
        (*d).stream_bufid = 0;
        sceSdSetAddr(ADDR_IRQA, (*d).stream_bufspu[0] + (*d).stream_buflen);
        let mut i = 0u32;
        while i < 2 {
            let mut c = 0u32;
            while c < (*d).stream_chans {
                if fillbuf(i, c) <= 0 {
                    snd_stream_close();
                    return -1;
                }
                c += 1;
            }
            i += 1;
        }
        let mut c = 0u32;
        while c < (*d).stream_chans {
            let voice = *(*d).stream_voice.as_ptr().add(c as usize) as u16;
            sceSdSetAddr(
                voice | VADDR_SSA,
                *(*d).stream_bufspu.as_ptr().add(c as usize),
            );
            c += 1;
        }
        if r != 0 {
            snd_stream_play();
        }
        block
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_get_position() -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        if (*d).stream_status == STATUS_OPEN {
            return (*d).stream_cur;
        }
        let v0 = *(*d).stream_voice.as_ptr() as u16;
        let mut i = sceSdGetAddr(v0 | VADDR_NAX) as i32;
        i -= ((*d).stream_bufspu[0] + (*d).stream_buflen * (*d).stream_bufid) as i32;
        i /= 16;
        (*d).stream_cur + i
    }
}

#[inline(never)]
pub extern "C" fn snd_stream_set_volume(left: i32, right: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).stream_status == STATUS_CLOSED {
            return -1;
        }
        let v0 = *(*d).stream_voice.as_ptr() as u16;
        let v1 = *(*d).stream_voice.as_ptr().add(1) as u16;
        if (*d).stream_chans > 1 {
            sceSdSetParam(v0 | VP_VOLL, left as u16);
            sceSdSetParam(v0 | VP_VOLR, 0);
            sceSdSetParam(v1 | VP_VOLL, 0);
            sceSdSetParam(v1 | VP_VOLR, right as u16);
        } else {
            sceSdSetParam(v0 | VP_VOLL, left as u16);
            sceSdSetParam(v0 | VP_VOLR, right as u16);
        }
        0
    }
}

// ---- RPC server ----

#[inline(never)]
fn rpc_server(func: i32, data_: *mut c_void) -> *mut c_void {
    unsafe {
        let d = data();
        let du = data_ as *const u32;
        let ru = (*d).rpc_buffer[1].as_mut_ptr();
        let rs = ru as *mut i32;
        let w = |i: usize| *du.add(i);
        match func {
            4 => *rs = sceSdInit(w(0) as i32),
            5 => {
                sceSdSetParam(w(0) as u16, w(1) as u16);
            }
            6 => *ru = sceSdGetParam(w(0) as u16) as u32,
            7 => {
                sceSdSetSwitch(w(0) as u16, w(1));
            }
            8 => *ru = sceSdGetSwitch(w(0) as u16),
            9 => {
                sceSdSetAddr(w(0) as u16, w(1));
            }
            10 => *ru = sceSdGetAddr(w(0) as u16),
            11 => {
                sceSdSetCoreAttr(w(0) as u16, w(1) as u16);
            }
            12 => *ru = sceSdGetCoreAttr(w(0) as u16) as u32,
            13 => {
                *ru = sceSdNote2Pitch(
                    w(0) as u16,
                    w(1) as u16,
                    w(2) as u16,
                    w(3) as i16,
                ) as u32
            }
            14 => {
                *ru = sceSdPitch2Note(w(0) as u16, w(1) as u16, w(2) as u16) as u32
            }
            15 => {
                *rs = sceSdProcBatch(
                    du.add(1) as *const SdBatch,
                    ru.add(1),
                    w(0),
                )
            }
            16 => {
                *rs = sceSdProcBatchEx(
                    du.add(2) as *const SdBatch,
                    ru.add(1),
                    w(0),
                    w(1),
                )
            }
            17 => {
                *rs = sceSdVoiceTrans(
                    w(0) as i32 as i16,
                    w(1) as u16,
                    w(2) as *mut u8,
                    w(3) as *mut u32,
                    w(4),
                )
            }
            18 => {
                *rs = sceSdBlockTrans(
                    w(0) as i32 as i16,
                    w(1) as u16,
                    w(2) as *mut u8,
                    w(3),
                    w(4) as *mut u8,
                )
            }
            19 => *ru = sceSdVoiceTransStatus(w(0) as i32 as i16, w(1) as i32 as i16),
            20 => *ru = sceSdBlockTransStatus(w(0) as i32 as i16, w(1) as i32 as i16),
            23 => {
                *rs = sceSdSetEffectAttr(w(0) as i32, du.add(1) as *const SdEffectAttr)
            }
            24 => {
                sceSdGetEffectAttr(w(0) as i32, ru as *mut SdEffectAttr);
            }
            25 => {
                *rs = sceSdClearEffectWorkArea(w(0) as i32, w(1) as i32, w(2) as i32)
            }
            64 => {
                *rs = snd_stream_open(
                    du.add(4) as *const u8,
                    w(0),
                    w(1),
                    w(2),
                    w(3),
                )
            }
            65 => *rs = snd_stream_close(),
            66 => *rs = snd_stream_play(),
            67 => *rs = snd_stream_pause(),
            68 => *rs = snd_stream_set_position(w(0) as i32),
            69 => *rs = snd_stream_get_position(),
            70 => *rs = snd_stream_set_volume(w(0) as i32, w(1) as i32),
            99 => *ru = QueryMaxFreeMemSize(),
            _ => {
                if log_enabled(OUT_WARNING) {
                    Kprintf(
                        b"ps2snd(rpc_server): Unknown function id '%u'\n\0".as_ptr(),
                        func as u32,
                    );
                }
                return core::ptr::null_mut();
            }
        }
        (*d).rpc_buffer[1].as_mut_ptr() as *mut c_void
    }
}

extern "C" fn rpc_server_entry(func: i32, data_: *mut c_void, _size: i32) -> *mut c_void {
    rpc_server(func, data_)
}

extern "C" fn rpc_thread(_d: *mut c_void) {
    unsafe {
        let d = data();
        Kprintf(
            b"ps2snd %d.%d\n\0".as_ptr(),
            0,
            1,
        );
        sceSifInitRpc(0);
        let q = core::ptr::addr_of_mut!((*d).queue);
        sceSifSetRpcQueue(q, GetThreadId());
        let handler: SifRpcFunc = rpc_server_entry;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*d).server),
            BINDID_PS2SND,
            handler,
            (*d).rpc_buffer[0].as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            q,
        );
        sceSifRpcLoop(q);
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let d = data();
        FlushDcache();
        CpuEnableIntr();
        if argc >= 1 {
            // Safety deviation: upstream dereferences
            // argv[1] unconditionally here.
            let arg1 = *(argv as *const *const u8).add(1);
            if !arg1.is_null() {
                let c = *arg1;
                match c {
                    b'e' => (*d).debug_level = OUT_ERROR,
                    b'w' => (*d).debug_level = OUT_WARNING,
                    b'i' => (*d).debug_level = OUT_INFO,
                    b'd' => (*d).debug_level = OUT_DEBUG,
                    _ => {}
                }
                Kprintf(
                    b"debug_level = %d (%c)\n\0".as_ptr(),
                    (*d).debug_level,
                    c as i32,
                );
            }
        }
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: rpc_thread as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        let threadid = CreateThread(&param as *const IopThread as *mut c_void);
        if threadid < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(threadid, core::ptr::null_mut());
        MODULE_RESIDENT_END
    }
}
