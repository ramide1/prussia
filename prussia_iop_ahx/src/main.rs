//! `AHXplayer` IOP module (ps2sdk `iop/sound/ahx` port,
//! v1.1): AHX chiptune player. `AHX.c` (player engine +
//! mixer) and `ahx_irx.c` (RPC server `AHX_IRX` =
//! 0xC001D0E, play thread, SPU2 streaming via libsd) are
//! ported here; upstream's bundled freesd copy (`spu2.c`)
//! is replaced by the system `libsd` imports (same sceSd*
//! API/semantics — see crate docs in the audit). `wmemcpy`
//! (`hw.S`) becomes a word-copy loop.
//!
//! Deviations: allocations use `AllocSysMemory` exactly
//! like upstream's `malloc` macro; the song-name offset
//! and substring searches are bounds-guarded where
//! upstream dereferences unchecked; `COMPACT_CODE` is
//! defined upstream, so no diagnostic prints exist.
//! Audible playback is HW evidence (PCSX2 has no SPU2
//! audio path for this module; load-level only there).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o ahx.irx target/iop/release/prussia_iop_ahx`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    self as imp, AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, FreeSysMemory, GetThreadId,
    QueryTotalFreeMemSize, StartThread,
};
use prussia_iop_kernel::sema::Sema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSdBlockTrans, sceSdBlockTransStatus, sceSdInit, sceSdSetParam, sceSdSetTransCallback,
    SdIntrCallback,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("AHXplayer", 1, 1);

// --- constants ---

const FIXEDPOINT: u32 = 16;
const FREQUENCY: i32 = 48000;
const MIX_LEN: i32 = 2;
const HZ: i32 = 50;
const BLOCK_LEN: i32 = 3840;
const AHX_IRX: i32 = 0x0C00_1D0E;
const CMD_INIT: u32 = 0x01;
const CMD_PLAY: u32 = 0x02;
const CMD_PAUSE: u32 = 0x03;
const CMD_QUIT: u32 = 0x04;
const CMD_LOADSONG: u32 = 0x05;
const CMD_SETVOLUME: u32 = 0x06;
const CMD_SETBOOST: u32 = 0x07;
const CMD_OVERSAMPLE: u32 = 0x08;
const CMD_SUBSONG: u32 = 0x09;
const SD_CORE_1: u16 = 1;
const SD_PARAM_MVOLL: u16 = (0x09 << 8) | 0x80;
const SD_PARAM_MVOLR: u16 = (0x0A << 8) | 0x80;
const SD_PARAM_BVOLL: u16 = (0x0F << 8) | 0x80;
const SD_PARAM_BVOLR: u16 = (0x10 << 8) | 0x80;
const SD_TRANS_LOOP: u16 = 0x10;
const SD_TRANS_STOP: u16 = 2;

// --- data structures (ahx.h) ---

/// `struct AHXPListEntry`.
#[repr(C)]
#[derive(Clone, Copy)]
struct PListEntry {
    note: i32,
    fixed: i32,
    waveform: i32,
    fx: [i32; 2],
    fx_param: [i32; 2],
}

/// `struct AHXPList`.
#[repr(C)]
struct PList {
    speed: i32,
    length: i32,
    entries: *mut PListEntry,
}

/// `struct AHXEnvelope`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Envelope {
    a_frames: i32,
    a_volume: i32,
    d_frames: i32,
    d_volume: i32,
    s_frames: i32,
    r_frames: i32,
    r_volume: i32,
}

/// `struct AHXInstrument`.
#[repr(C)]
struct Instrument {
    name: *mut u8,
    volume: i32,
    wave_length: i32,
    envelope: Envelope,
    filter_lower_limit: i32,
    filter_upper_limit: i32,
    filter_speed: i32,
    square_lower_limit: i32,
    square_upper_limit: i32,
    square_speed: i32,
    vibrato_delay: i32,
    vibrato_depth: i32,
    vibrato_speed: i32,
    hard_cut_release: i32,
    hard_cut_release_frames: i32,
    plist: PList,
}

/// `struct AHXPosition`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Position {
    track: [i32; 4],
    transpose: [i32; 4],
}

/// `struct AHXStep`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Step {
    note: i32,
    instrument: i32,
    fx: i32,
    fx_param: i32,
}

/// `struct AHXVoice` (field order per ahx.h).
#[repr(C)]
struct Voice {
    voice_volume: i32,
    voice_period: i32,
    voice_buffer: [i8; 0x281],
    track: i32,
    transpose: i32,
    next_track: i32,
    next_transpose: i32,
    adsr_volume: i32,
    adsr: Envelope,
    instrument: *mut Instrument,
    instr_period: i32,
    track_period: i32,
    vibrato_period: i32,
    note_max_volume: i32,
    perf_sub_volume: i32,
    track_master_volume: i32,
    new_waveform: i32,
    waveform: i32,
    plant_square: i32,
    plant_period: i32,
    ignore_square: i32,
    track_on: i32,
    fixed_note: i32,
    volume_slide_up: i32,
    volume_slide_down: i32,
    hard_cut: i32,
    hard_cut_release: i32,
    hard_cut_release_f: i32,
    period_slide_speed: i32,
    period_slide_period: i32,
    period_slide_limit: i32,
    period_slide_on: i32,
    period_slide_with_limit: i32,
    period_perf_slide_speed: i32,
    period_perf_slide_period: i32,
    period_perf_slide_on: i32,
    vibrato_delay: i32,
    vibrato_current: i32,
    vibrato_depth: i32,
    vibrato_speed: i32,
    square_on: i32,
    square_init: i32,
    square_wait: i32,
    square_lower_limit: i32,
    square_upper_limit: i32,
    square_pos: i32,
    square_sign: i32,
    square_sliding_in: i32,
    square_reverse: i32,
    filter_on: i32,
    filter_init: i32,
    filter_wait: i32,
    filter_lower_limit: i32,
    filter_upper_limit: i32,
    filter_pos: i32,
    filter_sign: i32,
    filter_speed: i32,
    filter_sliding_in: i32,
    ignore_filter: i32,
    perf_current: i32,
    perf_speed: i32,
    perf_wait: i32,
    wave_length: i32,
    perf_list: *mut PList,
    note_delay_wait: i32,
    note_delay_on: i32,
    note_cut_wait: i32,
    note_cut_on: i32,
    audio_source: *mut i8,
    audio_period: i32,
    audio_volume: i32,
    square_temp_buffer: [i8; 0x80],
}

impl Voice {
    const fn new() -> Self {
        Self {
            voice_volume: 0,
            voice_period: 0,
            voice_buffer: [0; 0x281],
            track: 0,
            transpose: 0,
            next_track: 0,
            next_transpose: 0,
            adsr_volume: 0,
            adsr: Envelope {
                a_frames: 0,
                a_volume: 0,
                d_frames: 0,
                d_volume: 0,
                s_frames: 0,
                r_frames: 0,
                r_volume: 0,
            },
            instrument: core::ptr::null_mut(),
            instr_period: 0,
            track_period: 0,
            vibrato_period: 0,
            note_max_volume: 0,
            perf_sub_volume: 0,
            track_master_volume: 0,
            new_waveform: 0,
            waveform: 0,
            plant_square: 0,
            plant_period: 0,
            ignore_square: 0,
            track_on: 0,
            fixed_note: 0,
            volume_slide_up: 0,
            volume_slide_down: 0,
            hard_cut: 0,
            hard_cut_release: 0,
            hard_cut_release_f: 0,
            period_slide_speed: 0,
            period_slide_period: 0,
            period_slide_limit: 0,
            period_slide_on: 0,
            period_slide_with_limit: 0,
            period_perf_slide_speed: 0,
            period_perf_slide_period: 0,
            period_perf_slide_on: 0,
            vibrato_delay: 0,
            vibrato_current: 0,
            vibrato_depth: 0,
            vibrato_speed: 0,
            square_on: 0,
            square_init: 0,
            square_wait: 0,
            square_lower_limit: 0,
            square_upper_limit: 0,
            square_pos: 0,
            square_sign: 0,
            square_sliding_in: 0,
            square_reverse: 0,
            filter_on: 0,
            filter_init: 0,
            filter_wait: 0,
            filter_lower_limit: 0,
            filter_upper_limit: 0,
            filter_pos: 0,
            filter_sign: 0,
            filter_speed: 0,
            filter_sliding_in: 0,
            ignore_filter: 0,
            perf_current: 0,
            perf_speed: 0,
            perf_wait: 0,
            wave_length: 0,
            perf_list: core::ptr::null_mut(),
            note_delay_wait: 0,
            note_delay_on: 0,
            note_cut_wait: 0,
            note_cut_on: 0,
            audio_source: core::ptr::null_mut(),
            audio_period: 0,
            audio_volume: 0,
            square_temp_buffer: [0; 0x80],
        }
    }
}

/// `struct AHXWaves` (waveform tables, allocated at init).
#[repr(C)]
struct Waves {
    low_passes: [i8; 0x31588],
    triangle04: [i8; 0x04],
    triangle08: [i8; 0x08],
    triangle10: [i8; 0x10],
    triangle20: [i8; 0x20],
    triangle40: [i8; 0x40],
    triangle80: [i8; 0x80],
    sawtooth04: [i8; 0x04],
    sawtooth08: [i8; 0x08],
    sawtooth10: [i8; 0x10],
    sawtooth20: [i8; 0x20],
    sawtooth40: [i8; 0x40],
    sawtooth80: [i8; 0x80],
    squares: [i8; 0x1000],
    white_noise_big: [i8; 0x780],
    high_passes: [i8; 0x31588],
}

/// Player + output globals (`AHX.c` file scope).
struct PlayerState {
    voices: [Voice; 4],
    // struct AHXSong
    song_name: *mut u8,
    song_restart: i32,
    song_position_nr: i32,
    song_track_length: i32,
    song_track_nr: i32,
    song_instrument_nr: i32,
    song_subsong_nr: i32,
    song_revision: i32,
    song_speed_multiplier: i32,
    subsongs: *mut i32,
    positions: *mut Position,
    tracks: *mut *mut Step,
    instruments: *mut Instrument,
    waves: *mut Waves,
    mixing_buffer: *mut i32,
    waveform_tab: [*mut i8; 4],
    pos: [i32; 4],
    step_wait_frames: i32,
    get_new_position: i32,
    song_end_reached: i32,
    timing_value: i32,
    pattern_break: i32,
    main_volume: i32,
    playing_flag: i32,
    tempo: i32,
    pos_nr: i32,
    pos_jump: i32,
    note_nr: i32,
    pos_jump_note: i32,
    wn_random: i32,
    playing_time: i32,
    oversampling: i32,
    boost: i32,
    paused: i32,
}

static mut PLAYER: PlayerState = PlayerState {
    voices: [Voice::new(), Voice::new(), Voice::new(), Voice::new()],
    song_name: core::ptr::null_mut(),
    song_restart: 0,
    song_position_nr: 0,
    song_track_length: 0,
    song_track_nr: 0,
    song_instrument_nr: 0,
    song_subsong_nr: 0,
    song_revision: 0,
    song_speed_multiplier: 0,
    subsongs: core::ptr::null_mut(),
    positions: core::ptr::null_mut(),
    tracks: core::ptr::null_mut(),
    instruments: core::ptr::null_mut(),
    waves: core::ptr::null_mut(),
    mixing_buffer: core::ptr::null_mut(),
    waveform_tab: [core::ptr::null_mut(); 4],
    pos: [0; 4],
    step_wait_frames: 0,
    get_new_position: 0,
    song_end_reached: 0,
    timing_value: 0,
    pattern_break: 0,
    main_volume: 0,
    playing_flag: 0,
    tempo: 0,
    pos_nr: 0,
    pos_jump: 0,
    note_nr: 0,
    pos_jump_note: 0,
    wn_random: 0,
    playing_time: 0,
    oversampling: 0,
    boost: 0,
    paused: 0,
};

static mut VOLUME_TABLE: [[i32; 256]; 65] = [[0; 256]; 65];

#[inline(never)]
fn player() -> *mut PlayerState {
    core::hint::black_box(core::ptr::addr_of_mut!(PLAYER))
}

#[inline(never)]
fn volume_table() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(VOLUME_TABLE) as *mut i32)
}

const VIBRATO_TABLE: [i32; 64] = [
    0, 24, 49, 74, 97, 120, 141, 161, 180, 197, 212, 224, 235, 244, 250, 253, 255, 253, 250, 244,
    235, 224, 212, 197, 180, 161, 141, 120, 97, 74, 49, 24, 0, -24, -49, -74, -97, -120, -141,
    -161, -180, -197, -212, -224, -235, -244, -250, -253, -255, -253, -250, -244, -235, -224,
    -212, -197, -180, -161, -141, -120, -97, -74, -49, -24,
];

const PERIOD_TABLE: [i32; 61] = [
    0x0000, 0x0D60, 0x0CA0, 0x0BE8, 0x0B40, 0x0A98, 0x0A00, 0x0970, 0x08E8, 0x0868, 0x07F0, 0x0780,
    0x0714, 0x06B0, 0x0650, 0x05F4, 0x05A0, 0x054C, 0x0500, 0x04B8, 0x0474, 0x0434, 0x03F8, 0x03C0,
    0x038A, 0x0358, 0x0328, 0x02FA, 0x02D0, 0x02A6, 0x0280, 0x025C, 0x023A, 0x021A, 0x01FC, 0x01E0,
    0x01C5, 0x01AC, 0x0194, 0x017D, 0x0168, 0x0153, 0x0140, 0x012E, 0x011D, 0x010D, 0x00FE, 0x00F0,
    0x00E2, 0x00D6, 0x00CA, 0x00BE, 0x00B4, 0x00AA, 0x00A0, 0x0097, 0x008F, 0x0087, 0x007F, 0x0078,
    0x0071,
];

const OFFSETS: [i32; 6] = [0x00, 0x04, 0x04 + 0x08, 0x04 + 0x08 + 0x10, 0x04 + 0x08 + 0x10 + 0x20, 0x04 + 0x08 + 0x10 + 0x20 + 0x40];

#[inline(never)]
fn sys_alloc(size: usize) -> *mut u8 {
    unsafe { AllocSysMemory(0, size as i32, core::ptr::null_mut()) as *mut u8 }
}

#[inline(never)]
fn sys_free(p: *mut u8) {
    if !p.is_null() {
        unsafe {
            FreeSysMemory(p as *mut c_void);
        }
    }
}

#[inline(never)]
fn c_strlen(s: *const u8) -> usize {
    let mut n = 0usize;
    unsafe {
        while *s.add(n) != 0 {
            n += 1;
        }
    }
    n
}

#[inline(never)]
fn c_strcpy(dst: *mut u8, src: *const u8) {
    unsafe {
        let mut i = 0usize;
        loop {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
    }
}

// --- waveform generation (AHX.c) ---

#[inline(never)]
fn generate_triangle(buffer: *mut i8, len: i32) {
    unsafe {
        let d2 = len;
        let d5 = d2 >> 2;
        let d1 = 128 / d5;
        let d4 = -(d2 >> 1);
        let mut edi = buffer;
        let mut eax: i32 = 0;
        let mut ecx = 0;
        while ecx < d5 {
            *edi = eax as i8;
            edi = edi.add(1);
            eax += d1;
            ecx += 1;
        }
        *edi = 0x7f;
        edi = edi.add(1);
        if d5 != 1 {
            eax = 128;
            ecx = 0;
            while ecx < d5 - 1 {
                eax -= d1;
                *edi = eax as i8;
                edi = edi.add(1);
                ecx += 1;
            }
        }
        let mut esi = edi.offset(d4 as isize);
        ecx = 0;
        while ecx < d5 * 2 {
            *edi = *esi;
            esi = esi.add(1);
            if *edi == 0x7f {
                *edi = -128i8;
            } else {
                *edi = -*edi;
            }
            edi = edi.add(1);
            ecx += 1;
        }
    }
}

#[inline(never)]
fn generate_square(buffer: *mut i8) {
    unsafe {
        let mut edi = buffer;
        let mut ebx = 1;
        while ebx <= 0x20 {
            let mut ecx = 0;
            while ecx < (0x40 - ebx) * 2 {
                *edi = -128i8;
                edi = edi.add(1);
                ecx += 1;
            }
            ecx = 0;
            while ecx < ebx * 2 {
                *edi = 0x7f;
                edi = edi.add(1);
                ecx += 1;
            }
            ebx += 1;
        }
    }
}

#[inline(never)]
fn generate_sawtooth(buffer: *mut i8, len: i32) {
    unsafe {
        let mut edi = buffer;
        let ebx = 256 / (len - 1);
        let mut eax: i32 = -128;
        let mut ecx = 0;
        while ecx < len {
            *edi = eax as i8;
            edi = edi.add(1);
            eax += ebx;
            ecx += 1;
        }
    }
}

#[inline(never)]
fn generate_white_noise(mut buffer: *mut i8, len_in: i32) {
    unsafe {
        let mut seed: u32 = 0x4159_5321;
        let mut len = len_in;
        while len > 0 {
            len -= 1;
            if seed & 0x100 != 0 {
                *buffer = (seed & 0xff) as u8 as i8;
            } else if seed & 0xffff == 0 {
                *buffer = -128i8;
            } else {
                *buffer = 0x7f;
            }
            buffer = buffer.add(1);
            let mut tmp = seed;
            seed >>= 5;
            tmp <<= 31 - 5;
            seed |= tmp;
            seed ^= 0x9a;
            let tmp2 = seed;
            seed <<= 2;
            tmp >>= 31 - 2;
            seed |= tmp;
            seed = seed.wrapping_add(tmp2);
            tmp = seed ^ tmp2;
            seed >>= 3;
            tmp <<= 31 - 3;
            seed |= tmp;
        }
    }
}

#[inline(never)]
fn clipint(x: *mut i32) {
    unsafe {
        let hi = (127u32 << FIXEDPOINT) as i32;
        let lo = (((-128i32) as u32) << FIXEDPOINT) as i32;
        if *x > hi {
            *x = hi;
            return;
        }
        if *x < lo {
            *x = lo;
        }
    }
}

#[inline(never)]
fn generate_filter_waveforms(buffer: *mut i8, low_in: *mut i8, high_in: *mut i8) {
    const LENGTH_TABLE: [i32; 45] = [
        3, 7, 0xf, 0x1f, 0x3f, 0x7f, 3, 7, 0xf, 0x1f, 0x3f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, (0x280 * 3) - 1,
    ];
    unsafe {
        let mut low = low_in;
        let mut high = high_in;
        let mut temp = 0;
        let mut freq = 8;
        while temp < 31 {
            let mut a0 = buffer;
            let v125 = (1 << FIXEDPOINT) + ((1 << FIXEDPOINT) / 4);
            let freint = (freq * v125) / 100;
            let mut waves = 0;
            while waves < 45 {
                let mut midint: i32 = 0;
                let mut lowint: i32 = 0;
                let lt = LENGTH_TABLE[waves as usize];
                let mut i = 0;
                while i <= lt {
                    let mut highint = ((*a0.add(i as usize) as i32) << FIXEDPOINT) - midint - lowint;
                    clipint(&mut highint);
                    midint += (highint * (freint >> (FIXEDPOINT / 2))) >> (FIXEDPOINT / 2);
                    clipint(&mut midint);
                    lowint += (midint * (freint >> (FIXEDPOINT / 2))) >> (FIXEDPOINT / 2);
                    clipint(&mut lowint);
                    i += 1;
                }
                i = 0;
                while i <= lt {
                    let mut highint = ((*a0.add(i as usize) as i32) << FIXEDPOINT) - midint - lowint;
                    clipint(&mut highint);
                    midint += (highint * (freint >> (FIXEDPOINT / 2))) >> (FIXEDPOINT / 2);
                    clipint(&mut midint);
                    lowint += (midint * (freint >> (FIXEDPOINT / 2))) >> (FIXEDPOINT / 2);
                    clipint(&mut lowint);
                    *low = (lowint >> FIXEDPOINT) as i8;
                    low = low.add(1);
                    *high = (highint >> FIXEDPOINT) as i8;
                    high = high.add(1);
                    i += 1;
                }
                a0 = a0.add((lt + 1) as usize);
                waves += 1;
            }
            temp += 1;
            freq += 3;
        }
    }
}

#[inline(never)]
fn output_set_boost(value: i32) -> i32 {
    unsafe {
        let vt = volume_table();
        let mut i: i32 = 0;
        while i < 65 {
            let mut j: i32 = -128;
            while j < 128 {
                *vt.add((i * 256 + (j + 128)) as usize) = (i * j * value) / 64;
                j += 1;
            }
            i += 1;
        }
        (*player()).boost = value - 1;
    }
    1
}

#[inline(never)]
fn voice_init(v: *mut Voice) {
    unsafe {
        core::ptr::write_bytes(v as *mut u8, 0, core::mem::size_of::<Voice>());
        (*v).track_on = 1;
        (*v).track_master_volume = 0x40;
    }
}

#[inline(never)]
fn voice_calc_adsr(v: *mut Voice) {
    unsafe {
        let inst = (*v).instrument;
        (*v).adsr.a_frames = (*inst).envelope.a_frames;
        (*v).adsr.a_volume = ((*inst).envelope.a_volume * 256).wrapping_div((*v).adsr.a_frames);
        (*v).adsr.d_frames = (*inst).envelope.d_frames;
        (*v).adsr.d_volume = (((*inst).envelope.d_volume - (*inst).envelope.a_volume) * 256).wrapping_div((*v).adsr.d_frames);
        (*v).adsr.s_frames = (*inst).envelope.s_frames;
        (*v).adsr.r_frames = (*inst).envelope.r_frames;
        (*v).adsr.r_volume = (((*inst).envelope.r_volume - (*inst).envelope.d_volume) * 256).wrapping_div((*v).adsr.r_frames);
    }
}

#[inline(never)]
fn player_init() {
    unsafe {
        let p = player();
        (*p).waves = sys_alloc(core::mem::size_of::<Waves>()) as *mut Waves;
        let w = (*p).waves;
        if w.is_null() {
            return;
        }
        (*p).waveform_tab[0] = (*w).triangle04.as_mut_ptr();
        (*p).waveform_tab[1] = (*w).sawtooth04.as_mut_ptr();
        (*p).waveform_tab[3] = (*w).white_noise_big.as_mut_ptr();
        generate_sawtooth((*w).sawtooth04.as_mut_ptr(), 0x04);
        generate_sawtooth((*w).sawtooth08.as_mut_ptr(), 0x08);
        generate_sawtooth((*w).sawtooth10.as_mut_ptr(), 0x10);
        generate_sawtooth((*w).sawtooth20.as_mut_ptr(), 0x20);
        generate_sawtooth((*w).sawtooth40.as_mut_ptr(), 0x40);
        generate_sawtooth((*w).sawtooth80.as_mut_ptr(), 0x80);
        generate_triangle((*w).triangle04.as_mut_ptr(), 0x04);
        generate_triangle((*w).triangle08.as_mut_ptr(), 0x08);
        generate_triangle((*w).triangle10.as_mut_ptr(), 0x10);
        generate_triangle((*w).triangle20.as_mut_ptr(), 0x20);
        generate_triangle((*w).triangle40.as_mut_ptr(), 0x40);
        generate_triangle((*w).triangle80.as_mut_ptr(), 0x80);
        generate_square((*w).squares.as_mut_ptr());
        generate_white_noise((*w).white_noise_big.as_mut_ptr(), 0x280 * 3);
        generate_filter_waveforms(
            (*w).triangle04.as_mut_ptr(),
            (*w).low_passes.as_mut_ptr(),
            (*w).high_passes.as_mut_ptr(),
        );
        (*p).mixing_buffer = sys_alloc((MIX_LEN * FREQUENCY / HZ * 4) as usize) as *mut i32;
        let _ = output_set_boost((*p).boost + 1);
    }
}

#[inline(never)]
fn player_free_mem() {
    unsafe {
        let p = player();
        let mut i = 1;
        while i < (*p).song_instrument_nr + 1 {
            let inst = (*p).instruments.add(i as usize);
            sys_free((*inst).plist.entries as *mut u8);
            sys_free((*inst).name);
            i += 1;
        }
        sys_free((*p).instruments as *mut u8);
        let mut t = 0;
        while t < (*p).song_track_nr + 1 {
            sys_free((*(*p).tracks.add(t as usize)) as *mut u8);
            t += 1;
        }
        sys_free((*p).tracks as *mut u8);
        sys_free((*p).positions as *mut u8);
        sys_free((*p).subsongs as *mut u8);
        sys_free((*p).song_name);
    }
}

// --- song loading (AHXPlayer_LoadSongBuffer) ---

#[inline(never)]
fn player_load_song_buffer(buffer: *const u8, len: i32) -> i32 {
    unsafe {
        let p = player();
        player_free_mem();
        let song_length = len;
        if song_length < 14 || song_length == 65536 {
            return 0;
        }
        let sb = |off: usize| -> u8 { *buffer.add(off) };
        // Upstream quirk: && chain (fails only if all differ).
        if sb(0) != b'T' && sb(1) != b'H' && sb(2) != b'X' {
            return 0;
        }
        (*p).song_revision = sb(3) as i32;
        if (*p).song_revision > 1 {
            return 0;
        }
        let name_off = ((sb(4) as usize) << 8) | sb(5) as usize;
        if name_off >= song_length as usize {
            return 0;
        }
        let mut name_ptr = buffer.add(name_off);
        let mut name_len = 0usize;
        while *name_ptr.add(name_len) != 0 {
            name_len += 1;
            if name_off + name_len >= song_length as usize {
                return 0;
            }
        }
        (*p).song_name = sys_alloc(name_len + 1);
        if (*p).song_name.is_null() {
            return 0;
        }
        c_strcpy((*p).song_name, name_ptr);
        name_ptr = name_ptr.add(name_len + 1);
        (*p).song_speed_multiplier = (((sb(6) >> 5) & 3) + 1) as i32;
        (*p).song_position_nr = (((sb(6) & 0xf) as i32) << 8) | sb(7) as i32;
        (*p).song_restart = ((sb(8) as i32) << 8) | sb(9) as i32;
        (*p).song_track_length = sb(10) as i32;
        (*p).song_track_nr = sb(11) as i32;
        (*p).song_instrument_nr = sb(12) as i32;
        (*p).song_subsong_nr = sb(13) as i32;

        let mut sbptr = buffer.add(14);
        let over = |ptr: *const u8| -> bool { (ptr as usize) - (buffer as usize) > song_length as usize };

        let nsub = (*p).song_subsong_nr.max(0) as usize;
        (*p).subsongs = sys_alloc((nsub.max(1) * 4)) as *mut i32;
        if (*p).subsongs.is_null() {
            return 0;
        }
        let mut i = 0;
        while i < nsub {
            if over(sbptr) {
                return 0;
            }
            *(*p).subsongs.add(i) = (((*sbptr as i32) << 8) | *sbptr.add(1) as i32) as i32;
            sbptr = sbptr.add(2);
            i += 1;
        }

        let npos = (*p).song_position_nr.max(0) as usize;
        (*p).positions = sys_alloc((npos.max(1) * core::mem::size_of::<Position>())) as *mut Position;
        if (*p).positions.is_null() {
            return 0;
        }
        let mut pi = 0;
        while pi < npos {
            let mut j = 0;
            while j < 4 {
                if over(sbptr) {
                    return 0;
                }
                (*(*p).positions.add(pi)).track[j] = *sbptr as i32;
                sbptr = sbptr.add(1);
                (*(*p).positions.add(pi)).transpose[j] = *sbptr as i8 as i32;
                sbptr = sbptr.add(1);
                j += 1;
            }
            pi += 1;
        }

        let max_track = (*p).song_track_nr;
        (*p).tracks = sys_alloc(((max_track + 1).max(1) as usize) * core::mem::size_of::<*mut Step>()) as *mut *mut Step;
        if (*p).tracks.is_null() {
            return 0;
        }
        let mut ti = 0;
        while ti < max_track + 1 {
            let tlen = (*p).song_track_length.max(0) as usize;
            *(*p).tracks.add(ti as usize) = sys_alloc((tlen.max(1) * core::mem::size_of::<Step>())) as *mut Step;
            if (*p).tracks.add(ti as usize).read().is_null() {
                return 0;
            }
            if sb(6) & 0x80 != 0 && ti == 0 {
                core::ptr::write_bytes(*(*p).tracks.add(ti as usize), 0, tlen);
                ti += 1;
                continue;
            }
            let trk = *(*p).tracks.add(ti as usize);
            let mut j = 0;
            while j < tlen {
                if over(sbptr) {
                    return 0;
                }
                (*trk.add(j)).note = ((*sbptr >> 2) & 0x3f) as i32;
                (*trk.add(j)).instrument = (((*sbptr & 0x3) as i32) << 4) | ((*sbptr.add(1) >> 4) as i32);
                (*trk.add(j)).fx = (*sbptr.add(1) & 0xf) as i32;
                (*trk.add(j)).fx_param = *sbptr.add(2) as i32;
                sbptr = sbptr.add(3);
                j += 1;
            }
            ti += 1;
        }

        (*p).instruments = sys_alloc(((((*p).song_instrument_nr + 1).max(1)) as usize) * core::mem::size_of::<Instrument>()) as *mut Instrument;
        if (*p).instruments.is_null() {
            return 0;
        }
        let mut ii = 1;
        while ii < (*p).song_instrument_nr + 1 {
            let inst = (*p).instruments.add(ii as usize);
            let mut nl = 0usize;
            while *name_ptr.add(nl) != 0 {
                nl += 1;
            }
            (*inst).name = sys_alloc(nl + 1);
            if (*inst).name.is_null() {
                return 0;
            }
            c_strcpy((*inst).name, name_ptr);
            name_ptr = name_ptr.add(nl + 1);
            if over(sbptr) {
                return 0;
            }
            let b = |k: usize| -> i32 { *sbptr.add(k) as i32 };
            (*inst).volume = b(0);
            (*inst).filter_speed = ((b(1) >> 3) & 0x1f) | ((b(12) >> 2) & 0x20);
            (*inst).wave_length = b(1) & 0x7;
            (*inst).envelope.a_frames = b(2);
            (*inst).envelope.a_volume = b(3);
            (*inst).envelope.d_frames = b(4);
            (*inst).envelope.d_volume = b(5);
            (*inst).envelope.s_frames = b(6);
            (*inst).envelope.r_frames = b(7);
            (*inst).envelope.r_volume = b(8);
            (*inst).filter_lower_limit = b(12) & 0x7f;
            (*inst).vibrato_delay = b(13);
            (*inst).hard_cut_release_frames = (b(14) >> 4) & 7;
            (*inst).hard_cut_release = if b(14) & 0x80 != 0 { 1 } else { 0 };
            (*inst).vibrato_depth = b(14) & 0xf;
            (*inst).vibrato_speed = b(15);
            (*inst).square_lower_limit = b(16);
            (*inst).square_upper_limit = b(17);
            (*inst).square_speed = b(18);
            (*inst).filter_upper_limit = b(19) & 0x3f;
            (*inst).plist.speed = b(20);
            (*inst).plist.length = b(21);
            sbptr = sbptr.add(22);
            let plen = (*inst).plist.length.max(0) as usize;
            (*inst).plist.entries = sys_alloc((plen.max(1) * core::mem::size_of::<PListEntry>())) as *mut PListEntry;
            if (*inst).plist.entries.is_null() {
                return 0;
            }
            let mut j = 0;
            while j < plen {
                if over(sbptr) {
                    return 0;
                }
                let e = (*inst).plist.entries.add(j);
                (*e).fx[1] = ((*sbptr >> 5) & 7) as i32;
                (*e).fx[0] = ((*sbptr >> 2) & 7) as i32;
                (*e).waveform = (((*sbptr as i32) << 1) & 6) | ((*sbptr.add(1) >> 7) as i32);
                (*e).fixed = ((*sbptr.add(1) >> 6) & 1) as i32;
                (*e).note = (*sbptr.add(1) & 0x3f) as i32;
                (*e).fx_param[0] = *sbptr.add(2) as i32;
                (*e).fx_param[1] = *sbptr.add(3) as i32;
                sbptr = sbptr.add(4);
                j += 1;
            }
            ii += 1;
        }
        (*p).song_subsong_nr
    }
}

#[inline(never)]
fn player_init_subsong(nr: i32) -> i32 {
    unsafe {
        let p = player();
        if nr > (*p).song_subsong_nr {
            return 0;
        }
        if nr == 0 {
            (*p).pos_nr = 0;
        } else {
            (*p).pos_nr = *(*p).subsongs.add((nr - 1) as usize);
        }
        (*p).pos_jump = 0;
        (*p).pattern_break = 0;
        (*p).main_volume = 0x40;
        (*p).playing_flag = 1;
        (*p).note_nr = 0;
        (*p).pos_jump_note = 0;
        (*p).tempo = 6;
        (*p).step_wait_frames = 0;
        (*p).get_new_position = 1;
        (*p).song_end_reached = 0;
        (*p).timing_value = 0;
        (*p).playing_time = 0;
        let mut v = 0;
        while v < 4 {
            voice_init((*p).voices.as_mut_ptr().add(v));
            v += 1;
        }
    }
    1
}

#[inline(never)]
fn player_next_position() {
    unsafe {
        let p = player();
        (*p).pos_nr += 1;
        if (*p).pos_nr == (*p).song_position_nr {
            (*p).pos_nr = 0;
        }
        (*p).step_wait_frames = 0;
        (*p).get_new_position = 1;
    }
}

#[inline(never)]
fn player_prev_position() {
    unsafe {
        let p = player();
        (*p).pos_nr -= 1;
        if (*p).pos_nr < 0 {
            (*p).pos_nr = 0;
        }
        (*p).step_wait_frames = 0;
        (*p).get_new_position = 1;
    }
}

// --- player engine (AHXPlayer_ProcessStep/PList/Frame) ---

#[inline(never)]
fn player_process_step(v: i32) {
    unsafe {
        let p = player();
        let voice = (*p).voices.as_mut_ptr().add(v as usize);
        if (*voice).track_on == 0 {
            return;
        }
        (*voice).volume_slide_up = 0;
        (*voice).volume_slide_down = 0;
        let pos = &*(*p).positions.add((*p).pos_nr as usize);
        let trk = pos.track[v as usize];
        let step = &*(*(*p).tracks.add(trk as usize)).add((*p).note_nr as usize);
        let note = step.note;
        let instrument = step.instrument;
        let fx = step.fx;
        let fx_param = step.fx_param;

        // First FX switch.
        if fx == 0x0 {
            let lo = fx_param & 0x0f;
            if lo > 0 && lo <= 9 {
                (*p).pos_jump = lo;
            }
        } else if fx == 0x5 || fx == 0xa {
            (*voice).volume_slide_down = fx_param & 0x0f;
            (*voice).volume_slide_up = fx_param >> 4;
        } else if fx == 0xb {
            (*p).pos_jump = (*p).pos_jump * 100 + (fx_param & 0x0f) + (fx_param >> 4) * 10;
            (*p).pattern_break = 1;
        } else if fx == 0xd {
            (*p).pos_jump = (*p).pos_nr + 1;
            (*p).pos_jump_note = (fx_param & 0x0f) + (fx_param >> 4) * 10;
            if (*p).pos_jump_note > (*p).song_track_length {
                (*p).pos_jump_note = 0;
            }
            (*p).pattern_break = 1;
        } else if fx == 0xe {
            let hi = fx_param >> 4;
            if hi == 0xc {
                if fx_param & 0x0f < (*p).tempo {
                    (*voice).note_cut_wait = fx_param & 0x0f;
                    if (*voice).note_cut_wait != 0 {
                        (*voice).note_cut_on = 1;
                        (*voice).hard_cut_release = 0;
                    }
                }
            } else if hi == 0xd {
                if (*voice).note_delay_on != 0 {
                    (*voice).note_delay_on = 0;
                } else if fx_param & 0x0f < (*p).tempo {
                    (*voice).note_delay_wait = fx_param & 0x0f;
                    if (*voice).note_delay_wait != 0 {
                        (*voice).note_delay_on = 1;
                        return;
                    }
                }
            }
        } else if fx == 0xf {
            (*p).tempo = fx_param;
        }

        if instrument != 0 {
            (*voice).perf_sub_volume = 0x40;
            (*voice).period_slide_speed = 0;
            (*voice).period_slide_period = 0;
            (*voice).period_slide_limit = 0;
            (*voice).adsr_volume = 0;
            (*voice).instrument = (*p).instruments.add(instrument as usize);
            voice_calc_adsr(voice);
            let inst = (*voice).instrument;
            (*voice).wave_length = (*inst).wave_length;
            (*voice).note_max_volume = (*inst).volume;
            (*voice).vibrato_current = 0;
            (*voice).vibrato_delay = (*inst).vibrato_delay;
            (*voice).vibrato_depth = (*inst).vibrato_depth;
            (*voice).vibrato_speed = (*inst).vibrato_speed;
            (*voice).vibrato_period = 0;
            (*voice).hard_cut_release = (*inst).hard_cut_release;
            (*voice).hard_cut = (*inst).hard_cut_release_frames;
            (*voice).ignore_square = 0;
            (*voice).square_sliding_in = 0;
            (*voice).square_wait = 0;
            (*voice).square_on = 0;
            let mut sq_lo = (*inst).square_lower_limit >> (5 - (*voice).wave_length);
            let mut sq_hi = (*inst).square_upper_limit >> (5 - (*voice).wave_length);
            if sq_hi < sq_lo {
                let t = sq_hi;
                sq_hi = sq_lo;
                sq_lo = t;
            }
            (*voice).square_upper_limit = sq_hi;
            (*voice).square_lower_limit = sq_lo;
            (*voice).ignore_filter = 0;
            (*voice).filter_wait = 0;
            (*voice).filter_on = 0;
            (*voice).filter_sliding_in = 0;
            let mut d6 = (*inst).filter_speed;
            let mut d3 = (*inst).filter_lower_limit;
            let mut d4 = (*inst).filter_upper_limit;
            if d3 & 0x80 != 0 {
                d6 |= 0x20;
            }
            if d4 & 0x80 != 0 {
                d6 |= 0x40;
            }
            (*voice).filter_speed = d6;
            d3 &= !0x80;
            d4 &= !0x80;
            if d3 > d4 {
                let t = d3;
                d3 = d4;
                d4 = t;
            }
            (*voice).filter_upper_limit = d4;
            (*voice).filter_lower_limit = d3;
            (*voice).filter_pos = 32;
            (*voice).perf_wait = 0;
            (*voice).perf_current = 0;
            (*voice).perf_speed = (*inst).plist.speed;
            (*voice).perf_list = core::ptr::addr_of_mut!((*inst).plist);
        }
        (*voice).period_slide_on = 0;

        let mut skip_note_on = false;
        if fx == 0x4 {
            // override filter: nothing
        } else if fx == 0x9 {
            (*voice).square_pos = fx_param >> (5 - (*voice).wave_length);
            (*voice).plant_square = 1;
            (*voice).ignore_square = 1;
        } else if fx == 0x5 || fx == 0x3 {
            if fx_param != 0 {
                (*voice).period_slide_speed = fx_param;
            }
            if note != 0 {
                let neue = unsafe { *PERIOD_TABLE.get_unchecked(note as usize) };
                let alte = unsafe { *PERIOD_TABLE.get_unchecked((*voice).track_period as usize) } - neue;
                let nn = alte + (*voice).period_slide_period;
                if nn != 0 {
                    (*voice).period_slide_limit = -alte;
                }
            }
            (*voice).period_slide_on = 1;
            (*voice).period_slide_with_limit = 1;
            skip_note_on = true;
        }

        if !skip_note_on && note != 0 {
            (*voice).track_period = note;
            (*voice).plant_period = 1;
        }

        if fx == 0x1 {
            (*voice).period_slide_speed = -fx_param;
            (*voice).period_slide_on = 1;
            (*voice).period_slide_with_limit = 0;
        } else if fx == 0x2 {
            (*voice).period_slide_speed = fx_param;
            (*voice).period_slide_on = 1;
            (*voice).period_slide_with_limit = 0;
        } else if fx == 0xc {
            if fx_param <= 0x40 {
                (*voice).note_max_volume = fx_param;
            } else {
                let mut fp = fx_param - 0x50;
                if fp <= 0x40 {
                    let mut i = 0;
                    while i < 4 {
                        (*(*p).voices.as_mut_ptr().add(i)).track_master_volume = fp;
                        i += 1;
                    }
                } else {
                    fp -= 0xa0 - 0x50;
                    if fp <= 0x40 {
                        (*voice).track_master_volume = fp;
                    }
                }
            }
        } else if fx == 0xe {
            let hi = fx_param >> 4;
            if hi == 0x1 {
                (*voice).period_slide_period = -(fx_param & 0x0f);
                (*voice).plant_period = 1;
            } else if hi == 0x2 {
                (*voice).period_slide_period = fx_param & 0x0f;
                (*voice).plant_period = 1;
            } else if hi == 0x4 {
                (*voice).vibrato_depth = fx_param & 0x0f;
            } else if hi == 0xa {
                (*voice).note_max_volume += fx_param & 0x0f;
                if (*voice).note_max_volume > 0x40 {
                    (*voice).note_max_volume = 0x40;
                }
            } else if hi == 0xb {
                (*voice).note_max_volume -= fx_param & 0x0f;
                if (*voice).note_max_volume < 0 {
                    (*voice).note_max_volume = 0;
                }
            }
        }
    }
}

#[inline(never)]
fn player_plist_command_parse(v: i32, fx: i32, fx_param_in: i32) {
    unsafe {
        let p = player();
        let voice = (*p).voices.as_mut_ptr().add(v as usize);
        let mut fx_param = fx_param_in;
        if fx == 0 {
            if (*p).song_revision > 0 && fx_param != 0 {
                if (*voice).ignore_filter != 0 {
                    (*voice).filter_pos = (*voice).ignore_filter;
                    (*voice).ignore_filter = 0;
                } else {
                    (*voice).filter_pos = fx_param;
                }
                (*voice).new_waveform = 1;
            }
        } else if fx == 1 {
            (*voice).period_perf_slide_speed = fx_param;
            (*voice).period_perf_slide_on = 1;
        } else if fx == 2 {
            (*voice).period_perf_slide_speed = -fx_param;
            (*voice).period_perf_slide_on = 1;
        } else if fx == 3 {
            if (*voice).ignore_square == 0 {
                (*voice).square_pos = fx_param >> (5 - (*voice).wave_length);
            } else {
                (*voice).ignore_square = 0;
            }
        } else if fx == 4 {
            if (*p).song_revision == 0 || fx_param == 0 {
                (*voice).square_on ^= 1;
                (*voice).square_init = (*voice).square_on;
                (*voice).square_sign = 1;
            } else {
                if fx_param & 0x0f != 0 {
                    (*voice).square_on ^= 1;
                    (*voice).square_init = (*voice).square_on;
                    (*voice).square_sign = 1;
                    if fx_param & 0x0f == 0x0f {
                        (*voice).square_sign = -1;
                    }
                }
                if fx_param & 0xf0 != 0 {
                    (*voice).filter_on ^= 1;
                    (*voice).filter_init = (*voice).filter_on;
                    (*voice).filter_sign = 1;
                    if fx_param & 0xf0 == 0xf0 {
                        (*voice).filter_sign = -1;
                    }
                }
            }
        } else if fx == 5 {
            (*voice).perf_current = fx_param;
        } else if fx == 6 {
            if fx_param > 0x40 {
                if fx_param - 0x50 >= 0 {
                    fx_param -= 0x50;
                    if fx_param <= 0x40 {
                        (*voice).perf_sub_volume = fx_param;
                    } else if fx_param - (0xa0 - 0x50) >= 0 {
                        fx_param -= 0xa0 - 0x50;
                        if fx_param <= 0x40 {
                            (*voice).track_master_volume = fx_param;
                        }
                    }
                }
            } else {
                (*voice).note_max_volume = fx_param;
            }
        } else if fx == 7 {
            (*voice).perf_speed = fx_param;
            (*voice).perf_wait = fx_param;
        }
    }
}

#[inline(never)]
fn player_process_frame(v: i32) {
    unsafe {
        let p = player();
        let voice = (*p).voices.as_mut_ptr().add(v as usize);
        if (*voice).track_on == 0 {
            return;
        }
        if (*voice).note_delay_on != 0 {
            if (*voice).note_delay_wait <= 0 {
                player_process_step(v);
            } else {
                (*voice).note_delay_wait -= 1;
            }
        }
        if (*voice).hard_cut != 0 {
            let next_inst: i32 = if (*p).note_nr + 1 < (*p).song_track_length {
                let trk = (*voice).track;
                (*(*(*p).tracks.add(trk as usize)).add((*p).note_nr as usize + 1)).instrument
            } else {
                let trk = (*voice).next_track;
                (*(*(*p).tracks.add(trk as usize)).add(0)).instrument
            };
            if next_inst != 0 {
                let mut d1 = (*p).tempo - (*voice).hard_cut;
                if d1 < 0 {
                    d1 = 0;
                }
                if (*voice).note_cut_on == 0 {
                    (*voice).note_cut_on = 1;
                    (*voice).note_cut_wait = d1;
                    (*voice).hard_cut_release_f = -(d1 - (*p).tempo);
                } else {
                    (*voice).hard_cut = 0;
                }
            }
        }
        if (*voice).note_cut_on != 0 {
            if (*voice).note_cut_wait <= 0 {
                (*voice).note_cut_on = 0;
                if (*voice).hard_cut_release != 0 {
                    let inst = (*voice).instrument;
                    (*voice).adsr.r_volume = -((*voice).adsr_volume - ((*inst).envelope.r_volume << 8)).wrapping_div((*voice).hard_cut_release_f);
                    (*voice).adsr.r_frames = (*voice).hard_cut_release_f;
                    (*voice).adsr.a_frames = 0;
                    (*voice).adsr.d_frames = 0;
                    (*voice).adsr.s_frames = 0;
                } else {
                    (*voice).note_max_volume = 0;
                }
            } else {
                (*voice).note_cut_wait -= 1;
            }
        }
        // ADSR envelope
        let inst = (*voice).instrument;
        if (*voice).adsr.a_frames != 0 {
            (*voice).adsr_volume += (*voice).adsr.a_volume;
            (*voice).adsr.a_frames -= 1;
            if (*voice).adsr.a_frames <= 0 {
                (*voice).adsr_volume = (*inst).envelope.a_volume << 8;
            }
        } else if (*voice).adsr.d_frames != 0 {
            (*voice).adsr_volume += (*voice).adsr.d_volume;
            (*voice).adsr.d_frames -= 1;
            if (*voice).adsr.d_frames <= 0 {
                (*voice).adsr_volume = (*inst).envelope.d_volume << 8;
            }
        } else if (*voice).adsr.s_frames != 0 {
            (*voice).adsr.s_frames -= 1;
        } else if (*voice).adsr.r_frames != 0 {
            (*voice).adsr_volume += (*voice).adsr.r_volume;
            (*voice).adsr.r_frames -= 1;
            if (*voice).adsr.r_frames <= 0 {
                (*voice).adsr_volume = (*inst).envelope.r_volume << 8;
            }
        }
        // Volume slide
        (*voice).note_max_volume += (*voice).volume_slide_up - (*voice).volume_slide_down;
        if (*voice).note_max_volume < 0 {
            (*voice).note_max_volume = 0;
        }
        if (*voice).note_max_volume > 0x40 {
            (*voice).note_max_volume = 0x40;
        }
        // Portamento
        if (*voice).period_slide_on != 0 {
            if (*voice).period_slide_with_limit != 0 {
                let mut d0 = (*voice).period_slide_period - (*voice).period_slide_limit;
                let mut d2 = (*voice).period_slide_speed;
                if d0 > 0 {
                    d2 = -d2;
                }
                if d0 != 0 {
                    let d3 = (d0 + d2) ^ d0;
                    if d3 >= 0 {
                        d0 = (*voice).period_slide_period + d2;
                    } else {
                        d0 = (*voice).period_slide_limit;
                    }
                    (*voice).period_slide_period = d0;
                    (*voice).plant_period = 1;
                }
            } else {
                (*voice).period_slide_period += (*voice).period_slide_speed;
                (*voice).plant_period = 1;
            }
        }
        // Vibrato
        if (*voice).vibrato_depth != 0 {
            if (*voice).vibrato_delay <= 0 {
                (*voice).vibrato_period = (unsafe { *VIBRATO_TABLE.get_unchecked((*voice).vibrato_current as usize) } * (*voice).vibrato_depth) >> 7;
                (*voice).plant_period = 1;
                (*voice).vibrato_current = ((*voice).vibrato_current + (*voice).vibrato_speed) & 0x3f;
            } else {
                (*voice).vibrato_delay -= 1;
            }
        }
        // PList
        if !inst.is_null() && (*voice).perf_current < (*inst).plist.length {
            (*voice).perf_wait -= 1;
            if (*voice).perf_wait <= 0 {
                let cur = (*voice).perf_current;
                (*voice).perf_current += 1;
                (*voice).perf_wait = (*voice).perf_speed;
                let entry = (*(*voice).perf_list).entries.add(cur as usize);
                if (*entry).waveform != 0 {
                    (*voice).waveform = (*entry).waveform - 1;
                    (*voice).new_waveform = 1;
                    (*voice).period_perf_slide_speed = 0;
                    (*voice).period_perf_slide_period = 0;
                }
                (*voice).period_perf_slide_on = 0;
                let mut i = 0;
                while i < 2 {
                    player_plist_command_parse(v, (*entry).fx[i as usize], (*entry).fx_param[i as usize]);
                    i += 1;
                }
                if (*entry).note != 0 {
                    (*voice).instr_period = (*entry).note;
                    (*voice).plant_period = 1;
                    (*voice).fixed_note = (*entry).fixed;
                }
            }
        } else if (*voice).perf_wait != 0 {
            (*voice).perf_wait -= 1;
        } else {
            (*voice).period_perf_slide_speed = 0;
        }
        // Perf portamento
        if (*voice).period_perf_slide_on != 0 {
            (*voice).period_perf_slide_period -= (*voice).period_perf_slide_speed;
            if (*voice).period_perf_slide_period != 0 {
                (*voice).plant_period = 1;
            }
        }
        if (*voice).waveform == 3 - 1 && (*voice).square_on != 0 {
            (*voice).square_wait -= 1;
            if (*voice).square_wait <= 0 {
                let d1 = (*voice).square_lower_limit;
                let d2 = (*voice).square_upper_limit;
                let mut d3 = (*voice).square_pos;
                if (*voice).square_init != 0 {
                    (*voice).square_init = 0;
                    if d3 <= d1 {
                        (*voice).square_sliding_in = 1;
                        (*voice).square_sign = 1;
                    } else if d3 >= d2 {
                        (*voice).square_sliding_in = 1;
                        (*voice).square_sign = -1;
                    }
                }
                if d1 == d3 || d2 == d3 {
                    if (*voice).square_sliding_in != 0 {
                        (*voice).square_sliding_in = 0;
                    } else {
                        (*voice).square_sign = -(*voice).square_sign;
                    }
                }
                d3 += (*voice).square_sign;
                (*voice).square_pos = d3;
                (*voice).plant_square = 1;
                (*voice).square_wait = (*inst).square_speed;
            }
        }
        if (*voice).filter_on != 0 {
            (*voice).filter_wait -= 1;
            if (*voice).filter_wait <= 0 {
                let d1 = (*voice).filter_lower_limit;
                let d2 = (*voice).filter_upper_limit;
                let mut d3 = (*voice).filter_pos;
                if (*voice).filter_init != 0 {
                    (*voice).filter_init = 0;
                    if d3 <= d1 {
                        (*voice).filter_sliding_in = 1;
                        (*voice).filter_sign = 1;
                    } else if d3 >= d2 {
                        (*voice).filter_sliding_in = 1;
                        (*voice).filter_sign = -1;
                    }
                }
                let fmax = if (*voice).filter_speed < 3 {
                    5 - (*voice).filter_speed
                } else {
                    1
                };
                let mut i = 0;
                while i < fmax {
                    if d1 == d3 || d2 == d3 {
                        if (*voice).filter_sliding_in != 0 {
                            (*voice).filter_sliding_in = 0;
                        } else {
                            (*voice).filter_sign = -(*voice).filter_sign;
                        }
                    }
                    d3 += (*voice).filter_sign;
                    i += 1;
                }
                (*voice).filter_pos = d3;
                (*voice).new_waveform = 1;
                (*voice).filter_wait = (*voice).filter_speed - 3;
                if (*voice).filter_wait < 1 {
                    (*voice).filter_wait = 1;
                }
            }
        }
        if (*voice).waveform == 3 - 1 || (*voice).plant_square != 0 {
            let w = (*p).waves;
            let mut square_ptr = (*w).squares.as_mut_ptr().offset((( (*voice).filter_pos - 0x20) * (0xfc + 0xfc + 0x80 * 0x1f + 0x80 + 0x280 * 3)) as isize);
            let mut x = (*voice).square_pos << (5 - (*voice).wave_length);
            if x > 0x20 {
                x = 0x40 - x;
                (*voice).square_reverse = 1;
            }
            if x - 1 != 0 {
                square_ptr = square_ptr.add(((x - 1) << 7) as usize);
            }
            let delta = 32 >> (*voice).wave_length;
            (*p).waveform_tab[2] = (*voice).square_temp_buffer.as_mut_ptr();
            let mut i = 0;
            while i < (1 << (*voice).wave_length) * 4 {
                (*voice).square_temp_buffer[i as usize] = *square_ptr;
                square_ptr = square_ptr.add(delta as usize);
                i += 1;
            }
            (*voice).new_waveform = 1;
            (*voice).waveform = 3 - 1;
            (*voice).plant_square = 0;
        }
        if (*voice).waveform == 4 - 1 {
            (*voice).new_waveform = 1;
        }
        if (*voice).new_waveform != 0 {
            let mut audio_source = unsafe { *(*p).waveform_tab.get_unchecked((*voice).waveform as usize) };
            if (*voice).waveform != 3 - 1 {
                audio_source = audio_source.offset((((*voice).filter_pos - 0x20) * (0xfc + 0xfc + 0x80 * 0x1f + 0x80 + 0x280 * 3)) as isize);
            }
            if (*voice).waveform < 3 - 1 {
                audio_source = audio_source.offset(unsafe { *OFFSETS.get_unchecked((*voice).wave_length as usize) } as isize);
            }
            if (*voice).waveform == 4 - 1 {
                audio_source = audio_source.offset((( (*p).wn_random & (2 * 0x280 - 1)) & !1) as isize);
                (*p).wn_random += 2239384;
                (*p).wn_random = (((((*p).wn_random >> 8) | ((*p).wn_random << 24)) + 782323) ^ 75) - 6735;
            }
            (*voice).audio_source = audio_source;
        }
        (*voice).audio_period = (*voice).instr_period;
        if (*voice).fixed_note == 0 {
            (*voice).audio_period += (*voice).transpose + (*voice).track_period - 1;
        }
        if (*voice).audio_period > 5 * 12 {
            (*voice).audio_period = 5 * 12;
        }
        if (*voice).audio_period < 0 {
            (*voice).audio_period = 0;
        }
        (*voice).audio_period = unsafe { *PERIOD_TABLE.get_unchecked((*voice).audio_period as usize) };
        if (*voice).fixed_note == 0 {
            (*voice).audio_period += (*voice).period_slide_period;
        }
        (*voice).audio_period += (*voice).period_perf_slide_period + (*voice).vibrato_period;
        if (*voice).audio_period > 0x0d60 {
            (*voice).audio_period = 0x0d60;
        }
        if (*voice).audio_period < 0x0071 {
            (*voice).audio_period = 0x0071;
        }
        let mut av = (*voice).adsr_volume >> 8;
        av = (av * (*voice).note_max_volume) >> 6;
        av = (av * (*voice).perf_sub_volume) >> 6;
        av = (av * (*voice).track_master_volume) >> 6;
        av = (av * (*p).main_volume) >> 6;
        (*voice).audio_volume = av;
    }
}

#[inline(never)]
fn player_set_audio(v: i32) {
    unsafe {
        let p = player();
        let voice = (*p).voices.as_mut_ptr().add(v as usize);
        if (*voice).track_on == 0 {
            (*voice).voice_volume = 0;
            return;
        }
        (*voice).voice_volume = (*voice).audio_volume;
        if (*voice).plant_period != 0 {
            (*voice).plant_period = 0;
            (*voice).voice_period = (*voice).audio_period;
        }
        if (*voice).new_waveform != 0 {
            if (*voice).waveform == 4 - 1 {
                core::ptr::copy_nonoverlapping(
                    (*voice).audio_source,
                    (*voice).voice_buffer.as_mut_ptr(),
                    0x280,
                );
            } else {
                let wave_loops = (1 << (5 - (*voice).wave_length)) * 5;
                let chunk = 4 * (1 << (*voice).wave_length);
                let mut i = 0;
                while i < wave_loops {
                    core::ptr::copy_nonoverlapping(
                        (*voice).audio_source,
                        (*voice).voice_buffer.as_mut_ptr().add((i * chunk) as usize),
                        chunk as usize,
                    );
                    i += 1;
                }
            }
            (*voice).voice_buffer[0x280] = (*voice).voice_buffer[0];
        }
    }
}

#[inline(never)]
fn player_voice_on_off(voice_no: i32, on_off: i32) {
    if voice_no < 0 || voice_no > 3 {
        return;
    }
    unsafe {
        (*(player())).voices[voice_no as usize].track_on = on_off;
    }
}

#[inline(never)]
fn player_play_irq() {
    unsafe {
        let p = player();
        if (*p).step_wait_frames <= 0 {
            if (*p).get_new_position != 0 {
                let next_pos = if (*p).pos_nr + 1 == (*p).song_position_nr {
                    0
                } else {
                    (*p).pos_nr + 1
                };
                let mut i = 0;
                while i < 4 {
                    let voice = (*p).voices.as_mut_ptr().add(i);
                    let cur = (*p).positions.add((*p).pos_nr as usize);
                    let nxt = (*p).positions.add(next_pos as usize);
                    (*voice).track = (*cur).track[i];
                    (*voice).transpose = (*cur).transpose[i];
                    (*voice).next_track = (*nxt).track[i];
                    (*voice).next_transpose = (*nxt).transpose[i];
                    i += 1;
                }
                (*p).get_new_position = 0;
            }
            let mut i = 0;
            while i < 4 {
                player_process_step(i);
                i += 1;
            }
            (*p).step_wait_frames = (*p).tempo;
        }
        let mut i = 0;
        while i < 4 {
            player_process_frame(i);
            i += 1;
        }
        (*p).playing_time += 1;
        if (*p).tempo > 0 {
            (*p).step_wait_frames -= 1;
            if (*p).step_wait_frames <= 0 {
                if (*p).pattern_break == 0 {
                    (*p).note_nr += 1;
                    if (*p).note_nr >= (*p).song_track_length {
                        (*p).pos_jump = (*p).pos_nr + 1;
                        (*p).pos_jump_note = 0;
                        (*p).pattern_break = 1;
                    }
                }
                if (*p).pattern_break != 0 {
                    (*p).pattern_break = 0;
                    (*p).note_nr = (*p).pos_jump_note;
                    (*p).pos_jump_note = 0;
                    (*p).pos_nr = (*p).pos_jump;
                    (*p).pos_jump = 0;
                    if (*p).pos_nr == (*p).song_position_nr {
                        (*p).song_end_reached = 1;
                        (*p).pos_nr = (*p).song_restart;
                    }
                    (*p).get_new_position = 1;
                }
            }
        }
        let mut a = 0;
        while a < 4 {
            player_set_audio(a);
            a += 1;
        }
    }
}

#[inline(never)]
fn player_set_boost(boostval: i32) {
    unsafe {
        (*player()).boost = boostval;
    }
    let _ = output_set_boost(boostval + 1);
}

#[inline(never)]
fn player_set_oversampling(enable: i32) {
    unsafe {
        (*player()).oversampling = enable;
    }
}

// --- mixing (AHXOutput_MixChunk/MixBuffer) ---

#[inline(never)]
fn output_mix_chunk(nr_samples: i32, mb_inout: *mut *mut i32) {
    unsafe {
        let p = player();
        let vt = volume_table();
        let mut mb = *mb_inout;
        let mut v = 0;
        while v < 4 {
            let voice = (*p).voices.as_mut_ptr().add(v);
            if (*voice).voice_volume != 0 {
                let freq = 3579545i32.wrapping_div((*voice).voice_period.max(1));
                let delta = (freq * (1 << 16) / FREQUENCY) as i32;
                let mut samples_to_mix = nr_samples;
                let mut mixpos = 0usize;
                loop {
                    if samples_to_mix == 0 {
                        break;
                    }
                    if (*p).pos[v] > (0x280 << 16) {
                        (*p).pos[v] -= 0x280 << 16;
                    }
                    let remain = (((0x280 << 16) - (*p).pos[v] - 1).wrapping_div(delta.max(1))) + 1;
                    let thiscount = core::cmp::min(samples_to_mix, remain);
                    samples_to_mix -= thiscount;
                    let vol_tab = vt.add(((*voice).voice_volume as usize) * 256 + 128);
                    if (*p).oversampling != 0 {
                        let mut i = 0;
                        while i < thiscount {
                            let offset = ((*p).pos[v] >> 16) as usize;
                            let vb = (*voice).voice_buffer.as_ptr();
                            let s1 = *vol_tab.offset(*vb.add(offset) as isize);
                            let s2 = *vol_tab.offset(*vb.add(offset + 1) as isize);
                            let frac1 = (*p).pos[v] & ((1 << 16) - 1);
                            let frac2 = (1 << 16) - frac1;
                            *mb.add(mixpos) += ((s1 * frac2) + (s2 * frac1)) >> 16;
                            mixpos += 1;
                            (*p).pos[v] += delta;
                            i += 1;
                        }
                    } else {
                        let mut i = 0;
                        while i < thiscount {
                            let vb = (*voice).voice_buffer.as_ptr();
                            *mb.add(mixpos) += *vol_tab.offset(*vb.add(((*p).pos[v] >> 16) as usize) as isize);
                            mixpos += 1;
                            (*p).pos[v] += delta;
                            i += 1;
                        }
                    }
                }
            }
            v += 1;
        }
        *mb_inout = mb.add(nr_samples as usize);
    }
}

#[inline(never)]
fn output_mix_buffer(target: *mut i16) {
    unsafe {
        let p = player();
        let nr_samples = (FREQUENCY / HZ).wrapping_div((*p).song_speed_multiplier.max(1));
        let mixing = (*p).mixing_buffer;
        core::ptr::write_bytes(mixing, 0, (MIX_LEN * FREQUENCY / HZ) as usize);
        let mut mb = mixing;
        let mut f = 0;
        while f < MIX_LEN * (*p).song_speed_multiplier {
            player_play_irq();
            output_mix_chunk(nr_samples, &mut mb);
            f += 1;
        }
        let mut s = 0;
        while s < (BLOCK_LEN / 2) as usize {
            let thissample = *mixing.add(s) << 6;
            *target.add(s) = if thissample < -0x8000 {
                -0x8000
            } else if thissample > 0x7FFF {
                0x7FFF
            } else {
                thissample as i16
            };
            s += 1;
        }
    }
}

// --- AHX IRX layer (ahx_irx.c) ---

struct IrxState {
    spubuf: *mut u8,
    pcmbuf: *mut u8,
    transfer_sema: i32,
    play_tid: i32,
    readpos: i32,
    seg_done: [i32; 8],
    playing: i32,
    songloaded: i32,
    boost_val: i32,
    oversample_enabled: i32,
    spu2_volume: u16,
}

static mut IRX_STATE: IrxState = IrxState {
    spubuf: core::ptr::null_mut(),
    pcmbuf: core::ptr::null_mut(),
    transfer_sema: 0,
    play_tid: 0,
    readpos: 0,
    seg_done: [0; 8],
    playing: 0,
    songloaded: 0,
    boost_val: 0,
    oversample_enabled: 0,
    spu2_volume: 0x3fff,
};

#[repr(C, align(16))]
struct RpcBuf([u32; 0x80]);

static mut RPC_BUFFER: RpcBuf = RpcBuf([0; 0x80]);
static mut RPC_QUEUE: prussia_iop_rt::imports::SifRpcDataQueue =
    prussia_iop_rt::imports::SifRpcDataQueue::new();
static mut RPC_SERVER: prussia_iop_rt::imports::SifRpcServerData =
    prussia_iop_rt::imports::SifRpcServerData::new();
static mut MOD_BUFFER: [u8; 50 * 1024] = [0; 50 * 1024];

#[inline(never)]
fn irx_state() -> *mut IrxState {
    core::hint::black_box(core::ptr::addr_of_mut!(IRX_STATE))
}

#[inline(never)]
fn rpc_buffer_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUFFER) as *mut u32)
}

#[inline(never)]
fn mod_buffer_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(MOD_BUFFER) as *mut u8)
}

/// `wmemcpy` (hw.S): word-count copy.
#[inline(never)]
fn wmemcpy(dst: *mut u8, src: *const u8, numwords: i32) {
    if numwords <= 0 {
        return;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(src, dst, (numwords as usize) * 4);
    }
}

#[inline(never)]
fn ahx_set_vol(vol: u16) {
    unsafe {
        sceSdSetParam(SD_CORE_1 | SD_PARAM_BVOLL, vol);
        sceSdSetParam(SD_CORE_1 | SD_PARAM_BVOLR, vol);
    }
}

#[inline(never)]
fn ahx_reset_play_thread() {
    unsafe {
        let st = irx_state();
        let mut i = 0;
        while i < 8 {
            (*st).seg_done[i] = 0;
            i += 1;
        }
        (*st).readpos = 0;
    }
}

#[inline(never)]
fn ahx_clear_sound_buffers() {
    unsafe {
        let st = irx_state();
        core::ptr::write_bytes((*st).spubuf, 0, 0x800);
        core::ptr::write_bytes((*st).pcmbuf, 0, 0xF00 * 8);
    }
}

extern "C" fn trans_callback(_param: *mut c_void) -> i32 {
    unsafe {
        let id = (*irx_state()).transfer_sema;
        let _ = imp::iSignalSema(id);
    }
    1
}

extern "C" fn play_thread(_param: *mut c_void) {
    unsafe {
        let st = irx_state();
        ahx_reset_play_thread();
        loop {
            if (*st).playing != 0 {
                let mut i = 0;
                while i < 7 {
                    if (*st).readpos >= 0xF00 * (i + 1)
                        && (*st).readpos <= 0xF00 * (i + 2)
                        && (*st).seg_done[i as usize] == 0
                    {
                        if (*st).playing != 0 {
                            output_mix_buffer((*st).pcmbuf.add(0xF00 * i as usize) as *mut i16);
                        }
                        (*st).seg_done[i as usize] = 1;
                        if i > 0 {
                            (*st).seg_done[(i - 1) as usize] = 0;
                        } else {
                            (*st).seg_done[7] = 0;
                        }
                    }
                    i += 1;
                }
            }
            {
                let sema = Sema::from_id((*st).transfer_sema);
                let _ = sema.wait();
                core::mem::forget(sema);
            }
            let mut intr_state: i32 = 0;
            CpuSuspendIntr(&mut intr_state);
            if (*st).playing != 0 {
                let chunk = 1 - (sceSdBlockTransStatus(1, 0) >> 24);
                let dst = (*st).spubuf.add(1024 * chunk as usize);
                let src = (*st).pcmbuf.add((*st).readpos as usize);
                wmemcpy(dst, src, 512);
                wmemcpy(dst.add(512), src, 512);
                (*st).readpos += 512;
                if (*st).readpos >= 0xF00 * 8 {
                    (*st).readpos = 0;
                    output_mix_buffer((*st).pcmbuf.add(0xF00 * 7) as *mut i16);
                    (*st).seg_done[7] = 1;
                    (*st).seg_done[6] = 0;
                }
            }
            CpuResumeIntr(intr_state);
        }
    }
}

extern "C" fn setup_thread(_param: *mut c_void) {
    unsafe {
        let st = irx_state();
        let sema = Sema::create(prussia_iop_kernel::sema::SemaConfig::counting(0, 1));
        match sema {
            Ok(s) => {
                (*st).transfer_sema = s.id();
                core::mem::forget(s);
            }
            Err(_) => {
                imp::ExitDeleteThread();
            }
        }
        (*st).spubuf = sys_alloc(0x800);
        (*st).pcmbuf = sys_alloc(0xF00 * 8);
        if (*st).spubuf.is_null() {
            imp::ExitDeleteThread();
        }
        ahx_clear_sound_buffers();
        prussia_iop_rt::imports::sceSifInitRpc(0);
        let qd = core::ptr::addr_of_mut!(RPC_QUEUE);
        let sd = core::ptr::addr_of_mut!(RPC_SERVER);
        prussia_iop_rt::imports::sceSifSetRpcQueue(qd, GetThreadId());
        prussia_iop_rt::imports::sceSifRegisterRpc(
            sd,
            AHX_IRX,
            ahx_rpc_server,
            rpc_buffer_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            qd,
        );
        prussia_iop_rt::imports::sceSifRpcLoop(qd);
    }
}

// RPC handlers (sbuff words; return sbuff).

#[inline(never)]
fn rpc_pause(sbuff: *mut u32) -> *mut c_void {
    ahx_set_vol(0);
    unsafe {
        (*irx_state()).playing = 0;
    }
    sbuff as *mut c_void
}

#[inline(never)]
fn rpc_play(sbuff: *mut u32) -> *mut c_void {
    let vol = unsafe { (*irx_state()).spu2_volume };
    ahx_set_vol(vol);
    unsafe {
        (*irx_state()).playing = 1;
    }
    sbuff as *mut c_void
}

extern "C" fn ahx_rpc_server(funcno: i32, data: *mut c_void, _size: i32) -> *mut c_void {
    let sbuff = data as *mut u32;
    unsafe {
        if funcno as u32 == CMD_INIT {
            player_init();
            let _ = sceSdInit(0);
            sceSdSetParam(SD_CORE_1 | SD_PARAM_MVOLL, 0x3fff);
            sceSdSetParam(SD_CORE_1 | SD_PARAM_MVOLR, 0x3fff);
            let st = irx_state();
            let _ = sceSdBlockTrans(1, SD_TRANS_LOOP, (*st).spubuf, 0x800, core::ptr::null_mut());
            let _ = sceSdSetTransCallback(1, Some(trans_callback));
            let tparam = IopThread {
                attr: prussia_iop_kernel::thread::TH_C,
                option: 0,
                func: play_thread as *const c_void,
                stack_size: 0x800,
                priority: 39,
            };
            let tid = imp::CreateThread(&tparam as *const IopThread as *mut c_void);
            if tid > 0 {
                let _ = StartThread(tid, core::ptr::null_mut());
                (*st).play_tid = tid;
            } else {
                imp::ExitDeleteThread();
            }
            ahx_set_vol(0x3fff);
            *sbuff.add(1) = mod_buffer_ptr() as u32;
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_LOADSONG {
            if (*irx_state()).playing != 0 {
                let _ = rpc_pause(sbuff);
            }
            ahx_reset_play_thread();
            let nsubs = player_load_song_buffer(mod_buffer_ptr(), *sbuff as i32);
            *sbuff.add(1) = nsubs as u32;
            {
                let sema = Sema::from_id((*irx_state()).transfer_sema);
                let _ = sema.wait();
                core::mem::forget(sema);
            }
            ahx_clear_sound_buffers();
            let _ = player_init_subsong(0);
            let _ = rpc_play(sbuff);
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_PLAY {
            return rpc_play(sbuff);
        }
        if funcno as u32 == CMD_PAUSE {
            return rpc_pause(sbuff);
        }
        if funcno as u32 == CMD_QUIT {
            let st = irx_state();
            let _ = sceSdSetTransCallback(1, None);
            let _ = sceSdBlockTrans(1, SD_TRANS_STOP, core::ptr::null_mut(), 0, core::ptr::null_mut());
            let _ = imp::TerminateThread((*st).play_tid);
            let _ = imp::DeleteThread((*st).play_tid);
            let _ = imp::DeleteSema((*st).transfer_sema);
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_SETVOLUME {
            // Upstream reads sbuff[1] here (not sbuff[0]).
            (*irx_state()).spu2_volume = ((0x3fffu32 * (*sbuff.add(1) as u16 as u32)) / 100) as u16;
            let v = (*irx_state()).spu2_volume;
            ahx_set_vol(v);
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_SETBOOST {
            (*irx_state()).boost_val = *sbuff as i32;
            player_set_boost((*irx_state()).boost_val);
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_OVERSAMPLE {
            let st = irx_state();
            (*st).oversample_enabled = if (*st).oversample_enabled != 0 { 0 } else { 1 };
            let en = (*st).oversample_enabled;
            player_set_oversampling(en);
            return sbuff as *mut c_void;
        }
        if funcno as u32 == CMD_SUBSONG {
            let _ = player_init_subsong(*sbuff as i32);
            return sbuff as *mut c_void;
        }
    }
    core::ptr::null_mut()
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let _ = imp::FlushDcache();
        let _ = imp::CpuEnableIntr();
        let _ = prussia_iop_kernel::intr::enable(40); // SPU2 DMA irq
        let tparam = IopThread {
            attr: prussia_iop_kernel::thread::TH_C,
            option: 0,
            func: setup_thread as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        let th = imp::CreateThread(&tparam as *const IopThread as *mut c_void);
        if th > 0 {
            let _ = StartThread(th, core::ptr::null_mut());
            return MODULE_RESIDENT_END;
        }
    }
    MODULE_NO_RESIDENT_END
}
