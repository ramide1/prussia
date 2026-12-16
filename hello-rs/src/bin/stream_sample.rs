//! Port of ps2sdk `ee/rpc/ps2snd/samples/stream`: load LIBSD
//! + ps2snd, init libsd, set master volumes on both cores,
//! open a stereo ADPCM stream (voices 22/23, SPU buffers at
//! 0x6000, 1024-block chunks, close-at-end), and play it.
//!
//! Deviations: loads use embedded Rust assets instead of
//! `host:` modules; the final `SleepThread()` forever is a
//! finite sleep loop. On PCSX2 `-elf` the loaded entries do
//! not execute, so libsd init fails with a typed error
//! (upstream prints "Failed to start LibSD" and sleeps).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

/// `SD_PARAM_MVOLL` (`libsd-common.h`): `(0x09 << 8) | 0x80`;
/// the core number rides in bit 0 (`core | SD_PARAM_*`).
const SD_PARAM_MVOLL: i32 = (0x09 << 8) | 0x80;
/// `SD_PARAM_MVOLR`.
const SD_PARAM_MVOLR: i32 = (0x0a << 8) | 0x80;
/// `SD_VOICE(core, v)` = `core | (v << 1)`.
const fn sd_voice(core: i32, v: i32) -> u32 {
    (core | (v << 1)) as u32
}
/// `STREAM_STEREO` (ps2snd.h).
const STREAM_STEREO: u32 = 1;
/// `STREAM_END_CLOSE` (ps2snd.h).
const STREAM_END_CLOSE: u32 = 0;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[stream] start");

    for (tag, bytes) in [
        ("libsd", include_bytes!("../../assets/libsd-rs.irx").as_slice()),
        ("ps2snd", include_bytes!("../../assets/ps2snd-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[stream] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[stream] {}.irx load err {:?}", tag, e);
            }
        }
    }

    // sceSdInit(0) equivalent (remote init + core init via
    // the SD batch path in prussia_sdr).
    let mut sd = match prussia_sdr::Sdr::init() {
        Ok(sd) => sd,
        Err(e) => {
            let _ = writeln!(out, "Failed to start LibSD: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let _ = writeln!(out, "[stream] LibSD started");

    // Setup master volumes for both cores.
    for core in [0i32, 1] {
        sd.set_param(core | SD_PARAM_MVOLL, 0x3fff);
        sd.set_param(core | SD_PARAM_MVOLR, 0x3fff);
    }

    let mut snd = match prussia_ps2snd::Ps2Snd::init(0) {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[stream] ps2snd init failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let voices = sd_voice(0, 22) | (sd_voice(0, 23) << 16);
    match snd.stream_open(
        "host:stream.adpcm",
        voices,
        STREAM_STEREO | STREAM_END_CLOSE,
        0x6000,
        1024,
    ) {
        Ok(_) => {
            let _ = writeln!(out, "[stream] stream opened, playing");
            match snd.stream_play() {
                Ok(r) => {
                    let _ = writeln!(out, "[stream] stream_play={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[stream] stream_play err {:?}", e);
                }
            }
            // Upstream sleeps forever while the stream plays.
            for _ in 0..600 {
                let _ = prussia_kernel::thread::sleep_current();
            }
        }
        Err(e) => {
            let _ = writeln!(out, "Failed to open stream: {:?}", e);
        }
    }
    let _ = writeln!(out, "[stream] OK");
    prussia_kernel::exit(0);
}
