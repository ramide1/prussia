//! Port of ps2sdk `ee/rpc/audsrv/samples/playwav2`: stream
//! a 22050 Hz WAV with the fill-buffer callback + semaphore
//! flow control (`audsrv_on_fillbuf`, 2048-byte chunks,
//! stop after 512 chunks).
//!
//! Deviations: the WAV source is a generated in-memory tone
//! (upstream reads `host:song_22k.wav` from offset 0x30; no
//! host fs on PCSX2 `-elf`); loads our Rust
//! `audsrv-rs.irx`. On PCSX2 init fails typed and the
//! sample exits with the upstream failure lines; the
//! callback/semaphore streaming path is HW evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_audsrv::{Audsrv, Fmt, MAX_VOLUME};
use prussia_kernel::sema::{Sema, SemaConfig};

static mut TONE: [u8; 2048 * 4] = [0; 2048 * 4];
static mut FILL_SEMA: i32 = -1;

fn fillbuffer(arg: *mut core::ffi::c_void) -> i32 {
    // arg carries the semaphore id (upstream passes it as
    // `(void*)fillbuffer_sema`).
    let sema_id = arg as i32;
    if sema_id >= 0 {
        // SAFETY: id is the live fill semaphore created in
        // main; forget the wrapper so drop doesn't delete it.
        let sema = unsafe { Sema::from_id(sema_id) };
        let _ = sema.signal();
        core::mem::forget(sema);
    }
    0
}

fn sin_approx(x: f32) -> f32 {
    let x2 = x * x;
    x * (1.0 + x2 * (-1.0 / 6.0 + x2 * (1.0 / 120.0 + x2 * (-1.0 / 5040.0 + x2 * (1.0 / 362880.0)))))
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[playwav2] sample: kicking IRXs");
    match prussia_sif::bootstrap::load_module("rom0:LIBSD", &[]) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playwav2] libsd loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playwav2] libsd loadmodule err {:?}", e);
        }
    }
    let _ = writeln!(out, "[playwav2] sample: loading audsrv");
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/audsrv-rs.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playwav2] audsrv loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playwav2] audsrv loadmodule err {:?}", e);
        }
    }

    let mut srv = match Audsrv::init() {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[playwav2] sample: failed to initialize audsrv ({:?})", e);
            prussia_kernel::exit(1);
        }
    };

    let fmt = Fmt { freq: 22050, bits: 16, channels: 2 };
    match srv.set_format(&fmt) {
        Ok(v) => {
            let _ = writeln!(out, "[playwav2] set format returned {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[playwav2] set format err {:?}", e);
        }
    }
    let _ = writeln!(out, "[playwav2] audsrv returned error string: {}", srv.error_string());
    let _ = srv.set_volume(MAX_VOLUME);

    // Fill-buffer semaphore (init 0, max 1), as upstream.
    let sema = match Sema::create(SemaConfig::new(1, 0)) {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[playwav2] CreateSema err {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let sema_id = sema.id();
    unsafe {
        FILL_SEMA = sema_id;
    }

    if let Err(e) = srv.on_fillbuf(2048, Some(fillbuffer), sema_id as *mut core::ffi::c_void) {
        let _ = writeln!(out, "[playwav2] audsrv_on_fillbuf failed with err {:?}", e);
        let _ = writeln!(out, "[playwav2] sample: stopping audsrv");
        let _ = srv.quit();
        prussia_kernel::exit(1);
    }

    // Generated tone source (upstream: host:song_22k.wav,
    // packets fetched from offset 0x30 in 2048-byte chunks).
    {
        let tone = unsafe { &mut *core::ptr::addr_of_mut!(TONE) };
        let mut phase: f32 = 0.0;
        let step = 2.0 * core::f32::consts::PI * 440.0 / 22050.0;
        for i in 0..2048 {
            let s = (sin_approx(phase) * 12000.0) as i16;
            phase += step;
            if phase > core::f32::consts::PI * 2.0 {
                phase -= core::f32::consts::PI * 2.0;
            }
            tone[i * 4..i * 4 + 2].copy_from_slice(&s.to_ne_bytes());
            tone[i * 4 + 2..i * 4 + 4].copy_from_slice(&s.to_ne_bytes());
        }
    }

    let _ = writeln!(out, "[playwav2] starting play loop");
    let mut played: i32 = 0;
    let mut bytes: i32 = 0;
    // Bounded version of upstream's loop (512 chunks max,
    // stop earlier when the source would be exhausted:
    // we cycle the generated chunk, stopping at the same
    // 512-chunk bound upstream breaks at).
    loop {
        let chunk: &[u8] = unsafe { &*core::ptr::addr_of!(TONE) };
        match sema.wait() {
            Ok(_) => {}
            Err(e) => {
                let _ = writeln!(out, "[playwav2] WaitSema err {:?}", e);
                break;
            }
        }
        if let Err(e) = srv.play_audio(chunk) {
            let _ = writeln!(out, "[playwav2] play_audio err {:?}", e);
            break;
        }
        played += 1;
        bytes += chunk.len() as i32;
        if played % 8 == 0 {
            let _ = writeln!(out, "[playwav2] {} bytes sent..", bytes);
        }
        if played == 512 {
            break;
        }
        // The callback only fires when the IOP needs data;
        // on PCSX2/HLE-less runs wait() above can block, so
        // the loop is also bounded by the semaphore wait
        // succeeding — HW evidence for the streaming path.
        if played >= 512 {
            break;
        }
    }

    let _ = writeln!(out, "[playwav2] sample: stopping audsrv");
    let _ = srv.quit();
    let _ = writeln!(out, "[playwav2] sample: ended");
    prussia_kernel::exit(0);
}
