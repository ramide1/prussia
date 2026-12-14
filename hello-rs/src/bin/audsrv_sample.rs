//! audsrv sample (port of ps2sdk `playwav` flow): load
//! `rom0:LIBSD` + embedded `audsrv.irx`, init audsrv, set
//! 22050 Hz / 16-bit / stereo, stream a generated 1-second
//! sine tone in chunks with `wait_audio`, then quit. Also
//! exercises the SDR batch primitive after LIBSD loads.
//! Audio output itself is not observable headless; success is
//! init/format/play returning without hang (see spec).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_audsrv::{Audsrv, Fmt};
use prussia_sdr::{batch_op, Sdr, SdrBatch};

static mut TONE: [u8; 22050 * 4] = [0; 22050 * 4];

fn sin_approx(x: f32) -> f32 {
    // Taylor sine on [-pi, pi] (as in vu1_sample's sin_cos).
    let x2 = x * x;
    x * (1.0 + x2 * (-1.0 / 6.0 + x2 * (1.0 / 120.0 + x2 * (-1.0 / 5040.0 + x2 * (1.0 / 362880.0)))))
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[audsrv] start");

    match prussia_sif::bootstrap::load_module("rom0:LIBSD", &[]) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[audsrv] LIBSD loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[audsrv] LIBSD load err {:?}", e);
        }
    }
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/audsrv.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[audsrv] audsrv.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[audsrv] audsrv.irx load err {:?}", e);
        }
    }

    // SDR batch smoke test (sdrdrv registers via LIBSD on HW;
    // on PCSX2 -elf the bind may fail typed -- either is fine).
    match Sdr::init() {
        Ok(mut sdr) => {
            let batches = [
                SdrBatch { func: batch_op::SET_PARAM, entry: 0x00, value: 0x3fff },
                SdrBatch { func: batch_op::SET_PARAM, entry: 0x01, value: 0x3fff },
                SdrBatch { func: batch_op::GET_PARAM, entry: 0x00, value: 0 },
            ];
            match sdr.proc_batch(&batches, None) {
                Ok((count, results)) => {
                    let _ = writeln!(out, "[audsrv] batch count={} voll={} (0x{:x})", count, results[2], results[2]);
                }
                Err(e) => {
                    let _ = writeln!(out, "[audsrv] batch err {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[audsrv] sdr init err {:?}", e);
        }
    }

    match Audsrv::init() {
        Ok(mut srv) => {
            let fmt = Fmt { freq: 22050, bits: 16, channels: 2 };
            match srv.set_format(&fmt) {
                Ok(v) => {
                    let _ = writeln!(out, "[audsrv] set_format ret={} err={} ({})", v, srv.get_error(), srv.error_string());
                }
                Err(e) => {
                    let _ = writeln!(out, "[audsrv] set_format err {:?}", e);
                }
            }
            let _ = srv.set_volume(75);
            // 1s of 440 Hz sine, 16-bit stereo.
            {
                let tone = unsafe { &mut *core::ptr::addr_of_mut!(TONE) };
                let mut phase: f32 = 0.0;
                let step = 2.0 * core::f32::consts::PI * 440.0 / 22050.0;
                for i in 0..22050 {
                    let s = (sin_approx(phase) * 12000.0) as i16;
                    phase += step;
                    if phase > core::f32::consts::PI * 2.0 {
                        phase -= core::f32::consts::PI * 2.0;
                    }
                    tone[i * 4..i * 4 + 2].copy_from_slice(&s.to_ne_bytes());
                    tone[i * 4 + 2..i * 4 + 4].copy_from_slice(&s.to_ne_bytes());
                }
            }
            let tone = unsafe { &*core::ptr::addr_of!(TONE) };
            let mut sent_total = 0usize;
            for chunk in tone.chunks(4096) {
                match srv.wait_audio(chunk.len() as i32) {
                    Ok(_) => {}
                    Err(e) => {
                        let _ = writeln!(out, "[audsrv] wait_audio err {:?}", e);
                        break;
                    }
                }
                match srv.play_audio(chunk) {
                    Ok(sent) => {
                        sent_total += sent;
                    }
                    Err(e) => {
                        let _ = writeln!(out, "[audsrv] play_audio err {:?}", e);
                        break;
                    }
                }
            }
            let _ = writeln!(out, "[audsrv] played {} bytes err={}", sent_total, srv.get_error());
            let _ = srv.stop_audio();
            let _ = srv.quit();
        }
        Err(e) => {
            let _ = writeln!(out, "[audsrv] init err {:?}", e);
        }
    }

    let _ = writeln!(out, "[audsrv] OK");
    prussia_kernel::exit(0);
}
