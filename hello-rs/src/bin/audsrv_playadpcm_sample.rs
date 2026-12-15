//! Port of ps2sdk `ee/rpc/audsrv/samples/playadpcm`: load
//! LIBSD + audsrv, init, upload an ADPCM sample and play it
//! on a free channel at max volume, then spin (upstream
//! `while(1)` after "sample played..").
//!
//! Deviations: the sample data is a generated 16 KiB buffer
//! (upstream reads `host:evillaugh.adp`; no host fs on
//! PCSX2 `-elf`, and audible output is HW-only evidence).
//! Loads our Rust `audsrv-rs.irx` instead of `host:audsrv.irx`.
//! On PCSX2 init fails typed (module entries never execute)
//! and the sample prints the upstream failure lines, then
//! exits instead of spinning.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_audsrv::{Adpcm, Audsrv, MAX_VOLUME};

fn load_chain(out: &mut prussia_debug::EEOut) {
    let _ = writeln!(out, "[playadpcm] sample: kicking IRXs");
    match prussia_sif::bootstrap::load_module("rom0:LIBSD", &[]) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playadpcm] libsd loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playadpcm] libsd loadmodule err {:?}", e);
        }
    }
    let _ = writeln!(out, "[playadpcm] sample: loading audsrv");
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/audsrv-rs.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playadpcm] audsrv loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playadpcm] audsrv loadmodule err {:?}", e);
        }
    }
}

static mut DATA: [u8; 16384] = [0; 16384];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    load_chain(&mut out);

    let mut srv = match Audsrv::init() {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[playadpcm] sample: failed to initialize audsrv ({:?})", e);
            prussia_kernel::exit(1);
        }
    };

    // Synthetic ADPCM payload (upstream: host:evillaugh.adp).
    {
        let data = unsafe { &mut *core::ptr::addr_of_mut!(DATA) };
        for (i, b) in data.iter_mut().enumerate() {
            *b = ((i * 37) ^ (i >> 3)) as u8;
        }
    }
    let data: &[u8] = unsafe { &*core::ptr::addr_of!(DATA) };

    let _ = writeln!(out, "[playadpcm] playing sample..");
    let _ = srv.adpcm_init();
    let _ = srv.set_volume(MAX_VOLUME);
    let mut sample = Adpcm::default();
    match srv.load_adpcm(&mut sample, data) {
        Ok(ret) => {
            let _ = writeln!(out, "[playadpcm] load_adpcm ret={} pitch={} channels={} size={}", ret, sample.pitch, sample.channels, sample.size);
        }
        Err(e) => {
            let _ = writeln!(out, "[playadpcm] load_adpcm err {:?}", e);
        }
    }
    match srv.ch_play_adpcm(-1, &sample) {
        Ok(ch) => {
            let _ = writeln!(out, "[playadpcm] ch_play_adpcm channel={}", ch);
            let _ = srv.adpcm_set_volume_and_pan(ch, MAX_VOLUME, 0);
        }
        Err(e) => {
            let _ = writeln!(out, "[playadpcm] ch_play_adpcm err {:?}", e);
        }
    }
    let _ = writeln!(out, "[playadpcm] sample played..");
    let _ = srv.quit();
    // Upstream spins forever here; bounded exit for verification.
    prussia_kernel::exit(0);
}
