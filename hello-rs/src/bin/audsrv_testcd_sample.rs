//! Port of ps2sdk `ee/rpc/audsrv/samples/testcd`: list disc
//! tracks with sector offsets and lengths from
//! `audsrv_get_numtracks`/`get_track_offset`.
//!
//! Deviations: loads our Rust `audsrv-rs.irx`; on PCSX2
//! `-elf` init fails typed and the sample exits with the
//! upstream failure lines. Track listing is HW+disc
//! evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_audsrv::Audsrv;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[testcd] sample: kicking IRXs");
    match prussia_sif::bootstrap::load_module("rom0:LIBSD", &[]) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[testcd] libsd loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[testcd] libsd loadmodule err {:?}", e);
        }
    }
    let _ = writeln!(out, "[testcd] sample: loading audsrv");
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/audsrv-rs.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[testcd] audsrv loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[testcd] audsrv loadmodule err {:?}", e);
        }
    }

    let mut srv = match Audsrv::init() {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[testcd] sample: failed to initialize audsrv ({:?})", e);
            prussia_kernel::exit(1);
        }
    };

    let n = srv.get_numtracks().unwrap_or(-1);
    let _ = writeln!(out, "[testcd] There are {} tracks on this disc", n);

    let mut lastpos = 0;
    for track in 0..=n {
        let pos = srv.get_track_offset(track).unwrap_or(0);
        if track > 0 {
            let length = pos - lastpos;
            let _ = writeln!(
                out,
                "[testcd] Track {:02}: sector 0x{:x}, length: {:02}:{:02}:{:02}",
                track,
                pos,
                length / (75 * 60),
                (length / 75) % 60,
                length % 75
            );
        }
        lastpos = pos;
    }

    let _ = srv.quit();
    let _ = writeln!(out, "[testcd] sample: ended");
    prussia_kernel::exit(0);
}
