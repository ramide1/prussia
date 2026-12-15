//! Port of ps2sdk `ee/rpc/audsrv/samples/playcdda`: play
//! CDDA track 4 with a stop callback, poll position until
//! the track ends, quit.
//!
//! Deviations: loads our Rust `audsrv-rs.irx`; on PCSX2
//! `-elf` init fails typed and the sample exits with the
//! upstream failure lines. The poll loop is bounded (no
//! disc / no callback on PCSX2 would spin forever; upstream
//! relies on the callback or `get_cdpos()==0` break). Real
//! CDDA playback is HW+disc evidence.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_audsrv::Audsrv;

fn cdda_stopped(_arg: *mut core::ffi::c_void) -> i32 {
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(TRACK_ENDED_INT), 1);
    }
    0
}

static mut TRACK_ENDED_INT: i32 = 0;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[playcdda] sample: kicking IRXs");
    match prussia_sif::bootstrap::load_module("rom0:LIBSD", &[]) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playcdda] libsd loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playcdda] libsd loadmodule err {:?}", e);
        }
    }
    let _ = writeln!(out, "[playcdda] sample: loading audsrv");
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/audsrv-rs.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[playcdda] audsrv loadmodule {} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[playcdda] audsrv loadmodule err {:?}", e);
        }
    }

    let mut srv = match Audsrv::init() {
        Ok(s) => s,
        Err(e) => {
            let _ = writeln!(out, "[playcdda] sample: failed to initialize audsrv ({:?})", e);
            prussia_kernel::exit(1);
        }
    };

    let _ = writeln!(out, "[playcdda] setting callback");
    srv.on_cdda_stop(Some(cdda_stopped), core::ptr::null_mut());

    let track = 4;
    let _ = writeln!(out, "[playcdda] playing track {}", track);
    match srv.play_cd(track) {
        Ok(v) => {
            let _ = writeln!(out, "[playcdda] play_cd ret={}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[playcdda] play_cd err {:?}", e);
        }
    }

    let mut lastpos = 0;
    let mut polls = 0u32;
    loop {
        let ended = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(TRACK_ENDED_INT)) };
        if ended != 0 {
            break;
        }
        match srv.get_cdpos() {
            Ok(0) | Err(_) => {
                let _ = writeln!(out, "[playcdda] -- track ended before semaphore --");
                break;
            }
            Ok(_) => {}
        }
        if let Ok(pos) = srv.get_trackpos() {
            if lastpos != pos && pos > 0 {
                let _ = writeln!(
                    out,
                    "[playcdda] Track {:02}: {:02}:{:02}:{:02}",
                    track,
                    pos / (75 * 60),
                    (pos / 75) % 60,
                    pos % 75
                );
                lastpos = pos;
            }
        }
        polls += 1;
        if polls > 100_000 {
            let _ = writeln!(out, "[playcdda] poll bound reached (no disc/callback)");
            break;
        }
    }

    let _ = writeln!(out, "[playcdda] track ended");
    let _ = srv.quit();
    let _ = writeln!(out, "[playcdda] sample: ended");
    prussia_kernel::exit(0);
}
