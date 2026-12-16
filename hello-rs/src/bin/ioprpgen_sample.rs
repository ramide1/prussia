//! Port of ps2sdk `ee/ioprpgen/samples/ioprpgen_sample.c`:
//! generate an IOPRP image at runtime (IGREETING/SIFINIT/
//! TIMEMANI/THREADMAN from `hello-rs/assets/*.irx`; see
//! `PROVENANCE.txt`) and reboot the IOP with it.
//!
//! Deviations (observability/environment only): EEOut prints
//! replace `scr_printf`, the output buffer is a static
//! 128 KiB BSS array instead of `memalign`, the reboot goes
//! through `prussia_sif::bootstrap::iop_reboot` (the SBV
//! rom1-staging path) instead of `SifIopRebootBuffer`, and
//! the program exits instead of `SleepThread()`-ing forever.
//! On PCSX2 HLE the reboot never completes (`SifIopReset`
//! does not reboot the IOP there), so `iop_reboot` returns
//! false after its bounded wait — expected on this env.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_sif::ioprpgen::{
    ioprpgen_setup_membuf, ioprpgen_write_ioprp, IoprpgenCtx, IoprpgenEntry,
    IoprpgenMemwriteCtx,
};

#[repr(align(64))]
struct AlignedBuf([u8; 128 * 1024]);

static mut IOPRP_BUF: AlignedBuf = AlignedBuf([0; 128 * 1024]);

static IGREETING: &[u8] = include_bytes!("../../assets/igreeting.irx");
static SIFINIT: &[u8] = include_bytes!("../../assets/sifinit.irx");
static TIMEMANI: &[u8] = include_bytes!("../../assets/timemani.irx");
static THREADMAN: &[u8] = include_bytes!("../../assets/threadman.irx");

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[ioprpgen] Preparing IOPRP image");

    let entries: [IoprpgenEntry; 4] = [
        IoprpgenEntry { name: "IGREETING", data: IGREETING },
        IoprpgenEntry { name: "SIFINIT", data: SIFINIT },
        IoprpgenEntry { name: "TIMEMANI", data: TIMEMANI },
        IoprpgenEntry { name: "THREADMAN", data: THREADMAN },
    ];

    let buf = unsafe { &mut *core::ptr::addr_of_mut!(IOPRP_BUF) };
    let mut ctx = IoprpgenCtx {
        write_cb: |_, _, _, _| 0,
        write_cb_userdata: core::ptr::null_mut(),
    };
    let mut memwrite_ctx = IoprpgenMemwriteCtx {
        write_ptr: core::ptr::null_mut(),
        write_ptr_size: 0,
        write_ptr_curpos: 0,
    };

    ioprpgen_setup_membuf(&mut ctx, &mut memwrite_ctx, None);
    let sz = ioprpgen_write_ioprp(&ctx, &entries);
    if sz == 0 {
        let _ = writeln!(out, "[ioprpgen] Error getting size of IOPRP image");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[ioprpgen] image size = {}", sz);
    if (sz as usize) > buf.0.len() {
        let _ = writeln!(out, "[ioprpgen] Error: image exceeds static buffer");
        prussia_kernel::exit(0);
    }

    ioprpgen_setup_membuf(&mut ctx, &mut memwrite_ctx, Some(&mut buf.0[..sz as usize]));
    let sz2 = ioprpgen_write_ioprp(&ctx, &entries);
    if sz != sz2 {
        let _ = writeln!(out, "[ioprpgen] Error generating IOPRP image ({} != {})", sz, sz2);
        prussia_kernel::exit(0);
    }
    let mut sum: u32 = 0;
    for i in 0..sz as usize {
        sum = sum.wrapping_add(buf.0[i] as u32);
    }
    let mut first_name = [0u8; 10];
    first_name.copy_from_slice(&buf.0[0..10]);
    let _ = writeln!(
        out,
        "[ioprpgen] generated ok: first={:?} sum=0x{:08x}",
        core::str::from_utf8(&first_name),
        sum
    );

    prussia_kernel::sync_dcache(buf.0.as_ptr(), unsafe { buf.0.as_ptr().add(sz as usize) });
    let ok = prussia_sif::bootstrap::iop_reboot(&buf.0[..sz as usize]);
    if ok {
        let _ = writeln!(out, "[ioprpgen] Successfully rebooted IOP with IOPRP image!");
    } else {
        let _ = writeln!(out, "[ioprpgen] reboot returned false (expected on PCSX2 HLE)");
    }
    prussia_kernel::exit(0);
}
