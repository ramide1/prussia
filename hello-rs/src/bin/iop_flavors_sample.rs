//! Rust IOP flavor sample: load every upstream flavor `.irx`
//! built from a shared Prussia crate source (`atad`/`ata_bd`,
//! `apa` ×6, `pfs` ×3, `rmmanx`, `smap-netman`) and report the
//! loader result for each. Like the other IOP load samples, this
//! proves packaging/loading (`modres` per module return); PCSX2
//! `-elf` never executes late-loaded module entry points.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_flavors] start");

    for (tag, bytes) in [
        ("atad", include_bytes!("../../assets/atad-rs.irx").as_slice()),
        ("ata_bd", include_bytes!("../../assets/ata_bd-rs.irx").as_slice()),
        ("apa", include_bytes!("../../assets/apa-rs.irx").as_slice()),
        ("apa-bdm", include_bytes!("../../assets/apa-bdm-rs.irx").as_slice()),
        ("apa-osd", include_bytes!("../../assets/apa-osd-rs.irx").as_slice()),
        ("apa-xosd", include_bytes!("../../assets/apa-xosd-rs.irx").as_slice()),
        ("apa-iomanx", include_bytes!("../../assets/apa-iomanx-rs.irx").as_slice()),
        ("apa-gpt", include_bytes!("../../assets/apa-gpt-rs.irx").as_slice()),
        ("pfs", include_bytes!("../../assets/pfs-rs.irx").as_slice()),
        ("pfs-osd", include_bytes!("../../assets/pfs-osd-rs.irx").as_slice()),
        ("pfs-xosd", include_bytes!("../../assets/pfs-xosd-rs.irx").as_slice()),
        ("rmmanx", include_bytes!("../../assets/rmmanx-rs.irx").as_slice()),
        ("smap-netman", include_bytes!("../../assets/smap-netman-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_flavors] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_flavors] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_flavors] OK");
    prussia_kernel::exit(0);
}