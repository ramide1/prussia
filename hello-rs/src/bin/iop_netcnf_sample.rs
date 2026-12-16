//! Rust IOP netcnf sample: load `cdvdman-rs.irx` (netcnf
//! reads the console iLink ID via `sceCdRI` for its XOR
//! attach files), then `netcnf-rs.irx` (NET_configuration:
//! entry CRUD over mc:/pfs: config indexes, env parser and
//! serializer), then `netcnfif-rs.irx` (EE RPC front-end,
//! SID 0x80001101, importing the netcnf exports). On PCSX2
//! `-elf` module entries never execute, so loads must
//! succeed and the typed result is the evidence; a real
//! config round-trip needs mc0:/pfs media plus the icon
//! assets named at load time and is HW-pending (see
//! prussia_iop_netcnf crate docs).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[iop_netcnf] start");

    for (tag, bytes) in [
        ("cdvdman", include_bytes!("../../assets/cdvdman-rs.irx").as_slice()),
        ("netcnf", include_bytes!("../../assets/netcnf-rs.irx").as_slice()),
        (
            "netcnfif",
            include_bytes!("../../assets/netcnfif-rs.irx").as_slice(),
        ),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[iop_netcnf] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[iop_netcnf] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "[iop_netcnf] OK");
    prussia_kernel::exit(0);
}
