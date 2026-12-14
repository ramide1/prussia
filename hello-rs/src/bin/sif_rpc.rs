#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_sif::bootstrap;
use prussia_sif::rpc;

static TESTMOD: &[u8] = include_bytes!("../../assets/prussietest.irx");

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[sif_rpc] start, irx {} bytes", TESTMOD.len());

    match rpc::init() {
        Ok(()) => {
            let _ = writeln!(out, "[sif_rpc] rpc init OK, iop_alive={}", bootstrap::iop_is_alive());
        }
        Err(e) => {
            let _ = writeln!(out, "[sif_rpc] rpc init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    }

    // Full bootstrap flow: iopheap alloc (RPC call), DMA the image to IOP,
    // loadfile load+start (RPC call). Both IOP servers answer binds/calls.
    let (result, modres) = match bootstrap::exec_module_buffer(TESTMOD, b"") {
        Ok(r) => {
            let _ = writeln!(out, "[sif_rpc] exec module result={} modres={}", r.0, r.1);
            r
        }
        Err(e) => {
            let _ = writeln!(out, "[sif_rpc] exec module failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };

    // Direct IOP heap round-trip as an additional RPC call check.
    match bootstrap::alloc_iop_heap(4096) {
        Ok(addr) => {
            let _ = writeln!(out, "[sif_rpc] iop heap alloc addr=0x{:x}", addr);
            match bootstrap::free_iop_heap(addr) {
                Ok(r) => {
                    let _ = writeln!(out, "[sif_rpc] iop heap free result={}", r);
                }
                Err(e) => {
                    let _ = writeln!(out, "[sif_rpc] iop heap free err: {:?}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[sif_rpc] iop heap alloc err: {:?}", e);
        }
    }

    match bootstrap::stop_module(result, b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[sif_rpc] stop result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[sif_rpc] stop err: {:?}", e);
        }
    }
    match bootstrap::unload_module(result) {
        Ok(r) => {
            let _ = writeln!(out, "[sif_rpc] unload result={}", r);
        }
        Err(e) => {
            let _ = writeln!(out, "[sif_rpc] unload err: {:?}", e);
        }
    }
    let _ = modres;
    let _ = writeln!(out, "[sif_rpc] OK");
    prussia_kernel::exit(0);
}
