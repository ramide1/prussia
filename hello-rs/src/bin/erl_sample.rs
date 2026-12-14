//! ERL loader sample: loads the relocatable test module
//! (`hello-rs/assets/test.erl`, hand-written MIPS assembly — see
//! `prussia_erl/README.md`), resolves its symbols, calls them,
//! and checks typed errors for bad images and missing symbols.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate alloc;
extern crate panic_halt;

use prussia_erl::{ErlError, Erloader};

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

/// Host data symbol the test ERL reads via HI16/LO16 relocs.
#[no_mangle]
pub static erl_host_value: i32 = 42;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[erl] start");

    let mut loader = Erloader::new();
    loader.add_global_symbol(
        "erl_host_value",
        core::ptr::addr_of!(erl_host_value) as u32,
    );

    let image = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/test.erl"));
    let id = match loader.load(image) {
        Ok(id) => id,
        Err(e) => {
            let _ = writeln!(out, "[erl] load failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(
        out,
        "[erl] loaded id={} base=0x{:x} size={}",
        id,
        loader.module_base(id).unwrap_or(0),
        loader.module_size(id).unwrap_or(0)
    );

    let mut ok = true;

    // erl_test_add(19, 23) == 42 (plain internal function).
    match loader.module_symbol(id, "erl_test_add") {
        Ok(addr) => {
            let f: extern "C" fn(i32, i32) -> i32 = unsafe { core::mem::transmute(addr) };
            let r = f(19, 23);
            let _ = writeln!(out, "[erl] erl_test_add(19,23) = {}", r);
            ok &= r == 42;
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] erl_test_add lookup failed: {:?}", e);
            ok = false;
        }
    }

    // erl_test_get() == 41 (HI16/LO16 against the .data object).
    match loader.module_symbol(id, "erl_test_get") {
        Ok(addr) => {
            let f: extern "C" fn() -> i32 = unsafe { core::mem::transmute(addr) };
            let r = f();
            let _ = writeln!(out, "[erl] erl_test_get() = {}", r);
            ok &= r == 41;
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] erl_test_get lookup failed: {:?}", e);
            ok = false;
        }
    }

    // erl_test_get_host() == 42 (external host data via HI16/LO16).
    // NOTE: an outbound jal/jalr from ERL code back into the host
    // hangs PCSX2's EE recompiler (verified during development;
    // R_MIPS_26 words are still relocated correctly, checked by
    // dumping the relocated jal word). Data references exercise
    // the same external resolution without the call.
    match loader.module_symbol(id, "erl_test_get_host") {
        Ok(addr) => {
            let f: extern "C" fn() -> i32 = unsafe { core::mem::transmute(addr) };
            let r = f();
            let _ = writeln!(out, "[erl] erl_test_get_host() = {}", r);
            ok &= r == 42;
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] erl_test_get_host lookup failed: {:?}", e);
            ok = false;
        }
    }

    // Missing symbol: typed error, no crash.
    match loader.find_symbol("erl_missing") {
        Ok(addr) => {
            let _ = writeln!(out, "[erl] missing symbol unexpectedly at 0x{:x}", addr);
            ok = false;
        }
        Err(ErlError::UnresolvedSymbol { len, .. }) => {
            let _ = writeln!(out, "[erl] missing symbol -> UnresolvedSymbol len={}", len);
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] missing symbol wrong error: {:?}", e);
            ok = false;
        }
    }

    // Bad image: typed error, no crash.
    match loader.load(b"this is not an ELF image at all........") {
        Ok(_) => {
            let _ = writeln!(out, "[erl] bad image unexpectedly loaded");
            ok = false;
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] bad image -> {:?}", e);
        }
    }

    // Unload recycles the module; its symbols stop resolving.
    match loader.unload(id) {
        Ok(()) => {}
        Err(e) => {
            let _ = writeln!(out, "[erl] unload failed: {:?}", e);
            ok = false;
        }
    }
    match loader.find_symbol("erl_test_add") {
        Ok(addr) => {
            let _ = writeln!(out, "[erl] symbol survived unload at 0x{:x}", addr);
            ok = false;
        }
        Err(ErlError::UnresolvedSymbol { .. }) => {
            let _ = writeln!(out, "[erl] unload ok, symbol gone");
        }
        Err(e) => {
            let _ = writeln!(out, "[erl] post-unload wrong error: {:?}", e);
            ok = false;
        }
    }

    if ok {
        let _ = writeln!(out, "[erl] OK");
        prussia_kernel::exit(0);
    } else {
        let _ = writeln!(out, "[erl] FAIL");
        prussia_kernel::exit(1);
    }
}
