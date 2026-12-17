//! `S147NETB` IOP module (ps2sdk `iop/arcade/s147netb` port, v2.2):
//! System 147 network boot manager. Probes USB memory through
//! `atfile19:usb-probe`, checks for the network modules on
//! `atfile10:`, then loads and starts `inet.irx`, `an986.irx` and
//! `s147http.irx` via `LoadStartModule`. No export table (upstream has
//! none).
//!
//! Transliteration of `s147netb.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{io_close, io_open, io_read, DelayThread, Kprintf};
use prussia_iop_rt::imports::LoadStartModule;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("S147NETB", 2, 2);

/// `O_RDONLY`.
const O_RDONLY: i32 = 0x0001;

// Format strings reused at several call sites are materialized inside
// non-inlined functions: a merged constant otherwise gets one HI16 and
// several LO16 relocations, which srxfixup's IRX1 mode rejects.

#[inline(never)]
fn fmt_not_found() -> *const u8 {
    core::hint::black_box(b"s147netb.irx: Could not find \"%s\"\n\0".as_ptr())
}

#[inline(never)]
fn fmt_found() -> *const u8 {
    core::hint::black_box(b"s147netb.irx: \"%s\" is found\n\0".as_ptr())
}

#[inline(never)]
fn fmt_loadstart() -> *const u8 {
    core::hint::black_box(b"s147netb.irx: LoadStartModule \"%s\" (%d)\n\0".as_ptr())
}

/// The three network modules, each used twice (presence check and load).
static NET_PATHS: [&[u8]; 3] = [
    b"atfile10:inet.irx\0",
    b"atfile10:an986.irx\0",
    b"atfile10:s147http.irx\0",
];

#[inline(never)]
fn net_path(i: usize) -> *const u8 {
    core::hint::black_box(NET_PATHS[i].as_ptr())
}

/// Open `path` read-only (prints the upstream error when it fails and
/// returns the (negative) descriptor).
unsafe fn open_check(path: *const u8) -> i32 {
    let fd = io_open(path, O_RDONLY);
    if fd < 0 {
        Kprintf(fmt_not_found(), path);
    }
    fd
}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(_ac: i32, _av: *mut *mut u8) -> i32 {
    unsafe {
        Kprintf(
            b"\ns147netb.irx: System147 Network Boot Manager v%d.%d\n\0".as_ptr(),
            2,
            2,
        );
        let mut fd = io_open(b"atfile19:usb-probe\0".as_ptr(), O_RDONLY);
        if fd < 0 {
            Kprintf(b"s147netb.irx: Could not initialize USB memory driver\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        let mut probebuf: u8 = 0;
        let mut probe_i = 5;
        while probe_i > 0 {
            io_read(fd, &mut probebuf as *mut u8 as *mut c_void, 1);
            Kprintf(
                b"\ns147netb.irx: === Wait %dsec for USB initialize... (probe=%d) ===\n\0".as_ptr(),
                probe_i,
                probebuf as u32,
            );
            if probebuf == 1 {
                break;
            }
            DelayThread(1_000_000);
            probe_i -= 1;
        }
        io_close(fd);
        if probebuf == 0 {
            Kprintf(b"\ns147netb.irx: *** No USB memory ***\n\0".as_ptr());
            return MODULE_RESIDENT_END;
        }

        let fd = open_check(b"atfile10:ifc000.cnf\0".as_ptr());
        if fd < 0 {
            return MODULE_RESIDENT_END;
        }
        io_close(fd);
        Kprintf(fmt_found(), b"atfile10:ifc000.cnf\0".as_ptr());

        let mut idx = 0;
        while idx < 3 {
            let path = net_path(idx);
            let fd = open_check(path);
            if fd < 0 {
                return MODULE_RESIDENT_END;
            }
            io_close(fd);
            Kprintf(fmt_found(), path);
            idx += 1;
        }

        let mut idx = 0;
        while idx < 3 {
            let path = net_path(idx);
            let res = LoadStartModule(path, 0, core::ptr::null(), core::ptr::null_mut());
            Kprintf(fmt_loadstart(), path, res);
            idx += 1;
        }
    }
    MODULE_RESIDENT_END
}