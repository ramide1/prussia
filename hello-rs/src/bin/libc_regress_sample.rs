//! Read-side port of ps2sdk `ee/libcglue/samples/regress`
//! (`stdio_tests.c`): fopen/fclose, fgets, fgetc, fseek/
//! ftell, fread and failed-open, driven through the
//! `prussia_libc` C ABI over `rom0:ROMVER` with
//! self-consistency checks against a direct `prussia_fileio`
//! read (no BIOS-specific bytes hardcoded).
//!
//! Deviations: upstream writes test files under `host:`
//! (create/remove/fwrite/mkdir/rmdir/stat-dir/opendir
//! cases) — PCSX2 `-elf` has no writable host fs for the
//! C ELF either, so those cases are HW-filesystem evidence
//! and are not mirrored here; the upstream `regress.elf`
//! baseline runs clean-but-failing on the same HLE limits.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

use prussia_libc::stdio;

// SEEK_SET/CUR/END (C stdio values; not exported by the glue).
const SEEK_SET: i32 = 0;
const SEEK_CUR: i32 = 1;
const SEEK_END: i32 = 2;

static mut EXPECTED: [u8; 64] = [0; 64];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[regress] start");
    let mut failures = 0u32;

    // Ground truth via direct fileio.
    let io = prussia_fileio::FileIo::init().expect("fileio init");
    let mut raw = io.open("rom0:ROMVER", prussia_fileio::O_RDONLY).expect("rom0:ROMVER open");
    let expected = unsafe { &mut *core::ptr::addr_of_mut!(EXPECTED) };
    let n_expected = raw.read(&mut expected[..]).unwrap_or(0);
    let _ = writeln!(out, "[regress] ground truth {} bytes", n_expected);

    // fopen, fclose
    let f = stdio::fopen(b"rom0:ROMVER\0".as_ptr(), b"rb\0".as_ptr());
    let ok = !f.is_null();
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] fopen, fclose: {}", if ok { "ok" } else { "FAIL" });
    if !ok {
        prussia_kernel::exit(1);
    }

    // fread whole file == ground truth
    let mut buf = [0u8; 64];
    let n = stdio::fread(buf.as_mut_ptr() as *mut core::ffi::c_void, 1, 64, f);
    let ok = n == n_expected && buf[..n] == expected[..n];
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] fread: {} ({} bytes)", if ok { "ok" } else { "FAIL" }, n);

    // fseek, ftell + fgetc at offset 5
    let ok_seek = stdio::fseek(f, 5, SEEK_SET) == 0 && stdio::ftell(f) == 5;
    let c = stdio::fgetc(f);
    let ok = ok_seek && n_expected > 5 && c == expected[5] as i32;
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] fseek, ftell + fgetc: {}", if ok { "ok" } else { "FAIL" });

    // fseek END: ftell == file size (ground truth length is
    // the fread count capped at 64; ROMVER is shorter).
    let _ = stdio::fseek(f, 0, SEEK_END);
    let end_pos = stdio::ftell(f);
    let ok = end_pos as usize == n_expected;
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] fseek END ftell={}: {}", end_pos, if ok { "ok" } else { "FAIL" });

    // fgets from start == prefix up to newline/EOF/63
    let _ = stdio::fseek(f, 0, SEEK_SET);
    let mut line = [0u8; 64];
    let r = stdio::fgets(line.as_mut_ptr(), 64, f);
    let got_len = if r.is_null() { 0 } else { line.iter().position(|&b| b == 0).unwrap_or(64) };
    let want_len = expected[..n_expected]
        .iter()
        .position(|&b| b == b'\n')
        .map(|p| p + 1)
        .unwrap_or(n_expected)
        .min(63);
    let ok = !r.is_null() && got_len == want_len && line[..got_len] == expected[..got_len];
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] fgets: {} (len {})", if ok { "ok" } else { "FAIL" }, got_len);

    // SEEK_CUR + rewind-read consistency, then EOF behaviour
    let _ = stdio::fseek(f, 0, SEEK_SET);
    let first = stdio::fgetc(f);
    let _ = stdio::fseek(f, -1, SEEK_CUR);
    let again = stdio::fgetc(f);
    let eof_ok = {
        let _ = stdio::fseek(f, 0, SEEK_END);
        stdio::fgetc(f) == -1
    };
    let ok = first == expected[0] as i32 && again == first && eof_ok;
    if !ok {
        failures += 1;
    }
    let _ = writeln!(out, "[regress] SEEK_CUR + EOF: {}", if ok { "ok" } else { "FAIL" });

    let _ = stdio::fclose(f);

    // failed open
    let bad = stdio::fopen(b"rom0:DOESNOTEXIST\0".as_ptr(), b"rb\0".as_ptr());
    let ok = bad.is_null();
    if !ok {
        failures += 1;
        let _ = stdio::fclose(bad);
    }
    let _ = writeln!(out, "[regress] failed open: {}", if ok { "ok" } else { "FAIL" });

    let _ = writeln!(
        out,
        "[regress] {} (failures={})",
        if failures == 0 { "OK" } else { "FAIL" },
        failures
    );
    prussia_kernel::exit(if failures == 0 { 0 } else { 2 });
}
