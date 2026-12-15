//! Port of ps2sdk `ee/libcglue/samples/rewinddir`: list a
//! directory, `rewinddir`, list again — the second pass must
//! reproduce the first. Upstream uses the libc
//! `opendir`/`readdir`/`rewinddir` C API over the current
//! working directory; this port uses the Rust
//! `prussia_fileio::Dir` API on `rom0:/` (always present)
//! with `Dir::rewind` (close+reopen: fileio has no
//! directory seek). Entry type naming matches upstream
//! ("Directory"/"File").

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[rewinddir] start");

    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[rewinddir] init err {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let mut dir = match io.open_dir("rom0:/") {
        Ok(d) => d,
        Err(e) => {
            let _ = writeln!(out, "[rewinddir] open_dir err {:?} (expected on PCSX2 -elf host: only)", e);
            prussia_kernel::exit(2);
        }
    };

    let mut first: [[u8; 256]; 32] = [[0; 256]; 32];
    let mut n_first = 0usize;
    while let Some(entry) = dir.next() {
        if n_first < 32 {
            first[n_first] = entry.name;
            n_first += 1;
        }
        let kind = if entry.stat.is_dir() { "Directory" } else { "File" };
        let _ = writeln!(out, "[rewinddir] {} -> {}", entry.name_str(), kind);
        if n_first <= 3 {
            let _ = writeln!(
                out,
                "[rewinddir]   (mode=0x{:x} size={})",
                entry.stat.mode,
                entry.stat.size_bytes()
            );
        }
    }
    let _ = writeln!(out, "[rewinddir] first pass entries={}", n_first);

    let _ = writeln!(out, "[rewinddir] rewinddir...");
    if let Err(e) = dir.rewind() {
        let _ = writeln!(out, "[rewinddir] rewind err {:?}", e);
        prussia_kernel::exit(3);
    }

    let mut n_second = 0usize;
    let mut mismatch = false;
    while let Some(entry) = dir.next() {
        if n_second < 32 && entry.name != first[n_second] {
            mismatch = true;
        }
        let kind = if entry.stat.is_dir() { "Directory" } else { "File" };
        let _ = writeln!(out, "[rewinddir] {} -> {}", entry.name_str(), kind);
        n_second += 1;
    }
    // PCSX2's HLE rom0 dread returns zeroed entries (empty
    // names, success result) — verified 2026-12-15 for both
    // "rom0:/" and "rom0:". With the empty-name EOF guard in
    // Dir::next both passes see zero entries: report SKIP
    // (HLE limitation) instead of FAIL; on HW, romdrv dread
    // returns real entries and the match check applies.
    let empty = n_first == 0 && n_second == 0;
    let ok = !mismatch && n_second == n_first && n_first > 0;
    let _ = writeln!(
        out,
        "[rewinddir] {} (second={} match={})",
        if ok {
            "OK"
        } else if empty {
            "SKIP (driver returned no entries; PCSX2 HLE rom0 dread limitation)"
        } else {
            "FAIL"
        },
        n_second,
        !mismatch
    );
    prussia_kernel::exit(if ok || empty { 0 } else { 4 });
}
