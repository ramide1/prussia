#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::{FileIo, SeekFrom, O_RDONLY};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[fileio] start");

    let mut io = match FileIo::init() {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[fileio] init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let _ = writeln!(out, "[fileio] init OK");

    // rom0: is always present (BIOS ROM). Note: this BIOS's romdrv
    // returns zeroed stat/dirents; content reads are the real check.
    match io.getstat("rom0:ROMVER") {
        Ok(st) => {
            let _ = writeln!(out, "[fileio] stat ROMVER size={} mode=0x{:x}", st.size_bytes(), st.mode);
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] stat ROMVER failed: {:?}", e);
        }
    }

    let mut file = match io.open("rom0:ROMVER", O_RDONLY) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[fileio] ROMVER open failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(out, "[fileio] ROMVER opened fd={}", file.fd());

    let mut buf = [0u8; 64];
    match file.read(&mut buf) {
        Ok(16) => {
            let s = core::str::from_utf8(&buf[..16]).unwrap_or("<bad utf8>");
            let _ = writeln!(out, "[fileio] ROMVER read16: {:?}", s);
        }
        Ok(n) => {
            let _ = writeln!(out, "[fileio] ROMVER read {} bytes (expected 16)", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] ROMVER read failed: {:?}", e);
            prussia_kernel::exit(3);
        }
    }

    match file.seek(4, SeekFrom::Start) {
        Ok(p) => {
            let _ = writeln!(out, "[fileio] seek4 -> {}", p);
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] seek failed: {:?}", e);
            prussia_kernel::exit(4);
        }
    }
    match file.read(&mut buf[..4]) {
        Ok(4) => {
            let _ = writeln!(out, "[fileio] read@4: {:?}", core::str::from_utf8(&buf[..4]).unwrap_or("<bad>"));
        }
        Ok(n) => {
            let _ = writeln!(out, "[fileio] read@4 got {} bytes", n);
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] read@4 failed: {:?}", e);
            prussia_kernel::exit(5);
        }
    }

    match file.close() {
        Ok(r) => {
            let _ = writeln!(out, "[fileio] close result={}", r);
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] close err: {:?}", e);
        }
    }

    // memcard/host devices are not available to the guest IOP in this
    // PCSX2 -elf boot (mcman not loaded, hostfs EIO); report only.
    match io.getstat("mc0:") {
        Ok(st) => {
            let _ = writeln!(out, "[fileio] stat mc0: size={} dir={}", st.size_bytes(), st.is_dir());
        }
        Err(e) => {
            let _ = writeln!(out, "[fileio] stat mc0: unavailable here: {:?}", e);
        }
    }

    let _ = writeln!(out, "[fileio] OK");
    prussia_kernel::exit(0);
}
