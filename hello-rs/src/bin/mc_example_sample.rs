//! Port of ps2sdk `ee/rpc/memorycard/samples/mc_example`:
//! load XMCMAN/XMCSERV modules, init the memory-card library,
//! query card info on both ports, list the root directory,
//! and create the PS2DEV save (icon.sys + ps2dev.icn) when
//! no previous save exists.
//!
//! Deviations: modules load from embedded Rust/C assets
//! instead of `rom0:XSIO2MAN`/`XMCMAN`/`XMCSERV` (same modules,
//! see `iop_mcman_sample`); failure paths that upstream parks
//! in `SleepThread()` exit with prints instead (finite
//! samples); the external `host:ps2dev.icn` is copied when
//! present and reported when absent (upstream returns -3
//! into the same parked sleep). On PCSX2 `-elf` the mcserv
//! entry never executes, so init fails with a typed error.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::mc_rpc::{McCard, McIcon, McTblGetDir};

/// `MC_ATTR_SUBDIR` (`sceMcFileAttrSubdir` = `SCE_STM_D`).
const MC_ATTR_SUBDIR: u16 = 0x0020;
use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_TRUNC, O_WRONLY};

fn load(out: &mut prussia_debug::EEOut, name: &str, image: &[u8]) {
    match prussia_sif::bootstrap::exec_module_buffer(image, b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[mc-example] {} loaded result={} modres={}", name, r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[mc-example] {} load err {:?}", name, e);
        }
    }
}

fn create_save(out: &mut prussia_debug::EEOut, io: &FileIo) -> i32 {
    // bgcolor corners (iconIVECTOR), light dirs/cols, ambient:
    // upstream constants from mc_example.c CreateSave.
    const BG: [i32; 16] = [
        68, 23, 116, 0, 255, 255, 255, 0, 255, 255, 255, 0, 68, 23, 116, 0,
    ];
    const LIGHT_DIR: [f32; 12] = [
        0.5, 0.5, 0.5, 0.0, 0.0, -0.4, -0.1, 0.0, -0.5, -0.5, 0.5, 0.0,
    ];
    const LIGHT_COL: [f32; 12] = [
        0.3, 0.3, 0.3, 0.0, 0.4, 0.4, 0.4, 0.0, 0.5, 0.5, 0.5, 0.0,
    ];
    const AMBIENT: [f32; 4] = [0.50, 0.50, 0.50, 0.00];

    if io.mkdir("mc0:PS2DEV").is_err() {
        return -1;
    }
    let mut icon = McIcon {
        head: *b"PS2D",
        icon_type: 0,
        nl_offset: 16,
        unknown2: 0,
        trans: 0x60,
        bg_col: BG,
        light_dir: LIGHT_DIR,
        light_col: LIGHT_COL,
        light_ambient: AMBIENT,
        title: [0; 34],
        view: [0; 64],
        copy: [0; 64],
        del: [0; 64],
        unknown3: [0; 512],
    };
    // strcpy_sjis: ASCII text as u16 code units (our title is
    // already u16 units; ASCII maps 1:1 into SJIS single-byte
    // range for these characters).
    let title = b"Memcard Example\nPS2Dev r0x0rs";
    for (i, &b) in title.iter().enumerate() {
        icon.title[i] = b as u16;
    }
    for (field, name) in [
        (&mut icon.view, &b"ps2dev.icn"[..]),
        (&mut icon.copy, &b"ps2dev.icn"[..]),
        (&mut icon.del, &b"ps2dev.icn"[..]),
    ] {
        field[..name.len()].copy_from_slice(name);
    }
    // Write icon.sys to the memory card.
    let icon_bytes =
        unsafe { core::slice::from_raw_parts(&icon as *const McIcon as *const u8, core::mem::size_of::<McIcon>()) };
    match io.open("mc0:PS2DEV/icon.sys", O_WRONLY | O_CREAT | O_TRUNC) {
        Ok(mut f) => {
            if f.write(icon_bytes).is_err() {
                return -2;
            }
            let _ = f.close();
        }
        Err(_) => return -2,
    }
    let _ = writeln!(out, "icon.sys written sucessfully.");

    // Copy the icon file from host: when present (upstream
    // returns -3 into a parked sleep when it is missing).
    match io.open("host:ps2dev.icn", O_RDONLY) {
        Ok(mut src) => {
            let mut buf = [0u8; 4096];
            let mut data: [u8; 4096] = [0; 4096];
            let mut total = 0usize;
            loop {
                match src.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        if total + n <= data.len() {
                            data[total..total + n].copy_from_slice(&buf[..n]);
                        }
                        total += n;
                    }
                    Err(_) => break,
                }
            }
            match io.open("mc0:PS2DEV/ps2dev.icn", O_WRONLY | O_CREAT | O_TRUNC) {
                Ok(mut dst) => {
                    let _ = dst.write(&data[..core::cmp::min(total, data.len())]);
                    let _ = dst.close();
                    let _ = writeln!(out, "ps2dev.icn written sucessfully.");
                }
                Err(_) => return -6,
            }
        }
        Err(_) => {
            let _ = writeln!(out, "[mc-example] host:ps2dev.icn not found (upstream returns -3 here)");
            return -3;
        }
    }
    0
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[mc-example] start");

    // LoadModules (TYPE_XMC): XSIO2MAN, XMCMAN, XMCSERV.
    load(&mut out, "sio2man", include_bytes!("../../assets/sio2man-rs.irx"));
    load(&mut out, "mcman", include_bytes!("../../assets/mcman-rs.irx"));
    load(&mut out, "mcserv", include_bytes!("../../assets/mcserv.irx"));

    let mut card = match McCard::init() {
        Ok(c) => c,
        Err(e) => {
            let _ = writeln!(out, "Failed to initialise memcard server! {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let _ = writeln!(out, "\nMemory card library example code - by Sjeep\n");

    for p in 0..2 {
        for _ in 0..2 {
            match card.get_info(p, 0) {
                Ok(info) => {
                    let _ = writeln!(out, "testing mcGetInfo for mc{}", p);
                    let _ = writeln!(out, "mcGetInfo returned {}", info.result);
                    let _ = writeln!(
                        out,
                        "Type: {} Free: {} Format: {}\n",
                        info.card_type, info.free_blocks, info.formatted
                    );
                }
                Err(e) => {
                    let _ = writeln!(out, "testing mcGetInfo for mc{} err {:?}", p, e);
                }
            }
        }
    }

    let io = match FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[mc-example] fileio init failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };

    let mut table = [McTblGetDir::default(); 54];
    match card.get_dir(0, 0, "/*", 0, &mut table) {
        Ok(ret) => {
            let _ = writeln!(out, "mcGetDir returned {}\nListing of root directory on memory card:\n", ret);
            for e in table.iter().take(ret.max(0) as usize) {
                if e.attr_file & MC_ATTR_SUBDIR != 0 {
                    let _ = writeln!(out, "[DIR] {}", e.name_str());
                } else {
                    let _ = writeln!(out, "{} - {} bytes", e.name_str(), e.file_size);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "mcGetDir failed: {:?}", e);
        }
    }

    // Check if existing save is present.
    let exists = io.open("mc0:PS2DEV/icon.sys", O_RDONLY).is_ok();
    if !exists {
        let _ = writeln!(out, "\nNo previous save exists, creating...\n");
        let r = create_save(&mut out, &io);
        if r < 0 {
            let _ = writeln!(out, "Failed to create save! Errorno: {}", r);
            prussia_kernel::exit(3);
        }
    } else {
        let _ = writeln!(out, "\nPrevious save exists, listing directory\n");
        if let Ok(ret) = card.get_dir(0, 0, "/PS2DEV/*", 0, &mut table) {
            let _ = writeln!(out, "mcGetDir returned {}\n", ret);
            for e in table.iter().take(ret.max(0) as usize) {
                if e.attr_file & MC_ATTR_SUBDIR != 0 {
                    let _ = writeln!(out, "[DIR] {}", e.name_str());
                } else {
                    let _ = writeln!(out, "{} - {} bytes", e.name_str(), e.file_size);
                }
            }
        }
    }

    let _ = writeln!(out, "[mc-example] OK");
    prussia_kernel::exit(0);
}
