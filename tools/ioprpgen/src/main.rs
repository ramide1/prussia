//! ioprpgen: generate a PS2 IOPRP image (ROMDIR with RESET first,
//! followed by module blobs) from .irx files.
//!
//! Mirror of ps2sdk `ee/ioprpgen/src/ioprpgen.c` (Academic Free
//! License 2.0) for host use:
//!
//! ```text
//! ioprpgen <output.ioprp> [NAME=]path.irx [NAME=]path.irx ...
//! ```
//!
//! Entry names default to the file stem. Names must fit the
//! 10-byte ROMDIR field (max 9 chars); `RESET`, `ROMDIR`,
//! `EXTINFO` and `IOPBTCONF` are rejected (the last one because
//! `prussia_sif::bootstrap::iop_reboot` does not regenerate boot
//! configuration images yet).

use std::io::Write;
use std::process::exit;

struct Entry {
    name: String,
    data: Vec<u8>,
}

fn pad16_len(size: usize) -> usize {
    (size + 15) & !15
}

fn write_romdir_entry(out: &mut Vec<u8>, name: &str, extinfo_size: u16, data_size: u32) {
    let mut field = [0u8; 10];
    let bytes = name.as_bytes();
    field[..bytes.len()].copy_from_slice(bytes);
    out.extend_from_slice(&field);
    out.extend_from_slice(&extinfo_size.to_le_bytes());
    out.extend_from_slice(&data_size.to_le_bytes());
}

/// Build an IOPRP image from `(name, data)` entries, in the exact
/// layout `ioprpgen_write_ioprp` produces: `RESET`, `ROMDIR`,
/// `EXTINFO`, entry headers, terminator, VERSION extinfo records
/// (value 0xFFFF, type 2), 16-byte padding, then each blob padded
/// to 16 bytes with zeros.
fn write_ioprp(entries: &[Entry]) -> Vec<u8> {
    let n = entries.len();
    let romdir_size = 16 * (n + 4);
    let mut out: Vec<u8> = Vec::new();
    write_romdir_entry(&mut out, "RESET", 0, 0);
    write_romdir_entry(&mut out, "ROMDIR", 0, romdir_size as u32);
    write_romdir_entry(&mut out, "EXTINFO", 0, (4 * n) as u32);
    for e in entries {
        write_romdir_entry(&mut out, &e.name, 4, e.data.len() as u32);
    }
    write_romdir_entry(&mut out, "", 0, 0);

    let extinfo_start = out.len();
    for _ in 0..n {
        out.extend_from_slice(&0xffffu16.to_le_bytes());
        out.push(0); // extlen
        out.push(2); // type VERSION
    }
    while (out.len() - extinfo_start) % 16 != 0 {
        out.push(0);
    }

    for e in entries {
        out.extend_from_slice(&e.data);
        while out.len() % 16 != 0 {
            out.push(0);
        }
    }
    debug_assert_eq!(out.len() % 16, 0);
    out
}

fn default_name(path: &str) -> String {
    let base = path.rsplit('/').next().unwrap_or(path);
    match base.rsplit_once('.') {
        Some((stem, _)) if !stem.is_empty() => stem.to_string(),
        _ => base.to_string(),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 3 {
        eprintln!("usage: {} <output.ioprp> [NAME=]module.irx ...", args[0]);
        exit(2);
    }
    let mut entries = Vec::new();
    for spec in &args[2..] {
        let (name, path) = match spec.split_once('=') {
            Some((n, p)) => (n.to_string(), p.to_string()),
            None => (default_name(spec), spec.clone()),
        };
        if name.is_empty() || name.len() > 9 {
            eprintln!("error: entry name '{}' must be 1..=9 chars", name);
            exit(1);
        }
        if ["RESET", "ROMDIR", "EXTINFO", "IOPBTCONF"].contains(&name.as_str()) {
            eprintln!("error: entry name '{}' is reserved", name);
            exit(1);
        }
        match std::fs::read(&path) {
            Ok(data) => entries.push(Entry { name, data }),
            Err(e) => {
                eprintln!("error: cannot read {}: {}", path, e);
                exit(1);
            }
        }
    }
    let image = write_ioprp(&entries);
    let mut f = match std::fs::File::create(&args[1]) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("error: cannot create {}: {}", args[1], e);
            exit(1);
        }
    };
    if let Err(e) = f.write_all(&image) {
        eprintln!("error: cannot write {}: {}", args[1], e);
        exit(1);
    }
    println!("wrote {} ({} bytes, {} entries)", args[1], image.len(), entries.len());
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(name: &str, data: &[u8]) -> Entry {
        Entry {
            name: name.to_string(),
            data: data.to_vec(),
        }
    }

    fn romdir(img: &[u8], idx: usize) -> (String, u16, u32) {
        let off = idx * 16;
        let raw = &img[off..off + 10];
        let end = raw.iter().position(|&c| c == 0).unwrap_or(10);
        (
            String::from_utf8(raw[..end].to_vec()).unwrap(),
            u16::from_le_bytes([img[off + 10], img[off + 11]]),
            u32::from_le_bytes([img[off + 12], img[off + 13], img[off + 14], img[off + 15]]),
        )
    }

    #[test]
    fn empty_image_is_reset_romdir_extinfo_terminator() {
        let img = write_ioprp(&[]);
        assert_eq!(img.len(), 64);
        assert_eq!(romdir(&img, 0), ("RESET".into(), 0, 0));
        assert_eq!(romdir(&img, 1), ("ROMDIR".into(), 0, 64));
        assert_eq!(romdir(&img, 2), ("EXTINFO".into(), 0, 0));
        assert_eq!(romdir(&img, 3), ("".into(), 0, 0));
    }

    #[test]
    fn entries_layout_and_padding() {
        let img = write_ioprp(&[entry("FOO", &[1, 2, 3]), entry("BARBAZ", &[9; 20])]);
        assert_eq!(romdir(&img, 1).2, 16 * 6);
        assert_eq!(romdir(&img, 2), ("EXTINFO".into(), 0, 8));
        assert_eq!(romdir(&img, 3), ("FOO".into(), 4, 3));
        assert_eq!(romdir(&img, 4), ("BARBAZ".into(), 4, 20));
        // Extinfo: two {0xFFFF, 0, 2} records then zero pad to 16.
        let ext = &img[96..96 + 16];
        assert_eq!(&ext[0..4], &[0xff, 0xff, 0, 2]);
        assert_eq!(&ext[4..8], &[0xff, 0xff, 0, 2]);
        assert!(ext[8..].iter().all(|&b| b == 0));
        // Blobs at 112 (FOO padded to 16) and 128 (BARBAZ padded to 32).
        assert_eq!(&img[112..115], &[1, 2, 3]);
        assert!(img[115..128].iter().all(|&b| b == 0));
        assert!(img[128..148].iter().all(|&b| b == 9));
        assert_eq!(img.len(), 160);
        assert_eq!(pad16_len(img.len()), img.len());
    }

    #[test]
    fn default_names_from_paths() {
        assert_eq!(default_name("a/b/sysclib.irx"), "sysclib");
        assert_eq!(default_name("mod"), "mod");
        assert_eq!(default_name("/x/.irx"), ".irx");
    }
}
