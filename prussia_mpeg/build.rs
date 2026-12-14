//! Assemble the vendored `libmpeg_op.s` (ps2sdk, AFL 2.0) into a
//! static library. The stock GNU assembler for
//! `mips64el-none-elf` in this environment only accepts numeric
//! register names (and lacks `$a4`..`$a7` symbolic names), so the
//! source is rewritten to numeric registers on the fly; the
//! vendored file itself is untouched. Register naming follows
//! ee-gas R5900 conventions: `$a4`..`$a7` are registers 8..11
//! and `$t0`..`$t3` are 12..15 (disjoint, as the source relies
//! on them being distinct temporaries).

use std::env;
use std::error::Error;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn numeric_regs(src: &str) -> String {
    // Order matters: replace longer names first is unnecessary
    // because the regex matches whole `$name` tokens.
    let map: &[(&str, u32)] = &[
        ("zero", 0),
        ("at", 1),
        ("v0", 2),
        ("v1", 3),
        ("a0", 4),
        ("a1", 5),
        ("a2", 6),
        ("a3", 7),
        ("a4", 8),
        ("a5", 9),
        ("a6", 10),
        ("a7", 11),
        // ee-gas R5900 naming: $a4..$a7 are registers 8..11 and
        // $t0..$t3 are 12..15 (distinct files in the source; the
        // o32 overlap $a4=$t0 would silently collide temps).
        ("t0", 12),
        ("t1", 13),
        ("t2", 14),
        ("t3", 15),
        ("t4", 16),
        ("t5", 17),
        ("t6", 18),
        ("t7", 19),
        ("s0", 16),
        ("s1", 17),
        ("s2", 18),
        ("s3", 19),
        ("s4", 20),
        ("s5", 21),
        ("s6", 22),
        ("s7", 23),
        ("t8", 24),
        ("t9", 25),
        ("k0", 22),
        ("k1", 23),
        ("gp", 28),
        ("sp", 29),
        ("fp", 30),
        ("s8", 30),
        ("ra", 31),
    ];
    let mut out = String::with_capacity(src.len());
    let bytes = src.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'$' {
            let start = i + 1;
            let mut end = start;
            while end < bytes.len()
                && (bytes[end].is_ascii_lowercase() || bytes[end].is_ascii_digit())
            {
                end += 1;
            }
            if end > start {
                let name = &src[start..end];
                if let Some(&(_, num)) = map.iter().find(|(n, _)| *n == name) {
                    out.push('$');
                    out.push_str(&num.to_string());
                    i = end;
                    continue;
                }
            }
        }
        out.push(bytes[i] as char);
        i += 1;
    }
    out
}

fn main() -> Result<(), Box<dyn Error>> {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR")?);
    let src_path = manifest.join("src/libmpeg_op.s");
    println!("cargo:rerun-if-changed={}", src_path.display());
    println!("cargo:rerun-if-changed=build.rs");

    let src = fs::read_to_string(&src_path)?;
    let converted = out_dir.join("libmpeg_op_num.s");
    fs::write(&converted, numeric_regs(&src))?;

    let obj = out_dir.join("libmpeg_op.o");
    let status = Command::new("mips64el-none-elf-as")
        .args(["-march=r5900", "-G0", "-o"])
        .arg(&obj)
        .arg(&converted)
        .status()?;
    if !status.success() {
        return Err(format!("mips64el-none-elf-as failed on {}", converted.display()).into());
    }

    // The asm object is assembled with 64-bit register semantics
    // (native `ld`/`sd`, matching ee-gas output for this file),
    // which stamps ELF flags (arch64/hard-float) that GNU ld
    // refuses to mix with the Rust o32 objects. The instruction
    // encodings themselves are plain R5900 o32-compatible (the
    // ps2dev toolchain links the same code into EE binaries), so
    // patch e_flags (offset 36) to the o32 soft-float value our
    // Rust objects carry (0x1000_1005).
    {
        let mut bytes = fs::read(&obj)?;
        if bytes.len() > 40 && &bytes[0..4] == b"\x7fELF" {
            bytes[36..40].copy_from_slice(&0x1000_1005u32.to_le_bytes());
            fs::write(&obj, &bytes)?;
        }
    }

    let lib = out_dir.join("libprussia-mpeg-op.a");
    let status = Command::new("mips64el-none-elf-ar")
        .arg("crs")
        .arg(&lib)
        .arg(&obj)
        .status()?;
    if !status.success() {
        return Err("mips64el-none-elf-ar failed".into());
    }

    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=prussia-mpeg-op");
    Ok(())
}
