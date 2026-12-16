use std::{env, error::Error, path::PathBuf, process::Command};

/// Assemble one MIPS I (R3000, IOP) `.S` file into `OUT_DIR/<stem>.o`.
fn assemble(manifest: &PathBuf, out_dir: &PathBuf, name: &str) -> Result<PathBuf, Box<dyn Error>> {
    let src = manifest.join("src").join(format!("{}.S", name));
    println!("cargo:rerun-if-changed={}", src.display());
    let obj = out_dir.join(format!("{}.o", name));
    let status = Command::new("mips64el-none-elf-as")
        .args(["-EL", "-mabi=32", "-march=mips1", "-G0", "-msoft-float"])
        .arg(&src)
        .arg("-o")
        .arg(&obj)
        .status()?;
    if !status.success() {
        return Err(format!("mips64el-none-elf-as failed on {}", src.display()).into());
    }
    Ok(obj)
}

fn main() -> Result<(), Box<dyn Error>> {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());

    // The assembled archive lives next to the IOP `linkfile.ld` written by
    // prussia_iop_rt's build script; add this crate's OUT_DIR as well.
    println!("cargo:rustc-link-search={}", out_dir.display());

    // Assemble the two upstream .S sources (iop_dbg_low.S: COP0 breakpoint
    // register accessors; iop_exceptions.S: the frame save/restore and the
    // default/break/debug exception handler trampolines).
    let objs = [
        assemble(&manifest, &out_dir, "iop_dbg_low")?,
        assemble(&manifest, &out_dir, "iop_exceptions")?,
    ];
    let lib = out_dir.join("libprussia-iopdebug-asm.a");
    let mut cmd = Command::new("mips64el-none-elf-ar");
    cmd.arg("rcs").arg(&lib);
    for o in &objs {
        cmd.arg(o);
    }
    let status = cmd.status()?;
    if !status.success() {
        return Err("mips64el-none-elf-ar failed".into());
    }
    println!("cargo:rustc-link-lib=static=prussia-iopdebug-asm");

    Ok(())
}