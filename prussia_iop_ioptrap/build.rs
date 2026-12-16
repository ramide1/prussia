use std::{env, error::Error, path::PathBuf, process::Command};

fn main() -> Result<(), Box<dyn Error>> {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());

    println!("cargo:rustc-link-search={}", out_dir.display());

    let src = manifest.join("src/handler.S");
    println!("cargo:rerun-if-changed={}", src.display());
    let obj = out_dir.join("handler.o");
    let status = Command::new("mips64el-none-elf-as")
        .args(["-EL", "-mabi=32", "-march=mips1", "-G0", "-msoft-float"])
        .arg(&src)
        .arg("-o")
        .arg(&obj)
        .status()?;
    if !status.success() {
        return Err(format!("mips64el-none-elf-as failed on {}", src.display()).into());
    }
    let lib = out_dir.join("libprussia-ioptrap-asm.a");
    let status = Command::new("mips64el-none-elf-ar")
        .arg("rcs")
        .arg(&lib)
        .arg(&obj)
        .status()?;
    if !status.success() {
        return Err("mips64el-none-elf-ar failed".into());
    }
    println!("cargo:rustc-link-lib=static=prussia-ioptrap-asm");
    Ok(())
}