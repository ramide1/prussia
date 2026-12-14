use std::{
    env,
    error::Error,
    fs::File,
    io::Write,
    path::PathBuf,
    process::Command,
};

fn main() -> Result<(), Box<dyn Error>> {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());

    // Extend the library search path (the IOP linkfile lives in OUT_DIR,
    // found via the `linkfile.ld` post-link argument in iop.json).
    println!("cargo:rustc-link-search={}", out_dir.display());
    File::create(out_dir.join("linkfile.ld"))?.write_all(include_bytes!("linkfile.ld"))?;

    // Assemble start.S (_start) into a static library with the MIPS32
    // binutils assembler (same GNU binutils as the EE target).
    let start_s = manifest.join("src/start.S");
    println!("cargo:rerun-if-changed={}", start_s.display());
    let obj = out_dir.join("start.o");
    let status = Command::new("mips64el-none-elf-as")
        .args(["-EL", "-mabi=32", "-march=mips1", "-G0", "-msoft-float"])
        .arg(&start_s)
        .arg("-o")
        .arg(&obj)
        .status()?;
    if !status.success() {
        return Err(format!("mips64el-none-elf-as failed on {}", start_s.display()).into());
    }
    let lib = out_dir.join("libprussia-iop-rt.a");
    let status = Command::new("mips64el-none-elf-ar").arg("rcs").arg(&lib).arg(&obj).status()?;
    if !status.success() {
        return Err("mips64el-none-elf-ar failed".into());
    }
    println!("cargo:rustc-link-lib=static=prussia-iop-rt");

    Ok(())
}
