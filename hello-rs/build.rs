use std::env;
use std::path::PathBuf;

fn main() {
    // Mixed C/Rust smoke-test object (assets/libctest.a, built from
    // prussia_libc/tests/libc_mixed.c with the ps2dev EE gcc).
    // Linked into every hello-rs binary; --gc-sections drops it
    // unless referenced (only libc_sample uses it).
    let assets = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("assets");
    println!("cargo:rustc-link-search={}", assets.display());
    println!("cargo:rustc-link-lib=static=ctest");
    println!("cargo:rerun-if-changed={}", assets.join("libctest.a").display());
}
