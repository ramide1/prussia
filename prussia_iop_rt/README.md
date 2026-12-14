# prussia_iop_rt — Rust IOP module runtime

Build PlayStation 2 IOP modules (`.irx`) in pure Rust: no C compiler
is involved on the Rust side. You need nightly Rust, GNU binutils for
`mips64el-none-elf` (same setup as the EE target — see the repo
`AGENTS.md`), and ps2sdk's `srxfixup` tool.

## Module crate shape

A module is a `#![no_std] #![no_main]` binary crate that:

- depends on `prussia_iop_rt` (path dependency),
- defines `#[no_mangle] pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32`
  (module entry; return `prussia_iop_rt::MODULE_RESIDENT_END` to stay
  loaded),
- declares its identity with `prussia_iop_rt::irx_id!("Name", major, minor);`,
- calls library functions declared in `prussia_iop_rt::imports`
  (IRX import tables in ps2sdk `irx.h` format), and
- builds from its own directory with a `.cargo/config.toml` like
  `blink/.cargo/config.toml` (repo-root `../../iop.json` target,
  `build-std = ["core", "compiler_builtins"]`, and relocatable link
  args `-dc -r --entry=_start` plus `-C llvm-args=-mgpopt=false` so no
  `_gp_disp` relocations are emitted; values in `.data` globals must
  materialize their address once — `srxfixup` rejects a `R_MIPS_LO16`
  without a paired `R_MIPS_HI16`, so use `core::hint::black_box` on
  the address when a global is both stored through and taken).

`_start` (from `src/start.S`, linked via this crate's `build.rs`)
sets `$gp` from the linker `_gp` symbol and tail-jumps to `iop_main`.
The IOP `linkfile.ld` (copied alongside this crate) mirrors the
structure of ps2sdk's `iop/startup/src/linkfile` (AFL 2.0): base
`0x0400000`, `_gp` before small-data sections, `.rel.*` sections kept
for `srxfixup`.

## Build + package to `.irx`

```sh
cd prussia_iop_rt/blink   # your module crate; build run from its dir so
                          # its .cargo/config.toml applies
cargo build --release     # nightly; produces target/iop/release/iop-blink (ET_REL)
srxfixup --irx1 --rb --allow-zero-text -e _start \
    -o blink.irx target/iop/release/iop-blink
```

`srxfixup` is ps2sdk's converter (AFL 2.0; `tools/srxfixup` in a
ps2sdk clone — build it with any host C compiler:
`gcc -O2 -o srxfixup tools/srxfixup/src/*.c`). It is **not** vendored
in this repo; put it on `PATH` (or pass its full path). `--irx1`
selects IRX v1 format, `--rb` relative branches, `--allow-zero-text`
because modules built this way have no export table.

Load the result on the EE with
`prussia_sif::bootstrap::exec_module_buffer(include_bytes!("blink.irx"), b"")`
(see `hello-rs/src/bin/iop_blink_sample.rs`).

## Verified

`blink` (DMA marker to EE RAM) compiles end-to-end with only
nightly + binutils + srxfixup and converts to a valid IRX
(`e_type 0xFF80`, `.iopmod` present). Runtime verification is limited
by PCSX2 `-elf` boot, which does not execute entry points of modules
loaded via `exec_module_buffer` (same limitation observed with
ps2sdk-built padman/sdrdrv/mcman and our C test module).
