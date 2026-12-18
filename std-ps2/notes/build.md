# std build notes

Target: `std-sample/ps2-std.json` (copy of `ps2.json` with `"os": "ps2"`).
The SDK target `ps2.json` is unchanged.

## How the patch series is applied

`std-ps2/build-std.sh <command>`:

1. Locates rust-src with `rustc --print sysroot`
   (`$SYSROOT/lib/rustlib/src/rust/library`).
2. Applies `patches/series` in order with `patch -p1` from the rust-src
   root, recording each applied patch in `std-ps2/.applied`.
3. Runs the command (default `cargo build --release`).
4. On exit (including errors/Ctrl-C) reverse-applies the series, so the
   toolchain tree is always restored. An interrupted run is recovered
   on the next invocation.

The patches are unified diffs against `library/`; the working copies used
to produce them live outside the repo. Regenerate a patch with
`diff -ruN base b > patches/NNNN-name.patch` where both dirs contain a
`library/` subtree.

## Why this mechanism

Cargo's `-Z build-std` reads `library/` from the rust-src component and
has no supported override for a patched tree. The overlay keeps the fork
small (only changed files) and the restore deterministic.

## Cargo caching caveat

Cargo has served stale `std` artifacts after a patch/restore cycle.
Always `rm -rf std-sample/target/ps2-std` when changing the patch
series.

## Patches

- `0001-f0-minimal-std` - first build: alloc/io/random/sync/thread_local
  fallbacks so the unsupported PAL compiles.
- `0002-f1-ps2-pal` - `ps2` PAL, stdio to the EE debug port, args from
  `prussia_std_args`, time/sleep through `prussia-std-support` hooks.
- `0003-f2-std-fs` - `std::fs` over fileio hooks.
- `0005-p4-std-net` - `std::net` over ps2ips hooks. (0004 was a reverted
  threads experiment; the gap is intentional.)
