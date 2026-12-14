# ioprpgen (host tool)

Generates PS2 IOPRP images (ROMDIR with `RESET`, module blobs)
from `.irx` files, mirroring ps2sdk `ee/ioprpgen`. The output is
consumed on the EE by `prussia_sif::bootstrap::iop_reboot`
(UDNL reads the staged image as `rom1:0`).

Build for the host (the repo `.cargo/config.toml` defaults to the
PS2 target, so pass the host triple explicitly):

```sh
cargo build --manifest-path tools/ioprpgen/Cargo.toml --target x86_64-unknown-linux-gnu
cargo test  --manifest-path tools/ioprpgen/Cargo.toml --target x86_64-unknown-linux-gnu
```

Usage:

```sh
ioprpgen <output.ioprp> [NAME=]module.irx [...]
```

Entry names default to the file stem and must fit the 10-byte
ROMDIR field (max 9 chars). `RESET`, `ROMDIR`, `EXTINFO` and
`IOPBTCONF` names are rejected (the last because
`iop_reboot` does not regenerate boot-config images yet).

Example (regenerates `hello-rs/assets/test.ioprp`):

```sh
ioprpgen hello-rs/assets/test.ioprp BLINK=hello-rs/assets/blink.irx
```

Note: PCSX2's HLE kernel does not boot the IOP back after
`SifIopReset`, so `iop_reboot` is currently hardware/BIOS-only
in practice; see `sbv_sample` output on PCSX2.
