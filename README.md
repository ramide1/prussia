# Prussia — a Rust SDK for the PlayStation 2

Prussia is a `#![no_std]` Rust SDK for PS2 homebrew covering both processors:
the Emotion Engine (EE, MIPS R5900) and the IOP (MIPS R3000). It uses ps2sdk
(C) as the behavioural/ABI reference, but exposes Rust-idiomatic, ownership-typed
APIs instead of symbol-for-symbol C parity. It is not published on crates.io;
use path dependencies from a local checkout.

## Why Rust on the PS2?

- Rust's ownership model makes DMA lifetimes, interrupt tokens and transfer
  ownership expressible in the type system (e.g. a DMA channel token is moved
  into a `Transfer` and only handed back by `wait()`).
- No_std `core`/`alloc` with a small runtime keeps binaries completely
  self-contained; there is no host libc or OS layer underneath.
- The same Cargo workflow builds EE executables and IOP `.irx` modules.

## Project status

Implemented today (see *Features* below for crate-level detail):

- **EE SDK core and services**: startup/args, kernel syscalls, allocator,
  SIF RPC + IOP bootstrap, file I/O, GS/GIF/VU1/font, pad and device clients,
  CDVD/MC/HDD-camera-SECR-SIOR clients, SDR/audsrv/ps2snd/net clients,
  MPEG/IPU, ERL relocatable loader, C-ABI libc subset.
- **Rust IOP modules (Phases A–D + V3 parity waves)**: `sio2man`, `padman`,
  `mcman`, `mcserv`, `mtapman`, `rmman`/`rmman2`, `ramdrv`, `fileio`,
  `cdvdman`, `cdvdfsv`, `cdfs`, `romdrv`, `filexio`, `devfs`, `bdm`,
  `bdmfs_fatfs`, `apa`, `pfs`, `fakehost`, `subfile`, `eromdrv`,
  `adddrv`/`addrom2`, `http`, `udptty`, `libsd`, `sdrdrv`, `audsrv`,
  `ps2snd`, `clearspu`, `ahx`, `poffsim`, `dev9`, `atad`, `hdpro_atad`,
  `poweroff`, `extflash`, `smap`, `netman`, `ps2ips`, `usbd`, `usbmload`,
  `usbhdfsd` (the upstream `usbmass_bd` design shipped under the
  `usbhdfsd` name), `mx4sio_bd`, USB mouse/keyboard/camera,
  `secrman`/`secrsif`/`sec_checker`, `sior`, `an986`, the iLink family
  (`iLinkman`, `IEEE1394_bd`, `IEEE1394_disk`) and the sound stack
  (`libspu2` and `libsnd2` as libraries, `rspu2drv`) — plus cargo-feature
  flavours (1300/2000/nano/mini/verbose/DNAS/GPT/iomanX, …). Shared
  libraries ship as crates too: `vfat` (FAT12/16/32 over a caller-supplied
  block device, used by `IEEE1394_disk`), `libapa`, `libpfs` and
  `libspu2`.
  Rust-built modules are shipped as `hello-rs/assets/*-rs.irx`; see
  `hello-rs/assets/PROVENANCE.txt` for provenance and build recipes.
- **`biostation`**: a separate work-in-progress free PS2 BIOS replacement
  (GPL-3.0, unlike the MIT/Apache-2.0 rest of the project).

Important caveats:

- IOP modules are **layered ports with documented deviations** — read the
  crate docs before assuming exact upstream behaviour. Known examples:
  `bdmfs_fatfs` implements FAT12/16/32 and exFAT (read always; write
  when the volume has a valid allocation bitmap, hardware verification
  pending); `devfs` is migrated to the full FSEXT table
  (`DEVFS_IOCTL_GETDESC` works); `cdvdman`'s default build is non-DNAS
  (a `dnas` feature provides the real DNAS exports) with real DVD9
  detection but no seek-time layer adaptation; `apa`/`pfs` cover the full HDD stack (partition table, format, read/write paths) with documented deviations (passwords, journal replay at connect);
  `ps2ips` is Prussia's own IPv4/TCP/UDP stack with a stub DNS resolver
  and replaces lwIP.
- PCSX2 `-elf` boot loads IOP modules (and registry/library entries resolve),
  but does **not execute entry points of late-loaded IOP modules**. Successful
  PCSX2 load (`modres=0`) therefore proves packaging/loading, not runtime
  device behaviour. Runtime verification of most IOP drivers needs real
  hardware; that campaign is the remaining V3.0 hardware gate below.
- EE `libc` glue covers pthread (incl. condvars and TLS destructors),
  RTC-anchored `time()`/`gettimeofday()`, buffered stdio and a full
  printf engine with documented gaps (`%a`/`%A` unsupported, capped
  float precision, no `libprofglue`). `prussia_gs` maps the ps2sdk
  `graph`/`draw`/`packet2` operations onto a Rust packet API and also
  ships a literal transliteration of the `libgs` surface
  (`prussia_gs::libgs`: env structs, low-level setters, packet tables,
  VRAM allocator, `GsResetPath`), with the full 22-entry video-mode
  table. `prussia_erl` loads relocatable `ET_REL` objects,
  `prussia_elfloader` loads `ET_EXEC` ELFs in process, and
  `prussia_math3d` ports the math3d API.
- `playstation2-pac-rs` is a generated register-map crate (`make gen_svd`
  from `ps2.xml`); the rest of the SDK does not depend on it.

## Getting started

### Prerequisites: PC

- Linux host (the documented setup; other hosts are untested).
- **Nightly Rust** (`rust-toolchain.toml` pins `nightly` + `rust-std` +
  `rust-src`). Stable will not build these crates.
- **GNU binutils built for `mips64el-none-elf` on `PATH`**
  (`mips64el-none-elf-as`, `-ld`, `-ar`). CI builds binutils 2.44 —
  see `.github/actions/setup-build-env/action.yaml` for the exact recipe.
- For running: either PCSX2 with a **legal BIOS dump you own**, or real
  hardware with an unsigned-code loader (below).
- For building IOP modules additionally: ps2sdk's `srxfixup` tool (not
  vendored; build it from a ps2sdk clone with any host C compiler:
  `gcc -O2 -o srxfixup tools/srxfixup/src/*.c`).

### Prerequisites: PS2 (real hardware)

Any one of:

- A memory card with **FreeMcBoot** plus a high-loading (`LOADHIGH = 1`)
  **PS2Link** build, for network deployment with `ps2client`.
- **uLaunchELF**, launching ELFs directly from a FAT32 USB stick.
- **Open PS2 Loader (OPL)** “APPS”: put the ELF on USB as
  `APPS/<folder>/<NAME>.ELF` with a sibling `title.cfg` containing
  `title=<display name>` and `boot=<NAME>.ELF` (names are case-sensitive),
  or a legacy `conf_apps.cfg` line such as `My App=mass:APPS/MYAPP.ELF`.
  OPL itself is started from FreeMcBoot or another ELF launcher.

### Creating a project

Prussia is not on crates.io. The easiest starting point is to copy the
`hello-rs` package (it already wires the target, linker script and samples),
or create a sibling crate next to your Prussia checkout:

```toml
# Cargo.toml
[package]
name = "myproject"
version = "0.1.0"
edition = "2018"

[dependencies]
panic-halt = "0.2.0"
prussia_rt = { path = "../prussia/prussia_rt" }
prussia_debug = { path = "../prussia/prussia_debug" }
prussia_kernel = { path = "../prussia/prussia_kernel" }

[profile.dev]
panic = "abort"

[profile.release]
panic = "abort"
lto = true
```

```toml
# .cargo/config.toml
[build]
target = "./ps2.json"   # symlink or copy of prussia/ps2.json

[unstable]
json-target-spec = true
build-std = ["core", "alloc", "compiler_builtins"]
build-std-features = ["compiler-builtins-mem"]
```

```rust
// src/main.rs
#![no_std]
#![no_main]

extern crate panic_halt;
extern crate prussia_rt; // pulls in _start and the user linker script

use core::fmt::Write;

#[no_mangle]
fn main() -> ! {
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "hello from the EE");
    loop {}
}
```

Binaries must be `#![no_std] #![no_main]` with `panic = "abort"` profiles and
a `#[no_mangle] fn main() -> !` entry. Do **not** remove the `prussia_rt`
dependency: its `build.rs` supplies `linkfile.ld` (loaded at `0x0010_0000`)
and the assembled startup routine.

### Building

From the repository root (the verified CI path):

```sh
cargo build --release -p hello-rs
cargo build --release -p biostation
```

For your own crate, build from its directory: `cargo build --release`.
The EE executable lands in `target/ps2/release/<binary>`. There is no
`cargo run` on the host — ELFs run only on PCSX2 or real hardware.

IOP modules are standalone crates built from their own directory, then
converted with `srxfixup` (see `prussia_iop_rt/README.md` for the full
pipeline):

```sh
cd prussia_iop_usbd
cargo build --release
srxfixup --irx1 --rb --allow-zero-text -e _start \
  -o usbd-rs.irx target/iop/release/<binary>
```

EE crates have no test suite: the release builds above are the gate, plus
running the relevant sample. (The host tool in `tools/ioprpgen/` is the
exception and does have host tests.)

### Running your project

**PCSX2:** use *System → Run ELF*, or from the CLI:

```sh
pcsx2 -elf /absolute/path/to/executable
```

`EEOut` debug-port output appears in `logs/emulog.txt` only when
`[Logging] EnableEEConsole = true` is set in `PCSX2.ini`. Programs that call
`exit()` return to the PS2 browser/OSD screen, so the emulator stays open
until you close it.

**PS2Link (real hardware):** launch PS2Link from FreeMcBoot/uLaunchELF, wait
for `Ready` on screen, then deploy with:

```sh
ps2client execee host:path/to/executable
```

Note that `bios::exit()` goes to the PS2 browser, not back to PS2Link, and a
power-button reset is needed between runs. `EEOut` is not visible on
standalone hardware — hardware samples should draw results on screen
(e.g. with `prussia_gs` and its KROM font) or log to `mass:`.

**USB/uLaunchELF or OPL APPS:** copy the ELF to a FAT32/exFAT stick as
described under *Prerequisites: PS2* and launch it from the menu.

## Samples

`hello-rs` contains the smoke binary (`src/main.rs`, prints loader args then
exits) plus 131 `*_sample.rs` binaries in `src/bin/` (and `hw_*` hardware
diagnostics). The ps2sdk samples (graph/cube/teapot/texture/vu1, libgs
draw/doublebuffer, font, MPEG, timers, libc regress/rewinddir/nanosleep/
timezone, audsrv players, pad/mouse/remote/multitap, tcpip, ioprpgen, …)
are ported as Prussia samples and verified against
upstream-built ELFs on PCSX2 (log/load level; visual/audio runtime on
hardware):

```sh
cargo build --release -p hello-rs --bin gs_sample
cargo build --release -p hello-rs --bin iop_usbd_sample
```

Samples exercise each subsystem (kernel, GS/VU1, fileio, pad, audio, net,
MPEG, ERL, libc, SBV, and one `iop_*_sample` load chain per Rust IOP module).
IOP samples embed the `*-rs.irx` assets from `hello-rs/assets/` at compile
time and load them via `prussia_sif::bootstrap::exec_module_buffer`.

## Features

EE side:

- Startup/runtime with loader `argc`/`argv` (`prussia_rt`), COP0/interrupts.
- EE kernel: threads, semaphores/`Mutex`, eventflags, timers/alarms and
  software counters, cache/TLB wrappers, OSD configuration
  (`prussia_kernel::osd_config`: ConfigParam/2, timezone/DST, BCD clock
  conversions), kernel-table introspection (`GetSyscallHandler` family),
  INTC/DMAC handlers with `InInterrupt` token (`prussia_kernel`;
  `prussia_bios` is a small compatibility shim).
- Global allocator over the EE heap + C ABI `malloc` family
  (`prussia_alloc`, used by `prussia_libc`).
- DMAC: all main channels with ownership-typed transfers and chain images
  (`prussia_dma`). INTC MMIO (`prussia_intc`). Debug port + SIO + shared
  panic handler (`prussia_debug`).
- SIFCMD transport, synchronous/async RPC client, EE RPC server helpers,
  IOP bootstrap (loadfile/iopheap/reset, `exec_module_buffer`), SBV patches,
  `iop_reboot` and EE runtime IOPRP generation (`prussia_sif::ioprpgen`)
  (`prussia_sif`).
- File I/O client (`prussia_fileio`); pad OLD+NEW protocols incl.
  actuators and the legacy `input`/`inputx` shim (`prussia_pad`,
  `prussia_pad::legacy`);
  device clients for CDVD (+EE callback thread), memory card (fileio subset
  and full libmc RPC), HDD/APA over fileXio, USB camera, SECR, SIOR server,
  poweroff (`prussia_devices`).
- GS: display init (full 22-mode table incl. HDTV/VGA codes, aspect
  ratio), VRAM allocator, GIF packed-mode packets, primitives and
  texture upload, vsync, KROM bitmap font with VRAM atlas, VU1/VIF1
  packet transport, literal `libgs` surface, `libvux` helpers,
  full `draw` environment setters, `draw2d` 2D shape helpers and
  `graph_config`/`graph_set_smode1` (`prussia_gs`,
  `prussia_gs::libgs`, `prussia_gs::vux`, `prussia_gs::draw2d`,
  `prussia_gs::graph_config`); math3d port (`prussia_math3d`).
- Audio clients: SDR/SPU2 remote + EE callback server (`prussia_sdr`),
  audsrv streaming (`prussia_audsrv`), ps2snd (`prussia_ps2snd`).
- Network client: BSD sockets over the ps2ips RPC server (incl. DNS),
  netman MAC/link queries, plain netcnf reader (`prussia_net`), plus
  the C ABI socket/`inet_*` layer and netdb over it
  (`prussia_libc::socket`, `prussia_net::netdb`).
- MPEG-1/2 IPU decoding (`prussia_mpeg`), relocatable ELF loader
  (`prussia_erl`), runtime ET_EXEC loader (`prussia_elfloader`), host
  `ioprpgen` tool (`tools/ioprpgen/`), and the generated PAC crate
  (`playstation2-pac-rs`, via `make gen_svd`).

IOP side (Rust `.irx` modules; see crate docs for deviations):

- Runtime/kernel support: `_start`/`iop_main`, IRX import/export tables
  (`prussia_iop_rt`), kernel wrappers and plain-ioman device framework
  (`prussia_iop_kernel`).
- Input/memory cards: `sio2man`, `padman` (freepad/xpadman), `mcman`,
  `mcserv`, `mtapman`, `rmman`/`rmman2` (+EE clients).
- Filesystems/CD: `ramdrv`, `fileio` (+iopheap), `cdvdman`, `cdvdfsv`,
  `cdfs`, `romdrv`, `filexio`, `devfs`, `bdm` (MBR/GPT, sector cache),
  `bdmfs_fatfs` (FAT12/16/32 + exFAT read/write), `apa`/`pfs` (HDD partition layer + PFS),
  `fakehost`, `subfile`, `eromdrv`, `adddrv`/`addrom2`, `http`, `udptty`,
  `netfs` (TCP file server for PC clients).
- Audio: `libsd` (freesd SPU2 engine), `sdrdrv` (+EE callback loop),
  `audsrv`, `ps2snd`, `clearspu`, `ahx` (+EE client), `poffsim`.
- Expansion/network/USB: `dev9`, `atad`, `hdpro_atad`, `poweroff`,
  `extflash`, `smap` (modular and netdev flavors), `netman`, `ps2ips` (own IPv4/TCP/UDP
  stack + DNS over modular smap), `smbman` (SMB1 client filesystem),
  `usbd` (OHCI host), `usbmload`,
  `usbhdfsd` (USB mass storage → BDM device `usb`, FAT via
  `bdmfs_fatfs`), `mx4sio_bd` (SD-over-SIO2 BDM), USB mouse/keyboard/
  camera, `secrman`/`secrsif`/`sec_checker`, `sior`.

## Rust `std` on the EE (experimental)

`std` can be built for the EE on top of the SDK: `std-ps2/` holds the
patch series over the toolchain's `library/` sources (a PS2 PAL plus the
bare-metal pieces) and `std-sample/` a standalone workspace with
samples. As of 2026-12-18 it links and runs on PCSX2 with `println!`,
loader args, `Instant`/`SystemTime`/`sleep`, the panic handler and
`std::fs` over the IOP fileio service (open/read/metadata verified on
PCSX2; writes are blocked there because `host:` is read-only and no
memory card is reachable in the `-elf` setup). The app links
`prussia-std-support` (timer/sleep/fs hooks) and `prussia_rt` (args
hook). Threads are blocked: the R5900 has no LL/SC, and std's thread/sync
machinery relies on atomic read-modify-write operations (PCSX2's
interpreter does not run them reliably either; a spawn hangs before
reaching any platform hook). `std::net` is ported over the `ps2ips`
stack (TCP/UDP/DNS hooks in `prussia-std-support`): it builds and runs on
PCSX2 returning stack errors without a LAN; real TCP/UDP traffic needs
hardware with the network cable. See `spec/SPEC-rust-std-v4.md` and
`std-ps2/notes/build.md`.

Known limit: the R5900 has no LL/SC, so the atomic read-modify-write
paths std pulls in are not executable on real hardware (PCSX2's
interpreter runs them, its recompiler skips them). This is an open
question of the std port.

## Roadmap: remaining parity work

The V3 implementation waves are complete at build/PCSX2 evidence level:
iomanX/FSEXT foundations, filesystem completion (incl. exFAT
read/write),
APA/PFS, CDVD DNAS/DVD9, DNS in `ps2ips`, `libc-complete`
(pthread cond/TLS, RTC epoch, full stdio/printf), `ee-remaining`
(`prussia_math3d`, runtime `prussia_elfloader`, draw surface audit) and
IOP build variants as cargo features (1300/2000/nano/mini/verbose).

What remains is hardware-gated:

- **Hardware verification campaign (final gate)**: run the sample chains
  on a real PS2 (OPL/USB) so IOP entry points actually execute; PCSX2
  evidence so far is mostly build + load. Known open HW issues: display
  black-screen on the test slim (static diff vs ps2sdk HEAD found
  and fixed 32-bit GS register accesses where upstream uses single
  64-bit stores, broken `ld`/`sd` stub helpers, an EE-fileio
  `rom0:ROMVER` hang before display init (now the upstream SIF
  heap read), and an unbounded SIF bind wait; `HW_T28` rebuilt
  with the fixes (single end-of-run mc0 flush + on-screen hex
  readout), HW confirmation run pending) and SIF2 IOP-to-EE reads after
  uLaunchELF launch (confirmed again by `HW_T26` hanging on a
  `rom0:ROMVER` read; writes/flushes work).
- **Remaining IOP ports**: none in the portable queue. The last two,
  `cdvdstm` and `xatapi`, were ported on 2026-12-17; both IRXs link and
  load on PCSX2 (`modres=0`). `xatapi` drives the DEV5 SPEED ATAPI
  hardware of the PSX DVR, which neither the test slim nor PCSX2
  emulates, so its runtime is hardware-gated beyond the test setup.
  `vmcman`, `xfromman`, `libsnd2`, `sdhd` and `rspu2drv` are ported at
  least at load level (xfromman runtime needs X-Flash hardware absent
  on the test console; `libsnd2`/`sdhd`/`rspu2drv` are load-tested on
  PCSX2). `netfs`, `smbman` and `spduart` are ported at load level;
  their runtime paths need a LAN cable / DEV9 modem respectively.
  Runtime verification of already-ported drivers (USB classes,
  multitap/remote, audible audio, MX4SIO/USB autoload, AHX playback,
  APA/PFS on images) is likewise hardware-pending.
- **Platform extras — excluded (decision, 2026-12-15)**: arcade
  CoinOp modules, PSX `dvrp`, Deckard/TOOL `xparam`, `secrman_arcade`
  and the PS1-mode `intrmanp`/`timrmanp` variants are **excluded**
  from Prussia's domestic-PS2 target. That hardware does not exist
  in a home PlayStation 2, so parity there cannot be verified
  beyond load/build evidence. This is a deliberate scope decision
  (V3.20), not an oversight; reopening it requires a separate
  historical-parity initiative with its own target hardware.

## License

Most of Prussia is MIT OR Apache-2.0 (see `COPYRIGHT`). `biostation` is
GPL-3.0. Code transliterated from ps2sdk keeps its Academic Free License 2.0
attribution. PS2, PlayStation and Emotion Engine are trademarks of Sony
Interactive Entertainment; this is an independent homebrew project and is
not affiliated with Sony.
