# Prussia - a Rust PS2 SDK.

I can be found in the Freenode IRC channel #psugnd, or in the EmuDev discord (https://discord.gg/dkmJAes).

## Lift Pitch - Why use Rust on the PS2?

- The PlayStation 2 is fairly cheap (~£40) at current prices, making it easy to obtain. It has many features: a capable GPU, embedded SIMD units, sound, controller, network and memory card support.
- Rust is a modern language with a large ecosystem, and its emphasis on safety avoids a whole class of bugs. It is also fast, being competitive with C and C++.
- Rust can be used to express side-effects of the PS2's hardware and avoid things like DMA reading unallocated memory.

## Okay, how do I get started?

### Prerequisites: PS2

You will need a memory card that has Free MCBoot to load unsigned code (memory cards with Free MCBoot installed can be found cheaply on eBay), and a *high-loading* (`LOADHIGH = 1` in the Makefile) version of [PS2Link](https://github.com/ps2dev/ps2link) on the PS2 memory card.

On your computer, you will need Linux (On Windows, a Linux VM may work, but WSL currently does not; macOS is untested), [PS2Client](https://github.com/ps2dev/ps2client), [binutils for MIPS](https://ftp.gnu.org/gnu/binutils/) and [nightly Rust](https://doc.rust-lang.org/book/appendix-07-nightly-rust.html#rustup-and-the-role-of-rust-nightly).

### Prerequisites: PC

You will need a *legal* PS2 BIOS dump, plus [PCSX2](https://pcsx2.net), [binutils for MIPS](https://ftp.gnu.org/gnu/binutils/) and [nightly Rust](https://doc.rust-lang.org/book/appendix-07-nightly-rust.html#rustup-and-the-role-of-rust-nightly).

The PCSX2 first-time wizard will let you select your BIOS.

### Creating a project

As Prussia is not currently on crates.io, create a new project with `cargo new --bin project_name` in the Prussia root directory. Then copy `ps2.json` (which can be found in the `hello-rs` project) into your new project's root directory.

### An example project

Prussia does not (yet) support the Rust Standard Library, so you will be working in `#![no_std]` land.

Here is a bare-bones example `src/main.rs`:
```rust
#![no_std]
#![no_main]

extern crate panic_halt;
extern crate prussia_rt;

#[no_mangle]
fn main() -> ! {
    loop {}
}
```
Plus an example `Cargo.toml` to go with it:
```toml
[package]
name = "project_name"
version = "0.1.0"
authors = ["John Smith <john.smith@example.com>", "Jane Bloggs <jane.bloggs@example.com>"]
edition = "2018"

[dependencies]
panic-halt = "0.2.0"
prussia_rt = { path = "../prussia_rt" }

[profile.dev]
panic = "abort"

[profile.release]
panic = "abort"
```
And `.cargo/config.toml`:
```toml
[build]
target = "./ps2.json"

[unstable]
build-std = ["core", "compiler_builtins"]
build-std-features = ["compiler-builtins-mem"]
```

### Building your project

To build your project, run `cargo build` from the root directory of your crate.

### Running your project: PS2: PS2Link

You will need to launch PS2Link through either a Free MCBoot entry/hotkey (both of which can be set through the Free McBoot Configurator), or through uLaunchELF. It will block until it can configure the network, so if it does not show "Ready" after about 10 seconds, make sure your Ethernet cable is plugged in (if you have an SCPH-3xxxx console which does not come with an Ethernet port, you can get an Ethernet adapter which plugs into the back).

You will also need to find the name of your executable, which should be in `target/ps2/debug/`.

When PS2Link shows "Ready" on the screen, `ps2client execee host:path/to/executable`, and PS2Link will download and run your executable.

At the moment you will need to reset your console to run a new program, but when yielding support is implemented in PruSSia, then you could use `ps2client reset` to return to PS2Link.

### Running your project: PS2: uLaunchELF

You can also put your executable on a FAT32-formatted USB stick, and run it through the menus of uLaunchELF, although there is no possibility of remotely resetting your program after you have finished; you will need to use the power button to reset the console.

### Running your project: PCSX2

PCSX2 offers a "Run ELF" option under the System menu, that will let you select your executable to run. 

## Features

Prussia now covers the EE-side surface of [ps2sdk](https://github.com/ps2dev/ps2sdk)
(C reference implementation) in Rust:

- Startup/bootstrapping, COP0, interrupts (`prussia_rt`, incl. loader `argc`/`argv`)
- EE kernel syscalls: threads, semaphores, event flags, timers/alarms,
  cache/TLB/OSD wrappers, INTC/DMAC handlers (`prussia_kernel`)
- Global allocator over the EE heap (+ C ABI `malloc` family) (`prussia_alloc`)
- DMAC: GIF/VIF/SIF/IPU/SPRAM channels with ownership-typed transfers (`prussia_dma`)
- INTC MMIO (`prussia_intc`), EE debug port + SIO serial + shared panic handler (`prussia_debug`)
- SIFCMD transport + RPC client, IOP bootstrap (loadfile/iopheap/reset) (`prussia_sif`)
- File I/O client over the IOP fileio server (`prussia_fileio`)
- GS display init, VRAM allocator, GIF packed-mode packets, vsync (`prussia_gs`)
- Peripheral clients: pad (OLD+NEW padman protocols), CDVD, memory card via fileio,
  poweroff, SDR/SPU2 remote (`prussia_pad`, `prussia_devices`, `prussia_sdr`)
- Generated peripheral access crate from `ps2.xml` (`playstation2-pac-rs`, via `make gen_svd`)
- `biostation`: work-in-progress free BIOS replacement (separate effort)
- `hello-rs`: example/smoke binaries per subsystem (`src/bin/*_sample.rs`)

Build (nightly Rust + MIPS GNU binutils on PATH, see `.github/actions/setup-build-env`):

```sh
cargo build --release -p hello-rs
cargo build --release -p biostation
```

Specifications and the capability audit against ps2sdk live in `spec/`
(start with `spec/capability-map.md`); implementation plan in `tasks/`.

## Still TODO (V2)

- IOP modules written in Rust (IOP currently reuses ROM/ps2sdk `.irx` modules)
- VU0/VU1 microcode + `libvux`, `font`, `mpeg`/IPU, `erl` relocatable ELF loader
- Networking (`tcpip`/`netman`), HDD/DEV9, audsrv streaming
- EE-side RPC servers (callbacks), `lab`/`erl-loader` equivalents
- Completing `biostation` into a bootable BIOS
