# `prussia_rt` - startup and PS2-specific routines

This crate contains startup routines to initialise the PS2 ready to hand over to your code.

## `main`
`prussia_rt` expects your program's entry point to be like this:

```rust
#[no_mangle]
fn main() -> ! {
    // Your code here.
}
```

I may later add a `cortex_m_rt`-style `entry!` macro or a `#[entry]` annotation.

## Startup order and arguments
Execution starts at `_start` (asm, `src/routines.S`), which sets the stack
pointer and jumps to `_rust_start`. `_rust_start` runs, in order:

1. Zeroes `.bss` (`START_OF_BSS`..`END_OF_BSS` from the linker script).
2. Saves the loader argument pointer (`$a0`, an `args::SArgsStart`) — see `src/args.rs`.
3. Calls your `main()`.

There is no `SetupThread`/`_gp` setup yet (ps2sdk's crt0 does both via
syscall 0x3c); programs relying on GP-relative small-data addressing are on
their own until `ee-kernel` lands. Likewise, kernel library inits that
ps2sdk runs in `_InitSys` (thread/TLB/alarm/debug patching) are *not* run
automatically — call them explicitly once `prussia_kernel` exists.

Arguments from the loader are available as `prussia_rt::args::args()`
(argc/argv, layout compatible with ps2sdk's `struct sargs`).

## Interrupts
`prussia_rt` provides `cortex_m`-style `interrupt::enable()`, `interrupt::disable` and 
`interrupt::free` functions to change the current interrupt status or call a closure in an
interrupt-free context.`

## TODO:
- Register access.
  - Coprocessor 0 register
  - Coprocessor 1 (FPU) control registers
  - Coprocessor 2 (VU0) control registers
- EE kernel syscalls.
  - Threading, based on those syscalls?
