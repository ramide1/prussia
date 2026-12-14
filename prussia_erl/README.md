# prussia_erl — relocatable ELF (ERL) loader for the EE

Rust equivalent of ps2sdk `ee/erl`: loads ELF32 LE MIPS
relocatable objects (`ET_REL`) from a memory buffer (or file via
fileio), lays out their `PROGBITS`/`NOBITS` sections, applies
`R_MIPS_32`/`R_MIPS_26`/`R_MIPS_HI16`/`R_MIPS_LO16` relocations,
resolves external symbols against host globals
(`add_global_symbol`) and previously loaded modules, flushes the
caches (`FlushCache(0)` + `FlushCache(2)`, as `erl.c` does), and
can unload modules back to the allocator.

Deviations from ps2sdk `erl.c`:

- Unresolved external relocations fail the load with a typed
  `ErlError::UnresolvedSymbol` instead of ps2sdk's deferred
  "loosy" fixups. Register providers before loading dependents.
- Symbol storage is a vector scan, not a hash table.

## Test module (`hello-rs/assets/test.erl`)

Hand-written MIPS assembly exercising an internal function, a
`HI16`/`LO16` data access to its own `.data` object, and a
`HI16`/`LO16` reference to an external host data symbol:

```asm
    .text
    .globl erl_test_add
    .type erl_test_add,@function
erl_test_add:
    addu $2,$4,$5
    jr $31
    nop

    .globl erl_test_get
    .type erl_test_get,@function
erl_test_get:
    lui $2,%hi(erl_test_value)
    lw $2,%lo(erl_test_value)($2)
    jr $31
    nop

    .globl erl_test_get_host
    .type erl_test_get_host,@function
erl_test_get_host:
    lui $2,%hi(erl_host_value)
    lw $2,%lo(erl_host_value)($2)
    jr $31
    nop

    .data
    .globl erl_test_value
    .type erl_test_value,@object
erl_test_value:
    .word 41
```

Rebuild (GNU binutils for `mips64el-none-elf`, numeric register
names are this GAS build's default):

```sh
mips64el-none-elf-as -32 -EL -o hello-rs/assets/test.erl test.s
```

`hello-rs/src/bin/erl_sample.rs` embeds the result with
`include_bytes!`, registers `erl_host_value`, loads it and calls
`erl_test_add(19, 23)`, `erl_test_get()` and
`erl_test_get_host()` — all must return 42/41/42 on PCSX2.

## PCSX2 limitation: outbound calls from loaded code

During development, an ERL function calling back into the host
(and even into another ERL function) via `jal`/`jalr` relocated
with `R_MIPS_26`/`HI16`/`LO16` hung PCSX2's EE recompiler in an
infinite loop (no EE exception; the relocated `jal` word itself
was verified correct by dumping it: `0x0c0403a5` for a host
function at `0x100e94`). Inbound calls from the host into ERL
code work fine. This matches the other documented PCSX2 `-elf`
boot limitations (late IOP module entry points, TIM3 alarms).
The loader's `R_MIPS_26` handling follows `erl.c` exactly and is
expected to work on hardware. The sample above therefore
exercises external resolution through a data reference instead
of an outbound call.
