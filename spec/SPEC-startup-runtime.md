# Spec: startup-runtime — V1

Status: proposed. Contrato global (commands, estilo, testing, boundaries): `capability-map.md`.

## Objective
Que un binario Prussia arranque como un ELF EE de ps2sdk: reciba argc/argv del
loader (PS2Link/PCSX2/uLaunchELF), tenga GP y estado inicial correctos, y ejecute
el orden de init equivalente a `_InitSys`. Hoy `prussia_rt` solo zero-ea `.bss`
(`_start` en asm → `_rust_start` → `main`) e ignora los argumentos.

## Referencia ps2sdk
`ee/startup/include/startup.h` (`struct sargs {argc, argv[16], payload[256]}`,
`sargs_start {pid, sargs}` para PS2Link vía `__start`), `ee/kernel` `_InitSys`
corre `InitThread`, `InitTLB`, `InitAlarm`, `InitDebug`.

## Estado actual / gap
`prussia_rt/src/lib.rs`: `_rust_start()`, `zero_bss`, COP0, interrupts, atomics.
Sin args, sin GP setup documentado, sin hooks de init.

## API a implementar (crate existente `prussia_rt`)
- `pub struct Args` + `args() -> &Args` (o iterador `argv`), parseando `sargs`/
  `sargs_start` según el modo de carga; símbolos y offsets tomados de `startup.h`.
- Punto de entrada compatible: `#[no_mangle] fn main() -> !` se mantiene; opcional
  `fn main(args) -> !` solo si no rompe a `hello-rs`/`biostation` (decidir en Plan).
- Hook de init del programa temprano documentado (equivalente a los `Init*` que el
  usuario debe llamar, si no los corre `_rust_start`).

## Success Criteria
- [ ] Sample traducido de `ee/kernel/samples/nanoHelloWorld` (y variante args)
      corre en PCSX2 e imprime argc/argv recibidos.
- [ ] `cargo build --release -p hello-rs` y `-p biostation` siguen verdes sin
      cambios de API que los rompan.
- [ ] Carga por PS2Link documentada en el sample (modo `sargs_start`) o explícitamente fuera de alcance con motivo.

## Out of Scope
- `ExecPS2`/`LoadExecPS2`/`ExecOSD` (van en `ee-kernel`), `sbv` (va en `iop-bootstrap`).

## Open Questions
- ¿`_rust_start` corre los `Init*` automáticamente o se expone `init()` explícito? (Plan)
