# Spec Delta: erl-loader — V2

Status: proposed. Delta sobre V1 (`prussia_sif::bootstrap` carga `.irx`
enteros; no hay ELF relocatable EE).

## Objective
Portar `ee/erl` + `ee/erl-loader` (+ variante `ee/elf-loader`): cargar y
relocalizar ELF EE reubicables (ERL) en runtime desde buffers del EE,
resolviendo símbolos contra la tabla del programa principal — el
equivalente a módulos dinámicos para futuras librerías cargables.

## Current Behavior
Solo carga de módulos IOP completos vía loadfile (que ya relocaliza IRX
en el IOP). En el EE, todo se linkea estático.

## New Behavior (crate `prussia_erl`)
- Parser ELF32 MIPS (LE) mínimo: secciones, símbolos, relocaciones
  (`R_MIPS_32`, `R_MIPS_HI16/LO16`, `R_MIPS_PC16`, `R_MIPS_JALR` según
  `erl.c`/`lookupa.c` de ps2sdk), hash table de símbolos exportados.
- `Erloader::load(buffer) -> Result<ErModule>` asignando memoria del
  heap EE (`prussia_alloc` si el binario lo instala; si no, arena del
  llamador), `find_symbol(name)`, `unload` con reciclado de memoria
  (`recycle.c` como referencia).
- `elf-loader` simple: cargar un ELF EE plano (no-ERL) en una dirección
  destino y saltar a su entry (para loaders/hot-swap, no para el flujo
  normal de `hello-rs`).
- Server side: si un ERL provee RPC, se registra vía
  `SPEC-ee-rpc-server-v2` (fuera de esta spec su implementación).

## Referencia ps2sdk
`ee/erl/src/{erl,hashtab,lookupa,recycle}.c`, `ee/erl/include/erl.h`,
`ee/erl-loader`, `ee/elf-loader/src/elf.c`, samples en `ee/erl/samples`.

## Success Criteria
- [ ] Un `.erl` de prueba (construido con la toolchain ps2dev en el
      pipeline de assets, o un mini-ELF armado en el test) se carga,
      su símbolo `erl_test_add` se resuelve y devuelve el valor esperado
      en PCSX2.
- [ ] Cargar un ERL con símbolo faltante devuelve error tipado sin crash.

## Boundaries (delta)
- Ask first: política de memoria (arena del llamador vs heap global).
- Never: ejecutar ERLs no validados sin chequeo de rangos de relocación.

## Open Questions
- ¿Hace falta `elf-loader` además de ERL, o ERL cubre el caso de uso
  (hot-loading) del SDK? (propuesta: solo ERL en V2.0; elf-loader si un
  sample lo justifica).
