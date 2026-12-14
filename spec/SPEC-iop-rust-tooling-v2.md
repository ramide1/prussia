# Spec Delta: iop-rust-tooling — V2

Status: proposed. Hereda el contrato global de `capability-map.md`; delta sobre V1.

## Objective
Poder compilar módulos IOP (`.irx`) escritos en Rust con el mismo flujo que
V1 usa para cargar `.irx` de ps2sdk vía `prussia_sif::bootstrap`. Hoy los
`.irx` de `hello-rs/assets/` se construyen desde C con Docker `ps2dev/ps2dev`;
para que el SDK sea 100% Rust hace falta toolchain IOP propio.

## Current Behavior
EE en Rust completo (V1); IOP = módulos C de ps2sdk/BIOS cargados en runtime.

## New Behavior
- Target JSON `iop.json` (MIPS R3000 LE `mipsel-none-elf`, soft-float, o32)
  + `.cargo/config` por crate IOP; nightly + `build-std` igual que EE.
- Startup IOP en Rust: entry `_start(argc, argv)` de módulo IRX, setup de
  `gp` (símbolo `_gp` del linkfile IOP) y salto a `main` del módulo;
  `prussia_rt` no sirve (es EE): crate nuevo `prussia_iop_rt` mínimo.
- Empaquetado IRX: ELF Rust → strip → `srxfixup --rb --irx1` (herramienta
  ps2sdk, AFL) invocado desde `build.rs` o paso `make`-equivalente documentado;
  tabla de imports IRX generada desde una lista chequeada (`imports.lst`
  equivalente en Rust: macros que declaran imports por grupo export).
- Linkfile IOP (`iop/startup/src/linkfile` de ps2sdk como referencia) con
  `_gp`, secciones y entry IRX.

## Referencia ps2sdk
`iop/startup/{src/linkfile,include}`, `iop/Rules.make`, `iop/Rules.bin.make`,
`tools/srxfixup`, `common/include/irx.h` (formato de imports/exports),
ejemplo mínimo `iop/system/igreeting` / nuestro `testmod` en `/tmp`.

## Success Criteria
- [ ] `prussia_iop_rt` + un módulo Rust “blink” (escribe un marcador DMA a EE)
      se compila a `.irx` sin toolchain C, se carga con `exec_module_buffer`
      y responde (mismo criterio que el testmod C de Fase 5).
- [ ] El pipeline queda documentado en `prussia_iop_rt/README.md` con el
      comando exacto (cargo + srxfixup) y funciona desde un clon limpio
      con solo nightly + binutils + srxfixup de ps2sdk.

## Boundaries (delta)
- Ask first: vendorizar el binario `srxfixup` vs construirlo desde fuente ps2sdk.
- Never: depender de gcc-mipsel para compilar código Rust de módulos.

## Out of Scope
- Los drivers en sí (van en `SPEC-iop-kernel-v2`/`SPEC-iop-drivers-v2`).

## Open Questions
- ¿`srxfixup` como binario vendorizado (con aviso AFL) o reimplementación
  mínima en Rust del modo `--irx1`?
