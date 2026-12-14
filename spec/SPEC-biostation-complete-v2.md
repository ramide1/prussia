# Spec Delta: biostation-complete — V2 (iniciativa separada)

Status: proposed. Delta sobre V1 (`biostation` esqueleto con handlers
`unimplemented!`). **No es paridad de SDK**: es el proyecto BIOS libre del
repo; se lista acá solo para que el mapa de capacidades cierre sin huecos
sin asignar. Su planificación fina merece su propio capability-map.

## Objective
Que `biostation` deje de ser esqueleto: kernel EE mínimo propio
(excepciones/TLB/threading/syscalls) + módulos IOP en Rust desde
`SPEC-iop-*-v2` booteando hasta cargar un ELF EE de prueba sin BIOS Sony.

## Current Behavior
`biostation/src/main.rs` inicializa tablas de excepción (parcial),
handlers common/syscall sin implementar, carga `PILLGEN` de ROMDIR y
salta a su entry (ver `biostation/README.md`).

## New Behavior (por sub-fases, cada una con su spec hija al planificar)
- B1: dispatcher de excepciones completo (TLB refill, interruptos,
  syscall table de `kernel.h` con ~160 syscalls) y threading EE básico
  en el kernel propio.
- B2: heap/sema/eventflag/timers del kernel propio (reuso de conceptos
  de `prussia_kernel` pero ejecutándose en modo kernel).
- B3: IOP booteado por el propio biostation (UDNL mínimo en Rust:
  cargar `IOPRP` desde ROM local o host, módulos base en Rust).
- B4: loadfile/fileio/padman mínimos propios para correr `hello-rs`
  y `fileio_sample` contra biostation en PCSX2 (sin BIOS en el emulador
  es imposible: PCSX2 siempre inyecta su BIOS o HLE; la verificación
  realista es con dump de biostation como BIOS elegible en PCSX2).

## Referencia ps2sdk
`ee/kernel/{include,src}` (tabla de syscalls y semántica), módulos
`iop/system/*` (kernel IOP), `biostation` actual como base.

## Success Criteria (por sub-fase, al planificar)
- [ ] B1: ELF “hello” de `prussia_rt` corre sobre biostation en PCSX2
      usando un dump BIOS generado desde biostation.
- [ ] B4: `fileio_sample` rom0-read equivalente verde sobre biostation.

## Boundaries (delta)
- Ask first: cualquier cambio de alcance (esto puede ser meses de trabajo;
  no bloquear el cierre del SDK por biostation).
- Never: copiar código de la BIOS de Sony (binarios propietarios).

## Open Questions
- ¿Biostation se mantiene en el repo principal o se separa a su propio
  repo/historial cuando B1 arranque?
