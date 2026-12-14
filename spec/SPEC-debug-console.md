# Spec: debug-console — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Salida de consola EE reutilizable para debugging y para el `panic_handler`:
imprimir por el debug port (ya existe) y/o por tty/sio según el entorno
(PCSX2 vs PS2Link), con una sola API `fmt::Write`.

## Referencia ps2sdk
`ee/kernel/include/tty.h` (`sceTtyInit/Write/Read`), `sio.h` (`sio_putc/getc`,
`sio_write/read`, `sio_puts/gets/flush`, `sio_init`), `deci2.h` (solo si el Plan
lo trae a V1), `common/include/ps2_debug.h`.

## Estado actual / gap
`prussia_debug::EEOut` escribe byte a byte en `0x1000_f180` (volatile). Sin
lectura, sin sio, sin panic handler compartido (cada binario define el suyo,
ej. `biostation`).

## API a implementar (extender `prussia_debug`)
- `EEOut` se mantiene (compatibilidad con biostation).
- `Sio`/tty: init con baudrate/paridad del estilo de `sio_init`, `write`/`read`
  byte y bloque, `flush`; lectura no bloqueante donde `sio_getc` la soporte.
- `pub fn panic_handler(info: &PanicInfo) -> !` reutilizable (imprime por consola
  y aborta con `core::intrinsics::abort`, criterio: el emulador/hardware lo ve frenar).
- Selección de backend por cfg/feature, no por runtime mágico: documentar cuál
  usa PCSX2 y cuál PS2Link.

## Success Criteria
- [ ] Sample: `writeln!` a consola + lectura de una línea por sio/tty en PCSX2,
      y panic deliberado que imprime el `PanicInfo` antes de abortar.
- [ ] `biostation` puede adoptar el panic handler compartido sin cambiar su salida.

## Out of Scope
- `deci2` completo, logging estructurado, salida a host: vía PS2Link más allá del puerto EE existente.

## Open Questions
- ¿Backend por defecto en PCSX2: puerto `0x1000_f180` o tty? (verificar en Plan con un sample)
