# Spec: input-pad — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Leer el mando de la PS2 desde el EE como cliente RPC del módulo IOP de pad:
estado de conexión, botones analógicos/digitales y modos de vibración.

## Referencia ps2sdk
`ee/rpc/pad/include/libpad.h`: `padInit/End`, `padPortInit/Open/Close`,
`padGetState/Connection`, `padRead`, `padEnterPressMode`, `padSetMainMode`,
`padInfoAct/Mode`, `padSetActDirect/Align`, `padGetButtonMask`,
`padReqStateInt/StateInt`; structs `padButtonStatus`, `padArea`.
Lado IOP: `ee/rpc/pad` + driver IOP padman (externo, ya existe en la consola).

## Estado actual / gap
Nada: ni cliente RPC ni tipos de botón.

## API a implementar (crate nuevo `prussia_pad`, cliente de `prussia_sif`)
- `Pad::init()`, `Pad::open(port, slot) -> Pad`, `state() -> PadState`,
  `read() -> Buttons` (digitales bitflags + sticks analógicos).
- `enter_press_mode`/`set_main_mode`/`vibration` solo si el sample los ejercita.

## Success Criteria
- [ ] Sample en PCSX2: loop que imprime estado/botones por `debug-console` al
      pulsar (o `Disconnected`==sin mando cargado en PCSX2, documentado).
- [ ] Puerto sin mando devuelve estado tipado, no error fatal.

## Out of Scope
- Mouse/keyboard/multitap/remote (`ee/rpc/{mouse,keyboard,multitap,remote}`), `inputx`, efectos avanzados DualShock.

## Open Questions
- PCSX2 sin pad virtual configurado: el sample debe degradar a `Disconnected` sin colgarse (criterio: no bloquear en `padRead`).