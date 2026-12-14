# Spec Delta: input-extended — V2

Status: proposed. Delta sobre V1 (`prussia_pad` padman OLD/NEW).
Depende de `SPEC-iop-drivers-v2` Fase A (padman/sio2man residentes o Rust).

## Objective
Completar la familia de entrada de ps2sdk además del gamepad:
mouse, keyboard, multitap y remote (DVD remote), con la misma forma
(cliente RPC tipado + tipos de estado) que `prussia_pad`.

## Current Behavior
Solo gamepad. Sin mouse/keyboard/multitap/remote/camera.

## New Behavior
- `prussia_pad::mouse`: bind al server mouse (sid de `libmouse.h`),
  `get_state`/`read` (botones + dx/dy) con `MouseStatus` tipado.
- `prussia_pad::keyboard`: bind keyboard, `get_state`/`read` (scancodes
  `KeyboardInfo`), eventos de tecla.
- `prussia_pad::multitap`: `get_max_port`/`get_state` por slot cuando
  hay multitap (delegar per-slot al cliente pad existente).
- `prussia_pad::remote`: lectura de botones del DVD remote
  (`librc`/`remote` RPC), mapeo a los mismos `btn::*` del pad cuando aplique.
- `camera`: solo si el header/sid está en ps2sdk EE (`ee/rpc/camera`):
  bind + get frame info; captura de frame queda fuera salvo que el
  sample canónico la exija (DMA a EE principal).

Cada submódulo: bind con retry acotado, `Err` tipado si el server no
está (mismo patrón que `prussia_pad::Pad::init`), sin cuelgues.

## Referencia ps2sdk
`ee/rpc/{mouse,keyboard,multitap,remote,camera}/{include,src}`,
`samples` de cada uno si existen; headers comunes en `common/include`
(`librm-common.h`, `sior-common.h`).

## Success Criteria
- [ ] Mouse/keyboard: bind + read de estado en PCSX2 (con sus `.irx`
      cargados vía bootstrap si el boot `-elf` no los trae) sin hang;
      estado `Disconnected` correcto sin dispositivo virtual.
- [ ] Multitap: `port_max` refleja la config (1 sin multitap).

## Out of Scope
- `input`/`inputx` legacy (equivalente cubierto por pad moderno).
- Drivers USB de entrada nuevos (van en `iop-drivers` Fase D si hacen falta).

## Open Questions
- ¿Camera entra en V2 o queda explícitamente fuera? (propuesta: fuera
  salvo muestra de uso real; el EyeToy es nicho).
