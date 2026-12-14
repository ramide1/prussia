# Spec: devices-rpc — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Clientes RPC para los dispositivos periféricos habituales de un homebrew:
CDVD, memory card, HDD y poweroff — agrupados porque comparten patrón SIF y
cada uno se cierra con su propio sample mínimo.

## Referencia ps2sdk
Headers: `ee/rpc/cdvd/include/libcdvd.h` (+ `common/include/libcdvd-*.h`),
`ee/rpc/memorycard/include/libmc.h` (722 líneas: `mcGetInfo`, `mcOpen`,
`mcRead/Write`, iconos en headers `common/include/libmc-common.h`),
`ee/rpc/hdd/include/*.h` (+ `common/include/hdd-ioctl.h`),
`ee/rpc/poweroff` (`common/include/pwroff_rpc.h`), `ee/rpc/secr`, `sior`, `remote`,
`camera` (solo si el Plan los prioriza). IOP servers: existentes.

## Estado actual / gap
Nada, salvo los canales DMA SIF crudos en `prussia_dma`.

## API a implementar (crate nuevo `prussia_devices`, submódulos por cliente)
- `cdvd`: estado de bandeja/disco, lectura de TOC mínima según `libcdvd.h`.
- `mc`: `get_info`, open/read/write/seek sobre icono y datos (equivalente `libmc`).
- `poweroff`: apagar/resetear vía RPC (equivalente `pwroff_rpc`).
- `hdd`: solo si el sample V1 lo requiere; si no, queda como submódulo vacío documentado (V2).

## Success Criteria
- [ ] Samples mínimos por submódulo en PCSX2: `mc` lista/formatea-checkea una
      memory card virtual; `cdvd` reporta estado sin disco; `poweroff` no se
      prueba apagando el emulador a mitad de CI — criterio: bind + llamada de
      solo lectura ok en los tres.
- [ ] Dispositivo ausente ⇒ `Err` tipado por submódulo, sin hang.

## Out of Scope
- Filesystems sobre HDD/USB (lado IOP), `secr`/anti-cheat, cámara/remote, streaming CDVD avanzado (cdvdstm).

## Open Questions
- ¿HDD entra en V1 o queda V2? (Plan; PCSX2 con HDD virtual es fricción extra)