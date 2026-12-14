# Spec Delta: devices-complete — V2

Status: proposed. Delta sobre V1 (`prussia_devices` cdvd básico + mc vía
fileio + poweroff sin callback). Depende de `SPEC-ee-rpc-server-v2`
(callbacks) y, para HDD, de `SPEC-iop-drivers-v2` Fase D.

## Objective
Cerrar CDVD y memory card con la superficie real de ps2sdk:
lectura de disco por streaming, búsqueda ya hecha en V1, y `libmc`
RPC completo (info/formato/iconos) reemplazando el subconjunto vía fileio.

## Current Behavior
- cdvd: `init` + `disk_ready` + `search_file` (audit de cierre).
- mc: wrappers `mc0:` sobre `prussia_fileio` (open/read/write/getstat).
- poweroff: bind + enable; sin callback EE.

## New Behavior
- `cdvd::read`: lectura por DMA asíncrona tipo `sceCdRead` (n-cmd
  `CD_SERVER_READ`): buffer destino EE vía `prussia_dma` token, espera
  por callback-sema; `read_sync` sincrónico como convenience.
- `cdvd::tray`: `sceCdTrayReq` (open/close) vía s-cmd; `get_disk_type`
  vía el comando correspondiente de `ncmd.c`.
- `cdvd` callbacks: hilo de callback EE (`sceCdInitEeCB` equivalente)
  usando `prussia_kernel::thread` + semáforo, eventos `SCECdComplete`/
  `CdlDataReady`/`CdlDiskError`.
- `mc` RPC: port de `ee/rpc/memorycard/src/libmc.c` — bind al server mc
  (sid según `libmc` moderno), `get_info` (type/free/format vía ioctl
  `FIO_MCDINFO` o RPC según el mcman cargado), open/read/write por RPC,
  `format`, iconos (`mcGetIcon`/`mcPutIcon` si el header los expone).
- `hdd`: cliente `libhdd` (APA) sobre el driver DEV9/ATA de
  `SPEC-iop-drivers-v2` Fase D: attach, particiones, open/read/write.

## Referencia ps2sdk
`ee/rpc/cdvd/{include/libcdvd.h,src/{libcdvd,ncmd,scmd}.c}`,
`common/include/libcdvd-{common,rpc}.h`, `ee/rpc/memorycard/src/libmc.c`
+ `include/libmc.h`, `ee/rpc/hdd` (cliente) — verificar paths al implementar.

## Success Criteria
- [ ] CD: `search_file("SYSTEM.CNF")` + `read` de los primeros bytes del
      archivo contra un disc image de prueba en PCSX2 (o documentar que
      el boot `-elf` sin disco lo impide y verificar en HW).
- [ ] MC: `get_info` devuelve tipo/free/format de la memcard virtual
      (con mcman Rust o de ps2sdk cargado vía bootstrap).
- [ ] HDD: attach + lectura de partición APA en entorno con DEV9 emulado
      (o desvío documentado si PCSX2 ELF no lo expone).

## Out of Scope
- Streaming de video MPEG (va en `SPEC-mpeg-v2`); quemado de CD (no existe en ps2sdk).

## Open Questions
- ¿Prioridad: cdvd-read o mc-rpc primero? (propuesta: cdvd-read, desbloquea samples de disco).
