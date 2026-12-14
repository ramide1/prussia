# Spec Delta: iop-drivers — V2

Status: proposed. Delta sobre V1; depende de `SPEC-iop-kernel-v2` y
`SPEC-ee-rpc-server-v2` (para callbacks EE cuando aplique).

## Objective
Reescribir en Rust los módulos IOP de ps2sdk que el EE necesita, en orden
de dependencia, para que un homebrew completo no dependa de `.irx` en C:
primero entrada y almacenamiento básico, después red/USB.

## Current Behavior
V1 carga `.irx` de ps2sdk/BIOS vía `prussia_sif::bootstrap` (sio2man,
padman, mcserv, mcman, sdrdrv ya probados como carga; sus hilos no
registran servers en el boot `-elf` de PCSX2, ver capability-map).

## New Behavior (crates `prussia_iop_*`, un crate por driver)
Fase A — entrada y servicios base:
- `sio2man` (SIO2 pad/memory-card serial hardware driver).
- `padman` (freepad: NEW+OLD RPC servers, frame DMA al EE).
- `mcserv` + `mcman` (memory card detect/read/write/fs vía mcserr).
Fase B — almacenamiento:
- `cdvdman` + `cdvdfsv` (CD/DVD, filesystem ISO9660 + El Torito).
- `fileio` drivers (`bdm`, `bdmfs_fatfs/vfat`, `devfs`, `romdrv`, `cdfs`
  bridge) para `host:`/USBmsd en EE vía `prussia_fileio`.
Fase C — sonido:
- `sdrdrv` + `libsd` (SPU2 voice/effect engine tras `prussia_sdr`).
Fase D — DEV9/red/USB (con `SPEC-network-v2`/`SPEC-devices-complete-v2`):
- `dev9` + `atad`/`hdpro_atad` (HDD), `smap` + `netman` + `ps2ips`,
  `usbd` + mass storage drivers (`usbhdfsd`).

Cada driver: mismo sid/protocolo RPC y mismos nombres de device
(`mc0:`, `host:`, `cdrom:`) que el original ps2sdk, para que los clientes
EE de V1 funcionen sin cambios.

## Referencia ps2sdk
`iop/sio/sio2man`, `iop/input/padman`, `iop/memorycard/{mcserv,mcman}`,
`iop/cdvd/{cdvdman,cdvdfsv,cdfs}`, `iop/fs/{fileio,bdm,bdmfs_vfat,devfs,
romdrv}`, `iop/sound/{sdrdrv,libsd}`, `iop/dev9/*`, `iop/network/{netman,
smap,ps2ips…}`, `iop/usb/*`. Estructura de build: `iop/Rules.make`.

## Success Criteria (por driver)
- [ ] El `.irx` Rust carga vía `exec_module_buffer` y el cliente EE de V1
      (pad/fileio/sdr/cdvd según aplique) opera contra él igual que contra
      el original (mismo sample de Fase 5–8 en verde).
- [ ] `file` reconoce el artefacto como IOP module y `srxfixup --irx1`
      lo acepta sin parches.

## Boundaries (delta)
- Ask first: orden de fases y cuál driver se prioriza tras Fase B.
- Never: cambiar sids/nombres de device respecto del original (rompería
  compatibilidad de los clientes EE ya verificados).

## Open Questions
- ¿Alcance mínimo de Fase D para “SDK completo” (¿smb/udptty quedan fuera?)
