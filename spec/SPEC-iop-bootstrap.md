# Spec: iop-bootstrap — V1

Status: proposed. Contrato global: `capability-map.md`. Decisión: **V1 no reimplementa los IOP, los carga**.

## Objective
Poner en marcha el IOP desde el EE: reboot del IOP y carga/arranque/descarga de
módulos `.irx` existentes, equivalente a `sbv` + `ioprpgen` + `iopreboot` de
ps2sdk, para que los clientes RPC (`sif-rpc`, `file-io`, …) tengan contra qué hablar.

## Referencia ps2sdk
`ee/kernel/include/loadfile.h` (`SifLoadFileInit`, `SifLoadModule`,
`SifLoadStartModule`, `SifLoadModuleBuffer`, `SifStopModule/SifUnloadModule`,
`SifSearchModuleByName/Address`, `SifExecModuleFile/Buffer`, `SifLoadElf*`),
`ee/kernel/include/iopcontrol.h` (`SifIopReset`), `ee/sbv` (parcheo del SBIOS
para módulos no oficiales), `ee/ioprpgen`, `ee/iopreboot`.

## Estado actual / gap
Nada. Ni reset del IOP, ni carga de módulos, ni parches SBIOS.

## API a implementar (submódulo `bootstrap` del crate `prussia_sif`)
- `iop_reset(arg) -> Result` y `load_module(path | buffer, args) -> Result<ModuleId>`,
  `start/stop/unload/search` con los tipos de `loadfile.h` (`t_ExecData` si hace falta).
- Carga desde buffer embebido (`include_bytes!` del `.irx`) y desde path
  (`host:`/`memcard:` según el loader) — en V1 alcanza uno, decidir en Plan.
- Parche SBIOS (`sbv`): solo los parches que verifique el sample; documentar cuáles.

## Success Criteria
- [ ] Sample en PCSX2: reset del IOP, carga de un `.irx` externo (artefacto de
      ps2sdk, path/buffer configurable, **no construido por este repo en V1**),
      arranque ok y primera respuesta útil vía `sif-rpc`.
- [ ] Recargar/descargar el módulo sin crash del IOP (stop+unload en el sample).

## Out of Scope
- Construir módulos IOP en Rust (V2), cifrado (`*Encrypted`), `SifLoadElfPart`, generación ioprp propia.

## Open Questions
- Origen del `.irx` de prueba en PCSX2: ¿buffer embebido en el ELF o archivo host? (Plan — afecta reproducibilidad)
- ¿PCSX2 ya trae el IOP inicializado por su BIOS EE? Verificar empiricamente antes de exigir `SifIopReset`.
