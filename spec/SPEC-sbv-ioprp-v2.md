# Spec Delta: sbv-ioprp — V2

Status: proposed. Delta sobre V1 (`prussia_sif::bootstrap` sin sbv;
en PCSX2 los `.irx` unsigned cargan igual, en hardware la BIOS los rechaza).

## Objective
Equivalentes a `ee/sbv` (parches SBIOS para cargar módulos no firmados y
fileio sin restricciones), `ee/iopreboot` (reboot del IOP con imagen
propia) e `ee/ioprpgen` (generar la imagen IOPRP desde módulos) —
necesarios para que el flujo de V1 (`exec_module_buffer`) funcione en
hardware con BIOS retail, no solo en PCSX2.

## Current Behavior
`exec_module_buffer` asume IOP receptivo (PCSX2/BIOS permisiva).
Sin parches, en hardware retail la carga de `.irx` unsigned vía loadfile
falla por chequeo de firma del SBIOS.

## New Behavior (en `prussia_sif::bootstrap`)
- `sbv::init()`: aplicar los parches de `ee/sbv/src/*.c` en el orden de
  `sbvInit` — la mayoría son escrituras a memoria del kernel EE/BIOS:
  portarlos como escrituras tipadas donde el mecanismo sea datos, y
  vendorizar los blobs con aviso AFL donde sea código (`patch_*` que
  copian stubs a RAM del kernel). Requiere revisar cada parche en Plan
  y clasificarlo: dato (portar) vs blob (vendorizar) vs obsoleto.
- `iop_reboot(image: &[u8])` (`SifIopReset` con `rom0:UDNL` + imagen
  IOPRP generada) e `ioprpgen` como herramienta host en el repo
  (binario Rust `xtask`-like bajo `tools/` o crate con `[[bin]]`) que
  concatena `.irx` en formato IOPRP aceptado por UDNL.

## Referencia ps2sdk
`ee/sbv/{include,src}`, `ee/iopreboot/src`, `ee/ioprpgen/{include,src}`,
`ee/kernel/src/iopcontrol.c` (`SifIopReboot` ya portado en V1).

## Success Criteria
- [ ] En PCSX2: `sbv::init()` no rompe nada (regresión `sif_rpc` verde) y
      `iop_reboot` con una imagen generada por la herramienta propia
      vuelve a dejar el IOP respondiendo (bind loadfile OK tras reboot).
- [ ] En hardware (si disponible): carga de un `.irx` unsigned sin
      PS2Link previo; si no hay HW, criterio queda como verificación
      manual documentada, no bloqueante de V2.

## Boundaries (delta)
- Ask first: vendorizar blobs de parches (AFL) vs reimplementar cada uno.
- Never: aplicar parches destructivos sin guarda de versión de BIOS
  cuando el parche dependa de ella (leer `extern` de versión primero).

## Open Questions
- ¿Cuántos parches sbv siguen siendo necesarios con los kernels actuales
  de PCSX2/BIOS recientes, o alcanza con un subset?
