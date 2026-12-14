# Spec Delta: kernel-completion — V2

Status: proposed. Delta sobre V1 (`prussia_kernel` + `prussia_rt`).

## Objective
Cerrar la paridad de kernel EE que V1 dejó parcial: threading real del
main vía `SetupThread` con GP correcto, alarmas del kernel (TIM3),
`_InitTLB`/funciones TLB completas, `rom0_info` y `osd_config` completos.

## Current Behavior
- `main` corre en el thread que el loader creó; `_start` solo setea SP.
- `prussia_rt::args` captura `$a0` del loader (con validación `plausible()`).
- Wrappers TLB/OSD/COP0/exec ya agregados en la auditoría de cierre
  (con la limitación de 4 args en `get_tlb_entry`).

## New Behavior
- `prussia_rt`: símbolos `_gp`, `_stack`, `_stack_size` en el linker script
  de usuario + llamada `SetupThread` (syscall 0x3c) desde `_start` asm o
  `_rust_start`, reproduciendo `__start` de ps2sdk (incl. `ExitThread`
  como root de retorno). GP correcto habilita small-data segura.
- `prussia_kernel::alarm`: dispatcher de alarmas TIM3 equivalente a
  `ee/kernel/src/srcfile/src/alarm.c` + blobs `eenull/srcfile` de ps2sdk
  (AFL, vendorizar con aviso) o reimplementación limpia del dispatcher
  con `SetAlarm` (0xfc) / `_SetAlarm` (0x18) según resulte portable.
- `rom0_info` en `prussia_fileio` o kernel: `GetRomName` leyendo
  `rom0:ROMVER` (fuente: `ee/kernel/src/rom0_info.c`).
- `osd_config`: wrappers completos v1/v2 (get/set + param2) con structs
  de `osd_config.h`.
- `InitSys` equivalente: secuencia documentada `init_timer` +
  `init_thread` (sin parches de BIOS: `InitExecPS2`/`InitOsd` quedan
  fuera salvo necesidad probada, son parches de kernel de la BIOS).

## Referencia ps2sdk
`ee/startup/src/crt0.c` + linkfile, `ee/kernel/src/{alarm.c,tlbfunc.c,
osd_config.c,rom0_info.c,setup.c}`, `ee/kernel/src/srcfile/` (blobs).

## Success Criteria
- [ ] Un binario con `-mgpopt`-equivalente (datos en `.sdata/.sbss` vía GP)
      corre en PCSX2 sin corrupción (sample con globales pequeños).
- [ ] `SetAlarm` dispara callback TIM3 y `ReleaseAlarm` cancela sin romper
      el scheduler (sample con alarma cancelada + posterior disparada).
- [ ] `GetRomName` devuelve el string real leído de `rom0:ROMVER` en PCSX2.

## Boundaries (delta)
- Ask first: tocar linker scripts de usuario/kernel (rompe binarios existentes
  si cambian offsets de símbolos).
- Never: vendorizar blobs de ps2sdk sin su aviso AFL en el archivo.

## Open Questions
- ¿Reimplementar el dispatcher `eenull` en Rust+asm o vendorizar el blob?
- ¿`_InitTLB` (syscall 0x82) se envuelve tal cual o se documenta como
  “no llamar nunca” como hace ps2sdk?
