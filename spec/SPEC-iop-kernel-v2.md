# Spec Delta: iop-kernel — V2

Status: proposed. Delta sobre V1; depende de `SPEC-iop-rust-tooling-v2`.

## Objective
Wrappers Rust seguros sobre el kernel IOP (threadman/thsemap/thevent/
timrman/intrman/ioman/loadcore/sysmem) para escribir drivers IOP sin
tocar imports crudos, espejo de `prussia_kernel` pero para el procesador IOP.

## Current Behavior
Los módulos IOP se escriben en C contra headers de ps2sdk (`iop/kernel/
include`, `iop/system/*/include`).

## New Behavior (crate `prussia_iop_kernel`)
- Threads: `CreateThread/StartThread/SleepThread/WakeupThread/
  ChangeThreadPriority/GetThreadId/ExitThread` + tipos `IopThread` (attr,
  priority, stacksize, entry) con `spawn`-equivalente Rust.
- Sincronización: semáforos (create/delete/wait/poll/signal + variantes `i*`),
  eventflags (create/delete/set/wait/clear + `i*`), mutexes message boxes
  si el header IOP los expone.
- Timers: `SetAlarm/CancelAlarm/USec2SysClock/SysClock2USec/GetSystemTime`,
  VBlank handler registration.
- Memoria: `AllocSysMemory/FreeSysMemory` (con flags como en loadcore.h),
  `FlushDcache/InvalidateDcache` (sysmem/loadcore).
- Interrupciones: `RegisterIntrHandler/ReleaseIntrHandler/EnableIntr/
  DisableIntr/CpuSuspendIntr` con token `InInterrupt` igual que en EE.
- Consola: `printf` IOP vía stdio (o wrapper `IopConsole` con `fmt::Write`
  directo a SIO para no depender del módulo stdio).

## Referencia ps2sdk
`iop/kernel/include/{thbase,thsemap,thevent,timrman,intrman,ioman,loadcore,
sysmem}.h`, implementaciones en `iop/system/{threadman,timrman,intrman,
ioman,sysmem,loadcore}`.

## Success Criteria
- [ ] El módulo “blink” de `iop-rust-tooling` reescrito usando solo esta API
      (hilo secundario + semáforo + timer) carga y responde igual que antes.
- [ ] Cada función pública documenta su contraparte C y su grupo de imports IRX.

## Out of Scope
- Drivers concretos (ver `SPEC-iop-drivers-v2`); kernel IOP reimplementado
  (eso es `biostation`).

## Open Questions
- ¿Los wrappers `i*` comparten el token `InInterrupt` de EE o tipo propio IOP?
  (propuesta: tipo propio en este crate, mismo patrón).
