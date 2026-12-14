# Spec: ee-kernel — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Exponer los syscalls del kernel EE (la superficie de `ee/kernel` de ps2sdk) como
API Rust segura sobre wrappers finos: threads, sincronización, timers/alarms,
cache, TLB/handlers, heap primitivas y control de interrupciones DSM/INTC/DMAC.

## Referencia ps2sdk
`ee/kernel/include/syscallnr.h` (números), `kernel.h` (592 líneas: `CreateThread`
… `EndOfHeap`, `AddIntcHandler{,2}`, `AddDmacHandler{,2}`, `SyncDCache`,
`InvalidDCache`, `SetAlarm`, `ResetEE`, `ExecPS2`…), `timer.h`, `timer_alarm.h`,
`delaythread.h` (`DelayThread`), `kernel_util.h`. Samples: `ee/kernel/samples/
{timer_alarm,timer_alarm_sleep,timer_alarm_stop,systemTime,nanoHelloWorld}`.

## Estado actual / gap
`prussia_bios` tiene solo 2 syscalls (`SetGsCrt`=2, `KExit`=4). `prussia_rt`
aporta COP0 e `interrupts::{enable,disable,free}` (equivalente parcial a
`DIntr`/`EIntr`).

## API a implementar (crate nuevo `prussia_kernel`)
- Macro/interna única de syscall con número tipado desde `syscallnr.h`; nunca
  números mágicos sueltos. Respuestas negativas = error EE (`-errno` de
  `common/include/errno.h` donde aplique).
- Threads: `CreateThread/DeleteThread/StartThread/ExitThread/TerminateThread`,
  `SleepThread/WakeupThread/CancelWakeupThread/SuspendThread/ResumeThread`,
  `ChangeThreadPriority/RotateThreadReadyQueue/ReleaseWaitThread/GetThreadId/
  ReferThreadStatus` + variantes `i*` (desde handler) cuando el llamador esté en
  contexto de interrupción — modelar con un token `InInterrupt` o tipos separados.
  `ee_thread_t`/`ee_thread_status_t` repr(C) según `kernel.h`.
- Sincronización del resto de `kernel.h` (semáforos, mutex, event flags, mbox,
  message queues: leer lista completa del header al implementar, no esta spec).
- Timers/alarms: `timer.h` (`AllocTimerCounter`, `GetTimerCount`, conversiones
  bus-clock↔µs) y `timer_alarm.h` (`SetTimerAlarm/ReleaseTimerAlarm`).
  - Nota de implementación (verificada en PCSX2): el handler TIM2 de ps2sdk
    nunca se despacha con el hilo bloqueado en `WaitSema` bajo PCSX2, así que
    `DelayThread` se implementó como busy-wait sobre el reloj T2 (misma
    duración, no cede el hilo) en vez de sema+alarma TIM2. Detalle en
    `prussia_kernel/src/timers.rs`.
- Cache/TLB/handlers: `SyncDCache/InvalidDCache`, `AddIntcHandler{,2}/
  RemoveIntcHandler`, `AddDmacHandler{,2}/RemoveDmacHandler`, `EnableIntc/
  DisableIntc/EnableDmac/DisableDmac` (+ `i*`), `SetV{TLBRefill,Common,Interrupt}Handler`.
- Control: `Exit`, `ResetEE`, `ExecPS2/LoadExecPS2` (si el sample lo necesita),
  `DelayThread`. Migración: `set_gs_crt`/`exit` de `prussia_bios` pasan a este
  crate; `prussia_bios` re-exporta por compatibilidad o se depreca (decidir en Plan).

## Success Criteria
- [ ] Samples `timer_alarm*` y `systemTime` traducidos corren en PCSX2 y disparan
      el callback en el tiempo esperado (tolerancia documentada).
- [ ] Sample mínimo propio: crear thread secundario que duerme/despertado por el
      principal vía semáforo/wakeup, salida por `debug-console`.
- [ ] Builds de CI verdes; ningún syscall con número hardcodeado fuera de la tabla.

## Out of Scope
- `sif*` (módulo `sif-rpc`), `fileio`/`loadfile` (módulos propios), tty/sio (→ `debug-console`).

## Open Questions
- ¿Los `i*` se exponen como funciones o se fusionan tras el token de contexto? (Plan)
- Destino de `prussia_bios`: ¿deprecar o mantener como re-export?
