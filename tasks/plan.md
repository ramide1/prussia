# Plan: SDK EE funcional (paridad funcional ps2sdk)

Specs aprobadas: `spec/capability-map.md` + `spec/SPEC-*.md`. Tareas: `tasks/todo.md`.

## Decisiones que cierran las Open Questions de las specs

| Pregunta | Decisión | Motivo |
|---|---|---|
| `i*` syscalls vs token | Funciones `i*` separadas que exigen `&InInterrupt` (token opaco obtenido solo en handlers); fuera de handler no se puede construir el token. | Reproduce la restricción real de ps2sdk sin `unsafe` libre. |
| Destino de `prussia_bios` | `prussia_kernel` absorbe `set_gs_crt`/`exit`; `prussia_bios` queda como re-export deprecado (no se borra el crate en V1). | `hello-rs` lo usa; cero rotura. |
| Backend debug en PCSX2 | `EEOut` (puerto `0x1000_f180`) por defecto; sio/tty opt-in en `debug-console`. | Es lo que ya funciona y lo que PCSX2 expone como EE debug output. |
| Origen del `.irx` de prueba | Artefactos externos construidos con la imagen Docker `ps2dev/ps2dev`, fuera del repo (ruta por env var en el sample); aviso AFL 2.0 si alguno se vendoriza después. | V1 no construye IOP; no ensuciar el repo con binarios sin procedencia. |
| Checks de `iop-bootstrap` en PCSX2 | No asumir que PCSX2 deja el IOP listo: el sample de `sif-rpc` hace `SifIopReset` + carga y recién ahí bindea. Si PCSX2 ya lo inicializó, el reset es inofensivo en el sample. | Evita un falso verde dependiente del BIOS del emulador. |
| Registros GS: PAC vs constantes | Constantes/structs propios en `prussia_gs` desde `common/include/gs_*.h`; el PAC queda como referencia cruzada, sin adoptar. | El PAC es un volcado svd2rust monolítico sin consumidores; adoptarlo acopla todo el crate a su API. Reevaluar si trae AA. |
| HDD en V1 | **Fuera de V1** (V2), junto con `secr`/cámara/remote. | Fricción PCSX2 (HDD virtual) sin caso de uso en los samples objetivo. |
| Heap EE | Región estática BSS registrada con `SetupHeap` (0x3d), límite `EndOfHeap` (0x3e); free-list allocator en Rust. Sin `CreateHeap` (no existe en ps2sdk EE; modelo `_sbrk` de libcglue). | Corregido tras leer `glue.c`/`syscallnr.h` — ver SPEC-alloc-heap. |
| `Mutex` sobre semáforo | Wrapper Rust `Mutex` en `prussia_kernel` sobre `CreateSema(init=1)`. EventFlags: solo syscalls que existen (`Create/Delete/Set` 0x50–0x52 + `iSet` 0x53); sin wait/mbox/msgq inventados. | La superficie real de `kernel.h` no trae mutex/mbox/msgq como syscalls. |

## Arquitectura técnica

- **Capa syscall única** (`prussia_kernel::syscall`): una función interna por forma
  de llamada (0–5 args, retorno `s32`/`u32`/puntero/`void`, noreturn), números
  como constantes `NR_*` generadas a mano desde `syscallnr.h` (110 defines).
  Registros MIPS: `$3`=nº, `$4..$9`=args, `$2`=retorno (patrón ya usado en `prussia_bios`).
- **Structs repr(C)** copiados como layouts (hechos ABI) de `kernel.h`:
  `ee_thread_t` (0x24 bytes: status, func, stack, stack_size, gp_reg,
  initial/current_priority, attr, option), `ee_thread_status_t` (0x30),
  `ee_sema_t` (0x18). Callbacks: `extern "C" fn` con los args de cada header;
  handlers registrados se envuelven en trampolines `extern "C"` que capturan
  contexto vía `arg`/`addr` de las variantes `*2` cuando exista.
- **Errores**: `Result<T, KernelError(i32)>` — código EE crudo preservado,
  Display con nombre cuando `errno.h` lo tenga.
- **Ownership** (patrón del repo): threads/semas/file handles como RAII con
  `Drop` = syscall de borrado; buffers DMA prestados hasta `wait()` (como `prussia_dma`).
- **Samples**: un directorio `examples/` o binario chico por módulo siguiendo el
  patrón `hello-rs` (`#![no_std] #![no_main]`, `panic-halt`, `#[no_mangle] main`).
  En V1 viven como crates binarios separados solo si hace falta; si no, un bin
  `hello-rs` extendido por feature. Decidir por módulo al implementar (≤5 archivos/tarea).
- **CI gate por tarea**: `cargo build --release -p hello-rs` y `-p biostation` verdes
  siempre; el sample del módulo compila siempre. Runtime en PCSX2: checkpoint manual.

## Orden de implementación (secuencial salvo indicado)

0. **Entorno** — binutils `mips64el-none-elf` locales (build desde tag 2.44 en
   `/tmp/opencode/binutils-mips`, receta de `.github/actions/setup-build-env`),
   baseline: ambos builds de CI verdes antes de tocar nada.
1. **startup-runtime** — args `sargs` en `prussia_rt`, sin romper `main() -> !`.
2. **ee-kernel (núcleo)** — capa syscall + threads/sema/timers/cache/handlers + `DelayThread`;
   `prussia_bios` re-exporta desde acá.
3. **debug-console mínimo** — panic handler compartido reutilizable (lo necesitan
   los samples de 2 en adelante); sio opt-in después si hay tiempo.
4. **alloc-heap** — cambio Ask-first en `.cargo/config.toml` (build-std `alloc`),
   `prussia_alloc` free-list sobre BSS + `SetupHeap`.
5. **sif-rpc + iop-bootstrap** — cliente RPC + reset/carga de `.irx`; depende de
   artefactos externos (riesgo principal, ver abajo).
6. **file-io** — primer cliente RPC "útil" (valida toda la cadena SIF).
7. **graphics-gs** — paralelo a 5–6 (no depende de SIF): display + paquetes GIF/VSync.
8. **input-pad, devices-rpc (cdvd/mc/poweroff), audio-sdr** — clientes RPC restantes, en ese orden.

## Riesgos y mitigaciones

- **Sin PCSX2 en este entorno** (verificado: no está instalado): la verificación
  runtime de samples la corre el usuario; el agente entrega ELF + instrucciones
  exactas y marca el criterio runtime como pendiente hasta confirmación.
- **Toolchain local**: el shim de rustup rompe al actualizar nightly (componente
  `rust-src` corrupto); workaround local = invocar el binario directo
  `~/.rustup/toolchains/nightly-*/bin/cargo`. No es instrucción del repo (no va a AGENTS.md), solo de este entorno.
- **`.irx` externos**: sin artefactos IOP no se puede cerrar `sif-rpc` en adelante.
  Mitigación: construirlos con Docker `ps2dev/ps2dev` como paso previo de la fase 5
  y dejar el sample parametrizado por path.
- **ABIs de callbacks/handlers**: un layout mal copiado crashea en runtime sin
  error de compilación. Mitigación: tamaños con `const ASSERT` (0x24/0x30/0x18) en tiempo de compilación.
- **Nightly flotante** (`channel = "nightly"` sin pin): un nuevo nightly puede
  romper features (`asm_experimental_arch`) en cualquier momento. Fuera de alcance V1; anotado para V2 (pedir pin explícito).

## Checkpoints

- Tras fase 0: builds base verdes (baseline registrado en todo.md).
- Tras cada módulo: builds verdes + sample compilando; runtime PCSX2 confirmado por el usuario antes de dar el módulo por cerrado.
- Tras fase 6: cadena SIF completa funcionando (file-io sample) = hito V1 usable mínimo junto con graphics-gs.
