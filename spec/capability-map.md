# Capability Map: Prussia → SDK EE funcional (paridad ps2sdk)

Status: **V1 implementada** (2026-12-14). Decisiones de abajo; specs por módulo en `spec/SPEC-<id>.md`. Plan/tareas en `tasks/plan.md`/`tasks/todo.md` (todas las fases marcadas con su evidencia de verificación).

## Resultado V1 por módulo

| Module id | Crate | Estado | Evidencia PCSX2 |
|---|---|---|---|
| `startup-runtime` | `prussia_rt` | ✅ args argc/argv | `hello-rs` imprime argc=0; PS2Link con args sin probar en HW |
| `ee-kernel` | `prussia_kernel` (+`prussia_bios` shim) | ✅ syscalls/threads/sema/timers/cache/handlers | `thread_sema`, `timer_alarm` (2s exactos), `timer_system` OK |
| `alloc-heap` | `prussia_alloc` | ✅ free-list sobre BSS 512KiB + SetupHeap | `alloc_sample` OK (vec/string/box, reuse 200/200, align64) |
| `debug-console` | `prussia_debug` (+sio) | ✅ EEOut/SioOut/panic compartido | `sio_out`, `panic_sample` OK; RX interactivo pendiente |
| `sif-rpc` | `prussia_sif` (cmd+rpc) | ✅ cliente sync+async+RDATA | binds/calls contra iopheap+loadfile OK |
| `iop-bootstrap` | `prussia_sif::bootstrap` | ✅ exec/stop/unload + reset API | `sif_rpc` OK completo |
| `file-io` | `prussia_fileio` | ✅ cliente completo; ⚠️ write sin device escribible en este entorno | `fileio_sample` rom0 read/seek/close OK; write/mkdir/etc. sin verificar en runtime |
| `graphics-gs` | `prussia_gs` | ✅ display/VRAM/GIF/vsync/doble buffer | `gs_sample` 120 frames 60fps + captura visual |
| `input-pad` | `prussia_pad` | ⚠️ implementado; server no observable en boot `-elf` de PCSX2 (módulos IOP tardíos no registran) | compila; bind sin verificar en HW |
| `devices-rpc` | `prussia_devices` | ✅ cdvd (init+disk_ready=2); ⚠️ poweroff ausente (tipado), mc vía fileio (mc0 no disponible acá) | `devices_sample` OK |
| `audio-sdr` | `prussia_sdr` | ⚠️ implementado; server no observable en boot `-elf` (mismo bloqueo de entorno que pad) | compila; trans_to_iop usa el camino SIFDMA ya verificado |

Bloqueo de entorno recurrente: en el boot `-elf` de PCSX2, los módulos IOP cargados tarde por loadfile no llegan a registrar sus servers RPC (probado con testmod custom, padman, sdrdrv y mcman; los servers ROM-residentes —fileio/loadfile/iopheap/cdvdman— funcionan siempre). En hardware o boot completo de disco se espera que registren con normalidad.

## Cobertura vs ps2sdk EE (auditoría de cierre)

| Subsistema ps2sdk (ee/) | Prussia | Cobertura |
|---|---|---|
| `kernel` (threads/sema/timers/cache/TLB/OSD/handlers/exec) | `prussia_kernel` | ~90% (sin `ExecOSD` probado, sin alarmas TIM3 del kernel) |
| `startup` (crt0 args) | `prussia_rt::args` | ✅ (sin SetupThread/GP del crt0) |
| `dma` | `prussia_dma` | ✅ transfers tipados (sin chain-mode tags de bajo nivel expuestos) |
| `graph`/`libgs`/`draw`/`packet{,2}` | `prussia_gs` | display/VRAM/GIF packed/sprite/vsync; sin primitivas 3D/texturas/VIF-chain |
| `sif*` (cmd/rpc client) | `prussia_sif` | ✅ cliente sync+async+RDATA; server EE no implementado |
| `sbv`/`iopreboot`/`ioprpgen` | `prussia_sif::bootstrap` (reset+loadfile) | parcial (sin sbv patches ni ioprpgen) |
| `rpc/pad` | `prussia_pad` | ✅ (ambos protocolos; runtime bloqueado por entorno) |
| `rpc/cdvd` | `prussia_devices::cdvd` | parcial (init/disk_ready/search_file; sin read/tray/callbacks) |
| `rpc/memorycard` | `prussia_devices::mc` vía fileio | parcial (sin RPC libmc/mcGetInfo) |
| `rpc/poweroff` | `prussia_devices::poweroff` | bind+enable; sin callback server EE |
| `rpc/sdr` (+`libsd`) | `prussia_sdr` | parcial (remote default/init/trans; sin batch2/callbacks) |
| `rpc/{audsrv,ps2snd,camera,hdd,keyboard,mouse,multitap,remote,secr,sior}` | — | ❌ V2 |
| `network` (tcpip/netman) | — | ❌ V2 |
| `font`, `mpeg`, `erl`, `elf-loader*`, `math3d` | — | ❌ V2 fuera de alcance EE mínimo |
| `libcglue`/`libpthreadglue`/`libprofglue` (≈ std C) | `prussia_alloc` (Rust alloc + malloc C ABI) + `thread::spawn` | parcial: no hay stdio FILE*, pthread API ni libc completa; Rust `alloc` sí |
| `input`/`inputx` (legacy) | vía `rpc/pad` | ✅ equivalente moderno |
| IOP (`iop/*`, ~196 módulos) | se cargan `.irx` de ps2sdk/BIOS | ❌ reimplementación = V2 (decisión de alcance) |

“100%” honesto: el núcleo EE de homebrew (boot → kernel → heap → SIF → IOP modules → fileio → gráficos → input/audio LCD) está implementado y verificado en lo que el entorno permite; la paridad total con ps2sdk (incl. IOP en Rust, red, font/mpeg/erl, stdio/pthread C) queda como V2 explícito arriba.
Referencia: ps2sdk clonado en `/tmp/opencode/ps2sdk-reference` (fuente de verdad para
ABI/headers; verificado contra el repo, no contra memoria).

## Objetivo e idea rectora

Cerrar la brecha entre Prussia hoy y un SDK EE utilizable para homebrew, usando
ps2sdk (`ee/`, headers en `ee/kernel/include/*.h`, `common/include/*.h`) como
referencia de comportamiento y ABI. Reimplementar en Rust (no portar C línea por
línea): los números de syscall, layouts de structs y protocolos RPC son hechos de
ABI tomados de los headers; si se adapta código, conservar el aviso de licencia
ps2sdk (**AFL 2.0**, ver su `LICENSE`) en el archivo afectado.

Estado actual verificado:

| Pieza | Hoy | Brecha vs ps2sdk |
|---|---|---|
| `prussia_rt` | `_start`→`_rust_start` (zero `.bss`), COP0, `interrupts::{enable,disable,free}`, atomics | Sin argc/argv (`startup.h:sargs`), sin setup de heap/GP, sin `InitSys` |
| `prussia_bios` | 2 syscalls: `SetGsCrt` (2), `KExit` (4) | Faltan ~todos los de `syscallnr.h`/`kernel.h`: threads, semáforos, timers/alarms, cache, TLB, handlers, heap |
| `prussia_dma` | Canales + `Transfer` (token movido, `wait()`) | Sin registro de handlers DMAC, sin paquetes GIF/VIF de alto nivel |
| `prussia_intc` | `Status`/`Mask` MMIO | Sin `AddIntcHandler`/`EnableIntc` del kernel (eso es `ee-kernel`) |
| `prussia_debug` | `EEOut` a `0x1000_f180` | Sin tty/sio ni deci2 (`ee-kernel/tty.h`, `sio.h`, `deci2.h`) |
| `playstation2-pac-rs` | PAC generado de `ps2.xml`, nadie depende de él | — |
| `biostation` | Esqueleto de BIOS, handlers `unimplemented!` | Fuera de V1 (ver Deferred) |

ps2sdk EE tiene 29 subsistemas (`ee/{kernel,startup,sif-related,rpc/*,graph,libgs,
packet2,input,network,font,mpeg,erl,...}`) y ~196 módulos IOP (`iop/*`) que corren
en el procesador IOP como `.irx` separados. **Los módulos IOP no se reimplementan
en V1**: el plan es cargar los `.irx` existentes vía SIF (como hace ps2sdk con
`sbv`/`ioprpgen`) y ser cliente RPC de ellos desde el EE.

## Mapa de capacidades

| Module id | Responsabilidad | Referencia ps2sdk | Depends on |
|---|---|---|---|
| `startup-runtime` | crt0 Rust: args (`sargs`), GP, heap setup, orden de init; endurecer `prussia_rt` | `ee/startup`, `ee/kernel` (`_InitSys`, `InitThread`, `InitTLB`, `InitAlarm`) | — |
| `ee-kernel` | Syscalls EE: threads, semáforos, mutex/event/mbox/msgq, timers/alarms, cache sync/invalid, TLB, registro de handlers INTC/DMAC/excepciones, `ee_kmode` | `ee/kernel/include/{kernel,syscallnr,timer,timer_alarm,delaythread,kernel_util}.h` | `startup-runtime` |
| `alloc-heap` | Global allocator Rust sobre el heap del kernel EE (`CreateHeap`/`AllocHeap`/`FreeHeap`…), habilitar crate `alloc` en build-std | `ee/kernel/include/iopheap.h` (EE: syscalls heap en `kernel.h`), `ee/libcglue` (rol malloc) | `ee-kernel` |
| `debug-console` | Consola EE: `EEOut` + tty/sio (`putc`/`getc`, `Sio*`), panic handler que imprime y aborta | `ee/kernel/include/{tty,sio}.h`, `common/include/ps2_debug.h` | `startup-runtime` |
| `sif-rpc` | Cliente SIF RPC + SIFCMD: `SifCallRpc`, DMA SIF0/1, binds de módulos IOP | `ee/kernel/include/sifrpc.h`, `sifcmd.h`, `sifdma.h`, `common/include/sif*-common.h` | `ee-kernel`, `prussia_dma` |
| `iop-bootstrap` | Reboot del IOP, carga de `.irx` (equivalente sbv/ioprpgen), `LoadFile` | `ee/sbv`, `ee/ioprpgen`, `ee/iopreboot`, `ee/kernel/include/loadfile.h` | `sif-rpc` |
| `file-io` | Cliente fileio/fileXio: open/read/write/seek/getstat/mkdir… sobre IOP | `ee/kernel/include/fileio.h`, `common/include/fileio-common.h`, `fileXio.h` | `sif-rpc` |
| `graphics-gs` | GS privilegiado, GIF/VIF (packet2), `graph_*`: VRAM, display env, primitivas de dibujo, doble buffer | `ee/graph`, `ee/libgs`, `ee/packet2`, `common/include/{gs_*,gif_*,vif_*}.h` | `prussia_dma`, `ee-kernel` |
| `input-pad` | Cliente RPC de pad (+ mouse/keyboard/multitap si entra) | `ee/rpc/pad`, `ee/input`,`inputx` | `sif-rpc` |
| `devices-rpc` | Clientes RPC: CDVD, memory card, HDD, poweroff, remote/camera/sior | `ee/rpc/{cdvd,memorycard,hdd,poweroff,secr,sior,remote,camera,keyboard,multitap}` | `sif-rpc` (cdvd/mc también `file-io`) |
| `audio-sdr` | Cliente SIF sound (libsdr/libsd): voces, transferencia de samples | `ee/rpc/sdr`, `ee/libgs` no — `common/include/libsd-common.h`, `libsdr-common.h` | `sif-rpc` |

### Build order

```
startup-runtime ─► ee-kernel ─► alloc-heap
      │                │
      └► debug-console ├► sif-rpc ─► iop-bootstrap ─► file-io ─► devices-rpc
                       │             ├► input-pad
                       │             └► audio-sdr
                       └► graphics-gs (paralelo a la cadena SIF)
```

## Contrato global (aplica a todas las specs de módulo)

- **Commands** (ver `AGENTS.md`): no hay tests ni lint en CI; verificación =
  `cargo build --release -p hello-rs` y `-p biostation` deben seguir verdes, más
  el sample/firmware del módulo corriendo en el target definido (PCSX2 y/o
  hardware vía PS2Link). Entorno: nightly + binutils `mips64el-none-elf` en PATH.
- **Estructura**: un crate `prussia_<module>` por módulo (convención existente),
  `#![no_std]`, `#![deny(missing_docs)]`, edition 2018, driver de ejemplo en
  `hello-rs` o un bin nuevo por módulo cuando haga falta.
- **Estilo**: syscall wrappers inseguros encapsulados tras APIs seguras con
  ownership (patrón `prussia_dma::Transfer`); syscalls con número de
  `syscallnr.h` como constante tipada, nunca magia numérica suelta.
- **Testing**: sin harness host (target `no_std` custom); cada módulo entrega un
  programa mínimo que ejerce la API (equivalente a los `samples/` de ps2sdk) y el
  criterio de éxito es que corra y produzca el efecto observable en el target.
- **Boundaries**: Always — correr los dos builds de CI antes de cerrar un módulo.
  Ask first — agregar dependencias externas, tocar `ps2.json`/los linker scripts,
  cambiar perfiles `panic`/`lto` del workspace. Never — editar a mano
  `playstation2-pac-rs/src/lib.rs`, reimplementar módulos IOP en V1, copiar código
  ps2sdk sin su aviso AFL 2.0.

## Out of Scope (Deferred, V2+) — specs V2 escritas

Paridad 1:1 de nombres C: la API es Rust idiomática; paridad = capacidad, no símbolos.
Las siguientes delta-specs (`spec/SPEC-<id>-v2.md`, estado: **proposed**, pendientes de
aprobación → Plan por módulo) cubren el 100% restante contra ps2sdk:

| Module id (V2) | Spec | Depends on |
|---|---|---|
| `iop-rust-tooling` | `SPEC-iop-rust-tooling-v2.md` | V1 bootstrap |
| `iop-kernel` | `SPEC-iop-kernel-v2.md` | iop-rust-tooling |
| `iop-drivers` | `SPEC-iop-drivers-v2.md` | iop-kernel, ee-rpc-server |
| `ee-rpc-server` | `SPEC-ee-rpc-server-v2.md` | V1 sif (clienta ya tiene endpoints) |
| `kernel-completion` | `SPEC-kernel-completion-v2.md` | V1 kernel/rt |
| `dma-chain` | `SPEC-dma-chain-v2.md` | V1 prussia_dma |
| `graphics-complete` | `SPEC-graphics-complete-v2.md` | dma-chain |
| `devices-complete` | `SPEC-devices-complete-v2.md` | ee-rpc-server, iop-drivers (HDD) |
| `audio-complete` | `SPEC-audio-complete-v2.md` | ee-rpc-server, iop-drivers (sdrdrv) |
| `input-extended` | `SPEC-input-extended-v2.md` | iop-drivers Fase A |
| `network` | `SPEC-network-v2.md` | iop-drivers Fase D |
| `font` | `SPEC-font-v2.md` | graphics-complete |
| `mpeg` | `SPEC-mpeg-v2.md` | graphics-complete |
| `erl-loader` | `SPEC-erl-loader-v2.md` | V1 alloc/kernel |
| `libc-glue` | `SPEC-libc-glue-v2.md` | V1 fileio/kernel/alloc |
| `sbv-ioprp` | `SPEC-sbv-ioprp-v2.md` | V1 bootstrap |
| `biostation-complete` | `SPEC-biostation-complete-v2.md` (iniciativa separada) | iop-rust-tooling, kernel-completion |

Build order sugerido: `kernel-completion` + `dma-chain` + `ee-rpc-server`
(paralelos, desbloquean todo) → `iop-rust-tooling` → `iop-kernel` →
`iop-drivers` (A→B→C/D), `graphics-complete`, `devices/audio/input-complete`
→ `network`, `font`, `mpeg`, `erl-loader`, `libc-glue`, `sbv-ioprp`
(según necesidad de samples) → `biostation-complete` (independiente).

## Decisiones (resueltas por el usuario)

1. **V1 = solo EE**: se cargan `.irx` IOP existentes vía SIF; reimplementar IOP en Rust es V2.
2. **`alloc` entra en V1**: módulo `alloc-heap` temprano (cambio en `.cargo/config.toml`: sumar `alloc` al build-std — tocar ese archivo es *Ask first* según AGENTS.md).
3. **Verificación primaria en PCSX2** (BIOS legal, "Run ELF"); hardware PS2Link como chequeo secundario.
4. **"Completamente funcional" = samples de ps2sdk traducidos andando** en el target, con API Rust idiomática (no paridad símbolo a símbolo con C).
