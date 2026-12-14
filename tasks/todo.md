# Tasks: SDK EE funcional

Orden por dependencia (ver `tasks/plan.md`). Verificación global por tarea:
`cargo build --release -p hello-rs` + `-p biostation` verdes, siempre.
Runtime PCSX2 = checkpoint manual del usuario (no hay PCSX2 en este entorno).

## Fase 0 — Entorno y baseline

- [x] Binutils `mips64el-none-elf` (gas+ld+ar) compilados en `/tmp/opencode/binutils-mips`
  - Acceptance: `mips64el-none-elf-as --version` y `-ld --version` andan; `prussia_rt/rebuild-asm-lib.sh` corre sin errores.
  - Verify: correr el script en `prussia_rt/` y el build de `hello-rs`.
  - Files: ninguno del repo (artefacto local en /tmp).
- [x] Baseline de builds de CI sin cambios
  - Acceptance: `cargo build --release -p hello-rs` y `-p biostation` ok — **con fixes de compatibilidad con el nightly actual** (el repo no compilaba tal cual): `ps2.json` sin `is-builtin`, `target-c-int-width`/`target-pointer-width` como enteros, `llvm-abiname: o32` nuevo; `json-target-spec = true` en `.cargo/config.toml` (raíz y `hello-rs`); panic de `biostation` sin `intrinsics::abort` (removido) → `break` asm.
  - Verify: ambos builds verdes (este entorno: cargo nightly directo + PATH con binutils locales).
  - Files: `ps2.json`, `.cargo/config.toml`, `hello-rs/.cargo/config.toml`, `biostation/src/main.rs`.

## Fase 1 — startup-runtime (`spec/SPEC-startup-runtime.md`)

- [x] Args EE en `prussia_rt`: structs `sargs`/`sargs_start` + `args()` — **runtime PCSX2 verificado**
  - Acceptance: `prussia_rt::args()` devuelve argc/argv correctos; `main() -> !` sigue siendo la firma válida.
  - Verify: builds verdes; PCSX2 `-elf` (ver receta en `AGENTS.md`) imprimió `argc=0` (sin args, correcto). Hallazgo: PCSX2 `-elf` deja `$a0` con un valor residual del BIOS (0x1000ffec), no un puntero válido — `args()` valida rango RAM + argc antes de confiar (`plausible()` en `args.rs`). Path PS2Link/BIOS con args reales: sin verificar en hardware.
  - Files: `prussia_rt/src/lib.rs`, `prussia_rt/src/args.rs` (nuevo), `hello-rs/src/main.rs`, `hello-rs/Cargo.toml`.
- [x] Documentar orden de init (qué Init* corre `_rust_start` y cuáles el usuario)
  - Acceptance: sección "Startup order and arguments" en `prussia_rt/README.md`.
  - Verify: revisión del texto contra `ee/startup/src/crt0.c` de ps2sdk (sin SetupThread/GP todavía, documentado).

## Fase 2 — ee-kernel (`spec/SPEC-ee-kernel.md`)

- [x] Crate `prussia_kernel` + capa syscall (`NR_*` desde `syscallnr.h`, formas 0–4 args)
  - Acceptance: wrappers de control (`Exit`, `ResetEE`, `SetGsCrt`) compilan; `prussia_bios` delega sin romper a `hello-rs`. + cache ops, setup/end heap, handlers INTC/DMAC con trampolines y token `InInterrupt`.
  - Verify: builds de CI verdes.
  - Files: `prussia_kernel/{Cargo.toml,src/lib.rs,src/syscall.rs,src/handlers.rs}`, `prussia_bios/*`.
- [x] Threads + semáforos (+ `Mutex` RAII sobre sema) con structs repr(C) asertados (0x24/0x30/0x18)
  - Acceptance: `Thread::create/start/...`, `Sema::wait/signal/try_wait` seguros con Drop; variantes `i*` exigen `&InInterrupt`.
  - Verify: sample `thread_sema` en PCSX2: `main waiting → worker running → main woke: OK`.
  - Files: `prussia_kernel/src/thread.rs`, `prussia_kernel/src/sema.rs`, `hello-rs/src/bin/thread_sema.rs`.
- [x] Timers/alarms + `DelayThread` + cache + handlers INTC/DMAC + enable/disable
  - Acceptance: API de `timer.h`/`timer_alarm.h` disponible (core T2, counters, alarms, system time, conversiones; sin freq f32). **Desviación**: `DelayThread` es busy-wait sobre el reloj T2 (no duerme el hilo como ps2sdk) — en PCSX2 el handler TIM2 nunca se despacha con el hilo bloqueado en `WaitSema` (verificado empíricamente; la versión fiel cuelga ahí). Documentado en `timers.rs`.
  - Verify: samples `timer_alarm` (ambas alarmas disparan, elapsed = 2s exactos en ciclos T2) y `timer_system` (`DelayThread(100ms)` → 14_745_600 ciclos) en PCSX2 OK.
  - Files: `prussia_kernel/src/timers.rs`, `hello-rs/src/bin/timer_{alarm,system}.rs`.
  - Nota de implementación: no capturar resultados por closure `&mut` a través de llamadas anidadas que toman `&mut STATE` (UB de aliasing observado: el valor no propagaba); usar patrón return-value (`with_disabled`).

## Fase 3 — debug-console (`spec/SPEC-debug-console.md`)

- [x] Panic handler compartido en `prussia_debug` (EEOut + break asm) adoptable por binarios
  - Acceptance: `biostation` delega sin cambiar salida; sample propio lo usa sin `panic-halt`.
  - Verify: builds verdes; `panic_sample` en PCSX2 imprimió `[panic_sample] about to panic` + `[EE] panicked at hello-rs/src/bin/panic_sample.rs:19:5:`.
  - Files: `prussia_debug/src/lib.rs`, `biostation/src/main.rs`, `hello-rs/src/bin/panic_sample.rs` (ojo: el bin necesita `extern crate prussia_rt` o no se linkea `_start`).
- [x] sio opt-in: init/putc/getc/write/read/flush/read_line + `SioOut` fmt::Write
  - Acceptance: `EEOut` sigue siendo el default sin init; sio se activa llamando `sio::init` explícitamente (sin cargo feature — el opt-in es runtime, desviación menor del wording original).
  - Verify: `sio_out` en PCSX2: init 115200 + `SioOut` + `sio::puts` visibles en emulog; `getc` vacío ⇒ `None`. **RX interactivo pendiente**: requiere `EnableEESIOInput` + tipear en la ventana PCSX2 (sin xdotool en este entorno); lógica portada fiel de `sio.c`.
  - Files: `prussia_debug/src/sio.rs`, `hello-rs/src/bin/sio_out.rs`.

## Fase 4 — alloc-heap (`spec/SPEC-alloc-heap.md`)

- [x] Habilitar `alloc` en build-std (Ask-first: `.cargo/config.toml` raíz + copia en `hello-rs`)
  - Acceptance: `extern crate alloc;` compila en un binario del workspace.
  - Verify: builds verdes.
  - Files: `.cargo/config.toml`, `hello-rs/.cargo/config.toml`.
- [x] Crate `prussia_alloc`: free-list `GlobalAlloc` sobre BSS (512 KiB) registrada con `SetupHeap`/`EndOfHeap`
  - Acceptance: `Vec`/`String`/`Box` allocan, liberan y reutilizan; alineación respetada (align64 verificado).
  - Verify: `alloc_sample` en PCSX2: sum vec=499500, rounds 200/200, align64 mod64=0, OK. Regresión completa (thread_sema, timer_alarm, timer_system, hello-rs, sio_out, panic_sample) verde.
  - Files: `prussia_alloc/Cargo.toml`, `prussia_alloc/src/lib.rs`, `Cargo.toml` (workspace), `hello-rs/src/bin/alloc_sample.rs`.
  - Notas: heap 512 KiB (1 MiB pisaba el stack en SP=0x200000); exclusión mutua vía `interrupts::free` (CAS/LL-SC no soportado por el recompilador R5900 de PCSX2); wrappers syscall ahora salvan `$gp`/`$at` y declaran clobbers caller-saved (el kernel los pisa — ver AGENTS.md).

## Fase 5 — sif-rpc + iop-bootstrap (`spec/SPEC-sif-rpc.md`, `SPEC-iop-bootstrap.md`)

- [x] Artefacto IOP de prueba: módulo custom mínimo construido con Docker `ps2dev/ps2dev` (fuente en `/tmp/opencode/testmod`, binario en `hello-rs/assets/prussietest.irx`)
  - Acceptance: `.irx` válido (`ELF 32-bit LSB PlayStation 2 IOP module`); se carga y arranca vía loadfile (modres=0).
  - Verify: `file` lo reconoce; runtime PCSX2 carga OK. **Issue conocido**: su server RPC custom nunca se deja bindear desde el EE en PCSX2 (tras ~88 binds el IOP crashea `Jump to unaligned address`); el registro sincrónico en `_start` no alcanzó. El cliente EE quedó probado contra servers IOP reales (abajo).
  - Files: ninguno en git incluso (assets/ sin trackear de momento; vendorizar es decisión del usuario al commitear).
- [x] Crate `prussia_sif`: cliente `bind/call` síncrono sobre `sceSifBindRpc/CallRpc` (+ SIFCMD completo)
  - Acceptance: bind + call contra servers IOP reales (iopheap sid 3: alloc/free; loadfile sid 6: exec/stop/unload) con respuesta; errores tipados.
  - Verify: `sif_rpc` en PCSX2: rpc init OK → exec result/modres → heap alloc/free → stop/unload → OK.
  - Files: `prussia_sif/{Cargo.toml,src/lib.rs,src/cmd.rs,src/rpc.rs}`, wrappers sifdma en `prussia_kernel`, `Cargo.toml` (workspace).
  - Gotchas: canal DMAC_SIF0 = 5 (no 7); paquetes en segmento uncached (`|0x20000000`); `sync_dcache` vía FlushCache (el asm `cache` no ensambla para este target spec).
- [x] Boot: `iop_reset` + carga/arranque/descarga de módulos (`loadfile.h`) — reset expuesto, sample no lo invoca (PCSX2 ya trae el IOP booteado con sus módulos ROM; resetearlo es destructivo para el flujo de test)
  - Acceptance: carga desde buffer (exec_module_buffer: alloc IOP heap + DMA + load/start + free) verificada; stop/unload verificados sin crash.
  - Verify: idem sample `sif_rpc`.
  - Files: `prussia_sif/src/bootstrap.rs`.

## Fase 6 — file-io (`spec/SPEC-file-io.md`)

- [x] Crate `prussia_fileio`: cliente fileio (open/read/write/seek, directorios, getstat) + async/RDATA en `prussia_sif::rpc`
  - Acceptance: `File` RAII + `Dir` + `IoStat`; errores IOP mapeados con código crudo preservado (`SifError`).
  - Verify: sample `fileio_sample` en PCSX2 sobre `rom0:ROMVER`: open fd=2, read16 correcto, seek4+read@4="AC20", close OK. **No verificado en runtime**: write/mkdir/remove/format/ioctl/chstat (no hay device escribible para el guest IOP en este boot `-elf` de PCSX2: mc0: ENOENT — mcman no cargado — y host: EIO; el código está portado fiel y compila). El romdrv de esta BIOS devuelve stat/dirents en cero (probado con centinelas: el DMA llega pero el contenido es cero).
  - Files: `prussia_fileio/{Cargo.toml,src/lib.rs}`, `prussia_sif/src/rpc.rs` (async+RDATA), `Cargo.toml` (workspace).
  - Gotcha clave: destinos DMA del IOP jamás en stack (corrompe frames en PCSX2) → buffers estáticos BSS para resultados/stat/dirents/bounce de lectura (ver AGENTS.md).

## Fase 7 — graphics-gs (`spec/SPEC-graphics-gs.md`) — paralela a fases 5–6

- [x] Display/VRAM: init de modo GS, doble framebuffer, bgcolor, VSync + handler
  - Acceptance: `Display::init` tipo `graph_initialize` (NTSC/PAL interlaced FIELD + flicker), `flip_to`, `wait_vsync/hsync` por CSR, handler INTC_VBLANK_S, `shutdown`.
  - Verify: `gs_sample` en PCSX2: 120 frames a 60fps (VPS 60 en barra de estado), captura de pantalla con cascada de cuadrados visible.
  - Files: `prussia_gs/{Cargo.toml,src/lib.rs,src/display.rs,src/regs.rs}`.
- [x] Paquetes GIF vía `prussia_dma` (builder packed-mode + primitivas sprite)
  - Acceptance: `Packet` (setup_environment portado de draw.c, fill_rect sprite, finish) enviado con `Transfer::from_mem` sobre canal GIF; buffer intacto hasta `wait()`.
  - Verify: idem captura: clear + 20 cuadrados por frame visibles, doble buffer alternando sin tearing aparente.
  - Files: `prussia_gs/src/packet.rs`, `hello-rs/src/bin/gs_sample.rs`.

## Fase 8 — Clientes RPC restantes

- [x] `prussia_pad`: init/open/state/read (ambos protocolos OLD/NEW, auto-detectados)
  - Acceptance: botones/sticks como tipos seguros; sin mando ⇒ `Disconnected`, sin hang.
  - Verify: compila; **runtime bloqueado por entorno**: en boot `-elf` de PCSX2 el server padman no aparece (ni el ROM ni el `padman.irx` cargado por nosotros registra su server RPC en esta sesión — los hilos de módulos IOP tardíos no registran servers bajo PCSX2 ELF boot, mismo fenómeno que testmod/mcman/sdrdrv). El mecanismo bind/call es el mismo ya probado contra 4 servers ROM. En hardware/boot completo debería bindear.
  - Files: `prussia_pad/{Cargo.toml,src/lib.rs}`, `hello-rs/src/bin/pad_sample.rs`, assets sio2man/padman.irx.
- [x] `prussia_devices`: submódulos `cdvd` (estado), `mc` (vía fileio), `poweroff` (bind+call RO)
  - Acceptance: binds y llamadas de solo lectura ok en PCSX2; ausente ⇒ `Err` tipado.
  - Verify: `devices_sample`: cdvd init OK bound=true, `disk_ready=2` (READY); poweroff ⇒ `E_RPC_BIND` (server no residente en BIOS, tipado OK); mc0: ⇒ ENOENT (ver Fase 6). HDD fuera (V2).
  - Files: `prussia_devices/{Cargo.toml,src/lib.rs,src/cdvd.rs,src/mc.rs,src/poweroff.rs}`, `hello-rs/src/bin/devices_sample.rs`.
  - Nota: carga de mcserv/mcman vía bootstrap no alcanza en este entorno (mismo bloqueo de hilos IOP tardíos que pad).
- [x] `prussia_sdr`: init, transfer a SDRAM, voces key on/off con volumen/pitch
  - Acceptance: init+transfer+key_on sin hang en PCSX2; audio audible si el entorno lo expone (si no, criterio registrado en la spec al implementar).
  - Verify: compila; **runtime bloqueado por entorno** igual que pad (sdrdrv cargado vía bootstrap no registra su server RPC en boot `-elf`). `trans_to_iop` usa SIFDMA directo (mismo camino que exec_module_buffer, verificado). Criterio audio: no observable acá; queda registrado.
  - Files: `prussia_sdr/{Cargo.toml,src/lib.rs}`, `hello-rs/src/bin/sdr_sample.rs`, assets sdrdrv.irx.
  - Fix incluido: `cmd::init` ahora también envía INIT_CMD opt=0 tras CHANGE_SADDR (setea eventflag IOP 0x100 para módulos tardíos; inocuo en hardware).

## Fase V2 — Specs (delta, propuestas)

- [x] Delta-specs escritas para el 100% restante contra ps2sdk (17 specs `spec/SPEC-*-v2.md` + sección V2 en `spec/capability-map.md`)
  - Acceptance: cada módulo V2 con objetivo, referencia ps2sdk exacta, comportamiento actual, API, criterios de éxito, boundaries y open questions.
  - Verify: revisión del usuario; luego Plan por módulo (gate de spec-driven-development: no implementar sin aprobación de specs).
  - Orden sugerido: kernel-completion + dma-chain + ee-rpc-server → iop-rust-tooling → iop-kernel → iop-drivers → graphics/devices/audio/input → network/font/mpeg/erl/libc/sbv → biostation (separada).

## Cierre V1

- [x] Barrido final: builds de CI verdes, samples de cada módulo compilando, checklist runtime PCSX2 pasada por el usuario módulo a módulo
  - Acceptance: todos los criterios de éxito de `spec/SPEC-*.md` marcados o con desvío documentado en la spec (ver tabla de resultado en `spec/capability-map.md`).
  - Verify: `cargo build --release -p hello-rs -p biostation` verde (16 bins); regresión final en PCSX2: hello-rs/thread_sema/alloc_sample/sif_rpc/fileio_sample/gs_sample/devices_sample/sio_out/panic_sample/timer_* OK; pad/sdr/mc escribible bloqueados por entorno (documentado).
  - Deferred V2 (sin cambios): módulos IOP en Rust, biostation completo, VU/libvux, font/mpeg/erl, red, HDD, press-mode avanzado de pad, batch SDR, fileXio.
