# Spec: alloc-heap — V1

Status: proposed. Contrato global: `capability-map.md`. Decisión del usuario: **alloc entra en V1**.

## Objective
Un `#[global_allocator]` Rust backed por el heap del kernel EE, para que los
binarios Prussia puedan usar `alloc` (`Vec`, `String`, `Box`) como un programa
ps2sdk usa `malloc` (libcglue). Hoy todo es `#![no_std]` core-only.

## Referencia ps2sdk
Syscalls de heap en `ee/kernel/include/kernel.h`: `SetupHeap(void*, s32)` =
`__NR_SetupHeap 0x3d` y `EndOfHeap()` = `0x3e` (verificado en `syscallnr.h`).
Modelo EE real: **el programa es dueño de la región** — `SetupHeap` registra
[start, start+size) y `EndOfHeap()` marca el límite; el allocador lo maneja el
runtime (equivalente a `_sbrk` en `ee/libcglue/src/glue.c`, que bump-ea un puntero
desde `_end` hasta `EndOfHeap()`). No existe `CreateHeap`/`AllocHeap` EE en ps2sdk
actual. `ee/kernel/include/iopheap.h` es el heap del IOP (referencia conceptual).

## Estado actual / gap
No hay allocator ni crate `alloc`: `.cargo/config.toml` compila solo
`core` + `compiler_builtins` para `ps2.json`.

## API a implementar (crate nuevo `prussia_alloc`)
- `pub struct EeHeap;` implementando `core::alloc::GlobalAlloc` como free-list
  allocator propio sobre una región registrada vía `SetupHeap`/`EndOfHeap` de
  `prussia_kernel` (Module id `ee-kernel`): registrar al primer uso (o en
  `_rust_start` vía `startup-runtime`), `alloc/dealloc` con alineación respetada.
  Región: static BSS del binario en V1 (sin linker script nuevo); crecer por
  syscall queda para V2.
- Habilitar `alloc` en build-std: sumar `"alloc"` a `build-std` en
  `.cargo/config.toml` (raíz) y en la copia de `hello-rs/`. **Ask first** según
  AGENTS.md — esta spec es esa consulta; no tocar sin aprobación del Plan.
- Binarios opt-in: `#[global_allocator] static HEAP: prussia_alloc::EeHeap = ...;`
  (biostation no lo adopta en V1 salvo necesidad).

## Success Criteria
- [ ] Sample mínimo en PCSX2: `Vec`/`String`/`Box` que crecen, se liberan y se
      reutilizan sin crash; patrón de alloc/free repetido N veces sin agotar el heap.
- [ ] Alineaciones ≥ la pedida verificadas en el sample (assert en runtime).
- [ ] Builds de CI verdes; binario sin allocator sigue compilando core-only.

## Out of Scope
- Heap compartido EE↔IOP (`iopheap`), `free` pool propio en Rust si el kernel alcanza, API `malloc` estilo C.

## Open Questions
- Tamaño/reserva del heap EE por defecto y política cuando se agota (Plan; debe abortar igual que `panic=abort`).
