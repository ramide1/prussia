# Spec Delta: libc-glue — V2

Status: proposed. Delta sobre V1 (ya existe: `alloc` Rust de `prussia_alloc`,
malloc C ABI, `thread::spawn` tras feature, kernel threads/sema/timers).

## Objective
Cerrar el equivalente a `libcglue`/`libpthreadglue` de ps2sdk para código
mixto C/Rust y para ergonomía “std”: stdio sobre fileio, tiempo, y la
superficie pthread mínima que los samples C usan.

## Current Behavior
- Rust: `core`+`alloc` con allocator EE propio; sin `std`.
- C: solo `malloc`/`free`/`calloc`/`realloc`/`aligned_alloc` exportados.
  Sin `FILE*`, sin `pthread_*`, sin `clock`/`gettimeofday`.

## New Behavior (crate `prussia_libc`, `extern "C"`)
- stdio: `FILE` opaco sobre `prussia_fileio::File`, `fopen/fclose/fread/
  fwrite/fseek/ftell/fgetc/fputc/fgets/fputs/fprintf` (subset fiel a uso
  en samples; `stdout`/`stderr` → SIO vía `prussia_debug::sio`,
  `stdin` → `sio::read_line_blocking`).
- Tiempo: `clock()`/`time()`/`gettimeofday()` sobre
  `prussia_kernel::timers::get_system_time` (busclock→µs); `nanosleep`/
  `usleep` vía `delay_thread` busy-wait documentado o `SleepThread`+
  alarma donde aplique.
- Errno: `errno` TLS simple (global por hilo vía `thread::current_id`
  indexado en tabla chica) seteado por las wrappers de fileio/pthread.
- pthread subset: `pthread_create/join/detach`, `pthread_mutex_*`
  (sobre `prussia_kernel::sema::Mutex`), `pthread_cond_*` solo si el
  sample lo requiere (si no, queda fuera explícito), `pthread_key_*`
  mínimo o fuera.
- Rust std-ish (sin C ABI): `Instant`/`Duration` sobre timers en
  `prussia_kernel::timers` (tipos propios, sin prometer `std::time`).

## Referencia ps2sdk
`ee/libcglue/{include,src}`, `ee/libpthreadglue/src`, `ee/libprofglue`
(solo profiling: fuera de alcance salvo nota), newlib glue en
`ee/libcglue/src/glue.c` (`_sbrk` ya reflejado en `prussia_alloc`).

## Success Criteria
- [ ] Binario mixto de prueba: código C del sample (stdio+pthread_mutex
      sobre file) linkea contra `prussia_libc` y corre en PCSX2.
- [ ] `fgets`/`fprintf` a `host:`/rom0 verificables por log (rom0 read).
- [ ] Los bins Rust de V1 siguen verdes sin el crate (opt-in puro).

## Boundaries (delta)
- Ask first: superficie stdio completa vs subset de samples (evitar
  reimplementar todo newlib).
- Never: `FILE*` con buffering propio complejo si el sample no lo pide
  (buffering mínimo por líneas como stdio de ps2sdk).

## Open Questions
- ¿`pthread_cond` entra? (propuesta: no; mutex+join cubre los samples).
- ¿`errno` por hilo o global único? (propuesta: por id de hilo, tabla 16).
