# Spec Delta: mpeg — V2

Status: proposed. Delta sobre V1. Depende de `SPEC-graphics-complete-v2`
(salida a GS) y de `prussia_dma` IPU channels (ya expuestos en V1).

## Objective
Portar `ee/mpeg` (decodificación MPEG1 por hardware IPU): init de la IPU,
alimentación del stream (desde CDVD o buffer), y salida de frames a
VRAM para mostrarlos con el display de `prussia_gs`.

## Current Behavior
Canales IPU_FROM/TO existen en `prussia_dma` pero ninguna API MPEG.

## New Behavior (crate `prussia_mpeg`)
- `Mpeg::init()` + `set_stream(...)` / `decode(packet)` siguiendo la
  máquina de estados de `libmpeg.c` (seq header, GOP, picture headers),
  con el core de bajo nivel (`libmpeg_core.c`, `libmpeg_op.s` — asm de
  la IPU) portado fielmente: la parte asm se transcribe a Rust asm con
  `.set noreorder` y delay slots explícitos, o se conserva como bloque
  asm revisado línea por línea (decidir en Plan con evidencia).
- Salida: frame decodificado en VRAM del framebuffer activo
  (`draw` directo IPU→GS vía GIF) para el sample.

## Referencia ps2sdk
`ee/mpeg/{include,src/{libmpeg,libmpeg_core}.c,src/libmpeg_op.s}`,
`common/include` rutas IPU (`ee_regs.h` IPU), samples si existen.

## Success Criteria
- [ ] Sample: decodifica un `.mpg` mínimo (generado con ffmpeg, 160x120)
      desde buffer/host: y lo muestra animado en PCSX2 (captura o
      contador de frames decodificados impreso).
- [ ] Sin cuelgues con stream inválido (error tipado, no hang).

## Boundaries (delta)
- Ask first: conservar el `.s` de ps2sdk casi literal (AFL: aviso en el
  archivo) vs transcribir cada instrucción a Rust asm.
- Never: decoder MPEG por software en el EE (fuera del espíritu del SDK).

## Open Questions
- ¿Fuente del stream en el sample: buffer embebido, `host:` o CDVD?
  (propuesta: buffer embebido chico, sin dependencias de red/disco).
