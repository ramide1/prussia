# Spec Delta: font — V2

Status: proposed. Delta sobre V1 (`prussia_gs` display/packet básico).
Depende de `SPEC-graphics-complete-v2` (texturas) — la fuente se sube a
VRAM y se dibuja con primitivas texturadas.

## Objective
Portar `ee/font` (libfont): carga de la fuente del sistema
(`rom0:FNTIMAGE` / fuente embebida según el sample), caché de glifos en
VRAM y dibujo de texto sobre el framebuffer GS.

## Current Behavior
Sin texto en pantalla (solo primitivas sólidas/texturadas de V1+V2-graphics).

## New Behavior (submódulo `prussia_gs::font` o crate `prussia_font`)
- `Font::load_system()` / `load(data: &[u8])`: parseo del formato de
  fuente de ps2sdk (`fontx`/`fsfont` en `ee/font/src`) fiel al original.
- `get_width(char/string)`, `draw_string(&mut GifSender, packet, x, y, s)`:
  genera paquetes de triángulos texturados por glifo usando la caché
  VRAM (upload on-demand como `fontx.c`).
- API mínima alineada a `libfont.h` sin exponer handles C.

## Referencia ps2sdk
`ee/font/{include/libfont.h,src/{fontx,fsfont}.c}`, samples en
`ee/font/samples`, formato FNTIMAGE en ROM.

## Success Criteria
- [ ] Sample: texto “Hello from Prussia” visible en PCSX2 sobre el
      fondo del sample de gráficos (captura de pantalla).
- [ ] Ancho de string medido coincide con el dibujo (sin solapamiento
      evidente en la captura).

## Out of Scope
- Fuentes custom TTF/PCX más allá del formato ps2sdk; layout Unicode
  completo (ASCII/Latin-1 del formato original).

## Open Questions
- ¿La fuente sale de `rom0:FNTIMAGE` vía `prussia_fileio` (sin assets
  nuevos) o se embebe un subconjunto? (propuesta: rom0 primero).
