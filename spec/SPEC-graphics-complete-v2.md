# Spec Delta: graphics-complete — V2

Status: proposed. Delta sobre V1 (`prussia_gs` display+sprite básico).
Depende de `SPEC-dma-chain-v2` para packet2 chain.

## Objective
Paridad con `libgs`+`draw`+`packet2` de ps2sdk: primitivas completas
(puntos/líneas/triángulos/strips con y sin textura, iluminación por
vértice), upload de texturas y CLUT, y la interfaz VIF1/VU1 para subir
microcódigo y datos a la VU1.

## Current Behavior
V1: init de display, VRAM bump, paquetes packed con setup de entorno,
`fill_rect` sprite, vsync, doble buffer. Sin texturas, sin primitivas
de triángulo, sin chain packets, sin VU.

## New Behavior (en `prussia_gs`)
- `packet`: modo chain (tags DMA_REF al GIF vía `dma-chain`) además del
  packed actual; builders de primitivas: `prim_line`, `prim_triangle`,
  `prim_triangle_strip/fan` (con `XYZF2`/`XYZ3`, `RGBAQ`, `STQ` opcionales),
  `prim_sprite` ya existente.
- `texture`: upload a VRAM vía paquetes imagen GIF (`TEX0`, `BITBLTBUF`/
  `TRXPOS`/`TRXREG`/`TRXDIR` + datos) para PSM 32/24/16/8/4 (+H variantes
  si el sample lo pide), CLUT upload (`TEXCLUT`).
- `draw`: equivalentes a `draw2d`/`draw3d` mínimos usados por samples
  (`draw_triangle_*`, `draw_line_*`, `draw_sprite_*`, `draw_rect_*`
  a través de las primitivas nuevas, con structs tipados `Vertex {rgbaq,
  xyz, stq}`).
- `vu`: interfaz VIF1/VU1 — subir microprograma (`VIF1` direct/MSCNT),
  datos DMAC→VU1 (memoria de datos 4KB) y disparar (`VU1` regs vía GIF
  `MSKPATH3`/`VIF1`); sin compilador de microcódigo (eso es trabajo del
  usuario en ASM propio, el SDK solo transporta).

## Referencia ps2sdk
`ee/libgs/{include/libgs.h,src/{lowlevel,packets,primitives,texture,
dma,sync}.c}`, `ee/draw/src/{draw,draw2d,draw3d,draw_environment}.c`,
`ee/packet2/{include,src}`, `common/include/{gif_tags,vif_codes,
vif_registers,gs_gp}.h`, samples `ee/libgs/samples`, `ee/draw/samples`.

## Success Criteria
- [ ] Sample traducido de un `libgs` sample con textura (o draw3d) se ve
      en PCSX2 (captura o contador de frames + sin errores GS en log).
- [ ] Upload de una textura 64x64 PSM32 y un triángulo texturado visibles.
- [ ] El sample de V1 (`gs_sample`) sigue verde sin cambios de API.

## Boundaries (delta)
- Ask first: agregar dependencia de `prussia_dma` chain-mode si el builder
  no cierra sin ella.
- Never: exponer raw tags sin ownership (mantener el modelo de V1).

## Open Questions
- ¿`draw` se expone como funciones libres estilo C o como métodos de un
  `DrawList` tipado? (propuesta: builder tipado, paridad funcional).
- ¿VIF1/VU1 entra en esta spec o queda en `SPEC-vu1-v2` separada?
