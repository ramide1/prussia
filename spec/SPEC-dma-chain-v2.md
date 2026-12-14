# Spec Delta: dma-chain — V2

Status: proposed. Delta sobre V1 (`prussia_dma` transfers normales).

## Objective
Modo chain del DMAC EE: tags `DMA_CNT`/`DMA_REF`/`DMA_END` en buffers del
usuario para scatter-gather (paquetes GIF encadenados de `packet2`,
lectura CDVD por streaming, uploads de texturas fragmentadas).

## Current Behavior
`Transfer::from_mem/to_mem` programa el canal en modo normal con un solo
bloque contiguo (el tagging lo hace el driver). No hay tags visibles al
usuario ni encadenado entre buffers.

## New Behavior (en `prussia_dma`)
- Builders de tags: `DmaTag::ref_(addr, size)`, `cnt`, `end` con los bits
  de `dma_tags.h` (addr>>4, size, IRQ, END flag).
- `Transfer::chain(channel, tags_and_buffers)` que programa el canal en
  modo chain (CHCR + TTE=1) encadenando los tags, manteniendo el modelo de
  ownership (el token del canal vive en el `Transfer` hasta `wait()`).
- Vista segura: buffers prestados como `&'static mut Aligned<..>` igual que
  en modo normal; el builder no expone direcciones crudas sin ownership.

## Referencia ps2sdk
`ee/dma/include/dma_tags.h`, `ee/dma/src/dma.c` (channel setup),
`ee/packet2/src/packet2.c` (uso chain), EE User's Manual §DMAC.

## Success Criteria
- [ ] Un packet2 chain de `graphics-complete` (o sample DMA dedicado con 2–3
      buffers) llega completo al GIF en PCSX2 (resulto visual o por contador).
- [ ] Los transfers normales de V1 siguen verdes (regresión gs_sample).

## Out of Scope
- VIF-code generation (eso es `graphics-complete`); chain entre canales.

## Open Questions
- ¿Tags alineados a 16B gestionados por el crate o por el llamador?
  (propuesta: el crate alinea internamente los buffers prestados).
