# Spec: graphics-gs — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Dibujar en pantalla desde Rust: configurar el GS (modo/display/framebuffer en
VRAM), armar paquetes GIF/VIF con `prussia_dma` y sincronizar por VSync. Es el
`graph` + `packet2` de ps2sdk, reimplementado idiomáticamente.

## Referencia ps2sdk
`ee/graph/include/graph.h` (`graph_initialize`, `graph_set_mode/screen/framebuffer/bgcolor`,
`graph_wait_vsync/hsync`, `graph_add_vsync_handler`, `graph_shutdown`) y
`graph_vram.h`; `ee/packet2/include/packet2*.h` (chain packets, tags GIF);
`ee/libgs/include/libgs.h` (2414 líneas, registros GS privilegiados);
`common/include/{gs_gp,gs_privileged,gs_psm,gif_registers,gif_tags,vif_registers,vif_codes}.h`.
Sample: `ee/graph/samples/graph.c`. El acceso a registros puede apoyarse en el
PAC `playstation2-pac-rs` (hoy sin consumidores) — decidir en Plan.

## Estado actual / gap
`prussia_bios::set_gs_crt` (syscall 2) es el único contacto con el GS.
`prussia_dma` tiene el canal GIF como token pero sin construcción de paquetes.

## API a implementar (crate nuevo `prussia_gs`)
- VRAM/display: `Display::new(width,height,psm,interlace,mode)` (equivalente a
  `graph_initialize/set_mode/set_screen`), doble framebuffer, `set_bgcolor`,
  `wait_vsync`, y registro de handler VSync vía `ee-kernel` (`AddIntcHandler`).
- Paquetes: builder de chain packets GIF (tags `GIF_TAG`, primitivas) y VIF
  básico para subir datos/texturas, ejecutado con `Transfer::from_mem` sobre el
  canal GIF de `prussia_dma`; aliasing: el buffer no se toca hasta `wait()`.
- `shutdown`/restaurar CRT al salir (best-effort en V1).

## Success Criteria
- [ ] Sample traducido de `ee/graph/samples/graph.c`: en PCSX2 se ve fondo de
      color sólido (y una primitiva si el sample la dibuja) estable entre frames.
- [ ] Doble buffer alterna sin tearing visible en el sample; VSync handler corre.

## Out of Scope
- VU0/VU1 microprogramas y `libvux`, texturas complejas/sprite engine (`draw`),
  `mpeg`/IPU, aceleración 3D completa: paquetes VIF crudos bastan para V1.

## Open Questions
- ¿Base de registros: PAC `playstation2-pac-rs` o constantes propias de `gs_*`? (Plan)
- Formato de color inicial del sample: ¿16bpp o 32bpp? (Plan, según el sample C)
