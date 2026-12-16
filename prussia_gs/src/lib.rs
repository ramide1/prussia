//! Graphics Synthesizer display + GIF packet drawing for the PS2.
//!
//! Subset port of ps2sdk's `graph`/`libgs`/`draw` stack: display init
//! (`graph_initialize` equivalent), CSR-poll vsync, VRAM bump allocator,
//! packed-mode GIF packets (drawing environment, sprite fills) sent over
//! the DMAC GIF channel via `prussia_dma` transfers.
//!
//! V3.18 audit vs upstream (see `tasks/ee-remaining-audit-v318.md`):
//! - `draw`: environment/clear/finish/texture-transfer, primitive
//!   start/end + line/triangle/strip/points/sprites, `convert_rgbq/st/xyz`,
//!   enable/disable tests, and the full `draw_environment` setter
//!   set (blending, buffers/TEX0/TEX2, dithering, fog, masking,
//!   prim override, mipmap, scissor, pixel test, wrapping, TEXA)
//!   are implemented on `Packet`; the 2D shape helpers live in
//!   the `draw2d` module (transliteration of `draw2d.c`).
//! - `graph_config` (`graph_make/get/set/load/save_config`) is
//!   implemented in the `graph_config` module, including
//!   upstream's `strcpy`-overwrite bug in `graph_make_config`
//!   (output collapses to `"<y>:"`) transliterated verbatim and
//!   documented there.
//! - `libfont`/`fontx`/`fontstudio`: `font` (KROM atlas),
//!   `fontx` (FontX2 file/KROM loads + point-list print with
//!   alignment incl. SJIS) and `fsfont` (FontStudio ini parse +
//!   fixed-UV sprite print) are implemented; see those modules.
//! - `libgs`: literal transliteration in the `libgs` module
//!   (env structs, low-level register setters, raw `dma.c`
//!   GIF sends, packet tables, VRAM allocator, double-buffer
//!   state), alongside the Rust-idiomatic `Display`/`Packet`
//!   surface above. The two paths keep separate state (as
//!   upstream `graph` vs `libgs` do); use one per program.
//! - `packet`/`packet2`: covered by `Packet` (packed/IMAGE tags)
//!   and `vu::VuPacket` (packet2 chain/VIF builders incl. the
//!   `packet2_utils_vu_*` sequences the VU1 sample uses).
//! - `libvux`: `vux` module (software transliteration of
//!   `vusw.c`/`vux.c`; `Vu0*` hardware entry points computed in
//!   software with identical math — documented deviation).

#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

pub mod display;
/// 2D shape helpers (`draw2d.c` transliteration over `Packet`).
pub mod draw2d;
/// `graph_config` mode-string helpers (`graph_make/get/set/load/save_config`).
pub mod graph_config;
/// Bitmap font (KROM) with VRAM glyph atlas.
pub mod font;
/// FontX2 fonts (`fontx_load`/`fontx_print_*` equivalents).
pub mod fontx;
/// FontStudio ini fonts (`fontstudio_*` equivalents).
pub mod fsfont;
/// Literal `libgs` surface (env structs, low-level setters,
/// packet tables, VRAM allocator) transliterated from
/// ps2sdk `ee/libgs`.
pub mod libgs;
pub mod packet;
pub mod regs;
/// VU1/VIF1 packet building and microprogram upload.
pub mod vu;
/// `libvux` VU matrix/vector helpers (software `Vux*` surface,
/// `Vu0*` entry points, global projection/world/view state).
pub mod vux;

pub use display::{Display, Framebuffer, Psm, VideoMode};
pub use packet::{GifSender, Packet, Vertex};
