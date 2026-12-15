//! Graphics Synthesizer display + GIF packet drawing for the PS2.
//!
//! Subset port of ps2sdk's `graph`/`libgs`/`draw` stack: display init
//! (`graph_initialize` equivalent), CSR-poll vsync, VRAM bump allocator,
//! packed-mode GIF packets (drawing environment, sprite fills) sent over
//! the DMAC GIF channel via `prussia_dma` transfers.
//!
//! V3.18 audit vs upstream (see `tasks/ee-remaining-audit-v318.md`):
//! - `draw`: environment/clear/finish/texture-transfer, primitive
//!   start/end + line/triangle/strip, `convert_rgbq/st/xyz`,
//!   enable/disable tests, framebuffer/texture-sampling setters are
//!   implemented. Remaining 2D shape helpers (arc/round-rect/point
//!   packet emitters in `draw2d`) have no in-tree sample consumer
//!   beyond what `prim_*` already covers and stay excluded.
//! - `libgs`: no separate C-ABI surface. Its operations map to this
//!   crate's Rust API (`GsResetGraph` -> `Display::init`,
//!   double-buffer -> `Display::flip_to`, packet tables ->
//!   `Packet` + `GifSender`, VRAM alloc -> `vram_allocate`), which
//!   is the V1 Rust-idiomatic decision; a symbol-for-symbol port
//!   would duplicate state with no consumer.
//! - `packet`/`packet2`: covered by `Packet` (packed/IMAGE tags)
//!   and `vu::VuPacket` (packet2 chain/VIF builders incl. the
//!   `packet2_utils_vu_*` sequences the VU1 sample uses).
//! - `libvux`: excluded. No in-tree consumer exists; its software
//!   matrix/vector surface overlaps `prussia_math3d`, and VU1
//!   transform work in samples goes through microcode + `VuPacket`.

#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

pub mod display;
/// Bitmap font (KROM) with VRAM glyph atlas.
pub mod font;
pub mod packet;
pub mod regs;
/// VU1/VIF1 packet building and microprogram upload.
pub mod vu;

pub use display::{Display, Framebuffer, Psm, VideoMode};
pub use packet::{GifSender, Packet, Vertex};
