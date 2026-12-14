//! Graphics Synthesizer display + GIF packet drawing for the PS2.
//!
//! Subset port of ps2sdk's `graph`/`libgs`/`draw` stack: display init
//! (`graph_initialize` equivalent), CSR-poll vsync, VRAM bump allocator,
//! packed-mode GIF packets (drawing environment, sprite fills) sent over
//! the DMAC GIF channel via `prussia_dma` transfers.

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
