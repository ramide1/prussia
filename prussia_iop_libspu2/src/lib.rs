//! SPU2 sound library (ps2sdk `iop/sound/libspu2` port): voices, ADSR,
//! reverb, transfers and streaming for the SPU2, used by `sdhd`,
//! `libsnd2`, `rspu2drv` and other IOP sound modules.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev). Port status:
//!
//! - `regs` - SPU2 register access helpers.
//! - `config` - the IOP configuration register tables (`config.c`).
//! - `s_sfr` - `SpuStopFreeRun` (`s_sfr.c`).
//!
//! Pending: the rest of the library (`spu.c`, `st.c` and the `s_*`
//! register wrappers).

#![no_std]

pub mod config;
pub mod regs;
pub mod s_sfr;
