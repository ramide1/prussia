//! SPU2 sound library (ps2sdk `iop/sound/libspu2` port): voices, ADSR,
//! reverb, transfers and streaming for the SPU2, used by `sdhd`,
//! `libsnd2`, `rspu2drv` and other IOP sound modules.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev), default build
//! (no `LIB_1300`/`LIB_1600`). Port status:
//!
//! - `regs` - SPU2 register access helpers.
//! - `config` - the IOP configuration register tables (`config.c`).
//! - `state` - the shared globals (one BSS struct).
//! - `spu` - core transfers, auto-DMA and register helpers (`spu.c`).
//! - `s_sfr` - `SpuStopFreeRun` (`s_sfr.c`).
//! - `s_i` - core selection and reverb end address (`s_i.c`).
//! - `s_ini` - `_SpuInit`, default callback, `SpuStart` (`s_ini.c`).
//! - `s_dcb` - DMA interrupt hook installation (`s_dcb.c`).
//! - `s_cb` - IRQ callback plumbing (`s_cb.c`).
//! - `s_sk` - `SpuSetKey` (`s_sk.c`).
//! - `s_f` - `SpuFlush` (`s_f.c`).
//! - `s_si`/`s_sia`/`s_sic` - IRQ control/address/callback (`s_si.c`,
//!   `s_sia.c`, `s_sic.c`).
//! - `s_stc` - transfer/auto-DMA callback accessors (`s_stc.c`).
//! - `s_w0` - `SpuWrite0` (`s_w0.c`).
//! - `st` - the streaming engine (`st.c`).
//! - `note` - note/pitch conversion (`s_n2p.c`).
//! - `voice_get`/`voice_set`/`voice_set_any` - the `s_g*`/`s_s*`
//!   register wrappers.
//! - `misc` - `SpuRead`/`SpuWrite`/`SpuQuit`/SPDIF setup and the other
//!   standalone entry points (`s_r.c`, `s_w.c`, `s_wp.c`, `s_q.c`,
//!   `s_do.c`, `s_rdd.c`, `s_se.c`, `s_sm.c`, `s_ih.c`, `s_it.c`,
//!   `s_itc.c`).
//!
//! Pending: the remaining `s_*` register wrappers and the memory
//! allocation helpers.

#![no_std]
#![allow(non_snake_case)]
#![allow(unpredictable_function_pointer_comparisons)]
#![allow(non_upper_case_globals)]

pub mod attr_get;
pub mod attr_set;
pub mod common_set;
pub mod config;
pub mod consts;
pub mod memory;
pub mod misc;
pub mod note;
pub mod regs;
pub mod reverb;
pub mod s_cb;
pub mod s_dcb;
pub mod s_f;
pub mod s_i;
pub mod s_ini;
pub mod s_sfr;
pub mod s_si;
pub mod s_sia;
pub mod s_sic;
pub mod s_sk;
pub mod s_stc;
pub mod s_w0;
pub mod spu;
pub mod st;
pub mod state;
pub mod volume;
pub mod voice_get;
pub mod voice_set;
pub mod voice_set_any;
