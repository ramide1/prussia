//! libsnd2 (ps2sdk `iop/sound/libsnd2` port): PS2 sound library with
//! VAB handling, the SPU voice manager and the MIDI-style sequencer
//! (`Ss*`) API used by `rspu2drv`.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev).
//!
//! Port status: work in progress. The crate currently carries the type
//! and state foundation (`types`, `state`); the functional modules
//! (`seqinit`, `ssinit`, the `Ss*` API and the `src/vm` voice manager)
//! are ported incrementally.

#![no_std]
#![allow(non_snake_case)]
#![allow(non_upper_case_globals)]
#![allow(static_mut_refs)]

pub mod api;
pub mod auto;
pub mod cc;
pub mod ccadsr;
pub mod dmy;
pub mod de;
pub mod key;
pub mod midi;
pub mod midi_handlers;
pub mod noise;
pub mod nowon;
pub mod pb;
pub mod playback;
pub mod open;
pub mod pitch;
pub mod prog;
pub mod q_keyon;
pub mod seq;
pub mod sepinit;
pub mod seq_vol;
pub mod snd;
pub mod spb;
pub mod ssp;
pub mod ssstart;
pub mod stav;
pub mod ss_init;
pub mod state;
pub mod vm;
pub mod types;
pub mod ut;
pub mod vib;
pub mod vab;
pub mod vm_api;
