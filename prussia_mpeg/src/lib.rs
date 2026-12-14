//! MPEG-1/2 decoding on the EE's IPU hardware (ps2sdk `ee/mpeg`
//! port, Academic Free License 2.0).
//! 
//! The bitstream state machine and picture/macroblock decoding
//! are a Rust port of `libmpeg.c`; the IPU register/DMA control
//! layer (bit FIFO feeding, BDEC/VDEC commands, CSC to RGBA) is a
//! port of `libmpeg_core.c`; the motion-compensation kernels
//! stay as the vendored `libmpeg_op.s` assembly (assembled by
//! `build.rs`, register names rewritten to numeric form).
//!
//! Usage mirrors the ps2sdk sample flow, idiomatically:
//!
//! ```no_run
//! # fn main() -> Result<(), prussia_mpeg::MpegError> {
//! let mut mpeg = prussia_mpeg::Mpeg::new();
//! mpeg.init()?;
//! mpeg.set_stream(&[]);
//! let mut frame = [0u8; 160 * 120 * 4];
//! loop {
//!     match mpeg.decode(&mut frame)? {
//!         prussia_mpeg::DecodeStatus::Frame { .. } => { /* draw frame */ }
//!         prussia_mpeg::DecodeStatus::EndOfStream => break,
//!     }
//! }
//! # Ok(())
//! # }
//! ```
//!
//! `decode` writes the displayed picture as RGBA32 macroblock
//! tiles (16x16 blocks in raster order) into the caller's buffer
//! once a picture is ready; the first picture primes the
//! reference frames exactly like `MPEG_Picture` does (output
//! lags input by one picture, B-frames reorder). Creating a
//! second `Mpeg` while one is alive is not supported (the IPU
//! state is a singleton, as in ps2sdk).
//!
//! Scratchpad use: decoding uses SPRAM 0x70000000..0x70003c00
//! for motion-compensation staging, same as upstream.

#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

extern crate alloc;

use alloc::boxed::Box;

pub mod decode;
pub mod ipu;

use ipu::{MacroBlock8, MbXy, Motion, Motions};

/// Errors returned by the MPEG decoder.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MpegError {
    /// Stream ended or is malformed (no sequence/picture found).
    InvalidStream,
    /// Caller output buffer is smaller than width*height*4.
    OutputTooSmall,
    /// `decode` called before `init`, or `init` called twice.
    NotInitialized,
    /// Frame arena allocation failed.
    NoMemory,
}

/// Result of an MPEG operation.
pub type Result<T> = core::result::Result<T, MpegError>;

/// Sequence parameters from the MPEG sequence header
/// (`MPEGSequenceInfo`, minus the internal EOF flag).
#[derive(Clone, Copy, Debug, Default)]
pub struct SequenceInfo {
    /// Picture width in pixels (macroblock-rounded after init).
    pub width: i32,
    /// Picture height in pixels (macroblock-rounded after init).
    pub height: i32,
    /// Pictures decoded so far in this sequence.
    pub frame_count: i32,
    /// MPEG profile id (-1 when unknown/MPEG-1).
    pub profile: i32,
    /// MPEG level id (-1 when unknown/MPEG-1).
    pub level: i32,
    /// Chroma format (1 = 4:2:0).
    pub chroma_format: i32,
    /// Video format from sequence display extension.
    pub video_format: i32,
    /// Milliseconds per frame (from frame-rate code).
    pub ms_per_frame: i32,
}

/// Outcome of one [`Mpeg::decode`] call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeStatus {
    /// A picture was decoded and CSC-converted into the output
    /// buffer (RGBA32 macroblock tiles, 16x16 raster order).
    Frame {
        /// Picture width in pixels.
        width: u32,
        /// Picture height in pixels.
        height: u32,
    },
    /// End of sequence or end of stream reached.
    EndOfStream,
}

/// `MPEGSequenceInfo` wire layout used inside the context.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub(crate) struct SequenceInfoRepr {
    pub width: i32,
    pub height: i32,
    pub frame_count: i32,
    pub profile: i32,
    pub level: i32,
    pub chroma_format: i32,
    pub video_format: i32,
    pub f_eof: i32,
    pub ms_per_frame: i32,
}

impl Default for SequenceInfoRepr {
    fn default() -> Self {
        Self {
            width: 0,
            height: 0,
            frame_count: 0,
            profile: -1,
            level: -1,
            chroma_format: 1,
            video_format: 5,
            f_eof: 0,
            ms_per_frame: 0,
        }
    }
}

/// Decoder context (`_MPEGContext`): layout must match the C
/// original because the vendored asm kernels index
/// `Motion`/`Motions` fields by offset.
#[repr(C)]
#[derive(Default)]
pub(crate) struct Context {
    pub si: SequenceInfoRepr,
    pub fwd_pts: i64,
    pub bck_pts: i64,
    pub aux_pts: i64,
    pub mb_width: i32,
    pub mb_height: i32,
    pub frame_arena: *mut u8,
    pub fwd_frame: *mut MacroBlock8,
    pub bck_frame: *mut MacroBlock8,
    pub aux_frame: *mut MacroBlock8,
    pub cur_frame: *mut MacroBlock8,
    pub mbxy: *mut MbXy,
    pub cur_frame_y: *mut u8,
    pub cur_frame_cbcr: *mut u8,
    pub fr_code: i32,
    pub mb_stride: i32,
    pub mb_count: i32,
    pub f_prog_seq: i32,
    pub f_mpeg2: i32,
    pub f_rep_ff: i32,
    pub f_top_ff: i32,
    pub f_fp_frm_dct: i32,
    pub f_cons_mv: i32,
    pub f_sec_field: i32,
    pub f_error: i32,
    pub f_dc_rst: i32,
    pub q_scale: i32,
    pub pict_struct: i32,
    pub pict_coding_type: i32,
    pub fpf_vector: i32,
    pub fwd_f_code: i32,
    pub fpb_vector: i32,
    pub bck_f_code: i32,
    pub f_code: [[i32; 2]; 2],
    pub cur_mc: i32,
    pub mc: [Motions; 2],
    pub cur_motions: *mut Motions,
}

/// Stream source state handed to the core data callback.
#[derive(Default)]
pub(crate) struct StreamState {
    pub src: *const u8,
    pub len: usize,
    pub pos: usize,
}

#[derive(Default)]
pub(crate) struct Inner {
    pub ctx: Context,
    pub stream: StreamState,
    pub do_mc_first: bool,
    pub first_picture: bool,
    pub initialized: bool,
    pub arena_size: usize,
}

/// Motion-compensation kernel signature (asm in `libmpeg_op.s`).
pub(crate) type MotionFn =
    unsafe extern "C" fn(*mut Motion, *mut u8, *mut i16, i32, i32, i32, i32, i32);
/// Block put/add kernel signature (asm).
pub(crate) type BlockFn = unsafe extern "C" fn(*mut Motions);

extern "C" {
    pub(crate) fn _MPEG_put_luma(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_luma_X(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_luma_Y(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_luma_XY(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_luma(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_luma_X(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_luma_Y(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_luma_XY(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_chroma(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_chroma_X(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_chroma_Y(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_chroma_XY(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_chroma(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_chroma_X(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_chroma_Y(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_avg_chroma_XY(m: *mut Motion, a2: *mut u8, a3: *mut i16, a4: i32, var1: i32, ta: i32, a7: i32, a8: i32);
    pub(crate) fn _MPEG_put_block_fr(arg0: *mut Motions);
    pub(crate) fn _MPEG_put_block_fl(arg0: *mut Motions);
    pub(crate) fn _MPEG_put_block_il(arg0: *mut Motions);
    pub(crate) fn _MPEG_add_block_frfr(arg0: *mut Motions);
    pub(crate) fn _MPEG_add_block_frfl(arg0: *mut Motions);
    pub(crate) fn _MPEG_add_block_ilfl(arg0: *mut Motions);
    pub(crate) fn _MPEG_do_mc(arg0: *mut Motion);
}

/// IPU hardware MPEG decoder (singleton, like `libmpeg`).
pub struct Mpeg {
    inner: Box<Inner>,
}

impl Mpeg {
    /// Create a decoder (no IPU state touched until [`init`](Self::init)).
    pub fn new() -> Self {
        let mut inner = Box::new(Inner::default());
        inner.ctx.si = SequenceInfoRepr::default();
        Self { inner }
    }

    /// Initialize the IPU and reset sequence state
    /// (`MPEG_Initialize` + core `_MPEG_Initialize`).
    pub fn init(&mut self) -> Result<()> {
        if self.inner.initialized {
            return Err(MpegError::NotInitialized);
        }
        let inner = &mut *self.inner;
        decode::reset_context(&mut inner.ctx);
        ipu::initialize(
            stream_feed,
            &mut inner.stream as *mut StreamState as *mut core::ffi::c_void,
            &mut inner.ctx.si.f_eof,
        );
        inner.initialized = true;
        inner.first_picture = true;
        inner.do_mc_first = true;
        Ok(())
    }

    /// Point the decoder at a complete elementary stream in
    /// memory. `data` must stay alive and unmodified until
    /// decoding finishes (the IPU reads it by DMA).
    pub fn set_stream(&mut self, data: &[u8]) {
        self.inner.stream.src = data.as_ptr();
        self.inner.stream.len = data.len();
        self.inner.stream.pos = 0;
    }

    /// Current sequence parameters (meaningful after the first
    /// picture header has been parsed).
    pub fn info(&self) -> SequenceInfo {
        let si = &self.inner.ctx.si;
        SequenceInfo {
            width: si.width,
            height: si.height,
            frame_count: si.frame_count,
            profile: si.profile,
            level: si.level,
            chroma_format: si.chroma_format,
            video_format: si.video_format,
            ms_per_frame: si.ms_per_frame,
        }
    }

    /// Whether the stream signalled end-of-data.
    pub fn at_eof(&self) -> bool {
        self.inner.ctx.si.f_eof != 0
    }

    /// Decode the next displayable picture into `out` (RGBA32
    /// macroblock tiles; see crate docs). Returns
    /// [`DecodeStatus::EndOfStream`] at sequence end / EOF.
    pub fn decode(&mut self, out: &mut [u8]) -> Result<DecodeStatus> {
        if !self.inner.initialized {
            return Err(MpegError::NotInitialized);
        }
        decode::decode_next(&mut self.inner, out)
    }

    /// Release IPU/DMA resources (`MPEG_Destroy`); the decoder
    /// can be [`init`](Self::init)ed again afterwards.
    pub fn destroy(&mut self) {
        if self.inner.initialized {
            decode::destroy_seq(&mut self.inner);
            ipu::destroy();
            self.inner.initialized = false;
        }
    }
}

impl Default for Mpeg {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Mpeg {
    fn drop(&mut self) {
        self.destroy();
    }
}

/// Data callback for the core: normal-mode DMA of the next chunk
/// (<= 2048 bytes, 16-byte units) from the stream to the IPU.
pub(crate) extern "C" fn stream_feed(arg: *mut core::ffi::c_void) -> i32 {
    let st = unsafe { &mut *(arg as *mut StreamState) };
    if st.pos >= st.len {
        return 0;
    }
    let remaining = st.len - st.pos;
    let chunk = core::cmp::min(remaining, 2048);
    ipu::feed_chunk(st.src.wrapping_add(st.pos), chunk);
    st.pos += chunk;
    1
}
