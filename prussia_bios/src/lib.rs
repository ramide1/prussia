//! A Rust implementation of the PlayStation 2 BIOS.
//!
//! Compatibility shim: the actual syscall wrappers now live in
//! `prussia_kernel`; this crate keeps its original two-function API.

#![no_std]
#![deny(missing_docs)]

/// The Graphics Synthesizer video mode, passed to `set_gs_crt`.
#[repr(i16)]
pub enum VideoMode {
    /// PAL, 720x576@50Hz interlaced, as used in most of Europe.
    Pal = 2,
    /// NTSC, 720x480@59.97Hz interlaced, as used in North America and Japan.
    Ntsc = 3,
}

/// Whether interlacing is enabled, passed to `set_gs_crt`.
#[repr(i16)]
pub enum Interlacing {
    /// Do not interlace frames.
    Noninterlaced = 0,
    /// Interlace frames, blending between them.
    Interlaced = 1,
}

/// Whether to read every line or every other line, passed to `set_gs_crt`.
#[repr(i16)]
pub enum FieldFrameMode {
    /// Read every line from a frame.
    Frame = 0,
    /// Read every other line from a frame.
    Field = 1,
}

/// Configure the Graphics Synthesizer's display controller to output a given VideoMode.
pub fn set_gs_crt(imode: Interlacing, vmode: VideoMode, ffmode: FieldFrameMode) {
    prussia_kernel::set_gs_crt(imode as i16, vmode as i16, ffmode as i16);
}

/// Exit the program and return to the PS2 browser.
///
/// This function is not recommended for use if developing with PS2Link; it won't return to PS2Link
/// but instead go straight to the browser, meaning you'll need to relaunch PS2Link. Instead, use
/// `sleep_thread`.
pub fn exit(return_code: u32) -> ! {
    prussia_kernel::exit(return_code as i32)
}
