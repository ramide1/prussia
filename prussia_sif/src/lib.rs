//! SIF command transport and RPC client for the EE<->IOP link, plus IOP
//! bootstrap (loadfile/iopheap clients and IOP reset).
//!
//! Behavioural port of ps2sdk's `ee/kernel/src/{sifcmd,sifrpc,loadfile,
//! iopheap,iopcontrol}.c` client sides (Academic Free License 2.0).
//! Server-side RPC on the EE is out of scope for V1; the IOP side servers
//! are the existing modules loaded at boot or via [`bootstrap`].

#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

use core::fmt;

pub mod bootstrap;
pub mod cmd;
/// Runtime IOPRP image generation (`ee/ioprpgen` equivalent).
pub mod ioprpgen;
pub mod rpc;
pub mod sbv;
pub mod server;

/// SIF error code (ps2lib_err values preserved where applicable).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct SifError(pub i32);

impl fmt::Debug for SifError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "SifError(0x{:08x})", self.0 as u32)
    }
}

impl fmt::Display for SifError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "SIF error 0x{:08x}", self.0 as u32)
    }
}

/// Result of a SIF operation.
pub type Result<T> = core::result::Result<T, SifError>;

/// `E_SIF_PKT_ALLOC`
pub const E_PKT_ALLOC: i32 = 0xd610;
/// `E_SIF_PKT_SEND`
pub const E_PKT_SEND: i32 = 0xd611;
/// `E_SIF_RPC_BIND`
pub const E_RPC_BIND: i32 = 0xd612;
/// `E_SIF_RPC_CALL`
pub const E_RPC_CALL: i32 = 0xd613;
/// `E_LIB_SEMA_CREATE`
pub const E_SEMA_CREATE: i32 = 0xd602;

/// Uncached EE segment alias (`UNCACHED_SEG` in ps2sdk): IOP DMA writes
/// bypass the EE D-cache, so shared packet buffers live here.
pub(crate) fn uncached(p: *mut u8) -> *mut u8 {
    (p as usize | 0x2000_0000) as *mut u8
}
