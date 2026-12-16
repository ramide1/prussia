//! Safe Rust wrappers over the IOP kernel for Rust PS2 IOP modules.
//!
//! The IOP-side mirror of `prussia_kernel` (EE): threads, semaphores,
//! eventflags, message boxes, kernel alarms/timers, interrupt
//! handling with an `InInterrupt` token, system memory and caches,
//! and a `fmt::Write` console over `Kprintf`. Every public item
//! documents its C ps2sdk counterpart and IRX import group.
//!
//! Import groups used (see [`imports`]): `thbase`, `thsemap`,
//! `thevent`, `thmsgbx`, `intrman`, `loadcore`, `sysmem` — plus
//! `prussia_iop_rt::imports` (`sifman`) for SIF DMA.

#![no_std]
#![feature(asm_experimental_arch)]
#![deny(missing_docs)]

#[cfg(feature = "spawn")]
extern crate alloc;

use core::fmt;

/// IOP kernel modules.
pub mod console;
/// Eventflags (`thevent`).
pub mod eventflag;
/// Message boxes (`thmsgbx`).
pub mod mbx;
/// Fixed-size memory pools (`thfpool`).
pub mod fpool;
/// Variable-size memory pools (`thvpool`).
pub mod vpool;
/// System memory and caches (`sysmem`, `loadcore`).
pub mod mem;
/// Threads (`thbase`).
pub mod thread;
/// IOMAN device-driver framework (`ioman`).
pub mod ioman;
/// Semaphores (`thsemap`).
pub mod sema;
/// Kernel timers/alarms (`thbase` timer functions).
pub mod timer;
/// Interrupt handling (`intrman`).
pub mod intr;
/// Exception handlers (`excepman`).
pub mod excepman;
/// Vertical-blank callbacks (`vblank`).
pub mod vblank;

/// Raw import declarations (prefer the safe wrappers in siblings).
pub mod imports;

/// IOP kernel result: `Err` carries the negative kernel error code.
pub type Result<T> = core::result::Result<T, IopError>;

/// IOP kernel error (negative `KE_*` code returned by the C kernel).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IopError(pub i32);

impl fmt::Display for IopError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "iop kernel error {}", self.0)
    }
}

pub(crate) fn check(code: i32) -> Result<i32> {
    if code < 0 {
        Err(IopError(code))
    } else {
        Ok(code)
    }
}

/// Interrupt-context token (IOP-local, same pattern as EE
/// `prussia_kernel::InInterrupt`): obtained from
/// [`intr::interrupts_free`] or [`intr::suspend`], required by `i*`
/// functions, and unforgeable outside this crate (private state).
pub struct InInterrupt {
    state: i32,
}

impl InInterrupt {
    pub(crate) fn new(state: i32) -> Self {
        Self { state }
    }
    pub(crate) fn state(&self) -> i32 {
        self.state
    }
}
