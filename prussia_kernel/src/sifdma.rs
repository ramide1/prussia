//! SIF DMA and register syscalls (`sceSifSetDma` family).

use crate::syscall::*;
use crate::{check, InInterrupt, Result};

/// `SifDmaTransfer_t` (sifdma.h): one DMA segment.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SifDmaTransfer {
    /// Source address.
    pub src: usize,
    /// Destination address.
    pub dest: usize,
    /// Transfer size in bytes.
    pub size: i32,
    /// Attributes (`SIF_DMA_ERT`, `SIF_DMA_INT_O`, …).
    pub attr: i32,
}

const _: () = assert!(core::mem::size_of::<SifDmaTransfer>() == 16);

/// SIF system register ids (`SIF_SYSREG_*` in sifdma.h).
pub mod sysreg {
    /// `SIF_SYSREG_SUBADDR`
    pub const SUBADDR: i32 = 0x8000_0000u32 as i32;
    /// `SIF_SYSREG_MAINADDR`
    pub const MAINADDR: i32 = 0x8000_0001u32 as i32;
    /// `SIF_SYSREG_RPCINIT`
    pub const RPCINIT: i32 = 0x8000_0002u32 as i32;
    /// `SIF_REG_MAINADDR`
    pub const REG_MAINADDR: i32 = 1;
    /// `SIF_REG_SUBADDR`
    pub const REG_SUBADDR: i32 = 2;
    /// `SIF_REG_MSFLAG`
    pub const REG_MSFLAG: i32 = 3;
    /// `SIF_REG_SMFLAG`
    pub const REG_SMFLAG: i32 = 4;
}

/// Kick off SIF DMA transfers (`sceSifSetDma`); returns transfer id (0 = failure).
pub fn set_dma(transfers: &[SifDmaTransfer]) -> Result<i32> {
    check(unsafe {
        syscall2(
            NR_SIF_SET_DMA,
            transfers.as_ptr() as i32,
            transfers.len() as i32,
        )
    })
}

/// `isceSifSetDma`: from interrupt context.
pub fn i_set_dma(_token: &InInterrupt, transfers: &[SifDmaTransfer]) -> Result<i32> {
    check(unsafe {
        syscall2(
            NR_I_SIF_SET_DMA,
            transfers.as_ptr() as i32,
            transfers.len() as i32,
        )
    })
}

/// Status of a DMA transfer (`sceSifDmaStat`): >= 0 while running.
pub fn dma_stat(transfer_id: i32) -> i32 {
    unsafe { syscall1(NR_SIF_DMA_STAT, transfer_id) }
}

/// Stop SIF0 DMA (`sceSifStopDma`).
pub fn stop_dma() {
    unsafe { syscall0(NR_SIF_STOP_DMA) };
}

/// Set up the SIF0 DMA chain (`sceSifSetDChain`).
pub fn set_dchain() {
    unsafe { syscall0(NR_SIF_SET_DCHAIN) };
}

/// `isceSifSetDChain`: from interrupt context.
pub fn i_set_dchain(_token: &InInterrupt) {
    unsafe { syscall0(NR_I_SIF_SET_DCHAIN) };
}

/// Write a SIF (system) register (`sceSifSetReg`).
pub fn set_reg(reg: i32, val: i32) {
    unsafe { syscall2(NR_SIF_SET_REG, reg, val) };
}

/// Read a SIF (system) register (`sceSifGetReg`).
pub fn get_reg(reg: i32) -> i32 {
    unsafe { syscall1(NR_SIF_GET_REG, reg) }
}
