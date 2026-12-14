//! IRX import tables (ps2sdk `irx.h` format) and extern declarations
//! for the IOP library functions a module can call.
//!
//! Each table lives in `.text` as: packed header (`magic`, `next`,
//! `version`, `mode`, `name[8]`) followed by 8-byte stubs
//! (`jr $ra` + `ori $zero, $zero, ordinal` encoding), terminated by
//! two zero words. The IOP loadcore patches each stub's jump word to
//! the resolved library function at load time. Ordinals and table
//! versions mirror the ps2sdk headers for each library.
//!
//! NOTE: a table is only emitted into the module when referenced
//! (its functions are actually called); declare the `extern "C"`
//! functions you use.

/// SIF DMA transfer descriptor (`SifDmaTransfer_t` in ps2sdk `sifman.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SifDmaTransfer {
    /// Source address.
    pub src: *mut u8,
    /// Destination address.
    pub dest: *mut u8,
    /// Transfer size in bytes.
    pub size: i32,
    /// Transfer attributes (0 for a plain IOP-to-EE transfer).
    pub attr: i32,
}

extern "C" {
    /// Queue SIF DMA transfers (`sceSifSetDma`, sifman ordinal 7);
    /// returns a nonzero transfer id, or 0 while the queue is busy.
    pub fn sceSifSetDma(dmat: *const SifDmaTransfer, count: i32) -> i32;
    /// Query a queued transfer (`sceSifDmaStat`, sifman ordinal 8);
    /// negative once the transfer has completed.
    pub fn sceSifDmaStat(trid: i32) -> i32;
}

// sifman import table (version 1.1): sceSifSetDma=7, sceSifDmaStat=8.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sifman\n",
    "_imp_sifman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sifman\\0\\0\"\n",
    ".globl sceSifSetDma\n",
    "sceSifSetDma:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceSifDmaStat\n",
    "sceSifDmaStat:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".word 0, 0\n",
);
