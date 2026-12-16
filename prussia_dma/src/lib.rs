//! DMA Controller routines for the Sony PlayStation 2.
//!
//! The DMA Controller (DMAC) provides memory transfer for the peripherals of the PS2. Specifically
//! it links to the GS Interface (GIF), the VU Interfaces (VIF0/VIF1), the SBUS Interface (SIF, for
//! the Input/Output Processor) and the Image Processing Unit (IPU).
//!
//! Most DMA transfers are represented through the `Transfer` struct, and can be created through
//! the `Transfer::from_mem` and `Transfer::to_mem` functions.
//!
//! Ownership of a channel is represented through the `Vif0`, `Vif1`, `Gif` (etc) types, which are
//! moved into a `Transfer` while it is in progress to avoid multiple transfers on the same
//! channel. A singleton for these channels is provided in `Channels::take()`.
//!
//! # Examples
//!
//! ```
//! use prussia_dma as dma;
//! fn write_transfer(gif: dma::Gif) -> dma::Gif {
//!     // Note: don't actually send this to the GIF.
//!     static mut DATA: Aligned<A16, [u32; 4]> = Aligned([0xdeadbeef, 0xcafed00d, 0x0c0ffee0, 0xcafebabe]);
//!
//!     let tx = dma::Transfer::from_mem(gif, unsafe { &mut DATA });
//!
//!     // Transfer in progress; don't touch DATA.
//!     // In future versions, there may be a better solution for avoiding memory aliasing.
//!
//!     let (gif, _) = tx.wait();
//!
//!     // Modifying DATA is now safe.
//!
//!     gif
//! }
//! ```

#![no_std]
#![allow(dead_code)]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

extern crate aligned;

use aligned::{Aligned, A16};
use core::{mem, ptr, sync::atomic};

mod control;
mod devices;

pub use crate::control::Status;
pub use crate::devices::{Gif, IpuFrom, IpuTo, Sif0, Sif1, Sif2, SpramFrom, SpramTo, Vif0, Vif1};

/// Represents the channels of the DMA controller.
pub struct Channels {
    vif0: Vif0,
    vif1: Vif1,
    gif: Gif,
    ipu_from: IpuFrom,
    ipu_to: IpuTo,
    sif0: Sif0,
    sif1: Sif1,
    sif2: Sif2,
    spram_from: SpramFrom,
    spram_to: SpramTo,
}

impl Channels {
    /// Return the DMA channels, *once*.
    pub fn take() -> Option<Self> {
        static mut TAKEN: bool = false;
        unsafe {
            if !TAKEN {
                TAKEN = true;
                Some(Self::steal())
            } else {
                None
            }
        }
    }

    unsafe fn steal() -> Self {
        Channels {
            vif0: Vif0 {},
            vif1: Vif1 {},
            gif: Gif {},
            ipu_from: IpuFrom {},
            ipu_to: IpuTo {},
            sif0: Sif0 {},
            sif1: Sif1 {},
            sif2: Sif2 {},
            spram_from: SpramFrom {},
            spram_to: SpramTo {},
        }
    }

    /// Initialise a DMA channel.
    fn init<T: devices::Address>(_dev: &mut T) {
        unsafe {
            // Zero the registers of the device.
            ptr::write_volatile(T::CONTROL, 0);
            ptr::write_volatile(T::ADDRESS, 0);
            ptr::write_volatile(T::COUNT, 0);
        }

        atomic::compiler_fence(atomic::Ordering::SeqCst);
    }

    /// Initialise and return the DMA channels.
    pub fn split(
        mut self,
    ) -> (
        Vif0,
        Vif1,
        Gif,
        IpuFrom,
        IpuTo,
        Sif0,
        Sif1,
        Sif2,
        SpramFrom,
        SpramTo,
    ) {
        Channels::init(&mut self.vif0);
        Channels::init(&mut self.vif1);
        Channels::init(&mut self.gif);
        Channels::init(&mut self.ipu_from);
        Channels::init(&mut self.ipu_to);
        // NOTE: the SIF channels are deliberately NOT zeroed here.
        // SIF0's CHCR is owned by the kernel SIFCMD receive chain
        // after `sceSifInitCmd` (STR must stay set, MODE=chain);
        // zeroing it after SIF init permanently breaks RPC
        // completion because the SIF layer initialises once-only
        // and never re-enables the channel (verified empirically:
        // FileIo RPC hung forever after GifSender::new() when a
        // flush followed it). SIF1/SIF2 are programmed per transfer
        // by the kernel/`Transfer` (which writes a full CHCR), so
        // leaving their registers alone is safe for token users.
        Channels::init(&mut self.spram_from);
        Channels::init(&mut self.spram_to);

        (
            self.vif0,
            self.vif1,
            self.gif,
            self.ipu_from,
            self.ipu_to,
            self.sif0,
            self.sif1,
            self.sif2,
            self.spram_from,
            self.spram_to,
        )
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TransferDirection {
    ToMem,
    FromMem,
}

/// An in-progress DMA transfer.
///
/// This struct holds a mutable reference to the data that it is operating on to ensure it does not
/// go out of scope while the transfer is in progress. It also owns the channel that it is
/// operating on to avoid multithread races.
pub struct Transfer<DEVICE: devices::Address, T: 'static> {
    data: &'static mut Aligned<A16, [T]>,
    dev: DEVICE,
    dir: TransferDirection,
}

impl<DEVICE: devices::ReadChannel + devices::Address, T> Transfer<DEVICE, T> {
    /// Perform a DMA transfer from a device to memory, and return a `Transfer` object bound to
    /// the destination object.
    ///
    /// Reading from a write-only device is prevented at compile time through use of internal marker
    /// traits. Reading zero quadwords has no effect. Correct alignment is ensured through use of
    /// `Aligned<A16, [T]>`.
    ///
    /// # Examples
    ///
    /// ```
    /// let mut data = Aligned([0u32; 4]);
    /// {
    ///     let transfer = Transfer::to_mem(SIF0, &mut data);
    ///     // Do work.
    /// }
    /// // The contents of data are now one quadword from SIF0 (the IOP).
    /// ```
    #[allow(clippy::wrong_self_convention)]
    pub fn to_mem(dev: DEVICE, data: &'static mut Aligned<A16, [T]>) -> Transfer<DEVICE, T> {
        Transfer::transfer(TransferDirection::ToMem, dev, data)
    }
}

impl<DEVICE: devices::WriteChannel + devices::Address, T> Transfer<DEVICE, T> {
    /// Perform a DMA transfer from memory to a device, and return a `Transfer` object bound to
    /// the source object.
    ///
    /// Writing to a read-only device is prevented at compile time through use of internal marker
    /// traits. Writing zero quadwords has no effect. Correct alignment is ensured through use of
    /// `Aligned<A16, T>`.
    ///
    /// # Examples
    ///
    /// ```
    /// let mut data = Aligned[0u32; 4];
    /// {
    ///     let transfer: Transfer<Gif, u32> = Transfer::from_mem(GIF, &mut data);
    ///     // Do work.
    /// }
    /// // The contents of data have now been transferred to the GIF.
    /// ```
    pub fn from_mem(dev: DEVICE, data: &'static mut Aligned<A16, [T]>) -> Transfer<DEVICE, T> {
        Transfer::transfer(TransferDirection::FromMem, dev, data)
    }

    /// `dma_channel_send_normal_ucab` equivalent: like
    /// [`Transfer::from_mem`] but programs MADR with the
    /// uncached-segment alias (`addr | 0x20000000`) and skips
    /// the D-cache writeback (the DMAC reads main memory
    /// directly through the uncached alias). The buffer must
    /// already be coherent (e.g. built through the uncached
    /// alias or flushed by the caller).
    pub fn from_mem_ucab(dev: DEVICE, data: &'static mut Aligned<A16, [T]>) -> Transfer<DEVICE, T> {
        Transfer::transfer_ucab(TransferDirection::FromMem, dev, data)
    }
}

impl<DEVICE: devices::Address, T: 'static> Transfer<DEVICE, T> {
    fn transfer(
        dir: TransferDirection,
        dev: DEVICE,
        data: &'static mut Aligned<A16, [T]>,
    ) -> Transfer<DEVICE, T> {
        Self::transfer_inner(dir, dev, data, false)
    }

    fn transfer_ucab(
        dir: TransferDirection,
        dev: DEVICE,
        data: &'static mut Aligned<A16, [T]>,
    ) -> Transfer<DEVICE, T> {
        Self::transfer_inner(dir, dev, data, true)
    }

    fn transfer_inner(
        dir: TransferDirection,
        dev: DEVICE,
        data: &'static mut Aligned<A16, [T]>,
        ucab: bool,
    ) -> Transfer<DEVICE, T> {
        let address = if ucab {
            (data.as_ptr() as usize) | 0x2000_0000
        } else {
            data.as_ptr() as usize
        };
        // This assumes that data is on a 16-byte boundary.
        let qword_count: usize = (data.len() * mem::size_of::<T>()) / 16;

        // The EE User's Manual (5.10 Restrictions) states not to initiate a DMA transfer with a
        // qword count of zero (possibly because it transfers zero qwords?). Either way, avoid this
        // situation, and because we don't set the STR bit, drop() will see a finished transaction
        // immediately.
        if qword_count != 0 {
            // Mirror ps2sdk `dma_channel_send_normal` exactly:
            //  1. clear the channel status (DMAC STAT at 0x1000e010),
            //  2. SyncDCache the source buffer (without this, real
            //     hardware DMAC reads stale main memory while the CPU
            //     sees fresh data in D-cache — PCSX2's coherent model
            //     hid this; on HW GIF packets arrived as zeroes),
            //  3. program MADR/QWC,
            //  4. write a full CHCR (DIR | MODE=0 | TIE | STR) instead
            //     of read-modify-write, so channel state left behind
            //     by a previous user (e.g. a launcher's chain-mode
            //     GIF channel) cannot leak into this transfer.
            unsafe {
                ptr::write_volatile(0x1000_e010 as *mut usize, 1usize << DEVICE::CHANNEL);
            }
            if dir == TransferDirection::FromMem && !ucab {
                prussia_kernel::sync_dcache(
                    data.as_ptr() as *const u8,
                    unsafe { (data.as_ptr() as *const u8).add(data.len() * mem::size_of::<T>()) },
                );
            }
            let control = (match dir {
                TransferDirection::ToMem => 0,
                TransferDirection::FromMem => 1,
            }) | (1 << 7) // TIE
                | (1 << 8); // STR
            unsafe {
                // Memory address to read data from.
                ptr::write_volatile(DEVICE::ADDRESS, address);
                // Number of 128-bit quadwords to read.
                ptr::write_volatile(DEVICE::COUNT, qword_count);
                // Avoid compiler reordering.
                atomic::compiler_fence(atomic::Ordering::SeqCst);
                // Start the transfer.
                ptr::write_volatile(DEVICE::CONTROL, control);
            }
        }

        Transfer { data, dev, dir }
    }

    /// Returns true if the DMA transfer has completed.
    pub fn is_done(&self) -> bool {
        // Check if the STR bit is zero. If we skipped transferring zero qwords in
        // to_mem()/from_mem() then this will be zero anyway.
        let control = unsafe { ptr::read_volatile(DEVICE::CONTROL) };
        let control = control & (1 << 8);

        control == 0
    }

    /// Wait for a transfer to complete, returning the buffer used for the transfer.
    ///
    /// Failing to wait for a DMA transfer means it will continue to completion in the
    /// background, but the channel will remain locked.
    pub fn wait(self) -> (DEVICE, &'static mut Aligned<A16, [T]>) {
        while !self.is_done() {}

        // Device-to-memory data landed in main memory; invalidate the
        // D-cache lines so the CPU does not read stale cached copies
        // (ps2sdk receive path does the InvalidDCache equivalent).
        if self.dir == TransferDirection::ToMem {
            prussia_kernel::invalid_dcache(
                self.data.as_ptr() as *const u8,
                unsafe { (self.data.as_ptr() as *const u8).add(self.data.len() * mem::size_of::<T>()) },
            );
        }

        atomic::compiler_fence(atomic::Ordering::SeqCst);

        (self.dev, self.data)
    }
}

/// DMA tag IDs (dma_tags.h).
pub mod dmatag_id {
    /// REFE: transfer QWC qwords from ADDR, then end.
    pub const REFE: u64 = 0x00;
    /// CNT: transfer QWC qwords following the tag, next tag follows the data.
    pub const CNT: u64 = 0x01;
    /// NEXT: transfer QWC qwords following the tag, next tag at ADDR.
    pub const NEXT: u64 = 0x02;
    /// REF: transfer QWC qwords from ADDR, next tag follows this tag.
    pub const REF: u64 = 0x03;
    /// END: transfer QWC qwords following the tag, then end.
    pub const END: u64 = 0x07;
}

/// Build a DMAC tag's low 64 bits: `QWC | PCE<<26 | ID<<28 | IRQ<<31 |
/// ADDR<<32 | SPR<<63` (PCE/IRQ/SPR are 0 here; see ps2sdk
/// `dma_tag_t`). The tag's upper 64 bits in memory are the first
/// transferred qword when TTE=1, and must be 0 when TTE=0.
pub const fn make_dmatag(qwc: u64, id: u64, addr: u64) -> u64 {
    (qwc & 0xffff) | ((id & 0x7) << 28) | (((addr & 0x7fff_ffff) & 0xffff_ffff) << 32)
}

/// Full `dma_tag_t` low/high words (`packet2_chain_set_dma_tag`
/// in ps2sdk): `QWC | PAD<<16 | PCE<<26 | ID<<28 | IRQ<<31 |
/// ADDR<<32 | SPR<<63`, upper word zero (OPT1/OPT2 fields; the
/// packet2 setter leaves them untouched, callers needing them
/// patch the second word themselves).
pub const fn make_dmatag_full(qwc: u64, pce: u64, id: u64, irq: u64, addr: u64, spr: u64) -> [u64; 2] {
    [
        (qwc & 0xffff)
            | ((pce & 3) << 26)
            | ((id & 7) << 28)
            | ((irq & 1) << 31)
            | (((addr & 0x7fff_ffff) & 0xffff_ffff) << 32)
            | ((spr & 1) << 63),
        0,
    ]
}

/// `dma_channel_fast_waits(channel)`: set the channel's CPCOND
/// bit in DMAC PCR (0x1000E020), so [`wait_fast`] releases as
/// soon as the transfer progresses rather than at completion.
pub fn channel_fast_waits(channel: usize) {
    unsafe {
        let pcr = 0x1000_e020 as *mut u32;
        ptr::write_volatile(pcr, ptr::read_volatile(pcr) | (1u32 << channel));
    }
}

/// `dma_wait_fast`: fast completion wait for channels with
/// [`channel_fast_waits`] set (upstream spins on BC0 until the
/// fast-wait condition releases; a compiler fence + `sync` is
/// the portable equivalent for our polling `Transfer` model —
/// callers awaiting exact completion should use `Transfer::wait`).
pub fn wait_fast() {
    atomic::compiler_fence(atomic::Ordering::SeqCst);
    unsafe {
        core::arch::asm!("sync", options(nostack, nomem));
    }
    atomic::compiler_fence(atomic::Ordering::SeqCst);
}

/// A chain-mode DMA image under construction in caller-owned memory.
///
/// Every tag occupies a full 128 bits in memory
/// (`[tag_lo][tag_hi]`), as the DMAC fetches 128 bits per tag:
///
/// * **TTE=0** ([`ChainImage::new`]): `tag_hi` is 0 and never
///   reaches the device. CNT/END data follows the tag; REF data
///   lives at the tag's ADDR and the next tag follows this tag.
/// * **TTE=1** ([`ChainImage::new_tte`], packet2 style): `tag_hi`
///   *is* transferred to the device before the QWC qwords, so it
///   carries the segment's first data qword (e.g. two VIF codes).
///   CNT/END QWC counts only the qwords *after* `tag_hi`.
///
/// Data slices are `&[u64]` (64-bit words): CNT/END data must be a
/// whole number of 128-bit qwords (even length; odd in TTE mode,
/// where the first word rides in `tag_hi`), REF payloads likewise
/// (even length). The buffer must be the `'static` allocation
/// handed to [`Transfer::chain_from_mem`] /
/// [`Transfer::chain_from_mem_tte`], and payloads referenced by
/// REF segments must stay alive until the transfer completes.
pub struct ChainImage {
    buf: &'static mut Aligned<A16, [u64]>,
    len: usize,
    last_tag: usize,
    last_id: u64,
    segments: usize,
    tte: bool,
}

impl ChainImage {
    /// Start building a TTE=0 chain image in `buf`.
    pub fn new(buf: &'static mut Aligned<A16, [u64]>) -> Self {
        Self {
            buf,
            len: 0,
            last_tag: 0,
            last_id: 0,
            segments: 0,
            tte: false,
        }
    }

    /// Start building a TTE=1 (packet2-style) chain image in `buf`.
    pub fn new_tte(buf: &'static mut Aligned<A16, [u64]>) -> Self {
        Self {
            tte: true,
            ..Self::new(buf)
        }
    }

    /// Whether this image is built for TTE=1 transfers.
    pub fn is_tte(&self) -> bool {
        self.tte
    }

    fn write_tag(&mut self, lo: u64, hi: u64) {
        let base = self.buf.as_mut_ptr();
        unsafe {
            ptr::write(base.add(self.len), lo);
            ptr::write(base.add(self.len + 1), hi);
        }
        self.last_tag = self.len;
        self.len += 2;
        self.segments += 1;
    }

    /// Append an inline CNT segment. In TTE mode `data` must have
    /// an odd number of words (the first rides in the tag's upper
    /// half); in normal mode an even number (whole qwords) after
    /// a zero upper half.
    pub fn push_segment(&mut self, data: &[u64]) {
        self.push_inline(dmatag_id::CNT, data);
    }

    /// Append an inline END segment (terminates the chain; no
    /// later segment may follow).
    pub fn push_end_segment(&mut self, data: &[u64]) {
        self.push_inline(dmatag_id::END, data);
    }

    fn push_inline(&mut self, id: u64, data: &[u64]) {
        if self.tte {
            assert!(
                data.len() % 2 == 1,
                "TTE CNT/END data must have an odd number of 64-bit words (first word rides in tag hi)"
            );
            assert!(self.len + 1 + data.len() <= self.buf.len(), "chain image overflow");
            let qwc = ((data.len() - 1) / 2) as u64;
            self.write_tag(make_dmatag(qwc, id, 0), data[0]);
            unsafe {
                ptr::copy_nonoverlapping(
                    data[1..].as_ptr(),
                    self.buf.as_mut_ptr().add(self.len),
                    data.len() - 1,
                );
            }
            self.len += data.len() - 1;
        } else {
            assert!(data.len() % 2 == 0, "CNT/END data must be whole 128-bit qwords");
            assert!(self.len + 2 + data.len() <= self.buf.len(), "chain image overflow");
            let qwc = (data.len() / 2) as u64;
            self.write_tag(make_dmatag(qwc, id, 0), 0);
            unsafe {
                ptr::copy_nonoverlapping(
                    data.as_ptr(),
                    self.buf.as_mut_ptr().add(self.len),
                    data.len(),
                );
            }
            self.len += data.len();
        }
        self.last_id = id;
    }

    /// Append a REF segment whose tag upper half is 0 (invisible
    /// in TTE=0 mode; two NOP VIF codes in TTE=1 mode).
    pub fn push_ref_segment(&mut self, data: &[u64]) {
        self.push_ref_segment_hi(data, 0);
    }

    /// Append a REF segment: transfer `data` (whole qwords, from
    /// its own address) after first transferring `hi` in TTE mode.
    /// The next tag follows this tag.
    pub fn push_ref_segment_hi(&mut self, data: &[u64], hi: u64) {
        assert!(data.len() % 2 == 0, "REF data must be whole 128-bit qwords");
        assert!(self.len + 2 <= self.buf.len(), "chain image overflow");
        let qwc = (data.len() / 2) as u64;
        self.write_tag(
            make_dmatag(qwc, dmatag_id::REF, data.as_ptr() as u64),
            hi,
        );
        self.last_id = dmatag_id::REF;
    }

    /// Number of segments pushed.
    pub fn segments(&self) -> usize {
        self.segments
    }

    fn finish(&mut self) {
        assert!(self.segments > 0, "chain image needs at least one segment");
        match self.last_id {
            dmatag_id::END => {}
            // CNT and END have identical source-chain data
            // semantics except termination, so patching suffices.
            dmatag_id::CNT => unsafe {
                let slot = self.buf.as_mut_ptr().add(self.last_tag);
                let tag = ptr::read(slot);
                ptr::write(slot, (tag & !(0x7u64 << 28)) | (dmatag_id::END << 28));
            },
            _ => panic!("chain image must end with a CNT or END segment (add push_end_segment)"),
        }
    }

    fn into_parts(self) -> (&'static mut Aligned<A16, [u64]>, usize) {
        (self.buf, self.len)
    }
}

impl<DEVICE: devices::WriteChannel + devices::Address> Transfer<DEVICE, u64> {
    /// Transfer a chain image in DMAC chain mode (TADR + MODE=1):
    /// the DMAC walks the tags in `image` until the END tag.
    ///
    /// The image's TTE mode (see [`ChainImage::new`] /
    /// [`ChainImage::new_tte`]) selects the CHCR TTE bit.
    ///
    /// The `Transfer` owns the channel token and the image buffer until
    /// `wait()` returns it.
    pub fn chain_from_mem(dev: DEVICE, image: ChainImage) -> Transfer<DEVICE, u64> {
        let tte = image.is_tte();
        Self::chain_from_mem_tte(dev, image, tte)
    }

    /// Chain transfer with explicit TTE (transfer-tag) bit; must
    /// match the mode the image was built with (see
    /// [`ChainImage::new_tte`]).
    pub fn chain_from_mem_tte(
        dev: DEVICE,
        mut image: ChainImage,
        tte: bool,
    ) -> Transfer<DEVICE, u64> {
        assert_eq!(image.is_tte(), tte, "chain image TTE mode mismatch");
        image.finish();
        let (buf, _len) = image.into_parts();
        let tag_addr = buf.as_ptr() as usize;
        // Writeback D-cache so the DMAC sees the tag words (ps2sdk
        // SyncDCache in send_chain; FlushCache is our whole-cache form).
        prussia_kernel::flush_cache(0);
        // Clear channel status (DMAC STAT at 0x1000e010), as ps2sdk's
        // dma_channel_send_chain does before programming the channel.
        unsafe {
            ptr::write_volatile(0x1000_e010 as *mut usize, 1usize << DEVICE::CHANNEL);
            ptr::write_volatile(DEVICE::COUNT, 0);
            ptr::write_volatile(DEVICE::ADDRESS, 0);
            ptr::write_volatile(DEVICE::TAG_ADDRESS, tag_addr);
        }
        atomic::compiler_fence(atomic::Ordering::SeqCst);
        let control = unsafe { ptr::read_volatile(DEVICE::CONTROL) };
        // DIR=1 (from mem), MODE=1 (chain, bits 2..3), TTE per image,
        // TIE=1, STR=1 (bit 8).
        let control = (control & !0x7)
            | 0x1
            | (0x1 << 2)
            | ((tte as usize) << 6)
            | (1 << 7)
            | (1 << 8);
        unsafe {
            ptr::write_volatile(DEVICE::CONTROL, control);
        }
        Transfer {
            data: buf,
            dev,
            dir: TransferDirection::FromMem,
        }
    }

    /// `dma_channel_receive_chain` equivalent: chain-mode
    /// receive into `data` (the device writes the leading tag
    /// and payload stream into the buffer at MADR). Unlike
    /// [`Transfer::chain_from_mem`] there is no prebuilt image:
    /// QWC is the buffer capacity in qwords and MODE=1 with
    /// DIR=0 starts the chain. `wait()` invalidates the
    /// D-cache over the buffer (ToMem direction).
    pub fn chain_to_mem(dev: DEVICE, data: &'static mut Aligned<A16, [u64]>) -> Transfer<DEVICE, u64> {
        let qword_count = data.len();
        if qword_count != 0 {
            unsafe {
                ptr::write_volatile(0x1000_e010 as *mut usize, 1usize << DEVICE::CHANNEL);
            }
            prussia_kernel::sync_dcache(
                data.as_ptr() as *const u8,
                unsafe { (data.as_ptr() as *const u8).add(data.len() * 8) },
            );
            unsafe {
                ptr::write_volatile(DEVICE::ADDRESS, data.as_ptr() as usize);
                ptr::write_volatile(DEVICE::COUNT, qword_count);
            }
            atomic::compiler_fence(atomic::Ordering::SeqCst);
            // DIR=0 (to mem), MODE=1 (chain), TIE=1, STR=1.
            let control = (0x1 << 2) | (1 << 7) | (1 << 8);
            unsafe {
                ptr::write_volatile(DEVICE::CONTROL, control);
            }
        }
        Transfer {
            data,
            dev,
            dir: TransferDirection::ToMem,
        }
    }
}

mod tests {
    use aligned::{Aligned, A16};

    use crate::Channels;
    use crate::Transfer;
    use crate::{Gif, IpuFrom, IpuTo, Sif0, Vif0, Vif1};

    fn test_vif0(vif0: Vif0) -> Vif0 {
        static mut DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);

        let dma = Transfer::from_mem(vif0, unsafe { &mut DATA });
        let (vif0, _) = dma.wait();

        vif0
    }

    fn test_vif1(vif1: Vif1) -> Vif1 {
        static mut DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);

        let dma = Transfer::from_mem(vif1, unsafe { &mut DATA });
        let (vif1, _) = dma.wait();

        let dma = Transfer::to_mem(vif1, unsafe { &mut DATA });
        let (vif1, _) = dma.wait();

        vif1
    }

    fn test_gif(gif: Gif) -> Gif {
        static mut DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);

        let dma = Transfer::from_mem(gif, unsafe { &mut DATA });
        let (gif, _) = dma.wait();

        gif
    }

    fn test_ipu(ipu_from: IpuFrom, ipu_to: IpuTo) -> (IpuFrom, IpuTo) {
        static mut READ_DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);
        static mut WRITE_DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);

        let dma_to = Transfer::from_mem(ipu_to, unsafe { &mut READ_DATA });
        let dma_from = Transfer::to_mem(ipu_from, unsafe { &mut WRITE_DATA });

        // Multiple transfers at once for fun and profit.
        // Note the separate read and write buffers; using the same buffer for multiple
        // simultaneous transfer is Undefined Behaviour.

        let (ipu_to, _) = dma_to.wait();
        let (ipu_from, _) = dma_from.wait();

        (ipu_from, ipu_to)
    }

    fn test_sif0(sif0: Sif0) -> Sif0 {
        static mut DATA: Aligned<A16, [u32; 4]> = Aligned([0u32; 4]);

        let dma = Transfer::to_mem(sif0, unsafe { &mut DATA });
        let (sif0, _) = dma.wait();

        sif0
    }

    // If this function compiles, this crate *should* be safe.
    fn test() {
        let chans = Channels::take().unwrap().split();

        test_vif0(chans.0);
        test_vif1(chans.1);
        test_gif(chans.2);
        test_sif0(chans.5);
    }
}
