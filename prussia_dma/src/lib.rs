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
        Channels::init(&mut self.sif0);
        Channels::init(&mut self.sif1);
        Channels::init(&mut self.sif2);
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
}

impl<DEVICE: devices::Address, T: 'static> Transfer<DEVICE, T> {
    fn transfer(
        dir: TransferDirection,
        dev: DEVICE,
        data: &'static mut Aligned<A16, [T]>,
    ) -> Transfer<DEVICE, T> {
        let address = data.as_ptr() as usize;
        // This assumes that data is on a 16-byte boundary.
        let qword_count: usize = (data.len() * mem::size_of::<T>()) / 16;
        // The 1st bit of CHANNEL_CONTROL changes direction (we want to transfer from memory).
        // The 9th bit of CHANNEL_CONTROL starts a transfer.
        let control = unsafe { ptr::read_volatile(DEVICE::CONTROL) } | (1 << 8);
        let control = match dir {
            TransferDirection::ToMem => control & !1,
            TransferDirection::FromMem => control | 1,
        };

        // The EE User's Manual (5.10 Restrictions) states not to initiate a DMA transfer with a
        // qword count of zero (possibly because it transfers zero qwords?). Either way, avoid this
        // situation, and because we don't set the STR bit, drop() will see a finished transaction
        // immediately.
        if qword_count != 0 {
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

        Transfer { data, dev }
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

        atomic::compiler_fence(atomic::Ordering::SeqCst);

        (self.dev, self.data)
    }
}

/// DMA tag IDs (dma_tags.h).
pub mod dmatag_id {
    /// CNT: transfer QWC qwords from ADDR, next tag follows the data.
    pub const CNT: u64 = 0x01;
    /// REF: transfer from ADDR/qwc, next tag immediately follows this tag.
    pub const REF: u64 = 0x03;
    /// END: transfer QWC qwords from ADDR, then end.
    pub const END: u64 = 0x07;
}

/// Build a DMAC tag qword: `DMATAG(QWC, PCE=0, ID, IRQ=0, ADDR, SPR=0)`.
pub const fn make_dmatag(qwc: u64, id: u64, addr: u64) -> u64 {
    (qwc & 0xffff) | ((id & 0x7) << 28) | ((addr & 0x7fff_ffff) << 32)
}

/// A chain-mode DMA image under construction in caller-owned memory.
///
/// Layout written per segment: `[tag][data qwords]`, with REF tags for
/// all but the last segment and an END tag for the last (patched at
/// `finish` time by the transfer call). The buffer must be the
/// `'static` allocation later handed to [`Transfer::chain_from_mem`].
pub struct ChainImage {
    buf: &'static mut Aligned<A16, [u64]>,
    len: usize,
    last_tag: usize,
    segments: usize,
}

impl ChainImage {
    /// Start building into `buf` (contents overwritten segment by segment).
    pub fn new(buf: &'static mut Aligned<A16, [u64]>) -> Self {
        Self {
            buf,
            len: 0,
            last_tag: 0,
            segments: 0,
        }
    }

    /// Append one segment (tag + data). `data` is copied into the image.
    pub fn push_segment(&mut self, data: &[u64]) {
        let base = self.buf.as_mut_ptr() as usize;
        assert!(self.len + 1 + data.len() <= self.buf.len(), "chain image overflow");
        self.last_tag = self.len;
        let data_addr = (base + (self.len + 1) * 16) as u64;
        // CNT (not REF): inline layout [tag][data][tag]... — the next tag
        // is located after this segment's data. REF would point the DMAC
        // at the data itself as the next tag.
        let tag = make_dmatag(data.len() as u64, dmatag_id::CNT, data_addr);
        unsafe {
            ptr::write(self.buf.as_mut_ptr().add(self.len), tag);
            ptr::copy_nonoverlapping(data.as_ptr(), self.buf.as_mut_ptr().add(self.len + 1), data.len());
        }
        self.len += 1 + data.len();
        self.segments += 1;
    }

    /// Number of segments pushed.
    pub fn segments(&self) -> usize {
        self.segments
    }

    fn finish(&mut self) {
        assert!(self.segments > 0, "chain image needs at least one segment");
        // Patch ID bits (28..31) to END, preserving QWC/ADDR.
        unsafe {
            let slot = self.buf.as_mut_ptr().add(self.last_tag);
            let tag = ptr::read(slot);
            ptr::write(slot, (tag & !(0x7u64 << 28)) | (dmatag_id::END << 28));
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
    /// The `Transfer` owns the channel token and the image buffer until
    /// `wait()` returns it.
    pub fn chain_from_mem(dev: DEVICE, mut image: ChainImage) -> Transfer<DEVICE, u64> {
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
        // DIR=1 (from mem), MODE=1 (chain, bits 2..3), TTE=0 (tags not
        // transferred, as packet2 GIF chains use), TIE=1, STR=1 (bit 8).
        let control = (control & !0x7) | 0x1 | (0x1 << 2) | (1 << 7) | (1 << 8);
        unsafe {
            ptr::write_volatile(DEVICE::CONTROL, control);
        }
        Transfer { data: buf, dev }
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
