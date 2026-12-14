//! VU1 microprogram/data transport over VIF1 (ps2sdk
//! `packet2` VIF builders + `libgs` VU upload, AFL 2.0).
//!
//! A [`VuPacket`] builds a DMAC **chain** image exactly as
//! packet2 does for VIF1 (TTE=1): each REF tag's upper half
//! carries the two 32-bit VIF codes that precede its payload in
//! the device stream (`STCYCL`+`UNPACK` before UNPACK data,
//! `NOP`+`MPG` before microprogram words), and CNT tags carry
//! code pairs the same way. Send it with
//! [`GifSender::send_vif1_chain`](crate::GifSender::send_vif1_chain),
//! which waits for completion; payload buffers must stay alive
//! until it returns.
//!
//! Lone VIF codes issued outside `unpack_data`/`micro_program`
//! accumulate and are emitted as one CNT segment before the next
//! REF segment (or at [`VuPacket::into_chain`]).
//!
//! The SDK transports microcode and data; algorithms live in
//! user VU assembly (e.g. ps2sdk's `draw_3D.vsm`).

use aligned::{Aligned, A16};
use prussia_dma::ChainImage;

/// `VIF_CMD_NOP`.
pub const CMD_NOP: u32 = 0x00;
/// `VIF_CMD_STCYCL`.
pub const CMD_STCYCL: u32 = 0x01;
/// `VIF_CMD_OFFSET`.
pub const CMD_OFFSET: u32 = 0x02;
/// `VIF_CMD_BASE`.
pub const CMD_BASE: u32 = 0x03;
/// `VIF_CMD_ITOP`.
pub const CMD_ITOP: u32 = 0x04;
/// `VIF_CMD_MSKPATH3`.
pub const CMD_MSKPATH3: u32 = 0x06;
/// `VIF_CMD_FLUSH` (wait VU + Path1/2 GIF).
pub const CMD_FLUSH: u32 = 0x11;
/// `VIF_CMD_FLUSHA` (wait VU + all GIF paths).
pub const CMD_FLUSHA: u32 = 0x13;
/// `VIF_CMD_MSCAL` (start microprogram at addr).
pub const CMD_MSCAL: u32 = 0x14;
/// `VIF_CMD_MSCALF` (start microprogram, VIF1).
pub const CMD_MSCALF: u32 = 0x15;
/// `VIF_CMD_MSCNT` (continue microprogram).
pub const CMD_MSCNT: u32 = 0x17;
/// `VIF_CMD_MPG` (load microprogram from FIFO).
pub const CMD_MPG: u32 = 0x4a;

/// UNPACK format V4_32 (VN=3, VL=0, mask off) code bits: `0x6C`.
pub const UNPACK_V4_32: u32 = 0x60 | (3 << 2);

const CODE_BUF_WORDS: usize = 32;

/// One 32-bit VIF code word: `immediate | num<<16 | cmd<<24`.
const fn vif_code(imdt: u32, num: u32, cmd: u32) -> u32 {
    (imdt & 0xffff) | ((num & 0xff) << 16) | ((cmd & 0xff) << 24)
}

/// Pack two consecutive VIF codes into the 64-bit word the DMAC
/// transfers from a tag's upper half.
const fn code_pair(first: u32, second: u32) -> u64 {
    (first as u64) | ((second as u64) << 32)
}

/// `STCYCL` with WL=CL=1.
const fn stcycl_code() -> u32 {
    vif_code(0x0101, 0, CMD_STCYCL)
}

/// A VIF1 chain packet under construction (tags in a
/// caller-owned aligned buffer; payloads referenced in place).
pub struct VuPacket {
    chain: ChainImage,
    codes: [u32; CODE_BUF_WORDS],
    codes_len: usize,
}

impl VuPacket {
    /// Start a fresh packet in `buf` (tags + CNT code area;
    /// payloads are referenced, not copied).
    pub fn new(buf: &'static mut Aligned<A16, [u64]>) -> Self {
        Self {
            chain: ChainImage::new_tte(buf),
            codes: [0; CODE_BUF_WORDS],
            codes_len: 0,
        }
    }

    fn push_code_word(&mut self, code: u32) {
        if self.codes_len >= CODE_BUF_WORDS {
            self.flush_codes();
        }
        self.codes[self.codes_len] = code;
        self.codes_len += 1;
    }

    fn push_code(&mut self, imdt: u32, num: u32, cmd: u32) {
        self.push_code_word(vif_code(imdt, num, cmd));
    }

    /// Emit pending lone codes as one CNT segment (code pairs
    /// packed into 64-bit words; padded with a NOP pair to the
    /// odd word count TTE CNT data requires).
    fn flush_codes(&mut self) {
        if self.codes_len == 0 {
            return;
        }
        let mut packed = [0u64; CODE_BUF_WORDS / 2];
        let mut n = 0usize;
        let mut i = 0usize;
        while i < self.codes_len {
            let lo = self.codes[i];
            let hi = if i + 1 < self.codes_len {
                self.codes[i + 1]
            } else {
                0 // trailing NOP
            };
            packed[n] = code_pair(lo, hi);
            n += 1;
            i += 2;
        }
        if n % 2 == 0 {
            packed[n] = code_pair(0, 0);
            n += 1;
        }
        self.chain.push_segment(&packed[..n]);
        self.codes_len = 0;
    }

    /// `NOP`.
    pub fn nop(&mut self) {
        self.push_code(0, 0, CMD_NOP);
    }

    /// `STCYCL` with WL=CL=1.
    pub fn stcycl(&mut self) {
        self.push_code_word(stcycl_code());
    }

    /// `BASE` (double-buffer base address in qwords).
    pub fn base(&mut self, addr: u32) {
        self.push_code(addr & 0x3ff, 0, CMD_BASE);
    }

    /// `OFFSET` (double-buffer second-buffer offset in qwords).
    pub fn offset(&mut self, addr: u32) {
        self.push_code(addr & 0x3ff, 0, CMD_OFFSET);
    }

    /// `ITOP` (initial TOP value in qwords).
    pub fn itop(&mut self, addr: u32) {
        self.push_code(addr & 0x3ff, 0, CMD_ITOP);
    }

    /// `MSKPATH3` (mask/unmask GIF PATH3 transfers).
    pub fn mskpath3(&mut self, mask: bool) {
        self.push_code((mask as u32) << 15, 0, CMD_MSKPATH3);
    }

    /// `FLUSH` (wait for microprogram + Path1/2 GIF completion).
    pub fn flush(&mut self) {
        self.push_code(0, 0, CMD_FLUSH);
    }

    /// `FLUSHA` (wait for microprogram + all GIF paths).
    pub fn flusha(&mut self) {
        self.push_code(0, 0, CMD_FLUSHA);
    }

    /// `MSCAL` (start microprogram at instruction `addr`).
    pub fn mscal(&mut self, addr: u32) {
        self.push_code(addr & 0xffff, 0, CMD_MSCAL);
    }

    /// `MSCALF` (start microprogram at `addr`, path3-aware).
    pub fn mscalf(&mut self, addr: u32) {
        self.push_code(addr & 0xffff, 0, CMD_MSCALF);
    }

    /// `MSCNT` (continue microprogram from --cont marker).
    pub fn mscnt(&mut self) {
        self.push_code(0, 0, CMD_MSCNT);
    }

    /// `MPG` code: load `count` instructions (1..=256) from the
    /// FIFO into IMEM at instruction address `dest`. Like the
    /// other lone codes it goes out in the next CNT segment;
    /// prefer [`VuPacket::micro_program`], which pairs `MPG`
    /// with its REF payload in the tag.
    pub fn mpg(&mut self, count: u32, dest: u32) {
        debug_assert!((1..=256).contains(&count));
        self.push_code(dest & 0xffff, count & 0xff, CMD_MPG);
    }

    /// Upload a microprogram (`code` = one 64-bit word per VU
    /// instruction, even count) at IMEM instruction address
    /// `dest`, in <=256-instruction chunks (packet2 order per
    /// chunk: REF payload with `NOP`+`MPG` in the tag; `MPG`
    /// num counts instructions).
    pub fn micro_program(&mut self, code: &[u64], mut dest: u32) {
        debug_assert_eq!(code.len() % 2, 0);
        let total_instrs = code.len() as u32;
        let mut done = 0u32;
        while done < total_instrs {
            let chunk = core::cmp::min(total_instrs - done, 256);
            self.flush_codes();
            let hi = code_pair(
                vif_code(0, 0, CMD_NOP),
                vif_code(dest & 0xffff, chunk & 0xff, CMD_MPG),
            );
            let start = done as usize;
            self.chain
                .push_ref_segment_hi(&code[start..start + chunk as usize], hi);
            done += chunk;
            dest += chunk;
        }
    }

    /// `UNPACK` V4_32 (packet2 order: REF payload with
    /// `STCYCL`+UNPACK in the tag). `addr` is the VU-memory
    /// address in quadwords; with `use_top`, unpacks at
    /// TOP + addr. `data` is in 64-bit words and chunked to
    /// 256 quadwords per UNPACK (num field counts 128-bit
    /// words, 256 encodes as 0).
    pub fn unpack_data(&mut self, addr: u32, use_top: bool, data: &[u64]) {
        debug_assert_eq!(data.len() % 2, 0);
        let mut offset = addr;
        for chunk in data.chunks(512) {
            self.flush_codes();
            let imdt = unpack_imdt(offset, use_top);
            let num = (chunk.len() / 2) as u32;
            let hi = code_pair(stcycl_code(), vif_code(imdt, num & 0xff, UNPACK_V4_32));
            self.chain.push_ref_segment_hi(chunk, hi);
            offset += num;
        }
    }

    /// Standard VU start sequence: `FLUSH` + `MSCAL addr`
    /// (packet2_utils_vu_add_start_program).
    pub fn start_program(&mut self, addr: u32) {
        self.flush();
        self.mscal(addr);
    }

    /// Finish the packet (pending codes as a CNT segment, then
    /// an END segment, as packet2_utils_vu_add_end_tag) and
    /// return the chain image for
    /// [`GifSender::send_vif1_chain`](crate::GifSender::send_vif1_chain).
    /// The packet buffer must not be reused until that send
    /// completes (send waits).
    pub fn into_chain(mut self) -> ChainImage {
        self.flush_codes();
        self.chain.push_end_segment(&[0]);
        self.chain
    }

    /// Number of chain segments built so far (plus pending codes).
    pub fn segments(&self) -> usize {
        self.chain.segments() + (self.codes_len > 0) as usize
    }
}

/// `UNPACK_IMDT(addr, usn=1, flg=use_top)` (raw code construction).
pub const fn unpack_imdt(addr: u32, use_top: bool) -> u32 {
    (addr & 0x3ff) | (1 << 14) | ((use_top as u32) << 15)
}
