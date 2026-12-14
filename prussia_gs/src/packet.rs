//! GIF packet builder (packed mode) and the GIF DMA sender.
//! Tag/register encodings ported from ps2sdk `gif_tags.h`/`gs_gp.h` and
//! the drawing-environment sequence from `ee/draw/src/draw.c`.

use crate::display::{Framebuffer, Psm};
use aligned::{Aligned, A16};
use core::ptr;
use prussia_dma::{Gif, Transfer};

/// GIF register ids.
pub mod gifreg {
    /// PRIM
    pub const PRIM: u64 = 0x00;
    /// RGBAQ
    pub const RGBAQ: u64 = 0x01;
    /// XYZ2
    pub const XYZ2: u64 = 0x05;
    /// AD (A+D register)
    pub const AD: u64 = 0x0E;
}

/// GS giftag register ids used by the drawing environment.
pub mod gsreg {
    /// CLAMP_1
    pub const CLAMP: u64 = 0x08;
    /// XYOFFSET_1
    pub const XYOFFSET: u64 = 0x18;
    /// PRMODECONT
    pub const PRMODECONT: u64 = 0x1A;
    /// PRMODE
    pub const PRMODE: u64 = 0x1B;
    /// TEXA
    pub const TEXA: u64 = 0x3B;
    /// FOGCOL
    pub const FOGCOL: u64 = 0x3D;
    /// SCISSOR_1
    pub const SCISSOR: u64 = 0x40;
    /// ALPHA_1
    pub const ALPHA: u64 = 0x42;
    /// DIMX
    pub const DIMX: u64 = 0x44;
    /// DTHE
    pub const DTHE: u64 = 0x45;
    /// COLCLAMP
    pub const COLCLAMP: u64 = 0x46;
    /// TEST_1
    pub const TEST: u64 = 0x47;
    /// PABE
    pub const PABE: u64 = 0x49;
    /// FBA_1
    pub const FBA: u64 = 0x4A;
    /// FRAME_1
    pub const FRAME: u64 = 0x4C;
    /// ZBUF_1
    pub const ZBUF: u64 = 0x4E;
    /// FINISH
    pub const FINISH: u64 = 0x61;
}

/// `GIF_SET_TAG(nloop, eop, pre, prim, flg, nreg)`; flg 0 = packed.
pub const fn gif_set_tag(nloop: u64, eop: u64, pre: u64, prim: u64, flg: u64, nreg: u64) -> u64 {
    (nloop & 0x7fff) | ((eop & 1) << 15) | ((pre & 1) << 46) | ((prim & 0x7ff) << 47) | ((flg & 3) << 58) | ((nreg & 0xf) << 60)
}

/// `GIF_SET_PRIM(...)`.
pub const fn gif_set_prim(prim: u64, iip: u64, tme: u64, fge: u64, abe: u64, aa1: u64, fst: u64, ctxt: u64, fix: u64) -> u64 {
    (prim & 7)
        | ((iip & 1) << 3)
        | ((tme & 1) << 4)
        | ((fge & 1) << 5)
        | ((abe & 1) << 6)
        | ((aa1 & 1) << 7)
        | ((fst & 1) << 8)
        | ((ctxt & 1) << 9)
        | ((fix & 1) << 10)
}

/// `GIF_SET_RGBAQ(r, g, b, a, q)`.
pub const fn gif_set_rgbaq(r: u64, g: u64, b: u64, a: u64, q: u64) -> u64 {
    (r & 0xff) | ((g & 0xff) << 8) | ((b & 0xff) << 16) | ((a & 0xff) << 24) | ((q & 0xffff_ffff) << 32)
}

/// `GIF_SET_XYZ(x, y, z)` (12.4 fixed point fields).
pub const fn gif_set_xyz(x: u64, y: u64, z: u64) -> u64 {
    (x & 0xffff) | ((y & 0xffff) << 16) | ((z & 0xffff_ffff) << 32)
}

const fn gs_set_frame(fba: u64, fbw: u64, psm: u64, fmsk: u64) -> u64 {
    (fba & 0x1ff) | ((fbw & 0x3f) << 16) | ((psm & 0x3f) << 24) | ((fmsk & 0xffff_ffff) << 32)
}

const fn gs_set_zbuf(zba: u64, zsm: u64, zmsk: u64) -> u64 {
    (zba & 0x1ff) | ((zsm & 0xf) << 24) | ((zmsk & 1) << 32)
}

const fn gs_set_test(aten: u64, atmeth: u64, atref: u64, atfail: u64, daten: u64, datmd: u64, zten: u64, ztmeth: u64) -> u64 {
    (aten & 1)
        | ((atmeth & 7) << 1)
        | ((atref & 0xff) << 4)
        | ((atfail & 3) << 12)
        | ((daten & 1) << 14)
        | ((datmd & 1) << 15)
        | ((zten & 1) << 16)
        | ((ztmeth & 3) << 17)
}

const fn gs_set_alpha(a: u64, b: u64, c: u64, d: u64, alpha: u64) -> u64 {
    (a & 3) | ((b & 3) << 2) | ((c & 3) << 4) | ((d & 3) << 6) | ((alpha & 0xff) << 32)
}

const fn gs_set_scissor(x0: u64, x1: u64, y0: u64, y1: u64) -> u64 {
    (x0 & 0x7ff) | ((x1 & 0x7ff) << 16) | ((y0 & 0x7ff) << 32) | ((y1 & 0x7ff) << 48)
}

const fn gs_set_xyoffset(x: u64, y: u64) -> u64 {
    (x & 0xffff) | ((y & 0xffff) << 32)
}

const fn gs_set_dimx(
    d00: u64, d01: u64, d02: u64, d03: u64,
    d10: u64, d11: u64, d12: u64, d13: u64,
    d20: u64, d21: u64, d22: u64, d23: u64,
    d30: u64, d31: u64, d32: u64, d33: u64,
) -> u64 {
    (d00 & 3)
        | ((d01 & 3) << 4)
        | ((d02 & 3) << 8)
        | ((d03 & 3) << 12)
        | ((d10 & 3) << 16)
        | ((d11 & 3) << 20)
        | ((d12 & 3) << 24)
        | ((d13 & 3) << 28)
        | ((d20 & 3) << 32)
        | ((d21 & 3) << 36)
        | ((d22 & 3) << 40)
        | ((d23 & 3) << 44)
        | ((d30 & 3) << 48)
        | ((d31 & 3) << 52)
        | ((d32 & 3) << 56)
        | ((d33 & 3) << 60)
}

const fn gs_set_texa(a0: u64, am: u64, a1: u64) -> u64 {
    (a0 & 0xff) | ((am & 1) << 15) | ((a1 & 0xff) << 32)
}

const fn gs_set_clamp(wms: u64, wmt: u64, minu: u64, maxu: u64, minv: u64, maxv: u64) -> u64 {
    (wms & 3) | ((wmt & 3) << 2) | ((minu & 0x3ff) << 4) | ((maxu & 0x3ff) << 14) | ((minv & 0x3ff) << 24) | ((maxv & 0x3ff) << 34)
}

/// Capacity of the static packet buffer in qwords.
pub const PACKET_QWORDS: usize = 256;

static mut PACKET_DATA: Aligned<A16, [u64; PACKET_QWORDS]> = Aligned([0; PACKET_QWORDS]);

/// A GIF packet under construction. Storage is a single static buffer
/// (like ps2sdk's `packet_init` singleton usage): do not keep two live
/// packets; build, send (waits for DMA), reuse.
pub struct Packet {
    len: usize,
}

impl Packet {
    /// Start a fresh packet (resets the shared buffer length).
    pub fn new() -> Self {
        Self { len: 0 }
    }

    /// Number of qwords currently in the packet.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the packet is empty.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn push(&mut self, data: u64, reg: u64) {
        let base = unsafe { core::ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        debug_assert!(self.len + 1 < PACKET_QWORDS);
        unsafe {
            core::ptr::write_volatile(base.add(self.len), data);
            core::ptr::write_volatile(base.add(self.len + 1), reg);
        }
        self.len += 2;
    }

    /// Packed-mode GIF tag header followed by `n` register writes
    /// (the writes themselves are pushed separately).
    pub fn tag_packed(&mut self, nloop: u64) {
        self.push(gif_set_tag(nloop, 0, 0, 0, 0, 1), gifreg::AD);
    }

    /// Finish tag + FINISH register (`draw_finish`).
    pub fn finish(&mut self) {
        self.push(gif_set_tag(1, 1, 0, 0, 0, 1), gifreg::AD);
        self.push(1, gsreg::FINISH);
    }

    /// Drawing-environment setup for `fb` with Z-buffer disabled
    /// (`draw_setup_environment` with z->enable = 0).
    pub fn setup_environment(&mut self, fb: &Framebuffer) {
        self.tag_packed(15);
        self.push(
            gs_set_frame((fb.address >> 11) as u64, (fb.width >> 6) as u64, fb.psm as u64, 0),
            gsreg::FRAME,
        );
        self.push(gs_set_zbuf(0, 0, 1), gsreg::ZBUF);
        self.push(0, gsreg::PRMODECONT);
        self.push(gs_set_xyoffset(2048 << 4, 2048 << 4), gsreg::XYOFFSET);
        self.push(
            gs_set_scissor(0, fb.width as u64 - 1, 0, fb.height as u64 - 1),
            gsreg::SCISSOR,
        );
        // atest NOTEQUAL(7) keep-FB(2), dtest off, ztest on ALLPASS(1) w/ mask.
        self.push(gs_set_test(1, 7, 0, 2, 0, 0, 1, 1), gsreg::TEST);
        self.push(0, gsreg::FOGCOL);
        self.push(0, gsreg::PABE);
        // blend: color1=SRC(0) color2=DEST(1) alpha=SRC(0) color3=DEST(1) fixed 0x80
        self.push(gs_set_alpha(0, 1, 0, 1, 0x80), gsreg::ALPHA);
        self.push(0, gsreg::DTHE);
        self.push(gs_set_dimx(4, 2, 5, 3, 0, 6, 1, 7, 5, 3, 4, 2, 1, 7, 0, 6), gsreg::DIMX);
        self.push(1, gsreg::COLCLAMP);
        let fba = match fb.psm {
            Psm::Ps16 | Psm::Ps16S => 1,
            _ => 0,
        };
        self.push(fba, gsreg::FBA);
        self.push(gs_set_clamp(1, 1, 0, 0, 0, 0), gsreg::CLAMP);
        self.push(gs_set_texa(0x80, 0, 0x80), gsreg::TEXA);
    }

    /// Fill a rectangle with a sprite primitive (sample-style coords:
    /// pixel coords pre-offset by the 2048px GS origin).
    pub fn fill_rect(&mut self, x: u32, y: u32, w: u32, h: u32, r: u8, g: u8, b: u8) {
        self.push(gif_set_tag(4, 1, 0, 0, 0, 1), gifreg::AD);
        self.push(gif_set_prim(6, 0, 0, 0, 0, 0, 0, 0, 0), gifreg::PRIM);
        self.push(gif_set_rgbaq(r as u64, g as u64, b as u64, 0x80, 0x3f80_0000), gifreg::RGBAQ);
        let ox: u64 = 2048 << 4;
        let oy: u64 = 2048 << 4;
        self.push(gif_set_xyz((x as u64) << 4 | ox, (y as u64) << 4 | oy, 0), gifreg::XYZ2);
        self.push(
            gif_set_xyz(((x + w) as u64) << 4 | ox, ((y + h) as u64) << 4 | oy, 0),
            gifreg::XYZ2,
        );
    }

    /// The built qwords (for copying into chain images).
    pub fn as_slice(&self) -> &[u64] {
        let base = unsafe { ptr::addr_of!(PACKET_DATA) as *const u64 };
        unsafe { core::slice::from_raw_parts(base, self.len) }
    }

    fn as_aligned(&self) -> &'static mut Aligned<A16, [u64]> {
        let base = unsafe { ptr::addr_of_mut!(PACKET_DATA) as *mut u64 };
        let slice = core::ptr::slice_from_raw_parts_mut(base, self.len);
        // SAFETY: PACKET_DATA is 16-aligned; slice lies within it; the
        // caller (GifSender::send) waits for DMA completion before reuse.
        unsafe { &mut *(slice as *mut Aligned<A16, [u64]>) }
    }
}

/// Owner of the GIF DMA channel; sends packets and waits for completion.
pub struct GifSender {
    gif: Option<Gif>,
}

impl GifSender {
    /// Take the DMA channels (once) and keep the GIF channel.
    pub fn new() -> Option<Self> {
        let channels = prussia_dma::Channels::take()?;
        let (_, _, gif, _, _, _, _, _, _, _) = channels.split();
        Some(Self { gif: Some(gif) })
    }

    /// Send a packet over GIF DMA and wait until the transfer completes
    /// (the packet buffer must not be touched before this returns, and
    /// the momentum of `Transfer` ownership enforces it).
    pub fn send(&mut self, packet: &mut Packet) {
        let gif = self.gif.take().expect("GIF channel present");
        let tx = Transfer::from_mem(gif, packet.as_aligned());
        let (gif, _) = tx.wait();
        self.gif = Some(gif);
    }

    /// Send a chain-mode DMA image (`prussia_dma::ChainImage`) and wait.
    pub fn send_chain(&mut self, image: prussia_dma::ChainImage) {
        let gif = self.gif.take().expect("GIF channel present");
        let tx = Transfer::<Gif, u64>::chain_from_mem(gif, image);
        let (gif, _) = tx.wait();
        self.gif = Some(gif);
    }
}
