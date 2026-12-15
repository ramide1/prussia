#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use aligned::{Aligned, A16};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet};

static mut CHAIN_BUF: Aligned<A16, [u64; 512]> = Aligned([0; 512]);

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[dma_chain] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[dma_chain] no DMA channels");
            prussia_kernel::exit(1);
        }
    };
    let mk_fb = |out: &mut prussia_debug::EEOut| -> Framebuffer {
        match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(address) => Framebuffer {
                address,
                width: 512,
                height: 512,
                psm: Psm::Ps32,
            },
            None => {
                let _ = writeln!(out, "[dma_chain] vram alloc failed");
                prussia_kernel::exit(2);
            }
        }
    };
    let fb_a = mk_fb(&mut out);
    let fb_b = mk_fb(&mut out);
    let mut display = Display::init(fb_a, VideoMode::for_console());
    let _ = writeln!(out, "[dma_chain] display init done");

    let mut back = fb_b;
    for frame in 0..120u32 {
        // Segment 1: drawing environment + full clear.
        let mut p1 = Packet::new();
        p1.setup_environment(&back);
        let r = (frame * 2 % 256) as u8;
        p1.fill_rect(0, 0, 512, 512, r, 0, 255 - r);
        p1.finish();
        let seg1_len = p1.len();
        let mut seg1 = [0u64; 64];
        seg1[..seg1_len].copy_from_slice(p1.as_slice());

        // Segment 2: the 20 squares.
        let mut p2 = Packet::new();
        for i in 0..20u32 {
            p2.fill_rect(i * 20, i * 10, 100, 100, (i * 10) as u8, 0, (255 - i * 10) as u8);
        }
        p2.finish();
        let seg2_len = p2.len();
        let mut seg2 = [0u64; 224];
        seg2[..seg2_len].copy_from_slice(p2.as_slice());

        let chain_buf = unsafe { &mut *core::ptr::addr_of_mut!(CHAIN_BUF) };
        let mut image = prussia_dma::ChainImage::new(chain_buf);
        image.push_segment(&seg1[..seg1_len]);
        image.push_segment(&seg2[..seg2_len]);
        sender.send_chain(image);

        display.wait_vsync();
        display.flip_to(back);
        back = if back.address == fb_a.address { fb_b } else { fb_a };
        if frame % 30 == 0 {
            let _ = writeln!(out, "[dma_chain] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[dma_chain] OK");
    prussia_kernel::exit(0);
}
