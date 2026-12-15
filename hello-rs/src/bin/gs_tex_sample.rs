//! Textured-triangle sample: uploads a 64x64 PSM32 checker texture
//! to VRAM and draws textured triangles/quads with Gouraud colors.
//! Single framebuffer (texture allocated first so its address stays
//! in the 14-bit/64-byte TEX0/BITBLTBUF range).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet, Vertex};

const TEX_W: u32 = 64;
const TEX_H: u32 = 64;

static mut TEXTURE: [u32; (TEX_W * TEX_H) as usize] = [0; (TEX_W * TEX_H) as usize];

fn make_texture() {
    let tex = unsafe { &mut *core::ptr::addr_of_mut!(TEXTURE) };
    for y in 0..TEX_H {
        for x in 0..TEX_W {
            let checker = ((x / 8) + (y / 8)) % 2 == 0;
            tex[(y * TEX_W + x) as usize] = if checker {
                0x80ff_0000 // ABGR: red-ish in GS PSM32 byte order
            } else {
                0x8000_ffff // yellow-ish
            };
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[gs_tex] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[gs_tex] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    // Texture first (low VRAM), then the framebuffer.
    let tex_addr = match vram_allocate(TEX_W, TEX_H, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[gs_tex] texture vram alloc failed");
            prussia_kernel::exit(3);
        }
    };
    let fb = match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 512,
            height: 512,
            psm: Psm::Ps32,
        },
        None => {
            let _ = writeln!(out, "[gs_tex] vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(out, "[gs_tex] tex=0x{:x} fb=0x{:x}", tex_addr, fb.address);

    let display = Display::init(fb, VideoMode::for_console());
    let _ = writeln!(out, "[gs_tex] display init done");

    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);

    make_texture();
    let tex = unsafe { &*core::ptr::addr_of!(TEXTURE) };
    sender.send_texture_psm32(tex, TEX_W, TEX_H, tex_addr, TEX_W);
    let _ = writeln!(out, "[gs_tex] texture uploaded");

    for frame in 0..600u32 {
        packet = Packet::new();
        packet.fill_rect(0, 0, 512, 512, 0, 0, 64);
        packet.set_texture_psm32(tex_addr, TEX_W, TEX_H);

        let wob = ((frame % 60) as f32) * 1.0;
        let t1 = [
            Vertex::textured([255, 255, 255, 128], 90.0 + wob, 90.0, 0.0, 0.0),
            Vertex::textured([255, 255, 255, 128], 330.0 + wob, 90.0, 1.0, 0.0),
            Vertex::textured([255, 255, 255, 128], 210.0 + wob, 330.0, 0.5, 1.0),
        ];
        packet.prim_triangle(t1, true);

        // Textured quad via triangle strip, lower right.
        let q0 = Vertex::textured([255, 255, 255, 128], 340.0, 340.0, 0.0, 0.0);
        let q1 = Vertex::textured([255, 255, 0, 128], 470.0, 340.0, 64.0, 0.0);
        let q2 = Vertex::textured([0, 255, 255, 128], 340.0, 470.0, 0.0, 64.0);
        let q3 = Vertex::textured([255, 0, 255, 128], 470.0, 470.0, 64.0, 64.0);
        packet.prim_triangle_strip(&[q0, q1, q2, q3], true);
        packet.finish();
        sender.send(&mut packet);

        display.wait_vsync();

        if frame % 30 == 0 {
            let _ = writeln!(out, "[gs_tex] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[gs_tex] OK");
    prussia_kernel::exit(0);
}
