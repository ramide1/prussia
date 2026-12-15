//! MPEG sample: decodes the embedded 160x120 MPEG-2 stream
//! (`assets/test.m2v`, elementary stream generated with ffmpeg `testsrc2`) on the
//! IPU, assembles macroblock tiles into a row-major texture,
//! uploads it to VRAM and draws it fullscreen. Then verifies an
//! invalid stream returns a typed end-of-stream instead of
//! hanging.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate alloc;
extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::{Display, GifSender, Packet, Vertex};
use prussia_mpeg::{DecodeStatus, Mpeg};

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

const TEX_W: usize = 256;
const TEX_H: usize = 128;
const VID_W: usize = 160;
const VID_H: usize = 120;

// Height rounded up to macroblocks (120 -> 128), as _init_seq does.
static mut TILES: [u8; VID_W * 128 * 4] = [0; VID_W * 128 * 4];
static mut CANVAS: [u32; TEX_W * TEX_H] = [0; TEX_W * TEX_H];

fn assemble_canvas(tiles: &[u8]) {
    let canvas = unsafe { &mut *core::ptr::addr_of_mut!(CANVAS) };
    for my in 0..(VID_H / 16) {
        for mx in 0..(VID_W / 16) {
            let tile = (my * (VID_W / 16) + mx) * 1024;
            for y in 0..16 {
                for x in 0..16 {
                    let src = tile + (y * 16 + x) * 4;
                    let px = u32::from_le_bytes([
                        tiles[src],
                        tiles[src + 1],
                        tiles[src + 2],
                        tiles[src + 3],
                    ]);
                    canvas[(my * 16 + y) * TEX_W + (mx * 16 + x)] = px;
                }
            }
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[mpeg] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[mpeg] no DMA channels");
            prussia_kernel::exit(2);
        }
    };
    let tex_addr = match vram_allocate(TEX_W as u32, TEX_H as u32, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[mpeg] tex vram alloc failed");
            prussia_kernel::exit(2);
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
            let _ = writeln!(out, "[mpeg] fb vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let display = Display::init(fb, VideoMode::for_console());
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);

    let stream = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/test.m2v"));
    let mut mpeg = Mpeg::new();
    if let Err(e) = mpeg.init() {
        let _ = writeln!(out, "[mpeg] init failed: {:?}", e);
        prussia_kernel::exit(3);
    }
    mpeg.set_stream(stream);

    let tiles = unsafe { &mut *core::ptr::addr_of_mut!(TILES) };
    let mut frames = 0u32;
    let mut ok = true;
    for _ in 0..60 {
        match mpeg.decode(tiles) {
            Ok(DecodeStatus::Frame { width, height }) => {
                if frames == 0 {
                    let info = mpeg.info();
                    let _ = writeln!(
                        out,
                        "[mpeg] seq {}x{} profile={} level={} ms/frame={}",
                        info.width, info.height, info.profile, info.level, info.ms_per_frame
                    );
                    ok &= width == VID_W as u32 && height == 128;
                }
                assemble_canvas(tiles);
                let canvas = unsafe { &*core::ptr::addr_of!(CANVAS) };
                sender.send_texture_psm32(canvas, TEX_W as u32, TEX_H as u32, tex_addr, TEX_W as u32);

                packet = Packet::new();
                packet.fill_rect(0, 0, 512, 512, 0, 0, 0);
                packet.set_texture_psm32(tex_addr, TEX_W as u32, TEX_H as u32);
                let u = VID_W as f32 / TEX_W as f32;
                let v = VID_H as f32 / TEX_H as f32;
                let q0 = Vertex::textured([255, 255, 255, 128], 40.0, 40.0, 0.0, 0.0);
                let q1 = Vertex::textured([255, 255, 255, 128], 472.0, 40.0, u, 0.0);
                let q2 = Vertex::textured([255, 255, 255, 128], 40.0, 472.0, 0.0, v);
                let q3 = Vertex::textured([255, 255, 255, 128], 472.0, 472.0, u, v);
                packet.prim_triangle_strip(&[q0, q1, q2, q3], true);
                packet.finish();
                sender.send(&mut packet);
                display.wait_vsync();
                frames += 1;
                if frames % 6 == 0 {
                    let _ = writeln!(out, "[mpeg] frame {}", frames);
                }
            }
            Ok(DecodeStatus::EndOfStream) => {
                let _ = writeln!(out, "[mpeg] end of stream after {} frames", frames);
                break;
            }
            Err(e) => {
                let _ = writeln!(out, "[mpeg] decode failed at frame {}: {:?}", frames, e);
                ok = false;
                break;
            }
        }
    }
    let _ = writeln!(out, "[mpeg] decoded {} frames ok={}", frames, ok);
    mpeg.destroy();
    ok &= frames >= 12;

    let _ = writeln!(out, "[mpeg] garbage test start");
    // Invalid stream: must terminate (typed end/error), not hang.
    static GARBAGE: [u8; 4096] = [0x55; 4096];
    let mut bad = Mpeg::new();
    if bad.init().is_ok() {
        bad.set_stream(&GARBAGE);
        match bad.decode(tiles) {
            Ok(DecodeStatus::EndOfStream) => {
                let _ = writeln!(out, "[mpeg] garbage stream -> EndOfStream (no hang)");
            }
            Ok(DecodeStatus::Frame { .. }) => {
                let _ = writeln!(out, "[mpeg] garbage stream produced a frame (fail)");
                ok = false;
            }
            Err(e) => {
                let _ = writeln!(out, "[mpeg] garbage stream -> {:?}", e);
            }
        }
        bad.destroy();
    }

    if ok {
        let _ = writeln!(out, "[mpeg] OK");
        prussia_kernel::exit(0);
    } else {
        let _ = writeln!(out, "[mpeg] FAIL");
        prussia_kernel::exit(1);
    }
}
