//! Smoke sample for the `draw2d` transliteration plus the
//! `draw_environment` setter set, `graph_set_smode1` and the
//! `graph_config` helpers (no direct upstream sample exists for
//! `draw2d.c`; upstream `ee/draw` samples exercise `draw`/`draw3d`
//! only). Finite: 120 frames of every 2D shape over a cleared
//! 512x512 framebuffer, then exit. Exercises, per frame: point,
//! line, triangle outline/filled, rect outline/filled/textured,
//! filled/textured strips, round rect filled/outline, arc
//! outline/filled, blending on/off toggling, and the full
//! environment setter chain in the setup packet.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, Psm, VideoMode, ALIGN_PAGE_WORDS};
use prussia_gs::draw2d::{self, DrawColor, DrawVertex, Line, Point, Rect, TexRect, Texel, Triangle};
use prussia_gs::packet::{Atest, Blend, ClutBuffer, Dtest, Lod, Mipmap, Prim, TexBuffer, TexInfo, TexWrap, ZBuffer, Ztest};
use prussia_gs::{Display, GifSender, Packet};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[draw2d] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[draw2d] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    let fb = Framebuffer {
        address: match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(a) => a,
            None => {
                let _ = writeln!(out, "[draw2d] vram alloc failed");
                prussia_kernel::exit(2);
            }
        },
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };
    let console_mode = VideoMode::for_console();
    let mut display = Display::init(fb, console_mode);

    // graph_config exercise: make/get (upstream strcpy bug makes
    // the string collapse to "<y>:"), then set+restore.
    let mut cfg = [0u8; 64];
    prussia_gs::graph_config::make_config(
        prussia_gs::graph_config::MODE_NTSC,
        prussia_gs::graph_config::MODE_INTERLACED,
        prussia_gs::graph_config::MODE_FIELD,
        10,
        20,
        prussia_gs::graph_config::GRAPH_ENABLE,
        &mut cfg,
    );
    let cfg_str = core::str::from_utf8(&cfg[..cfg.iter().position(|&b| b == 0).unwrap_or(cfg.len())])
        .unwrap_or("?");
    let _ = writeln!(out, "[draw2d] make_config=\"{}\"", cfg_str);
    let mut cfg2 = [0u8; 64];
    prussia_gs::graph_config::get_config(&display, &mut cfg2);
    let cfg2_str = core::str::from_utf8(&cfg2[..cfg2.iter().position(|&b| b == 0).unwrap_or(cfg2.len())])
        .unwrap_or("?");
    let _ = writeln!(out, "[draw2d] get_config=\"{}\"", cfg2_str);
    prussia_gs::graph_config::set_config(
        &mut display,
        b"GRAPH_MODE_NTSC:GRAPH_MODE_INTERLACED:GRAPH_MODE_FIELD:GRAPH_ENABLE:0:0:",
    );
    display.set_mode(true, console_mode, false, true);
    let _ = writeln!(out, "[draw2d] set_config ok, mode restored");

    // graph_set_smode1 exercise (upstream: USE AT OWN RISK,
    // transliterated; restores PMODE itself).
    display.set_smode1(2, 0);
    let _ = writeln!(out, "[draw2d] set_smode1 ok");

    // Drawing environment + full setter chain.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.set_framebuffer_ctx(1, &fb, 0);
    packet.set_zbuffer(1, &ZBuffer { address: 0, zsm: 0, mask: 1 });
    packet.alpha_blending(1, &Blend { color1: 0, color2: 1, alpha: 0, color3: 1, fixed_alpha: 0x80 });
    packet.alpha_correction(1, 0);
    packet.pixel_alpha_control(0);
    packet.fog_color(0, 0, 0);
    packet.set_dithering(0);
    packet.dither_matrix(&[4, 2, 5, 3, 0, 6, 1, 7, 5, 3, 4, 2, 1, 7, 0, 6]);
    packet.color_clamping(1);
    packet.scan_masking(0);
    packet.primitive_override_setting(1, &Prim::default());
    packet.primitive_override(1);
    packet.set_texture_sampling(0, 0, 0, 0, 0, 0, 0);
    let _lod = Lod::default();
    packet.set_mipmap1(1, &Mipmap::default());
    packet.set_mipmap2(1, &Mipmap::default());
    packet.texture_wrapping(1, &TexWrap { horizontal: 1, vertical: 1, minu: 0, maxu: 0, minv: 0, maxv: 0 });
    packet.texture_expand_alpha(0x80, 0, 0x80);
    packet.scissor_area(1, 0, 511, 0, 511);
    packet.pixel_test(
        1,
        &Atest { enable: 1, method: 7, compval: 0, keep: 2 },
        &Dtest::default(),
        &Ztest { enable: 1, method: 1 },
    );
    packet.clut_offset(4, 0, 0);
    let mut clut = ClutBuffer::default();
    packet.set_texturebuffer(
        1,
        &TexBuffer { address: fb.address, width: 512, psm: Psm::Ps32 as u64, info: TexInfo::default() },
        &mut clut,
    );
    packet.set_clutbuffer(1, Psm::Ps32 as u64, &mut clut);
    packet.finish();
    sender.send(&mut packet);
    display.wait_finish_flag();
    let _ = writeln!(out, "[draw2d] environment ok");

    let red = DrawColor::opaque(0xff, 0x40, 0x40);
    let green = DrawColor::opaque(0x40, 0xff, 0x40);
    let blue = DrawColor::opaque(0x40, 0x40, 0xff);
    let yellow = DrawColor::opaque(0xff, 0xff, 0x40);
    let white = DrawColor::opaque(0xff, 0xff, 0xff);
    let v = |x: f32, y: f32| DrawVertex { x, y, z: 0 };

    for frame in 0..120u32 {
        let dx = (frame % 60) as f32;
        // Three packets per frame: the 360-degree arcs alone
        // overflow the 1024-qword static packet buffer (which
        // would silently drop the FINISH tag and hang the wait).
        display.clear_finish_flag();
        let mut packet = Packet::new();
        packet.fill_rect(0, 0, 512, 512, 32, 32, 48);
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();

        display.clear_finish_flag();
        let mut packet = Packet::new();
        draw2d::enable_blending();
        draw2d::point(&mut packet, 0, &Point { v0: v(40.0 + dx, 40.0), color: white });
        draw2d::line(&mut packet, 0, &Line { v0: v(20.0, 470.0), v1: v(492.0, 20.0 + dx), color: yellow });
        draw2d::triangle_outline(
            &mut packet,
            0,
            &Triangle { v0: v(60.0, 60.0), v1: v(180.0, 60.0), v2: v(120.0, 180.0), color: red },
        );
        draw2d::triangle_filled(
            &mut packet,
            0,
            &Triangle { v0: v(220.0, 60.0), v1: v(340.0, 60.0), v2: v(280.0, 180.0), color: green },
        );
        draw2d::rect_outline(&mut packet, 0, &Rect { v0: v(380.0, 40.0), v1: v(480.0, 140.0), color: blue });
        draw2d::rect_filled(&mut packet, 0, &Rect { v0: v(40.0, 220.0), v1: v(200.0, 300.0), color: red });
        draw2d::rect_filled_strips(&mut packet, 0, &Rect { v0: v(220.0, 220.0), v1: v(352.0, 300.0), color: green });
        draw2d::rect_textured(
            &mut packet,
            0,
            &TexRect {
                v0: v(380.0, 220.0),
                t0: Texel { u: 0.0, v: 0.0 },
                v1: v(480.0, 300.0),
                t1: Texel { u: 32.0, v: 32.0 },
                color: white,
            },
        );
        draw2d::rect_textured_strips(
            &mut packet,
            0,
            &TexRect {
                v0: v(40.0, 340.0),
                t0: Texel { u: 0.0, v: 0.0 },
                v1: v(168.0, 420.0),
                t1: Texel { u: 128.0, v: 80.0 },
                color: yellow,
            },
        );
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();

        display.clear_finish_flag();
        let mut packet = Packet::new();
        draw2d::round_rect_filled(&mut packet, 0, &Rect { v0: v(200.0, 340.0), v1: v(360.0, 440.0), color: blue });
        draw2d::round_rect_outline(&mut packet, 0, &Rect { v0: v(390.0, 340.0), v1: v(490.0, 440.0), color: white });
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();

        display.clear_finish_flag();
        let mut packet = Packet::new();
        draw2d::arc_outline(&mut packet, 0, &Point { v0: v(280.0, 150.0), color: yellow }, 40.0, 0.0, 359.0);
        draw2d::arc_filled(&mut packet, 0, &Point { v0: v(120.0, 150.0), color: blue }, 30.0, 45.0, 315.0);
        draw2d::disable_blending();
        draw2d::line(&mut packet, 0, &Line { v0: v(0.0, 256.0), v1: v(512.0, 256.0), color: white });

        // Literal draw_prim_start/prim_end + draw_convert_rgbaq:
        // one Gouraud triangle filled with raw reglist qwords.
        let prim = Prim { typ: 3, shading: 1, antialiasing: 1, ..Default::default() };
        let start = packet.prim_start(0, &prim, prussia_gs::packet::convert_rgbaq(1.0, 0.25, 0.0, 1.0, 1.0));
        for (gx, gy, gr, gg, gb) in [
            (-0.6f32, -0.6f32, 1.0f32, 0.25f32, 0.0f32),
            (0.6, -0.6, 0.25, 1.0, 0.0),
            (0.0, 0.6, 0.0, 0.25, 1.0),
        ] {
            packet.push_raw(prussia_gs::packet::convert_rgbaq(gr, gg, gb, 1.0, 1.0));
            packet.push_raw(prussia_gs::packet::convert_xyz(gx, gy, 0.0, 256.0, 256.0, 32));
        }
        packet.prim_end(start, 2, prussia_gs::packet::DRAW_RGBAQ_REGLIST);

        // make_dmatag_full (packet2_chain_set_dma_tag layout).
        let tag = prussia_dma::make_dmatag_full(16, 0, 7, 1, 0x1000, 0);
        if frame == 0 {
            let _ = writeln!(out, "[draw2d] dmatag_end=0x{:x}", tag[0]);
        }
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();
        display.wait_vsync();
        if frame == 0 {
            let _ = writeln!(out, "[draw2d] frame0 ok");
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[draw2d] OK");
    prussia_kernel::exit(0);
}
