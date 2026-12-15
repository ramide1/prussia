//! Port of ps2sdk `ee/draw/samples/cube` (`cube.c` +
//! `mesh_data.c`): rotating RGB cube, 640x512 PSM32 +
//! PSM32 Z-buffer (GREATER_EQUAL), Gouraud triangles via
//! the DRAW_RGBAQ_REGLIST format, `matrix` pipeline from
//! `prussia_math3d`, conversions from `prussia_gs`
//! (`convert_xyz`/`convert_rgbq` = `draw_convert_*`).
//!
//! Deviations: finite (180 frames) instead of the infinite
//! upstream loop, then GS shutdown + exit (verifiable end
//! state; opening frames are constructed identically). The
//! per-frame black clear uses the proven `fill_rect` sprite
//! convention under XYOFFSET=2048 (restored to the cube
//! 1728/1792 offset right after) instead of `draw_clear`'s
//! strip form. Aspect ratio: `graph_aspect_ratio()` for a
//! 4:3 screen = 1.33 * (512/640). Double-buffered packets
//! upstream collapse to one synchronous `Packet` here
//! (`GifSender::send` waits for DMA completion).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::packet::{convert_rgbq, convert_xyz, gif_set_rgbaq};
use prussia_gs::{Display, GifSender, Packet};
use prussia_math3d::{
    calculate_vertices, create_local_screen, create_local_world, create_view_screen,
    create_world_view, Vector,
};

/// ZTEST_METHOD_GREATER_EQUAL (cube.c `z->method`).
const ZTEST_GREATER_EQUAL: u64 = 2;

const POINTS_COUNT: usize = 36;
const POINTS: [usize; POINTS_COUNT] = [
    0, 1, 2, 1, 2, 3, 4, 5, 6, 5, 6, 7, 8, 9, 10, 9, 10, 11, 12, 13, 14, 13, 14, 15, 16, 17, 18,
    17, 18, 19, 20, 21, 22, 21, 22, 23,
];

const VERTEX_COUNT: usize = 24;
const VERTICES: [Vector; VERTEX_COUNT] = [
    Vector::new(10.00, 10.00, 10.00, 1.00),
    Vector::new(10.00, 10.00, -10.00, 1.00),
    Vector::new(10.00, -10.00, 10.00, 1.00),
    Vector::new(10.00, -10.00, -10.00, 1.00),
    Vector::new(-10.00, 10.00, 10.00, 1.00),
    Vector::new(-10.00, 10.00, -10.00, 1.00),
    Vector::new(-10.00, -10.00, 10.00, 1.00),
    Vector::new(-10.00, -10.00, -10.00, 1.00),
    Vector::new(-10.00, 10.00, 10.00, 1.00),
    Vector::new(10.00, 10.00, 10.00, 1.00),
    Vector::new(-10.00, 10.00, -10.00, 1.00),
    Vector::new(10.00, 10.00, -10.00, 1.00),
    Vector::new(-10.00, -10.00, 10.00, 1.00),
    Vector::new(10.00, -10.00, 10.00, 1.00),
    Vector::new(-10.00, -10.00, -10.00, 1.00),
    Vector::new(10.00, -10.00, -10.00, 1.00),
    Vector::new(-10.00, -10.00, 10.00, 1.00),
    Vector::new(10.00, 10.00, 10.00, 1.00),
    Vector::new(-10.00, -10.00, 10.00, 1.00),
    Vector::new(10.00, -10.00, 10.00, 1.00),
    Vector::new(-10.00, 10.00, -10.00, 1.00),
    Vector::new(10.00, 10.00, -10.00, 1.00),
    Vector::new(-10.00, -10.00, -10.00, 1.00),
    Vector::new(10.00, -10.00, -10.00, 1.00),
];

const COLOURS: [Vector; VERTEX_COUNT] = [
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(1.00, 0.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 1.00, 0.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
    Vector::new(0.00, 0.00, 1.00, 1.00),
];

const FRAMES: u32 = 180;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[gs-cube] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[gs-cube] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    // init_gs: 640x512 framebuffer + zbuffer, both PSM32.
    let fb = Framebuffer {
        address: match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(a) => a,
            None => {
                let _ = writeln!(out, "[gs-cube] fb vram alloc failed");
                prussia_kernel::exit(2);
            }
        },
        width: 640,
        height: 512,
        psm: Psm::Ps32,
    };
    let zb_addr = match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[gs-cube] zb vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(out, "[gs-cube] fb=0x{:x} zb=0x{:x}", fb.address, zb_addr);
    let display = Display::init(fb, VideoMode::for_console());

    // init_drawing_environment: env with Z, XYOFFSET to
    // (2048-320, 2048-256), finish, send, wait.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment_z(&fb, zb_addr, 0, ZTEST_GREATER_EQUAL);
    packet.set_xyoffset1(2048 - 320, 2048 - 256);
    packet.finish();
    sender.send(&mut packet);
    display.wait_finish_flag();

    let object_position = Vector::new(0.0, 0.0, 0.0, 1.0);
    let mut object_rotation = Vector::new(0.0, 0.0, 0.0, 1.0);
    let camera_position = Vector::new(0.0, 0.0, 100.0, 1.0);
    let camera_rotation = Vector::new(0.0, 0.0, 0.0, 1.0);

    // graph_aspect_ratio() 4:3 = 1.33 * (height/width).
    let aspect: f32 = 1.33 * (512.0 / 640.0);
    let view_screen = create_view_screen(aspect, -3.0, 3.0, -3.0, 3.0, 1.0, 2000.0);

    // prim colour: {0x80, 0x80, 0x80, 0x80, q=1.0}.
    let prim_color = gif_set_rgbaq(0x80, 0x80, 0x80, 0x80, 1.0f32.to_bits() as u64);

    let mut temp_vertices = [Vector::ZERO; VERTEX_COUNT];
    let mut rgbaqs = [0u64; VERTEX_COUNT];
    let mut xyzs = [0u64; VERTEX_COUNT];

    for frame in 0..FRAMES {
        object_rotation.0[0] += 0.008;
        object_rotation.0[1] += 0.012;

        let local_world = create_local_world(&object_position, &object_rotation);
        let world_view = create_world_view(&camera_position, &camera_rotation);
        let local_screen = create_local_screen(&local_world, &world_view, &view_screen);
        calculate_vertices(&mut temp_vertices, &VERTICES, &local_screen);

        // draw_convert_xyz(verts, 2048, 2048, 32, ...) and
        // draw_convert_rgbq(..., alpha=0x80) with q = 1/w.
        let mut q = 1.0f32;
        for i in 0..VERTEX_COUNT {
            let v = temp_vertices[i];
            xyzs[i] = convert_xyz(v.0[0], v.0[1], v.0[2], 2048.0, 2048.0, 32);
            if v.0[3] != 0.0 {
                q = 1.0 / v.0[3];
            }
            let c = COLOURS[i];
            rgbaqs[i] = convert_rgbq(c.0[0], c.0[1], c.0[2], 0x80, q);
        }

        // Reorder through the index list (draw loop over points[]).
        let mut frame_rgbaqs = [0u64; POINTS_COUNT];
        let mut frame_xyzs = [0u64; POINTS_COUNT];
        for (i, &p) in POINTS.iter().enumerate() {
            frame_rgbaqs[i] = rgbaqs[p];
            frame_xyzs[i] = xyzs[p];
        }

        display.clear_finish_flag();
        let mut packet = Packet::new();
        // draw_disable_tests (ALLPASS), black clear under the
        // proven 2048-offset convention, restore cube offset,
        // draw_enable_tests (GREATER_EQUAL), triangles.
        packet.disable_tests();
        packet.set_xyoffset1(2048, 2048);
        packet.fill_rect(0, 0, 640, 512, 0, 0, 0);
        packet.set_xyoffset1(2048 - 320, 2048 - 256);
        packet.enable_tests(ZTEST_GREATER_EQUAL);
        packet.prim_triangles_rgbxyz(prim_color, &frame_rgbaqs, &frame_xyzs);
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();
        display.wait_vsync();

        if frame % 60 == 0 {
            let _ = writeln!(out, "[gs-cube] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[gs-cube] OK");
    prussia_kernel::exit(0);
}
