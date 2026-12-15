//! Port of ps2sdk `ee/draw/samples/teapot` (`teapot.c` +
//! `mesh_data.c`, generated tables in `../teapot_mesh_data.rs`):
//! four Utah teapots (3136 triangles each) at (±30, 0) alpha
//! 0x40 and (0, ±20) alpha 0x80, Gouraud-shaded by a 4-light
//! rig (ambient + 3 directional), blended triangles over a
//! PSM32 Z-buffer (GREATER_EQUAL), double framebuffer with
//! the upstream flip sequence (DISPFB via
//! `graph_set_framebuffer_filtered`, then FRAME_1 via a small
//! packet).
//!
//! Deviations: finite (120 frames) instead of infinite;
//! upstream's single 40000-qword DMA chain per frame becomes
//! chunked `Packet` sends (our static packet buffer holds
//! 1024 qwords; chunking changes packetization only, the
//! primitive stream and GS state are identical). The black
//! clear uses the proven `fill_rect` sprite convention
//! under XYOFFSET=2048 (restored right after), as in
//! `gs_cube_sample`. Like upstream `init_gs`, the screen
//! starts on the second buffer (`fb_b`) so the first frame
//! draws into the hidden buffer; the flip sequence matches
//! upstream order (vsync, wait finish, DISPFB filtered,
//! FRAME packet for the next buffer, wait finish).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::packet::{convert_rgbq, convert_xyz, gif_set_prim, gif_set_rgbaq};
use prussia_gs::{Display, GifSender, Packet};
use prussia_math3d::{
    calculate_colours, calculate_lights, calculate_normals, calculate_vertices,
    create_local_light, create_local_screen, create_local_world, create_view_screen,
    create_world_view, LightType, Vector,
};

include!("../teapot_mesh_data.rs");

const ZTEST_GREATER_EQUAL: u64 = 2;
const FRAMES: u32 = 120;
const VERTEX_COUNT: usize = 1598;
/// Vertices per emitted packet chunk (456 verts = 912 qwords
/// + headers < PACKET_QWORDS 1024).
const CHUNK_VERTS: usize = 456;

const LIGHT_DIR: [Vector; 4] = [
    Vector::new(0.0, 0.0, 0.0, 1.0),
    Vector::new(1.0, 0.0, -1.0, 1.0),
    Vector::new(0.0, 1.0, -1.0, 1.0),
    Vector::new(-1.0, -1.0, -1.0, 1.0),
];
const LIGHT_COL: [Vector; 4] = [
    Vector::new(0.0, 0.0, 0.0, 1.0),
    Vector::new(1.0, 1.0, 1.0, 1.0),
    Vector::new(0.3, 0.3, 0.3, 1.0),
    Vector::new(0.5, 0.5, 0.5, 1.0),
];
const LIGHT_TYPES: [LightType; 4] = [
    LightType::Ambient,
    LightType::Directional,
    LightType::Directional,
    LightType::Directional,
];

static mut TEMP_NORMALS: [Vector; VERTEX_COUNT] = [Vector::ZERO; VERTEX_COUNT];
static mut TEMP_LIGHTS: [Vector; VERTEX_COUNT] = [Vector::ZERO; VERTEX_COUNT];
static mut TEMP_COLOURS: [Vector; VERTEX_COUNT] = [Vector::ZERO; VERTEX_COUNT];
static mut TEMP_VERTICES: [Vector; VERTEX_COUNT] = [Vector::ZERO; VERTEX_COUNT];
static mut RGBAQS: [u64; VERTEX_COUNT] = [0; VERTEX_COUNT];
static mut XYZS: [u64; VERTEX_COUNT] = [0; VERTEX_COUNT];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[gs-teapot] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[gs-teapot] no DMA channels");
            prussia_kernel::exit(1);
        }
    };

    let mk_fb = |out: &mut prussia_debug::EEOut| -> Framebuffer {
        match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(address) => Framebuffer {
                address,
                width: 640,
                height: 512,
                psm: Psm::Ps32,
            },
            None => {
                let _ = writeln!(out, "[gs-teapot] vram alloc failed");
                prussia_kernel::exit(2);
            }
        }
    };
    let fb_a = mk_fb(&mut out);
    let fb_b = mk_fb(&mut out);
    let zb_addr = match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[gs-teapot] zb vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let _ = writeln!(
        out,
        "[gs-teapot] fb_a=0x{:x} fb_b=0x{:x} zb=0x{:x}",
        fb_a.address, fb_b.address, zb_addr
    );
    // Screen starts on fb_b (upstream increments its framebuffer
    // pointer before graph_initialize); first draw targets fb_a.
    let mut display = Display::init(fb_b, VideoMode::for_console());

    // init_drawing_environment (context 0 = fb_b) + XYOFFSET.
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment_z(&fb_b, zb_addr, 0, ZTEST_GREATER_EQUAL);
    packet.set_xyoffset1(2048 - 320, 2048 - 256);
    packet.finish();
    sender.send(&mut packet);
    display.wait_finish_flag();

    let camera_position = Vector::new(0.0, 0.0, 100.0, 1.0);
    let camera_rotation = Vector::new(0.0, 0.0, 0.0, 1.0);
    let mut object_rotation = Vector::new(0.0, 0.0, 0.0, 1.0);
    let aspect: f32 = 1.33 * (512.0 / 640.0);
    let view_screen = create_view_screen(aspect, -3.0, 3.0, -3.0, 3.0, 1.0, 2000.0);
    let world_view = create_world_view(&camera_position, &camera_rotation);

    // teapot.c prim: TRIANGLE/GOURAUD, blending on, AA off.
    let teapot_prim = gif_set_prim(3, 1, 0, 0, 1, 0, 0, 0, 0);

    // (position, alpha) per upstream render loop.
    let teapots: [(Vector, u8); 4] = [
        (Vector::new(30.0, 0.0, 0.0, 1.0), 0x40),
        (Vector::new(-30.0, 0.0, 0.0, 1.0), 0x40),
        (Vector::new(0.0, -20.0, 0.0, 1.0), 0x80),
        (Vector::new(0.0, 20.0, 0.0, 1.0), 0x80),
    ];

    let mut draw_fb = fb_a;
    let mut idle_fb = fb_b;

    for frame in 0..FRAMES {
        display.clear_finish_flag();
        let mut first_chunk = true;

        for &(position, alpha) in teapots.iter() {
            // Spin (persisting across the 4 calls, as upstream
            // passes VECTOR by reference).
            object_rotation.0[0] += 0.008;
            while object_rotation.0[0] > 3.14 {
                object_rotation.0[0] -= 6.28;
            }
            object_rotation.0[1] += 0.112;
            while object_rotation.0[1] > 3.14 {
                object_rotation.0[1] -= 6.28;
            }

            let local_world = create_local_world(&position, &object_rotation);
            let local_light = create_local_light(&object_rotation);
            let local_screen = create_local_screen(&local_world, &world_view, &view_screen);

            let temp_normals = unsafe { &mut *core::ptr::addr_of_mut!(TEMP_NORMALS) };
            let temp_lights = unsafe { &mut *core::ptr::addr_of_mut!(TEMP_LIGHTS) };
            let temp_colours = unsafe { &mut *core::ptr::addr_of_mut!(TEMP_COLOURS) };
            let temp_vertices = unsafe { &mut *core::ptr::addr_of_mut!(TEMP_VERTICES) };
            let rgbaqs = unsafe { &mut *core::ptr::addr_of_mut!(RGBAQS) };
            let xyzs = unsafe { &mut *core::ptr::addr_of_mut!(XYZS) };

            calculate_normals(temp_normals, &NORMALS, &local_light);
            calculate_lights(temp_lights, temp_normals, &LIGHT_DIR, &LIGHT_COL, &LIGHT_TYPES);
            calculate_colours(temp_colours, &COLOURS, temp_lights);
            calculate_vertices(temp_vertices, &VERTICES, &local_screen);

            let mut q = 1.0f32;
            for i in 0..VERTEX_COUNT {
                let v = temp_vertices[i];
                xyzs[i] = convert_xyz(v.0[0], v.0[1], v.0[2], 2048.0, 2048.0, 32);
                if v.0[3] != 0.0 {
                    q = 1.0 / v.0[3];
                }
                let c = temp_colours[i];
                rgbaqs[i] = convert_rgbq(c.0[0], c.0[1], c.0[2], alpha, q);
            }

            let prim_color = gif_set_rgbaq(0x80, 0x80, 0x80, alpha as u64, 1.0f32.to_bits() as u64);
            let mut start = 0usize;
            while start < POINTS.len() {
                let end = core::cmp::min(start + CHUNK_VERTS, POINTS.len());
                let n = end - start;
                let mut chunk_rgbaqs = [0u64; CHUNK_VERTS];
                let mut chunk_xyzs = [0u64; CHUNK_VERTS];
                for (i, &p) in POINTS[start..end].iter().enumerate() {
                    chunk_rgbaqs[i] = rgbaqs[p as usize];
                    chunk_xyzs[i] = xyzs[p as usize];
                }
                let mut packet = Packet::new();
                if first_chunk {
                    packet.disable_tests();
                    packet.set_xyoffset1(2048, 2048);
                    packet.fill_rect(0, 0, 640, 512, 0, 0, 0);
                    packet.set_xyoffset1(2048 - 320, 2048 - 256);
                    packet.enable_tests(ZTEST_GREATER_EQUAL);
                    first_chunk = false;
                }
                packet.prim_triangles_rgbxyz_prim(
                    teapot_prim,
                    prim_color,
                    &chunk_rgbaqs[..n],
                    &chunk_xyzs[..n],
                );
                let last_overall =
                    position.0[1] == 20.0 && alpha == 0x80 && end == POINTS.len();
                if last_overall {
                    packet.finish();
                }
                sender.send(&mut packet);
                start = end;
            }
        }

        // Upstream order: graph_wait_vsync, draw_wait_finish,
        // graph_set_framebuffer_filtered(drawn), switch context,
        // flip_buffers(next) with its own finish wait.
        display.wait_vsync();
        display.wait_finish_flag();
        display.flip_to(draw_fb);
        core::mem::swap(&mut draw_fb, &mut idle_fb);
        display.clear_finish_flag();
        let mut packet = Packet::new();
        packet.set_framebuffer(&draw_fb);
        packet.finish();
        sender.send(&mut packet);
        display.wait_finish_flag();

        if frame % 30 == 0 {
            let _ = writeln!(out, "[gs-teapot] frame {}", frame);
        }
    }

    display.shutdown();
    let _ = writeln!(out, "[gs-teapot] OK");
    prussia_kernel::exit(0);
}
