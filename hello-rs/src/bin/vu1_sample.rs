//! VU1 sample: port of ps2sdk `ee/draw/samples/vu1` (draw_3D
//! microprogram transforming a textured cube and emitting GIF
//! packets through PATH3). The microprogram bytes
//! (`assets/draw3d.bin`) were assembled from ps2sdk's
//! `draw_3D.vsm` with `dvp-as` in the ps2dev Docker image; mesh
//! and texture data come from the same sample (`mesh_data.c`,
//! `zbyszek.raw`, AFL 2.0).
//!
//! Simplified vs upstream: one cube on the camera axis, no Z-buffer
//! (draw order = submission order), PSM32 texture converted from
//! the sample's RGB8 texture at startup.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use aligned::{Aligned, A16};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::packet::gs_set_tex0;
use prussia_gs::vu::VuPacket;
use prussia_gs::{Display, GifSender, Packet};
use prussia_math3d::{
    create_local_screen, create_local_world, create_view_screen, create_world_view, Matrix, Vector,
};

include!("../vu1_mesh_data.rs");

const FACES_COUNT: usize = 36;

#[repr(C, align(64))]
struct PacketBuf([u64; 512]);
static mut VIF_BUF: PacketBuf = PacketBuf([0; 512]);

#[repr(C, align(64))]
struct UploadBuf([u64; 128]);
#[repr(C, align(64))]
struct ChainBuf([u64; 512]);
static mut CHAIN_BUF: ChainBuf = ChainBuf([0; 512]);

static mut UPLOAD_BUF: UploadBuf = UploadBuf([0; 128]);

static mut VERTS_QW: [u64; FACES_COUNT * 2] = [0; FACES_COUNT * 2];
static mut STS_QW: [u64; FACES_COUNT * 2] = [0; FACES_COUNT * 2];
static mut TEX32: [u32; 128 * 128] = [0; 128 * 128];

fn f32_bits_qwords(v: &Matrix) -> [u64; 8] {
    let mut out = [0u64; 8];
    for i in 0..8 {
        out[i] = v.0[i * 2].to_bits() as u64 | ((v.0[i * 2 + 1].to_bits() as u64) << 32);
    }
    out
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[vu1] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[vu1] no DMA channels");
            prussia_kernel::exit(2);
        }
    };

    // Texture VRAM first (low address for TEX0 TBA range), then FB.
    let tex_addr = match vram_allocate(128, 128, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[vu1] tex vram alloc failed");
            prussia_kernel::exit(2);
        }
    };
    let fb = Framebuffer {
        address: match vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
            Some(a) => a,
            None => {
                let _ = writeln!(out, "[vu1] fb vram alloc failed");
                prussia_kernel::exit(2);
            }
        },
        width: 512,
        height: 512,
        psm: Psm::Ps32,
    };
    let _ = writeln!(out, "[vu1] tex=0x{:x} fb=0x{:x}", tex_addr, fb.address);
    let video_mode = VideoMode::for_console();
    let _ = writeln!(
        out,
        "[vu1] mode={}",
        if video_mode == VideoMode::PAL { "PAL" } else { "NTSC" }
    );
    let display = Display::init(fb, video_mode);
    let _ = writeln!(out, "[vu1] display init done");

    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);

    // Convert RGB8 texture to PSM32 and upload.
    let raw = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/zbyszek.raw"));
    {
        let tex = unsafe { &mut *core::ptr::addr_of_mut!(TEX32) };
        for i in 0..128 * 128 {
            let r = raw[i * 3] as u32;
            let g = raw[i * 3 + 1] as u32;
            let b = raw[i * 3 + 2] as u32;
            tex[i] = b | (g << 8) | (r << 16) | (0x80 << 24);
        }
        let tex_static: &'static [u32] = unsafe { &*core::ptr::addr_of!(TEX32) };
        sender.send_texture_psm32(tex_static, 128, 128, tex_addr, 128);
    }
    let _ = writeln!(out, "[vu1] texture uploaded");

    // Upload microprogram (REF payload + NOP + MPG per chunk).
    let prog_bytes = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/draw3d.bin"));
    {
        #[repr(C, align(16))]
        struct ProgWords([u64; 48]);
        static mut PROG64: ProgWords = ProgWords([0; 48]);
        let prog = unsafe {
            let dst = core::ptr::addr_of_mut!(PROG64.0) as *mut u8;
            core::ptr::copy_nonoverlapping(prog_bytes.as_ptr(), dst, prog_bytes.len());
            &*core::ptr::addr_of!(PROG64.0)
        };
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(UPLOAD_BUF.0) };
        let aligned: &'static mut Aligned<A16, [u64]> =
            unsafe { &mut *(buf as *mut [u64] as *mut Aligned<A16, [u64]>) };
        let mut pkt = VuPacket::new(aligned);
        pkt.micro_program(prog, 0);
        sender.send_vif1_chain(pkt.into_chain());
    }
    let _ = writeln!(out, "[vu1] microprogram uploaded");

    // Double-buffer settings: BASE=8, OFFSET=496.
    {
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(VIF_BUF.0) };
        let aligned: &'static mut Aligned<A16, [u64]> =
            unsafe { &mut *(buf as *mut [u64] as *mut Aligned<A16, [u64]>) };
        let mut pkt = VuPacket::new(aligned);
        pkt.base(8);
        pkt.offset(496);
        sender.send_vif1_chain(pkt.into_chain());
        let _ = writeln!(out, "[vu1] dblbuf sent");
    }
    let _ = writeln!(out, "[vu1] double buffer set");

    // Expand faces into per-vertex streams (as u64 qword views).
    unsafe {
        let verts = &mut *core::ptr::addr_of_mut!(VERTS_QW);
        let sts = &mut *core::ptr::addr_of_mut!(STS_QW);
        let vraw = verts.as_mut_ptr() as *mut f32;
        let sraw = sts.as_mut_ptr() as *mut f32;
        for (i, &f) in FACES.iter().enumerate() {
            for c in 0..4 {
                *vraw.add(i * 4 + c) = VERTICES[f as usize][c];
                *sraw.add(i * 4 + c) = STS[f as usize][c];
            }
        }
    }
    let verts_qw: &'static [u64] = unsafe { &*core::ptr::addr_of!(VERTS_QW) };
    let sts_qw: &'static [u64] = unsafe { &*core::ptr::addr_of!(STS_QW) };

    // zbyszek packet (6 VU qwords = 12 u64 words): scale/count,
    // GIF-set pair, TEX1 pair, TEX0 pair, PRIM pair, RGBA.
    let tex0_data = gs_set_tex0((tex_addr >> 6) as u64, 2, Psm::Ps32 as u64, 7, 7, 0, 1, 0, 0, 0, 0, 0);
    let prim = (0u64 << 10) | (0 << 9) | (0 << 8) | (0 << 7) | (1 << 6) | (0 << 5) | (1 << 4) | (1 << 3) | 3;
    let prim_tag = ((3u64) << 60) | (prim << 47) | ((1u64) << 46) | ((1u64) << 15) | (FACES_COUNT as u64);
    let zbypkt: [u64; 12] = [
        2048.0f32.to_bits() as u64 | ((2048.0f32.to_bits() as u64) << 32),
        ((0xFFFFFFu32 as f32 / 32.0).to_bits() as u64) | ((FACES_COUNT as u64) << 32),
        0x1000_0000_0000_0001, // GIF_SET_TAG(1, packed, 1 reg)
        0x0E,                  // AD
        1,                     // TEX1 data (LOD_USE_K, one level, nearest)
        0x07,                  // TEX1 reg
        tex0_data,
        0x06, // TEX0 reg
        prim_tag,
        0x512, // DRAW_STQ2_REGLIST
        128 | (128 << 32),
        128 | (128 << 32),
    ];

    let mut object_rotation = [0.0f32, 0.0, 0.0, 1.0];
    let mut camera_position = [140.0f32, 140.0, 40.0, 1.0];
    let mut camera_rotation = [0.0f32, 0.0, 0.0, 1.0];
    let view_screen = create_view_screen(1.0, -3.0, 3.0, -3.0, 3.0, 1.0, 2000.0);
    // On the (unrotated) camera axis at z=0, like the centre cube
    // of upstream's 8x8 grid (camera at (140,140,40) looks along -z).
    let object_position = [140.0f32, 140.0, 0.0, 1.0];

    for frame in 0..600u32 {
        display.wait_vsync();
        // Clear to grey first (upstream draw_clear). fill_rect's
        // 2048-biased coords need XYOFFSET=2048; the packet ends
        // by restoring the VU offsets (2048 - fb/2). The GS must
        // finish the clear before the VU kicks via PATH1 (which
        // has priority over PATH3 and would otherwise be painted
        // over by the clear).
        display.clear_finish_flag();
        let mut clear = Packet::new();
        clear.set_xyoffset1(2048, 2048);
        clear.fill_rect(0, 0, 512, 512, 0x40, 0x40, 0x40);
        clear.set_xyoffset1(2048 - 256, 2048 - 256);
        clear.finish();
        sender.send(&mut clear);
        display.wait_finish_flag();

        let buf = unsafe { &mut *core::ptr::addr_of_mut!(VIF_BUF.0) };
        let aligned: &'static mut Aligned<A16, [u64]> =
            unsafe { &mut *(buf as *mut [u64] as *mut Aligned<A16, [u64]>) };
        let mut pkt = VuPacket::new(aligned);
        object_rotation[0] += 0.008;
        if object_rotation[0] > 3.14 {
            object_rotation[0] -= 6.28;
        }
        object_rotation[1] += 0.012;
        if object_rotation[1] > 3.14 {
            object_rotation[1] -= 6.28;
        }
        camera_position[2] += 0.5;
        camera_rotation[2] += 0.002;
        if camera_position[2] >= 400.0 {
            camera_position[2] = 40.0;
            camera_rotation[2] = 0.0;
        }

        let local_world = create_local_world(&Vector(object_position), &Vector(object_rotation));
        let world_view = create_world_view(&Vector(camera_position), &Vector(camera_rotation));
        let local_screen = create_local_screen(&local_world, &world_view, &view_screen);
        let mut matrix_qw = [0u64; 16];
        matrix_qw[..8].copy_from_slice(&f32_bits_qwords(&local_screen));

        pkt.unpack_data(0, false, &matrix_qw);
        pkt.unpack_data(0, true, &zbypkt);
        pkt.unpack_data(6, true, verts_qw);
        pkt.unpack_data(6 + FACES_COUNT as u32, true, sts_qw);
        pkt.start_program(0);
        sender.send_vif1_chain(pkt.into_chain());
        // Second identical kick: PCSX2's GS thread can rasterize
        // the PATH3 clear after the first PATH1 kick (its path
        // queues favour PATH1), erasing the first draw; upstream
        // hides this by drawing 64 cubes per frame. Re-sending
        // the identical packet is a harmless duplicate draw on
        // hardware and makes the sample robust there.
        {
            let buf = unsafe { &mut *core::ptr::addr_of_mut!(VIF_BUF.0) };
            let aligned: &'static mut Aligned<A16, [u64]> =
                unsafe { &mut *(buf as *mut [u64] as *mut Aligned<A16, [u64]>) };
            let mut pkt = VuPacket::new(aligned);
            pkt.unpack_data(0, false, &matrix_qw);
            pkt.unpack_data(0, true, &zbypkt);
            pkt.unpack_data(6, true, verts_qw);
            pkt.unpack_data(6 + FACES_COUNT as u32, true, sts_qw);
            pkt.start_program(0);
            sender.send_vif1_chain(pkt.into_chain());
        }

        if frame % 30 == 0 {
            let _ = writeln!(out, "[vu1] frame {}", frame);
        }
    }

    let _ = writeln!(out, "[vu1] OK");
    prussia_kernel::exit(0);
}
