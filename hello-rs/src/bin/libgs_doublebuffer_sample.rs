//! Port of ps2sdk `ee/libgs/samples/libgs_doublebuffer/main.c`
//! (two moving triangles through double-buffered packet tables).
//!
//! Deviations (observability/storage only): EEOut progress
//! prints, and packet storage is 2 x 1 `GsGifPacket<64>`
//! instead of upstream's per-buffer 4 x 32000-qword packets
//! (four triangles need 24 qwords per frame). Behaviour
//! otherwise verbatim, including the upstream VRAM-allocator
//! unit arithmetic (see `prussia_gs::libgs`).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::libgs::*;

const SCREEN_WIDTH: i32 = 640;
const SCREEN_HEIGHT: i32 = 224;
const GIF_PACKET_MAX: u32 = 1;
const PACKET_QWORDS: u32 = 64;
const PACKET_QWORDS_USIZE: usize = 64;

static mut DRAW_ENV: [GsDrawenv; 2] = [
    GsDrawenv {
        offset_x: 0,
        offset_y: 0,
        clip: GsUrect { x: 0, y: 0, w: 0, h: 0 },
        vram_addr: 0,
        fbw: 0,
        psm: 0,
        vram_x: 0,
        vram_y: 0,
        draw_mask: 0,
        auto_clear: 0,
        bg_color: GsRgbaq { r: 0, g: 0, b: 0, a: 0, q: 0.0 },
    },
    GsDrawenv {
        offset_x: 0,
        offset_y: 0,
        clip: GsUrect { x: 0, y: 0, w: 0, h: 0 },
        vram_addr: 0,
        fbw: 0,
        psm: 0,
        vram_x: 0,
        vram_y: 0,
        draw_mask: 0,
        auto_clear: 0,
        bg_color: GsRgbaq { r: 0, g: 0, b: 0, a: 0, q: 0.0 },
    },
];

static mut DISP_ENV: [GsDispenv; 2] = [
    GsDispenv {
        disp: GsDisplay { display_x: 0, display_y: 0, magnify_h: 0, magnify_v: 0, display_w: 0, display_h: 0 },
        dispfb: GsDispfb { address: 0, fbw: 0, psm: 0, x: 0, y: 0 },
    },
    GsDispenv {
        disp: GsDisplay { display_x: 0, display_y: 0, magnify_h: 0, magnify_v: 0, display_w: 0, display_h: 0 },
        dispfb: GsDispfb { address: 0, fbw: 0, psm: 0, x: 0, y: 0 },
    },
];

static mut PACKETS: [[GsGifPacket<PACKET_QWORDS_USIZE>; GIF_PACKET_MAX as usize]; 2] =
    [[GsGifPacket::zero(); GIF_PACKET_MAX as usize]; 2];

static mut SCREEN_OFFSET_X: i32 = 0;
static mut SCREEN_OFFSET_Y: i32 = 0;
static mut POINT_X: i32 = 100;
static mut POINT_Y: i32 = 100;
static mut DIR_X: i32 = 0;
static mut DIR_Y: i32 = 0;

fn draw_envs() -> &'static mut [GsDrawenv; 2] {
    unsafe { &mut *core::ptr::addr_of_mut!(DRAW_ENV) }
}

fn disp_envs() -> &'static mut [GsDispenv; 2] {
    unsafe { &mut *core::ptr::addr_of_mut!(DISP_ENV) }
}

fn init_graphics() {
    gs_reset_graph(GS_INIT_RESET, GS_INTERLACED as i16, GS_MODE_NTSC as i16, GS_FFMD_FRAME as i16);

    let env0_addr = gs_vram_alloc_frame_buffer(SCREEN_WIDTH as i16, SCREEN_HEIGHT as i16, GS_PIXMODE_32 as i16);
    let env1_addr = gs_vram_alloc_frame_buffer(SCREEN_WIDTH as i16, SCREEN_HEIGHT as i16, GS_PIXMODE_32 as i16);

    let draw_env = draw_envs();
    let disp_env = disp_envs();

    gs_set_default_draw_env(&mut draw_env[0], GS_PIXMODE_32 as u16, SCREEN_WIDTH as u16, SCREEN_HEIGHT as u16);
    unsafe {
        *core::ptr::addr_of_mut!(SCREEN_OFFSET_X) = draw_env[0].offset_x as i32;
        *core::ptr::addr_of_mut!(SCREEN_OFFSET_Y) = draw_env[0].offset_y as i32;
    }
    gs_set_default_draw_env_address(&mut draw_env[0], env0_addr as u16);
    gs_set_default_display_env(&mut disp_env[0], GS_PIXMODE_32 as u16, SCREEN_WIDTH as u16, SCREEN_HEIGHT as u16, 0, 0);
    gs_set_default_display_env_address(&mut disp_env[0], env1_addr as u16);

    gs_set_default_draw_env(&mut draw_env[1], GS_PIXMODE_32 as u16, SCREEN_WIDTH as u16, SCREEN_HEIGHT as u16);
    gs_set_default_draw_env_address(&mut draw_env[1], env1_addr as u16);
    gs_set_default_display_env(&mut disp_env[1], GS_PIXMODE_32 as u16, SCREEN_WIDTH as u16, SCREEN_HEIGHT as u16, 0, 0);
    gs_set_default_display_env_address(&mut disp_env[1], env0_addr as u16);

    gs_put_draw_env1(&draw_env[0]);
    gs_put_display_env1(&disp_env[0]);
    gs_put_draw_env2(&draw_env[1]);
    gs_put_display_env2(&disp_env[1]);

    gs_override_prim_attributes(GS_DISABLE as i8, 0, 0, 0, 0, 0, 0, 0, 0);
    gs_enable_alpha_transparency1(GS_ENABLE, GS_ALPHA_GEQUAL, 0x01, 0x00);
    gs_enable_alpha_blending1(GS_ENABLE);
    gs_enable_alpha_transparency2(GS_ENABLE, GS_ALPHA_GEQUAL, 0x01, 0x00);
    gs_enable_alpha_blending2(GS_ENABLE);
}

fn select_display_context(context_id: i32) {
    if context_id == 0 {
        gs_set_crtc_settings(CRTC_SETTINGS_DEFAULT1, 0x80);
    }
    if context_id == 1 {
        gs_set_crtc_settings(CRTC_SETTINGS_DEFAULT2, 0x80);
    }
}

fn clear_drawing_context(context_id: i32) {
    let draw_env = draw_envs();
    if context_id == 0 {
        gs_clear_draw_env1(&draw_env[0]);
    } else {
        gs_clear_draw_env2(&draw_env[1]);
    }
}

fn move_point() {
    let (mut px, mut py, mut dx, mut dy) = unsafe {
        (
            *core::ptr::addr_of!(POINT_X),
            *core::ptr::addr_of!(POINT_Y),
            *core::ptr::addr_of!(DIR_X),
            *core::ptr::addr_of!(DIR_Y),
        )
    };
    if dx == 0 {
        px -= 6;
    }
    if dx == 1 {
        px += 6;
    }
    if dy == 0 {
        py -= 8;
    }
    if dy == 1 {
        py += 8;
    }
    if px > SCREEN_WIDTH {
        px = SCREEN_WIDTH;
        dx = 0;
    }
    if px < 0 {
        px = 0;
        dx = 1;
    }
    if py > SCREEN_HEIGHT {
        py = SCREEN_HEIGHT;
        dy = 0;
    }
    if py < 0 {
        py = 0;
        dy = 1;
    }
    unsafe {
        *core::ptr::addr_of_mut!(POINT_X) = px;
        *core::ptr::addr_of_mut!(POINT_Y) = py;
        *core::ptr::addr_of_mut!(DIR_X) = dx;
        *core::ptr::addr_of_mut!(DIR_Y) = dy;
    }
}

fn draw_triangles(table: &mut GsPacketTable, context_index: u64) {
    let (off_x, off_y, px, py) = unsafe {
        (
            *core::ptr::addr_of!(SCREEN_OFFSET_X),
            *core::ptr::addr_of!(SCREEN_OFFSET_Y),
            *core::ptr::addr_of!(POINT_X),
            *core::ptr::addr_of!(POINT_Y),
        )
    };
    // (r, g, b, x0, y0, x1, y1) per triangle, as upstream.
    let tris: [(u8, u8, u8, i32, i32, i32, i32); 4] = [
        (200, 100, 100, 0, 0, 200, 0),
        (100, 200, 100, SCREEN_WIDTH - 200, 0, SCREEN_WIDTH, 0),
        (100, 100, 200, SCREEN_WIDTH - 200, SCREEN_HEIGHT, SCREEN_WIDTH, SCREEN_HEIGHT),
        (100, 200, 200, 0, SCREEN_HEIGHT, 200, SCREEN_HEIGHT),
    ];
    for &(r, g, b, x0, y0, x1, y1) in tris.iter() {
        let raw = table.alloc(6);
        if raw.is_null() {
            return;
        }
        let p = uncached(raw);
        set_gif_tag(p, 5, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
        unsafe {
            set_r_prim(p.add(1), GS_PRIM_TRI, 0, 0, 0, 1, 0, 0, context_index, 0);
            set_r_rgbaq(p.add(2), r, g, b, 0x80, 0.0);
            set_r_xyz2(p.add(3), ((off_x + x0) << 4) as u32, ((off_y + y0) << 4) as u32, 0);
            set_r_xyz2(p.add(4), ((off_x + x1) << 4) as u32, ((off_y + y1) << 4) as u32, 0);
            set_r_xyz2(p.add(5), ((off_x + px) << 4) as u32, ((off_y + py) << 4) as u32, 0);
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[libgs_db] start");

    init_graphics();
    let _ = writeln!(out, "[libgs_db] init ok");

    let base = core::ptr::addr_of_mut!(PACKETS) as *mut u8;
    let stride = core::mem::size_of::<GsGifPacket<PACKET_QWORDS_USIZE>>();
    let mut tables = [
        GsPacketTable::with_capacity(base, GIF_PACKET_MAX, PACKET_QWORDS),
        GsPacketTable::with_capacity(unsafe { base.add(stride) }, GIF_PACKET_MAX, PACKET_QWORDS),
    ];

    let mut frame: u32 = 0;
    loop {
        let active = gs_db_get_draw_buffer() as usize;
        tables[active].clear();
        move_point();
        draw_triangles(&mut tables[active], active as u64);

        gs_draw_sync(0);
        gs_v_sync(0);
        select_display_context(gs_db_get_display_buffer());
        clear_drawing_context(active as i32);
        tables[active].execute(0);
        gs_db_swap_buffer();
        frame += 1;
        if frame % 240 == 0 {
            let _ = writeln!(out, "[libgs_db] frame {}", frame);
        }
    }
}
