//! Port of ps2sdk `ee/libgs/samples/libgs_draw/main.c`
//! (1000 moving sprites through a `GS_PACKET_TABLE`).
//!
//! Deviations (observability/storage only): EEOut progress
//! prints, and packet storage is one `GsGifPacket<8192>`
//! (128 KiB BSS) instead of upstream's 10 x 32000-qword
//! packets — one packet already holds the whole frame
//! (1000 sprites x 5 qwords). Behaviour otherwise verbatim.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::libgs::*;

const SCREEN_WIDTH: u16 = 640;
const SCREEN_HEIGHT: u16 = 448;
const MAX_SPRITES: usize = 1000;
const GIF_PACKET_MAX: u32 = 1;
const PACKET_QWORDS: u32 = 8192;
const PACKET_QWORDS_USIZE: usize = 8192;

#[derive(Clone, Copy)]
struct MovingSprite {
    x_pos: i32,
    y_pos: i32,
    x_dir: i8,
    y_dir: i8,
    x_speed: i8,
    y_speed: i8,
    color: GsRgbaq,
}

impl MovingSprite {
    const ZERO: Self = Self {
        x_pos: 0,
        y_pos: 0,
        x_dir: 0,
        y_dir: 0,
        x_speed: 0,
        y_speed: 0,
        color: GsRgbaq { r: 0, g: 0, b: 0, a: 0, q: 0.0 },
    };
}

const X_RANDSPEEDS: [i8; 10] = [1, 4, 6, 5, 2, 3, 8, 6, 6, 7];

const RANDCOLOR: [GsRgbaq; 10] = [
    GsRgbaq { r: 28, g: 200, b: 200, a: 0x80, q: 0.0 },
    GsRgbaq { r: 255, g: 0, b: 128, a: 0x80, q: 0.0 },
    GsRgbaq { r: 255, g: 128, b: 0, a: 0x80, q: 0.0 },
    GsRgbaq { r: 255, g: 255, b: 255, a: 0x80, q: 0.0 },
    GsRgbaq { r: 0, g: 128, b: 255, a: 0x80, q: 0.0 },
    GsRgbaq { r: 255, g: 255, b: 128, a: 0x80, q: 0.0 },
    GsRgbaq { r: 128, g: 128, b: 255, a: 0x80, q: 0.0 },
    GsRgbaq { r: 226, g: 137, b: 245, a: 0x80, q: 0.0 },
    GsRgbaq { r: 172, g: 177, b: 210, a: 0x80, q: 0.0 },
    GsRgbaq { r: 221, g: 180, b: 162, a: 0x80, q: 0.0 },
];

static mut SPRITES: [MovingSprite; MAX_SPRITES] = [MovingSprite::ZERO; MAX_SPRITES];
static mut PACKETS: [GsGifPacket<PACKET_QWORDS_USIZE>; GIF_PACKET_MAX as usize] =
    [GsGifPacket::zero(); GIF_PACKET_MAX as usize];
static mut DRAW_ENV: GsDrawenv = GsDrawenv {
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
};
static mut DISP_ENV: GsDispenv = GsDispenv {
    disp: GsDisplay { display_x: 0, display_y: 0, magnify_h: 0, magnify_v: 0, display_w: 0, display_h: 0 },
    dispfb: GsDispfb { address: 0, fbw: 0, psm: 0, x: 0, y: 0 },
};
static mut SCREEN_OFFSET_X: i16 = 0;
static mut SCREEN_OFFSET_Y: i16 = 0;

fn sprites() -> &'static mut [MovingSprite; MAX_SPRITES] {
    unsafe { &mut *core::ptr::addr_of_mut!(SPRITES) }
}

fn init_graphics() {
    gs_reset_graph(GS_INIT_RESET, GS_INTERLACED as i16, GS_MODE_NTSC as i16, GS_FFMD_FIELD as i16);

    let fb_addr = gs_vram_alloc_frame_buffer(SCREEN_WIDTH as i16, SCREEN_HEIGHT as i16, GS_PIXMODE_32 as i16);
    let draw_env = unsafe { &mut *core::ptr::addr_of_mut!(DRAW_ENV) };
    let disp_env = unsafe { &mut *core::ptr::addr_of_mut!(DISP_ENV) };
    gs_set_default_draw_env(draw_env, GS_PIXMODE_32 as u16, SCREEN_WIDTH, SCREEN_HEIGHT);
    unsafe {
        *core::ptr::addr_of_mut!(SCREEN_OFFSET_X) = draw_env.offset_x as i16;
        *core::ptr::addr_of_mut!(SCREEN_OFFSET_Y) = draw_env.offset_y as i16;
    }
    gs_set_default_draw_env_address(draw_env, fb_addr as u16);
    gs_set_default_display_env(disp_env, GS_PIXMODE_32 as u16, SCREEN_WIDTH, SCREEN_HEIGHT, 0, 0);
    gs_set_default_display_env_address(disp_env, fb_addr as u16);

    gs_put_draw_env1(draw_env);
    gs_put_display_env1(disp_env);

    gs_override_prim_attributes(GS_DISABLE as i8, 0, 0, 0, 0, 0, 0, 0, 0);
    gs_enable_alpha_transparency1(GS_ENABLE, GS_ALPHA_GEQUAL, 0x01, GS_ALPHA_NO_UPDATE);
    gs_enable_alpha_blending1(GS_ENABLE);
    gs_enable_alpha_transparency2(GS_ENABLE, GS_ALPHA_GEQUAL, 0x01, GS_ALPHA_NO_UPDATE);
    gs_enable_alpha_blending2(GS_ENABLE);
}

fn init_sprites() {
    let sprites = sprites();
    for i in 0..MAX_SPRITES {
        let j = i % 10;
        let s = &mut sprites[i];
        s.x_pos = i as i32;
        s.y_pos = (i / 2) as i32;
        s.x_dir = 0;
        s.y_dir = 0;
        s.x_speed = (i as i32 / X_RANDSPEEDS[j] as i32) as i8;
        s.y_speed = X_RANDSPEEDS[j] + 1;
        if s.x_speed <= 0 {
            s.x_speed = 2;
        }
        if s.y_speed <= 0 {
            s.y_speed = 1;
        }
        s.color = RANDCOLOR[j];
    }
}

fn move_sprites() {
    for s in sprites().iter_mut() {
        if s.x_speed > 10 {
            s.x_speed -= 10;
        }
        if s.y_speed > 10 {
            s.y_speed -= 10;
        }
        if s.x_dir == 0 {
            s.x_pos -= s.x_speed as i32;
            if s.x_pos < 0 {
                s.x_pos = 0;
                s.x_dir = 1;
            }
        } else if s.x_dir == 1 {
            s.x_pos += s.x_speed as i32;
            if s.x_pos > SCREEN_WIDTH as i32 {
                s.x_pos = SCREEN_WIDTH as i32;
                s.x_dir = 0;
            }
        }
        if s.y_dir == 0 {
            s.y_pos -= s.y_speed as i32;
            if s.y_pos < 0 {
                s.y_pos = 0;
                s.y_dir = 1;
            }
        } else if s.y_dir == 1 {
            s.y_pos += s.y_speed as i32;
            if s.y_pos > SCREEN_HEIGHT as i32 {
                s.y_pos = SCREEN_HEIGHT as i32;
                s.y_dir = 0;
            }
        }
    }
}

fn draw_sprites(table: &mut GsPacketTable) {
    let (off_x, off_y) = unsafe {
        (
            *core::ptr::addr_of!(SCREEN_OFFSET_X) as i32,
            *core::ptr::addr_of!(SCREEN_OFFSET_Y) as i32,
        )
    };
    for s in sprites().iter() {
        let raw = table.alloc(5);
        if raw.is_null() {
            return;
        }
        let p = uncached(raw);
        set_gif_tag(p, 4, 1, 0, 0, GS_GIF_PACKED, 1, GIF_RD_AD);
        unsafe {
            set_r_prim(p.add(1), GS_PRIM_SPRITE, 0, 0, 0, 1, 0, 0, 0, 0);
            set_r_rgbaq(p.add(2), s.color.r, s.color.g, s.color.b, s.color.a, s.color.q);
            set_r_xyz2(p.add(3), ((off_x + s.x_pos) << 4) as u32, ((off_y + s.y_pos) << 4) as u32, 0);
            set_r_xyz2(p.add(4), ((off_x + s.x_pos + 10) << 4) as u32, ((off_y + s.y_pos + 10) << 4) as u32, 0);
        }
    }
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[libgs_draw] start");

    init_graphics();
    let _ = writeln!(out, "[libgs_draw] init ok");

    let packets_ptr = core::ptr::addr_of_mut!(PACKETS) as *mut u8;
    let mut table = GsPacketTable::with_capacity(packets_ptr, GIF_PACKET_MAX, PACKET_QWORDS);
    init_sprites();

    let mut frame: u32 = 0;
    loop {
        table.clear();
        move_sprites();
        draw_sprites(&mut table);
        gs_draw_sync(0);
        gs_v_sync(0);
        let draw_env = unsafe { &*core::ptr::addr_of!(DRAW_ENV) };
        gs_clear_draw_env1(draw_env);
        table.execute(1);
        frame += 1;
        if frame % 240 == 0 {
            let _ = writeln!(out, "[libgs_draw] frame {}", frame);
        }
    }
}
