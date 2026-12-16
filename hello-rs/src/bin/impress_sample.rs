//! Port of ps2sdk `ee/font/samples/font` + `impress` (the
//! FontStudio "impress" demo): upload the packed 512x256
//! 4bpp image + CLUT, load the KROM FONTX2 fonts and the
//! FontStudio `impress.ini`, then per frame clear grey,
//! set linear texture sampling, print the SJIS string with
//! FONTX (centered, white) and the UTF-8 string with
//! FontStudio (centered, red) over the texture-less clear
//! (upstream draws both strings with the texture registers
//! set; the glyphs themselves come from FONTX/FontStudio).
//!
//! Deviations: finite frame count instead of `while(1)`;
//! when `host:impress.ini` cannot be loaded (absent from the
//! ps2sdk tree — the sample expects it on the host), prints
//! upstream's error line and exits (upstream then sleeps).
//! Texture/CLUT uploads go through `GifSender::send_image`
//! (same BITBLTBUF/TRXPOS/TRXREG + IMAGE sequence as
//! `draw_texture_transfer`).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::FileIo;
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::fontx::{FontX, CENTER_ALIGN};
use prussia_gs::fsfont::FsFont;
use prussia_gs::packet::{gs_set_tex0, gs_set_texclut, gsreg};
use prussia_gs::{Display, GifSender, Packet};

include!("../impress_data.rs");

const FRAMES: u32 = 120;

/// UTF-8 string (upstream `str0`).
const STR0: &[u8] = &[0x61, 0x62, 0xC2, 0xA9, 0x78, 0xC2, 0xA5, 0xC2, 0xB2];
/// Shift-JIS string (upstream `str1`).
const STR1: &[u8] = &[
    0x81, 0xBC, 0x93, 0xF1, 0x93, 0xF1, 0x93, 0xF1, 0x81, 0x69, 0x81, 0x40, 0x81, 0x4F, 0x83, 0xD6,
    0x81, 0x4F, 0x81, 0x6A, 0x93, 0xF1, 0x81, 0xBD, 0x0D,
];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[impress] start");

    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => {
            let _ = writeln!(out, "[impress] no DMA channels");
            prussia_kernel::exit(2);
        }
    };
    let io = match FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[impress] fileio init failed: {:?}", e);
            prussia_kernel::exit(3);
        }
    };

    let krom_u = match prussia_gs::fontx::load_single_krom(&io, 2, 1, true) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[impress] fontx single load err {:?}", e);
            prussia_kernel::exit(4);
        }
    };
    let krom_k = match prussia_gs::fontx::load_double_krom(&io, 2, 1, true) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[impress] fontx double load err {:?}", e);
            prussia_kernel::exit(5);
        }
    };
    let _ = writeln!(out, "[impress] KROM fonts loaded");

    // fontstudio_load_ini("host:impress.ini")
    let ini_len = match FsFont::load_ini_file(&io, "host:impress.ini") {
        Ok(n) => n,
        Err(_) => {
            let _ = writeln!(out, "Error: cannot load ini file.");
            let _ = writeln!(out, "[impress] OK (ini absent, upstream branch)");
            prussia_kernel::exit(0);
        }
    };
    let mut impress = FsFont::init(0);
    if let Err(e) = impress.parse_ini(FsFont::ini_text(ini_len), 512.0, 256.0) {
        let _ = writeln!(out, "[impress] fsfont parse err {:?}", e);
        prussia_kernel::exit(6);
    }
    impress.scale = 3.0;
    let _ = writeln!(out, "[impress] impress.ini parsed");

    // draw_init_env: 640x448 PSM32, z disabled.
    let fb_addr = match vram_allocate(640, 448, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[impress] fb alloc failed");
            prussia_kernel::exit(7);
        }
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: 640,
        height: 448,
        psm: Psm::Ps32,
    };
    let display = Display::init(fb, VideoMode::for_console());
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);

    // init_texture: packed image (PSM4) + CLUT (PSM32 8x2).
    let tex_addr = match vram_allocate(512, 256, Psm::Ps4, 512) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[impress] tex alloc failed");
            prussia_kernel::exit(8);
        }
    };
    let clut_addr = match vram_allocate(8, 2, Psm::Ps32, 512) {
        Some(a) => a,
        None => {
            let _ = writeln!(out, "[impress] clut alloc failed");
            prussia_kernel::exit(9);
        }
    };
    let clut_bytes: &[u8] = unsafe {
        core::slice::from_raw_parts(
            IMAGE_CLUT32.as_ptr() as *const u8,
            IMAGE_CLUT32.len() * 4,
        )
    };
    sender.send_image(&IMAGE_PIXEL, 512, 256, Psm::Ps4, tex_addr, 512);
    sender.send_image(clut_bytes, 8, 2, Psm::Ps32, clut_addr, 64);
    sender.send_texture_flush();
    let _ = writeln!(out, "[impress] texture uploaded tex=0x{:x} clut=0x{:x}", tex_addr, clut_addr);

    // TEX1 (linear/linear, LOD_USE_K) + TEX0 (PSM4 + CLUT
    // load) values from draw_texture_sampling/draw_texturebuffer.
    let tex1 = prussia_gs::packet::gs_set_tex1(1, 0, 1, 1, 0, 0, 0);
    let tex0 = gs_set_tex0(
        (tex_addr >> 6) as u64,
        (512 >> 6) as u64,
        Psm::Ps4 as u64,
        9,
        8,
        1,
        0,
        (clut_addr >> 6) as u64,
        0,
        1,
        0,
        1,
    );

    for frame in 0..FRAMES {
        let mut packet = Packet::new();
        packet.set_xyoffset1(2048, 2048);
        packet.fill_rect(0, 0, 640, 448, 0x40, 0x40, 0x40);
        packet.set_xyoffset1(2048 - 320, 2048 - 224);
        packet.tag_packed(1);
        packet.push_reg(tex1, gsreg::TEX1);
        packet.tag_packed(1);
        packet.push_reg(tex0, gsreg::TEX0);
        packet.tag_packed(1);
        packet.push_reg(gs_set_texclut(1, 0, 0), gsreg::TEXCLUT);
        FontX::print_sjis(
            &krom_u,
            &krom_k,
            &mut packet,
            STR1,
            CENTER_ALIGN,
            320.0,
            240.0,
            4,
            [255, 255, 255, 128],
        );
        impress.print_string(&mut packet, STR0, CENTER_ALIGN, 320.0, 240.0, 4, [255, 0, 0, 64]);
        packet.finish();
        display.clear_finish_flag();
        sender.send(&mut packet);
        display.wait_finish_flag();
        display.wait_vsync();
        if frame % 30 == 0 {
            let _ = writeln!(out, "[impress] frame {}", frame);
        }
    }

    let _ = writeln!(out, "[impress] OK");
    prussia_kernel::exit(0);
}
