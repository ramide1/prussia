//! Port of ps2sdk `ee/rpc/mouse/samples` (mouse.c + gfx.c +
//! menu.c + settings.c + square.c): USB mouse demo — a
//! draggable/resizable square (button 1 drag/color, button 2
//! size menu or hold-to-cycle, wheel resize), driver settings
//! (acceleration/threshold/double-click/boundary edited with
//! wheel/buttons over their text), pointer in absolute or
//! difference mode (button 3 toggles, double-click resets).
//!
//! Deviations: finite frame count (600) instead of forever;
//! no IOP reset (hangs PCSX2 HLE; upstream resets the IOP
//! before loading usbd/ps2mouse — modules load normally
//! here); screen text uses the KROM font at 0.8 scale
//! instead of libdebug's 8x8 font (line layout preserved);
//! frame redraw is a full redraw instead of incremental
//! erase rectangles (same final image); cursor alpha uses
//! the test discard instead of blending (asset alpha is
//! effectively binary). On PCSX2 `-elf` the mouse server
//! never registers, so init fails with a typed error after
//! the welcome screen is drawn.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::mouse::{Mouse, MouseData, BTN1, BTN1DBL, BTN2, BTN2DBL, BTN3, BTN3DBL, READMODE_ABS, READMODE_DIFF};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use prussia_gs::packet::Vertex;
use prussia_gs::{Display, GifSender, Packet};

const SCREEN_WIDTH: i32 = 640;
const CURSOR_SIZE: i32 = 16;
const TEXT_X: i32 = 8;
const TEXT_Y: i32 = 8;
const TEXT_LINE: i32 = 12;
const TEXT_COLUMNS: usize = 44;
const TEXT_LINES: usize = 36;
const POINTER_SLOWDOWN: i32 = 3;
const LONG_PRESS_FRAMES: i32 = 30;
const FRAMES: u32 = 600;

const GFX_BLACK: u32 = 0x000000;
const GFX_WHITE: u32 = 0xffffff;
const GFX_RED: u32 = 0xff0000;
const GFX_BLUE: u32 = 0x0000ff;
const GFX_SELECTED: u32 = 0x0060c0;
const GFX_HOVER: u32 = 0x404040;
const GFX_GUIDE: u32 = 0x606060;

fn clamp(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

fn rgb(color: u32) -> (u8, u8, u8) {
    ((color & 0xff) as u8, ((color >> 8) & 0xff) as u8, ((color >> 16) & 0xff) as u8)
}

// ---------- text formatting helpers (no alloc) ----------
fn put_str(buf: &mut [u8], mut pos: usize, s: &str) -> usize {
    for &b in s.as_bytes() {
        if pos < buf.len() {
            buf[pos] = b;
            pos += 1;
        }
    }
    pos
}

fn put_dec(buf: &mut [u8], mut pos: usize, v: i32) -> usize {
    let mut tmp = [0u8; 12];
    let mut t = 0;
    let mut x = (v as i64).unsigned_abs();
    loop {
        tmp[t] = b'0' + (x % 10) as u8;
        t += 1;
        x /= 10;
        if x == 0 {
            break;
        }
    }
    if v < 0 && pos < buf.len() {
        buf[pos] = b'-';
        pos += 1;
    }
    while t > 0 && pos < buf.len() {
        t -= 1;
        buf[pos] = tmp[t];
        pos += 1;
    }
    pos
}

fn put_hex(buf: &mut [u8], mut pos: usize, v: u32) -> usize {
    // %x: no leading zeros (at least one digit).
    let mut started = false;
    let mut shift = 28i32;
    while shift >= 0 {
        let nib = (v >> shift) & 0xf;
        if nib != 0 || started || shift == 0 {
            started = true;
            if pos < buf.len() {
                buf[pos] = b'0' + nib as u8 + if nib >= 10 { b'a' - b'0' - 10 } else { 0 };
                pos += 1;
            }
        }
        shift -= 4;
    }
    pos
}

// ---------- gfx layer ----------
struct Gfx {
    sender: GifSender,
    display: Display,
    fb: Framebuffer,
    font: Font,
    atlas_addr: u32,
    cursor_addr: u32,
    screen_height: i32,
    lines: [[u8; TEXT_COLUMNS]; TEXT_LINES],
    line_lens: [usize; TEXT_LINES],
    line_bgs: [u32; TEXT_LINES],
}

impl Gfx {
    fn print_line(&mut self, line: usize, bg: u32, text: &str) {
        if line >= TEXT_LINES {
            return;
        }
        let row = &mut self.lines[line];
        let n = core::cmp::min(text.len(), TEXT_COLUMNS);
        row[..n].copy_from_slice(&text.as_bytes()[..n]);
        for b in &mut row[n..] {
            *b = 0;
        }
        self.line_lens[line] = n;
        self.line_bgs[line] = bg;
    }

    fn clear_lines(&mut self, first: usize, last: usize) {
        for line in first..=last.min(TEXT_LINES - 1) {
            self.line_lens[line] = 0;
            self.line_bgs[line] = GFX_BLACK;
        }
    }

    fn send_packet(&mut self, packet: &mut Packet) {
        self.display.clear_finish_flag();
        self.sender.send(packet);
        self.display.wait_finish_flag();
    }

    fn rect(packet: &mut Packet, x: i32, y: i32, w: i32, h: i32, color: u32) {
        let (r, g, b) = rgb(color);
        packet.fill_rect(x.max(0) as u32, y.max(0) as u32, w.max(0) as u32, h.max(0) as u32, r, g, b);
    }

    fn draw_frame(&mut self, app: &App) {
        // Rects packet: clear, square, guide frame.
        let mut packet = Packet::new();
        packet.setup_environment(&self.fb);
        Self::rect(&mut packet, 0, 0, SCREEN_WIDTH, self.screen_height, GFX_BLACK);
        // square
        Self::rect(
            &mut packet,
            app.square.x,
            app.square.y,
            app.square.size,
            app.square.size,
            if app.square.is_blue != 0 { GFX_BLUE } else { GFX_RED },
        );
        // settings guide frame (margin on)
        if app.settings.margin != 0 {
            let a = &app.area;
            let right = a.right + CURSOR_SIZE;
            let bottom = a.bottom + CURSOR_SIZE;
            Self::rect(&mut packet, a.left - 1, a.top - 1, right - a.left + 2, 1, GFX_GUIDE);
            Self::rect(&mut packet, a.left - 1, bottom, right - a.left + 2, 1, GFX_GUIDE);
            Self::rect(&mut packet, a.left - 1, a.top, 1, bottom - a.top, GFX_GUIDE);
            Self::rect(&mut packet, right, a.top, 1, bottom - a.top, GFX_GUIDE);
        }
        packet.finish();
        self.send_packet(&mut packet);

        // Text lines (one packet per line; <=44 chars fits).
        for i in 0..TEXT_LINES {
            let len = self.line_lens[i];
            if len == 0 {
                continue;
            }
            let bg = self.line_bgs[i];
            let text = core::str::from_utf8(&self.lines[i][..len]).unwrap_or("");
            let mut packet = Packet::new();
            if bg != GFX_BLACK {
                let y = TEXT_Y + (i as i32) * TEXT_LINE;
                Self::rect(&mut packet, TEXT_X - 1, y - 2, (len as i32) * 8 + 2, TEXT_LINE, bg);
            }
            packet.set_texture_psm32(self.atlas_addr, ATLAS_W, ATLAS_H);
            self.font.draw_string(&mut packet, TEXT_X as f32, (TEXT_Y + (i as i32) * TEXT_LINE) as f32, text, [255, 255, 255, 128], 0.8);
            packet.finish();
            self.send_packet(&mut packet);
        }

        // Menu (own packets, upstream draws it last before pointer).
        if app.menu.open != 0 {
            let m = &app.menu;
            let mut packet = Packet::new();
            Self::rect(&mut packet, m.x, m.y, MENU_WIDTH, MENU_HEIGHT, GFX_WHITE);
            Self::rect(&mut packet, m.x + 1, m.y + 1, MENU_WIDTH - 2, MENU_HEIGHT - 2, GFX_BLACK);
            let selected = square_nearest_size(app.square.size);
            for i in 0..MENU_ITEMS {
                let row_y = m.y + MENU_PAD + (i as i32) * MENU_ROW;
                if i as i32 == selected {
                    Self::rect(&mut packet, m.x + MENU_PAD, row_y, MENU_ITEM_W, MENU_ROW, GFX_SELECTED);
                } else if i as i32 == m.hover {
                    Self::rect(&mut packet, m.x + MENU_PAD, row_y, MENU_ITEM_W, MENU_ROW, GFX_HOVER);
                }
            }
            packet.finish();
            self.send_packet(&mut packet);
            for i in 0..MENU_ITEMS {
                let row_y = m.y + MENU_PAD + (i as i32) * MENU_ROW;
                let bg = if i as i32 == selected {
                    GFX_SELECTED
                } else if i as i32 == m.hover {
                    GFX_HOVER
                } else {
                    GFX_BLACK
                };
                let mut packet = Packet::new();
                let mut buf = [0u8; 16];
                let mut pos = put_str(&mut buf, 0, " ");
                pos = put_dec_padded(&mut buf, pos, SQUARE_SIZES[i as usize], 3);
                pos = put_str(&mut buf, pos, " ");
                let text = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                if bg != GFX_BLACK {
                    Self::rect(&mut packet, m.x + MENU_PAD, row_y, MENU_ITEM_W, MENU_ROW, bg);
                }
                packet.set_texture_psm32(self.atlas_addr, ATLAS_W, ATLAS_H);
                self.font.draw_string(&mut packet, (m.x + MENU_PAD) as f32, (row_y + (MENU_ROW - 8) / 2) as f32, text, [255, 255, 255, 128], 0.8);
                packet.finish();
                self.send_packet(&mut packet);
            }
        }

        // Pointer (only when a mouse is present; caller gates).
        if app.mouse_present {
            let mut packet = Packet::new();
            packet.set_texture_psm32(self.cursor_addr, 64, CURSOR_SIZE as u32);
            let cu = CURSOR_SIZE as f32 / 64.0;
            let verts = [
                Vertex::textured([128, 128, 128, 128], app.pointer_x as f32, app.pointer_y as f32, 0.0, 0.0),
                Vertex::textured([128, 128, 128, 128], (app.pointer_x + CURSOR_SIZE) as f32, app.pointer_y as f32, cu, 0.0),
                Vertex::textured([128, 128, 128, 128], app.pointer_x as f32, (app.pointer_y + CURSOR_SIZE) as f32, 0.0, 1.0),
                Vertex::textured([128, 128, 128, 128], (app.pointer_x + CURSOR_SIZE) as f32, (app.pointer_y + CURSOR_SIZE) as f32, cu, 1.0),
            ];
            packet.prim_triangle_strip(&verts, true);
            packet.finish();
            self.send_packet(&mut packet);
        }
    }
}

fn put_dec_padded(buf: &mut [u8], mut pos: usize, v: i32, width: usize) -> usize {
    // %3d: right-aligned in `width`, space padded.
    let mut tmp = [0u8; 12];
    let mut t = 0;
    let mut x = v.unsigned_abs();
    loop {
        tmp[t] = b'0' + (x % 10) as u8;
        t += 1;
        x /= 10;
        if x == 0 {
            break;
        }
    }
    let digits = t + if v < 0 { 1 } else { 0 };
    let mut pad = if width > digits { width - digits } else { 0 };
    while pad > 0 {
        if pos < buf.len() {
            buf[pos] = b' ';
            pos += 1;
        }
        pad -= 1;
    }
    if v < 0 && pos < buf.len() {
        buf[pos] = b'-';
        pos += 1;
    }
    while t > 0 {
        t -= 1;
        if pos < buf.len() {
            buf[pos] = tmp[t];
            pos += 1;
        }
    }
    pos
}

// ---------- input/state ----------
#[derive(Clone, Copy, Default)]
struct Area {
    left: i32,
    top: i32,
    right: i32,
    bottom: i32,
}

#[derive(Clone, Copy, Default)]
struct Input {
    x: i32,
    y: i32,
    wheel: i32,
    buttons: u32,
    pressed: u32,
    released: u32,
    hold: [i32; 3],
}

const SQUARE_SIZE: i32 = 64;
const SQUARE_MIN_SIZE: i32 = 2;
const SQUARE_MAX_SIZE: i32 = 128;
const SQUARE_SIZE_COUNT: usize = 7;
const SQUARE_SIZES: [i32; SQUARE_SIZE_COUNT] = [128, 64, 32, 16, 8, 4, 2];
const WHEEL_STEP: i32 = 4;
const CYCLE_FRAMES: i32 = 20;

#[derive(Clone, Copy)]
struct Square {
    x: i32,
    y: i32,
    size: i32,
    is_blue: i32,
    dragging: i32,
    grab_x: i32,
    grab_y: i32,
    right_down: i32,
    ignore_release: i32,
    cycle_direction: i32,
    old_x: i32,
    old_y: i32,
    old_size: i32,
}

fn square_nearest_size(size: i32) -> i32 {
    let mut best = 0i32;
    let mut best_distance = 1000i32;
    for (i, &s) in SQUARE_SIZES.iter().enumerate() {
        let distance = if size > s { size - s } else { s - size };
        if distance < best_distance {
            best = i as i32;
            best_distance = distance;
        }
    }
    best
}

impl Square {
    fn new() -> Self {
        let mut sq = Self {
            x: 0, y: 0, size: SQUARE_SIZE, is_blue: 0,
            dragging: 0, grab_x: 0, grab_y: 0, right_down: 0,
            ignore_release: 0, cycle_direction: 1,
            old_x: 0, old_y: 0, old_size: SQUARE_SIZE,
        };
        sq.go_to_center();
        sq.old_x = sq.x;
        sq.old_y = sq.y;
        sq.old_size = sq.size;
        sq
    }
    fn keep_inside_screen(&mut self, screen_height: i32) {
        self.x = clamp(self.x, 0, SCREEN_WIDTH - self.size);
        self.y = clamp(self.y, 0, screen_height - self.size);
    }
    fn go_to_center(&mut self) {
        self.x = (SCREEN_WIDTH - self.size) / 2;
        // screen_height threaded via reset paths below; center
        // uses the stored frame height from App at call sites by
        // re-clamping; initial center refined in main after gfx.
        self.y = (448 - self.size) / 2;
    }
    fn reset(&mut self, screen_height: i32) {
        self.size = SQUARE_SIZE;
        self.is_blue = 0;
        self.cancel();
        self.x = (SCREEN_WIDTH - self.size) / 2;
        self.y = (screen_height - self.size) / 2;
    }
    fn cancel(&mut self) {
        self.dragging = 0;
        self.right_down = 0;
        self.ignore_release = 0;
        self.cycle_direction = 1;
    }
    fn contains(&self, x: i32, y: i32) -> bool {
        x >= self.x && x < self.x + self.size && y >= self.y && y < self.y + self.size
    }
    fn is_busy(&self) -> bool {
        self.dragging != 0 || self.right_down != 0
    }
    fn set_size(&mut self, size: i32, screen_height: i32) {
        let center_x = self.x + self.size / 2;
        let center_y = self.y + self.size / 2;
        self.size = clamp(size, SQUARE_MIN_SIZE, SQUARE_MAX_SIZE);
        self.x = center_x - self.size / 2;
        self.y = center_y - self.size / 2;
        self.keep_inside_screen(screen_height);
    }
    fn double_click_button2(&mut self, screen_height: i32) {
        self.set_size(SQUARE_SIZE, screen_height);
        self.right_down = 1;
        self.ignore_release = 1;
        self.cycle_direction = 1;
    }
    fn update(&mut self, input: &Input, open_menu: &mut i32, screen_height: i32) -> bool {
        let on_square = self.contains(input.x, input.y);
        if input.pressed & BTN1 != 0 && on_square {
            self.is_blue = if self.is_blue != 0 { 0 } else { 1 };
            self.dragging = 1;
            self.grab_x = input.x - self.x;
            self.grab_y = input.y - self.y;
        }
        if input.buttons & BTN1 == 0 {
            self.dragging = 0;
        }
        if input.buttons & BTN1DBL != 0 && on_square {
            self.dragging = 0;
            self.x = (SCREEN_WIDTH - self.size) / 2;
            self.y = (screen_height - self.size) / 2;
        }
        if self.dragging != 0 {
            self.x = input.x - self.grab_x;
            self.y = input.y - self.grab_y;
        }
        if input.pressed & BTN2 != 0 && on_square {
            self.right_down = 1;
            self.ignore_release = 0;
            self.cycle_direction = 1;
        }
        if self.right_down != 0 {
            if input.buttons & BTN2 != 0
                && on_square
                && input.hold[1] >= LONG_PRESS_FRAMES
                && (input.hold[1] - LONG_PRESS_FRAMES) % CYCLE_FRAMES == 0
            {
                let mut item = square_nearest_size(self.size);
                if item + self.cycle_direction < 0 || item + self.cycle_direction >= SQUARE_SIZE_COUNT as i32 {
                    self.cycle_direction = -self.cycle_direction;
                }
                item = clamp(item + self.cycle_direction, 0, SQUARE_SIZE_COUNT as i32 - 1);
                self.set_size(SQUARE_SIZES[item as usize], screen_height);
            }
            if input.released & BTN2 != 0 {
                if self.ignore_release == 0 && input.hold[1] < LONG_PRESS_FRAMES {
                    *open_menu = 1;
                }
                self.right_down = 0;
                self.ignore_release = 0;
            }
        }
        if input.wheel != 0 && on_square && self.dragging == 0 && self.right_down == 0 {
            self.set_size(self.size + input.wheel * WHEEL_STEP, screen_height);
        }
        self.keep_inside_screen(screen_height);
        on_square
    }
}

const MENU_ITEMS: i32 = SQUARE_SIZE_COUNT as i32;
const MENU_PAD: i32 = 3;
const MENU_ROW: i32 = 12;
const MENU_ITEM_W: i32 = 40;
const MENU_WIDTH: i32 = MENU_ITEM_W + 2 * MENU_PAD;
const MENU_HEIGHT: i32 = MENU_ITEMS * MENU_ROW + 2 * MENU_PAD;

#[derive(Clone, Copy)]
struct Menu {
    open: i32,
    x: i32,
    y: i32,
    hover: i32,
    pointer_x: i32,
    pointer_y: i32,
    drawn: i32,
    old_x: i32,
    old_y: i32,
}

impl Menu {
    fn new() -> Self {
        Self { open: 0, x: 0, y: 0, hover: -1, pointer_x: 0, pointer_y: 0, drawn: 0, old_x: 0, old_y: 0 }
    }
    fn item_at(&self, x: i32, y: i32) -> i32 {
        let row = y - self.y - MENU_PAD;
        if x < self.x + MENU_PAD || x >= self.x + MENU_PAD + MENU_ITEM_W || row < 0 || row >= MENU_ITEMS * MENU_ROW {
            return -1;
        }
        row / MENU_ROW
    }
    fn is_inside(&self, x: i32, y: i32) -> bool {
        x >= self.x && x < self.x + MENU_WIDTH && y >= self.y && y < self.y + MENU_HEIGHT
    }
    fn open_at(&mut self, pointer_x: i32, pointer_y: i32, screen_height: i32) {
        self.open = 1;
        self.x = clamp(pointer_x, 0, SCREEN_WIDTH - MENU_WIDTH);
        self.y = clamp(pointer_y, 0, screen_height - MENU_HEIGHT);
        self.hover = self.item_at(pointer_x, pointer_y);
        self.pointer_x = pointer_x;
        self.pointer_y = pointer_y;
    }
    fn close(&mut self) {
        self.open = 0;
        self.hover = -1;
    }
    fn is_open(&self) -> bool {
        self.open != 0
    }
    fn update(&mut self, input: &Input) -> Option<i32> {
        if input.x != self.pointer_x || input.y != self.pointer_y {
            self.hover = self.item_at(input.x, input.y);
            self.pointer_x = input.x;
            self.pointer_y = input.y;
        }
        if input.wheel != 0 {
            if self.hover < 0 {
                self.hover = if input.wheel > 0 { input.wheel } else { -1 };
            }
            self.hover = clamp(self.hover - input.wheel, 0, MENU_ITEMS - 1);
        }
        if input.pressed & (BTN1 | BTN2) != 0 {
            if !self.is_inside(input.x, input.y) {
                self.close();
            } else if input.pressed & BTN1 != 0 && self.hover >= 0 {
                let size = SQUARE_SIZES[self.hover as usize];
                self.close();
                return Some(size);
            }
        }
        None
    }
}

const SETTINGS_COUNT: usize = 4;
const SETTINGS_FIRST_LINE: usize = 9;
const DEFAULT_ACCEL_TENTHS: i32 = 10;
const DEFAULT_THRESHOLD: u32 = 65536;
const DEFAULT_DOUBLE_CLICK: u32 = 500;
const ACCEL_MIN_TENTHS: i32 = 5;
const ACCEL_MAX_TENTHS: i32 = 40;
const DOUBLE_CLICK_MIN: i32 = 100;
const DOUBLE_CLICK_MAX: i32 = 1000;
const DOUBLE_CLICK_STEP: i32 = 100;
const MARGIN: i32 = 32;
const THRESHOLDS: [u32; 7] = [1, 2, 4, 8, 16, 32, DEFAULT_THRESHOLD];

#[derive(Clone, Copy)]
struct Settings {
    accel_tenths: i32,
    threshold: u32,
    double_click_time: u32,
    boundary_width: i32,
    boundary_height: i32,
    margin: i32,
    hover: i32,
    guide_drawn: i32,
    erase_guide: i32,
}

impl Settings {
    fn new() -> Self {
        Self {
            accel_tenths: 0, threshold: 0, double_click_time: 0,
            boundary_width: 0, boundary_height: 0, margin: 0,
            hover: -1, guide_drawn: 0, erase_guide: 0,
        }
    }
    fn make_area(&self, with_margin: bool, screen_height: i32) -> Area {
        let margin = if with_margin { MARGIN } else { 0 };
        Area {
            left: margin,
            top: margin,
            right: SCREEN_WIDTH - margin - CURSOR_SIZE,
            bottom: screen_height - margin - CURSOR_SIZE,
        }
    }
    fn read_driver(&mut self, mouse: &mut Mouse) {
        if let Ok(a) = mouse.get_accel() {
            self.accel_tenths = (a * 10.0 + 0.5) as i32;
        }
        if let Ok(t) = mouse.get_thres() {
            self.threshold = t;
        }
        if let Ok(d) = mouse.get_dbl_click_time() {
            self.double_click_time = d;
        }
        if let Ok((min_x, max_x, min_y, max_y)) = mouse.get_boundary() {
            self.boundary_width = (max_x - min_x) / POINTER_SLOWDOWN + CURSOR_SIZE;
            self.boundary_height = (max_y - min_y) / POINTER_SLOWDOWN + CURSOR_SIZE;
        }
    }
    fn write_boundary(&mut self, mouse: &mut Mouse, area: &mut Area, screen_height: i32) {
        *area = self.make_area(self.margin != 0, screen_height);
        let _ = mouse.set_boundary(
            0,
            (area.right - area.left) * POINTER_SLOWDOWN,
            0,
            (area.bottom - area.top) * POINTER_SLOWDOWN,
        );
    }
    fn reset(&mut self, mouse: &mut Mouse, area: &mut Area, screen_height: i32) {
        self.margin = 0;
        self.hover = -1;
        let _ = mouse.set_accel(DEFAULT_ACCEL_TENTHS as f32 / 10.0);
        let _ = mouse.set_thres(DEFAULT_THRESHOLD);
        let _ = mouse.set_dbl_click_time(DEFAULT_DOUBLE_CLICK);
        self.write_boundary(mouse, area, screen_height);
        if self.guide_drawn != 0 {
            self.erase_guide = 1;
        }
        self.read_driver(mouse);
    }
    fn format_setting(&self, index: usize, buf: &mut [u8; 48]) -> usize {
        let mut pos = 0usize;
        match index {
            0 => {
                pos = put_str(buf, pos, "Acceleration: ");
                pos = put_dec(buf, pos, self.accel_tenths / 10);
                pos = put_str(buf, pos, ".");
                pos = put_dec(buf, pos, self.accel_tenths % 10);
            }
            1 => {
                if self.threshold >= DEFAULT_THRESHOLD {
                    pos = put_str(buf, pos, "Threshold: off");
                } else {
                    pos = put_str(buf, pos, "Threshold: ");
                    pos = put_dec(buf, pos, self.threshold as i32);
                }
            }
            2 => {
                pos = put_str(buf, pos, "Double click time: ");
                pos = put_dec(buf, pos, self.double_click_time as i32);
                pos = put_str(buf, pos, " ms");
            }
            _ => {
                pos = put_str(buf, pos, "Boundary: ");
                pos = put_dec(buf, pos, self.boundary_width);
                pos = put_str(buf, pos, "x");
                pos = put_dec(buf, pos, self.boundary_height);
            }
        }
        pos
    }
    fn setting_at(&self, x: i32, y: i32) -> i32 {
        let mut text = [0u8; 48];
        for i in 0..SETTINGS_COUNT {
            let len = self.format_setting(i, &mut text);
            let line_y = TEXT_Y + ((SETTINGS_FIRST_LINE + i) as i32) * TEXT_LINE;
            if x >= TEXT_X && x < TEXT_X + (len as i32) * 8 && y >= line_y - 2 && y < line_y + TEXT_LINE - 2 {
                return i as i32;
            }
        }
        -1
    }
    fn change(&mut self, mouse: &mut Mouse, index: i32, direction: i32, area: &mut Area, area_changed: &mut i32, screen_height: i32) {
        match index {
            0 => {
                let v = clamp(self.accel_tenths + direction * 5, ACCEL_MIN_TENTHS, ACCEL_MAX_TENTHS);
                let _ = mouse.set_accel(v as f32 / 10.0);
            }
            1 => {
                let mut nearest = 0usize;
                let mut best = u32::MAX;
                for (i, &t) in THRESHOLDS.iter().enumerate() {
                    let distance = if self.threshold > t { self.threshold - t } else { t - self.threshold };
                    if distance < best {
                        best = distance;
                        nearest = i;
                    }
                }
                let idx = clamp(nearest as i32 + direction, 0, THRESHOLDS.len() as i32 - 1);
                let _ = mouse.set_thres(THRESHOLDS[idx as usize]);
            }
            2 => {
                let v = clamp(self.double_click_time as i32 + direction * DOUBLE_CLICK_STEP, DOUBLE_CLICK_MIN, DOUBLE_CLICK_MAX);
                let _ = mouse.set_dbl_click_time(v as u32);
            }
            _ => {
                self.margin = if direction > 0 { 1 } else { 0 };
                self.write_boundary(mouse, area, screen_height);
                *area_changed = 1;
                if self.guide_drawn != 0 && self.margin == 0 {
                    self.erase_guide = 1;
                }
            }
        }
        self.read_driver(mouse);
    }
    fn update(&mut self, mouse: &mut Mouse, input: &Input, active: bool, area: &mut Area, area_changed: &mut i32, screen_height: i32) -> bool {
        let index = if active { self.setting_at(input.x, input.y) } else { -1 };
        self.hover = index;
        if index < 0 {
            return false;
        }
        let mut direction = 0;
        if input.wheel > 0 {
            direction = 1;
        } else if input.wheel < 0 {
            direction = -1;
        }
        if input.pressed & BTN1 != 0 {
            direction = 1;
        }
        if input.pressed & BTN2 != 0 {
            direction = -1;
        }
        if direction != 0 {
            let mut steps = if input.wheel != 0 && input.pressed & (BTN1 | BTN2) == 0 {
                clamp(input.wheel * direction, 1, 5)
            } else {
                1
            };
            while steps > 0 {
                self.change(mouse, index, direction, area, area_changed, screen_height);
                steps -= 1;
            }
        }
        true
    }
}

struct App {
    mode: u32,
    pointer_x: i32,
    pointer_y: i32,
    old_x: i32,
    old_y: i32,
    rest_x: i32,
    rest_y: i32,
    wheel_total: i32,
    last_double_click: &'static str,
    area: Area,
    square: Square,
    menu: Menu,
    settings: Settings,
    mouse_present: bool,
}

impl App {
    fn set_driver_position(&self, mouse: &mut Mouse) {
        if self.mode == READMODE_ABS {
            let _ = mouse.set_position(
                (self.pointer_x - self.area.left) * POINTER_SLOWDOWN,
                (self.pointer_y - self.area.top) * POINTER_SLOWDOWN,
            );
        }
    }
    fn move_pointer(&mut self, mouse: &mut Mouse, x: i32, y: i32) {
        self.pointer_x = clamp(x, self.area.left, self.area.right);
        self.pointer_y = clamp(y, self.area.top, self.area.bottom);
        self.rest_x = 0;
        self.rest_y = 0;
        self.set_driver_position(mouse);
    }
    fn change_read_mode(&mut self, mouse: &mut Mouse) {
        self.mode = if mouse.get_read_mode().unwrap_or(READMODE_ABS) == READMODE_ABS {
            READMODE_DIFF
        } else {
            READMODE_ABS
        };
        let _ = mouse.set_read_mode(self.mode);
        let (x, y) = (self.pointer_x, self.pointer_y);
        self.move_pointer(mouse, x, y);
    }
    fn reset_all(&mut self, mouse: &mut Mouse, screen_height: i32) {
        let _ = mouse.reset();
        self.mode = READMODE_ABS;
        let _ = mouse.set_read_mode(self.mode);
        self.settings.reset(mouse, &mut self.area, screen_height);
        let (x, y) = (SCREEN_WIDTH / 2, screen_height / 2);
        self.move_pointer(mouse, x, y);
        self.wheel_total = 0;
        self.last_double_click = "none";
        self.square.reset(screen_height);
        self.menu.close();
    }
    fn update_pointer(&mut self, data: &MouseData) {
        if self.mode == READMODE_ABS {
            self.pointer_x = self.area.left + data.x / POINTER_SLOWDOWN;
            self.pointer_y = self.area.top + data.y / POINTER_SLOWDOWN;
        } else {
            self.rest_x += data.x;
            self.rest_y += data.y;
            let step_x = self.rest_x / POINTER_SLOWDOWN;
            let step_y = self.rest_y / POINTER_SLOWDOWN;
            self.rest_x -= step_x * POINTER_SLOWDOWN;
            self.rest_y -= step_y * POINTER_SLOWDOWN;
            self.pointer_x += step_x;
            self.pointer_y += step_y;
        }
        self.pointer_x = clamp(self.pointer_x, self.area.left, self.area.right);
        self.pointer_y = clamp(self.pointer_y, self.area.top, self.area.bottom);
    }
}

fn make_input(app: &App, data: &MouseData, previous_buttons: &mut u32, held_frames: &mut [i32; 3]) -> Input {
    let down = data.buttons & 0xff;
    let mut input = Input {
        x: app.pointer_x,
        y: app.pointer_y,
        wheel: data.wheel,
        buttons: data.buttons,
        pressed: down & !*previous_buttons & 0x7,
        released: *previous_buttons & !down & 0x7,
        hold: [0; 3],
    };
    for i in 0..3 {
        if down & (1 << i) != 0 {
            held_frames[i] += 1;
        }
        input.hold[i] = held_frames[i];
        if input.released & (1 << i) != 0 {
            held_frames[i] = 0;
        }
    }
    *previous_buttons = down;
    input
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[mouse] start");
    let _ = prussia_sif::rpc::init();

    for (tag, bytes) in [
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("ps2mouse", include_bytes!("../../assets/mouse-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[mouse] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[mouse] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let mut mouse = match Mouse::init() {
        Ok(m) => m,
        Err(e) => {
            let _ = writeln!(out, "[mouse] PS2MouseInit failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };
    let version = mouse.get_version().unwrap_or(0);

    // gfx_init: 640 x (448 NTSC / 512 PAL).
    let mode = VideoMode::for_console();
    let screen_height: i32 = if mode == VideoMode::PAL { 512 } else { 448 };
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };
    let fb_addr = match vram_allocate(SCREEN_WIDTH as u32, screen_height as u32, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => prussia_kernel::exit(3),
    };
    let fb = Framebuffer {
        address: fb_addr,
        width: SCREEN_WIDTH as u32,
        height: screen_height as u32,
        psm: Psm::Ps32,
    };
    let display = Display::init(fb, mode);
    let io = match prussia_fileio::FileIo::init() {
        Ok(io) => io,
        Err(e) => {
            let _ = writeln!(out, "[mouse] fileio init failed: {:?}", e);
            prussia_kernel::exit(4);
        }
    };
    let mut font = match Font::load_system(&io) {
        Ok(f) => f,
        Err(e) => {
            let _ = writeln!(out, "[mouse] KROM load failed: {:?}", e);
            prussia_kernel::exit(5);
        }
    };
    let atlas_addr = match vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(a) => a,
        None => prussia_kernel::exit(6),
    };
    font.upload(&mut sender, atlas_addr);
    let cursor_addr = match vram_allocate(64, CURSOR_SIZE as u32, Psm::Ps32, 512) {
        Some(a) => a,
        None => prussia_kernel::exit(7),
    };
    // cursor.raw is 16x16 RGBA bytes; upload as PSM32 words
    // into the 64-wide texture buffer (upstream texbuf).
    {
        static CURSOR_RAW: &[u8] = include_bytes!("../../assets/cursor.raw");
        static mut CURSOR_WORDS: [u32; 256] = [0; 256];
        let words = unsafe { &mut *core::ptr::addr_of_mut!(CURSOR_WORDS) };
        let dst = unsafe { core::slice::from_raw_parts_mut(words.as_mut_ptr() as *mut u8, CURSOR_RAW.len()) };
        dst.copy_from_slice(CURSOR_RAW);
        let words_static: &'static [u32] = unsafe { &*core::ptr::addr_of!(CURSOR_WORDS) };
        sender.send_texture_psm32(words_static, CURSOR_SIZE as u32, CURSOR_SIZE as u32, cursor_addr, 64);
    }
    let mut gfx = Gfx {
        sender,
        display,
        fb,
        font,
        atlas_addr,
        cursor_addr,
        screen_height,
        lines: [[0; TEXT_COLUMNS]; TEXT_LINES],
        line_lens: [0; TEXT_LINES],
        line_bgs: [GFX_BLACK; TEXT_LINES],
    };

    let mut app = App {
        mode: READMODE_ABS,
        pointer_x: SCREEN_WIDTH / 2,
        pointer_y: screen_height / 2,
        old_x: SCREEN_WIDTH / 2,
        old_y: screen_height / 2,
        rest_x: 0,
        rest_y: 0,
        wheel_total: 0,
        last_double_click: "none",
        area: Area::default(),
        square: Square::new(),
        menu: Menu::new(),
        settings: Settings::new(),
        mouse_present: false,
    };
    // square_init center uses screen_height (fix the 448 guess).
    app.square.y = (screen_height - app.square.size) / 2;
    app.square.old_y = app.square.y;
    app.settings.reset(&mut mouse, &mut app.area, screen_height);
    let _ = mouse.set_read_mode(app.mode);
    app.set_driver_position(&mut mouse);

    let mut previous_buttons: u32 = 0;
    let mut held_frames = [0i32; 3];
    let mut data = MouseData::default();

    for _frame in 0..FRAMES {
        gfx.display.wait_vsync();
        let mice = mouse.enum_devices().unwrap_or(0);
        if mice == 0 && app.mouse_present {
            app.mouse_present = false;
            app.square.cancel();
            app.menu.close();
            app.settings.hover = -1;
            data = MouseData::default();
        } else if mice != 0 && !app.mouse_present {
            app.mouse_present = true;
            let (x, y) = (app.pointer_x, app.pointer_y);
            app.move_pointer(&mut mouse, x, y);
            previous_buttons = 0;
            held_frames = [0; 3];
        }

        if app.mouse_present {
            match mouse.read() {
                Ok(mut d) => {
                    if d.buttons & 0x7 & !previous_buttons & BTN3 != 0 {
                        app.change_read_mode(&mut mouse);
                        // Data belongs to the old mode: re-anchor.
                        if app.mode == READMODE_DIFF {
                            d.x = 0;
                            d.y = 0;
                        } else {
                            d.x = (app.pointer_x - app.area.left) * POINTER_SLOWDOWN;
                            d.y = (app.pointer_y - app.area.top) * POINTER_SLOWDOWN;
                        }
                    }
                    app.update_pointer(&d);
                    app.wheel_total += d.wheel;
                    let input = make_input(&app, &d, &mut previous_buttons, &mut held_frames);
                    data = d;
                    if data.buttons & BTN3DBL != 0 {
                        app.reset_all(&mut mouse, screen_height);
                    } else {
                        // handle_input
                        let mut consumed = false;
                        let mut open_menu = 0i32;
                        let mut area_changed = 0i32;
                        let on_square = app.square.contains(input.x, input.y);
                        let settings_active = !app.menu.is_open() && !app.square.is_busy() && !on_square;
                        if input.buttons & BTN2DBL != 0 && on_square {
                            app.menu.close();
                            app.square.double_click_button2(screen_height);
                            consumed = true;
                        } else if app.menu.is_open() {
                            if let Some(size) = app.menu.update(&input) {
                                app.square.set_size(size, screen_height);
                            }
                            consumed = true;
                        } else {
                            consumed = app.settings.update(&mut mouse, &input, settings_active, &mut app.area, &mut area_changed, screen_height);
                            if !consumed {
                                consumed = app.square.update(&input, &mut open_menu, screen_height);
                                if open_menu != 0 {
                                    app.menu.open_at(input.x, input.y, screen_height);
                                }
                            }
                        }
                        if area_changed != 0 {
                            let (x, y) = (app.pointer_x, app.pointer_y);
                            app.move_pointer(&mut mouse, x, y);
                        }
                        if !consumed && input.pressed & BTN2 != 0 {
                            let (x, y) = (SCREEN_WIDTH / 2, screen_height / 2);
                            app.move_pointer(&mut mouse, x, y);
                        }
                    }
                    if data.buttons & BTN1DBL != 0 {
                        app.last_double_click = "button 1";
                    }
                    if data.buttons & BTN2DBL != 0 {
                        app.last_double_click = "button 2";
                    }
                    if data.buttons & BTN3DBL != 0 {
                        app.last_double_click = "button 3";
                    }
                }
                Err(_) => {
                    // Upstream prints to LINE_ERROR and continues
                    // (skips the rest of the frame).
                    gfx.print_line(1, GFX_BLACK, "PS2MouseRead failed");
                    continue;
                }
            }
        }

        // draw_text (upstream lines)
        {
            let mut buf = [0u8; 64];
            let mut pos = put_str(&mut buf, 0, "PS2 USB mouse sample (driver 0x");
            pos = put_hex(&mut buf, pos, version);
            pos = put_str(&mut buf, pos, ")");
            let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
            gfx.print_line(0, GFX_BLACK, t);
            let mut buf = [0u8; 64];
            let mut pos = put_str(&mut buf, 0, "Mice connected: ");
            pos = put_dec(&mut buf, pos, mice as i32);
            let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
            gfx.print_line(2, GFX_BLACK, t);
            if !app.mouse_present {
                gfx.print_line(1, GFX_BLACK, "");
                gfx.print_line(3, GFX_BLACK, "Waiting for a USB mouse...");
                gfx.clear_lines(4, TEXT_LINES - 1);
            } else {
                gfx.print_line(1, GFX_BLACK, "");
                let mode_s = if mouse.get_read_mode().unwrap_or(READMODE_ABS) == READMODE_ABS { "absolute" } else { "difference" };
                let mut buf = [0u8; 64];
                let mut pos = put_str(&mut buf, 0, "Read mode: ");
                pos = put_str(&mut buf, pos, mode_s);
                let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                gfx.print_line(3, GFX_BLACK, &t);
                let mut buf = [0u8; 64];
                let mut pos = put_str(&mut buf, 0, "Pointer: x=");
                pos = put_dec(&mut buf, pos, app.pointer_x);
                pos = put_str(&mut buf, pos, " y=");
                pos = put_dec(&mut buf, pos, app.pointer_y);
                let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                gfx.print_line(4, GFX_BLACK, &t);
                let mut buf = [0u8; 64];
                let mut pos = put_str(&mut buf, 0, "Wheel: ");
                pos = put_dec(&mut buf, pos, app.wheel_total);
                let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                gfx.print_line(5, GFX_BLACK, &t);
                let st = |b: u32, btn: u32| if b & btn != 0 { "down" } else { "up" };
                let mut buf = [0u8; 96];
                let mut pos = put_str(&mut buf, 0, "Buttons: 1=");
                pos = put_str(&mut buf, pos, st(data.buttons, BTN1));
                pos = put_str(&mut buf, pos, " 2=");
                pos = put_str(&mut buf, pos, st(data.buttons, BTN2));
                pos = put_str(&mut buf, pos, " 3=");
                pos = put_str(&mut buf, pos, st(data.buttons, BTN3));
                let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                gfx.print_line(6, GFX_BLACK, &t);
                let mut buf = [0u8; 64];
                let mut pos = put_str(&mut buf, 0, "Last double click: ");
                pos = put_str(&mut buf, pos, app.last_double_click);
                let t = core::str::from_utf8(&buf[..pos]).unwrap_or("");
                gfx.print_line(7, GFX_BLACK, &t);
                // settings_print
                for i in 0..SETTINGS_COUNT {
                    let mut text = [0u8; 48];
                    let len = app.settings.format_setting(i, &mut text);
                    let bg = if i as i32 == app.settings.hover { GFX_HOVER } else { GFX_BLACK };
                    let t = core::str::from_utf8(&text[..len]).unwrap_or("");
                    gfx.print_line(SETTINGS_FIRST_LINE + i, bg, &t);
                }
                gfx.print_line(29, GFX_BLACK, "Button 1: color; hold: drag; twice: home");
                gfx.print_line(30, GFX_BLACK, "Button 2: size menu; hold: cycle; twice: 64");
                gfx.print_line(31, GFX_BLACK, "Button 2 elsewhere: center the pointer");
                gfx.print_line(32, GFX_BLACK, "Wheel on the square: change its size");
                gfx.print_line(33, GFX_BLACK, "Wheel on a setting: change it");
                gfx.print_line(34, GFX_BLACK, "Button 3: read mode; twice: reset all");
            }
        }

        gfx.draw_frame(&app);
        app.old_x = app.pointer_x;
        app.old_y = app.pointer_y;
    }

    let _ = writeln!(out, "[mouse] OK");
    prussia_kernel::exit(0);
}
