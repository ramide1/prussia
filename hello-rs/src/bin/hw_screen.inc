// Shared on-screen console for the hw_* hardware-baseline samples.
// Included from each hw_* binary (not a binary of its own: .inc suffix).
// Lines go to EEOut (PCSX2), to the GS screen (real hardware) and to a
// static log buffer that hw_usb can flush to mass: when storage works.

use core::fmt::{self, Write as _};

use prussia_gs::display::{vram_allocate, Framebuffer, Psm, VideoMode, ALIGN_PAGE_WORDS};
use prussia_gs::font::{Font, ATLAS_H, ATLAS_W};
use prussia_gs::{Display, GifSender, Packet};

const SCREEN_LINES: usize = 32;
const SCREEN_SHOWN: usize = 28;
const LINE_CAP: usize = 72;
const LOG_CAP: usize = 16384;

static mut HW_LOG_DATA: [u8; LOG_CAP] = [0; LOG_CAP];
static mut HW_LOG_LEN: usize = 0;

fn hw_log_append(s: &str) {
    let data = unsafe { &mut *core::ptr::addr_of_mut!(HW_LOG_DATA) };
    let lenp = unsafe { &mut *core::ptr::addr_of_mut!(HW_LOG_LEN) };
    for b in s.bytes() {
        if *lenp < LOG_CAP {
            data[*lenp] = b;
            *lenp += 1;
        }
    }
    if *lenp < LOG_CAP {
        data[*lenp] = b'\n';
        *lenp += 1;
    }
}

fn hw_log_data() -> &'static [u8] {
    let len = unsafe { *core::ptr::addr_of!(HW_LOG_LEN) };
    let data = unsafe { &*core::ptr::addr_of!(HW_LOG_DATA) };
    &data[..len]
}

struct LineBuf {
    buf: [u8; LINE_CAP],
    len: usize,
}

impl LineBuf {
    fn new() -> Self {
        Self { buf: [0; LINE_CAP], len: 0 }
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("<bad>")
    }
}

impl fmt::Write for LineBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if self.len < LINE_CAP {
                self.buf[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}

/// GS text console for hardware samples (EEOut is invisible on a real PS2).
struct Screen {
    sender: Option<GifSender>,
    display: Option<Display>,
    atlas: u32,
    ready: bool,
    lines: [[u8; LINE_CAP]; SCREEN_LINES],
    line_len: [u8; SCREEN_LINES],
    line_total: usize,
}

impl Screen {
    fn new(title: &str) -> Self {
        let mut me = Self {
            sender: None,
            display: None,
            atlas: 0,
            ready: false,
            lines: [[0; LINE_CAP]; SCREEN_LINES],
            line_len: [0; SCREEN_LINES],
            line_total: 0,
        };
        let Some(mut sender) = GifSender::new() else {
            me.say("GS: NO DMA CHANNELS");
            return me;
        };
        let (Some(atlas), Some(fb_addr)) = (
            vram_allocate(ATLAS_W, ATLAS_H, Psm::Ps32, ALIGN_PAGE_WORDS),
            vram_allocate(512, 512, Psm::Ps32, ALIGN_PAGE_WORDS),
        ) else {
            me.say("GS: VRAM ALLOC FAILED");
            return me;
        };
        let fb = Framebuffer {
            address: fb_addr,
            width: 512,
            height: 512,
            psm: Psm::Ps32,
        };
        me.atlas = atlas;
        let video_mode = VideoMode::for_console();
        me.display = Some(Display::init(fb, video_mode));
        let mut packet = Packet::new();
        packet.setup_environment(&fb);
        packet.finish();
        sender.send(&mut packet);
        me.sender = Some(sender);

        match prussia_fileio::FileIo::init() {
            Ok(io) => match Font::load_system(&io) {
                Ok(mut font) => {
                    if let Some(sender) = me.sender.as_mut() {
                        font.upload(sender, atlas);
                    }
                    me.ready = true;
                }
                Err(e) => {
                    me.sayf(format_args!("FONT LOAD ERR {:?}", e));
                }
            },
            Err(e) => {
                me.sayf(format_args!("FILEIO FOR FONT ERR {:?}", e));
            }
        }
        me.say(title);
        me.sayf(format_args!(
            "VIDEO MODE {} (AUTO)",
            match video_mode {
                VideoMode::Pal => "PAL",
                VideoMode::Ntsc => "NTSC",
            }
        ));
        me
    }

    fn say(&mut self, s: &str) {
        let mut lb = LineBuf::new();
        let _ = lb.write_str(s);
        self.push_line(lb.as_str());
    }

    fn sayf(&mut self, args: fmt::Arguments<'_>) {
        let mut lb = LineBuf::new();
        let _ = lb.write_fmt(args);
        self.push_line(lb.as_str());
    }

    fn push_line(&mut self, s: &str) {
        let _ = writeln!(prussia_debug::EEOut, "{}", s);
        hw_log_append(s);
        if !self.ready {
            return;
        }
        let idx = self.line_total % SCREEN_LINES;
        let bytes = s.as_bytes();
        let n = core::cmp::min(bytes.len(), LINE_CAP);
        self.lines[idx].fill(0);
        self.lines[idx][..n].copy_from_slice(&bytes[..n]);
        self.line_len[idx] = n as u8;
        self.line_total += 1;
        self.redraw();
    }

    fn redraw(&mut self) {
        if !self.ready {
            return;
        }
        let font = Font { atlas_vram: self.atlas };
        let shown = core::cmp::min(self.line_total, SCREEN_SHOWN);
        let start = self.line_total - shown;
        if let Some(sender) = self.sender.as_mut() {
            let mut packet = Packet::new();
            packet.fill_rect(0, 0, 512, 512, 8, 12, 30);
            packet.set_texture_psm32(self.atlas, ATLAS_W, ATLAS_H);
            for i in 0..shown {
                let idx = (start + i) % SCREEN_LINES;
                let len = self.line_len[idx] as usize;
                let s = core::str::from_utf8(&self.lines[idx][..len]).unwrap_or("");
                let color = if s.contains("ERR") || s.contains("FAIL") {
                    [255, 190, 90, 128]
                } else {
                    [255, 255, 255, 128]
                };
                font.draw_string(&mut packet, 14.0, 10.0 + (i as f32) * 17.0, s, color, 1.0);
            }
            packet.finish();
            sender.send(&mut packet);
        }
        if let Some(display) = self.display.as_ref() {
            display.wait_vsync();
        }
    }

    fn wait_vsync(&self) {
        if let Some(display) = self.display.as_ref() {
            display.wait_vsync();
        }
    }

    /// Final state for hardware samples: keep the last screen up forever
    /// (reset the console to leave). EEOut-only environments still log.
    fn park(&mut self) -> ! {
        self.say("DONE - RESET CONSOLE TO EXIT");
        loop {
            if self.display.is_some() {
                self.wait_vsync();
            } else {
                core::hint::spin_loop();
            }
        }
    }
}

fn hw_delay_ms(ms: i32) {
    if ms > 0 {
        let _ = prussia_kernel::timers::delay_thread(ms * 1000);
    }
}

fn load_irx(screen: &mut Screen, tag: &str, bytes: &[u8]) -> bool {
    match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
        Ok((r, m)) => {
            screen.sayf(format_args!("LOAD {} OK r={} m={}", tag, r, m));
            true
        }
        Err(e) => {
            screen.sayf(format_args!("LOAD {} ERR {:?}", tag, e));
            false
        }
    }
}
