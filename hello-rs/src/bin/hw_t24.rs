//! Discriminator after HW_T22/T23 (all black on HW while the
//! ps2sdk vu1 oracle renders on the same converter):
//! P1: Display::init FIRST (no interrupts enabled, no
//! fileio, sender created after init) + green GIF fill.
//! P2: manual upstream sequence with SMODE1/SMODE2 written
//! directly (no SetGsCrt syscall) + blue fill.
//! Markers flushed to mc0:/T24.TXT at the end (needs IRQs
//! for SIF, enabled only in P3). No watchdog thread (needs
//! IRQs); all waits are bounded busy polls.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

use core::fmt::Write as _;

extern crate panic_halt;

use prussia_fileio::{FileIo, O_CREAT, O_RDWR, O_TRUNC};
use prussia_gs::display::{vram_allocate, Framebuffer, VideoMode, Psm, ALIGN_PAGE_WORDS};
use prussia_gs::regs;
use prussia_gs::{Display, GifSender, Packet};

static mut LOG_BUF: [u8; 4096] = [0; 4096];
static mut LOG_LEN: usize = 0;

fn mark(s: &str) {
    let _ = writeln!(prussia_debug::EEOut, "[hw_t24] {}", s);
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(LOG_BUF) };
    let lenp = unsafe { &mut *core::ptr::addr_of_mut!(LOG_LEN) };
    for b in s.bytes() {
        if *lenp < buf.len() {
            buf[*lenp] = b;
            *lenp += 1;
        }
    }
    if *lenp < buf.len() {
        buf[*lenp] = b'\n';
        *lenp += 1;
    }
}

fn delay_ms(ms: u32) {
    let start = prussia_kernel::timers::cpu_ticks();
    let target = ms.wrapping_mul(147_456);
    while prussia_kernel::timers::cpu_ticks().wrapping_sub(start) < target {}
}

fn wait_finish_bounded() -> bool {
    let start = prussia_kernel::timers::cpu_ticks();
    loop {
        if regs::read_reg(regs::REG_CSR) & 2 != 0 {
            return true;
        }
        if prussia_kernel::timers::cpu_ticks().wrapping_sub(start) > 294_912_000 {
            return false;
        }
    }
}

/// GS_SET_SMODE1 for the NTSC row of upstream's
/// `smode1_values` table: GS_SET_SMODE1(4,32,1,0,2,0,1,1,
/// 0,0,4,0,0,0,0,0,1,1,1,1,0).
const SMODE1_NTSC: u64 = (4 << 0)
    | (32 << 3)
    | (1 << 10)
    | (0 << 12)
    | (2 << 13)
    | (0 << 15)
    | (1 << 16)
    | (1 << 17)
    | (0 << 18)
    | (0 << 19)
    | (4 << 21)
    | (0 << 25)
    | (0 << 26)
    | (0 << 27)
    | (0 << 28)
    | (0 << 29)
    | (1 << 30)
    | (1 << 32)
    | (1 << 33)
    | (1 << 34)
    | (0 << 36);

#[no_mangle]
fn main() -> ! {
    // NOTE: interrupts deliberately NOT enabled yet, and no
    // FileIo init: P1 isolates Display::init from both.
    mark("entry irq-off");

    let fb = match vram_allocate(640, 512, Psm::Ps32, ALIGN_PAGE_WORDS) {
        Some(address) => Framebuffer {
            address,
            width: 640,
            height: 512,
            psm: Psm::Ps32,
        },
        None => prussia_kernel::exit(3),
    };

    // Phase 1: Display::init first, sender after.
    let display = Display::init(fb, VideoMode::NTSC);
    mark("p1 init done");
    let mut sender = match GifSender::new() {
        Some(s) => s,
        None => prussia_kernel::exit(2),
    };
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 512, 0, 255, 0);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p1 fill finish ok" } else { "p1 fill TIMEOUT" });
    delay_ms(4000);

    // Phase 2: manual upstream sequence, SMODE1/2 by hand,
    // no SetGsCrt syscall. Blue fill.
    regs::write_reg(regs::REG_CSR, 1 << 9);
    regs::write_reg(regs::REG_CSR, 0);
    prussia_kernel::gs_put_imr(0x7700);
    unsafe { core::arch::asm!("sync", options(nostack, nomem)) };
    regs::write_reg(0x1200_0010, SMODE1_NTSC);
    regs::write_reg(0x1200_0020, 1); // SMODE2: INT=1 FFMD=0 DPMS=0
    regs::write_reg(regs::REG_DISPLAY1, regs::set_display(652, 50, 3, 0, 2559, 511));
    regs::write_reg(regs::REG_DISPLAY2, regs::set_display(652, 50, 3, 0, 2559, 510));
    regs::write_reg(regs::REG_BGCOLOR, regs::set_bgcolor(0, 0, 0));
    let fbp = (fb.address >> 11) as u64;
    regs::write_reg(regs::REG_DISPFB1, regs::set_dispfb(fbp, 10, 0, 0, 0));
    regs::write_reg(regs::REG_DISPFB2, regs::set_dispfb(fbp, 10, 0, 0, 1));
    regs::write_reg(regs::REG_PMODE, regs::set_pmode(1, 1, 1, 0, 0, 0x70));
    mark("p2 manual init done");
    display.clear_finish_flag();
    let mut packet = Packet::new();
    packet.setup_environment(&fb);
    packet.finish();
    sender.send(&mut packet);
    let mut packet = Packet::new();
    packet.fill_rect(0, 0, 640, 512, 0, 0, 255);
    packet.finish();
    sender.send(&mut packet);
    mark(if wait_finish_bounded() { "p2 fill finish ok" } else { "p2 fill TIMEOUT" });
    delay_ms(4000);

    // Phase 3: enable IRQs, flush markers to mc0.
    mark("done");
    prussia_rt::interrupts::enable();
    if let Ok(io) = FileIo::init() {
        let len = unsafe { *core::ptr::addr_of!(LOG_LEN) };
        let buf = unsafe { &*core::ptr::addr_of!(LOG_BUF) };
        if let Ok(mut f) = io.open("mc0:/T24.TXT", O_RDWR | O_CREAT | O_TRUNC) {
            let _ = f.write(&buf[..len]);
            let _ = f.close();
        }
    }
    prussia_kernel::exit(0);
}
