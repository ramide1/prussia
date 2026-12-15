//! `clearspu` IOP module (ps2sdk `iop/sound/clearspu`
//! port, Academic Free License 2.0 upstream): one-shot
//! SPU2 reset to a known silent state. The entry
//! releases/enables the SPU DMA interrupts, programs the
//! SPU2 core registers (typically-powers-up values),
//! starts per-core DMA of a zero buffer (0xC00 bytes)
//! to flush SPU2 RAM, waits for completion, releases the
//! handlers again and exits **non-resident**
//! (`MODULE_NO_RESIDENT_END`), exactly upstream. No
//! export table. All access is raw MMIO at `0xBF900000`
//! (SPU2 regs) and the IOP DMA channel regs at
//! `0xBF8010C0 + 1088*core`.
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o clearspu.irx target/iop/release/prussia_iop_clearspu`.
//! CAUTION: loading this module on hardware resets the
//! SPU2 and silences any current audio — that is its job.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuDisableIntr, CpuEnableIntr, DisableIntr, EnableIntr, FlushDcache, Kprintf,
    RegisterIntrHandler, ReleaseIntrHandler,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END};

irx_id!("clearspu", 1, 1);

const IOP_IRQ_SPU: i32 = 9;
const IOP_IRQ_DMA_SPU: i32 = 36;
const IOP_IRQ_DMA_SPU2: i32 = 40;

type IntrHandler = extern "C" fn(*mut c_void) -> i32;

static mut BUF_ZERO: [u8; 0xC00] = [0; 0xC00];
static mut INTR_FLAG_SPU12: [u32; 2] = [0, 1];

#[inline(never)]
fn w16(addr: u32, val: u16) {
    unsafe { core::ptr::write_volatile(addr as *mut u16, val) };
}

#[inline(never)]
fn r16(addr: u32) -> u16 {
    unsafe { core::ptr::read_volatile(addr as *const u16) }
}

#[inline(never)]
fn w32(addr: u32, val: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) };
}

#[inline(never)]
fn or16(addr: u32, val: u16) {
    w16(addr, r16(addr) | val);
}

#[inline(never)]
fn and16(addr: u32, val: u16) {
    w16(addr, r16(addr) & val);
}

#[inline(never)]
fn or32(addr: u32, val: u32) {
    let v = unsafe { core::ptr::read_volatile(addr as *const u32) };
    w32(addr, v | val);
}

#[inline(never)]
fn do_spu_wait() {
    let mut v1: i32 = 13;
    for _ in 0..80 {
        v1 = core::hint::black_box(v1);
        v1 = v1.wrapping_mul(13);
    }
    core::hint::black_box(v1);
}

#[inline(never)]
fn finish_cb() -> *const c_void {
    core::hint::black_box(finish_cb())
}

#[inline(never)]
fn spu_cb() -> *const c_void {
    core::hint::black_box(spu_cb())
}

#[inline(never)]
fn do_dma_stop(which_core: i32) {
    and16((which_core << 10) as u32 + 0xBF90_019A, 0xFFCF);
    w16((which_core << 10) as u32 + 0xBF90_01B0, 0);
}

extern "C" fn do_dma_finish(userdata: *mut c_void) -> i32 {
    let which_core = unsafe { *(userdata as *const u32) } & 0xFF;
    and16((which_core << 10) + 0xBF90_019A, 0xFFCF);
    and16((which_core << 10) + 0xBF90_0198, 0xFF3F);
    w16((which_core << 10) + 0xBF90_01B0, 0);
    unsafe { FlushDcache() };
    1
}

extern "C" fn do_spu_intr(_userdata: *mut c_void) -> i32 {
    0
}

#[inline(never)]
fn do_dma_get_status(which_core: i32) -> i32 {
    if r16((which_core << 10) as u32 + 0xBF90_01B0) != 0 {
        let v = unsafe {
            core::ptr::read_volatile(((which_core as u32) * 1088 + 0xBF80_10C0) as *const u32)
        };
        (v & 0xFF_FFFF) as i32
    } else {
        0
    }
}

#[inline(never)]
fn do_dma_start(addr: *mut u8, size: i32, which_core: i32) {
    and16((which_core << 10) as u32 + 0xBF90_019A, 0xFFCF);
    w16((which_core << 10) as u32 + 0xBF90_01A8, 0);
    w16((which_core << 10) as u32 + 0xBF90_01AA, 0);
    w16((which_core << 10) as u32 + 0xBF90_01B0, 1u16 << which_core);
    w32(((which_core as u32) * 1088 + 0xBF80_10C0), addr as u32);
    w16(((which_core as u32) * 1088 + 0xBF80_10C4), 16);
    w16(
        ((which_core as u32) * 1088 + 0xBF80_10C6),
        (size / 64 + (if size % 64 > 0 { 1 } else { 0 })) as u16,
    );
    w32(((which_core as u32) * 1088 + 0xBF80_10C8), 16777729);
}

#[inline(never)]
fn print_spu_timeout() {
    unsafe {
        Kprintf(b"SPU:T/O [%s]\n\0".as_ptr(), b"wait (reset)\0".as_ptr());
    }
}

#[inline(never)]
fn spu_init() {
    let base = 0xBF90_0000u32;
    or32(0xBF80_10F0, 0xB0000);
    // spu_RXX_[944..946] and [1456..1458] (u16 view).
    w16(base + 944 * 2, 0);
    w16(base + 945 * 2, 0);
    w16(base + 1456 * 2, 0);
    w16(base + 1457 * 2, 0);
    do_dma_stop(0);
    do_dma_stop(1);
    let mut i = 0u32;
    while i < 2 {
        w16(base + (512 * i + 205) * 2, 0);
        do_spu_wait();
        do_spu_wait();
        do_spu_wait();
        w16(base + (512 * i + 205) * 2, 0x8000);
        do_spu_wait();
        do_spu_wait();
        do_spu_wait();
        // v3 = &regs[20*i]: v3[944]/v3[945] are the same
        // words as regs[20*i+944] (upstream aliasing).
        w16(base + (20 * i + 944) * 2, 0);
        w16(base + (20 * i + 945) * 2, 0);
        let mut v5: u32 = 1;
        loop {
            if r16(base + (512 * i + 418) * 2) & 0x7FF == 0 {
                break;
            }
            if v5 >= 0xF01 {
                print_spu_timeout();
                break;
            }
            v5 += 1;
        }
        w16(base + (512 * i + 210) * 2, 0xFFFF);
        w16(base + (512 * i + 211) * 2, 0xFFFF);
        i += 1;
    }
}

#[inline(never)]
fn spu_start() {
    unsafe {
        CpuDisableIntr();
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU, finish_cb(), core::ptr::null_mut());
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU2, finish_cb(), core::ptr::null_mut());
        RegisterIntrHandler(
            IOP_IRQ_DMA_SPU,
            1,
            finish_cb(),
            core::ptr::addr_of_mut!(INTR_FLAG_SPU12) as *mut c_void,
        );
        RegisterIntrHandler(
            IOP_IRQ_DMA_SPU2,
            1,
            finish_cb(),
            core::ptr::addr_of_mut!(INTR_FLAG_SPU12).add(1) as *mut c_void,
        );
        CpuEnableIntr();
        ReleaseIntrHandler(IOP_IRQ_SPU, spu_cb(), core::ptr::null_mut());
        RegisterIntrHandler(
            IOP_IRQ_SPU,
            1,
            spu_cb(),
            core::ptr::null_mut(),
        );
    }
}

#[inline(never)]
fn start_inner2() {
    spu_init();
    spu_start();
}

#[inline(never)]
fn spu2_config_initialize() {
    w32(0xBF80_1404, 0xBF90_0000);
    w32(0xBF80_140C, 0xBF90_0800);
    or16(0xBF80_10F0, 0x8000);
    or16(0xBF80_1570, 8);
    w32(0xBF80_1014, 0x200B_31E1);
    w32(0xBF80_1414, 0x200B_31E1);
    // SPDIF config.
    w16(0xBF90_07C6, 2304);
    w16(0xBF90_07C8, 512);
    w16(0xBF90_07CA, 8);
}

#[inline(never)]
fn spu2_config_initialize_typically() {
    w16(0xBF90_07C0, (-16334i32) as u16);
    w16(0xBF90_019A, (-16384i32) as u16);
    w16(0xBF90_059A, (-16383i32) as u16);
    w16(0xBF90_0188, 0xFFFF);
    w16(0xBF90_018A, 255);
    w16(0xBF90_0190, 0xFFFF);
    w16(0xBF90_0192, 255);
    w16(0xBF90_018C, 0xFFFF);
    w16(0xBF90_018E, 255);
    w16(0xBF90_0194, 0xFFFF);
    w16(0xBF90_0196, 255);
    w16(0xBF90_0588, 0xFFFF);
    w16(0xBF90_058A, 255);
    w16(0xBF90_0590, 0xFFFF);
    w16(0xBF90_0592, 255);
    w16(0xBF90_058C, 0xFFFF);
    w16(0xBF90_058E, 255);
    w16(0xBF90_0594, 0xFFFF);
    w16(0xBF90_0596, 255);
    w16(0xBF90_0198, 4080);
    w16(0xBF90_0598, 4092);
    w16(0xBF90_0760, 0);
    w16(0xBF90_0762, 0);
    w16(0xBF90_0788, 0);
    w16(0xBF90_078A, 0);
    w16(0xBF90_0764, 0);
    w16(0xBF90_0766, 0);
    w16(0xBF90_078C, 0);
    w16(0xBF90_078E, 0);
    w16(0xBF90_033C, 14);
    w16(0xBF90_073C, 15);
    w16(0xBF90_0768, 0);
    w16(0xBF90_076A, 0);
    w16(0xBF90_0790, 0x7FFF);
    w16(0xBF90_0792, 0x7FFF);
    w16(0xBF90_076C, 0);
    w16(0xBF90_076E, 0);
    w16(0xBF90_0794, 0);
    w16(0xBF90_0796, 0);
}

/// Module entry (upstream `_start`): one-shot, non-resident.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU2, finish_cb(), core::ptr::null_mut());
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU, finish_cb(), core::ptr::null_mut());
        ReleaseIntrHandler(IOP_IRQ_SPU, spu_cb(), core::ptr::null_mut());
        DisableIntr(IOP_IRQ_DMA_SPU2);
        DisableIntr(IOP_IRQ_DMA_SPU);
        DisableIntr(IOP_IRQ_SPU);
        spu2_config_initialize();
        start_inner2();
        spu2_config_initialize_typically();
        CpuEnableIntr();
        EnableIntr(IOP_IRQ_DMA_SPU);
        EnableIntr(IOP_IRQ_DMA_SPU2);
        EnableIntr(IOP_IRQ_SPU);
        // memset(buf_zero, 0, sizeof) (already zero-initialised).
        let bz = core::ptr::addr_of_mut!(BUF_ZERO) as *mut u8;
        let mut i = 0usize;
        while i < 0xC00 {
            *bz.add(i) = 0;
            i += 1;
        }
        let mut core = 0i32;
        while core < 2 {
            do_dma_start(bz, 0xC00, core);
            core += 1;
        }
        while do_dma_get_status(0) != 0 && do_dma_get_status(1) != 0 {}
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU2, finish_cb(), core::ptr::null_mut());
        ReleaseIntrHandler(IOP_IRQ_DMA_SPU, finish_cb(), core::ptr::null_mut());
        ReleaseIntrHandler(IOP_IRQ_SPU, spu_cb(), core::ptr::null_mut());
        Kprintf(b"clearspu: completed\n\0".as_ptr());
        MODULE_NO_RESIDENT_END
    }
}
