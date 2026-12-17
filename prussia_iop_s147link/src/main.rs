//! `S147LINK` IOP module (ps2sdk `iop/arcade/s147link` port, v2.7):
//! System 147 ring-link network driver. Sets up the 0xB0800000 link
//! MMIO window, the interrupt handler on IRQ 13, the alarm-driven
//! timeout/watchdog logic and the `0x14799` SIF RPC dispatch. The module
//! has no export table (upstream has none); `_start` takes
//! `[maxnode] [mynode] [priority] [NBR]` arguments.
//!
//! Transliteration of `s147link.c` (AFL 2.0, ps2dev). Arcade hardware
//! does not exist in this environment: evidence is build + PCSX2 load
//! (`modres`), not runtime behaviour.
//!
//! Deviations: MMIO goes through volatile byte accesses at the offsets
//! documented in `s147_mmio_hwport.h`; `strtol`/`toupper` are local
//! helpers; `ReleaseIntrHandler` uses the kernel import signature with
//! extra arguments (harmless in o32).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateThread, CpuResumeIntr, CpuSuspendIntr, DeleteThread, EnableIntr, GetThreadId,
    RegisterIntrHandler, ReleaseIntrHandler, SetAlarm, StartThread, USec2SysClock, SysClock,
};
use prussia_iop_rt::imports::{
    sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue, printf,
    SifRpcDataQueue, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("S147LINK", 2, 7);

/// `TH_C`.
const TH_C: u32 = 0x0200_0000;
/// `IRQ` used by the link controller.
const IRQ_LINK: i32 = 13;

// ---- link MMIO window --------------------------------------------------

/// `s147link_dev9_mem_mmio` base.
const LINK_MMIO: u32 = 0xB080_0000;

// s147link_dev9_mem_mmio_t offsets (s147_mmio_hwport.h).
const L_UNK01: u32 = 0x01;
const L_UNK03: u32 = 0x03;
const L_NODE_UNK05: u32 = 0x05;
const L_UNK07: u32 = 0x07;
const L_UNK09: u32 = 0x09;
const L_UNK0D: u32 = 0x0D;
const L_STSH_UNK12: u32 = 0x12;
const L_STSL_UNK13: u32 = 0x13;
const L_UNK14: u32 = 0x14;
const L_UNK15: u32 = 0x15;
const L_UNK17: u32 = 0x17;
const L_UNK1C: u32 = 0x1C;
const L_UNK1D: u32 = 0x1D;
const L_RXFC_HI_UNK1E: u32 = 0x1E;
const L_RXFC_LO_UNK1F: u32 = 0x1F;
const L_UNK21: u32 = 0x21;
const L_UNK22: u32 = 0x22;
const L_UNK23: u32 = 0x23;
const L_UNK24: u32 = 0x24;
const L_UNK25: u32 = 0x25;
const L_UNK28: u32 = 0x28;
const L_UNK29: u32 = 0x29;
const L_MAXNODE_UNK2B: u32 = 0x2B;
const L_MYNODE_UNK2D: u32 = 0x2D;
const L_UNK2F: u32 = 0x2F;
const L_UNK31: u32 = 0x31;

#[inline]
fn l_rd(offs: u32) -> u8 {
    unsafe { core::ptr::read_volatile((LINK_MMIO + offs) as *const u8) }
}

#[inline]
fn l_wr(offs: u32, value: u8) {
    unsafe { core::ptr::write_volatile((LINK_MMIO + offs) as *mut u8, value) }
}

// ---- types -------------------------------------------------------------

/// `CL_COM`: ring-link common state.
#[repr(C)]
struct ClCom {
    mynode: u32,
    maxnode: u32,
    nodemask: u32,
    r_top: *mut u8,
    r_in: u32,
    r_out: u32,
    r_remain: u32,
    r_number: [u8; 16],
    r_lost: [u32; 16],
    r_pd: [u32; 16],
    r_count: u32,
    t_top: *mut u8,
    t_in: u32,
    t_out: u32,
    t_remain: u32,
    t_node: u32,
    t_error: [i32; 16],
    t_pd: [u32; 16],
    t_time: [u32; 16],
    t_number: u8,
    timeout: u32,
    online: u32,
    ontimer: u32,
    offtimer: u32,
    rbfix: u32,
    sys_clock: SysClock,
}

impl ClCom {
    const fn zeroed() -> Self {
        Self {
            mynode: 0,
            maxnode: 0,
            nodemask: 0,
            r_top: core::ptr::null_mut(),
            r_in: 0,
            r_out: 0,
            r_remain: 0,
            r_number: [0; 16],
            r_lost: [0; 16],
            r_pd: [0; 16],
            r_count: 0,
            t_top: core::ptr::null_mut(),
            t_in: 0,
            t_out: 0,
            t_remain: 0,
            t_node: 0,
            t_error: [0; 16],
            t_pd: [0; 16],
            t_time: [0; 16],
            t_number: 0,
            timeout: 0,
            online: 0,
            ontimer: 0,
            offtimer: 0,
            rbfix: 0,
            sys_clock: SysClock { lo: 0, hi: 0 },
        }
    }
}

struct State {
    gb_bre: i32,
    rpc_buf: [u8; 32784],
    rx_buff: [[u8; 64]; 512],
    tx_buff: [[u8; 64]; 256],
    cl_info: ClCom,
}

static mut STATE: State = State {
    gb_bre: 0,
    rpc_buf: [0; 32784],
    rx_buff: [[0; 64]; 512],
    tx_buff: [[0; 64]; 256],
    cl_info: ClCom::zeroed(),
};

#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

#[inline(never)]
fn cl() -> *mut ClCom {
    unsafe { core::ptr::addr_of_mut!((*st()).cl_info) }
}

/// `toupper`.
fn toupper(c: u8) -> u8 {
    if c.is_ascii_lowercase() {
        c - 32
    } else {
        c
    }
}

/// Minimal base-0 `strtol`.
fn strtol(mut s: *const u8, end: *mut *mut u8) -> i32 {
    unsafe {
        while *s == b' ' || (*s >= 9 && *s <= 13) {
            s = s.add(1);
        }
        let mut neg = false;
        if *s == b'-' || *s == b'+' {
            neg = *s == b'-';
            s = s.add(1);
        }
        let mut base = 10u32;
        if *s == b'0' {
            s = s.add(1);
            if *s == b'x' || *s == b'X' {
                base = 16;
                s = s.add(1);
            } else {
                base = 8;
            }
        }
        let mut value: u32 = 0;
        loop {
            let c = *s;
            let digit = match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a' + 10) as u32,
                b'A'..=b'F' => (c - b'A' + 10) as u32,
                _ => break,
            };
            if digit >= base {
                break;
            }
            value = value.wrapping_mul(base).wrapping_add(digit);
            s = s.add(1);
        }
        if !end.is_null() {
            *end = s as *mut u8;
        }
        if neg {
            (value as i32).wrapping_neg()
        } else {
            value as i32
        }
    }
}

/// `memcpy` with C argument order and overlap-unsafe semantics.
unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

/// `FlushDcache` (loadcore import).
fn flush_dcache() {
    unsafe {
        prussia_iop_kernel::imports::FlushDcache();
    }
}

// ---- ring-link code ----------------------------------------------------

/// `T_fix`.
unsafe fn t_fix(io: *mut ClCom) {
    if (*io).t_remain >= 0x101 {
        (*io).t_remain = 0x100;
        (*io).t_out = 0;
        (*io).t_in = (*io).t_out;
        (*io).rbfix = (*io).rbfix.wrapping_add(1);
        if (*io).rbfix == 0 {
            (*io).rbfix = (*io).rbfix.wrapping_sub(1);
        }
    }
    if (*io).t_remain == 0x100 && (*io).t_in != (*io).t_out {
        (*io).t_out = 0;
        (*io).t_in = (*io).t_out;
        (*io).rbfix = (*io).rbfix.wrapping_add(1);
        if (*io).rbfix == 0 {
            (*io).rbfix = (*io).rbfix.wrapping_sub(1);
        }
    }
}

/// `clink_InterruptHandler`: link RX/TX state machine.
extern "C" fn clink_interrupt_handler(userdata: *mut c_void) -> i32 {
    unsafe {
        let io = userdata as *mut ClCom;
        let sts_h = l_rd(L_STSH_UNK12);
        let sts_l = l_rd(L_STSL_UNK13);
        if (sts_l & 8) != 0 {
            if (l_rd(L_UNK03) & 8) != 0 {
                l_wr(L_UNK17, 1);
                l_wr(L_UNK17, 0xE);
            }
            if (l_rd(L_UNK01) & 4) != 0 {
                l_wr(L_UNK17, 0x16);
                if (*io).ontimer == 0 {
                    (*io).offtimer = 1;
                }
                (*io).ontimer = 1;
            }
        }
        let mut rxfc: u32 = 0;
        let rxfs = ((((l_rd(L_RXFC_HI_UNK1E) as u32) << 8) | l_rd(L_RXFC_LO_UNK1F) as u32)
            & (*io).nodemask) as u32;
        if rxfs != 0 {
            let mut i = 1u32;
            while (*io).maxnode >= i {
                if i != (*io).mynode {
                    if (rxfs & (1 << i)) != 0 {
                        l_wr(L_NODE_UNK05, (i | 0xC0) as u8);
                        l_wr(L_UNK07, 0);
                        let mut unk09_tmp = l_rd(L_UNK09);
                        if unk09_tmp as u32 == (*io).mynode {
                            if l_rd(L_UNK09) == 4 && l_rd(L_UNK09) == 0 {
                                let rnum = l_rd(L_UNK09);
                                if (*io).r_number[i as usize] != rnum {
                                    unk09_tmp = l_rd(L_UNK09);
                                    if (*io).r_remain != 0 {
                                        let bufptr = (*io)
                                            .r_top
                                            .add(0x40 * (*io).r_in as usize);
                                        *bufptr = i as u8;
                                        *bufptr.add(1) = (*io).mynode as u8;
                                        *bufptr.add(2) = 4;
                                        *bufptr.add(3) = 0;
                                        *bufptr.add(4) = rnum;
                                        *bufptr.add(5) = unk09_tmp;
                                        let mut j = 0;
                                        while j < 0x3A {
                                            *bufptr.add(j + 6) = l_rd(L_UNK09);
                                            j += 1;
                                        }
                                        (*io).r_remain -= 1;
                                        (*io).r_in += 1;
                                        (*io).r_in &= 0x1FF;
                                        (*io).r_number[i as usize] = rnum;
                                    } else if (*io).r_pd[i as usize] != 0 {
                                        (*io).r_lost[i as usize] =
                                            (*io).r_lost[i as usize].wrapping_add(1);
                                        if (*io).r_lost[i as usize] == 0 {
                                            (*io).r_lost[i as usize] =
                                                (*io).r_lost[i as usize].wrapping_add(1);
                                        }
                                    } else {
                                        rxfc |= 1 << i;
                                        i += 1;
                                        continue;
                                    }
                                }
                            }
                        } else if unk09_tmp == 0 {
                            if l_rd(L_UNK09) == 0x38 {
                                l_wr(L_NODE_UNK05, (i | 0xC0) as u8);
                                l_wr(L_UNK07, 0x38);
                                unk09_tmp = l_rd(L_UNK09);
                                if (unk09_tmp & 0xE0) == 0x20 || (unk09_tmp & 0xE0) == 0x60 {
                                    if (*io).r_remain != 0 {
                                        let bufptr = (*io)
                                            .r_top
                                            .add(0x40 * (*io).r_in as usize);
                                        *bufptr = i as u8;
                                        *bufptr.add(1) = 0;
                                        *bufptr.add(2) = 56;
                                        let mut k = 56;
                                        while k < 64 {
                                            *bufptr.add(k) = l_rd(L_UNK09);
                                            k += 1;
                                        }
                                        (*io).r_remain -= 1;
                                        (*io).r_in += 1;
                                        (*io).r_in &= 0x1FF;
                                    } else if (*io).r_pd[i as usize] != 0 {
                                        (*io).r_lost[i as usize] =
                                            (*io).r_lost[i as usize].wrapping_add(1);
                                        if (*io).r_lost[i as usize] == 0 {
                                            (*io).r_lost[i as usize] =
                                                (*io).r_lost[i as usize].wrapping_add(1);
                                        }
                                    } else {
                                        i += 1;
                                        continue;
                                    }
                                }
                            }
                        }
                    }
                }
                rxfc |= 1 << i;
                i += 1;
            }
        }
        let mut tflag = 0;
        if (sts_l & 0x10) != 0 {
            l_wr(L_UNK17, 1);
            l_wr(L_UNK17, 0xE);
        }
        if (sts_l & 2) != 0 && (sts_l & 4) == 0 && (*io).timeout != 0 {
            tflag = 1;
        } else if (sts_l & 1) != 0 {
            (*io).timeout = 0;
            loop {
                if (*io).t_remain == 0x100 {
                    l_wr(L_UNK15, 0x1A);
                    break;
                }
                let bufptr = (*io).t_top.add(0x40 * (*io).t_out as usize);
                if (*bufptr as u32) == (*io).mynode {
                    (*io).t_node = *bufptr.add(1) as u32;
                    if (*io).t_error[(*io).t_node as usize] == 0
                        || (*io).t_pd[(*io).t_node as usize] == 0
                    {
                        l_wr(
                            L_NODE_UNK05,
                            (((*io).mynode & 0xFF) as u8) | 0x40,
                        );
                        l_wr(L_UNK07, 0);
                        let mut k = 0;
                        while k < 0x40 {
                            l_wr(L_UNK09, *bufptr.add(k));
                            k += 1;
                        }
                        (*io).t_remain += 1;
                        (*io).t_out += 1;
                        (*io).t_out &= 0xFF;
                        t_fix(io);
                        l_wr(L_UNK15, 0x1B);
                        tflag = 1;
                        (*io).timeout = 1;
                        break;
                    }
                }
                (*io).t_remain += 1;
                (*io).t_out += 1;
                (*io).t_out &= 0xFF;
                t_fix(io);
            }
        }
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        if tflag != 0 {
            l_wr(L_UNK17, 3);
        }
        if rxfc != 0 {
            l_wr(L_RXFC_HI_UNK1E, ((rxfc >> 8) & 0xFF) as u8);
            l_wr(L_RXFC_LO_UNK1F, (rxfc & 0xFF) as u8);
        }
        l_wr(L_STSH_UNK12, sts_h);
        l_wr(L_STSL_UNK13, sts_l);
        CpuResumeIntr(state);
        1
    }
}

/// `cl_mread`: pull received packets out of the ring.
unsafe fn cl_mread(dstptr: *mut u8, count: i32) -> i32 {
    let io = cl();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    let mut size = 0x200i32 - (*io).r_remain as i32;
    if (*io).r_remain == 0x200 {
        CpuResumeIntr(state);
        return 0;
    }
    let mut count = count;
    if count >= size {
        count = size;
    } else {
        size = count;
    }
    let packs = (*io).r_out as i32 + size - 0x200;
    let s = st();
    if packs > 0 {
        size -= packs;
        size <<= 6;
        memcpy(
            dstptr,
            (*s).rx_buff[(*io).r_out as usize].as_ptr(),
            size as usize,
        );
        memcpy(
            dstptr.add(size as usize),
            (*s).rx_buff[0].as_ptr(),
            (packs << 6) as usize,
        );
    } else {
        memcpy(
            dstptr,
            (*s).rx_buff[(*io).r_out as usize].as_ptr(),
            (size << 6) as usize,
        );
    }
    (*io).r_remain = (*io).r_remain.wrapping_add(count as u32);
    (*io).r_out = (*io).r_out.wrapping_add(count as u32);
    (*io).r_out &= 0x1FF;
    if (*io).r_remain >= 0x201 {
        (*io).r_remain = 0x200;
        (*io).r_out = 0;
        (*io).r_in = 0;
        (*io).rbfix = (*io).rbfix.wrapping_add(1);
        if (*io).rbfix == 0 {
            (*io).rbfix = (*io).rbfix.wrapping_sub(1);
        }
        count = 0;
    }
    if (*io).r_remain == 512 && (*io).r_in != (*io).r_out {
        (*io).r_out = 0;
        (*io).r_in = 0;
        (*io).rbfix = (*io).rbfix.wrapping_add(1);
        if (*io).rbfix == 0 {
            (*io).rbfix = (*io).rbfix.wrapping_sub(1);
        }
        count = 0;
    }
    CpuResumeIntr(state);
    count
}

/// `cl_write`: queue one 64-byte packet to `node`.
unsafe fn cl_write(node: i32, srcptr: *mut u8, size: i32) -> i32 {
    let io = cl();
    let s = st();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    if (*io).t_remain == 0 || size >= 0x41 {
        CpuResumeIntr(state);
        return 0;
    }
    let dst = (*s).tx_buff[(*io).t_in as usize].as_mut_ptr();
    memcpy(dst, srcptr, size as usize);
    *dst = (*io).mynode as u8;
    *dst.add(1) = (node & 0xFF) as u8;
    *dst.add(2) = 4;
    *dst.add(3) = 0;
    (*io).t_number = (*io).t_number.wrapping_add(1);
    *dst.add(4) = (*io).t_number;
    (*io).t_remain -= 1;
    (*io).t_in += 1;
    (*io).t_in &= 0xFF;
    l_wr(L_UNK15, 0x1B);
    clink_interrupt_handler(io as *mut c_void);
    CpuResumeIntr(state);
    size
}

/// `cl_write_custom`: queue one packet with a custom command byte.
unsafe fn cl_write_custom(node: i32, srcptr: *mut u8, cp_val: i32) -> i32 {
    let io = cl();
    let s = st();
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    if (*io).t_remain == 0 {
        CpuResumeIntr(state);
        return 0;
    }
    let dst = (*s).tx_buff[(*io).t_in as usize].as_mut_ptr();
    memcpy(dst, srcptr, 64);
    *dst = (*io).mynode as u8;
    *dst.add(1) = (node & 0xFF) as u8;
    *dst.add(2) = (cp_val & 0xFF) as u8;
    (*io).t_remain -= 1;
    (*io).t_in += 1;
    (*io).t_in &= 0xFF;
    l_wr(L_UNK15, 0x1B);
    clink_interrupt_handler(io as *mut c_void);
    CpuResumeIntr(state);
    64
}

/// `cl_mwrite`: queue `count` packets.
unsafe fn cl_mwrite(srcptr: *mut u8, count: i32) -> i32 {
    let io = cl();
    let s = st();
    if (*io).t_remain < count as u32 {
        return 0;
    }
    if count >= 0x101 {
        return 0;
    }
    let mut i = 0;
    while i < count {
        let off = (i * 0x40) as usize;
        *srcptr.add(off) = (*io).mynode as u8;
        *srcptr.add(off + 2) = 4;
        *srcptr.add(off + 3) = 0;
        *srcptr.add(off + 4) = (*io).t_number.wrapping_add(i as u8).wrapping_add(1);
        i += 1;
    }
    (*io).t_number = (*io).t_number.wrapping_add(i as u8);
    let mut state: i32 = 0;
    CpuSuspendIntr(&mut state);
    if (*io).t_remain < count as u32 {
        CpuResumeIntr(state);
        return 0;
    }
    let packs = (*io).t_in as i32 + count - 0x100;
    if packs > 0 {
        memcpy(
            (*s).tx_buff[(*io).t_in as usize].as_mut_ptr(),
            srcptr,
            ((count - packs) << 6) as usize,
        );
        memcpy(
            (*s).tx_buff[0].as_mut_ptr(),
            srcptr.add(0x40 * (count - packs) as usize),
            (packs << 6) as usize,
        );
    } else {
        memcpy(
            (*s).tx_buff[(*io).t_in as usize].as_mut_ptr(),
            srcptr,
            (count << 6) as usize,
        );
    }
    (*io).t_remain -= count as u32;
    (*io).t_in += count as u32;
    (*io).t_in &= 0xFF;
    l_wr(L_UNK15, 0x1B);
    clink_interrupt_handler(io as *mut c_void);
    CpuResumeIntr(state);
    count
}

/// `iop_thread_t` layout.
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `InitS147link`.
fn init_s147link(maxnode: i32, mynode: i32, priority: i32) -> i32 {
    unsafe {
        let io = cl();
        l_wr(L_UNK0D, l_rd(L_UNK0D) | 0x80);
        l_wr(L_UNK22, 2);
        l_wr(L_UNK23, if (*st()).gb_bre != 0 { 0x51 } else { 0x11 });
        l_wr(L_MAXNODE_UNK2B, maxnode as u8);
        l_wr(L_MYNODE_UNK2D, mynode as u8);
        l_wr(L_UNK31, 0);
        l_wr(L_UNK2F, 2);
        let mut i = 0;
        while i < 4 {
            l_wr(L_NODE_UNK05, (i | 0x40) as u8);
            l_wr(L_UNK07, 0);
            let mut j = 0;
            while j < 256 {
                l_wr(L_UNK09, 0);
                j += 1;
            }
            i += 1;
        }
        l_wr(L_UNK28, 0);
        l_wr(L_UNK29, 0);
        l_wr(L_UNK21, 0);
        l_wr(L_UNK24, 0);
        l_wr(L_UNK25, 0xFF);
        l_wr(L_UNK0D, l_rd(L_UNK0D) & 0x7F);
        l_wr(L_UNK22, l_rd(L_UNK22) | 1);
        l_wr(L_NODE_UNK05, (mynode | 0x40) as u8);
        l_wr(L_UNK07, 0);
        l_wr(L_UNK09, mynode as u8);
        l_wr(L_UNK09, 2);
        l_wr(L_UNK09, 4);
        (*io).mynode = mynode as u32;
        (*io).maxnode = maxnode as u32;
        let mut j: i32 = 1;
        let mut i = 0;
        while i < maxnode {
            j = (j << 1) | 1;
            i += 1;
        }
        (*io).nodemask = j as u32;
        (*io).r_top = (*st()).rx_buff[0].as_mut_ptr();
        (*io).r_remain = 0x200;
        (*io).r_out = 0;
        (*io).r_in = 0;
        let mut i = 0;
        while i < 16 {
            (*io).r_number[i] = 0;
            (*io).t_error[i] = 0;
            (*io).r_lost[i] = 0;
            (*io).t_pd[i] = 1;
            (*io).r_pd[i] = 1;
            (*io).t_time[i] = 2;
            i += 1;
        }
        (*io).t_top = (*st()).tx_buff[0].as_mut_ptr();
        (*io).t_remain = 0x100;
        (*io).offtimer = 0;
        (*io).ontimer = 0;
        (*io).online = 0;
        (*io).timeout = 0;
        (*io).t_out = 0;
        (*io).t_in = 0;
        (*io).t_number = 0;
        (*io).t_node = 2;
        (*io).rbfix = 0;
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        ReleaseIntrHandler(IRQ_LINK, core::ptr::null(), core::ptr::null_mut());
        RegisterIntrHandler(
            IRQ_LINK,
            1,
            clink_interrupt_handler as *const c_void,
            io as *mut c_void,
        );
        l_wr(L_UNK01, 0xC);
        l_wr(L_UNK14, 0x8E);
        l_wr(L_UNK15, 0x1A);
        l_wr(L_UNK1C, 0xFF);
        l_wr(L_UNK1D, 0xFF);
        l_wr(L_RXFC_HI_UNK1E, 0xFF);
        l_wr(L_RXFC_LO_UNK1F, 0xFF);
        let sts_h = l_rd(L_STSH_UNK12);
        let sts_l = l_rd(L_STSL_UNK13);
        l_wr(L_STSH_UNK12, sts_h);
        l_wr(L_STSL_UNK13, sts_l);
        CpuResumeIntr(state);
        EnableIntr(IRQ_LINK);
        sceSifInitRpc(0);
        let mut param = IopThread {
            attr: TH_C,
            option: 0,
            thread: s147link_loop as *const c_void,
            stacksize: 0x800,
            priority: priority as u32,
        };
        let thid = CreateThread(&mut param as *mut IopThread as *mut c_void);
        if thid <= 0 {
            printf(b"S147LINK: Cannot create RPC server thread ...\n\0".as_ptr());
            return -1;
        }
        if StartThread(thid, core::ptr::null_mut()) != 0 {
            printf(b"S147LINK: Cannot start RPC server thread ...\n\0".as_ptr());
            DeleteThread(thid);
            return -2;
        }
        USec2SysClock(0x7D0, &mut (*io).sys_clock);
        if SetAlarm(&(*io).sys_clock, alarm_handler, io as *mut c_void) != 0 {
            printf(b"S147LINK: Cannot set alarm handler ...\n\0".as_ptr());
            DeleteThread(thid);
            return -3;
        }
        0
    }
}

/// `alarm_handler`: timeout and online counters.
extern "C" fn alarm_handler(userdata: *mut c_void) -> u32 {
    unsafe {
        let io = userdata as *mut ClCom;
        let mut state: i32 = 0;
        if (*io).timeout != 0 {
            if (*io).t_time[(*io).t_node as usize] != 0 {
                if (*io).t_time[(*io).t_node as usize] >= (*io).timeout {
                    (*io).timeout += 1;
                } else {
                    CpuSuspendIntr(&mut state);
                    let _ = l_rd(L_STSL_UNK13);
                    (*io).timeout = 0;
                    l_wr(L_UNK17, 1);
                    l_wr(L_UNK17, 0xE);
                    let node = (*cl()).t_node as usize;
                    (*cl()).t_error[node] = -2i32;
                    l_wr(L_UNK15, 0x1B);
                    clink_interrupt_handler(cl() as *mut c_void);
                    CpuResumeIntr(state);
                }
            } else {
                (*io).timeout = 0;
            }
        }
        if (*io).ontimer != 0 {
            if (*io).ontimer < 0xFA {
                (*io).ontimer += 1;
            } else {
                (*io).online = 1;
                (*io).offtimer = 0;
                (*io).ontimer = (*io).offtimer;
            }
        }
        if (*io).offtimer != 0 {
            if (*io).offtimer < 0xFA {
                (*io).offtimer += 1;
            } else {
                (*io).online = 0;
            }
        }
        (*io).sys_clock.lo
    }
}

/// `s147link_loop`: RPC server thread.
extern "C" fn s147link_loop(_userdata: *mut c_void) {
    unsafe {
        let mut qd = SifRpcDataQueue::new();
        let mut sd = SifRpcServerData::new();
        sceSifSetRpcQueue(&mut qd, GetThreadId());
        sceSifRegisterRpc(
            &mut sd,
            0x14799,
            dispatch,
            (*st()).rpc_buf.as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            &mut qd,
        );
        sceSifRpcLoop(&mut qd);
    }
}

/// `dispatch`: RPC command handler.
extern "C" fn dispatch(fno: i32, buf: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let io = cl();
        let mut state: i32 = 0;
        flush_dcache();
        let node = (fno & 0xFF) as usize;
        let sizeb = (fno & 0xFFFF00) >> 8;
        let b = buf as *mut u8;
        let w = buf as *mut u32;
        match (fno >> 24) & 0xFF {
            0x00 => *w = 1,
            0x01 => {
                (*io).r_pd[node] = *w;
                (*io).t_pd[node] = *w.add(1);
                (*io).t_time[node] = *w.add(2);
            }
            0x10 => {
                CpuSuspendIntr(&mut state);
                (*io).t_out = 0;
                (*io).t_in = 0;
                (*io).t_remain = 0x100;
                l_wr(L_UNK17, 1);
                l_wr(L_UNK17, 0xE);
                (*io).t_error[(*io).t_node as usize] = -3i32;
                *w = (*io).t_node;
                CpuResumeIntr(state);
            }
            0x11 => *w = (*io).rbfix,
            0x20 => {
                *w = cl_mread(b.add(4), *w as i32) as u32;
                CpuSuspendIntr(&mut state);
                clink_interrupt_handler(io as *mut c_void);
                CpuResumeIntr(state);
            }
            0x30 => *w = cl_write(node as i32, b, sizeb) as u32,
            0x40 => *w = cl_mwrite(b, sizeb) as u32,
            0x50 => {
                CpuSuspendIntr(&mut state);
                (*io).r_out = 0;
                (*io).r_in = 0;
                (*io).r_remain = 0x200;
                CpuResumeIntr(state);
            }
            0x60 => *w = (*io).r_remain,
            0x70 => *w = (*io).t_remain,
            0x80 => *w = (*io).online,
            0x90 => *w = (*io).t_error[node] as u32,
            0xA0 => {
                CpuSuspendIntr(&mut state);
                (*io).t_error[node] = 0;
                l_wr(L_UNK15, 0x1B);
                clink_interrupt_handler(io as *mut c_void);
                CpuResumeIntr(state);
            }
            0xB0 => {
                CpuSuspendIntr(&mut state);
                l_wr(L_UNK17, 1);
                l_wr(L_UNK17, 0xE);
                (*io).t_error[(*io).t_node as usize] = -3i32;
                *w = (*io).t_node;
                l_wr(L_UNK15, 0x1B);
                clink_interrupt_handler(io as *mut c_void);
                CpuResumeIntr(state);
            }
            0xC0 => {
                *w = (*io).r_lost[node];
                (*io).r_lost[node] = 0;
            }
            0xD0 => *w = cl_write_custom(node as i32, b, sizeb) as u32,
            0xF0 => {
                CpuSuspendIntr(&mut state);
                clink_interrupt_handler(io as *mut c_void);
                CpuResumeIntr(state);
            }
            _ => {
                printf(b"S147LINK: Unknown RPC command (%X)\n\0".as_ptr(), fno);
            }
        }
        *w |= if (*io).online != 0 { 0x10000 } else { 0 };
        let mut i = 1u32;
        while i < (*io).maxnode {
            if (*io).t_error[i as usize] != 0 {
                *w |= 0x10000u32 << i;
            }
            if (*io).r_lost[i as usize] != 0 {
                *w |= 0x10000u32 << i;
            }
            i += 1;
        }
        flush_dcache();
        buf
    }
}

// ---- entry -------------------------------------------------------------

/// `int _start(int argc, char **argv)`.
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let maxnode = if argc >= 2 { strtol(*argv.add(1), core::ptr::null_mut()) } else { 0 };
        let maxnode = if maxnode < 2 || maxnode >= 16 { 2 } else { maxnode };
        let mynode = if argc >= 3 { strtol(*argv.add(2), core::ptr::null_mut()) } else { 0 };
        let mynode = if mynode <= 0 || maxnode < mynode { 1 } else { mynode };
        let priority = if argc >= 4 { strtol(*argv.add(3), core::ptr::null_mut()) } else { 0 };
        let priority = if priority < 9 || priority >= 124 { 28 } else { priority };
        let arg4 = if argc >= 5 { *argv.add(4) } else { core::ptr::null_mut() };
        (*st()).gb_bre = if argc >= 5
            && toupper(*arg4) == b'N'
            && toupper(*arg4.add(1)) == b'B'
            && toupper(*arg4.add(2)) == b'R'
        {
            0
        } else {
            1
        };
        printf(b"== S147LINK (%d/%d)@%d \0".as_ptr(), mynode, maxnode, priority);
        if (*st()).gb_bre == 0 {
            printf(b"NBR \0".as_ptr());
        }
        printf(b"v2.07 ==\n\0".as_ptr());
        if init_s147link(maxnode, mynode, priority) != 0 {
            printf(b"S147LINK: Can't Initialize driver thread.\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}
