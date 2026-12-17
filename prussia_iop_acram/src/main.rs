//! `Arcade_Ext._Memory` IOP module (ps2sdk `iop/arcade/acram` port, v1.1):
//! arcade extended memory service. Queues read/write requests for the
//! 3-bank (or 4-bank with `ALLOW_128MB_ACRAM`) memory window at
//! 0xB4000000 onto a worker thread that feeds them through the accore
//! DMA queue, and refreshes the memory with a timer alarm. Exports
//! (`acram` v1.1): `_start` (0), `_retonly` (1-3), `acRamModuleRestart`
//! (4), `acRamModuleStart` (5), `acRamModuleStatus` (6),
//! `acRamModuleStop` (7), `acRamSetup` (8), `acRamRead` (9),
//! `acRamReadI` (10), `acRamWrite` (11), `acRamWriteI` (12).
//!
//! Transliteration of `acram-entry.c` and `ram.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: the bank search returns `-34` instead of reading past
//! the end of `Ram_limits` (upstream reads one element out of bounds
//! when the address is beyond the last bank - undefined behaviour);
//! MMIO writes go through `write_volatile`; `strtol` base-0 parsing is a
//! local helper with the same accepted syntax.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::{c_int, c_uint, c_void};
use prussia_iop_kernel::imports::{
    iWakeupThread, CancelAlarm, CancelWakeupThread, ChangeThreadPriority, CpuResumeIntr,
    CpuSuspendIntr, CreateThread, DelayThread, DeleteThread, ExitThread, GetThreadId,
    RegisterLibraryEntries, SetAlarm, SleepThread, StartThread, USec2SysClock, WakeupThread,
    Kprintf, SysClock,
};
use prussia_iop_rt::imports::{
    acDmaRequest, acDmaSetup, printf, IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Ext._Memory", 1, 1);

/// `TH_SELF`.
const TH_SELF: i32 = 0;
/// `MAX_BANK` (`ALLOW_128MB_ACRAM` off: 3 banks, the third entry
/// repeating the second limit like upstream).
#[cfg(not(feature = "acram-128mb"))]
const MAX_BANK: usize = 3;
/// `MAX_BANK` with `ALLOW_128MB_ACRAM` (4 banks).
#[cfg(feature = "acram-128mb")]
const MAX_BANK: usize = 4;
/// `Ram_limits` (upstream file-scope table).
#[cfg(not(feature = "acram-128mb"))]
static RAM_LIMITS: [u32; 3] = [0x200_0000, 0x400_0000, 0x400_0000];
/// `Ram_limits` with `ALLOW_128MB_ACRAM`.
#[cfg(feature = "acram-128mb")]
static RAM_LIMITS: [u32; 4] = [0x200_0000, 0x400_0000, 0x600_0000, 0x800_0000];

// ---- accore / acram.h type mirrors --------------------------------------

/// `struct ac_queue` (`acQueueHeadData`/`acQueueChainData`).
#[repr(C)]
pub struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `acDmaOp`.
type AcDmaOp = extern "C" fn(dma: *mut AcDma, ioptr: *mut c_void, buf: *mut c_void, count: i32) -> i32;

/// `struct ac_dma_ops` (`acDmaOpsData`).
#[repr(C)]
pub struct AcDmaOps {
    do_xfer: Option<extern "C" fn(dma: *mut AcDma, intr: i32, op: AcDmaOp) -> i32>,
    do_done: Option<extern "C" fn(dma: *mut AcDma)>,
    do_error: Option<extern "C" fn(dma: *mut AcDma, intr: i32, state: i32, result: i32)>,
}

/// `struct ac_dma` (`acDmaData`).
#[repr(C)]
pub struct AcDma {
    d_chain: AcQueue,
    d_ops: *mut AcDmaOps,
    d_slice: u16,
    d_attr: u8,
    d_state: u8,
}

/// `acRamDone`: request completion callback.
type AcRamDone = extern "C" fn(ram: *mut AcRamData, arg: *mut c_void, ret: i32);

/// `struct ac_ram` (`acRamData`).
#[repr(C)]
pub struct AcRamData {
    r_chain: AcQueue,
    r_done: Option<AcRamDone>,
    r_arg: *mut c_void,
    r_buf: *mut c_void,
    r_count: u32,
    r_addr: u32,
    r_tmout: i32,
}

/// `acRamT`.
type AcRamT = *mut AcRamData;

/// `struct ram_softc`.
#[repr(C)]
struct RamSoftc {
    dma: AcDma,
    addr: u32,
    buf: *mut u8,
    size: i32,
    result: i32,
    requestq: AcQueue,
    thid: i32,
    refresh: u32,
}

// ---- module state ------------------------------------------------------

static mut RAMC: RamSoftc = RamSoftc {
    dma: AcDma {
        d_chain: AcQueue {
            q_prev: core::ptr::null_mut(),
            q_next: core::ptr::null_mut(),
        },
        d_ops: core::ptr::null_mut(),
        d_slice: 0,
        d_attr: 0,
        d_state: 0,
    },
    addr: 0,
    buf: core::ptr::null_mut(),
    size: 0,
    result: 0,
    requestq: AcQueue {
        q_prev: core::ptr::null_mut(),
        q_next: core::ptr::null_mut(),
    },
    thid: 0,
    refresh: 0,
};

static OPS_22: AcDmaOps = AcDmaOps {
    do_xfer: Some(ram_dma_xfer),
    do_done: Some(ram_dma_done),
    do_error: Some(ram_dma_error),
};

#[inline(never)]
fn ramc() -> *mut RamSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(RAMC))
}

#[inline(never)]
fn ops() -> *mut AcDmaOps {
    core::hint::black_box(core::ptr::addr_of!(OPS_22) as *mut AcDmaOps)
}

#[inline(never)]
fn limits(bank: usize) -> u32 {
    core::hint::black_box(RAM_LIMITS[bank])
}

// ---- DMA transfer path -------------------------------------------------

/// `ram_dma_xfer`: program the bank window and run the transfer `op`.
extern "C" fn ram_dma_xfer(dma: *mut AcDma, _intr: i32, op: AcDmaOp) -> i32 {
    let dmatmp = dma as *mut RamSoftc;
    unsafe {
        let mut i = 0usize;
        let mut bank: i32;
        loop {
            bank = i as i32;
            // Upstream reads Ram_limits[MAX_BANK] out of bounds at this
            // point; the table has no such entry, so stop with the same
            // -34 the out-of-range path returns.
            if i >= MAX_BANK {
                return -34;
            }
            if (*dmatmp).addr < limits(i) {
                break;
            }
            i += 1;
        }
        let mut size = (*dmatmp).size;
        let output = (*dmatmp).addr & 1;
        let mut addr = (*dmatmp).addr - output;
        if bank < 0 {
            return -34;
        }
        let v10 = limits(bank as usize);
        if addr.wrapping_add(size as u32) >= v10 {
            size = v10.wrapping_sub(addr) as i32;
        }
        let v11 = (bank << 21) as u32;
        if size <= 0 {
            return -34;
        }
        let ramreg = (v11 + 0xB400_0000) as *mut u16;
        (*dmatmp).result = size;
        let buf = (*dmatmp).buf;
        core::ptr::write_volatile(
            ((size as u32 & 0x7FC) + v11 + 0xB400_0000 + 0x2_0000) as *mut u16,
            (size >> 11) as u16,
        );
        let ioaddr = (v11 + 0xB400_0000 + 0x10_0000) as *mut c_void;
        if bank > 0 {
            addr = addr.wrapping_sub(limits(bank as usize - 1));
        }
        let v16 = if output != 0 { 0x7_0000 } else { 0x6_0000 };
        core::ptr::write_volatile(
            (ramreg as u32 + (addr & 0x7FC) + v16) as *mut u16,
            (addr >> 11) as u16,
        );
        op(dma, ioaddr, buf as *mut c_void, size)
    }
}

/// `ram_dma_done`: clear the pending size and wake the worker.
extern "C" fn ram_dma_done(dma: *mut AcDma) {
    unsafe {
        let dmatmp = dma as *mut RamSoftc;
        let thid = (*dmatmp).thid;
        (*dmatmp).size = 0;
        if thid != 0 {
            iWakeupThread(thid);
        }
    }
}

/// `ram_dma_error`.
extern "C" fn ram_dma_error(dma: *mut AcDma, intr: i32, state: i32, result: i32) {
    unsafe {
        let dmatmp = dma as *mut RamSoftc;
        let thid = (*dmatmp).thid;
        (*dmatmp).result = result;
        (*dmatmp).size = 0;
        if thid != 0 {
            if intr != 0 {
                iWakeupThread(thid);
            } else {
                WakeupThread(thid);
            }
        }
        Kprintf(
            b"acram:dma_error: state=%d ret=%d\n\0".as_ptr(),
            state,
            result,
        );
    }
}

/// `ram_dma_request`: feed one request through the DMA queue in chunks.
fn ram_dma_request(ramc_p: *mut RamSoftc, ram: AcRamT) -> i32 {
    unsafe {
        let mut count = (*ram).r_count as i32;
        let r_addr = (*ram).r_addr;
        let mut ret;
        let mut r_buf = (*ram).r_buf as *mut u8;
        let output = r_addr & 1;
        (*ramc_p).addr = r_addr;
        (*ramc_p).size = count;
        (*ramc_p).result = 0;
        (*ramc_p).buf = r_buf;
        ret = 0;
        while count > 0 {
            let dma = acDmaSetup(
                core::ptr::addr_of_mut!((*ramc_p).dma) as *mut c_void,
                ops() as *mut c_void,
                7,
                64,
                output as i32,
            );
            CancelWakeupThread(TH_SELF);
            ret = acDmaRequest(dma);
            if ret < 0 {
                break;
            }
            while (*ramc_p).size != 0 {
                SleepThread();
            }
            ret = (*ramc_p).result;
            count -= ret;
            if ret < 0 {
                break;
            }
            let addr = (*ramc_p).addr;
            r_buf = (*ramc_p).buf;
            (*ramc_p).size = count;
            (*ramc_p).addr = addr.wrapping_add(ret as u32);
            (*ramc_p).buf = r_buf.add(ret as usize);
        }
        ret
    }
}

/// `ram_thread`: worker draining the request queue.
extern "C" fn ram_thread(arg: *mut c_void) {
    unsafe {
        let argt = arg as *mut RamSoftc;
        let qh = core::ptr::addr_of_mut!((*argt).requestq);
        let thid = GetThreadId();
        (*argt).thid = thid;
        loop {
            let mut state: c_int = 0;
            CpuSuspendIntr(&mut state);
            let ram = if !core::ptr::eq((*qh).q_next, qh) {
                (*qh).q_next as AcRamT
            } else {
                core::ptr::null_mut()
            };
            CpuResumeIntr(state);
            if !ram.is_null() {
                let ret = ram_dma_request(argt, ram);
                CpuSuspendIntr(&mut state);
                let q_next = (*ram).r_chain.q_next;
                let q_prev = (*ram).r_chain.q_prev;
                (*q_prev).q_next = q_next;
                (*q_next).q_prev = q_prev;
                CpuResumeIntr(state);
                if let Some(r_done) = (*ram).r_done {
                    r_done(ram, (*ram).r_arg, ret);
                }
            } else {
                SleepThread();
            }
            if thid != (*argt).thid {
                ExitThread();
            }
        }
    }
}

// ---- public API --------------------------------------------------------

/// `acRamSetup` (export 8).
#[no_mangle]
pub extern "C" fn acRamSetup(
    ram: AcRamT,
    done: Option<AcRamDone>,
    arg: *mut c_void,
    tmout: i32,
) -> AcRamT {
    if !ram.is_null() {
        unsafe {
            (*ram).r_tmout = tmout;
            (*ram).r_done = done;
            (*ram).r_arg = arg;
        }
    }
    ram
}

/// `ram_request`: enqueue a read/write on the worker queue.
fn ram_request(
    ram: AcRamT,
    addr: u32,
    buf: *mut c_void,
    count: i32,
    wakeup: unsafe extern "C" fn(i32) -> i32,
    out: u32,
) -> i32 {
    unsafe {
        let rc = ramc();
        if (*rc).thid == 0 {
            return -6;
        }
        if ram.is_null() {
            return -22;
        }
        if buf.is_null() {
            return -22;
        }
        if (addr & 3) != 0 {
            return -14;
        }
        if (buf as usize & 3) != 0 {
            return -14;
        }
        if count < 3 {
            return 0;
        }
        (*ram).r_buf = buf;
        (*ram).r_count = count as u32;
        (*ram).r_addr = addr | out;
        let mut state: c_int = 0;
        CpuSuspendIntr(&mut state);
        let thid = (*rc).thid;
        let mut do_wakeup = thid != 0;
        let rq = core::ptr::addr_of_mut!((*rc).requestq);
        if thid != 0 {
            if !core::ptr::eq((*rq).q_next, rq) {
                do_wakeup = false;
            }
            let out_v8 = (*rq).q_prev;
            (*ram).r_chain.q_next = rq;
            (*ram).r_chain.q_prev = out_v8;
            (*out_v8).q_next = core::ptr::addr_of_mut!((*ram).r_chain);
            (*rq).q_prev = core::ptr::addr_of_mut!((*ram).r_chain);
        }
        CpuResumeIntr(state);
        if thid == 0 {
            return -6;
        }
        if do_wakeup {
            wakeup(thid);
            return 1;
        }
        0
    }
}

/// `acRamRead` (export 9).
#[no_mangle]
pub extern "C" fn acRamRead(ram: AcRamT, addr: u32, buf: *mut c_void, count: i32) -> i32 {
    ram_request(ram, addr, buf, count, WakeupThread, 0)
}

/// `acRamReadI` (export 10).
#[no_mangle]
pub extern "C" fn acRamReadI(ram: AcRamT, addr: u32, buf: *mut c_void, count: i32) -> i32 {
    ram_request(ram, addr, buf, count, iWakeupThread, 0)
}

/// `acRamWrite` (export 11).
#[no_mangle]
pub extern "C" fn acRamWrite(ram: AcRamT, addr: u32, buf: *mut c_void, count: i32) -> i32 {
    ram_request(ram, addr, buf, count, WakeupThread, 1)
}

/// `acRamWriteI` (export 12).
#[no_mangle]
pub extern "C" fn acRamWriteI(ram: AcRamT, addr: u32, buf: *mut c_void, count: i32) -> i32 {
    ram_request(ram, addr, buf, count, iWakeupThread, 1)
}

// ---- module lifecycle --------------------------------------------------

/// `iop_thread_t` layout used by `ram_thread_init` (thbase.h).
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `ram_thread_init`.
fn ram_thread_init(ramc_p: *mut RamSoftc, prio: i32) -> i32 {
    let mut param = IopThread {
        attr: 0x200_0000,
        option: 0,
        thread: ram_thread as *const c_void,
        stacksize: 0x800,
        priority: prio as u32,
    };
    let th = unsafe { CreateThread(&mut param as *mut IopThread as *mut c_void) };
    if th > 0 {
        unsafe {
            StartThread(th, ramc_p as *mut c_void);
        }
    }
    th
}

/// `ram_refresh`: timer alarm callback.
extern "C" fn ram_refresh(arg: *mut c_void) -> c_uint {
    unsafe { (*(arg as *const RamSoftc)).refresh }
}

/// Minimal base-0 `strtol`: optional whitespace/sign, `0x` hex, leading
/// `0` octal, else decimal. Returns the value and the first unconsumed
/// byte through `end`.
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

/// `acRamModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acRamModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        if acRamModuleStatus() != 0 {
            return -16;
        }
        let mut index = 1;
        let mut prio = 82;
        let mut v8 = argv.add(1);
        while index < argc {
            let opt = *v8;
            if *opt == b'-' {
                let v10 = *opt.add(1);
                let opt_v7 = opt.add(2);
                if v10 == b'p' {
                    let mut next: *mut u8 = core::ptr::null_mut();
                    let value = strtol(opt_v7, &mut next);
                    if next != opt_v7 {
                        prio = value;
                    }
                }
            }
            index += 1;
            v8 = v8.add(1);
        }
        let rc = ramc();
        let mut retry = 0xFFFFFi32;
        core::ptr::write_volatile(0xB241_6012 as *mut u16, 0);
        let rq = core::ptr::addr_of_mut!((*rc).requestq);
        (*rq).q_prev = rq;
        (*rq).q_next = rq;
        (*rc).addr = 0;
        (*rc).buf = core::ptr::null_mut();
        (*rc).size = 0;
        (*rc).result = 0;
        (*rc).thid = 0;
        (*rc).refresh = 0;
        while retry >= 0 {
            if (core::ptr::read_volatile(0xB241_C000 as *const u16) & 0x1000) == 0 {
                break;
            }
            retry -= 1;
        }
        core::ptr::write_volatile(0xB464_0000 as *mut u16, 0);
        ChangeThreadPriority(TH_SELF, 123);
        let mut v16 = SysClock::default();
        USec2SysClock(0x411B, &mut v16);
        (*rc).refresh = v16.lo;
        let mut ret = SetAlarm(&v16, ram_refresh, rc as *mut c_void);
        let msg: *const u8;
        if ret != 0 {
            msg = b"ram refresh\0".as_ptr();
        } else {
            ret = ram_thread_init(rc, prio);
            if ret <= 0 {
                CancelAlarm(ram_refresh, rc as *mut c_void);
                msg = b"thread\0".as_ptr();
            } else {
                (*rc).thid = ret;
                return 0;
            }
        }
        printf(b"acram:module: %s: error %d\n\0".as_ptr(), msg, ret);
        -6
    }
}

/// `acRamModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acRamModuleStop() -> i32 {
    unsafe {
        if acRamModuleStatus() == 0 {
            return 0;
        }
        let rc = ramc();
        let thid = (*rc).thid;
        core::ptr::write_volatile(0xB241_6010 as *mut u16, 0);
        if (*rc).thid > 0 {
            (*rc).thid = 0;
            WakeupThread(thid);
            let mut i = 1000;
            loop {
                DelayThread(i as c_uint);
                let ret = DeleteThread(thid);
                if ret == 0 {
                    break;
                }
                printf(b"acram:term_thread: DELETE ret=%d\n\0".as_ptr(), ret);
                i = 1_000_000;
            }
        }
        let ret_v3 = CancelAlarm(ram_refresh, rc as *mut c_void);
        if ret_v3 != 0 {
            return -6;
        }
        0
    }
}

/// `acRamModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acRamModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// `acRamModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acRamModuleStatus() -> i32 {
    unsafe {
        let rc = ramc();
        let mut state: c_int = 0;
        CpuSuspendIntr(&mut state);
        let ret = if (*rc).thid != 0 {
            let rq = core::ptr::addr_of!((*rc).requestq);
            if core::ptr::eq((*rq).q_next, rq) {
                1
            } else {
                2
            }
        } else {
            0
        };
        CpuResumeIntr(state);
        ret
    }
}

// ---- export table and entry point --------------------------------------

extern "C" {
    /// `acram` v1.1 export table (defined in asm below).
    static _exp_acram: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acram))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acRamEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acRamModuleStart(argc, argv);
    if ret < 0 {
        return ret;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    MODULE_RESIDENT_END
}

// acram v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acram\n",
    "_exp_acram:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acram\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acRamModuleRestart\n",
    ".word acRamModuleStart\n",
    ".word acRamModuleStatus\n",
    ".word acRamModuleStop\n",
    ".word acRamSetup\n",
    ".word acRamRead\n",
    ".word acRamReadI\n",
    ".word acRamWrite\n",
    ".word acRamWriteI\n",
    ".word 0\n",
);
