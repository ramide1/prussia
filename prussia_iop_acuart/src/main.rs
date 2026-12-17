//! `UART_driver` IOP module (ps2sdk `iop/arcade/acuart` port, v1.1):
//! arcade UART driver over the 0xB2418000 register window and accore
//! interrupt 2. Exports (`acuart` v1.1): `_start` (0), `_retonly` (1-3),
//! `acUartModuleRestart` (4), `acUartModuleStart` (5),
//! `acUartModuleStatus` (6), `acUartModuleStop` (7), `acUartRead` (8),
//! `acUartWrite` (9), `acUartWait` (10), `acUartGetAttr` (11),
//! `acUartSetAttr` (12).
//!
//! With the `tty-device` cargo feature (upstream `TTY_DEVICE`, the
//! `acuart_tty` variant) the module also registers a `tty` character
//! device and redirects stdin/stdout/stderr to it.
//!
//! Transliteration of `acuart-entry.c`, `uart.c` and `tty.c` (AFL 2.0,
//! ps2dev). Arcade hardware does not exist in this environment:
//! evidence is build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `strtol` is the local base-0 helper shared with the other
//! arcade ports; all UART register accesses are volatile.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    iReleaseWaitThread, iSetEventFlag, AddDrv, AllocSysMemory, CancelAlarm, CreateEventFlag,
    CpuResumeIntr, CpuSuspendIntr, DeleteEventFlag, FreeSysMemory, GetThreadId,
    PollEventFlag, RegisterLibraryEntries, SetAlarm, SetEventFlag, USec2SysClock, WaitEventFlag,
    Kprintf,
};
use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IOP_DT_CHAR, IOP_DT_CONS};
use prussia_iop_rt::imports::{
    acIntrDisable, acIntrEnable, acIntrRegister, acIntrRelease, printf, IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("UART_driver", 1, 1);

/// `AC_INTR_NUM_UART`.
const AC_INTR_NUM_UART: i32 = 2;
/// UART register window base.
const UART_BASE: u32 = 0xB241_8000;
/// `ENOTSUP` (ioman tty ops).
const ENOTSUP: i32 = 134;
/// `O_WRONLY`.
const O_WRONLY: i32 = 1;
/// `O_RDWR`.
const O_RDWR: i32 = 2;

/// `acUartFlag`.
type AcUartFlag = i32;

/// `struct ac_uart_attr` (`acUartAttrData`).
#[repr(C)]
pub struct AcUartAttrData {
    /// Baud rate.
    pub ua_speed: i32,
    /// FIFO trigger level.
    pub ua_fifo: i32,
    /// Non-zero enables loopback.
    pub ua_loopback: i32,
    /// Padding.
    pub ua_padding: i32,
}

/// `struct uart_buf`.
#[repr(C)]
struct UartBuf {
    ub_buf: *mut u8,
    ub_size: u32,
    ub_head: u32,
    ub_tail: u32,
}

/// `struct uart_softc`.
#[repr(C)]
struct UartSoftc {
    eve: i32,
    speed: u32,
    fifo: u32,
    loopback: u32,
    xmit: UartBuf,
    recv: UartBuf,
}

static mut UARTC: UartSoftc = UartSoftc {
    eve: 0,
    speed: 0,
    fifo: 0,
    loopback: 0,
    xmit: UartBuf {
        ub_buf: core::ptr::null_mut(),
        ub_size: 0,
        ub_head: 0,
        ub_tail: 0,
    },
    recv: UartBuf {
        ub_buf: core::ptr::null_mut(),
        ub_size: 0,
        ub_head: 0,
        ub_tail: 0,
    },
};

#[inline(never)]
fn uartc() -> *mut UartSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(UARTC))
}

/// Read a UART register.
#[inline]
fn reg_read(index: u32) -> u16 {
    unsafe { core::ptr::read_volatile((UART_BASE + index) as *const u16) }
}

/// Write a UART register.
#[inline]
fn reg_write(index: u32, value: u16) {
    unsafe { core::ptr::write_volatile((UART_BASE + index) as *mut u16, value) }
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

/// `uart_eve_alloc`.
fn uart_eve_alloc() -> i32 {
    let mut param = prussia_iop_kernel::eventflag::IopEvent {
        attr: 2,
        option: 0,
        bits: 0,
    };
    let ret = unsafe { CreateEventFlag(&mut param as *mut _ as *mut c_void) };
    if ret <= 0 {
        unsafe {
            printf(b"acuart:eve_alloc: error %d\\n\0".as_ptr(), ret);
        }
    }
    ret
}

/// `uart_xmit`: push up to 16 bytes into the UART FIFO.
fn uart_xmit(xmit: *mut UartBuf, uartreg: *mut u16) -> i32 {
    unsafe {
        let head = (*xmit).ub_head as i32;
        let mut tail = (*xmit).ub_tail as i32;
        if head == tail {
            return 0;
        }
        let buf = (*xmit).ub_buf;
        let mut count = 16;
        if head < tail {
            let mut size = (*xmit).ub_size as i32 - tail;
            let mut src = buf.add(tail as usize);
            if size > 16 {
                size = 16;
                tail += 16;
            } else {
                tail = 0;
            }
            count = 16 - size;
            let mut size_v6 = size - 1;
            while size_v6 >= 0 {
                core::ptr::write_volatile(uartreg, *src as u16);
                src = src.add(1);
                size_v6 -= 1;
            }
        }
        if count != 0 {
            let mut size_v8 = head - tail;
            if tail < head {
                let mut src_v9 = buf.add(tail as usize);
                if count < size_v8 {
                    size_v8 = count;
                    tail += count;
                } else {
                    tail = head;
                }
                count -= size_v8;
                let mut size_v10 = size_v8 - 1;
                while size_v10 >= 0 {
                    core::ptr::write_volatile(uartreg, *src_v9 as u16);
                    src_v9 = src_v9.add(1);
                    size_v10 -= 1;
                }
            }
        }
        (*xmit).ub_tail = tail as u32;
        2 * ((count < 16) as i32)
    }
}

/// `acUartWrite` (export 9).
#[no_mangle]
pub extern "C" fn acUartWrite(buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        if buf.is_null() || count < 0 {
            return -22;
        }
        if count == 0 {
            return 0;
        }
        let mut src = buf as *mut u8;
        let uc = uartc();
        if (*uc).eve == 0 {
            return -6;
        }
        let eve = (*uc).eve;
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut v6 = count;
        let mut head = (*uc).xmit.ub_head as i32;
        let tail0 = (*uc).xmit.ub_tail as i32;
        CpuResumeIntr(state);
        let ub_buf = (*uc).xmit.ub_buf;
        let bufsize = (*uc).xmit.ub_size as i32;
        let mut tail = tail0;
        if head >= tail {
            let mut xlen = (*uc).xmit.ub_size as i32 - head;
            let mut dst = ub_buf.add(head as usize);
            if count < (*uc).xmit.ub_size as i32 - head {
                xlen = count;
                head += count;
            } else {
                head = 0;
            }
            v6 = count - xlen;
            let mut xlen_v9 = xlen - 1;
            while xlen_v9 >= 0 {
                xlen_v9 -= 1;
                *dst = *src;
                src = src.add(1);
                dst = dst.add(1);
            }
        }
        if v6 != 0 && head < tail {
            let mut xlen_v11 = tail - head;
            let mut dst_v12 = ub_buf.add(head as usize);
            if v6 < tail - head {
                xlen_v11 = v6;
                head += v6;
            } else {
                head = tail;
            }
            v6 -= xlen_v11;
            let mut xlen_v13 = xlen_v11 - 1;
            while xlen_v13 >= 0 {
                xlen_v13 -= 1;
                *dst_v12 = *src;
                src = src.add(1);
                dst_v12 = dst_v12.add(1);
            }
        }
        if head == tail {
            head -= 1;
            if head < 0 {
                head = bufsize - 1;
            }
            v6 += 1;
        } else {
            SetEventFlag(eve, 2);
        }
        (*uc).xmit.ub_head = head as u32;
        let size = count - v6;
        if size != 0 {
            if (reg_read(0x0A) & 0x20) != 0 {
                uart_xmit(&mut (*uc).xmit, UART_BASE as *mut u16);
                let v = reg_read(2);
                reg_write(2, v | 2);
            }
        }
        size
    }
}

/// `acUartRead` (export 8).
#[no_mangle]
pub extern "C" fn acUartRead(buf: *mut c_void, count: i32) -> i32 {
    unsafe {
        if buf.is_null() || count < 0 {
            return -22;
        }
        if count == 0 {
            return 0;
        }
        let mut dst = buf as *mut u8;
        let uc = uartc();
        if (*uc).eve == 0 {
            return -6;
        }
        let eve = (*uc).eve;
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let head0 = (*uc).recv.ub_head as i32;
        let tail0 = (*uc).recv.ub_tail as i32;
        CpuResumeIntr(state);
        if head0 == tail0 {
            return 0;
        }
        let ub_buf = (*uc).recv.ub_buf;
        let mut v9 = count;
        let mut head = head0;
        let mut tail = tail0;
        if head < tail {
            let mut bufsize = (*uc).recv.ub_size as i32 - tail;
            let mut src = ub_buf.add(tail as usize);
            if count < (*uc).recv.ub_size as i32 - tail {
                bufsize = count;
                tail += count;
            } else {
                tail = 0;
            }
            v9 = count - bufsize;
            let mut bufsize_v9 = bufsize - 1;
            while bufsize_v9 >= 0 {
                bufsize_v9 -= 1;
                *dst = *src;
                src = src.add(1);
                dst = dst.add(1);
            }
        }
        if v9 != 0 && tail < head {
            let mut bufsize_v11 = head - tail;
            let mut src_v12 = ub_buf.add(tail as usize);
            if v9 < head - tail {
                bufsize_v11 = v9;
                tail += v9;
            } else {
                tail = head;
            }
            v9 -= bufsize_v11;
            let mut bufsize_v13 = bufsize_v11 - 1;
            while bufsize_v13 >= 0 {
                bufsize_v13 -= 1;
                *dst = *src_v12;
                src_v12 = src_v12.add(1);
                dst = dst.add(1);
            }
        }
        (*uc).recv.ub_tail = tail as u32;
        if head != tail {
            SetEventFlag(eve, 1);
        }
        count - v9
    }
}

/// `uart_timedout`: alarm callback releasing the waiting thread.
extern "C" fn uart_timedout(arg: *mut c_void) -> u32 {
    unsafe {
        iReleaseWaitThread(arg as i32);
    }
    0
}

/// Address of the alarm callback, materialized in one non-inlined
/// place so the two `SetAlarm`/`CancelAlarm` uses keep adjacent
/// HI16/LO16 pairs (srxfixup IRX1).
#[inline(never)]
fn timedout_cb() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(uart_timedout)
}

/// `acUartWait` (export 10).
#[no_mangle]
pub extern "C" fn acUartWait(rw: AcUartFlag, usec: i32) -> i32 {
    unsafe {
        if rw == 0 {
            return -22;
        }
        let uc = uartc();
        if (*uc).eve == 0 {
            return -6;
        }
        let thid = GetThreadId();
        let mut tmout = prussia_iop_kernel::imports::SysClock::default();
        if usec > 0 {
            USec2SysClock(usec as u32, &mut tmout);
            SetAlarm(&tmout, timedout_cb(), thid as *mut c_void);
        }
        let mut result_v7: u32 = 0;
        let v7 = if usec > 0 {
            WaitEventFlag((*uc).eve, rw as u32, 17, &mut result_v7)
        } else {
            PollEventFlag((*uc).eve, rw as u32, 17, &mut result_v7)
        };
        let mut ret;
        if v7 == -418 {
            ret = -116;
        } else if v7 >= -417 {
            ret = -5;
            if v7 == 0 {
                ret = 0;
            }
        } else {
            ret = -5;
            if v7 == -425 {
                ret = -6;
            }
        }
        CancelAlarm(timedout_cb(), thid as *mut c_void);
        if ret == 0 {
            let ret_v5 = (result_v7 & rw as u32) as i32;
            result_v7 &= !(rw as u32);
            if result_v7 != 0 {
                SetEventFlag((*uc).eve, result_v7);
            }
            return ret_v5;
        }
        ret
    }
}

/// `uart_intr`: accore interrupt handler.
extern "C" fn uart_intr(arg: *mut c_void) -> i32 {
    unsafe {
        let arg = arg as *mut UartSoftc;
        let mut v3 = 0;
        core::ptr::write_volatile(0xB310_0000 as *mut u16, 0);
        let mut event = (*arg).recv.ub_head as i32;
        let mut ub_tail = (*arg).recv.ub_tail as i32;
        let buf = (*arg).recv.ub_buf;
        let bufsize = (*arg).recv.ub_size as i32;
        let mut sr = (reg_read(0x0A) & 0xFF) as i32;
        while (sr & 0x1F) != 0 {
            if (sr & 0x10) != 0 {
                Kprintf(b"acuart:intr: BREAK\n\0".as_ptr());
            } else if (sr & 1) != 0 {
                *buf.add(event as usize) = reg_read(0) as u8;
                event += 1;
                if event >= bufsize {
                    event = 0;
                }
                if event == ub_tail {
                    ub_tail += 1;
                    if ub_tail >= bufsize {
                        ub_tail = 0;
                    }
                }
            }
            v3 = 1;
            sr = (reg_read(0x0A) & 0xFF) as i32;
        }
        (*arg).recv.ub_head = event as u32;
        (*arg).recv.ub_tail = ub_tail as u32;
        let mut event_v9 = v3;
        if (reg_read(0x0A) & 0x20) != 0 {
            if uart_xmit(&mut (*arg).xmit, UART_BASE as *mut u16) == 0 {
                let v = reg_read(2);
                reg_write(2, v & 0xFD);
            }
            event_v9 |= 2;
        }
        if event_v9 != 0 {
            iSetEventFlag((*arg).eve, event_v9 as u32);
        }
        1
    }
}

/// `uart_attr_set`: program baud rate/FIFO/loopback.
fn uart_attr_set(uartc_p: *mut UartSoftc, uartreg: *mut u16) {
    unsafe {
        let v3 = 36_864_000i32 / (16 * (*uartc_p).speed as i32);
        let trigger = (*uartc_p).fifo as i32;
        let v6 = if trigger < 14 {
            if trigger < 8 {
                if trigger >= 4 {
                    64
                } else {
                    0
                }
            } else {
                128
            }
        } else {
            192
        };
        let v7 = 16 * ((*uartc_p).loopback != 0) as u16;
        core::ptr::write_volatile(uartreg.add(1), 0);
        core::ptr::write_volatile(uartreg.add(2), 6);
        core::ptr::write_volatile(uartreg.add(3), 131);
        core::ptr::write_volatile(uartreg, ((v3 + 1) >> 1) as u16);
        core::ptr::write_volatile(uartreg.add(1), ((v3 + 1) >> 9) as u16);
        core::ptr::write_volatile(uartreg.add(3), 3);
        core::ptr::write_volatile(uartreg.add(4), v7 | 0xF);
        core::ptr::write_volatile(uartreg.add(2), (v6 | 1) as u16);
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*uartc_p).xmit.ub_tail = 0;
        (*uartc_p).xmit.ub_head = (*uartc_p).xmit.ub_tail;
        (*uartc_p).recv.ub_tail = 0;
        (*uartc_p).recv.ub_head = (*uartc_p).recv.ub_tail;
        CpuResumeIntr(state);
        core::ptr::write_volatile(uartreg.add(1), 1);
    }
}

/// `acUartSetAttr` (export 12).
#[no_mangle]
pub extern "C" fn acUartSetAttr(attr: *const AcUartAttrData) -> i32 {
    unsafe {
        if attr.is_null() {
            return -22;
        }
        let uc = uartc();
        if (*uc).eve == 0 {
            return -6;
        }
        let fifo = (*attr).ua_fifo;
        (*uc).speed = (*attr).ua_speed as u32;
        (*uc).loopback = ((*attr).ua_loopback != 0) as u32;
        let fifo_v2 = if fifo < 14 {
            if fifo < 8 {
                if fifo < 4 {
                    1
                } else {
                    4
                }
            } else {
                8
            }
        } else {
            14
        };
        (*uc).fifo = fifo_v2;
        uart_attr_set(uc, UART_BASE as *mut u16);
        0
    }
}

/// `acUartGetAttr` (export 11).
#[no_mangle]
pub extern "C" fn acUartGetAttr(attr: *mut AcUartAttrData) -> i32 {
    unsafe {
        if attr.is_null() {
            return -22;
        }
        let uc = uartc();
        if (*uc).eve == 0 {
            return -6;
        }
        (*attr).ua_speed = (*uc).speed as i32;
        (*attr).ua_fifo = (*uc).fifo as i32;
        (*attr).ua_loopback = (*uc).loopback as i32;
        0
    }
}

/// `acUartModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acUartModuleStatus() -> i32 {
    unsafe {
        let uc = uartc();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let v0 = ((*uc).eve != 0) as i32;
        CpuResumeIntr(state);
        v0
    }
}

/// `uart_optarg`.
fn uart_optarg(str_: *const u8, default_value: i32) -> i32 {
    let mut next: *mut u8 = core::ptr::null_mut();
    let result = strtol(str_, &mut next);
    if next == str_ as *mut u8 {
        return default_value;
    }
    result
}

/// `acUartModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acUartModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        if acUartModuleStatus() != 0 {
            return -16;
        }
        let uc = uartc();
        (*uc).loopback = 0;
        if (*uc).speed == 0 {
            (*uc).speed = 9600;
        }
        if (*uc).fifo == 0 {
            (*uc).fifo = 1;
        }
        if (*uc).xmit.ub_size == 0 {
            (*uc).xmit.ub_size = 256;
        }
        let mut index = 1;
        if (*uc).recv.ub_size == 0 {
            (*uc).recv.ub_size = 512;
        }
        let mut v7 = argv.add(1);
        while index < argc {
            let opt = *v7;
            if *opt == b'-' {
                match *opt.add(1) {
                    b'b' => (*uc).speed = uart_optarg(opt.add(2), (*uc).speed as i32) as u32,
                    b'f' => (*uc).fifo = uart_optarg(opt.add(2), (*uc).fifo as i32) as u32,
                    b'l' => (*uc).loopback = 1,
                    b'r' => {
                        (*uc).recv.ub_size =
                            uart_optarg(opt.add(2), (*uc).recv.ub_size as i32) as u32
                    }
                    b'x' => {
                        (*uc).xmit.ub_size =
                            uart_optarg(opt.add(2), (*uc).xmit.ub_size as i32) as u32
                    }
                    _ => {}
                }
            }
            index += 1;
            v7 = v7.add(1);
        }
        (*uc).xmit.ub_buf = core::ptr::null_mut();
        let uartc_size = (*uc).recv.ub_size + (*uc).xmit.ub_size;
        let eve = uart_eve_alloc();
        let buf: *mut u8;
        let msg: *const u8;
        let mut size: i32;
        if eve <= 0 {
            buf = core::ptr::null_mut();
            msg = b"eve_alloc\0".as_ptr();
            size = eve;
        } else {
            buf = AllocSysMemory(0, uartc_size as i32, core::ptr::null_mut()) as *mut u8;
            if buf.is_null() {
                msg = b"mem_alloc\0".as_ptr();
                size = -12;
            } else {
                size = acIntrRegister(AC_INTR_NUM_UART, uart_intr as *mut c_void, uc as *mut c_void);
                if size < 0 {
                    msg = b"intr_register\0".as_ptr();
                } else {
                    size = acIntrEnable(AC_INTR_NUM_UART);
                    if size < 0 {
                        acIntrRelease(AC_INTR_NUM_UART);
                        msg = b"intr_enable\0".as_ptr();
                    } else {
                        (*uc).xmit.ub_buf = buf;
                        (*uc).recv.ub_buf = buf.add((*uc).xmit.ub_size as usize);
                        uart_attr_set(uc, UART_BASE as *mut u16);
                        (*uc).eve = eve;
                        return 0;
                    }
                }
            }
        }
        printf(b"acuart:init:%s: error %d\n\0".as_ptr(), msg, size);
        if !buf.is_null() {
            FreeSysMemory(buf as *mut c_void);
        }
        if eve > 0 {
            DeleteEventFlag(eve);
        }
        -6
    }
}

/// `acUartModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acUartModuleStop() -> i32 {
    unsafe {
        if acUartModuleStatus() == 0 {
            return 0;
        }
        let uc = uartc();
        reg_write(2, 0);
        reg_write(4, 7);
        acIntrDisable(AC_INTR_NUM_UART);
        acIntrRelease(AC_INTR_NUM_UART);
        if !(*uc).xmit.ub_buf.is_null() {
            FreeSysMemory((*uc).xmit.ub_buf as *mut c_void);
        }
        if (*uc).eve > 0 {
            DeleteEventFlag((*uc).eve);
        }
        0
    }
}

/// `acUartModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acUartModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

// ---- tty.c (TTY_DEVICE build) ------------------------------------------

/// `acuart_read`: tty read op.
#[cfg(feature = "tty-device")]
extern "C" fn acuart_read(_f: *mut IopFile, buffer: *mut u8, size: i32) -> i32 {
    acUartRead(buffer as *mut c_void, size)
}

/// `acuart_write`: tty write op.
#[cfg(feature = "tty-device")]
extern "C" fn acuart_write(_f: *mut IopFile, buffer: *const u8, size: i32) -> i32 {
    acUartWrite(buffer as *mut c_void, size)
}

/// `IOMAN_RETURN_VALUE(0)`: always succeeds.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ret0(_f: *mut IopFile) -> i32 {
    0
}

/// `IOMAN_RETURN_VALUE(0)` for the device init/deinit slots.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ret0_dev(_d: *mut IopDevice) -> i32 {
    0
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)`: unsupported.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup(_f: *mut IopFile) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for ops with extra arguments.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup2(_f: *mut IopFile, _a: *const u8) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for the 3-argument ops.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup3(_f: *mut IopFile, _a: *const u8, _b: *mut c_void) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `dread`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_dread(
    _f: *mut IopFile,
    _buf: *mut prussia_iop_kernel::ioman::IoDirent,
) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `getstat`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_getstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `chstat`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut prussia_iop_kernel::ioman::IoStat,
    _statmask: u32,
) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `open`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_open(_f: *mut IopFile, _name: *const u8, _flags: i32) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `lseek`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_lseek(_f: *mut IopFile, _offset: i32, _mode: i32) -> i32 {
    -ENOTSUP
}

/// `IOMAN_RETURN_VALUE(ENOTSUP)` for `ioctl`.
#[cfg(feature = "tty-device")]
extern "C" fn ioman_ensup_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -ENOTSUP
}

/// `uart_ops`: tty device callback table.
#[cfg(feature = "tty-device")]
static UART_OPS: IopDeviceOps = IopDeviceOps {
    init: ioman_ret0_dev,
    deinit: ioman_ret0_dev,
    format: ioman_ensup,
    open: ioman_ensup_open,
    close: ioman_ensup,
    read: acuart_read,
    write: acuart_write,
    lseek: ioman_ensup_lseek,
    ioctl: ioman_ensup_ioctl,
    remove: ioman_ensup2,
    mkdir: ioman_ensup2,
    rmdir: ioman_ensup2,
    dopen: ioman_ensup2,
    dclose: ioman_ensup,
    dread: ioman_ensup_dread,
    getstat: ioman_ensup_getstat,
    chstat: ioman_ensup_chstat,
};

/// `iop_device_t uart_tty` (wrapped so it can be a `static`).
#[cfg(feature = "tty-device")]
struct TtyDevice(IopDevice);

#[cfg(feature = "tty-device")]
unsafe impl Sync for TtyDevice {}

/// `DEVNAME`.
#[cfg(feature = "tty-device")]
const DEVNAME: &[u8] = b"tty\0";

/// `static iop_device_t uart_tty`.
#[cfg(feature = "tty-device")]
static UART_TTY: TtyDevice = TtyDevice(IopDevice {
    name: DEVNAME.as_ptr(),
    device_type: IOP_DT_CHAR | IOP_DT_CONS,
    version: 1,
    desc: b"TTY via arcade UART\0".as_ptr(),
    ops: &UART_OPS,
});

/// `CreateTTY`.
#[cfg(feature = "tty-device")]
fn create_tty() -> i32 {
    unsafe {
        if AddDrv(&UART_TTY.0 as *const IopDevice as *const c_void) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        prussia_iop_kernel::imports::io_close(0);
        prussia_iop_kernel::imports::io_open(b"tty00:\0".as_ptr(), 0x1000 | O_RDWR);
        prussia_iop_kernel::imports::io_close(1);
        prussia_iop_kernel::imports::io_open(b"tty00:\0".as_ptr(), O_WRONLY);
        prussia_iop_kernel::imports::io_close(2);
        prussia_iop_kernel::imports::io_open(b"tty00:\0".as_ptr(), O_WRONLY);
    }
    MODULE_RESIDENT_END
}

// ---- entry ------------------------------------------------------------

extern "C" {
    /// `acuart` v1.1 export table (defined in asm below).
    static _exp_acuart: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acuart))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acUartEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acUartModuleStart(argc, argv);
    if ret < 0 {
        return ret;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    #[cfg(feature = "tty-device")]
    {
        create_tty()
    }
    #[cfg(not(feature = "tty-device"))]
    {
        MODULE_RESIDENT_END
    }
}

// acuart v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acuart\n",
    "_exp_acuart:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acuart\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acUartModuleRestart\n",
    ".word acUartModuleStart\n",
    ".word acUartModuleStatus\n",
    ".word acUartModuleStop\n",
    ".word acUartRead\n",
    ".word acUartWrite\n",
    ".word acUartWait\n",
    ".word acUartGetAttr\n",
    ".word acUartSetAttr\n",
    ".word 0\n",
);
