//! `INET_SPEED_UART_driver` IOP module (ps2sdk
//! `iop/network/spduart` port, v2.26): 16550-compatible UART
//! driver for the DEV9 SPEED UART, exposed to PPP stacks through
//! the `modem` library registry (`sceModemRegisterDevice`).
//! Downloads the CX88168 modem firmware over the UART at start
//! (`spduart_init_hw`), then services ring buffers from a worker
//! thread driven by DEV9 interrupts + alarms.
//!
//! Transliterated from ps2sdk `spduart.c` (Academic Free License
//! 2.0). Deviations: the `ModuleInfo` newflags tweak in
//! `module_start` is skipped (our runtime does not pass it to
//! `iop_main`); the `%S` printf verb in the GCI log line is `%s`
//! here; string copies are bounded where upstream `strcpy` is
//! not; the firmware loop is bounded to the 54 records (upstream
//! reads one past the array end for its NULL check).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

mod firmware;

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_open, io_read, ChangeThreadPriority, CpuResumeIntr, CpuSuspendIntr,
    CreateEventFlag, DeleteEventFlag, DelayThread, DeleteThread, Kprintf, RegisterLibraryEntries,
    ReleaseLibraryEntries, SetEventFlag, SleepThread, TerminateThread, WaitEventFlag, iSetEventFlag,
    SysClock,
};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_kernel::timer;
use prussia_iop_rt::imports::{
    Dev9RegisterPowerOffHandler, ModemOps, SpdIntrDisable, SpdIntrEnable, SpdRegisterIntrHandler,
    sceModemRegisterDevice, sceModemUnregisterDevice,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("INET_SPEED_UART_driver", 2, 0x1a);

// UART register offsets (uart16550_regs_t, stride 2 from 0xB0000080).
const UART_BASE: u32 = 0xb000_0080;
const R_THR_RBR: usize = 0x00;
const R_FCR_IIR: usize = 0x02;
const R_LCR: usize = 0x04;
const R_MCR: usize = 0x06;
const R_LSR: usize = 0x08;
const R_MSR: usize = 0x0a;
const R_SCR: usize = 0x0c;
const R_CR1: usize = 0x10;
const R_CR2: usize = 0x12;

const SPD_REGBASE: u32 = 0xb000_0000;
const SPD_R_REV3: usize = 0x04;
const SPD_CAPS_UART: u16 = 1 << 3;

// sceModemLINE_* bits (modem.h).
const LINE_CTS: u8 = 0x01;
const LINE_DSR: u8 = 0x02;
const LINE_RI: u8 = 0x04;
const LINE_DCD: u8 = 0x08;
const LINE_DTR: u32 = 0x10;
const LINE_RTS: u32 = 0x20;

// sceModemEFP_* event bits.
const EFP_PLUGOUT: u32 = 0x0000_0002;
const EFP_CONNECT: u32 = 0x0000_0010;
const EFP_DISCONNECT: u32 = 0x0000_0020;
const EFP_RING: u32 = 0x0000_0040;
const EFP_RECV: u32 = 0x0000_0100;
const EFP_SEND: u32 = 0x0000_0200;
const EFP_STARTDONE: u32 = 0x0000_0001;

// sceModemCC_* control codes.
const CC_GET_THPRI: i32 = -0x4000_0000;
const CC_SET_THPRI: i32 = -0x3f00_0000;
const CC_GET_IF_TYPE: i32 = -0x4000_0100;
const CC_FLUSH_RXBUF: i32 = -0x3fff_0110;
const CC_FLUSH_TXBUF: i32 = -0x3fff_0111;
const CC_GET_DIALCONF: i32 = -0x3fff_0200;
const CC_GET_RX_COUNT: i32 = -0x3fff_0000;
const CC_GET_TX_COUNT: i32 = -0x3fff_0001;
const CC_GET_OE_COUNT: i32 = -0x3fff_0002;
const CC_GET_PE_COUNT: i32 = -0x3fff_0003;
const CC_GET_FE_COUNT: i32 = -0x3fff_0004;
const CC_GET_BO_COUNT: i32 = -0x3fff_0005;
const CC_GET_PARAM: i32 = -0x3ffd_fe00;
const CC_SET_PARAM: i32 = -0x3dfe_0200;
const CC_GET_LINE: i32 = -0x3ffc_fc00;
const CC_SET_LINE: i32 = -0x3cfc_fc00;

const PARAM_SPEED_MASK: u32 = 0x003f_ffff;
const PARAM_XON: u32 = 0x0080_0000;
const PARAM_XOFF: u32 = 0x0100_0000;
const PARAM_STOPS_MASK: u32 = 0x0c00_0000;
const PARAM_STOP1: u32 = 0x0400_0000;
const PARAM_STOP2: u32 = 0x0c00_0000;
const PARAM_CSIZE: u32 = 0x3000_0000;
const PARAM_PARODD: u32 = 0x4000_0000;
const PARAM_PARENB: u32 = 0x8000_0000;
const PARAM_RTSCTS: u32 = 0x0200_0000;

#[derive(Clone, Copy)]
struct RingBuf {
    off1: i32,
    off2: i32,
    cur_len: i32,
    ptr: *mut u8,
}

struct Internals {
    thread_id: i32,
    ef: i32,
    thpri: i32,
    thstack: i32,
    overrun_count: i32,
    parity_count: i32,
    framing_count: i32,
    break_count: i32,
    overflow_count: i32,
    rx_count: i32,
    tx_count: i32,
    fcr_cached: u8,
    msr_cached: u8,
    signal_pin: u8,
    mcr_cached: u8,
    baud: i32,
    trig: i32,
    clock_1e4: SysClock,
    clock_1e6: SysClock,
    alarm_1e4_flag: i32,
    alarm_1e6_flag: i32,
    start_flag: i32,
    stop_flag: i32,
    shutdown_flag: i32,
    dsr_ready_flag: i32,
    nogci: i32,
    gci: [u8; 2],
    _pad6: [u8; 2],
    recv_buf: RingBuf,
    send_buf: RingBuf,
    modem_ops: ModemOps,
    dial: [u8; 1024],
    buf1: [u8; 1024],
    buf2: [u8; 1024],
}

const EMPTY_RING: RingBuf = RingBuf { off1: 0, off2: 0, cur_len: 0, ptr: core::ptr::null_mut() };

static mut INTERNALS: Internals = Internals {
    thread_id: 0,
    ef: 0,
    thpri: 40,
    thstack: 0x2000,
    overrun_count: 0,
    parity_count: 0,
    framing_count: 0,
    break_count: 0,
    overflow_count: 0,
    rx_count: 0,
    tx_count: 0,
    fcr_cached: 0,
    msr_cached: 0,
    signal_pin: 0,
    mcr_cached: 0,
    baud: 115200,
    trig: 8,
    clock_1e4: SysClock { lo: 0, hi: 0 },
    clock_1e6: SysClock { lo: 0, hi: 0 },
    alarm_1e4_flag: 0,
    alarm_1e6_flag: 0,
    start_flag: 0,
    stop_flag: 0,
    shutdown_flag: 0,
    dsr_ready_flag: 0,
    nogci: 0,
    gci: [0; 2],
    _pad6: [0; 2],
    recv_buf: EMPTY_RING,
    send_buf: EMPTY_RING,
    modem_ops: ModemOps {
        forw: core::ptr::null_mut(),
        back: core::ptr::null_mut(),
        module_name: core::ptr::null(),
        vendor_name: core::ptr::null(),
        device_name: core::ptr::null(),
        bus_type: 0,
        bus_loc: [0; 31],
        prot_ver: 0,
        impl_ver: 0,
        priv_: core::ptr::null_mut(),
        evfid: 0,
        rcv_len: 0,
        snd_len: 0,
        start: 0,
        stop: 0,
        recv: 0,
        send: 0,
        control: 0,
        reserved: [0; 4],
    },
    dial: [0; 1024],
    buf1: [0; 1024],
    buf2: [0; 1024],
};

#[inline(never)]
fn internals() -> *mut Internals {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(INTERNALS) })
}

#[inline(never)]
fn uart_rd(off: usize) -> u8 {
    unsafe { core::ptr::read_volatile((UART_BASE as *const u8).add(off)) }
}

#[inline(never)]
fn uart_wr(off: usize, v: u8) {
    unsafe { core::ptr::write_volatile((UART_BASE as *mut u8).add(off), v) };
}

#[inline(never)]
fn spd_rev3() -> u16 {
    unsafe { core::ptr::read_volatile((SPD_REGBASE as *const u16).add(SPD_R_REV3 / 2)) }
}

#[inline(never)]
fn klog(fmt: *const u8) {
    unsafe { Kprintf(fmt) };
}

#[inline(never)]
unsafe fn cs_len(p: *const u8, cap: usize) -> usize {
    let mut n = 0;
    while n < cap && *p.add(n) != 0 {
        n += 1;
    }
    n
}

#[inline]
fn is_digit(c: u8) -> bool {
    c.is_ascii_digit()
}

#[inline]
fn is_xdigit(c: u8) -> bool {
    c.is_ascii_hexdigit()
}

#[inline]
fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

#[inline(never)]
fn parse_decimal(p: *const u8) -> i32 {
    // strtol(p, NULL, 10) for the digit-checked call sites.
    unsafe {
        let mut v: i64 = 0;
        let mut i = 0;
        while is_digit(*p.add(i)) {
            v = v * 10 + (*p.add(i) - b'0') as i64;
            i += 1;
        }
        v as i32
    }
}

#[inline(never)]
fn dump_msr(msr: u8) {
    unsafe {
        Kprintf(
            b"spduart: MSR=%02x (DCTS=%d DDSR=%d TERI=%d DDCD=%d\n\0".as_ptr(),
            msr as i32,
            (msr & 1) as i32,
            ((msr >> 1) & 1) as i32,
            ((msr >> 2) & 1) as i32,
            ((msr >> 3) & 1) as i32,
        );
        Kprintf(
            b"spduart:          CTS=%d  DSR=%d   RI=%d  DCD=%d)\n\0".as_ptr(),
            ((msr >> 4) & 1) as i32,
            ((msr >> 5) & 1) as i32,
            ((msr >> 6) & 1) as i32,
            (msr >> 7) as i32,
        );
    }
}

extern "C" fn alarm_cb_1e4(userdata: *mut c_void) -> u32 {
    let priv_ = userdata as *mut Internals;
    unsafe {
        (*priv_).modem_ops.rcv_len = (*priv_).recv_buf.cur_len;
        iSetEventFlag((*priv_).modem_ops.evfid, EFP_RECV);
    }
    0
}

extern "C" fn alarm_cb_1e6(userdata: *mut c_void) -> u32 {
    let priv_ = userdata as *mut Internals;
    unsafe {
        iSetEventFlag((*priv_).ef, 4);
        (*priv_).clock_1e6.lo
    }
}

#[inline(never)]
fn spduart_send(priv_: *mut Internals) -> i32 {
    let mut state: i32 = 0;
    let mut v4: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state);
        (*priv_).fcr_cached &= !2;
        let mut m_cur = (*priv_).send_buf.cur_len;
        if m_cur > 0 {
            if m_cur > 16 {
                m_cur = 16;
            }
            if ((*priv_).msr_cached >> 4) & LINE_CTS != 0 {
                if uart_rd(R_MSR) & 0x20 != 0 {
                    let mut v6 = m_cur - 1;
                    loop {
                        let v7 = *(*priv_).send_buf.ptr.add(((*priv_).send_buf.off2 & 0x3ff) as usize);
                        (*priv_).send_buf.off2 += 1;
                        (*priv_).send_buf.cur_len -= 1;
                        v6 -= 1;
                        uart_wr(R_THR_RBR, v7);
                        v4 += 1;
                        if v6 <= 0 {
                            break;
                        }
                    }
                    if (*priv_).send_buf.cur_len > 0 {
                        (*priv_).fcr_cached |= 2;
                    }
                } else {
                    (*priv_).fcr_cached |= 2;
                }
                (*priv_).tx_count += v4;
            }
        }
        uart_wr(R_FCR_IIR, (*priv_).fcr_cached);
        CpuResumeIntr(state);
    }
    v4
}

extern "C" fn dev9_intr_cb(flag: i32) -> i32 {
    let _ = flag;
    let priv_ = internals();
    let mut v1: i32 = 0;
    let mut v2: u32 = 0;
    loop {
        match uart_rd(R_LCR) & 0x0f {
            0 => {
                let r_scr = uart_rd(R_SCR);
                if unsafe { (*priv_).start_flag } != 0 {
                    unsafe { (*priv_).msr_cached = uart_rd(R_SCR) };
                    continue;
                }
                if uart_rd(R_SCR) & 1 != 0 && (uart_rd(R_SCR) >> 4) & LINE_CTS != 0 {
                    v2 |= 4;
                }
                if r_scr & 2 != 0 {
                    if (uart_rd(R_SCR) >> 4) & LINE_DSR == 0 {
                        unsafe {
                            (*priv_).shutdown_flag = 1;
                            iSetEventFlag((*priv_).modem_ops.evfid, EFP_PLUGOUT);
                        }
                    } else if unsafe { (*priv_).dsr_ready_flag } == 0 {
                        v2 |= 4;
                        unsafe {
                            (*priv_).dsr_ready_flag = 1;
                            iSetEventFlag((*priv_).modem_ops.evfid, EFP_STARTDONE | EFP_SEND);
                        }
                    }
                }
                if r_scr & 4 != 0 {
                    unsafe { iSetEventFlag((*priv_).modem_ops.evfid, EFP_RING) };
                }
                if r_scr & 8 != 0
                    && (((unsafe { (*priv_).msr_cached } ^ r_scr) >> 4) & LINE_DCD) != 0
                {
                    let bits = if (r_scr >> 4) & LINE_DCD != 0 {
                        EFP_CONNECT
                    } else {
                        EFP_DISCONNECT
                    };
                    unsafe { iSetEventFlag((*priv_).modem_ops.evfid, bits) };
                }
                unsafe { (*priv_).msr_cached = r_scr };
            }
            1 => {
                if v1 > 0 {
                    v2 |= 8;
                    unsafe {
                        (*priv_).rx_count += v1;
                        if (*priv_).recv_buf.cur_len < 257
                            && (*priv_).signal_pin & 2 == 0
                        {
                            (*priv_).signal_pin |= 2;
                            uart_wr(R_LSR, (*priv_).signal_pin);
                        }
                        if (*priv_).recv_buf.cur_len >= 768
                            && (*priv_).signal_pin & 2 != 0
                        {
                            (*priv_).signal_pin &= !2;
                            uart_wr(R_LSR, (*priv_).signal_pin);
                        }
                    }
                }
                if v2 != 0 {
                    unsafe { iSetEventFlag((*priv_).ef, v2) };
                }
                return 0;
            }
            2 => {
                unsafe { (*priv_).fcr_cached &= !2 };
                uart_wr(R_FCR_IIR, unsafe { (*priv_).fcr_cached });
                v2 |= 4;
                continue;
            }
            4 | 0x0c => {
                while uart_rd(R_MSR) & 1 != 0 && unsafe { (*priv_).start_flag } == 0 {
                    if unsafe { (*priv_).recv_buf.cur_len } >= 1024 {
                        unsafe { (*priv_).overflow_count += 1 };
                    } else {
                        v1 += 1;
                        let off = unsafe { (*priv_).recv_buf.off1 } & 0x3ff;
                        unsafe {
                            *(*priv_).recv_buf.ptr.add(off as usize) = uart_rd(R_THR_RBR);
                            (*priv_).recv_buf.off1 += 1;
                            (*priv_).recv_buf.cur_len += 1;
                        }
                    }
                }
                continue;
            }
            6 => {
                let r_msr = uart_rd(R_MSR);
                unsafe {
                    if r_msr & 2 != 0 {
                        (*priv_).overrun_count += 1;
                    }
                    if r_msr & 4 != 0 {
                        (*priv_).parity_count += 1;
                    }
                    if r_msr & 8 != 0 {
                        (*priv_).framing_count += 1;
                    }
                    if r_msr & 0x10 != 0 {
                        (*priv_).break_count += 1;
                    }
                }
                continue;
            }
            _ => continue,
        }
    }
}

#[inline(never)]
fn set_baud(baud: i32) -> i32 {
    match baud {
        115200 => 1,
        57600 => 2,
        38400 => 3,
        28800 => 4,
        19200 => 6,
        9600 => 12,
        _ => 0,
    }
}

#[inline(never)]
fn do_init_dev9(priv_: *mut Internals) {
    uart_wr(R_CR1, 27);
    uart_wr(R_CR2, 4);
    unsafe { DelayThread(10000) };
    uart_wr(R_FCR_IIR, 0);
    unsafe { (*priv_).mcr_cached = 0x83 };
    uart_wr(R_MCR, unsafe { (*priv_).mcr_cached });
    let v2 = set_baud(unsafe { (*priv_).baud });
    uart_wr(R_THR_RBR, v2 as u8);
    uart_wr(R_FCR_IIR, ((v2 >> 8) & 0xff) as u8);
    unsafe { (*priv_).mcr_cached = 3 };
    uart_wr(R_MCR, 3);
    unsafe { (*priv_).signal_pin = 3 };
    uart_wr(R_LSR, 3);
    match unsafe { (*priv_).trig } {
        1 => uart_wr(R_LCR, 1),
        4 => uart_wr(R_LCR, 65),
        14 => uart_wr(R_LCR, 0xc1),
        _ => uart_wr(R_LCR, 0x81),
    }
}

#[inline(never)]
fn deinit_hw() {
    uart_wr(R_CR2, 0x84);
}

#[inline(never)]
fn fail_sleep(fmt: *const u8) -> ! {
    klog(fmt);
    loop {
        unsafe { SleepThread() };
    }
}

#[inline(never)]
fn sleep_on_shutdown(priv_: *const Internals) {
    if unsafe { (*priv_).shutdown_flag } != 0 {
        fail_sleep(b"spduart: plug-out\n\0".as_ptr());
    }
}

#[inline(never)]
fn send_now(priv_: *mut Internals, in_buf: *const u8, expected_buf: *const u8) -> i32 {
    let mut inp = in_buf;
    let mut v6 = expected_buf;
    let mut v7: i32 = 0;
    loop {
        let mut v8: i32 = 0;
        let mut v9: i32 = 0;
        sleep_on_shutdown(priv_);
        unsafe {
            if *inp != 0 {
                let r_scr = uart_rd(R_SCR);
                (*priv_).msr_cached = r_scr;
                if (r_scr >> 4) & LINE_CTS != 0 && (uart_rd(R_MSR) >> 4) & LINE_DSR != 0 {
                    let mut v11: i32 = 15;
                    loop {
                        let v12 = *inp;
                        if v12 == 0 {
                            break;
                        }
                        inp = inp.add(1);
                        v9 += 1;
                        let v13 = v11;
                        v11 -= 1;
                        uart_wr(R_THR_RBR, v12);
                        if v13 <= 0 {
                            break;
                        }
                    }
                }
            }
            if uart_rd(R_MSR) & 1 != 0 {
                v8 = 1;
                let v14 = *v6;
                if v14 != 0 {
                    v6 = v6.add(1);
                    if v14 != uart_rd(R_THR_RBR) {
                        v6 = expected_buf;
                    }
                }
            }
            if *inp == 0 && *v6 == 0 {
                break;
            }
            if v9 == 0 && v8 == 0 {
                if v7 >= 300 {
                    return -1;
                }
                v7 += 1;
                DelayThread(10000);
            }
        }
    }
    0
}

#[inline(never)]
fn gci_prefix_ptr() -> *const u8 {
    core::hint::black_box(b"AT+GCI=".as_ptr())
}

#[inline(never)]
fn build_gci_cmd(out: *mut u8, c0: u8, c1: u8) {
    unsafe {
        let s = gci_prefix_ptr();
        let mut i = 0;
        while i < 7 {
            *out.add(i) = *s.add(i);
            i += 1;
        }
        *out.add(i) = c0;
        *out.add(i + 1) = c1;
        *out.add(i + 2) = b'\r';
        *out.add(i + 3) = 0;
    }
}

#[inline(never)]
fn init_hw(priv_: *mut Internals) {
    // Outer loop (L1): retry whole init after GCI-from-file failure.
    'l1: loop {
        // Middle loop (L2): GCI preset attempts.
        'l2: loop {
            // Inner loop (L3): modem probe + firmware download.
            'l3: loop {
                // do { deinit, delay, init, settle, wait DSR, AT } while
                // (both AT attempts fail)
                loop {
                    deinit_hw();
                    unsafe { DelayThread(200000) };
                    sleep_on_shutdown(priv_);
                    do_init_dev9(priv_);
                    let mut i = 0;
                    while i < 300 {
                        sleep_on_shutdown(priv_);
                        unsafe { DelayThread(10000) };
                        i += 1;
                    }
                    loop {
                        sleep_on_shutdown(priv_);
                        let msr = uart_rd(R_SCR);
                        unsafe { (*priv_).msr_cached = msr };
                        if (msr >> 4) & LINE_DSR != 0 {
                            break;
                        }
                        unsafe { DelayThread(100000) };
                    }
                    if send_now(priv_, b"AT\r\0".as_ptr(), b"OK\0".as_ptr()) >= 0
                        || send_now(priv_, b"AT\r\0".as_ptr(), b"OK\0".as_ptr()) >= 0
                    {
                        break;
                    }
                }
                if send_now(priv_, b"ATI3\r\0".as_ptr(), b"P2109-V90\0".as_ptr()) < 0 {
                    continue 'l2;
                }
                klog(b"spduart: P2109-V90 detected\n\0".as_ptr());
                let _ = send_now(priv_, b"AT**\r\0".as_ptr(), b"Download initiated ..\0".as_ptr());
                klog(b"spduart: downloading (9A-40)\n\0".as_ptr());
                let mut v5: i32 = 0;
                let mut i = 0usize;
                while i < firmware::MODEM_FIRMWARE_S37.len() {
                    v5 = send_now(priv_, firmware::MODEM_FIRMWARE_S37[i].as_ptr(), b".\0".as_ptr());
                    if v5 < 0 {
                        klog(b"spduart: failed to download (1)\n\0".as_ptr());
                        break;
                    }
                    i += 1;
                }
                if v5 >= 0
                    && send_now(priv_, b"S70500000000FA\r\0".as_ptr(), b"OK\0".as_ptr()) >= 0
                {
                    klog(b"spduart: download completed\n\0".as_ptr());
                    break 'l3;
                }
                klog(b"spduart: failed to download (2)\n\0".as_ptr());
            }
            if unsafe { (*priv_).nogci } != 0 {
                return;
            }
            if unsafe { (*priv_).gci[0] } == 0 {
                break 'l2;
            }
            let (g0, g1) = unsafe { ((*priv_).gci[0], (*priv_).gci[1]) };
            build_gci_cmd(unsafe { (*priv_).buf2.as_mut_ptr() }, g0, g1);
            unsafe {
                Kprintf(b"spduart: sending \"%s\"\n\0".as_ptr(), (*priv_).buf2.as_ptr());
            }
            if send_now(priv_, unsafe { (*priv_).buf2.as_ptr() }, b"OK\0".as_ptr()) >= 0 {
                return;
            }
            klog(b"spduart: failed to set GCI (1)\n\0".as_ptr());
        }
        if unsafe { (*priv_).dial[0] } == 0 {
            fail_sleep(b"spduart: no dial_cnf\n\0".as_ptr());
        }
        unsafe {
            Kprintf(
                b"spduart: scanning GCI setting in \"%s\"\n\0".as_ptr(),
                (*priv_).dial.as_ptr(),
            );
        }
        let fd = unsafe { io_open((*priv_).dial.as_ptr(), 1) };
        if fd < 0 {
            fail_sleep(b"spduart: can't open\n\0".as_ptr());
        }
        let v10 = unsafe { io_read(fd, (*priv_).buf1.as_mut_ptr() as *mut c_void, 1024) };
        if v10 < 0 {
            fail_sleep(b"spduart: read error\n\0".as_ptr());
        }
        unsafe { io_close(fd) };
        if v10 as u32 >= 0x400 {
            fail_sleep(b"spduart: file too big\n\0".as_ptr());
        }
        let end = v10 as usize;
        let mut p = 0usize;
        // Scan for +GCI=XX (upstream loop, index-based).
        let found: (u8, u8);
        loop {
            if p >= end {
                fail_sleep(b"spduart: no GCI setting\n\0".as_ptr());
            }
            while p < end && is_space(unsafe { (*priv_).buf1[p] }) {
                p += 1;
            }
            if p < end && unsafe { (*priv_).buf1[p] } != b'#' {
                while p < end && unsafe { (*priv_).buf1[p] } != b'+' {
                    p += 1;
                }
                if p < end
                    && unsafe { (*priv_).buf1[p] } == b'+'
                    && unsafe { (*priv_).buf1[p + 1] } == b'G'
                    && unsafe { (*priv_).buf1[p + 2] } == b'C'
                    && unsafe { (*priv_).buf1[p + 3] } == b'I'
                    && unsafe { (*priv_).buf1[p + 4] } == b'='
                {
                    p += 5;
                    if p + 1 < 1024
                        && is_xdigit(unsafe { (*priv_).buf1[p] })
                        && is_xdigit(unsafe { (*priv_).buf1[p + 1] })
                    {
                        found = unsafe { ((*priv_).buf1[p], (*priv_).buf1[p + 1]) };
                        break;
                    }
                }
            }
            while p < end && unsafe { (*priv_).buf1[p] } != b'\n' {
                p += 1;
            }
            if p < end && unsafe { (*priv_).buf1[p] } == b'\n' {
                p += 1;
            }
        }
        build_gci_cmd(unsafe { (*priv_).buf2.as_mut_ptr() }, found.0, found.1);
        unsafe {
            Kprintf(b"spduart: sending \"%s\"\n\0".as_ptr(), (*priv_).buf2.as_ptr());
        }
        if send_now(priv_, unsafe { (*priv_).buf2.as_ptr() }, b"OK\0".as_ptr()) < 0 {
            klog(b"spduart: failed to set GCI (2)\n\0".as_ptr());
            continue 'l1;
        }
        break 'l1;
    }
}

extern "C" fn thread_proc(arg: *mut c_void) {
    let priv_ = arg as *mut Internals;
    init_hw(priv_);
    unsafe {
        (*priv_).fcr_cached = 13;
    }
    uart_wr(R_FCR_IIR, 13);
    let mut out_bits: u32 = 0;
    while unsafe { WaitEventFlag((*priv_).ef, 0xf, 17, &mut out_bits) } == 0 {
        let v12 = out_bits;
        unsafe {
            if v12 & 2 != 0 && (*priv_).start_flag == 0 {
                unsafe { SpdIntrDisable(4096) };
                if (*priv_).alarm_1e4_flag != 0 {
                    let _ = timer::cancel_alarm(alarm_cb_1e4, priv_ as *mut c_void);
                    (*priv_).alarm_1e4_flag = 0;
                }
                if (*priv_).alarm_1e6_flag != 0 {
                    let _ = timer::cancel_alarm(alarm_cb_1e6, priv_ as *mut c_void);
                    (*priv_).alarm_1e6_flag = 0;
                }
                (*priv_).signal_pin = 0;
                uart_wr(R_LSR, 0);
                uart_wr(R_LCR, 0x87);
                (*priv_).recv_buf.cur_len = 0;
                (*priv_).recv_buf.off1 = 0;
                (*priv_).recv_buf.off2 = 0;
                (*priv_).send_buf.cur_len = 0;
                (*priv_).send_buf.off1 = 0;
                (*priv_).send_buf.off2 = 0;
                uart_wr(R_LCR, 0x81);
                (*priv_).start_flag = 1;
                (*priv_).stop_flag = 0;
                if (*priv_).shutdown_flag == 0 {
                    (*priv_).mcr_cached = 67;
                    uart_wr(R_MCR, 67);
                    let mut i = 0;
                    while i < 20 {
                        if (*priv_).shutdown_flag != 0 {
                            break;
                        }
                        if ((*priv_).msr_cached >> 4) & LINE_DCD == 0 {
                            (*priv_).mcr_cached = 3;
                            uart_wr(R_MCR, 3);
                            let mut j = 0;
                            while j < 300 {
                                if (*priv_).shutdown_flag != 0 {
                                    break;
                                }
                                DelayThread(10000);
                                j += 1;
                            }
                            break;
                        }
                        DelayThread(100000);
                        i += 1;
                    }
                }
            }
            if (*priv_).start_flag == 0 {
                if v12 & 4 != 0 && (*priv_).dsr_ready_flag != 0 {
                    if spduart_send(priv_) > 0 && (*priv_).send_buf.cur_len >= 257 {
                        (*priv_).modem_ops.snd_len = 1024 - (*priv_).send_buf.cur_len;
                        SetEventFlag((*priv_).modem_ops.evfid, EFP_SEND);
                    }
                }
                if v12 & 8 != 0 {
                    if (*priv_).alarm_1e4_flag != 0 {
                        let _ = timer::cancel_alarm(alarm_cb_1e4, priv_ as *mut c_void);
                        (*priv_).alarm_1e4_flag = 0;
                    }
                    let v10 = (*priv_).recv_buf.cur_len;
                    if v10 >= 257 {
                        (*priv_).modem_ops.rcv_len = v10;
                        SetEventFlag((*priv_).modem_ops.evfid, EFP_RECV);
                    } else {
                        let c = (*priv_).clock_1e4;
                        let _ = timer::set_alarm(&c, alarm_cb_1e4, priv_ as *mut c_void);
                        (*priv_).alarm_1e4_flag = 1;
                    }
                }
            } else if v12 & 1 != 0 {
                (*priv_).shutdown_flag = 0;
                (*priv_).dsr_ready_flag = 0;
                (*priv_).modem_ops.snd_len = 1024;
                (*priv_).signal_pin = 3;
                uart_wr(R_LSR, 3);
                (*priv_).msr_cached = uart_rd(R_SCR);
                dump_msr((*priv_).msr_cached);
                if ((*priv_).msr_cached >> 4) & LINE_DSR != 0 {
                    SetEventFlag((*priv_).modem_ops.evfid, EFP_STARTDONE | EFP_SEND);
                    (*priv_).dsr_ready_flag = 1;
                }
                if ((*priv_).msr_cached >> 4) & LINE_DCD != 0 {
                    SetEventFlag((*priv_).modem_ops.evfid, EFP_CONNECT);
                }
                (*priv_).start_flag = 0;
                let c = (*priv_).clock_1e6;
                let _ = timer::set_alarm(&c, alarm_cb_1e6, priv_ as *mut c_void);
                (*priv_).alarm_1e6_flag = 1;
                SpdIntrEnable(4096);
            }
        }
    }
}

// Modem ops callbacks (sceModemOps function slots as addresses).

extern "C" fn op_start(userdata: *mut c_void, _flags: i32) -> i32 {
    let priv_ = userdata as *mut Internals;
    unsafe {
        (*priv_).stop_flag = 0;
        SetEventFlag((*priv_).ef, 1);
    }
    0
}

extern "C" fn op_stop(userdata: *mut c_void, _flags: i32) -> i32 {
    let priv_ = userdata as *mut Internals;
    unsafe {
        (*priv_).stop_flag = 1;
        SetEventFlag((*priv_).ef, 2);
    }
    0
}

extern "C" fn op_recv(userdata: *mut c_void, ptr: *mut u8, len: i32) -> i32 {
    let priv_ = userdata as *mut Internals;
    let mut total: usize = 0;
    unsafe {
        let mut want = len;
        let cur = (*priv_).recv_buf.cur_len;
        if cur < want {
            want = cur;
        }
        let off2 = ((*priv_).recv_buf.off2 & 0x3ff) as usize;
        let mut first = 1024 - off2;
        if want >= 0 && (want as usize) < first {
            first = want as usize;
        }
        if first > 0 {
            total = first;
            core::ptr::copy_nonoverlapping((*priv_).recv_buf.ptr.add(off2), ptr, first);
            let rest = want as usize - first;
            if rest > 0 {
                core::ptr::copy_nonoverlapping((*priv_).recv_buf.ptr, ptr.add(first), rest);
                total += rest;
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*priv_).recv_buf.cur_len -= total as i32;
            (*priv_).recv_buf.off2 += total as i32;
            (*priv_).modem_ops.rcv_len = (*priv_).recv_buf.cur_len;
            if (*priv_).recv_buf.cur_len < 257 && (*priv_).signal_pin & 2 == 0 {
                (*priv_).signal_pin |= 2;
                uart_wr(R_LSR, (*priv_).signal_pin);
            }
            CpuResumeIntr(state);
        }
    }
    total as i32
}

extern "C" fn op_send(userdata: *mut c_void, ptr: *const u8, len: i32) -> i32 {
    let priv_ = userdata as *mut Internals;
    let mut total: usize = 0;
    unsafe {
        let mut want = len;
        let space = 1024 - (*priv_).send_buf.cur_len;
        if space < want {
            want = space;
        }
        let off1 = ((*priv_).send_buf.off1 & 0x3ff) as usize;
        let mut first = 1024 - off1;
        if want >= 0 && (want as usize) < first {
            first = want as usize;
        }
        if first > 0 {
            total = first;
            core::ptr::copy_nonoverlapping(ptr, (*priv_).send_buf.ptr.add(off1), first);
            let rest = want as usize - first;
            if rest > 0 {
                core::ptr::copy_nonoverlapping(ptr.add(first), (*priv_).send_buf.ptr, rest);
                total += rest;
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            (*priv_).send_buf.cur_len += total as i32;
            (*priv_).send_buf.off1 += total as i32;
            (*priv_).modem_ops.snd_len = 1024 - (*priv_).send_buf.cur_len;
            CpuResumeIntr(state);
        }
        if total > 0 {
            SetEventFlag((*priv_).ef, 4);
        }
    }
    total as i32
}

extern "C" fn op_control(userdata: *mut c_void, code: i32, ptr: *mut u8, len: i32) -> i32 {
    let priv_ = userdata as *mut Internals;
    match code {
        x if x == CC_FLUSH_RXBUF || x == CC_FLUSH_TXBUF || x == CC_GET_DIALCONF => {}
        _ => {
            if len != 4 {
                return -512;
            }
        }
    }
    unsafe {
        match code {
            x if x == CC_GET_THPRI => {
                core::ptr::copy_nonoverlapping(&(*priv_).thpri as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_IF_TYPE => {
                let v: i32 = 1;
                core::ptr::copy_nonoverlapping(&v as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_FLUSH_RXBUF => {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                (*priv_).recv_buf.off1 = 0;
                (*priv_).recv_buf.off2 = 0;
                (*priv_).recv_buf.cur_len = 0;
                (*priv_).modem_ops.rcv_len = 0;
                CpuResumeIntr(state);
                0
            }
            x if x == CC_FLUSH_TXBUF => {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                (*priv_).send_buf.off1 = 0;
                (*priv_).send_buf.off2 = 0;
                (*priv_).send_buf.cur_len = 0;
                (*priv_).modem_ops.snd_len = 1024;
                CpuResumeIntr(state);
                0
            }
            x if x == CC_GET_DIALCONF => {
                let need = cs_len((*priv_).dial.as_ptr(), 1024) + 1;
                if (len as usize) < need {
                    -512
                } else {
                    core::ptr::copy_nonoverlapping((*priv_).dial.as_ptr(), ptr, need);
                    0
                }
            }
            x if x == CC_GET_RX_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).rx_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_TX_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).tx_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_OE_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).overrun_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_PE_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).parity_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_FE_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).framing_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_BO_COUNT => {
                core::ptr::copy_nonoverlapping(&(*priv_).overflow_count as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_PARAM => {
                let mut v25: u32 = PARAM_RTSCTS;
                v25 |= ((*priv_).mcr_cached as u32) << 30 & (PARAM_PARODD | PARAM_PARENB);
                v25 |= ((*priv_).mcr_cached as u32) << 28 & PARAM_CSIZE;
                v25 |= (*priv_).baud as u32;
                v25 |= if (*priv_).mcr_cached & 4 != 0 { PARAM_STOP2 } else { PARAM_STOP1 };
                core::ptr::copy_nonoverlapping(&v25 as *const u32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_GET_LINE => {
                let v26: i32 = (((*priv_).signal_pin as u32) << 4 & (LINE_DTR | LINE_RTS))
                    as i32
                    | (((((*priv_).msr_cached >> 4) as u32)
                        & (LINE_CTS as u32 | LINE_DSR as u32 | LINE_RI as u32 | LINE_DCD as u32))
                        as i32);
                core::ptr::copy_nonoverlapping(&v26 as *const i32 as *const u8, ptr, 4);
                0
            }
            x if x == CC_SET_THPRI => {
                let priority = core::ptr::read_unaligned(ptr as *const i32);
                let mut v6: i32 = 0;
                if (*priv_).thread_id > 0 {
                    v6 = ChangeThreadPriority((*priv_).thread_id, priority);
                    if v6 == 0 {
                        (*priv_).thpri = priority;
                    }
                }
                if (*priv_).thread_id <= 0 || v6 == -413 {
                    if (priority as u32).wrapping_sub(9) < 0x73 {
                        (*priv_).thpri = priority;
                    }
                }
                v6
            }
            x if x == CC_SET_PARAM => {
                let v25 = core::ptr::read_unaligned(ptr as *const u32);
                let v17 = set_baud((v25 & PARAM_SPEED_MASK) as i32);
                if v17 == 0 {
                    return -512;
                }
                if v25 & PARAM_STOP1 == 0 || v25 & (PARAM_XON | PARAM_XOFF) != 0 {
                    return -512;
                }
                if v25 & PARAM_PARODD != 0 || v25 & PARAM_RTSCTS == 0 {
                    return -512;
                }
                (*priv_).mcr_cached &= 0x40;
                (*priv_).mcr_cached |= ((v25 & (PARAM_PARODD | PARAM_PARENB)) >> 30) as u8;
                (*priv_).mcr_cached |= ((v25 & PARAM_CSIZE) >> 28) as u8;
                (*priv_).mcr_cached |= ((v25 & PARAM_STOPS_MASK) >> 27) as u8;
                (*priv_).mcr_cached |= 0x80;
                uart_wr(R_MCR, (*priv_).mcr_cached);
                uart_wr(R_THR_RBR, v17 as u8);
                uart_wr(R_FCR_IIR, ((v17 >> 8) & 0xff) as u8);
                (*priv_).mcr_cached &= !0x80;
                uart_wr(R_MCR, (*priv_).mcr_cached);
                0
            }
            x if x == CC_SET_LINE => {
                let v26 = core::ptr::read_unaligned(ptr as *const u32);
                if v26 & !(LINE_DTR | LINE_RTS) != 0 {
                    return -512;
                }
                (*priv_).signal_pin &= !3;
                (*priv_).signal_pin |= ((v26 & (LINE_DTR | LINE_RTS)) >> 4) as u8;
                uart_wr(R_LSR, (*priv_).signal_pin);
                0
            }
            _ => -513,
        }
    }
}

extern "C" fn shutdown_cb() {
    unsafe {
        (*internals()).shutdown_flag = 1;
    }
}

#[inline(never)]
fn print_version() -> i32 {
    klog(b"SPDUART (Version 2.26.0)\n\0".as_ptr());
    MODULE_NO_RESIDENT_END
}

#[inline(never)]
fn print_usage() -> i32 {
    klog(b"Usage: spduart [-probe] [-nogci] [baud=<baud>] [trig=<trig>] [gci=<gci>] [thpri=<prio>] [thstack=<stack>] [dial=<dial>]\n\0".as_ptr());
    MODULE_NO_RESIDENT_END
}

/// Exported `spduart_2_deinit` (ordinal 2).
#[no_mangle]
pub extern "C" fn spduart_2_deinit(a1: i32) {
    if a1 == 0 && spd_rev3() & SPD_CAPS_UART != 0 {
        uart_wr(R_CR2, 0x84);
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `spduart` v1.1 export table (defined in asm below).
    static _exp_spduart: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_spduart))
}

#[inline(never)]
fn cstr_eq(a: *const u8, b: &[u8]) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            let cb = if i < b.len() { b[i] } else { 0 };
            if ca != cb {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn cstr_prefix(a: *const u8, prefix: &[u8]) -> bool {
    unsafe {
        let mut i = 0;
        while i < prefix.len() {
            if *a.add(i) != prefix[i] {
                return false;
            }
            i += 1;
        }
        true
    }
}

fn module_start(argc: i32, argv: *const *const u8) -> i32 {
    let priv_ = internals();
    let mut probe = 0;
    unsafe {
        (*priv_).thpri = 40;
        (*priv_).thstack = 0x2000;
        (*priv_).dial[0] = 0;
        (*priv_).baud = 115200;
        (*priv_).trig = 8;
    }
    let mut ac = 1;
    while ac < argc {
        let arg = unsafe { *argv.add(ac as usize) };
        if cstr_eq(arg, b"-help") {
            return print_usage();
        } else if cstr_eq(arg, b"-version") {
            return print_version();
        } else if cstr_eq(arg, b"-probe") {
            probe = 1;
        } else if cstr_eq(arg, b"-nogci") {
            unsafe { (*priv_).nogci = 1 };
        } else if cstr_prefix(arg, b"dial=") {
            unsafe {
                let src = arg.add(5);
                let mut i = 0;
                while i < 1023 && *src.add(i) != 0 {
                    (*priv_).dial[i] = *src.add(i);
                    i += 1;
                }
                (*priv_).dial[i] = 0;
            }
        } else if cstr_prefix(arg, b"gci=") {
            let v7 = unsafe { arg.add(4) };
            if !is_xdigit(unsafe { *v7 }) || !is_xdigit(unsafe { *v7.add(1) }) {
                return print_usage();
            }
            unsafe {
                (*priv_).gci[0] = *v7;
                (*priv_).gci[1] = *v7.add(1);
            }
        } else if cstr_prefix(arg, b"thpri=") {
            let v7 = unsafe { arg.add(6) };
            if !is_digit(unsafe { *v7 }) {
                return print_usage();
            }
            let v11 = parse_decimal(v7);
            if (v11 as u32).wrapping_sub(9) >= 0x73 {
                return print_usage();
            }
            unsafe { (*priv_).thpri = v11 };
            // Shared tail check (upstream falls through).
            let mut p = v7;
            unsafe {
                while *p != 0 && is_digit(*p) {
                    p = p.add(1);
                }
                if *p != 0 {
                    return print_usage();
                }
            }
        } else if cstr_prefix(arg, b"thstack=") {
            let mut v7 = unsafe { arg.add(8) };
            if !is_digit(unsafe { *v7 }) {
                return print_usage();
            }
            let mut stack = parse_decimal(v7);
            unsafe {
                while *v7 != 0 && is_digit(*v7) {
                    v7 = v7.add(1);
                }
            }
            if cstr_eq(v7, b"KB") {
                stack <<= 10;
                unsafe { (*priv_).thstack = stack };
            } else {
                unsafe { (*priv_).thstack = stack };
                if unsafe { *v7 } != 0 {
                    return print_usage();
                }
            }
        } else if cstr_prefix(arg, b"baud=") {
            let v7 = unsafe { arg.add(5) };
            if !is_digit(unsafe { *v7 }) {
                return print_usage();
            }
            let baud = parse_decimal(v7);
            unsafe { (*priv_).baud = baud };
            if set_baud(baud) == 0 {
                return print_usage();
            }
            let mut p = v7;
            unsafe {
                while *p != 0 && is_digit(*p) {
                    p = p.add(1);
                }
                if *p != 0 {
                    return print_usage();
                }
            }
        } else if cstr_prefix(arg, b"trig=") {
            let v7 = unsafe { arg.add(5) };
            if !is_digit(unsafe { *v7 }) {
                return print_usage();
            }
            let v11 = parse_decimal(v7);
            match v11 {
                1 | 4 | 8 | 14 => unsafe { (*priv_).trig = v11 },
                _ => return print_usage(),
            }
            let mut p = v7;
            unsafe {
                while *p != 0 && is_digit(*p) {
                    p = p.add(1);
                }
                if *p != 0 {
                    return print_usage();
                }
            }
        } else {
            return print_usage();
        }
        ac += 1;
    }
    if spd_rev3() & SPD_CAPS_UART == 0 {
        klog(b"spduart: SPEED-UART not found\n\0".as_ptr());
        return 1;
    }
    klog(b"spduart: SPEED-UART detected\n\0".as_ptr());
    if probe != 0 {
        return 5;
    }
    let mut v2: i32 = 0;
    if unsafe { RegisterLibraryEntries(exp_ptr()) } != 0 {
        klog(b"spduart: module already loaded\n\0".as_ptr());
    } else {
        unsafe {
            Kprintf(
                b"spduart: thpri=%d baud=%d trig=%d\n\0".as_ptr(),
                (*priv_).thpri,
                (*priv_).baud,
                (*priv_).trig,
            );
        }
        unsafe {
            (*priv_).recv_buf.ptr = (*priv_).buf1.as_mut_ptr();
            (*priv_).send_buf.ptr = (*priv_).buf2.as_mut_ptr();
            (*priv_).start_flag = 1;
            (*priv_).stop_flag = 0;
        }
        do_init_dev9(priv_);
        let mut detected = false;
        let mut iter = 0;
        while iter < 30 {
            let scr = uart_rd(R_SCR);
            unsafe { (*priv_).msr_cached = scr };
            if (scr >> 4) & LINE_DSR != 0 {
                detected = true;
                klog(b"spduart: Modem module detected\n\0".as_ptr());
                unsafe { Dev9RegisterPowerOffHandler(1, Some(shutdown_cb)) };
                let ev = prussia_iop_kernel::eventflag::EventFlagConfig { attr: 0, option: 0, bits: 0 };
                let ef = unsafe { CreateEventFlag(&ev as *const _ as *const c_void) };
                unsafe { (*priv_).ef = ef };
                if ef > 0 {
                    match Thread::spawn_with_stack(thread_proc, unsafe { (*priv_).thpri }, unsafe { (*priv_).thstack } as u32) {
                        Ok(th) => {
                            let tid = th.id();
                            unsafe { (*priv_).thread_id = tid };
                            if th.start(priv_ as *mut c_void).is_ok() {
                                core::mem::forget(th);
                                unsafe { SpdIntrDisable(4096) };
                                unsafe { SpdRegisterIntrHandler(12, Some(dev9_intr_cb)) };
                                unsafe {
                                    (*priv_).clock_1e4 = timer::usec_to_sysclock(10000);
                                    (*priv_).clock_1e6 = timer::usec_to_sysclock(1_000_000);
                                    let ops = &mut (*priv_).modem_ops;
                                    ops.forw = core::ptr::null_mut();
                                    ops.back = core::ptr::null_mut();
                                    ops.module_name = b"spduart\0".as_ptr();
                                    ops.vendor_name = b"SCE\0".as_ptr();
                                    ops.device_name = b"Modem (Network Adaptor)\0".as_ptr();
                                    ops.bus_type = 5;
                                    ops.bus_loc = [0; 31];
                                    ops.prot_ver = 0;
                                    ops.impl_ver = 0;
                                    ops.priv_ = priv_ as *mut c_void;
                                    ops.evfid = 0;
                                    ops.rcv_len = 0;
                                    ops.snd_len = 0;
                                    ops.start = op_start as usize;
                                    ops.stop = op_stop as usize;
                                    ops.recv = op_recv as usize;
                                    ops.send = op_send as usize;
                                    ops.control = op_control as usize;
                                    ops.reserved = [0; 4];
                                }
                                if unsafe { sceModemRegisterDevice(&mut (*priv_).modem_ops) } >= 0 {
                                    return MODULE_RESIDENT_END;
                                }
                                v2 += 1;
                                unsafe { TerminateThread(tid) };
                            }
                            v2 += 1;
                            unsafe { DeleteThread(tid) };
                        }
                        Err(_) => {}
                    }
                    v2 += 1;
                    unsafe { DeleteEventFlag((*priv_).ef) };
                }
                break;
            }
            unsafe { DelayThread(100000) };
            iter += 1;
        }
        let _ = detected;
        klog(b"spduart: Modem module NOT detected\n\0".as_ptr());
        deinit_hw();
        unsafe { ReleaseLibraryEntries(exp_ptr()) };
    }
    unsafe {
        Kprintf(b"spduart: not resident end (fail%d)\n\0".as_ptr(), v2);
    }
    MODULE_NO_RESIDENT_END
}

fn module_stop() -> i32 {
    let priv_ = internals();
    unsafe {
        if (*priv_).start_flag == 0 && (*priv_).stop_flag == 0 {
            klog(b"spduart: can't unload (busy)\n\0".as_ptr());
            return MODULE_REMOVABLE_END;
        }
        sceModemUnregisterDevice(&mut (*priv_).modem_ops);
        TerminateThread((*priv_).thread_id);
    }
    unsafe {
        DeleteThread((*priv_).thread_id);
        DeleteEventFlag((*priv_).ef);
        if (*priv_).alarm_1e4_flag != 0 {
            let _ = timer::cancel_alarm(alarm_cb_1e4, priv_ as *mut c_void);
        }
        if (*priv_).alarm_1e6_flag != 0 {
            let _ = timer::cancel_alarm(alarm_cb_1e6, priv_ as *mut c_void);
        }
        Dev9RegisterPowerOffHandler(1, None);
        ReleaseLibraryEntries(exp_ptr());
        unsafe { SpdIntrDisable(4096) };
    }
    deinit_hw();
    MODULE_NO_RESIDENT_END
}

#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if argc >= 0 {
        let av = argv as *const *const u8;
        module_start(argc, av)
    } else {
        module_stop()
    }
}

// spduart v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_spduart\n",
    "_exp_spduart:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"spduart\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word spduart_2_deinit\n",
    ".word _retonly\n",
    ".word 0\n",
);
