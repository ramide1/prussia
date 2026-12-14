//! EE on-chip serial port (SIO), ported from ps2sdk's
//! `ee/kernel/src/sio.c` (Academic Free License 2.0).
//!
//! Note: [`crate::EEOut`] writes to the same TXFIFO register
//! (`0x1000_f180`) without any init; on real hardware the port needs
//! [`init`] (baud clock, FIFOs) before TX/RX behave. On PCSX2 the
//! TXFIFO writes are logged regardless (EE console), which is why the
//! uninitialised `EEOut` works there.

use core::fmt;
use core::ptr;

/// Line Control Register.
const SIO_LCR: usize = 0x1000_f100;
/// Interrupt Enable Register.
const SIO_IER: usize = 0x1000_f120;
/// Interrupt Status Register.
const SIO_ISR: usize = 0x1000_f130;
/// FIFO Control Register.
const SIO_FCR: usize = 0x1000_f140;
/// Baud Rate Control Register.
const SIO_BGR: usize = 0x1000_f150;
/// Transmit FIFO (byte register).
const SIO_TXFIFO: usize = 0x1000_f180;
/// Receive FIFO (byte register).
const SIO_RXFIFO: usize = 0x1000_f1c0;

/// EE CPU clock used for the baud divider (ps2sdk `CPUCLK`).
const CPUCLK: u32 = 294_912_000;

fn read32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

fn write32(addr: usize, val: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

fn read8(addr: usize) -> u8 {
    unsafe { ptr::read_volatile(addr as *const u8) }
}

fn write8(addr: usize, val: u8) {
    unsafe { ptr::write_volatile(addr as *mut u8, val) }
}

/// Initialise the SIO port (`sio_init` in ps2sdk): line control bits
/// (ueps/upen/usbl/umode, each masked to its low bit), FIFOs reset then
/// enabled, interrupts off, baud divisor from `CPUCLK / (baudrate*256)`.
pub fn init(baudrate: u32, lcr_ueps: u8, lcr_upen: u8, lcr_usbl: u8, lcr_umode: u8) {
    let baudrate = if baudrate == 0 { 115200 } else { baudrate };
    write32(
        SIO_LCR,
        (1 << 5)
            | (((lcr_ueps & 1) as u32) << 4)
            | (((lcr_upen & 1) as u32) << 3)
            | (((lcr_usbl & 1) as u32) << 2)
            | (lcr_umode & 1) as u32,
    );
    write32(SIO_IER, 0);
    // Reset FIFOs (FRSTE|RFRST|TFRST = 0x07 in ps2sdk's flags), then enable.
    write32(SIO_FCR, 0x07);
    write32(SIO_FCR, 0);

    let mut brd = CPUCLK / (baudrate * 256);
    let mut bclk: u32 = 0;
    loop {
        if brd < 256 {
            break;
        }
        bclk += 1;
        if bclk >= 4 {
            break;
        }
        brd /= 4;
    }
    write32(SIO_BGR, (bclk << 8) | brd);
}

/// Last byte sent via [`putc`], for the CR-before-LF hack (as in ps2sdk).
static mut LAST_PUTC: u8 = 0;

/// Send one byte, blocking while the TX FIFO reports full; `\n` is
/// preceded by `\r` unless the previous byte already was `\r`.
pub fn putc(c: u8) {
    if c == b'\n' && unsafe { LAST_PUTC } != b'\r' {
        putc(b'\r');
    }
    while read32(SIO_ISR) & 0xf000 == 0x8000 {}
    write8(SIO_TXFIFO, c);
    unsafe { LAST_PUTC = c };
}

/// Receive one byte without blocking; `None` if the RX FIFO is empty.
pub fn getc() -> Option<u8> {
    if read32(SIO_ISR) & 0xf00 != 0 {
        let b = read8(SIO_RXFIFO);
        write32(SIO_ISR, 7);
        Some(b)
    } else {
        None
    }
}

/// Receive one byte, blocking until available.
pub fn getc_blocking() -> u8 {
    loop {
        if let Some(b) = getc() {
            return b;
        }
    }
}

/// Send a byte slice; returns the number of bytes sent.
pub fn write_bytes(buf: &[u8]) -> usize {
    for &b in buf {
        putc(b);
    }
    buf.len()
}

/// Receive up to `buf.len()` bytes without blocking; returns count.
pub fn read_bytes(buf: &mut [u8]) -> usize {
    let mut i = 0;
    while i < buf.len() {
        match getc() {
            Some(b) => {
                buf[i] = b;
                i += 1;
            }
            None => break,
        }
    }
    i
}

/// Send a string followed by CR LF (ps2sdk `sio_puts`).
pub fn puts(s: &str) -> usize {
    let n = write_bytes(s.as_bytes());
    putc(b'\r');
    putc(b'\n');
    n + 2
}

/// Discard all currently received bytes (ps2sdk `sio_flush`).
pub fn flush_rx() {
    while read32(SIO_ISR) & 0xf00 != 0 {
        let _ = read8(SIO_RXFIFO);
    }
}

/// Read a line blocking, until CR or LF (not included); returns bytes read.
pub fn read_line_blocking(buf: &mut [u8]) -> usize {
    let mut i = 0;
    loop {
        let c = getc_blocking();
        if c == b'\n' || c == b'\r' || i >= buf.len() {
            break;
        }
        buf[i] = c;
        i += 1;
    }
    i
}

/// `fmt::Write` over the SIO port; see [`putc`].
pub struct SioOut;

impl fmt::Write for SioOut {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        write_bytes(s.as_bytes());
        Ok(())
    }
}
