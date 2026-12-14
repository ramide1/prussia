//! SIOR EE-side RPC server (ps2sdk `sior_rpc.c` port): IOP modules
//! (`sior.irx`) forward serial-port operations to the EE's on-chip
//! SIO via this server. Function codes 1-10 (`SIOR_INIT` ..
//! `SIOR_FLUSH`); bulk data pointers are IOP addresses accessed
//! through the EE uncached IOP window (`0xBC00_0000`), as upstream.
//! EE kernel threads run privileged, so no `ee_kmode_enter` shim is
//! needed; the DI/EI pairs become `interrupts::free`.

use prussia_kernel::thread::Thread;
use prussia_sif::{Result, SifError};

/// SIOR service id (`SIOR_IRX`).
pub const SIOR_IRX: i32 = 0x0C00_1510;

/// `SIOR_INIT`.
pub const CMD_INIT: i32 = 1;
/// `SIOR_PUTC`.
pub const CMD_PUTC: i32 = 2;
/// `SIOR_GETC`.
pub const CMD_GETC: i32 = 3;
/// `SIOR_GETCBLOCK`.
pub const CMD_GETC_BLOCK: i32 = 4;
/// `SIOR_WRITE`.
pub const CMD_WRITE: i32 = 5;
/// `SIOR_READ`.
pub const CMD_READ: i32 = 6;
/// `SIOR_PUTS`.
pub const CMD_PUTS: i32 = 7;
/// `SIOR_PUTSN`.
pub const CMD_PUTSN: i32 = 8;
/// `SIOR_GETS`.
pub const CMD_GETS: i32 = 9;
/// `SIOR_FLUSH`.
pub const CMD_FLUSH: i32 = 10;

/// EE mapped IOP memory base (`IOP_MEM`).
const IOP_MEM: usize = 0xBC00_0000;
/// Upper bound for NUL-terminated IOP strings.
const MAX_STRLEN: usize = 4096;

#[repr(C, align(16))]
struct ReqBuf([u8; 128]);

static mut SERVER: prussia_sif::server::ServerData = prussia_sif::server::ServerData::new();
static mut QUEUE: prussia_sif::server::DataQueue = prussia_sif::server::DataQueue {
    thread_id: -1,
    active: 0,
    link: core::ptr::null_mut(),
    start: core::ptr::null_mut(),
    end: core::ptr::null_mut(),
    next: core::ptr::null_mut(),
};
static mut BUF: ReqBuf = ReqBuf([0; 128]);
static mut THREAD_ID: i32 = 0;

fn word_at(data: &[u8], off: usize) -> i32 {
    if data.len() < off + 4 {
        return 0;
    }
    i32::from_ne_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
}

/// Read a NUL-terminated string from IOP memory (bounded).
fn iop_cstr(addr: u32, dst: &mut [u8]) -> usize {
    let mut n = 0usize;
    prussia_rt::interrupts::free(|| {
        let mut p = (addr as usize).wrapping_add(IOP_MEM) as *const u8;
        while n < dst.len() && n < MAX_STRLEN {
            let c = unsafe { core::ptr::read_volatile(p) };
            dst[n] = c;
            n += 1;
            if c == 0 {
                break;
            }
            p = unsafe { p.add(1) };
        }
    });
    if n > 0 && dst[n - 1] == 0 {
        n - 1
    } else {
        n
    }
}

fn sior_rpc(req: &mut prussia_sif::server::RpcRequest) -> *const u8 {
    let data = req.data_slice();
    let mut res: i32 = 0;
    match req.number {
        CMD_INIT => {
            let baudrate = word_at(data, 0) as u32;
            let byte = |off: usize| if data.len() > off { data[off] } else { 0 };
            prussia_debug::sio::init(baudrate, byte(4), byte(5), byte(6), byte(7));
        }
        CMD_PUTC => {
            let c = word_at(data, 0);
            prussia_debug::sio::putc(c as u8);
            res = c;
        }
        CMD_GETC => {
            res = prussia_debug::sio::getc().map(|b| b as i32).unwrap_or(-1);
        }
        CMD_GETC_BLOCK => {
            res = prussia_debug::sio::getc_blocking() as i32;
        }
        CMD_WRITE => {
            let addr = word_at(data, 0) as u32;
            let len = word_at(data, 4).max(0) as usize;
            let mut buf = [0u8; MAX_STRLEN];
            let n = core::cmp::min(len, buf.len());
            prussia_rt::interrupts::free(|| {
                let src = (addr as usize).wrapping_add(IOP_MEM) as *const u8;
                for i in 0..n {
                    buf[i] = unsafe { core::ptr::read_volatile(src.add(i)) };
                }
            });
            res = prussia_debug::sio::write_bytes(&buf[..n]) as i32;
        }
        CMD_READ => {
            let addr = word_at(data, 0) as u32;
            let len = word_at(data, 4).max(0) as usize;
            let mut buf = [0u8; MAX_STRLEN];
            let n = core::cmp::min(len, buf.len());
            let got = prussia_debug::sio::read_bytes(&mut buf[..n]);
            prussia_rt::interrupts::free(|| {
                let dst = (addr as usize).wrapping_add(IOP_MEM) as *mut u8;
                for i in 0..got {
                    unsafe { core::ptr::write_volatile(dst.add(i), buf[i]) };
                }
            });
            res = got as i32;
        }
        CMD_PUTS => {
            let addr = word_at(data, 0) as u32;
            let mut buf = [0u8; MAX_STRLEN];
            let n = iop_cstr(addr, &mut buf);
            let sent = prussia_debug::sio::write_bytes(&buf[..n]);
            prussia_debug::sio::putc(b'\r');
            prussia_debug::sio::putc(b'\n');
            res = (sent + 2) as i32;
        }
        CMD_PUTSN => {
            let addr = word_at(data, 0) as u32;
            let mut buf = [0u8; MAX_STRLEN];
            let n = iop_cstr(addr, &mut buf);
            res = prussia_debug::sio::write_bytes(&buf[..n]) as i32;
        }
        CMD_GETS => {
            let addr = word_at(data, 0) as u32;
            let mut buf = [0u8; MAX_STRLEN];
            let n = prussia_debug::sio::read_line_blocking(&mut buf);
            prussia_rt::interrupts::free(|| {
                let dst = (addr as usize).wrapping_add(IOP_MEM) as *mut u8;
                for i in 0..n {
                    unsafe { core::ptr::write_volatile(dst.add(i), buf[i]) };
                }
                unsafe { core::ptr::write_volatile(dst.add(n), 0) };
            });
            // Upstream returns `(int)sio_gets(p)` -- the buffer
            // pointer cast to int. Preserved for wire parity.
            res = addr as i32;
        }
        CMD_FLUSH => {
            prussia_debug::sio::flush_rx();
        }
        _ => {}
    }
    if !req.data.is_null() && req.size >= 4 {
        unsafe {
            core::ptr::write(req.data as *mut i32, res);
        }
    }
    req.data
}

extern "C" fn sior_thread_main(_arg: *mut core::ffi::c_void) -> ! {
    let _ = prussia_sif::rpc::init();
    let queue = || -> &'static mut prussia_sif::server::DataQueue {
        unsafe { &mut *core::ptr::addr_of_mut!(QUEUE) }
    };
    prussia_sif::server::set_rpc_queue(queue(), prussia_kernel::thread::current_id());
    let server = unsafe { &mut *core::ptr::addr_of_mut!(SERVER) };
    let buf = unsafe { core::ptr::addr_of_mut!(BUF) as *mut u8 };
    prussia_sif::server::register_rpc(server, SIOR_IRX, sior_rpc, buf, 128, queue());
    prussia_sif::server::rpc_loop(queue())
}

/// Start the SIOR RPC loop thread (`SIOR_Init(priority)`); upstream
/// keeps an internal 4 KiB stack, here the caller supplies it.
/// A second call is a no-op returning `Ok(0)`, as upstream.
pub fn init(priority: i32, stack: &'static mut [u8]) -> Result<i32> {
    unsafe {
        if core::ptr::read_volatile(core::ptr::addr_of!(THREAD_ID)) != 0 {
            return Ok(0);
        }
    }
    let thread =
        Thread::create(sior_thread_main, stack, priority).map_err(|e| SifError(e.0))?;
    let tid = thread.id();
    thread
        .start(core::ptr::null_mut())
        .map_err(|e| SifError(e.0))?;
    core::mem::forget(thread);
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(THREAD_ID), tid);
    }
    Ok(tid)
}
