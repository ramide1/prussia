//! `udptty` IOP module (ps2sdk `iop/network/udptty` port,
//! v2.1): a plain ioman character/console device `tty`
//! whose writes are broadcast as UDP datagrams to port
//! 18194 (255.255.255.255) through the ps2ip socket surface.
//! On load it replaces fds 0/1/2 with `tty00:` opens, so IOP
//! `printf` output goes to the network. Exports (`udptty`
//! v1.1): only `_shutdown` (slot 2) besides `_start`.
//!
//! Deviations: the write mutex is a binary semaphore
//! (initial=max=1) instead of `CreateMutex` (no mutex
//! wrapper in `prussia_iop_kernel`; same non-reentrant
//! lock semantics for this use). The `KPRTTY`
//! kernel-printf redirect is ported (upstream builds it
//! by default): `KprintfSet` swaps the kernel handler for
//! one that formats through the sysclib `prnt` engine and
//! wakes a thread which writes the buffer to fd 1.
//! `udp_send` always reports `size` bytes consumed even
//! when the send fails, exactly like upstream (avoids the
//! stdio short-write retry loop).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o udptty.irx target/iop/release/prussia_iop_udptty`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_open, io_write, iSetEventFlag, prnt, CpuInvokeInKmodeVa, Kprintf, KprintfSet,
    QueryIntrContext, RegisterLibraryEntries, SetEventFlag, WaitEventFlag,
};
use prussia_iop_kernel::eventflag::{EventFlag, EventFlagConfig, EA_SINGLE, WEF_AND, WEF_CLEAR};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_CHAR, IOP_DT_CONS,
};
use prussia_iop_kernel::sema::{Sema, SemaConfig};
use prussia_iop_rt::imports::{ipaddr_addr, lwip_close, lwip_sendto, lwip_socket, IrxExportTable};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("udptty", 2, 1);

/// Broadcast UDP port (upstream 18194).
const UDP_PORT_BE: [u8; 2] = [0x47, 0x26]; // htons(18194)
/// `AF_INET`.
const AF_INET: i32 = 2;
/// `SOCK_DGRAM`.
const SOCK_DGRAM: i32 = 2;
/// `IPPROTO_UDP`.
const IPPROTO_UDP: i32 = 17;
/// errno EIO.
const EIO: i32 = 5;

static mut UDP_SOCKET: i32 = -1;
static mut TTY_SEMA: i32 = -1;

#[inline(never)]
fn udp_socket() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(UDP_SOCKET))
}

#[inline(never)]
fn tty_sema() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(TTY_SEMA))
}

/// `udp_send`: broadcast `buf[..size]`; always returns
/// `size` (upstream contract, see crate docs).
#[inline(never)]
fn udp_send(buf: *const u8, size: usize) -> i32 {
    unsafe {
        // struct sockaddr_in on the stack (16 bytes).
        let mut peer = [0u8; 16];
        core::ptr::write_unaligned(peer.as_mut_ptr() as *mut u16, AF_INET as u16);
        peer[2] = UDP_PORT_BE[0];
        peer[3] = UDP_PORT_BE[1];
        let addr = ipaddr_addr(b"255.255.255.255\0".as_ptr());
        core::ptr::copy_nonoverlapping((&addr as *const u32) as *const u8, peer.as_mut_ptr().add(4), 4);
        let _ = lwip_sendto(*udp_socket(), buf, size as i32, 0, peer.as_ptr(), 16);
    }
    size as i32
}

extern "C" fn tty_init(_device: *mut IopDevice) -> i32 {
    match Sema::create(SemaConfig::counting(1, 1)) {
        Ok(s) => {
            unsafe {
                *tty_sema() = s.id();
            }
            core::mem::forget(s);
            0
        }
        Err(_) => -1,
    }
}

extern "C" fn tty_deinit(_device: *mut IopDevice) -> i32 {
    unsafe {
        let id = *tty_sema();
        if id >= 0 {
            let s = Sema::from_id(id);
            let _ = s.delete();
            *tty_sema() = -1;
        }
    }
    0
}

extern "C" fn tty_stdout_fd(_f: *mut IopFile) -> i32 {
    1
}

extern "C" fn tty_open(_f: *mut IopFile, _name: *const u8, _flags: i32) -> i32 {
    1
}

extern "C" fn tty_write(_file: *mut IopFile, buf: *const u8, size: i32) -> i32 {
    unsafe {
        let id = *tty_sema();
        if id >= 0 {
            let s = Sema::from_id(id);
            let _ = s.wait();
            let res = udp_send(buf, size.max(0) as usize);
            let _ = s.signal();
            core::mem::forget(s);
            return res;
        }
    }
    udp_send(buf, size.max(0) as usize)
}

extern "C" fn ret_eio_read(_f: *mut IopFile, _ptr: *mut u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_file(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn ret_eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_lseek(_f: *mut IopFile, _pos: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn ret_eio_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn ret_eio_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    -EIO
}
extern "C" fn ret_eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    -EIO
}
extern "C" fn ret_eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    -EIO
}

static TTY_OPS: IopDeviceOps = IopDeviceOps {
    init: tty_init,
    deinit: tty_deinit,
    format: ret_eio_file,
    open: tty_open,
    close: tty_stdout_fd,
    read: ret_eio_read,
    write: tty_write,
    lseek: ret_eio_lseek,
    ioctl: ret_eio_ioctl,
    remove: ret_eio_str,
    mkdir: ret_eio_str,
    rmdir: ret_eio_str,
    dopen: ret_eio_str,
    dclose: ret_eio_file,
    dread: ret_eio_dread,
    getstat: ret_eio_getstat,
    chstat: ret_eio_chstat,
};

static mut TTY_DEVICE: IopDevice = IopDevice {
    name: b"tty\0".as_ptr(),
    device_type: IOP_DT_CHAR | IOP_DT_CONS,
    version: 1,
    desc: b"TTY via SMAP UDP\0".as_ptr(),
    ops: core::ptr::addr_of!(TTY_OPS),
};

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `_shutdown` (export 2): close the UDP socket.
#[no_mangle]
pub extern "C" fn _shutdown() -> i32 {
    unsafe {
        lwip_close(*udp_socket());
    }
    0
}

extern "C" {
    /// `udptty` v1.1 export table (defined in asm below).
    static _exp_udptty: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_udptty))
}

#[inline(never)]
fn redirect_stdio() {
    unsafe {
        // FIO_O_RDWR for fd 0 (upstream 0x1000 | O_RDWR: the
        // 0x1000 bit is IOP console-mode flag for open).
        let _ = io_close(0);
        let _ = io_open(b"tty00:\0".as_ptr(), 0x1000 | 0x0002);
        let _ = io_close(1);
        let _ = io_open(b"tty00:\0".as_ptr(), 0x0001);
        let _ = io_close(2);
        let _ = io_open(b"tty00:\0".as_ptr(), 0x0001);
    }
}

// --- KPRTTY: kernel-printf redirect (upstream `#ifdef KPRTTY`) ---

/// `PRNT_IO_BEGIN`.
const PRNT_IO_BEGIN: i32 = 0x200;
/// `PRNT_IO_END`.
const PRNT_IO_END: i32 = 0x201;
/// `KPR_BUFFER_SIZE`.
const KPR_BUFFER_SIZE: usize = 0x1000;

/// `KprArg`.
#[repr(C)]
struct KprArg {
    eflag: i32,
    bsize: i32,
    kpbuf: *mut u8,
    prpos: i32,
    calls: i32,
}

static mut KPRARG: KprArg = KprArg {
    eflag: 0,
    bsize: 0,
    kpbuf: core::ptr::null_mut(),
    prpos: 0,
    calls: 0,
};
static mut KPRBUFFER: [u8; KPR_BUFFER_SIZE] = [0; KPR_BUFFER_SIZE];

#[inline(never)]
fn kprarg() -> *mut KprArg {
    core::hint::black_box(core::ptr::addr_of_mut!(KPRARG))
}

#[inline(never)]
fn kprbuffer() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(KPRBUFFER)) as *mut u8
}

/// `PrntFunc`: printf callback collecting into the KPRTTY buffer.
extern "C" fn prnt_func(context: *mut c_void, chr: i32) {
    let kpa = context as *mut KprArg;
    unsafe {
        match chr {
            0 => {}
            PRNT_IO_BEGIN => (*kpa).calls += 1,
            PRNT_IO_END => {}
            _ => {
                if chr == b'\n' as i32 {
                    prnt_func(context, b'\r' as i32);
                }
                if (*kpa).prpos < (*kpa).bsize {
                    *(*kpa).kpbuf.add((*kpa).prpos as usize) = chr as u8;
                    (*kpa).prpos += 1;
                }
            }
        }
    }
}

/// `Kprnt`: format in kernel mode through the sysclib engine.
extern "C" fn kprnt(context: *mut c_void, format: *const u8, arg: *mut c_void) -> i32 {
    if !format.is_null() {
        unsafe {
            prnt(
                prnt_func as *mut c_void,
                context,
                format,
                arg,
            );
        }
    }
    0
}

/// `Kprintf_Handler`: kernel-printf callback (installed with `KprintfSet`).
extern "C" fn kprintf_handler(context: *mut c_void, format: *const u8, ap: *mut c_void) -> i32 {
    let kpa = context as *mut KprArg;
    let res = unsafe {
        CpuInvokeInKmodeVa(
            kprnt as *const c_void,
            kpa as *mut c_void,
            format,
            ap,
        )
    };
    unsafe {
        if QueryIntrContext() != 0 {
            iSetEventFlag((*kpa).eflag, 1);
        } else {
            SetEventFlag((*kpa).eflag, 1);
        }
    }
    res
}

/// `KPRTTY_Thread`: flush the collected buffer to fd 1.
extern "C" fn kprtty_thread(args: *mut c_void) {
    let kpa = args as *mut KprArg;
    loop {
        let mut flags: u32 = 0;
        unsafe {
            WaitEventFlag((*kpa).eflag, 1, WEF_AND | WEF_CLEAR, &mut flags);
            if (*kpa).prpos != 0 {
                io_write(1, (*kpa).kpbuf as *const c_void, (*kpa).prpos as u32);
                (*kpa).prpos = 0;
            }
        }
    }
}

/// `kprtty_init`: eventflag + thread + handler install.
fn kprtty_init() {
    let kpa = kprarg();
    let ef = match EventFlag::create(EventFlagConfig {
        attr: EA_SINGLE,
        option: 0,
        bits: 0,
    }) {
        Ok(ef) => ef,
        Err(_) => return,
    };
    let eflag = ef.id();
    core::mem::forget(ef);
    unsafe {
        (*kpa).eflag = eflag;
        (*kpa).bsize = KPR_BUFFER_SIZE as i32;
        (*kpa).kpbuf = kprbuffer();
        (*kpa).prpos = 0;
        (*kpa).calls = 0;
    }
    if let Ok(th) = Thread::spawn_with_stack(kprtty_thread, 8, 0x800) {
        let _ = th.start(kpa as *mut c_void);
        core::mem::forget(th);
    }
    unsafe {
        KprintfSet(kprintf_handler as *mut c_void, kpa as *mut c_void);
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let _ = RegisterLibraryEntries(exp_ptr());
        *udp_socket() = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if *udp_socket() < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let _ = prussia_iop_kernel::ioman::remove_driver(b"tty\0");
        if prussia_iop_kernel::ioman::add_driver(core::ptr::addr_of_mut!(TTY_DEVICE)).is_err() {
            return MODULE_NO_RESIDENT_END;
        }
        redirect_stdio();
        Kprintf(b"UDPTTY loaded!\n\0".as_ptr());
        kprtty_init();
        Kprintf(b"KPRTTY enabled!\n\0".as_ptr());
        MODULE_RESIDENT_END
    }
}

// udptty v1.1 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_udptty\n",
    "_exp_udptty:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"udptty\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _shutdown\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);
