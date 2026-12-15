//! `fakehost` IOP module (ps2sdk `iop/fs/fakehost` port, v1.0,
//! Academic Free License 2.0 upstream): redirects the classic
//! ioman device `host:` to a caller-supplied iomanX filesystem
//! path (e.g. `pfs0:/dir`, `mass:`) and installs the naplink
//! RPC server (SID `0x014d704e`) so programs written for
//! naplink/PS2Link-style loaders find a `host:` device and a
//! naplink printf RPC. Translitation notes and upstream quirks
//! preserved verbatim:
//!
//! - Registering is a *plain* ioman driver (`IOP_DT_FS`, 17 ops
//!   slots, version 1, desc "host redirection driver"), exactly
//!   upstream; never `IOP_DT_FSEXT` behind this table.
//! - Only `open`/`close`/`read`/`lseek` are forwarded (to
//!   `iomanX_open`/`close`/`read`/`lseek` over `base || name`).
//!   `write` is an `-EIO` stub even though upstream defines an
//!   unused `fd_write` (kept here unwired, `#[allow(dead_code)]`),
//!   and format/ioctl/remove/mkdir/rmdir/dopen/dclose/dread/
//!   getstat/chstat all return `-EIO`: directories and stat
//!   must be used through the backend device directly.
//! - `open` returns an internal unit counter (`fd_global`
//!   starting at 1, pre-incremented, so the first unit is 2)
//!   with the real backend fd stored in `privdata`.
//! - Entry requires `argc == 2` (argv[1] = base path, copied
//!   bounded into a 100-byte buffer); any other argc (including
//!   the `argc < 0` stop request) prints the upstream message
//!   and returns `MODULE_NO_RESIDENT_END`.
//! - On success it starts the naplink RPC thread, deletes any
//!   existing `host` driver and registers this one, ignoring
//!   both registration results (upstream), then returns
//!   `MODULE_RESIDENT_END`.
//!
//! Deviations (safety only): the upstream unbounded
//! `strcpy`/`strcat` path join into a 250-byte buffer is a
//! bounded copy that truncates + NUL-terminates instead of
//! overflowing; a null argv[1] is treated like a missing
//! argument; status prints go through the kernel `Kprintf`
//! import instead of the stdio `printf` import (same IOP
//! console); the naplink RPC thread is created through
//! `CreateThread`/`StartThread` with upstream parameters
//! (attr `0x02000000`, stack `0x800`, priority `0x4f`).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! fakehost.irx target/iop/release/prussia_iop_fakehost`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_AddDrv, io_DelDrv, CreateThread, DeleteThread, ExitDeleteThread, GetThreadId, Kprintf,
    StartThread,
};
use prussia_iop_kernel::ioman::{
    EIO, IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_FS,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    iomanX_close, iomanX_lseek, iomanX_open, iomanX_read, iomanX_write, sceSifInitRpc,
    sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue, SifRpcDataQueue, SifRpcServerData,
    SifRpcFunc,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("fakehost", 1, 1);

/// Device name replaced/registered by this driver.
const FS_REPNAME: &[u8] = b"host\0";
/// Base path capacity (upstream `base[100]`).
const BASE_CAP: usize = 100;
/// Full-path scratch capacity (upstream `nameBuffer[250]`).
const NAME_CAP: usize = 250;
/// naplink RPC service id (`RPC_NPM_USER`).
const RPC_NPM_USER: i32 = 0x014d_704e;

/// Host base location (upstream `base[100]`).
static mut BASE: [u8; BASE_CAP] = [0; BASE_CAP];
/// Client unit counter (upstream `fd_global`).
static mut FD_GLOBAL: i32 = 0;

/// naplink RPC request buffer (upstream `rpc_buffer[512]`, align 4).
#[repr(C, align(16))]
struct RpcBuf([u8; 512]);
static mut NAP_RPC_BUF: RpcBuf = RpcBuf([0; 512]);
/// naplink RPC server slot.
static mut NAP_SERVER: SifRpcServerData = SifRpcServerData::new();
/// naplink RPC queue.
static mut NAP_QUEUE: SifRpcDataQueue = SifRpcDataQueue::new();

#[inline(never)]
fn base_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(BASE)) as *mut u8
}
#[inline(never)]
fn fd_global_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(FD_GLOBAL))
}
#[inline(never)]
fn rpc_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(NAP_RPC_BUF)) as *mut c_void
}
#[inline(never)]
fn nap_server_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(NAP_SERVER))
}
#[inline(never)]
fn nap_queue_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(NAP_QUEUE))
}

/// `fd_name` (upstream): write `base || name` into `buffer`.
/// Bounded deviation: truncates at 249 bytes and always
/// NUL-terminates instead of upstream's unbounded strcat.
#[inline(never)]
fn fd_name(buffer: *mut u8, name: *const u8) -> *mut u8 {
    unsafe {
        let base = base_ptr();
        let mut pos = 0usize;
        while pos < NAME_CAP - 1 {
            let c = *base.add(pos);
            *buffer.add(pos) = c;
            pos += 1;
            if c == 0 {
                break;
            }
        }
        // Append position: just past the base NUL (overwrites it).
        // `base` is always NUL-terminated within BASE_CAP bytes.
        let mut out = if pos > 0 { pos - 1 } else { 0 };
        let mut j = 0usize;
        while out < NAME_CAP - 1 {
            let c = *name.add(j);
            *buffer.add(out) = c;
            out += 1;
            j += 1;
            if c == 0 {
                break;
            }
        }
        *buffer.add(NAME_CAP - 1) = 0;
        buffer
    }
}

/// `fd_save` (upstream): store the backend fd and return the
/// next client unit number.
#[inline(never)]
fn fd_save(fd: i32, f: *mut IopFile) -> i32 {
    unsafe {
        let g = fd_global_ptr();
        *g += 1;
        (*f).unit = *g;
        (*f).privdata = fd as *mut c_void;
        (*f).unit
    }
}

/// `realfd` (upstream): backend fd stored by `fd_save`.
#[inline(never)]
fn realfd(f: *mut IopFile) -> i32 {
    unsafe { (*f).privdata as i32 }
}

/// `fd_open` (upstream): open `base || name` on the backend.
extern "C" fn fd_open(f: *mut IopFile, name: *const u8, mode: i32) -> i32 {
    unsafe {
        let mut name_buffer = [0u8; NAME_CAP];
        let full = fd_name(name_buffer.as_mut_ptr(), name);
        let fd = iomanX_open(full, mode, 0);
        if fd < 0 {
            return fd;
        }
        fd_save(fd, f)
    }
}

/// `fd_close` (upstream).
extern "C" fn fd_close(f: *mut IopFile) -> i32 {
    unsafe { iomanX_close(realfd(f)) }
}

/// `fd_read` (upstream).
extern "C" fn fd_read(f: *mut IopFile, buffer: *mut u8, size: i32) -> i32 {
    unsafe { iomanX_read(realfd(f), buffer as *mut c_void, size) }
}

/// `fd_write` (upstream): defined but **not wired** into the
/// ops table upstream (the write slot is an `-EIO` stub).
#[allow(dead_code)]
extern "C" fn fd_write(f: *mut IopFile, buffer: *const u8, size: i32) -> i32 {
    unsafe { iomanX_write(realfd(f), buffer as *const c_void, size) }
}

/// `fd_lseek` (upstream).
extern "C" fn fd_lseek(f: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe { iomanX_lseek(realfd(f), offset, whence) }
}

// Upstream `IOMAN_RETURN_VALUE` stubs.
extern "C" fn fh_ret0_device(_device: *mut IopDevice) -> i32 {
    0
}
extern "C" fn fh_ret_eio_file(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_write(_f: *mut IopFile, _buffer: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    -EIO
}
extern "C" fn fh_ret_eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _statmask: u32,
) -> i32 {
    -EIO
}

/// Upstream `functions` table (plain ioman, 17 slots).
static FH_OPS: IopDeviceOps = IopDeviceOps {
    init: fh_ret0_device,
    deinit: fh_ret0_device,
    format: fh_ret_eio_file,
    open: fd_open,
    close: fd_close,
    read: fd_read,
    // Upstream quirk: write is an -EIO stub (fd_write above is
    // defined but never connected).
    write: fh_ret_eio_write,
    lseek: fd_lseek,
    ioctl: fh_ret_eio_ioctl,
    remove: fh_ret_eio_str,
    mkdir: fh_ret_eio_str,
    rmdir: fh_ret_eio_str,
    dopen: fh_ret_eio_str,
    dclose: fh_ret_eio_file,
    dread: fh_ret_eio_dread,
    getstat: fh_ret_eio_getstat,
    chstat: fh_ret_eio_chstat,
};

/// Upstream `driver`: name "host", type 16 (`IOP_DT_FS` = 0x10),
/// version 1, desc "host redirection driver".
static mut FH_DEVICE: IopDevice = IopDevice {
    name: b"host\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"host redirection driver\0".as_ptr(),
    ops: core::ptr::addr_of!(FH_OPS),
};

#[inline(never)]
fn fh_device_ptr() -> *const IopDevice {
    core::hint::black_box(core::ptr::addr_of!(FH_DEVICE))
}

// --- naplink RPC (upstream nprintf.c) ---

/// `naplinkRpcHandler` (upstream): ignores cmd/size and
/// returns the request buffer unchanged (`NPM_PUTS` is
/// defined upstream but never dispatched on).
extern "C" fn naplink_rpc_handler(_cmd: i32, buffer: *mut c_void, _size: i32) -> *mut c_void {
    buffer
}

/// `napThread` (upstream): RPC dispatch loop, never exits.
extern "C" fn nap_thread(_arg: *mut c_void) {
    unsafe {
        sceSifInitRpc(0);
        let qd = nap_queue_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let handler: SifRpcFunc = naplink_rpc_handler;
        sceSifRegisterRpc(
            nap_server_ptr(),
            RPC_NPM_USER,
            handler,
            rpc_buf_ptr(),
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
        ExitDeleteThread();
    }
}

/// `naplinkRpcInit` (upstream): create+start the RPC thread.
#[inline(never)]
fn naplink_rpc_init() -> i32 {
    let param = IopThread {
        attr: 0x0200_0000, // TH_C
        option: 0,
        func: nap_thread as *const c_void,
        stack_size: 0x800,
        priority: 0x4f,
    };
    unsafe {
        let pid = CreateThread(&param as *const IopThread as *mut c_void);
        if pid < 0 {
            Kprintf(
                b"IOP: napRpc createThread failed %d\n\0".as_ptr(),
                pid,
            );
            return -1;
        }
        let ret = StartThread(pid, core::ptr::null_mut());
        if ret < 0 {
            Kprintf(b"IOP: napRpc startThread failed %d\n\0".as_ptr(), ret);
            DeleteThread(pid);
            return -1;
        }
    }
    0
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        Kprintf(b"fakehost: Copyright (c) 2004 adresd\n\0".as_ptr());
        let mut arg1: *const u8 = core::ptr::null();
        if argc == 2 && !argv.is_null() {
            arg1 = *(argv as *const *const u8).add(1);
        }
        if arg1.is_null() {
            Kprintf(b"fakehost: HOST requires based argument\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        // strncpy(base, argv[1], sizeof(base) - 1) + forced NUL.
        let base = base_ptr();
        let mut i = 0usize;
        while i < BASE_CAP - 1 {
            let c = *arg1.add(i);
            *base.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
        *base.add(BASE_CAP - 1) = 0;

        Kprintf(
            b"fakehost: redirecting '%s:' to '%s'\n\0".as_ptr(),
            FS_REPNAME.as_ptr(),
            base_ptr() as *const u8,
        );
        *fd_global_ptr() = 1;

        Kprintf(b"fakehost: HOST final step, bye\n\0".as_ptr());

        // Install naplink RPC handler, then replace the driver.
        let _ = naplink_rpc_init();
        io_DelDrv(FS_REPNAME.as_ptr());
        io_AddDrv(fh_device_ptr() as *const c_void);
    }
    MODULE_RESIDENT_END
}
