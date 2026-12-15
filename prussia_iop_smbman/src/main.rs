//! `smbman` IOP module (ps2sdk `iop/network/smbman` port, v2.2):
//! SMB1 client filesystem driver registering the `smb` device
//! (IOP_DT_FS | IOP_DT_FSEXT). File operations run over a single
//! logged-on SMB session (logon/share selection happens through
//! the `smb_devctl` control channel used by EE applications); a
//! keepalive thread echoes the server every 3 s and re-logons on
//! failure, exactly like upstream.
//!
//! Transliterated from ps2sdk `smb_fio.c` (Academic Free License
//! 3.0). Deviations: null-privdata guards where upstream derefs
//! unchecked, bounded string copies in path/name handling, and
//! dirent/path scratch kept in statics instead of stack (the
//! keepalive/IO threads have small stacks; upstream's sequential
//! ops make this unobservable).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o smbman.irx target/iop/release/prussia_iop_smbman`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

mod crypto;
mod smb;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, SysClock,
};
use prussia_iop_kernel::ioman::{
    add_ext_driver, remove_driver, IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent,
    IoxStat, IOP_DT_FS, IOP_DT_FSEXT,
};
use prussia_iop_kernel::sema::{Sema, SemaConfig, SA_THFIFO};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_kernel::timer;
use prussia_iop_rt::imports::{sceSifDmaStat, sceSifSetDma, SifDmaTransfer};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};
use smb::ShareEntry;

irx_id!("smbman", 2, 2);

const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EBADF: i32 = 9;
const EACCES: i32 = 13;
const ENOTDIR: i32 = 20;
const EINVAL: i32 = 22;
const EMFILE: i32 = 24;
const ENAMETOOLONG: i32 = 91;
const ENOTCONN: i32 = 128;

const O_WRONLY: u32 = 0x0002;
const O_RDWR: u32 = 0x0003;
const O_DIROPEN: u32 = 0x0008;
const O_APPEND: u32 = 0x0100;
const O_CREAT: u32 = 0x0200;
const O_TRUNC: u32 = 0x0400;

const SEEK_SET: i32 = 0;
const SEEK_CUR: i32 = 1;
const SEEK_END: i32 = 2;

const EXT_ATTR_DIRECTORY: u32 = 0x010;

// SMB_DEVCTL codes (ps2smb.h).
const DEVCTL_GETPASSWORDHASHES: i32 = -1059192831;
const DEVCTL_LOGON: i32 = -1059192830;
const DEVCTL_LOGOFF: i32 = -1059192829;
const DEVCTL_GETSHARELIST: i32 = -1059192828;
const DEVCTL_OPENSHARE: i32 = -1059192827;
const DEVCTL_CLOSESHARE: i32 = -1059192826;
const DEVCTL_ECHO: i32 = -1059192825;
const DEVCTL_QUERYDISKINFO: i32 = -1059192824;
const LOGON_ERR_CONN: i32 = 0x1001;
const LOGON_ERR_PROT: i32 = 0x1002;
const LOGON_ERR_LOGON: i32 = 0x1003;

// ---------------------------------------------------------------------
// devctl argument structs (ps2smb.h, repr(C) layouts).

#[repr(C)]
#[derive(Clone, Copy)]
struct LogOnIn {
    server_ip: [u8; 16],
    server_port: i32,
    user: [u8; 256],
    password: [u8; 256],
    password_type: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct OpenShareIn {
    share_name: [u8; 256],
    password: [u8; 256],
    password_type: i32,
}

#[repr(C)]
struct GetShareListIn {
    ee_addr: *mut c_void,
    maxent: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct EchoIn {
    echo: [u8; 256],
    len: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct GetHashesOut {
    lm_hash: [u8; 16],
    ntlm_hash: [u8; 16],
}

// ---------------------------------------------------------------------
// File handles (upstream FHANDLE table).

const MAX_FDHANDLES: usize = 32;
const SMB_NAME_MAX: usize = 256;
const SMB_PATH_MAX: usize = 1024;

#[derive(Clone, Copy)]
struct FHandle {
    file: *mut IopFile,
    smb_fid: i32,
    filesize: i64,
    position: i64,
    mode: u32,
    name: [u8; 256],
}

impl FHandle {
    const fn empty() -> Self {
        Self {
            file: core::ptr::null_mut(),
            smb_fid: -1,
            filesize: 0,
            position: 0,
            mode: 0,
            name: [0; 256],
        }
    }
    fn clear(&mut self) {
        self.file = core::ptr::null_mut();
        self.smb_fid = -1;
        self.filesize = 0;
        self.position = 0;
        self.mode = 0;
        self.name = [0; 256];
    }
}

static mut FDHANDLES: [FHandle; MAX_FDHANDLES] = [FHandle::empty(); MAX_FDHANDLES];
static mut CURDIR: [u8; SMB_PATH_MAX] = [0; SMB_PATH_MAX];
static mut CURPATH: [u8; SMB_PATH_MAX] = [0; SMB_PATH_MAX];
static mut SECPATH: [u8; SMB_PATH_MAX] = [0; SMB_PATH_MAX];
static mut SEARCH_INFO: smb::SearchInfo = smb::SearchInfo {
    sid: 0,
    eos: 0,
    file_info: smb::PathInfo {
        created: 0,
        last_access: 0,
        last_write: 0,
        change: 0,
        file_attributes: 0,
        allocation_size: 0,
        end_of_file: 0,
        link_count: 0,
        delete_pending: 0,
        is_directory: 0,
    },
    file_name: [0; 256],
};
static mut SHARE_LIST: ShareEntry = ShareEntry { share_name: [0; 256], share_comment: [0; 256] };

static mut UID: i32 = -1;
static mut TID: i32 = -1;
static mut GLOGON: LogOnIn = LogOnIn {
    server_ip: [0; 16],
    server_port: 0,
    user: [0; 256],
    password: [0; 256],
    password_type: 0,
};
static mut GOPENSHARE: OpenShareIn = OpenShareIn {
    share_name: [0; 256],
    password: [0; 256],
    password_type: 0,
};

static mut IO_SEMA_ID: i32 = -1;
static mut KA_MUTEX_ID: i32 = -1;
static mut KA_THREAD_ID: i32 = -1;
static mut KA_INITED: bool = false;
static mut KA_LOCKED: bool = true;

#[inline(never)]
fn fh_table() -> *mut FHandle {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(FDHANDLES) }.as_mut_ptr())
}

#[inline(never)]
fn fh_from_file(file: *mut IopFile) -> *mut FHandle {
    unsafe { (*file).privdata as *mut FHandle }
}

#[inline(never)]
fn get_free_slot() -> *mut FHandle {
    let tab = fh_table();
    let mut i = 0;
    while i < MAX_FDHANDLES {
        let fh = unsafe { tab.add(i) };
        if unsafe { (*fh).file }.is_null() {
            return fh;
        }
        i += 1;
    }
    core::ptr::null_mut()
}

#[inline(never)]
fn curdir_buf() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(CURDIR) }.as_mut_ptr())
}

#[inline(never)]
fn curpath_buf() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(CURPATH) }.as_mut_ptr())
}

#[inline(never)]
fn secpath_buf() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(SECPATH) }.as_mut_ptr())
}

#[inline(never)]
fn uid() -> i32 {
    unsafe { *core::ptr::addr_of!(UID) }
}

#[inline(never)]
fn tid() -> i32 {
    unsafe { *core::ptr::addr_of!(TID) }
}

#[inline(never)]
fn set_uid(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(UID) = v };
}

#[inline(never)]
fn set_tid(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(TID) = v };
}

/// Bounded C-string length (max `cap`).
#[inline(never)]
unsafe fn cs_len(p: *const u8, cap: usize) -> usize {
    let mut n = 0;
    while n < cap && *p.add(n) != 0 {
        n += 1;
    }
    n
}

/// `prepare_path` from smb_fio.c: `curdir` + "\\" + path with '/'
/// converted to '\\', bounded to `max_path` (upstream reserves
/// space for trailing backslash + NUL; its trailing-slash trim is
/// a no-op in practice, mirrored here by copying the full rest).
#[inline(never)]
fn prepare_path(path: *const u8, full: *mut u8, max_path: usize) -> *mut u8 {
    unsafe {
        core::ptr::write_bytes(full, 0, max_path);
        // strncpy(full, curdir, max-3)
        let cur = curdir_buf();
        let clen = cs_len(cur, max_path - 3).min(max_path - 3);
        let mut i = 0;
        while i < clen {
            *full.add(i) = *cur.add(i);
            i += 1;
        }
        // strcat(full, "\\")
        *full.add(i) = b'\\';
        i += 1;
        *full.add(i) = 0;
        // Skip leading slashes/backslashes.
        let mut p = path;
        while *p == b'\\' || *p == b'/' {
            p = p.add(1);
        }
        let plen = cs_len(p, 1024);
        let mut j = i;
        let mut k = 0usize;
        while k < plen && max_path - j - 2 > 0 {
            let c = *p.add(k);
            *full.add(j) = if c == b'/' { b'\\' } else { c };
            j += 1;
            k += 1;
        }
        *full.add(j) = b'\\';
        *full.add(j + 1) = 0;
        full
    }
}

// ---------------------------------------------------------------------
// Keepalive machinery (semas, alarm, thread).

extern "C" fn timer_intr_handler(arg: *mut c_void) -> u32 {
    let mid = ka_mutex_id();
    if mid >= 0 {
        unsafe {
            prussia_iop_kernel::imports::iSignalSema(mid);
            let clock = timer::usec_to_sysclock(3_000_000);
            prussia_iop_kernel::imports::iSetAlarm(&clock, timer_intr_handler, core::ptr::null_mut());
        }
    }
    arg as u32
}

#[inline(never)]
fn keepalive_deinit() {
    if ka_inited_get() {
        let mut oldstate: i32 = 0;
        unsafe {
            CpuSuspendIntr(&mut oldstate);
            prussia_iop_kernel::imports::CancelAlarm(timer_intr_handler, core::ptr::null_mut());
            CpuResumeIntr(oldstate);
        }
        ka_inited_set(false);
    }
}

#[inline(never)]
fn keepalive_init() {
    if !ka_inited_get() && !ka_locked_get() {
        keepalive_deinit();
        let clock = timer::usec_to_sysclock(3_000_000);
        let _ = timer::set_alarm(&clock, timer_intr_handler, core::ptr::null_mut());
        ka_inited_set(true);
    }
}

#[inline(never)]
fn ka_lock() {
    unsafe { *core::ptr::addr_of_mut!(KA_LOCKED) = true };
}

#[inline(never)]
fn ka_unlock() {
    unsafe { *core::ptr::addr_of_mut!(KA_LOCKED) = false };
}


#[inline(never)]
fn io_sema_id() -> i32 {
    unsafe { *core::ptr::addr_of!(IO_SEMA_ID) }
}

#[inline(never)]
fn set_io_sema_id(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(IO_SEMA_ID) = v };
}

#[inline(never)]
fn ka_mutex_id() -> i32 {
    unsafe { *core::ptr::addr_of!(KA_MUTEX_ID) }
}

#[inline(never)]
fn set_ka_mutex_id(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(KA_MUTEX_ID) = v };
}

#[inline(never)]
fn set_ka_thread_id(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(KA_THREAD_ID) = v };
}

#[inline(never)]
fn clear_io_sema() -> i32 {
    let id = io_sema_id();
    set_io_sema_id(-1);
    id
}

#[inline(never)]
fn clear_ka_mutex() -> i32 {
    let id = ka_mutex_id();
    set_ka_mutex_id(-1);
    id
}

#[inline(never)]
fn clear_ka_thread() -> i32 {
    let id = unsafe { *core::ptr::addr_of!(KA_THREAD_ID) };
    set_ka_thread_id(-1);
    id
}

#[inline(never)]
fn ka_inited_get() -> bool {
    unsafe { *core::ptr::addr_of!(KA_INITED) }
}

#[inline(never)]
fn ka_inited_set(v: bool) {
    unsafe { *core::ptr::addr_of_mut!(KA_INITED) = v };
}

#[inline(never)]
fn ka_locked_get() -> bool {
    unsafe { *core::ptr::addr_of!(KA_LOCKED) }
}

#[inline(never)]
fn ka_wait_h() {
    let id = ka_mutex_id();
    if id >= 0 {
        let s = unsafe { Sema::from_id(id) };
        let _ = s.wait();
        core::mem::forget(s);
    }
}

#[inline(never)]
fn io_wait_h() {
    let id = io_sema_id();
    if id >= 0 {
        let s = unsafe { Sema::from_id(id) };
        let _ = s.wait();
        core::mem::forget(s);
    }
}

#[inline(never)]
fn io_signal_h() {
    let id = io_sema_id();
    if id >= 0 {
        let s = unsafe { Sema::from_id(id) };
        let _ = s.signal();
        core::mem::forget(s);
    }
}

#[inline(never)]
fn echo_str_ptr() -> *const u8 {
    core::hint::black_box(b"PS2 KEEPALIVE ECHO\0".as_ptr())
}

#[inline(never)]
fn share_list_ptr() -> *mut ShareEntry {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(SHARE_LIST) })
}

#[inline(never)]
fn io_sema_wait() {
    keepalive_deinit();
    io_wait_h();
}

#[inline(never)]
fn io_sema_signal() {
    io_signal_h();
}

#[inline(never)]
fn smb_io_lock() {
    io_sema_wait();
}

#[inline(never)]
fn smb_io_unlock() {
    io_sema_signal();
    keepalive_init();
}

extern "C" fn keepalive_thread(_arg: *mut c_void) {
    loop {
        if ka_mutex_id() < 0 {
            return;
        }
        ka_wait_h();
        io_wait_h();
        let r = smb::echo(echo_str_ptr(), 18);
        if r < 0 {
            ka_lock();
            let opened_share = tid() != -1;
            if uid() != -1 {
                let g = unsafe { &*core::ptr::addr_of!(GLOGON) };
                let r2 = smb_logon(g);
                if r2 == 0 && opened_share {
                    let o = unsafe { &*core::ptr::addr_of!(GOPENSHARE) };
                    let _ = smb_open_share(o);
                }
            }
            ka_unlock();
        }
        io_signal_h();
    }
}

// ---------------------------------------------------------------------
// Logon/share management (smb_fio.c).

#[inline(never)]
unsafe fn copy_bytes(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

#[inline(never)]
fn smb_logon(logon: &LogOnIn) -> i32 {
    if uid() != -1 {
        let _ = smb_logoff();
    }
    if smb::connect(logon.server_ip.as_ptr(), logon.server_port) < 0 {
        return -LOGON_ERR_CONN;
    }
    let mut capabilities: u32 = 0;
    if smb::negotiate(&mut capabilities) < 0 {
        return -LOGON_ERR_PROT;
    }
    let r = smb::session_setup(
        logon.user.as_ptr(),
        logon.password.as_ptr(),
        logon.password_type,
        capabilities,
    );
    if r < 0 {
        return -LOGON_ERR_LOGON;
    }
    set_uid(r);
    unsafe {
        *core::ptr::addr_of_mut!(GLOGON) = *logon;
    }
    ka_unlock();
    0
}

#[inline(never)]
fn smb_logoff() -> i32 {
    if uid() == -1 {
        return -ENOTCONN;
    }
    if tid() != -1 {
        smb_close_all();
        let _ = smb::tree_disconnect(uid(), tid());
        set_tid(-1);
    }
    let r = smb::logoff_andx(uid());
    if r < 0 {
        return r;
    }
    set_uid(-1);
    ka_lock();
    smb::disconnect();
    0
}

#[inline(never)]
fn smb_close_all() {
    let tab = fh_table();
    let mut i = 0;
    while i < MAX_FDHANDLES {
        let fh = unsafe { tab.add(i) };
        let fid = unsafe { (*fh).smb_fid };
        if fid != -1 {
            let _ = smb::close_file(uid(), tid(), fid);
        }
        i += 1;
    }
}

/// `DMA_sendEE` from smb_fio.c (CpuSuspendIntr-guarded set-dma spin).
#[inline(never)]
fn dma_send_ee(buf: *const u8, size: i32, ee_addr: *mut c_void) {
    let dmat = SifDmaTransfer {
        src: buf as *mut u8,
        dest: ee_addr as *mut u8,
        size,
        attr: 0,
    };
    let mut id: i32 = 0;
    while id == 0 {
        let mut oldstate: i32 = 0;
        unsafe {
            CpuSuspendIntr(&mut oldstate);
            id = sceSifSetDma(&dmat, 1);
            CpuResumeIntr(oldstate);
        }
    }
    while unsafe { sceSifDmaStat(id) } >= 0 {}
}

#[inline(never)]
fn smb_get_share_list(getsharelist: &GetShareListIn) -> i32 {
    let specs = smb::server_specs_snapshot();
    if tid() != -1 {
        let _ = smb::tree_disconnect(uid(), tid());
        set_tid(-1);
    }
    // "\\<IP>\IPC$"
    let mut tree = [0u8; 64];
    tree[0] = b'\\';
    tree[1] = b'\\';
    let mut pos = 2usize;
    let mut i = 0;
    while i < 16 && specs.server_ip[i] != 0 {
        tree[pos] = specs.server_ip[i];
        pos += 1;
        i += 1;
    }
    for c in b"\\IPC$".iter() {
        tree[pos] = *c;
        pos += 1;
    }
    tree[pos] = 0;
    let r = smb::tree_connect(uid(), tree.as_ptr(), core::ptr::null(), 0);
    if r < 0 {
        return r;
    }
    set_tid(r);
    if uid() == -1 {
        return -ENOTCONN;
    }
    let sharelist = unsafe { &mut *share_list_ptr() };
    let count = smb::net_share_enum(uid(), tid(), sharelist, 0, 0);
    if count < 0 {
        return count;
    }
    let mut shareindex: i32 = 0;
    let mut i = 0;
    while i < count {
        let r = smb::net_share_enum(uid(), tid(), sharelist, i, 1);
        if r < 0 {
            return r;
        }
        let name = &sharelist.share_name;
        let is_ipc = name[0] == b'I' && name[1] == b'P' && name[2] == b'C' && name[3] == b'$' && name[4] == 0;
        if !is_ipc && shareindex < getsharelist.maxent {
            let dest = unsafe { (getsharelist.ee_addr as *mut u8).add(shareindex as usize * 512) };
            dma_send_ee(sharelist as *const ShareEntry as *const u8, 512, dest as *mut c_void);
            shareindex += 1;
        }
        i += 1;
    }
    let r = smb::tree_disconnect(uid(), tid());
    if r < 0 {
        return r;
    }
    set_tid(-1);
    shareindex
}

#[inline(never)]
fn smb_open_share(openshare: &OpenShareIn) -> i32 {
    let specs = smb::server_specs_snapshot();
    if tid() != -1 {
        let _ = smb::tree_disconnect(uid(), tid());
        set_tid(-1);
    }
    let mut tree = [0u8; 274];
    tree[0] = b'\\';
    tree[1] = b'\\';
    let mut pos = 2usize;
    let mut i = 0;
    while i < 16 && specs.server_ip[i] != 0 {
        tree[pos] = specs.server_ip[i];
        pos += 1;
        i += 1;
    }
    tree[pos] = b'\\';
    pos += 1;
    let mut j = 0;
    while j < 256 && openshare.share_name[j] != 0 && pos < 273 {
        tree[pos] = openshare.share_name[j];
        pos += 1;
        j += 1;
    }
    tree[pos] = 0;
    let r = smb::tree_connect(uid(), tree.as_ptr(), openshare.password.as_ptr(), openshare.password_type);
    if r < 0 {
        return r;
    }
    set_tid(r);
    unsafe {
        *core::ptr::addr_of_mut!(GOPENSHARE) = *openshare;
    }
    0
}

#[inline(never)]
fn smb_close_share() -> i32 {
    if tid() == -1 {
        return -ENOTCONN;
    }
    smb_close_all();
    let r = smb::tree_disconnect(uid(), tid());
    if r < 0 {
        return r;
    }
    set_tid(-1);
    0
}

// ---------------------------------------------------------------------
// iomanX device ops.

extern "C" fn smb_init_op(_dev: *mut IopDevice) -> i32 {
    let io = Sema::create(SemaConfig { attr: SA_THFIFO, option: 0, initial: 1, max: 1 });
    let ka = Sema::create(SemaConfig { attr: SA_THFIFO, option: 0, initial: 0, max: 1 });
    if let (Ok(io), Ok(ka)) = (io, ka) {
        set_io_sema_id(io.id());
        core::mem::forget(io);
        set_ka_mutex_id(ka.id());
        core::mem::forget(ka);
    }
    match Thread::spawn_with_stack(keepalive_thread, 0x64, 0x600) {
        Ok(th) => {
            let _ = th.start(core::ptr::null_mut());
            set_ka_thread_id(th.id());
            core::mem::forget(th);
        }
        Err(_) => {}
    }
    0
}

extern "C" fn smb_deinit_op(_dev: *mut IopDevice) -> i32 {
    keepalive_deinit();
    let thid = clear_ka_thread();
    if thid >= 0 {
        unsafe {
            prussia_iop_kernel::imports::DeleteThread(thid);
        }
    }
    let iid = clear_io_sema();
    if iid >= 0 {
        let s = unsafe { Sema::from_id(iid) };
        let _ = s.delete();
    }
    let kid = clear_ka_mutex();
    if kid >= 0 {
        let s = unsafe { Sema::from_id(kid) };
        let _ = s.delete();
    }
    0
}

extern "C" fn smb_open_op(file: *mut IopFile, filename: *const u8, flags: i32, _mode: i32) -> i32 {
    if filename.is_null() {
        return -ENOENT;
    }
    if uid() == -1 || tid() == -1 {
        return -ENOTCONN;
    }
    let path = prepare_path(filename, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let fh = get_free_slot();
    let mut r: i32 = 0;
    if !fh.is_null() {
        let mut filesize: i64 = 0;
        r = smb::open_andx(uid(), tid(), path, &mut filesize, flags);
        if r >= 0 {
            unsafe {
                (*file).privdata = fh as *mut c_void;
                (*fh).file = file;
                (*fh).smb_fid = r;
                (*fh).mode = flags as u32;
                (*fh).filesize = filesize;
                (*fh).position = 0;
                if flags as u32 & O_TRUNC != 0 {
                    (*fh).filesize = 0;
                } else if flags as u32 & O_APPEND != 0 {
                    (*fh).position = filesize;
                }
                let plen = cs_len(path, SMB_NAME_MAX - 1);
                let mut i = 0;
                while i < plen {
                    (*fh).name[i] = *path.add(i);
                    i += 1;
                }
                (*fh).name[SMB_NAME_MAX - 1] = 0;
            }
            r = 0;
        }
    } else {
        r = -EMFILE;
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_close_op(file: *mut IopFile) -> i32 {
    let fh = fh_from_file(file);
    if fh.is_null() || uid() == -1 || tid() == -1 || unsafe { (*fh).smb_fid } == -1 {
        return -EBADF;
    }
    smb_io_lock();
    let mut r: i32 = 0;
    unsafe {
        if (*fh).mode != O_DIROPEN {
            r = smb::close_file(uid(), tid(), (*fh).smb_fid);
            if r != 0 {
                smb_io_unlock();
                return r;
            }
        }
        (*fh).clear();
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_read_op(file: *mut IopFile, buf: *mut u8, size: i32) -> i32 {
    let fh = fh_from_file(file);
    if fh.is_null() || uid() == -1 || tid() == -1 || unsafe { (*fh).smb_fid } == -1 {
        return -EBADF;
    }
    let mut size = size;
    let remaining = unsafe { (*fh).filesize - (*fh).position };
    if size as i64 > remaining {
        size = remaining as i32;
    }
    smb_io_lock();
    let r = smb::read_file(uid(), tid(), unsafe { (*fh).smb_fid }, unsafe { (*fh).position }, buf, size);
    if r > 0 {
        unsafe { (*fh).position += r as i64 };
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_write_op(file: *mut IopFile, buf: *const u8, size: i32) -> i32 {
    let fh = fh_from_file(file);
    if fh.is_null() || uid() == -1 || tid() == -1 || unsafe { (*fh).smb_fid } == -1 {
        return -EBADF;
    }
    // Upstream check verbatim: `!((mode & O_RDWR) || (mode & O_WRONLY))`
    // as two negations joined by && (only mode&3 == 0 is rejected).
    let mode = unsafe { (*fh).mode };
    if mode & O_RDWR == 0 && mode & O_WRONLY == 0 {
        return -EACCES;
    }
    smb_io_lock();
    let r = smb::write_file(uid(), tid(), unsafe { (*fh).smb_fid }, unsafe { (*fh).position }, buf, size);
    if r > 0 {
        unsafe {
            (*fh).position += r as i64;
            if (*fh).position > (*fh).filesize {
                (*fh).filesize += (*fh).position - (*fh).filesize;
            }
        }
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_lseek64_op(file: *mut IopFile, pos: i64, whence: i32) -> i64 {
    let fh = fh_from_file(file);
    if fh.is_null() {
        return -EBADF as i64;
    }
    smb_io_lock();
    let (filesize, position) = unsafe { ((*fh).filesize, (*fh).position) };
    let r: i64 = match whence {
        SEEK_CUR => {
            let nr = position + pos;
            if nr > filesize {
                -EINVAL as i64
            } else {
                nr
            }
        }
        SEEK_SET => {
            if filesize < pos {
                -EINVAL as i64
            } else {
                pos
            }
        }
        SEEK_END => filesize,
        _ => -EINVAL as i64,
    };
    if r >= 0 {
        unsafe { (*fh).position = r };
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_lseek_op(file: *mut IopFile, pos: i32, whence: i32) -> i32 {
    smb_lseek64_op(file, pos as i64, whence) as i32
}

#[inline(never)]
fn path_op_prep(name: *const u8) -> i32 {
    if name.is_null() {
        -ENOENT
    } else if uid() == -1 || tid() == -1 {
        -ENOTCONN
    } else {
        0
    }
}

extern "C" fn smb_remove_op(_file: *mut IopFile, filename: *const u8) -> i32 {
    let pre = path_op_prep(filename);
    if pre != 0 {
        return pre;
    }
    let path = prepare_path(filename, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let r = smb::delete(uid(), tid(), path);
    smb_io_unlock();
    r
}

extern "C" fn smb_mkdir_op(_file: *mut IopFile, dirname: *const u8, _mode: i32) -> i32 {
    let pre = path_op_prep(dirname);
    if pre != 0 {
        return pre;
    }
    let path = prepare_path(dirname, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let r = smb::manage_directory(uid(), tid(), path, 0x00);
    smb_io_unlock();
    r
}

extern "C" fn smb_rmdir_op(_file: *mut IopFile, dirname: *const u8) -> i32 {
    let pre = path_op_prep(dirname);
    if pre != 0 {
        return pre;
    }
    let path = prepare_path(dirname, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let mut info = smb::PathInfo::default();
    let mut r = smb::query_path(uid(), tid(), &mut info, path);
    if r >= 0 {
        if info.file_attributes & EXT_ATTR_DIRECTORY == 0 {
            r = -ENOTDIR;
        } else {
            r = smb::manage_directory(uid(), tid(), path, 0x01);
        }
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_dopen_op(file: *mut IopFile, dirname: *const u8) -> i32 {
    let pre = path_op_prep(dirname);
    if pre != 0 {
        return pre;
    }
    let path = prepare_path(dirname, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let mut info = smb::PathInfo::default();
    let mut r = smb::query_path(uid(), tid(), &mut info, path);
    if r >= 0 {
        if info.file_attributes & EXT_ATTR_DIRECTORY == 0 {
            r = -ENOTDIR;
        } else if unsafe { cs_len(path, SMB_PATH_MAX) } + 3 > SMB_NAME_MAX {
            r = -ENAMETOOLONG;
        } else {
            let fh = get_free_slot();
            if fh.is_null() {
                r = -EMFILE;
            } else {
                unsafe {
                    (*file).privdata = fh as *mut c_void;
                    (*fh).file = file;
                    (*fh).mode = O_DIROPEN;
                    (*fh).filesize = 0;
                    (*fh).position = 0;
                    let plen = cs_len(path, SMB_NAME_MAX - 1);
                    let mut i = 0;
                    while i < plen {
                        (*fh).name[i] = *path.add(i);
                        i += 1;
                    }
                    (*fh).name[plen] = 0;
                    if plen == 0 || (*fh).name[plen - 1] != b'\\' {
                        (*fh).name[plen] = b'\\';
                        (*fh).name[plen + 1] = 0;
                        i = plen + 1;
                    } else {
                        i = plen;
                    }
                    (*fh).name[i] = b'*';
                    (*fh).name[i + 1] = 0;
                }
                r = 0;
            }
        }
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_dclose_op(file: *mut IopFile) -> i32 {
    smb_close_op(file)
}

/// `FileTimeToDate` from smb_fio.c (FILETIME -> PS2 datetime bytes).
#[inline(never)]
fn file_time_to_date(file_time: u64, datetime: &mut [u8; 8]) {
    let mut days_per_month: [u32; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    let mut time = file_time / 10_000_000;
    let mut years = (time / (60 * 60 * 24 * 365)) as u32;
    time -= years as u64 * (60 * 60 * 24 * 365);
    let leapdays = (years / 4) - (years / 100) + (years / 400);
    years += 1601;
    let mut days = (time / (60 * 60 * 24)) as u32;
    time -= days as u64 * (60 * 60 * 24);
    days -= leapdays;
    if years % 4 == 0 && (years % 100 != 0 || years % 400 == 0) {
        days_per_month[1] += 1;
    }
    let mut months: u32 = 0;
    let mut i = 0;
    while i < 12 {
        if days > days_per_month[i] {
            days -= days_per_month[i];
            months += 1;
            i += 1;
        } else {
            break;
        }
    }
    if months >= 12 {
        months -= 12;
        years += 1;
    }
    let hours = (time / (60 * 60)) as u8;
    time -= (hours as u64) * (60 * 60);
    let minutes = (time / 60) as u8;
    time -= (minutes as u64) * 60;
    let seconds = time as u8;
    datetime[0] = 0;
    datetime[1] = seconds;
    datetime[2] = minutes;
    datetime[3] = hours;
    datetime[4] = (days + 1) as u8;
    datetime[5] = (months + 1) as u8;
    datetime[6] = (years & 0xff) as u8;
    datetime[7] = ((years >> 8) & 0xff) as u8;
}

#[inline(never)]
fn stat_filler(info: &smb::PathInfo, stat: &mut IoxStat) {
    file_time_to_date(info.created as u64, &mut stat.ctime);
    file_time_to_date(info.last_access as u64, &mut stat.atime);
    file_time_to_date(info.change as u64, &mut stat.mtime);
    stat.size = (info.end_of_file & 0xffff_ffff) as u32;
    stat.hisize = ((info.end_of_file >> 32) & 0xffff_ffff) as u32;
    stat.mode = if info.file_attributes & EXT_ATTR_DIRECTORY != 0 {
        0x1000
    } else {
        0x2000
    };
}

extern "C" fn smb_dread_op(file: *mut IopFile, dirent: *mut IoxDirent) -> i32 {
    if uid() == -1 || tid() == -1 {
        return -ENOTCONN;
    }
    let fh = fh_from_file(file);
    if fh.is_null() {
        return -EBADF;
    }
    smb_io_lock();
    unsafe { core::ptr::write_bytes(dirent, 0, 1) };
    let info = unsafe { &mut *core::ptr::addr_of_mut!(SEARCH_INFO) };
    let mut r: i32;
    let fid = unsafe { (*fh).smb_fid };
    if fid == -1 {
        let name_ptr = unsafe { (*fh).name.as_ptr() };
        r = smb::find_first_next2(uid(), tid(), Some(name_ptr), 1, info);
        if r < 0 {
            smb_io_unlock();
            return r;
        }
        unsafe { (*fh).smb_fid = info.sid };
        r = 1;
    } else {
        info.sid = fid;
        r = smb::find_first_next2(uid(), tid(), None, 2, info);
        if r < 0 {
            smb_io_unlock();
            return r;
        }
        r = 1;
    }
    if r == 1 {
        let d = unsafe { &mut *dirent };
        stat_filler(&info.file_info, &mut d.stat);
        let mut i = 0;
        while i < d.name.len() - 1 && info.file_name[i] != 0 {
            d.name[i] = info.file_name[i];
            i += 1;
        }
        d.name[i] = 0;
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_getstat_op(_file: *mut IopFile, filename: *const u8, stat: *mut IoxStat) -> i32 {
    let pre = path_op_prep(filename);
    if pre != 0 {
        return pre;
    }
    let path = prepare_path(filename, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    unsafe { core::ptr::write_bytes(stat, 0, 1) };
    let mut info = smb::PathInfo::default();
    let mut r = smb::query_path(uid(), tid(), &mut info, path);
    if r >= 0 {
        stat_filler(&info, unsafe { &mut *stat });
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_rename_op(_file: *mut IopFile, oldname: *const u8, newname: *const u8) -> i32 {
    if oldname.is_null() || newname.is_null() {
        return -ENOENT;
    }
    if uid() == -1 || tid() == -1 {
        return -ENOTCONN;
    }
    let oldpath = prepare_path(oldname, curpath_buf(), SMB_PATH_MAX);
    let newpath = prepare_path(newname, secpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let r = smb::rename(uid(), tid(), oldpath, newpath);
    smb_io_unlock();
    r
}

extern "C" fn smb_chdir_op(_file: *mut IopFile, dirname: *const u8) -> i32 {
    if dirname.is_null() {
        return -ENOENT;
    }
    if uid() == -1 || tid() == -1 {
        return -ENOTCONN;
    }
    let path = prepare_path(dirname, curpath_buf(), SMB_PATH_MAX);
    smb_io_lock();
    let mut r: i32 = 0;
    // Upstream dot checks verbatim. Note prepare_path always
    // appends a trailing '\\', which makes both branches
    // unreachable in practice (upstream bug, preserved): chdir
    // always takes the query branch and dot components are
    // resolved by the server, accumulating in curdir.
    let plen = unsafe { cs_len(path, SMB_PATH_MAX) };
    if plen >= 2 && unsafe { *path.add(plen - 2) } == b'.' && unsafe { *path.add(plen - 1) } == b'.' {
        let cur = curdir_buf();
        let clen = unsafe { cs_len(cur, SMB_PATH_MAX) };
        let mut idx = clen as i32 - 1;
        while idx >= 0 {
            if unsafe { *cur.add(idx as usize) } == b'\\' {
                unsafe { *cur.add(idx as usize) = 0 };
                break;
            }
            idx -= 1;
        }
    } else if plen >= 1 && unsafe { *path.add(plen - 1) } == b'.' {
        unsafe { *curdir_buf() = 0 };
    } else {
        let mut info = smb::PathInfo::default();
        r = smb::query_path(uid(), tid(), &mut info, path);
        if r >= 0 {
            if info.file_attributes & EXT_ATTR_DIRECTORY == 0 {
                r = -ENOTDIR;
            } else {
                let cur = curdir_buf();
                unsafe { core::ptr::write_bytes(cur, 0, SMB_PATH_MAX) };
                let n = unsafe { cs_len(path, SMB_PATH_MAX - 1) }.min(SMB_PATH_MAX - 1);
                unsafe { copy_bytes(cur, path, n) };
            }
        }
    }
    smb_io_unlock();
    r
}

extern "C" fn smb_devctl_op(
    _file: *mut IopFile,
    _devname: *const u8,
    cmd: i32,
    arg: *mut c_void,
    _arglen: u32,
    bufp: *mut c_void,
    _buflen: u32,
) -> i32 {
    smb_io_lock();
    let r = match cmd {
        DEVCTL_GETPASSWORDHASHES => {
            let inp = arg as *const [u8; 256];
            let out = bufp as *mut GetHashesOut;
            let mut lm = [0u8; 16];
            let mut ntlm = [0u8; 16];
            crypto::lm_password_hash(unsafe { (*inp).as_ptr() }, lm.as_mut_ptr());
            crypto::ntlm_password_hash(unsafe { (*inp).as_ptr() }, ntlm.as_mut_ptr());
            unsafe {
                (*out).lm_hash = lm;
                (*out).ntlm_hash = ntlm;
            }
            0
        }
        DEVCTL_LOGON => smb_logon(unsafe { &*(arg as *const LogOnIn) }),
        DEVCTL_LOGOFF => smb_logoff(),
        DEVCTL_GETSHARELIST => smb_get_share_list(unsafe { &*(arg as *const GetShareListIn) }),
        DEVCTL_OPENSHARE => smb_open_share(unsafe { &*(arg as *const OpenShareIn) }),
        DEVCTL_CLOSESHARE => smb_close_share(),
        DEVCTL_ECHO => {
            let e = unsafe { &*(arg as *const EchoIn) };
            smb::echo(e.echo.as_ptr(), e.len)
        }
        DEVCTL_QUERYDISKINFO => {
            if uid() == -1 || tid() == -1 {
                -ENOTCONN
            } else {
                smb::query_disk(uid(), tid(), bufp as *mut smb::QueryDiskOut)
            }
        }
        _ => -EINVAL,
    };
    smb_io_unlock();
    r
}

extern "C" fn smb_eio_file(_file: *mut IopFile, _cmd: i32, _arg: *mut c_void) -> i32 {
    -EIO
}

static SMB_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: smb_init_op,
    deinit: smb_deinit_op,
    format: smb_eio_file2,
    open: smb_open_op,
    close: smb_close_op,
    read: smb_read_op,
    write: smb_write_op,
    lseek: smb_lseek_op,
    ioctl: smb_eio_file,
    remove: smb_remove_op,
    mkdir: smb_mkdir_op,
    rmdir: smb_rmdir_op,
    dopen: smb_dopen_op,
    dclose: smb_dclose_op,
    dread: smb_dread_op,
    getstat: smb_getstat_op,
    chstat: smb_eio_chstat,
    rename: smb_rename_op,
    chdir: smb_chdir_op,
    sync: smb_eio_sync,
    mount: smb_eio_mount,
    umount: smb_eio_str,
    lseek64: smb_lseek64_op,
    devctl: smb_devctl_op,
    symlink: smb_eio_str_str,
    readlink: smb_eio_readlink,
    ioctl2: smb_eio_ioctl2,
};

extern "C" fn smb_eio_file2(
    _file: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}

extern "C" fn smb_eio_chstat(
    _file: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoxStat,
    _mask: u32,
) -> i32 {
    -EIO
}

extern "C" fn smb_eio_sync(_file: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO
}

extern "C" fn smb_eio_mount(
    _file: *mut IopFile,
    _fsname: *const u8,
    _devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}

extern "C" fn smb_eio_str(_file: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}

extern "C" fn smb_eio_str_str(
    _file: *mut IopFile,
    _old: *const u8,
    _new_: *const u8,
) -> i32 {
    -EIO
}

extern "C" fn smb_eio_readlink(
    _file: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    -EIO
}

extern "C" fn smb_eio_ioctl2(
    _file: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EIO
}

static mut SMB_DEVICE: IopDevice = IopDevice {
    name: b"smb\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 1,
    desc: b"SMB\0".as_ptr(),
    ops: core::ptr::addr_of!(SMB_OPS) as *const IopDeviceOps,
};

#[inline(never)]
fn smb_initdev() -> i32 {
    let _ = remove_driver(b"smb\0");
    if unsafe { add_ext_driver(core::ptr::addr_of!(SMB_DEVICE)) }.is_err() {
        return 1;
    }
    let tab = fh_table();
    let mut i = 0;
    while i < MAX_FDHANDLES {
        unsafe { (*tab.add(i)).clear() };
        i += 1;
    }
    0
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    // Upstream: printf("%s version 0x%01x%02x start!\n", "smbman", 2, 2).
    unsafe {
        prussia_iop_kernel::imports::Kprintf(b"smbman version 0x202 start!\n\0".as_ptr());
    }
    smb_initdev();
    MODULE_RESIDENT_END
}
