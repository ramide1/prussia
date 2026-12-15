//! `PS2_TcpFileDriver` IOP module (ps2sdk `iop/fs/netfs` port,
//! v1.0): TCP file server on port 0x4713. A PC client connects and
//! sends fio/iomanX command packets (see `ps2fs.h`); each operation
//! is executed locally through the ioman (`io_*`) or iomanX client
//! calls, selected by scanning the BIOS ioman/iomanX device tables
//! (`devscan`). One connection at a time, like upstream.
//!
//! Wire quirks preserved from upstream: object reply uses
//! `PS2NETFS_OPEN_RLY` for FSTYPE, rename replies with
//! `SYMLINK_RLY`; INFO always reports count 0; DREAD always reports
//! hisize 0; GETSTAT/CHSTAT/LSEEK64/DEVCTL/IOCTL2 are stubs that
//! drop the connection (upstream `return -1`); a full client-fd
//! table leaks the just-opened local fd (upstream `fdh_getfd`
//! failure path never closes it).
//!
//! Safety deviations (documented, observable only off-spec):
//! client fd indices are bounds-checked (upstream indexes the fd
//! table unchecked with a network-controlled value); a second
//! simultaneous client socket is closed instead of leaked; path
//! and devlist copies are bounded to their packet fields (upstream
//! `strcpy`s into the 256-byte reply fields); readlink converts the
//! length with `ntohl` (upstream passes the raw network-order word)
//! and clamps it to the reply buffer; bind/listen failure exits the
//! server thread after closing the listen socket (upstream falls
//! through with `disconnect(-1)`); the dirent/path scratch buffers
//! are static instead of stack (the server thread stack is 0x800,
//! upstream puts `io_dirent_t` on it — behaviour identical for this
//! strictly sequential server).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o ps2netfs.irx target/iop/release/prussia_iop_netfs`.
//!
//! Transliterated from ps2sdk `iop/fs/netfs/src/{ps2_fio,devscan}.c`
//! (Academic Free License 2.0).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_close, io_dclose, io_dopen, io_dread, io_ioctl, io_lseek, io_mkdir, io_open, io_read,
    io_remove, io_rmdir, io_write, ExitDeleteThread, GetLoadcoreInternalData, Kprintf, ModuleInfo,
};
use prussia_iop_kernel::ioman::{IoDirent, IOP_DT_BLOCK, IOP_DT_FS, IOP_DT_FSEXT};
use prussia_iop_kernel::thread::Thread;
use prussia_iop_rt::imports::{
    iomanX_chdir, iomanX_close, iomanX_dclose, iomanX_dopen, iomanX_dread, iomanX_format,
    iomanX_ioctl, iomanX_lseek, iomanX_mkdir, iomanX_mount, iomanX_open, iomanX_read,
    iomanX_readlink, iomanX_remove, iomanX_rename, iomanX_rmdir, iomanX_sync, iomanX_symlink,
    iomanX_umount, iomanX_write, lwip_accept, lwip_bind, lwip_close, lwip_listen, lwip_recv,
    lwip_send, lwip_socket, IoxDirent,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("PS2_TcpFileDriver", 1, 0);

/// TCP listen port (`PS2NETFS_LISTEN_PORT`).
const LISTEN_PORT: u32 = 0x4713;
/// Max command packet size.
const PACKET_MAXSIZE: usize = 4096;
/// Max streamed read/write chunk.
const FIOTRAN_MAXSIZE: usize = 65535;
/// Client fd table entries scanned (upstream `FDH_MAX`).
const FDH_MAX: usize = 50;
/// Device scan entries (16 ioman + 32 iomanX + padding).
const DEVSCAN_MAX: usize = 49;
/// Device scan mask (`DEVSCAN_MASK` = FS | BLOCK).
const DEVSCAN_MASK: u32 = IOP_DT_FS | IOP_DT_BLOCK;
/// `IOPMGR_DEVTYPE_INVALID`.
const DEVTYPE_INVALID: i32 = 0;
/// `IOPMGR_DEVTYPE_IOMAN`.
const DEVTYPE_IOMAN: i32 = 1;
/// `IOPMGR_DEVTYPE_IOMANX`.
const DEVTYPE_IOMANX: i32 = 2;
/// `ENODEV`.
const ENODEV: i32 = 19;
/// AF_INET.
const AF_INET: i32 = 2;
/// SOCK_STREAM.
const SOCK_STREAM: i32 = 1;
/// IPPROTO_TCP.
const IPPROTO_TCP: i32 = 6;

// Command codes (ps2fs.h).
const CMD_OPEN: u32 = 0xbeef_8011;
const CMD_CLOSE: u32 = 0xbeef_8021;
const CMD_READ: u32 = 0xbeef_8031;
const CMD_WRITE: u32 = 0xbeef_8041;
const CMD_LSEEK: u32 = 0xbeef_8051;
const CMD_IOCTL: u32 = 0xbeef_8061;
const CMD_REMOVE: u32 = 0xbeef_8071;
const CMD_MKDIR: u32 = 0xbeef_8081;
const CMD_RMDIR: u32 = 0xbeef_8091;
const CMD_DOPEN: u32 = 0xbeef_80a1;
const CMD_DCLOSE: u32 = 0xbeef_80b1;
const CMD_DREAD: u32 = 0xbeef_80c1;
const CMD_GETSTAT: u32 = 0xbeef_80d1;
const CMD_CHSTAT: u32 = 0xbeef_80e1;
const CMD_FORMAT: u32 = 0xbeef_80f1;
const CMD_RENAME: u32 = 0xbeef_8111;
const CMD_CHDIR: u32 = 0xbeef_8121;
const CMD_SYNC: u32 = 0xbeef_8131;
const CMD_MOUNT: u32 = 0xbeef_8141;
const CMD_UMOUNT: u32 = 0xbeef_8151;
const CMD_LSEEK64: u32 = 0xbeef_8161;
const CMD_DEVCTL: u32 = 0xbeef_8171;
const CMD_SYMLINK: u32 = 0xbeef_8181;
const CMD_READLINK: u32 = 0xbeef_8191;
const CMD_IOCTL2: u32 = 0xbeef_81a1;
const CMD_INFO: u32 = 0xbeef_8f01;
const CMD_FSTYPE: u32 = 0xbeef_8f11;
const CMD_DEVLIST: u32 = 0xbeef_8f21;

const RLY_OPEN: u32 = 0xbeef_8012;
const RLY_CLOSE: u32 = 0xbeef_8022;
const RLY_READ: u32 = 0xbeef_8032;
const RLY_WRITE: u32 = 0xbeef_8042;
const RLY_LSEEK: u32 = 0xbeef_8052;
const RLY_IOCTL: u32 = 0xbeef_8062;
const RLY_REMOVE: u32 = 0xbeef_8072;
const RLY_MKDIR: u32 = 0xbeef_8082;
const RLY_RMDIR: u32 = 0xbeef_8092;
const RLY_DOPEN: u32 = 0xbeef_80a2;
const RLY_DCLOSE: u32 = 0xbeef_80b2;
const RLY_DREAD: u32 = 0xbeef_80c2;
const RLY_FORMAT: u32 = 0xbeef_80f2;
const RLY_RENAME: u32 = 0xbeef_8112;
const RLY_CHDIR: u32 = 0xbeef_8122;
const RLY_SYNC: u32 = 0xbeef_8132;
const RLY_MOUNT: u32 = 0xbeef_8142;
const RLY_UMOUNT: u32 = 0xbeef_8152;
const RLY_SYMLINK: u32 = 0xbeef_8182;
const RLY_READLINK: u32 = 0xbeef_8192;
const RLY_INFO: u32 = 0xbeef_8f02;
const RLY_DEVLIST: u32 = 0xbeef_8f22;

// Packet sizes (packed layouts from ps2fs.h).
const SZ_FILE_RLY: usize = 10;
const SZ_OPEN_REQ: usize = 266;
const SZ_CLOSE_REQ: usize = 10;
const SZ_READ_REQ: usize = 14;
const SZ_READ_RLY: usize = 14;
const SZ_LSEEK_REQ: usize = 18;
const SZ_IOCTL_REQ: usize = 14;
const SZ_IOCTL_RLY: usize = 266;
const SZ_DREAD_RLY: usize = 306;
const SZ_INFO_RLY: usize = 270;
const SZ_FORMAT_REQ: usize = 778;
const SZ_SYMLINK_REQ: usize = 522;
const SZ_MOUNT_REQ: usize = 782;
const SZ_READLINK_RLY: usize = 266;

const IOMAN_IDENT: &[u8] = b"IO/File_Manager\0";
const IOMANX_IDENT: &[u8] = b"IOX/File_Manager\0";

/// Client fd table entry (upstream `fd_table_t`).
#[derive(Clone, Copy)]
struct FdEntry {
    used: i32,
    realfd: i32,
    devtype: i32,
}

const EMPTY_FD: FdEntry = FdEntry { used: 0, realfd: 0, devtype: 0 };

/// Device scan entry (upstream `dev_table_t`).
#[derive(Clone, Copy)]
struct DevEntry {
    name: [u8; 256],
    devtype: i32,
    len: usize,
}

#[repr(align(16))]
struct AlignedBuf([u8; PACKET_MAXSIZE]);

#[repr(align(16))]
struct FioBuf([u8; FIOTRAN_MAXSIZE + 1]);

static mut SEND_PKT: AlignedBuf = AlignedBuf([0; PACKET_MAXSIZE]);
static mut RECV_PKT: AlignedBuf = AlignedBuf([0; PACKET_MAXSIZE]);
static mut FIOBUF: FioBuf = FioBuf([0; FIOTRAN_MAXSIZE + 1]);
static mut SOCK: i32 = -1;
static mut ACTIVE: i32 = 0;
static mut PID: i32 = 0;
static mut FD_TABLE: [FdEntry; FDH_MAX + 1] = [EMPTY_FD; FDH_MAX + 1];
static mut DEV_LIST: [DevEntry; DEVSCAN_MAX] = [DevEntry { name: [0; 256], devtype: 0, len: 0 }; DEVSCAN_MAX];
static mut PATH_BUF: [u8; 256] = [0; 256];
static mut PATH_BUF2: [u8; 256] = [0; 256];
static mut DIRENT_PLAIN: IoDirent = IoDirent { stat: prussia_iop_kernel::ioman::IoStat { mode: 0, attr: 0, size: 0, ctime: [0; 8], atime: [0; 8], mtime: [0; 8], hisize: 0 }, name: [0; 256], privdata: core::ptr::null_mut() };
static mut DIRENT_X: IoxDirent = IoxDirent { stat: prussia_iop_rt::imports::IoxStat { mode: 0, attr: 0, size: 0, ctime: [0; 8], atime: [0; 8], mtime: [0; 8], hisize: 0, private: [0; 6] }, name: [0; 256], privdata: core::ptr::null_mut() };

/// Big-endian packet view over a byte buffer (raw ptr: no bounds
/// machinery on the wire path).
struct Pkt(*mut u8);

impl Pkt {
    #[inline]
    unsafe fn rd8(&self, off: usize) -> u8 {
        *self.0.add(off)
    }

    #[inline]
    unsafe fn wr8(&self, off: usize, v: u8) {
        *self.0.add(off) = v;
    }

    #[inline]
    unsafe fn rd16(&self, off: usize) -> u16 {
        u16::from_be_bytes([self.rd8(off), self.rd8(off + 1)])
    }

    #[inline]
    unsafe fn rd32(&self, off: usize) -> u32 {
        u32::from_be_bytes([self.rd8(off), self.rd8(off + 1), self.rd8(off + 2), self.rd8(off + 3)])
    }

    #[inline]
    unsafe fn wr16(&self, off: usize, v: u16) {
        let b = v.to_be_bytes();
        self.wr8(off, b[0]);
        self.wr8(off + 1, b[1]);
    }

    #[inline]
    unsafe fn wr32(&self, off: usize, v: u32) {
        let b = v.to_be_bytes();
        self.wr8(off, b[0]);
        self.wr8(off + 1, b[1]);
        self.wr8(off + 2, b[2]);
        self.wr8(off + 3, b[3]);
    }
}

#[inline(never)]
fn send_pkt() -> Pkt {
    Pkt(core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(SEND_PKT) }.0.as_mut_ptr()))
}

#[inline(never)]
fn recv_pkt() -> Pkt {
    Pkt(core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(RECV_PKT) }.0.as_mut_ptr()))
}

#[inline(never)]
fn fio_buf() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(FIOBUF) }.0.as_mut_ptr())
}

#[inline(never)]
fn get_sock() -> i32 {
    unsafe { *core::ptr::addr_of!(SOCK) }
}

#[inline(never)]
fn set_sock(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(SOCK) = v };
}

/// `disconnect` (ps2ip macro for `lwip_close`) on the client socket.
#[inline(never)]
fn close_socket() -> i32 {
    let ret = unsafe { lwip_close(get_sock()) };
    set_sock(-1);
    ret
}

/// Upstream `ps2netfs_lwip_send` send wrapper (note: the zero check
/// is on the requested length, as upstream).
#[inline(never)]
fn net_send(ptr: *const u8, len: usize) -> i32 {
    let ret = unsafe { lwip_send(get_sock(), ptr, len as i32, 0) };
    if ret < 0 {
        close_socket();
        -1
    } else if len == 0 {
        -2
    } else {
        ret
    }
}

/// Receive exactly `bytes` or fail (-1 recv error, -2 disconnect).
#[inline(never)]
fn recv_bytes(mut ptr: *mut u8, mut bytes: usize) -> i32 {
    let total = bytes as i32;
    while bytes > 0 {
        let len = unsafe { lwip_recv(get_sock(), ptr, bytes as i32, 0) };
        if len < 0 {
            return -1;
        }
        if len == 0 {
            return -2;
        }
        bytes -= len as usize;
        unsafe { ptr = ptr.add(len as usize) };
    }
    total
}

/// Receive one packet of unknown type into `buf`; returns the
/// header-claimed length or -1.
#[inline(never)]
fn accept_pktunknown(buf: Pkt) -> i32 {
    if recv_bytes(buf.0, 6) <= 0 {
        return -1;
    }
    let hlen = unsafe { buf.rd16(4) } as i32;
    if hlen > PACKET_MAXSIZE as i32 || hlen < 6 {
        return -1;
    }
    if recv_bytes(unsafe { buf.0.add(6) }, (hlen - 6) as usize) < 0 {
        return -1;
    }
    hlen
}

/// Build + send a `ps2netfs_pkt_file_rly`; 0 ok, -1 send failure.
#[inline(never)]
fn reply_file(rly_cmd: u32, retval: i32) -> i32 {
    let s = send_pkt();
    unsafe {
        s.wr32(0, rly_cmd);
        s.wr16(4, SZ_FILE_RLY as u16);
        s.wr32(6, retval as u32);
    }
    if net_send(s.0, SZ_FILE_RLY) < 0 {
        -1
    } else {
        0
    }
}

/// Copy a 256-byte packet path field into a scratch C string.
#[inline(never)]
fn copy_path(dst: *mut u8, src: *const u8) {
    unsafe {
        core::ptr::write_bytes(dst, 0, 256);
        let mut i = 0;
        while i < 255 {
            let b = *src.add(i);
            if b == 0 {
                break;
            }
            *dst.add(i) = b;
            i += 1;
        }
    }
}

#[inline(never)]
fn path_buf() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(PATH_BUF) }.as_mut_ptr())
}

#[inline(never)]
fn path_buf2() -> *mut u8 {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(PATH_BUF2) }.as_mut_ptr())
}

/// Packet path at BE-layout offset `off` of the receive buffer,
/// copied into scratch `dst` (returned for passing to io calls).
#[inline(never)]
fn recv_path(dst: *mut u8, off: usize) {
    let r = recv_pkt();
    copy_path(dst, unsafe { r.0.add(off) });
}

// ---------------------------------------------------------------------
// fd table (upstream fdh_*); indices 1..FDH_MAX-1 are handed out.

#[inline(never)]
fn fdh_setup() {
    unsafe {
        let t = &mut *core::ptr::addr_of_mut!(FD_TABLE);
        *t = [EMPTY_FD; FDH_MAX + 1];
    }
}

#[inline(never)]
fn fdh_getfd(devtype: i32, fd: i32) -> i32 {
    let t = unsafe { &mut *core::ptr::addr_of_mut!(FD_TABLE) };
    let mut count = 1usize;
    while count < FDH_MAX {
        if t[count].used == 0 {
            t[count].used = 1;
            t[count].realfd = fd;
            t[count].devtype = devtype;
            return count as i32;
        }
        count += 1;
    }
    -1
}

#[inline(never)]
fn fdh_freefd(fd: i32) {
    if fd >= 0 && (fd as usize) < FDH_MAX {
        let t = unsafe { &mut *core::ptr::addr_of_mut!(FD_TABLE) };
        t[fd as usize] = EMPTY_FD;
    }
}

/// (devtype, realfd) for a client fd; bounds-checked (upstream
/// indexed unchecked — safety deviation).
#[inline(never)]
fn fdh_lookup(fd: i32) -> Option<(i32, i32)> {
    if fd < 0 || (fd as usize) >= FDH_MAX {
        return None;
    }
    let t = unsafe { &*core::ptr::addr_of!(FD_TABLE) };
    let e = t[fd as usize];
    Some((e.devtype, e.realfd))
}

/// Plain `io_stat` mode -> iomanX mode (upstream `convmode_to_iomanx`).
#[inline(never)]
fn convmode_to_iomanx(stat: u32) -> u32 {
    let mut mode: u32 = 0;
    if stat & 0x38 == 0x08 {
        mode |= 0x4000;
    }
    if stat & 0x38 == 0x10 {
        mode |= 0x2000;
    }
    if stat & 0x38 == 0x20 {
        mode |= 0x1000;
    }
    if stat & 0x04 == 0x04 {
        mode |= 0x0100 | 0x0020 | 0x0004;
    }
    if stat & 0x02 == 0x02 {
        mode |= 0x0080 | 0x0010 | 0x0002;
    }
    if stat & 0x01 == 0x01 {
        mode |= 0x0040 | 0x0008 | 0x0001;
    }
    mode
}

// ---------------------------------------------------------------------
// devscan: walk the loadcore module chain, then poke the BIOS
// ioman (16 slots at text+data+0x0c) and iomanX (32 slots at
// text+data, FSEXT only) device tables, exactly like upstream.

#[inline(never)]
fn ioman_ident() -> *const u8 {
    core::hint::black_box(IOMAN_IDENT.as_ptr())
}

#[inline(never)]
fn iomanx_ident() -> *const u8 {
    core::hint::black_box(IOMANX_IDENT.as_ptr())
}

#[inline(never)]
fn devscan_getmodule(name: *const u8, len: usize) -> *mut ModuleInfo {
    let internals = unsafe { GetLoadcoreInternalData() };
    if internals.is_null() {
        return core::ptr::null_mut();
    }
    let mut cur = unsafe { (*internals).image_info };
    while !cur.is_null() {
        let mname = unsafe { (*cur).name };
        if !mname.is_null() {
            let mut eq = true;
            let mut i = 0;
            while i < len {
                if unsafe { *mname.add(i) as u8 } != unsafe { *name.add(i) } {
                    eq = false;
                    break;
                }
                i += 1;
            }
            if eq {
                return cur;
            }
        }
        cur = unsafe { (*cur).next };
    }
    core::ptr::null_mut()
}

/// Heads of BIOS `iop_device_t` (name@0, type@4).
#[repr(C)]
struct DevHead {
    name: *const u8,
    typ: u32,
}

#[inline(never)]
fn devscan_setup(mask: u32) -> i32 {
    let list = unsafe { &mut *core::ptr::addr_of_mut!(DEV_LIST) };
    for e in list.iter_mut() {
        e.name = [0; 256];
        e.devtype = 0;
        e.len = 0;
    }
    let mut count = 0usize;
    // Plain ioman devices.
    let info = devscan_getmodule(ioman_ident(), IOMAN_IDENT.len());
    if !info.is_null() {
        let base = unsafe { (*info).text_start + (*info).text_size + (*info).data_size + 0x0c };
        let mut i = 0usize;
        while i < 16 && count < DEVSCAN_MAX {
            let dev = unsafe { *(base as *const *const DevHead).add(i) };
            if !dev.is_null() && unsafe { (*dev).typ } & mask != 0 {
                copy_dev_name(list, count, unsafe { (*dev).name });
                list[count].devtype = DEVTYPE_IOMAN;
                count += 1;
            }
            i += 1;
        }
    }
    // iomanX devices (FSEXT-flagged only; else plain duplicates).
    let info = devscan_getmodule(iomanx_ident(), IOMANX_IDENT.len());
    if !info.is_null() {
        let base = unsafe { (*info).text_start + (*info).text_size + (*info).data_size };
        let mut i = 0usize;
        while i < 32 && count < DEVSCAN_MAX {
            let dev = unsafe { *(base as *const *const DevHead).add(i) };
            if !dev.is_null() {
                let typ = unsafe { (*dev).typ };
                if typ & IOP_DT_FSEXT != 0 && typ & mask != 0 {
                    copy_dev_name(list, count, unsafe { (*dev).name });
                    list[count].devtype = DEVTYPE_IOMANX;
                    count += 1;
                }
            }
            i += 1;
        }
    }
    count as i32
}

#[inline(never)]
fn copy_dev_name(list: &mut [DevEntry; DEVSCAN_MAX], idx: usize, name: *const u8) {
    let e = &mut list[idx];
    e.name = [0; 256];
    if name.is_null() {
        e.len = 0;
        return;
    }
    let mut i = 0usize;
    while i < 255 {
        let b = unsafe { *name.add(i) };
        if b == 0 {
            break;
        }
        e.name[i] = b;
        i += 1;
    }
    e.len = i;
}

/// Handler type for a path (upstream `devscan_gettype` strncmp
/// semantics: the device name must be a prefix of the path).
#[inline(never)]
fn devscan_gettype(path: *const u8) -> i32 {
    let list = unsafe { &*core::ptr::addr_of!(DEV_LIST) };
    let mut plen = 0usize;
    while plen < 256 && unsafe { *path.add(plen) } != 0 {
        plen += 1;
    }
    for e in list.iter() {
        if e.name[0] == 0 {
            break;
        }
        if plen >= e.len {
            let mut eq = true;
            let mut i = 0;
            while i < e.len {
                if unsafe { *path.add(i) } != e.name[i] {
                    eq = false;
                    break;
                }
                i += 1;
            }
            if eq {
                return e.devtype;
            }
        }
    }
    DEVTYPE_INVALID
}

/// Rescan then copy NUL-separated device names into `buf`
/// (capacity 256). Returns the full device count (upstream
/// semantics even when the copy is truncated — bounded here).
#[inline(never)]
fn devscan_getdevlist(buf: *mut u8) -> i32 {
    let count = devscan_setup(DEVSCAN_MASK);
    let list = unsafe { &*core::ptr::addr_of!(DEV_LIST) };
    let mut pos = 0usize;
    let mut i = 0usize;
    while (i as i32) < count {
        let e = &list[i];
        if pos + e.len + 1 > 256 {
            break;
        }
        let mut j = 0;
        while j < e.len {
            unsafe { *buf.add(pos + j) = e.name[j] };
            j += 1;
        }
        pos += e.len;
        unsafe { *buf.add(pos) = 0 };
        pos += 1;
        i += 1;
    }
    count
}

// ---------------------------------------------------------------------
// Command handlers. Each returns 0 (handled) or -1 (drop connection),
// exactly like upstream. Replies are built in SEND_PKT.

#[inline(never)]
fn op_info() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let s = send_pkt();
    unsafe {
        s.wr32(0, RLY_INFO);
        s.wr16(4, SZ_INFO_RLY as u16);
        s.wr32(6, 0);
        s.wr32(10, 0);
    }
    if net_send(s.0, SZ_INFO_RLY) < 0 {
        -1
    } else {
        0
    }
}

// The receive length travels outside the packet buffer (upstream
// passes it as a parameter); kept in a tiny static for the ops.
static mut RECV_LEN: i32 = 0;

#[inline(never)]
fn recv_pkt_len() -> i32 {
    unsafe { *core::ptr::addr_of!(RECV_LEN) }
}

#[inline(never)]
fn set_recv_len(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(RECV_LEN) = v };
}

#[inline(never)]
fn op_fstype() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let devtype = devscan_gettype(path);
    // Upstream bug: reply command is OPEN_RLY here. Preserved.
    reply_file(RLY_OPEN, devtype)
}

#[inline(never)]
fn op_devlist() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let s = send_pkt();
    let count = unsafe { devscan_getdevlist(s.0.add(14)) };
    // First path byte of the request is the delimiter: replace the
    // NUL separators upstream-style (bounded to the list field).
    let delim = unsafe { recv_pkt().rd8(10) };
    let mut pos = 14usize;
    let mut cnt = 0;
    while cnt < count - 1 {
        let mut slen = 0usize;
        while pos + slen < 270 && unsafe { *s.0.add(pos + slen) } != 0 {
            slen += 1;
        }
        if pos + slen >= 270 {
            break;
        }
        unsafe { *s.0.add(pos + slen) = delim };
        pos += slen + 1;
        cnt += 1;
    }
    unsafe {
        s.wr32(0, RLY_DEVLIST);
        s.wr16(4, SZ_INFO_RLY as u16);
        s.wr32(6, count as u32);
        s.wr32(10, count as u32);
    }
    if net_send(s.0, SZ_INFO_RLY) < 0 {
        -1
    } else {
        0
    }
}

#[inline(never)]
fn op_open() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let flags = unsafe { r.rd32(6) } as i32;
    let path = path_buf();
    recv_path(path, 10);
    let devtype = devscan_gettype(path);
    let mut retval: i32 = -ENODEV;
    if devtype != DEVTYPE_INVALID {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_open(path, flags) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_open(path, flags, 0o644) };
        }
        if retval > 0 {
            retval = fdh_getfd(devtype, retval);
        }
    }
    reply_file(RLY_OPEN, retval)
}

#[inline(never)]
fn op_close() -> i32 {
    if recv_pkt_len() != SZ_CLOSE_REQ as i32 {
        return -1;
    }
    let fd = unsafe { recv_pkt().rd32(6) } as i32;
    let mut retval: i32 = -1;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_close(realfd) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_close(realfd) };
        }
        fdh_freefd(fd);
    }
    reply_file(RLY_CLOSE, retval)
}

#[inline(never)]
fn op_read() -> i32 {
    if recv_pkt_len() != SZ_READ_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let fd = unsafe { r.rd32(6) } as i32;
    let mut nbytes = unsafe { r.rd32(10) } as i32;
    if nbytes > FIOTRAN_MAXSIZE as i32 {
        nbytes = FIOTRAN_MAXSIZE as i32;
    }
    let mut retval: i32 = -1;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_read(realfd, fio_buf() as *mut c_void, nbytes as u32) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_read(realfd, fio_buf() as *mut c_void, nbytes) };
        }
    }
    let s = send_pkt();
    unsafe {
        s.wr32(0, RLY_READ);
        s.wr16(4, SZ_READ_RLY as u16);
        s.wr32(6, retval as u32);
        s.wr32(10, retval as u32);
    }
    if net_send(s.0, SZ_READ_RLY) < 0 {
        return -1;
    }
    if retval > 0 && net_send(fio_buf() as *const u8, retval as usize) < 0 {
        return -1;
    }
    0
}

#[inline(never)]
fn op_write() -> i32 {
    let r = recv_pkt();
    let fd = unsafe { r.rd32(6) } as i32;
    let mut retval: i32 = -1;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        let mut left = unsafe { r.rd32(10) } as i32;
        let mut written: i32 = 0;
        retval = 0;
        while retval >= 0 && left > 0 {
            let mut towrite = left;
            if towrite > FIOTRAN_MAXSIZE as i32 {
                towrite = FIOTRAN_MAXSIZE as i32;
            }
            if recv_bytes(fio_buf(), towrite as usize) <= 0 {
                return -1;
            }
            if devtype == DEVTYPE_IOMAN {
                retval = unsafe { io_write(realfd, fio_buf() as *const c_void, towrite as u32) };
            } else if devtype == DEVTYPE_IOMANX {
                retval = unsafe { iomanX_write(realfd, fio_buf() as *const c_void, towrite) };
            }
            if retval > 0 {
                written += retval;
                left -= retval;
            }
        }
        if retval > 0 {
            retval = written;
        }
    }
    reply_file(RLY_WRITE, retval)
}

#[inline(never)]
fn op_lseek() -> i32 {
    if recv_pkt_len() != SZ_LSEEK_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let fd = unsafe { r.rd32(6) } as i32;
    let offset = unsafe { r.rd32(10) } as i32;
    let whence = unsafe { r.rd32(14) } as i32;
    let mut retval: i32 = -ENODEV;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_lseek(realfd, offset, whence) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_lseek(realfd, offset, whence) };
        }
    }
    reply_file(RLY_LSEEK, retval)
}

#[inline(never)]
fn op_ioctl() -> i32 {
    if recv_pkt_len() != SZ_IOCTL_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let fd = unsafe { r.rd32(6) } as i32;
    let command = unsafe { r.rd32(10) } as i32;
    let s = send_pkt();
    let mut retval: i32 = -ENODEV;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        // Upstream passes the reply buffer itself as the ioctl
        // parameter area (in/out), header fields written after.
        let param = unsafe { s.0.add(10) };
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_ioctl(realfd, command as u32, param as *mut c_void) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_ioctl(realfd, command, param as *mut c_void) };
        }
    }
    unsafe {
        s.wr32(0, RLY_IOCTL);
        s.wr16(4, SZ_IOCTL_RLY as u16);
        s.wr32(6, retval as u32);
    }
    if net_send(s.0, SZ_IOCTL_RLY) < 0 {
        -1
    } else {
        0
    }
}

/// Path-taking ops sharing the open_req layout (remove/mkdir/
/// rmdir/dopen/chdir/umount): dispatch by devscan type.
#[inline(never)]
fn op_path_req(
    rly_cmd: u32,
    plain: fn(*const u8) -> i32,
    ext: fn(*const u8) -> i32,
    plain_mode: bool,
) -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let devtype = devscan_gettype(path);
    let mut retval: i32 = -ENODEV;
    if devtype == DEVTYPE_IOMAN && plain_mode {
        retval = plain(path);
    } else if devtype == DEVTYPE_IOMANX {
        retval = ext(path);
    }
    reply_file(rly_cmd, retval)
}

#[inline(never)]
fn op_remove() -> i32 {
    op_path_req(RLY_REMOVE, |p| unsafe { io_remove(p) }, |p| unsafe { iomanX_remove(p) }, true)
}

#[inline(never)]
fn op_mkdir() -> i32 {
    // Upstream initial retval is the literal -19 here.
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let devtype = devscan_gettype(path);
    let mut retval: i32 = -19;
    if devtype == DEVTYPE_IOMAN {
        retval = unsafe { io_mkdir(path) };
    } else if devtype == DEVTYPE_IOMANX {
        retval = unsafe { iomanX_mkdir(path, 0o644) };
    }
    reply_file(RLY_MKDIR, retval)
}

#[inline(never)]
fn op_rmdir() -> i32 {
    op_path_req(RLY_RMDIR, |p| unsafe { io_rmdir(p) }, |p| unsafe { iomanX_rmdir(p) }, true)
}

#[inline(never)]
fn op_dopen() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let devtype = devscan_gettype(path);
    let mut retval: i32 = -ENODEV;
    if devtype != DEVTYPE_INVALID {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_dopen(path, 0) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_dopen(path) };
        }
        if retval > 0 {
            retval = fdh_getfd(devtype, retval);
        }
    }
    reply_file(RLY_DOPEN, retval)
}

#[inline(never)]
fn op_dclose() -> i32 {
    if recv_pkt_len() != SZ_CLOSE_REQ as i32 {
        return -1;
    }
    let fd = unsafe { recv_pkt().rd32(6) } as i32;
    let mut retval: i32 = -ENODEV;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        if devtype == DEVTYPE_IOMAN {
            retval = unsafe { io_dclose(realfd) };
        } else if devtype == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_dclose(realfd) };
        }
        if retval == 0 {
            fdh_freefd(fd);
        }
    }
    reply_file(RLY_DCLOSE, retval)
}

#[inline(never)]
fn dirent_plain() -> *mut IoDirent {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(DIRENT_PLAIN) })
}

#[inline(never)]
fn dirent_x() -> *mut IoxDirent {
    core::hint::black_box(unsafe { &mut *core::ptr::addr_of_mut!(DIRENT_X) })
}

#[inline(never)]
fn active_get() -> i32 {
    unsafe { *core::ptr::addr_of!(ACTIVE) }
}

#[inline(never)]
fn active_set(v: i32) {
    unsafe { *core::ptr::addr_of_mut!(ACTIVE) = v };
}

#[inline(never)]
fn op_dread() -> i32 {
    if recv_pkt_len() != SZ_CLOSE_REQ as i32 {
        return -1;
    }
    let fd = unsafe { recv_pkt().rd32(6) } as i32;
    let s = send_pkt();
    unsafe { core::ptr::write_bytes(s.0, 0, SZ_DREAD_RLY) };
    let mut retval: i32 = -ENODEV;
    if let Some((devtype, realfd)) = fdh_lookup(fd) {
        if devtype == DEVTYPE_IOMAN {
            let d = unsafe { &mut *dirent_plain() };
            retval = unsafe { io_dread(realfd, d as *mut IoDirent as *mut c_void) };
            if retval > 0 {
                unsafe {
                    s.wr32(10, convmode_to_iomanx(d.stat.mode));
                    s.wr32(14, d.stat.attr);
                    s.wr32(18, d.stat.size);
                    s.wr32(46, 0);
                    copy_slice(s.0.add(22), d.stat.ctime.as_ptr(), 8);
                    copy_slice(s.0.add(30), d.stat.atime.as_ptr(), 8);
                    copy_slice(s.0.add(38), d.stat.mtime.as_ptr(), 8);
                    copy_name255(s.0.add(50), d.name.as_ptr());
                }
            }
        } else if devtype == DEVTYPE_IOMANX {
            let d = unsafe { &mut *dirent_x() };
            retval = unsafe { iomanX_dread(realfd, d) };
            if retval > 0 {
                unsafe {
                    s.wr32(10, d.stat.mode);
                    s.wr32(14, d.stat.attr);
                    s.wr32(18, d.stat.size);
                    s.wr32(46, 0);
                    copy_slice(s.0.add(22), d.stat.ctime.as_ptr(), 8);
                    copy_slice(s.0.add(30), d.stat.atime.as_ptr(), 8);
                    copy_slice(s.0.add(38), d.stat.mtime.as_ptr(), 8);
                    copy_name255(s.0.add(50), d.name.as_ptr());
                }
            }
        }
    }
    unsafe {
        s.wr32(0, RLY_DREAD);
        s.wr16(4, SZ_DREAD_RLY as u16);
        s.wr32(6, retval as u32);
    }
    if net_send(s.0, SZ_DREAD_RLY) < 0 {
        -1
    } else {
        0
    }
}

#[inline(never)]
unsafe fn copy_slice(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

#[inline(never)]
unsafe fn copy_name255(dst: *mut u8, src: *const u8) {
    // strncpy(dst, src, 255) + forced NUL at 255 (upstream).
    let mut i = 0;
    while i < 255 {
        let b = *src.add(i);
        *dst.add(i) = b;
        if b == 0 {
            // strncpy pads with NULs; reply was memset to 0, done.
            return;
        }
        i += 1;
    }
    *dst.add(255) = 0;
}

#[inline(never)]
fn op_format() -> i32 {
    if recv_pkt_len() != SZ_FORMAT_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let arglen = unsafe { r.rd32(6) } as i32;
    let dev = path_buf();
    recv_path(dev, 10);
    let blockdev = path_buf2();
    recv_path(blockdev, 266);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(dev) == DEVTYPE_IOMANX {
        if arglen == 0 {
            let arg: [i32; 3] = [8192, 0x2d66, 0];
            retval = unsafe { iomanX_format(dev, blockdev, arg.as_ptr() as *mut c_void, 12) };
        } else {
            // Bounded to the 256-byte packet arg field (upstream
            // passes the client length unchecked).
            let alen = core::cmp::min(arglen, 256);
            let argp = unsafe { r.0.add(522) };
            retval = unsafe { iomanX_format(dev, blockdev, argp as *mut c_void, alen) };
        }
    }
    reply_file(RLY_FORMAT, retval)
}

#[inline(never)]
fn op_rename() -> i32 {
    if recv_pkt_len() != SZ_SYMLINK_REQ as i32 {
        return -1;
    }
    let oldp = path_buf();
    recv_path(oldp, 10);
    let newp = path_buf2();
    recv_path(newp, 266);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(oldp) == DEVTYPE_IOMANX {
        if devscan_gettype(newp) == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_rename(oldp, newp) };
        } else {
            retval = -1;
        }
    }
    // Upstream bug: rename replies with SYMLINK_RLY. Preserved.
    reply_file(RLY_SYMLINK, retval)
}

#[inline(never)]
fn op_symlink() -> i32 {
    if recv_pkt_len() != SZ_SYMLINK_REQ as i32 {
        return -1;
    }
    let oldp = path_buf();
    recv_path(oldp, 10);
    let newp = path_buf2();
    recv_path(newp, 266);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(oldp) == DEVTYPE_IOMANX {
        if devscan_gettype(newp) == DEVTYPE_IOMANX {
            retval = unsafe { iomanX_symlink(oldp, newp) };
        } else {
            retval = -1;
        }
    }
    reply_file(RLY_SYMLINK, retval)
}

#[inline(never)]
fn op_chdir() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(path) == DEVTYPE_IOMANX {
        retval = unsafe { iomanX_chdir(path) };
    }
    reply_file(RLY_CHDIR, retval)
}

#[inline(never)]
fn op_sync() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let flags = unsafe { recv_pkt().rd32(6) } as i32;
    let path = path_buf();
    recv_path(path, 10);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(path) == DEVTYPE_IOMANX {
        retval = unsafe { iomanX_sync(path, flags) };
    }
    reply_file(RLY_SYNC, retval)
}

#[inline(never)]
fn op_mount() -> i32 {
    if recv_pkt_len() != SZ_MOUNT_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let fsname = path_buf();
    recv_path(fsname, 6);
    let devname = path_buf2();
    recv_path(devname, 262);
    let flag = unsafe { r.rd32(518) } as i32;
    let arglen = unsafe { r.rd32(778) } as i32;
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(fsname) == DEVTYPE_IOMANX {
        let alen = core::cmp::min(core::cmp::max(arglen, 0), 256);
        let argp = unsafe { r.0.add(522) };
        retval = unsafe { iomanX_mount(fsname, devname, flag, argp as *mut c_void, alen) };
    }
    reply_file(RLY_MOUNT, retval)
}

#[inline(never)]
fn op_umount() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let path = path_buf();
    recv_path(path, 10);
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(path) == DEVTYPE_IOMANX {
        retval = unsafe { iomanX_umount(path) };
    }
    reply_file(RLY_UMOUNT, retval)
}

#[inline(never)]
fn op_readlink() -> i32 {
    if recv_pkt_len() != SZ_OPEN_REQ as i32 {
        return -1;
    }
    let r = recv_pkt();
    let buflen_raw = unsafe { r.rd32(6) } as i32;
    let path = path_buf();
    recv_path(path, 10);
    let s = send_pkt();
    unsafe { core::ptr::write_bytes(s.0, 0, SZ_READLINK_RLY) };
    let mut retval: i32 = -ENODEV;
    if devscan_gettype(path) == DEVTYPE_IOMANX {
        // Upstream passes the raw network-order word as buflen;
        // converted + clamped here (safety deviation).
        let buflen = core::cmp::min(core::cmp::max(buflen_raw, 0), 256);
        retval = unsafe { iomanX_readlink(path, s.0.add(10), buflen as u32) };
    }
    unsafe {
        s.wr32(0, RLY_READLINK);
        s.wr16(4, SZ_READLINK_RLY as u16);
        s.wr32(6, retval as u32);
    }
    if net_send(s.0, SZ_READLINK_RLY) < 0 {
        -1
    } else {
        0
    }
}

// Upstream stubs: return -1 without replying (drops the connection).
#[inline(never)]
fn op_stub() -> i32 {
    -1
}

// ---------------------------------------------------------------------
// Listener + server thread.

#[inline(never)]
fn listener() {
    loop {
        let len = accept_pktunknown(recv_pkt());
        if len < 6 {
            return;
        }
        set_recv_len(len);
        let cmd = unsafe { recv_pkt().rd32(0) };
        let retval = match cmd {
            CMD_OPEN => op_open(),
            CMD_CLOSE => op_close(),
            CMD_READ => op_read(),
            CMD_WRITE => op_write(),
            CMD_LSEEK => op_lseek(),
            CMD_IOCTL => op_ioctl(),
            CMD_REMOVE => op_remove(),
            CMD_MKDIR => op_mkdir(),
            CMD_RMDIR => op_rmdir(),
            CMD_DOPEN => op_dopen(),
            CMD_DCLOSE => op_dclose(),
            CMD_DREAD => op_dread(),
            CMD_GETSTAT | CMD_CHSTAT | CMD_LSEEK64 | CMD_DEVCTL | CMD_IOCTL2 => op_stub(),
            CMD_FORMAT => op_format(),
            CMD_RENAME => op_rename(),
            CMD_CHDIR => op_chdir(),
            CMD_SYNC => op_sync(),
            CMD_MOUNT => op_mount(),
            CMD_UMOUNT => op_umount(),
            CMD_SYMLINK => op_symlink(),
            CMD_READLINK => op_readlink(),
            CMD_INFO => op_info(),
            CMD_FSTYPE => op_fstype(),
            CMD_DEVLIST => op_devlist(),
            _ => 0,
        };
        if retval == -1 {
            return;
        }
    }
}

extern "C" fn serv_entry(_arg: *mut c_void) {
    serv_main();
}

#[inline(never)]
fn serv_main() {
    devscan_setup(DEVSCAN_MASK);
    fdh_setup();
    let mut addr = [0u8; 16];
    addr[0] = AF_INET as u8;
    addr[1] = 0;
    addr[2] = (LISTEN_PORT >> 8) as u8;
    addr[3] = LISTEN_PORT as u8;
    let mut sock: i32 = -1;
    while sock < 0 {
        sock = unsafe { lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP) };
    }
    if unsafe { lwip_bind(sock, addr.as_ptr(), 16) } < 0 {
        unsafe { lwip_close(sock) };
        unsafe { ExitDeleteThread() };
    }
    if unsafe { lwip_listen(sock, 5) } < 0 {
        unsafe { lwip_close(sock) };
        unsafe { ExitDeleteThread() };
    }
    active_set(1);
    while active_get() != 0 {
        let mut caddr = [0u8; 16];
        let mut clen: i32 = 16;
        let csock = unsafe { lwip_accept(sock, caddr.as_mut_ptr(), &mut clen) };
        if csock < 0 {
            continue;
        }
        if get_sock() > 0 {
            // Second simultaneous client: upstream closes the
            // current socket and leaks this one; we close both.
            close_socket();
            unsafe { lwip_close(csock) };
            continue;
        }
        set_sock(csock);
        listener();
        close_socket();
    }
    if get_sock() > 0 {
        close_socket();
    }
    unsafe { lwip_close(sock) };
    unsafe { ExitDeleteThread() };
}

#[inline(never)]
fn init_server() -> bool {
    match Thread::spawn_with_stack(serv_entry, 0x43, 0x800) {
        Ok(th) => {
            unsafe { *core::ptr::addr_of_mut!(PID) = th.id() };
            match th.start(core::ptr::null_mut()) {
                Ok(()) => {
                    core::mem::forget(th);
                    true
                }
                Err(_) => false,
            }
        }
        Err(_) => false,
    }
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        Kprintf(b"PS2_TcpFileDriver - v1.0 - Copyright (c) 2004 adresd\n\0".as_ptr());
    }
    if devscan_getmodule(ioman_ident(), IOMAN_IDENT.len()).is_null()
        || devscan_getmodule(iomanx_ident(), IOMANX_IDENT.len()).is_null()
    {
        return MODULE_NO_RESIDENT_END;
    }
    if init_server() {
        MODULE_RESIDENT_END
    } else {
        MODULE_NO_RESIDENT_END
    }
}
