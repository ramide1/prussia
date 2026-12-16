//! EE file I/O client over SIF RPC (ps2sdk `fio*` equivalent).
//!
//! Behavioural port of ps2sdk `ee/kernel/src/fileio.c` client side
//! (blocking mode): argument structs mirror `fileio-common.h`, transfers
//! mirror the IOP server protocol (bulk read via direct DMA, head/tail
//! via `_fio_read_data` copied in the completion callback, writes via
//! RDATA pull). `FIO_NOWAIT` mode is not offered; all calls block.

#![no_std]
#![deny(missing_docs)]

/// Extended file I/O client (`fileXio` subset used by libhdd).
pub mod filexio;

use core::ptr;
use prussia_kernel::sema::{i_signal_sema, Sema, SemaConfig};
use prussia_kernel::InInterrupt;
use prussia_sif::rpc::{Client, EndFunc};
use prussia_sif::{Result, SifError};

const FIO_SID: i32 = 0x8000_0001u32 as i32;
const PATH_MAX: usize = 256;

const F_OPEN: i32 = 0;
const F_CLOSE: i32 = 1;
const F_READ: i32 = 2;
const F_WRITE: i32 = 3;
const F_LSEEK: i32 = 4;
const F_IOCTL: i32 = 5;
const F_REMOVE: i32 = 6;
const F_MKDIR: i32 = 7;
const F_RMDIR: i32 = 8;
const F_DOPEN: i32 = 9;
const F_DCLOSE: i32 = 10;
const F_DREAD: i32 = 11;
const F_GETSTAT: i32 = 12;
const F_CHSTAT: i32 = 13;
const F_FORMAT: i32 = 14;

/// Open flags (io_common.h).
pub const O_RDONLY: i32 = 0x0001;
/// Open flags (io_common.h).
pub const O_WRONLY: i32 = 0x0002;
/// Open flags (io_common.h).
pub const O_RDWR: i32 = 0x0003;
/// Open flags (io_common.h).
pub const O_APPEND: i32 = 0x0100;
/// Open flags (io_common.h).
pub const O_CREAT: i32 = 0x0200;
/// Open flags (io_common.h).
pub const O_TRUNC: i32 = 0x0400;
/// Open flags (io_common.h).
pub const O_EXCL: i32 = 0x0800;

/// Seek origins (io_common.h).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SeekFrom {
    /// `FIO_SEEK_SET`
    Start = 0,
    /// `FIO_SEEK_CUR`
    Current = 1,
    /// `FIO_SEEK_END`
    End = 2,
}

/// `io_stat_t` (io_common.h), 40 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct IoStat {
    /// Mode bits.
    pub mode: u32,
    /// Attributes.
    pub attr: u32,
    /// Low 32 bits of size.
    pub size: u32,
    /// Creation time (packed bytes).
    pub ctime: [u8; 8],
    /// Access time (packed bytes).
    pub atime: [u8; 8],
    /// Modification time (packed bytes).
    pub mtime: [u8; 8],
    /// High 32 bits of size.
    pub hisize: u32,
}

const _: () = assert!(core::mem::size_of::<IoStat>() == 40);

impl IoStat {
    /// Full file size.
    pub fn size_bytes(&self) -> u64 {
        ((self.hisize as u64) << 32) | self.size as u64
    }
    /// Whether this describes a directory (FIO_S_IFDIR, iox_stat.h).
    pub fn is_dir(&self) -> bool {
        self.mode & 0xf000 == 0x1000
    }
    /// Whether this describes a regular file (FIO_S_IFREG).
    pub fn is_file(&self) -> bool {
        self.mode & 0xf000 == 0x2000
    }
}

/// `io_dirent_t` (io_common.h), 300 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IoDirent {
    /// Entry stats.
    pub stat: IoStat,
    /// Entry name (NUL-terminated within 256 bytes).
    pub name: [u8; 256],
    /// Driver-private data.
    pub privdata: u32,
}

const _: () = assert!(core::mem::size_of::<IoDirent>() == 300);

impl IoDirent {
    /// Entry name as a string slice (empty/invalid UTF-8 yields "").
    pub fn name_str(&self) -> &str {
        let end = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.name.len());
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }
}

#[repr(C, align(16))]
struct OpenArg {
    mode: i32,
    name: [u8; PATH_MAX],
}

#[repr(C, align(16))]
struct ReadArg {
    fd: i32,
    ptr: *const u8,
    size: i32,
    read_data: *mut u8,
}

#[repr(C, align(16))]
struct WriteArg {
    fd: i32,
    ptr: *const u8,
    size: u32,
    mis: u32,
    aligned: [u8; 16],
}

#[repr(C, align(16))]
struct LseekArg {
    p: i32, // fd before, result after
    offset: i32,
    whence: i32,
    _pad: i32,
}

#[repr(C, align(16))]
struct IoctlArg {
    p: i32,
    request: i32,
    data: [u8; 1024],
}

#[repr(C, align(16))]
struct DreadArg {
    p: i32,
    buf: *mut IoDirent,
    _pad: [u8; 8],
}

#[repr(C, align(16))]
struct GetstatArg {
    p: usize, // stat buf ptr before, result after (low word)
    name: [u8; PATH_MAX],
}

#[repr(C, align(16))]
struct ChstatArg {
    p: i32, // cbit before, result after
    stat: IoStat,
    name: [u8; PATH_MAX],
}

#[repr(C, align(16))]
struct PathArg {
    path: [u8; PATH_MAX],
}

/// `_fio_read_data` (48 bytes).
#[repr(C)]
struct FioReadData {
    size1: u32,
    size2: u32,
    dest1: *const u8,
    dest2: *const u8,
    buf1: [u8; 16],
    buf2: [u8; 16],
}

#[repr(align(64))]
struct AlignedBuf<const N: usize>([u8; N]);

static mut RECV_DATA: AlignedBuf<64> = AlignedBuf([0; 64]);
static mut INTR_DATA: AlignedBuf<128> = AlignedBuf([0; 128]);

// Static DMA target buffers. IOP DMA destinations must NOT be stack
// addresses: on PCSX2, IOP DMA to EE stack addresses silently lands in
// the wrong place / corrupts adjacent frames (verified empirically for
// stat/dirents; the recv-result buffer had the same failure). All IOP
// DMA targets in this crate therefore live in BSS statics, guarded by
// the I/O semaphore (single-directory-instance limitation for Dir).
static mut STAT_BUF: IoStat = IoStat {
    mode: 0,
    attr: 0,
    size: 0,
    ctime: [0; 8],
    atime: [0; 8],
    mtime: [0; 8],
    hisize: 0,
};
static mut DIRENT_BUF: IoDirent = IoDirent {
    stat: IoStat {
        mode: 0,
        attr: 0,
        size: 0,
        ctime: [0; 8],
        atime: [0; 8],
        mtime: [0; 8],
        hisize: 0,
    },
    name: [0; 256],
    privdata: 0,
};
static mut READ_BOUNCE: AlignedBuf<16384> = AlignedBuf([0; 16384]);

fn uncached(p: *mut u8) -> *mut u8 {
    (p as usize | 0x2000_0000) as *mut u8
}

fn recv_slice() -> &'static mut [u8] {
    let buf = unsafe { ptr::addr_of_mut!(RECV_DATA.0) as *mut u8 };
    unsafe { core::slice::from_raw_parts_mut(buf, 4) }
}

fn recv_result() -> i32 {
    // Result word arrives via DMA into RECV_DATA; read uncached.
    let p = uncached(unsafe { ptr::addr_of_mut!(RECV_DATA.0) as *mut u8 }) as *const i32;
    unsafe { ptr::read_volatile(p) }
}

fn copy_path(dst: &mut [u8; PATH_MAX], src: &str) {
    let bytes = src.as_bytes();
    let n = core::cmp::min(bytes.len(), PATH_MAX - 1);
    dst[..n].copy_from_slice(&bytes[..n]);
    dst[n] = 0;
    for b in &mut dst[n + 1..] {
        *b = 0;
    }
}

/// File I/O client bound to the IOP fileio server.
pub struct FileIo {
    client: Option<Client>,
    io_sema: Option<Sema>,
}

impl FileIo {
    /// Bind to the IOP fileio server and create the I/O lock semaphore.
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        // Overall ~2 s budget (see `bind_with_retry`).
        let deadline = prussia_kernel::timers::cpu_ticks().wrapping_add(294_912_000);
        for _ in 0..2000 {
            if prussia_kernel::timers::cpu_ticks().wrapping_sub(deadline) < 0x8000_0000 {
                break;
            }
            match Client::bind(FIO_SID) {
                Ok(c) => {
                    if c.server_bound() {
                        client = Some(c);
                        break;
                    }
                }
                // A timed-out bind (lost reply; see
                // `Client::bind`) retries like an unbound one.
                Err(_) => continue,
            }
        }
        let client = match client {
            Some(c) => c,
            None => return Err(SifError(-0xd612)),
        };
        let io_sema = Sema::create(SemaConfig::binary()).map_err(|e| SifError(e.0))?;
        Ok(Self {
            client: Some(client),
            io_sema: Some(io_sema),
        })
    }

    fn client_mut(&self) -> &mut Client {
        // SAFETY: serialised by io_sema (all callers hold IoGuard), and
        // `client` is fully initialised before FileIo is shared (init()).
        unsafe {
            let slot = &mut *(ptr::addr_of!(self.client) as *mut Option<Client>);
            slot.as_mut().expect("FileIo not initialised")
        }
    }

    fn lock(&self) -> IoGuard<'_> {
        if let Some(s) = &self.io_sema {
            let _ = s.wait();
        }
        IoGuard { io: self }
    }

    fn call_result(&self, fno: i32, send: &[u8]) -> Result<i32> {
        let recv_buf = unsafe { ptr::addr_of_mut!(RECV_DATA.0) as *mut u8 };
        let recv = unsafe { core::slice::from_raw_parts_mut(recv_buf, 4) };
        self.client_mut().call(fno, send, recv)?;
        Ok(recv_result())
    }

    /// Open a file (`fioOpen`); `mode` is a combination of `O_*` flags.
    pub fn open(&self, path: &str, mode: i32) -> Result<File<'_>> {
        let fd = {
            let _guard = self.lock();
            let mut arg = OpenArg {
                mode,
                name: [0; PATH_MAX],
            };
            copy_path(&mut arg.name, path);
            let send = unsafe {
                core::slice::from_raw_parts(&arg as *const OpenArg as *const u8, core::mem::size_of::<OpenArg>())
            };
            self.call_result(F_OPEN, send)?
        };
        if fd < 0 {
            return Err(SifError(fd));
        }
        Ok(File { io: self, fd })
    }

    /// Remove a file (`fioRemove`).
    pub fn remove(&self, path: &str) -> Result<i32> {
        self.path_op(path, F_REMOVE)
    }

    /// Create a directory (`fioMkdir`).
    pub fn mkdir(&self, path: &str) -> Result<i32> {
        self.path_op(path, F_MKDIR)
    }

    /// Remove a directory (`fioRmdir`).
    pub fn rmdir(&self, path: &str) -> Result<i32> {
        self.path_op(path, F_RMDIR)
    }

    /// Format a device (`fioFormat`).
    pub fn format(&self, path: &str) -> Result<i32> {
        self.path_op(path, F_FORMAT)
    }

    fn path_op(&self, path: &str, fno: i32) -> Result<i32> {
        let _guard = self.lock();
        let mut arg = PathArg { path: [0; PATH_MAX] };
        copy_path(&mut arg.path, path);
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const PathArg as *const u8, core::mem::size_of::<PathArg>())
        };
        // Result overwrites the first word of the same buffer.
        let send_ptr = &arg as *const PathArg as *mut u8;
        let send2 = unsafe {
            core::slice::from_raw_parts(send_ptr, core::mem::size_of::<PathArg>())
        };
        let _ = send;
        self.client_mut().call(fno, send2, recv_slice())?;
        Ok(recv_result())
    }

    /// Stats for a path (`fioGetstat`).
    pub fn getstat(&self, path: &str) -> Result<IoStat> {
        let _guard = self.lock();
        let stat_ptr = unsafe { ptr::addr_of_mut!(STAT_BUF) };
        let mut arg = GetstatArg {
            p: stat_ptr as usize,
            name: [0; PATH_MAX],
        };
        copy_path(&mut arg.name, path);
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const GetstatArg as *const u8, core::mem::size_of::<GetstatArg>())
        };
        self.client_mut().call(F_GETSTAT, send, recv_slice())?;
        let result = recv_result();
        if result < 0 {
            return Err(SifError(result));
        }
        prussia_kernel::invalid_dcache(stat_ptr as *const u8, unsafe {
            (stat_ptr as *const u8).add(core::mem::size_of::<IoStat>())
        });
        Ok(unsafe { ptr::read(stat_ptr) })
    }

    /// Change stats fields selected by `cbit` (`fioChstat`).
    pub fn chstat(&self, path: &str, stat: &IoStat, cbit: u32) -> Result<i32> {
        let _guard = self.lock();
        let mut arg = ChstatArg {
            p: cbit as i32,
            stat: *stat,
            name: [0; PATH_MAX],
        };
        copy_path(&mut arg.name, path);
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const ChstatArg as *const u8, core::mem::size_of::<ChstatArg>())
        };
        self.client_mut().call(F_CHSTAT, send, recv_slice())?;
        Ok(recv_result())
    }

    /// Raw ioctl (`fioIoctl`): copies up to `data.len()` (max 1024) in and back.
    pub fn ioctl(&self, fd: i32, request: i32, data: &mut [u8]) -> Result<i32> {
        let _guard = self.lock();
        let mut arg = IoctlArg {
            p: fd,
            request,
            data: [0; 1024],
        };
        let n = core::cmp::min(data.len(), 1024);
        arg.data[..n].copy_from_slice(&data[..n]);
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const IoctlArg as *const u8, core::mem::size_of::<IoctlArg>())
        };
        self.client_mut().call(F_IOCTL, send, recv_slice())?;
        data[..n].copy_from_slice(&arg.data[..n]);
        Ok(recv_result())
    }

    fn dopen_raw(&self, path: &[u8; PATH_MAX]) -> Result<i32> {
        let _guard = self.lock();
        let arg = PathArg { path: *path };
        let send_ptr = &arg as *const PathArg as *mut u8;
        let send = unsafe {
            core::slice::from_raw_parts(send_ptr, core::mem::size_of::<PathArg>())
        };
        self.client_mut().call(F_DOPEN, send, recv_slice())?;
        let fd = recv_result();
        if fd < 0 {
            return Err(SifError(fd));
        }
        Ok(fd)
    }

    /// Open a directory for iteration (`fioDopen`).
    pub fn open_dir(&self, path: &str) -> Result<Dir<'_>> {
        let mut path_buf = [0u8; PATH_MAX];
        copy_path(&mut path_buf, path);
        let fd = self.dopen_raw(&path_buf)?;
        Ok(Dir {
            io: self,
            fd,
            path: path_buf,
        })
    }
}

struct IoGuard<'a> {
    io: &'a FileIo,
}

impl Drop for IoGuard<'_> {
    fn drop(&mut self) {
        if let Some(s) = &self.io.io_sema {
            let _ = s.signal();
        }
    }
}

/// Completion-callback parameter block for reads (mirrors
/// upstream's `_fio_completion_sema` design: the end function
/// copies the head/tail edges and signals the completion
/// semaphore the blocking caller polls with a bounded wait).
struct ReadEndParam {
    intr: *mut FioReadData,
    sema_id: i32,
}

static mut READ_END_PARAM: ReadEndParam = ReadEndParam {
    intr: ptr::null_mut(),
    sema_id: -1,
};

fn read_intr_end(token: &mut InInterrupt, param: *mut core::ffi::c_void) {
    // SAFETY: param points at READ_END_PARAM (set by read_chunk
    // under the I/O lock before the call); its `intr` points at
    // INTR_DATA, filled by the IOP via DMA before signalling
    // completion. Read the IOP-filled fields through the
    // uncached alias.
    let param = unsafe { &*(param as *const ReadEndParam) };
    let uncached_data = uncached(param.intr as *mut u8) as *const FioReadData;
    unsafe {
        let size1 = (*uncached_data).size1 as usize;
        let dest1 = (*uncached_data).dest1;
        let size2 = (*uncached_data).size2 as usize;
        let dest2 = (*uncached_data).dest2;
        if size1 > 0 && !dest1.is_null() {
            let src = (*(uncached_data)).buf1.as_ptr();
            ptr::copy_nonoverlapping(src, dest1 as *mut u8, size1);
        }
        if size2 > 0 && !dest2.is_null() {
            let src = (*(uncached_data)).buf2.as_ptr();
            ptr::copy_nonoverlapping(src, dest2 as *mut u8, size2);
        }
    }
    if param.sema_id >= 0 {
        let _ = i_signal_sema(token, param.sema_id);
    }
}

const READ_END: EndFunc = read_intr_end;

/// An open file. Dropping closes it.
pub struct File<'a> {
    io: &'a FileIo,
    fd: i32,
}

impl<'a> File<'a> {
    /// Raw file descriptor.
    pub fn fd(&self) -> i32 {
        self.fd
    }

    /// Read up to `buf.len()` bytes (`fioRead`); returns bytes read.
    /// Transfers go through a static bounce buffer (IOP DMA destinations
    /// must not be stack addresses on PCSX2), chunked to its size.
    pub fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        let mut total = 0usize;
        while total < buf.len() {
            let want = core::cmp::min(16384, buf.len() - total);
            let bounce = unsafe {
                core::slice::from_raw_parts_mut(
                    ptr::addr_of_mut!(READ_BOUNCE.0) as *mut u8,
                    want,
                )
            };
            let n = self.read_chunk(bounce)?;
            if n == 0 {
                break;
            }
            buf[total..total + n].copy_from_slice(&bounce[..n]);
            total += n;
            if n < want {
                break;
            }
        }
        Ok(total)
    }

    fn read_chunk(&mut self, dest: &mut [u8]) -> Result<usize> {
        let _guard = self.io.lock();
        let intr_ptr = unsafe { ptr::addr_of_mut!(INTR_DATA.0) as *mut u8 };
        let arg = ReadArg {
            fd: self.fd,
            ptr: dest.as_mut_ptr(),
            size: dest.len() as i32,
            read_data: intr_ptr,
        };
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const ReadArg as *const u8, core::mem::size_of::<ReadArg>())
        };
        let recv_buf = unsafe { ptr::addr_of_mut!(RECV_DATA.0) as *mut u8 };
        let recv = unsafe { core::slice::from_raw_parts_mut(recv_buf, 4) };
        // Async call + bounded completion wait (upstream signals
        // `_fio_completion_sema` from `_fio_read_intr`): on
        // hardware the IOP read handler can stall in its
        // `sceSifDmaStat` chunk loop or its reply packet can be
        // lost after uLaunchELF launch (SIF2 IOP->EE wedge,
        // unresolved) — an unbounded wait hangs the caller
        // forever there, so expire with a typed error instead
        // (2 s is orders of magnitude above a 16 KiB chunk DMA).
        let sema = Sema::create(SemaConfig::signalling()).map_err(|e| SifError(e.0))?;
        unsafe {
            let p = ptr::addr_of_mut!(READ_END_PARAM);
            (*p).intr = intr_ptr as *mut FioReadData;
            (*p).sema_id = sema.id();
        }
        let param_ptr = unsafe { ptr::addr_of_mut!(READ_END_PARAM) } as *mut core::ffi::c_void;
        self.io
            .client_mut()
            .call_async(F_READ, send, recv, Some(READ_END), param_ptr)?;
        let deadline = prussia_kernel::timers::cpu_ticks().wrapping_add(294_912_000);
        while sema.try_wait().is_err() {
            if prussia_kernel::timers::cpu_ticks().wrapping_sub(deadline) < 0x8000_0000 {
                // Local extension: read-completion timeout.
                return Err(SifError(-0xd613));
            }
            core::hint::spin_loop();
        }
        prussia_kernel::invalid_dcache(dest.as_ptr(), unsafe { dest.as_ptr().add(dest.len()) });
        let n = recv_result();
        if n < 0 {
            Err(SifError(n))
        } else {
            Ok(n as usize)
        }
    }

    /// Write all of `buf` (`fioWrite`); returns bytes written.
    pub fn write(&mut self, buf: &[u8]) -> Result<usize> {
        let _guard = self.io.lock();
        let mut mis: u32 = 0;
        let mut aligned = [0u8; 16];
        let addr = buf.as_ptr() as usize;
        if addr & 0xf != 0 {
            mis = (16 - (addr & 0xf)) as u32;
            if mis as usize > buf.len() {
                mis = buf.len() as u32;
            }
            aligned[..mis as usize].copy_from_slice(&buf[..mis as usize]);
        }
        prussia_kernel::sync_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
        let arg = WriteArg {
            fd: self.fd,
            ptr: buf.as_ptr(),
            size: buf.len() as u32,
            mis,
            aligned,
        };
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const WriteArg as *const u8, core::mem::size_of::<WriteArg>())
        };
        let recv_buf = unsafe { ptr::addr_of_mut!(RECV_DATA.0) as *mut u8 };
        let recv = unsafe { core::slice::from_raw_parts_mut(recv_buf, 4) };
        self.io.client_mut().call(F_WRITE, send, recv)?;
        let n = recv_result();
        if n < 0 {
            Err(SifError(n))
        } else {
            Ok(n as usize)
        }
    }

    /// Write one byte (`fioPutc`).
    pub fn putc(&mut self, c: u8) -> Result<()> {
        self.write(&[c]).map(|_| ())
    }

    /// Read a line up to (excluding) `'\n'` (`fioGets` semantics);
    /// returns bytes stored. Byte-at-a-time via bounce reads.
    pub fn read_line(&mut self, buf: &mut [u8]) -> Result<usize> {
        let mut i = 0;
        while i < buf.len() {
            let mut b = [0u8; 1];
            let n = self.read(&mut b)?;
            if n == 0 {
                break;
            }
            if b[0] == b'\n' {
                break;
            }
            buf[i] = b[0];
            i += 1;
        }
        Ok(i)
    }

    /// Read one byte (`fioGetc`); `None` at EOF/error.
    pub fn getc(&mut self) -> Option<u8> {
        let mut b = [0u8; 1];
        match self.read(&mut b) {
            Ok(1) => Some(b[0]),
            _ => None,
        }
    }

    /// Seek (`fioLseek`); returns the new offset.
    pub fn seek(&mut self, offset: i32, from: SeekFrom) -> Result<i32> {
        let _guard = self.io.lock();
        let mut arg = LseekArg {
            p: self.fd,
            offset,
            whence: from as i32,
            _pad: 0,
        };
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const LseekArg as *const u8, core::mem::size_of::<LseekArg>())
        };
        self.io.client_mut().call(F_LSEEK, send, recv_slice())?;
        let r = recv_result();
        if r < 0 {
            Err(SifError(r))
        } else {
            Ok(r)
        }
    }

    /// Close explicitly (Drop also closes).
    pub fn close(mut self) -> Result<i32> {
        let fd = self.fd;
        self.fd = -1;
        self.io.close_fd(fd)
    }
}

impl Drop for File<'_> {
    fn drop(&mut self) {
        if self.fd >= 0 {
            let _ = self.io.close_fd(self.fd);
            self.fd = -1;
        }
    }
}

impl FileIo {
    fn close_fd(&self, fd: i32) -> Result<i32> {
        let _guard = self.lock();
        let mut arg: i32 = fd;
        let send = unsafe { core::slice::from_raw_parts(&arg as *const i32 as *const u8, 4) };
        self.client_mut().call(F_CLOSE, send, recv_slice())?;
        Ok(recv_result())
    }
}

static mut ROMVER_CACHE: Option<[u8; 14]> = None;
static mut ROMVER_BUF: [u8; 64] = [0; 64];

/// `SetupRomInfo` equivalent: read `rom:ROMVER` through the IOP
/// heap (`SifLoadIopHeap` + `sceSifGetOtherData`, the upstream
/// path — not EE fileio `rom0:`, which wedges on hardware after
/// launcher launches) and cache the 14-byte ROM version string.
/// Returns the cached string (zero-filled when the read fails,
/// exactly upstream's zero-initialised cache).
pub fn setup_rom_info() -> [u8; 14] {
    if let Some(cached) = unsafe { *ptr::addr_of!(ROMVER_CACHE) } {
        return cached;
    }
    let _ = FileIo::init();
    let read = (|| -> Result<[u8; 14]> {
        let iop_addr = prussia_sif::bootstrap::alloc_iop_heap(256)?;
        prussia_sif::bootstrap::load_iop_heap("rom:ROMVER", iop_addr)?;
        // NOTE: upstream frees the IOP heap block here; skipped
        // because PCSX2's HLE IOP never replies to the free RPC
        // (same deviation as `prussia_gs::display::romver`). The
        // result is cached, so the 256-byte leak is one-off.
        let buf = unsafe { &mut *ptr::addr_of_mut!(ROMVER_BUF) };
        prussia_sif::sbv::iop_read(iop_addr as u32, buf).map_err(|e| match e {
            prussia_sif::sbv::SbvError::Sif(s) => s,
            _ => prussia_sif::SifError(-1),
        })?;
        let mut out = [0u8; 14];
        out.copy_from_slice(&buf[..14]);
        Ok(out)
    })();
    let out = read.unwrap_or([0u8; 14]);
    unsafe { *ptr::addr_of_mut!(ROMVER_CACHE) = Some(out) };
    out
}

/// `GetRomName` equivalent: the cached 14-byte ROM version
/// (see [`setup_rom_info`]).
pub fn get_rom_name() -> [u8; 14] {
    setup_rom_info()
}

/// `IsT10K` equivalent: TOOL machines report a ROMVER whose
/// region byte (index 4) is `'T'` and whose next byte is not
/// `'Z'` (upstream `rom0_info.c`).
pub fn is_t10k() -> bool {
    let romver = setup_rom_info();
    romver[4] == b'T' && romver[5] != b'Z'
}

/// `IsDESRMachine` equivalent: DESR kernels (EE+CCP) expose the
/// `ExecPSX` syscall (0x87); presence of its handler decides,
/// exactly upstream.
pub fn is_desr_machine() -> bool {
    prussia_kernel::handlers::get_syscall_handler(0x87) != 0
}

/// Read the console ROM version string (`rom0:ROMVER`, as in ps2sdk's
/// `rom0_info`/`GetRomName`); returns the first 14 bytes.
pub fn rom_name(io: &FileIo) -> Result<[u8; 14]> {
    let mut file = io.open("rom0:ROMVER", O_RDONLY)?;
    let mut buf = [0u8; 14];
    let n = file.read(&mut buf)?;
    let _ = n;
    Ok(buf)
}

/// `SifExecModuleFile` equivalent: read a module file through
/// fileio and start it from EE memory
/// (`prussia_sif::bootstrap::exec_module_buffer`). Upstream
/// allocates the image itself; here the caller supplies
/// `scratch` (documented deviation — keeps this crate free of
/// a forced global allocator). Returns `(result, modres)`.
pub fn exec_module_file(
    io: &FileIo,
    path: &str,
    args: &[u8],
    scratch: &mut [u8],
) -> Result<(i32, i32)> {
    let mut file = io.open(path, O_RDONLY)?;
    let size = file.seek(0, SeekFrom::End)? as usize;
    file.seek(0, SeekFrom::Start)?;
    if size > scratch.len() {
        return Err(SifError(-0xd606)); // -E_LIB_INVALID_ARG (scratch too small)
    }
    let mut read = 0usize;
    while read < size {
        let n = file.read(&mut scratch[read..size])?;
        if n == 0 {
            break;
        }
        read += n;
    }
    if read != size {
        return Err(SifError(-1));
    }
    prussia_sif::bootstrap::exec_module_buffer(&scratch[..size], args)
}

/// Directory iteration (`fioDopen`/`fioDread`/`fioDclose`).
/// Single-instance: entries share one static buffer (see DIRENT_BUF).
pub struct Dir<'a> {
    io: &'a FileIo,
    fd: i32,
    path: [u8; PATH_MAX],
}

impl<'a> Dir<'a> {
    /// Read the next entry; `None` at end of directory. The returned
    /// entry is overwritten by the next call.
    pub fn next(&mut self) -> Option<&IoDirent> {
        let buf_ptr = unsafe { ptr::addr_of_mut!(DIRENT_BUF) };
        let mut arg = DreadArg {
            p: self.fd,
            buf: buf_ptr,
            _pad: [0; 8],
        };
        let send = unsafe {
            core::slice::from_raw_parts(&arg as *const DreadArg as *const u8, core::mem::size_of::<DreadArg>())
        };
        let guard = self.io.lock();
        let res = self.io.client_mut().call(F_DREAD, send, recv_slice());
        drop(guard);
        match res {
            Ok(()) if recv_result() >= 0 => {
                prussia_kernel::invalid_dcache(
                    buf_ptr as *const u8,
                    unsafe { (buf_ptr as *const u8).add(core::mem::size_of::<IoDirent>()) },
                );
                // PCSX2's HLE rom0 dread signals EOF with a
                // zeroed entry and a success result (verified
                // 2026-12-15: names/modes empty, no negative
                // result); a real entry never has an empty
                // name, so treat it as end-of-directory.
                if unsafe { (*buf_ptr).name[0] } == 0 {
                    None
                } else {
                    Some(unsafe { &*buf_ptr })
                }
            }
            _ => None,
        }
    }

    /// Restart iteration from the first entry (`rewinddir`):
    /// the fileio protocol has no directory seek, so this
    /// closes and reopens the same path (entries added or
    /// removed since the open may differ, as with any
    /// close/reopen).
    pub fn rewind(&mut self) -> Result<()> {
        if self.fd >= 0 {
            let _guard = self.io.lock();
            let mut arg: i32 = self.fd;
            let send = unsafe { core::slice::from_raw_parts(core::ptr::addr_of!(arg) as *const u8, 4) };
            let _ = self.io.client_mut().call(F_DCLOSE, send, recv_slice());
            self.fd = -1;
        }
        self.fd = self.io.dopen_raw(&self.path)?;
        Ok(())
    }
}

impl Drop for Dir<'_> {
    fn drop(&mut self) {
        if self.fd >= 0 {
            let _guard = self.io.lock();
            let mut arg: i32 = self.fd;
            let send = unsafe { core::slice::from_raw_parts(&arg as *const i32 as *const u8, 4) };
            let _ = self.io.client_mut().call(F_DCLOSE, send, recv_slice());
            self.fd = -1;
        }
    }
}
