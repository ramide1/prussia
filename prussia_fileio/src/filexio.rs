//! Extended file I/O client (ps2sdk `fileXio`, AFL 2.0): the
//! full `fileXio_rpc.h` surface over the FILEXIO IOP server
//! (`FILEXIO_IRX`) — devctl/ioctl/ioctl2 with argument/buffer
//! copies through the control return packet, format,
//! mount/umount, directory open/read/close/getdir, open/close/
//! read/write (the `rests_pkt` edge-copy protocol on reads),
//! lseek/lseek64, getstat/chstat, mkdir/rmdir/remove/rename/
//! symlink/readlink/chdir, sync, copyfile, get_device_list,
//! set_rw_buffer_size and stop. Default mode is upstream's
//! `FXIO_WAIT` (blocking); `set_block_mode(false)` selects the
//! `FXIO_NOWAIT` completion model for the result-only
//! operations (`wait_async`/`sync` poll the completion
//! semaphore). Buffer-copying operations (devctl/ioctl2/read/
//! write) always complete synchronously before returning —
//! documented deviation from upstream NOWAIT for those calls
//! (upstream returns 0 and fills the buffer asynchronously).

use prussia_kernel::sema::{i_signal_sema, Sema, SemaConfig};
use prussia_kernel::InInterrupt;
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// FILEXIO service id (`fileXio.h`).
pub const FILEXIO_IRX: i32 = 0x0b0b_0b00;

/// Mount flag: normal.
pub const MOUNT_NORMAL: i32 = 0;
/// Mount flag: read-only (`FIO_MT_RDONLY`).
pub const MOUNT_RDONLY: i32 = 0x01;
/// Mount flag: robust.
pub const MOUNT_ROBUST: i32 = 0x02;

const CMD_DOPEN: i32 = 0x01;
const CMD_DREAD: i32 = 0x02;
const CMD_DCLOSE: i32 = 0x03;
const CMD_MOUNT: i32 = 0x04;
const CMD_UMOUNT: i32 = 0x05;
const CMD_GETDIR: i32 = 0x06;
const CMD_STOP: i32 = 0x07;
const CMD_COPYFILE: i32 = 0x08;
const CMD_OPEN: i32 = 0x09;
const CMD_CLOSE: i32 = 0x0A;
const CMD_READ: i32 = 0x0B;
const CMD_WRITE: i32 = 0x0C;
const CMD_LSEEK: i32 = 0x0D;
const CMD_IOCTL: i32 = 0x0E;
const CMD_RMDIR: i32 = 0x0F;
const CMD_GETSTAT: i32 = 0x10;
const CMD_CHSTAT: i32 = 0x11;
const CMD_FORMAT: i32 = 0x12;
const CMD_RENAME: i32 = 0x15;
const CMD_CHDIR: i32 = 0x16;
const CMD_SYNC: i32 = 0x17;
const CMD_DEVCTL: i32 = 0x18;
const CMD_SYMLINK: i32 = 0x19;
const CMD_READLINK: i32 = 0x1A;
const CMD_IOCTL2: i32 = 0x1B;
const CMD_LSEEK64: i32 = 0x1C;
const CMD_MKDIR: i32 = 0x1D;
const CMD_REMOVE: i32 = 0x1E;
const CMD_GETDEVICELIST: i32 = 0x1F;
const CMD_SETRWBUFFSIZE: i32 = 0x20;

/// Blocking mode result codes (`fileXio_rpc.h`).
pub const FXIO_WAIT: i32 = 0;
/// Non-blocking mode: calls return immediately with 0.
pub const FXIO_NOWAIT: i32 = 1;
/// `fileXioWaitAsync` completed code.
pub const FXIO_COMPLETE: i32 = 1;
/// `fileXioWaitAsync` still-running code.
pub const FXIO_INCOMPLETE: i32 = 0;

const CTL_BUF_SIZE: usize = 2048;

/// `iox_stat_t` (iox_stat.h), 64 bytes.
#[repr(C, align(64))]
#[derive(Clone, Copy, Default, Debug)]
pub struct IoxStat {
    /// Mode bits (includes the filesystem type for APA entries).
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
    /// Number of subs (main) / subpart number (sub).
    pub private_0: u32,
    /// Private field.
    pub private_1: u32,
    /// Private field.
    pub private_2: u32,
    /// Private field.
    pub private_3: u32,
    /// Private field.
    pub private_4: u32,
    /// Sector start.
    pub private_5: u32,
}

const _: () = assert!(core::mem::size_of::<IoxStat>() == 64);

/// `iox_dirent_t` (iox_stat.h): one directory entry.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct IoxDirent {
    /// Entry stats.
    pub stat: IoxStat,
    /// Entry name (NUL-terminated within 256 bytes).
    pub name: [u8; 256],
    /// Driver-private data pointer (as address).
    pub privdata: u32,
}

const _: () = assert!(core::mem::size_of::<IoxDirent>() == 384);

impl Default for IoxDirent {
    fn default() -> Self {
        let mut v = core::mem::MaybeUninit::<IoxDirent>::uninit();
        unsafe {
            core::ptr::write_bytes(v.as_mut_ptr() as *mut u8, 0, core::mem::size_of::<IoxDirent>());
            v.assume_init()
        }
    }
}

impl IoxDirent {
    /// Entry name as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.name.iter().position(|&b| b == 0).unwrap_or(256);
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }
}

/// `fileXioDirEntry` (`fileXioGetdir` results), aligned 64,
/// 192 bytes.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FxDirEntry {
    /// File size.
    pub file_size: u32,
    /// Properties (`FILEXIO_DIRFLAGS_*`).
    pub file_properties: u8,
    /// Filename (NUL-terminated within 129 bytes).
    pub filename: [u8; 129],
}

const _: () = assert!(core::mem::size_of::<FxDirEntry>() == 192);

impl Default for FxDirEntry {
    fn default() -> Self {
        let mut v = core::mem::MaybeUninit::<FxDirEntry>::uninit();
        unsafe {
            core::ptr::write_bytes(v.as_mut_ptr() as *mut u8, 0, core::mem::size_of::<FxDirEntry>());
            v.assume_init()
        }
    }
}

impl FxDirEntry {
    /// Filename as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.filename.iter().position(|&b| b == 0).unwrap_or(129);
        core::str::from_utf8(&self.filename[..end]).unwrap_or("")
    }

    /// True when the entry is a directory (`FILEXIO_DIRFLAGS_DIR`).
    pub fn is_dir(&self) -> bool {
        self.file_properties & 0x20 != 0
    }
}

/// `fileXioDevice` (`fileXioGetDeviceList` results), aligned 64,
/// 192 bytes.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FxDevice {
    /// Device name (NUL-terminated within 16 bytes).
    pub name: [u8; 16],
    /// Type bits (`FILEXIO_DT_*`).
    pub typ: u32,
    /// Driver version.
    pub version: u32,
    /// Human-readable description.
    pub desc: [u8; 128],
}

const _: () = assert!(core::mem::size_of::<FxDevice>() == 192);

impl Default for FxDevice {
    fn default() -> Self {
        let mut v = core::mem::MaybeUninit::<FxDevice>::uninit();
        unsafe {
            core::ptr::write_bytes(v.as_mut_ptr() as *mut u8, 0, core::mem::size_of::<FxDevice>());
            v.assume_init()
        }
    }
}

impl FxDevice {
    /// Device name as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.name.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }
}

/// `rests_pkt` (`fileXio.h`, 144 bytes): read alignment staging
/// filled by the IOP and consumed by the read end callback.
/// (16-byte aligned so the size stays 144; upstream leaves the
/// type unaligned inside its 64-byte-aligned buffer.)
#[repr(C, align(16))]
struct RestsPkt {
    ssize: i32,
    esize: i32,
    sbuf: u32,
    ebuf: u32,
    sbuffer: [u8; 64],
    ebuffer: [u8; 64],
}

const _: () = assert!(core::mem::size_of::<RestsPkt>() == 144);

static mut RESTS: RestsPkt = RestsPkt {
    ssize: 0,
    esize: 0,
    sbuf: 0,
    ebuf: 0,
    sbuffer: [0; 64],
    ebuffer: [0; 64],
};

/// Completion-semaphore id handed to the async end callback.
static mut COMPLETION_SEMA_ID: i32 = 0;

/// Async completion callback: signal the completion semaphore
/// (upstream `_fxio_intr`).
fn completion_end(token: &mut InInterrupt, param: *mut core::ffi::c_void) {
    let id = unsafe { *(param as *const i32) };
    let _ = i_signal_sema(token, id);
}

/// Read end callback (`recv_intr`): copy the alignment edge
/// buffers out of the uncached rests packet, as upstream.
fn read_end_callback(_token: &mut InInterrupt, param: *mut core::ffi::c_void) {
    let base = param as usize | 0x2000_0000;
    let (ssize, esize, sbuf, ebuf) = unsafe {
        (
            core::ptr::read_volatile(base as *const i32),
            core::ptr::read_volatile((base + 4) as *const i32),
            core::ptr::read_volatile((base + 8) as *const u32),
            core::ptr::read_volatile((base + 12) as *const u32),
        )
    };
    if ssize > 0 && sbuf != 0 {
        let src = base + 16;
        let dst = sbuf as usize;
        for i in 0..ssize as usize {
            unsafe {
                core::ptr::write_volatile(dst as *mut u8, core::ptr::read_volatile((src + i) as *const u8));
            }
        }
    }
    if esize > 0 && ebuf != 0 {
        let src = base + 16 + 64;
        let dst = ebuf as usize;
        for i in 0..esize as usize {
            unsafe {
                core::ptr::write_volatile(dst as *mut u8, core::ptr::read_volatile((src + i) as *const u8));
            }
        }
    }
}

/// `fxio_ctl_return_pkt`: completion copy packet the IOP fills
/// for devctl/ioctl2 buffer returns.
#[repr(C, align(16))]
struct CtlReturnPkt {
    dest: u32,
    len: i32,
    buf: [u8; CTL_BUF_SIZE],
    padding: [i32; 2],
}

static mut INTR_DATA: CtlReturnPkt = CtlReturnPkt {
    dest: 0,
    len: 0,
    buf: [0; CTL_BUF_SIZE],
    padding: [0; 2],
};
#[repr(C, align(16))]
struct Recv4Buf([u8; 4]);
static mut RECV4: Recv4Buf = Recv4Buf([0; 4]);
#[repr(C, align(16))]
struct Recv8Buf([u8; 8]);
static mut RECV8: Recv8Buf = Recv8Buf([0; 8]);

/// `fxio_ctl_intr`: copy the returned buffer to its destination
/// (uncached accesses, as upstream), from interrupt context.
fn ctl_end_callback(_token: &mut InInterrupt, param: *mut core::ffi::c_void) {
    let pkt_addr = param as usize;
    let dest = unsafe { core::ptr::read_volatile((pkt_addr | 0x2000_0000) as *const u32) };
    let len = unsafe { core::ptr::read_volatile((pkt_addr | 0x2000_0000 + 4) as *const i32) };
    if dest != 0 && len > 0 {
        let src = unsafe { (pkt_addr | 0x2000_0000) as *const u8 }.wrapping_add(8);
        let dst = (dest as usize | 0x2000_0000) as *mut u8;
        for i in 0..len as usize {
            unsafe {
                let b = core::ptr::read_volatile(src.add(i));
                core::ptr::write_volatile(dst.add(i), b);
            }
        }
    }
}

/// FILEXIO client bound to the IOP extended-fileio server.
pub struct FileXio {
    client: Option<Client>,
    blocking: bool,
    completion: Option<Sema>,
    pending: bool,
}

impl FileXio {
    /// Bind to the FILEXIO server (`fileXioInit` equivalent,
    /// bounded retry instead of lib's endless nopdelay loop).
    /// Starts in `FXIO_WAIT` blocking mode, as upstream.
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(FILEXIO_IRX)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        match client {
            Some(c) => {
                let completion = Sema::create(SemaConfig::binary()).ok();
                if let Some(s) = &completion {
                    unsafe {
                        *core::ptr::addr_of_mut!(COMPLETION_SEMA_ID) = s.id();
                    }
                }
                Ok(Self {
                    client: Some(c),
                    blocking: true,
                    completion,
                    pending: false,
                })
            }
            None => Err(SifError(E_RPC_BIND)),
        }
    }

    /// `fileXioExit`: release the client and completion
    /// semaphore (dropped at the end of this call).
    pub fn exit(self) {}

    /// `fileXioSetBlockMode(blocking)`: `blocking` true selects
    /// `FXIO_WAIT` (default), false selects `FXIO_NOWAIT` for
    /// the result-only operations. Buffer-copying operations
    /// always complete synchronously (documented deviation).
    pub fn set_block_mode(&mut self, blocking: bool) {
        self.blocking = blocking;
    }

    /// Whether the client is in blocking (`FXIO_WAIT`) mode.
    pub fn blocking(&self) -> bool {
        self.blocking
    }

    /// `fileXioWaitAsync(mode, ret)` (`FXIO_WAIT`/`FXIO_NOWAIT`
    /// mode argument; returns `FXIO_COMPLETE`/`FXIO_INCOMPLETE`
    /// and stores the result word in `ret` on completion).
    /// In blocking mode upstream returns 0 without touching
    /// `ret`; mirrored here. An unknown mode is `-1` upstream.
    pub fn wait_async(&mut self, mode: i32, ret: &mut i32) -> Result<i32> {
        if self.blocking || self.completion.is_none() {
            return Ok(0);
        }
        let sema = self.completion.as_ref().expect("completion present");
        match mode {
            FXIO_WAIT => {
                sema.wait().map_err(|e| SifError(e.0))?;
                let _ = sema.signal();
                self.pending = false;
                *ret = self.recv4_value();
                Ok(FXIO_COMPLETE)
            }
            FXIO_NOWAIT => match sema.try_wait() {
                Ok(()) => {
                    let _ = sema.signal();
                    self.pending = false;
                    *ret = self.recv4_value();
                    Ok(FXIO_COMPLETE)
                }
                Err(_) => Ok(FXIO_INCOMPLETE),
            },
            _ => Err(SifError(-1)),
        }
    }

    fn recv4_value(&self) -> i32 {
        let recv = unsafe { core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4) };
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 })
    }

    fn result4(&mut self, cmd: i32, send: &[u8]) -> Result<i32> {
        if !self.blocking && self.completion.is_some() {
            // FXIO_NOWAIT: drain any previous completion (the
            // upstream WaitSema-before-issue discipline on the
            // shared packet/result buffers), then issue async.
            if self.pending {
                let mut discard = 0;
                let _ = self.wait_async(FXIO_WAIT, &mut discard);
            }
            if let Some(s) = self.completion.as_ref() {
                let _ = s.try_wait();
            }
            let recv = unsafe {
                core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
            };
            let param = unsafe { core::ptr::addr_of_mut!(COMPLETION_SEMA_ID) as *mut core::ffi::c_void };
            let client = self.client.as_mut().expect("FileXio not initialised");
            client.call_async(cmd, send, recv, Some(completion_end), param)?;
            self.pending = true;
            return Ok(0);
        }
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call(cmd, send, recv)?;
        Ok(self.recv4_value())
    }

    fn result4_with_end(&mut self, cmd: i32, send: &[u8]) -> Result<i32> {
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call_with_end(
            cmd,
            send,
            recv,
            ctl_end_callback,
            unsafe { core::ptr::addr_of_mut!(INTR_DATA) as *mut core::ffi::c_void },
        )?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        Ok(i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 }))
    }

    /// `fileXioDevctl`: device control command with optional
    /// argument/buffer copies (capped at 2048 bytes each).
    pub fn devctl(&mut self, name: &str, cmd: i32, arg: &[u8], buf: &mut [u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct DevctlPkt {
            name: [u8; 2048],
            arg: [u8; 2048],
            cmd: i32,
            arglen: i32,
            buf: u32,
            buflen: i32,
            intr_data: u32,
        }
        static mut PKT: DevctlPkt = DevctlPkt {
            name: [0; 2048],
            arg: [0; 2048],
            cmd: 0,
            arglen: 0,
            buf: 0,
            buflen: 0,
            intr_data: 0,
        };
        let arglen = core::cmp::min(arg.len(), CTL_BUF_SIZE) as i32;
        let buflen = core::cmp::min(buf.len(), CTL_BUF_SIZE) as i32;
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.name = [0; 2048];
            let n = core::cmp::min(name.len(), 2047);
            pkt.name[..n].copy_from_slice(&name.as_bytes()[..n]);
            pkt.arg = [0; 2048];
            pkt.arg[..arglen as usize].copy_from_slice(&arg[..arglen as usize]);
            pkt.cmd = cmd;
            pkt.arglen = arglen;
            pkt.buf = buf.as_mut_ptr() as u32;
            pkt.buflen = buflen;
            pkt.intr_data = core::ptr::addr_of_mut!(INTR_DATA) as u32;
            if buflen > 0 {
                prussia_kernel::sync_dcache(buf.as_ptr(), buf.as_ptr().add(buflen as usize));
            }
            let send = core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                4116,
            );
            prussia_kernel::sync_dcache(send.as_ptr(), send.as_ptr().add(send.len()));
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                4116,
            )
        };
        let result = if buflen > 0 {
            self.result4_with_end(CMD_DEVCTL, send)
        } else {
            self.result4(CMD_DEVCTL, send)
        }?;
        if buflen > 0 {
            prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buflen as usize) });
        }
        Ok(result)
    }

    /// `fileXioIoctl2`: fd control command with optional
    /// argument/buffer copies.
    pub fn ioctl2(&mut self, fd: i32, cmd: i32, arg: &[u8], buf: &mut [u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct Ioctl2Pkt {
            fd: i32,
            arg: [u8; 2048],
            cmd: i32,
            arglen: i32,
            buf: u32,
            buflen: i32,
            intr_data: u32,
        }
        static mut PKT: Ioctl2Pkt = Ioctl2Pkt {
            fd: 0,
            arg: [0; 2048],
            cmd: 0,
            arglen: 0,
            buf: 0,
            buflen: 0,
            intr_data: 0,
        };
        let arglen = core::cmp::min(arg.len(), CTL_BUF_SIZE) as i32;
        let buflen = core::cmp::min(buf.len(), CTL_BUF_SIZE) as i32;
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.arg = [0; 2048];
            pkt.arg[..arglen as usize].copy_from_slice(&arg[..arglen as usize]);
            pkt.fd = fd;
            pkt.cmd = cmd;
            pkt.arglen = arglen;
            pkt.buf = buf.as_mut_ptr() as u32;
            pkt.buflen = buflen;
            pkt.intr_data = core::ptr::addr_of_mut!(INTR_DATA) as u32;
            if buflen > 0 {
                prussia_kernel::sync_dcache(buf.as_ptr(), buf.as_ptr().add(buflen as usize));
            }
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                2064,
            )
        };
        let result = if buflen > 0 {
            self.result4_with_end(CMD_IOCTL2, send)
        } else {
            self.result4(CMD_IOCTL2, send)
        }?;
        if buflen > 0 {
            prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buflen as usize) });
        }
        Ok(result)
    }

    /// `fileXioFormat(dev, blockdev, args)`.
    pub fn format(&mut self, dev: &str, blockdev: Option<&str>, args: &[u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct FormatPkt {
            device: [u8; 128],
            block_device: [u8; 512],
            args: [u8; 512],
            arglen: i32,
        }
        static mut PKT: FormatPkt = FormatPkt {
            device: [0; 128],
            block_device: [0; 512],
            args: [0; 512],
            arglen: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.device = [0; 128];
            let n = core::cmp::min(dev.len(), 127);
            pkt.device[..n].copy_from_slice(&dev.as_bytes()[..n]);
            pkt.block_device = [0; 512];
            if let Some(bd) = blockdev {
                let n = core::cmp::min(bd.len(), 511);
                pkt.block_device[..n].copy_from_slice(&bd.as_bytes()[..n]);
            }
            pkt.args = [0; 512];
            let n = core::cmp::min(args.len(), 512);
            pkt.args[..n].copy_from_slice(&args[..n]);
            pkt.arglen = n as i32;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                1156,
            )
        };
        self.result4(CMD_FORMAT, send)
    }

    /// `fileXioMount(mountpoint, blockdev, flag)`.
    pub fn mount(&mut self, mountpoint: &str, blockdev: &str, flag: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct MountPkt {
            blockdevice: [u8; 512],
            mountpoint: [u8; 512],
            flags: i32,
        }
        static mut PKT: MountPkt = MountPkt {
            blockdevice: [0; 512],
            mountpoint: [0; 512],
            flags: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.blockdevice = [0; 512];
            pkt.mountpoint = [0; 512];
            let n = core::cmp::min(blockdev.len(), 511);
            pkt.blockdevice[..n].copy_from_slice(&blockdev.as_bytes()[..n]);
            let n = core::cmp::min(mountpoint.len(), 511);
            pkt.mountpoint[..n].copy_from_slice(&mountpoint.as_bytes()[..n]);
            pkt.flags = flag;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                1028,
            )
        };
        self.result4(CMD_MOUNT, send)
    }

    /// `fileXioUmount(mountpoint)`.
    pub fn umount(&mut self, mountpoint: &str) -> Result<i32> {
        #[repr(C, align(16))]
        struct UnmountPkt {
            mountpoint: [u8; 512],
        }
        static mut PKT: UnmountPkt = UnmountPkt { mountpoint: [0; 512] };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.mountpoint = [0; 512];
            let n = core::cmp::min(mountpoint.len(), 511);
            pkt.mountpoint[..n].copy_from_slice(&mountpoint.as_bytes()[..n]);
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                512,
            )
        };
        self.result4(CMD_UMOUNT, send)
    }

    fn pathssel(&mut self, cmd: i32, name: &str) -> Result<i32> {
        #[repr(C, align(16))]
        struct PathselPkt {
            pathname: [u8; 512],
        }
        static mut PKT: PathselPkt = PathselPkt { pathname: [0; 512] };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(name.len(), 511);
            pkt.pathname[..n].copy_from_slice(&name.as_bytes()[..n]);
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                512,
            )
        };
        self.result4(cmd, send)
    }

    /// `fileXioDopen(name)`: open a directory; returns the fd.
    pub fn dopen(&mut self, name: &str) -> Result<i32> {
        self.pathssel(CMD_DOPEN, name)
    }

    /// `fileXioDclose(fd)`.
    pub fn dclose(&mut self, fd: i32) -> Result<i32> {
        self.fd_op(CMD_DCLOSE, fd)
    }

    /// `fileXioDread(fd, dirent)`: >0 entry valid, <=0 end/error.
    pub fn dread(&mut self, fd: i32, dirent: &mut IoxDirent) -> Result<i32> {
        #[repr(C, align(16))]
        struct DreadPkt {
            fd: i32,
            dirent: u32,
        }
        static mut PKT: DreadPkt = DreadPkt { fd: 0, dirent: 0 };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.dirent = dirent as *mut IoxDirent as u32;
            prussia_kernel::sync_dcache(
                dirent as *const IoxDirent as *const u8,
                (dirent as *const IoxDirent as *const u8).add(core::mem::size_of::<IoxDirent>()),
            );
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                8,
            )
        };
        let result = self.result4(CMD_DREAD, send)?;
        prussia_kernel::invalid_dcache(
            dirent as *const IoxDirent as *const u8,
            unsafe { (dirent as *const IoxDirent as *const u8).add(core::mem::size_of::<IoxDirent>()) },
        );
        Ok(result)
    }

    /// `fileXioOpen(path, flags, mode)`: returns the fd.
    pub fn open(&mut self, path: &str, flags: i32, mode: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct OpenPkt {
            pathname: [u8; 512],
            flags: i32,
            mode: i32,
        }
        static mut PKT: OpenPkt = OpenPkt {
            pathname: [0; 512],
            flags: 0,
            mode: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(path.len(), 511);
            pkt.pathname[..n].copy_from_slice(&path.as_bytes()[..n]);
            pkt.flags = flags;
            pkt.mode = mode;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                520,
            )
        };
        self.result4(CMD_OPEN, send)
    }

    fn fd_op(&mut self, cmd: i32, fd: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct ClosePkt {
            fd: i32,
        }
        static mut PKT: ClosePkt = ClosePkt { fd: 0 };
        unsafe {
            (*core::ptr::addr_of_mut!(PKT)).fd = fd;
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                4,
            )
        };
        self.result4(cmd, send)
    }

    /// `fileXioClose(fd)`.
    pub fn close(&mut self, fd: i32) -> Result<i32> {
        self.fd_op(CMD_CLOSE, fd)
    }

    /// `fileXioRemove(path)`.
    pub fn remove(&mut self, path: &str) -> Result<i32> {
        self.pathssel(CMD_REMOVE, path)
    }

    /// `fileXioRename(source, dest)`: 512-byte source/dest packet.
    pub fn rename(&mut self, source: &str, dest: &str) -> Result<i32> {
        #[repr(C, align(16))]
        struct RenamePkt {
            source: [u8; 512],
            dest: [u8; 512],
        }
        static mut PKT: RenamePkt = RenamePkt {
            source: [0; 512],
            dest: [0; 512],
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.source = [0; 512];
            let n = core::cmp::min(source.len(), 511);
            pkt.source[..n].copy_from_slice(&source.as_bytes()[..n]);
            pkt.dest = [0; 512];
            let n = core::cmp::min(dest.len(), 511);
            pkt.dest[..n].copy_from_slice(&dest.as_bytes()[..n]);
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                1024,
            )
        };
        self.result4(CMD_RENAME, send)
    }

    /// `fileXioLseek64(fd, offset, whence)`: 64-bit seek; returns
    /// the new position (`whence` 0=SET, 1=CUR, 2=END).
    pub fn lseek64(&mut self, fd: i32, offset: i64, whence: i32) -> Result<i64> {
        #[repr(C, align(16))]
        struct Lseek64Pkt {
            fd: i32,
            offset_lo: u32,
            offset_hi: u32,
            whence: i32,
        }
        static mut PKT: Lseek64Pkt = Lseek64Pkt {
            fd: 0,
            offset_lo: 0,
            offset_hi: 0,
            whence: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.offset_lo = (offset & 0xFFFF_FFFF) as u32;
            pkt.offset_hi = ((offset >> 32) & 0xFFFF_FFFF) as u32;
            pkt.whence = whence;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 16)
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV8) as *mut u8, 8)
        };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call(CMD_LSEEK64, send, recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(8) });
        Ok(i64::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV8)).0 }))
    }

    /// `fileXioMkdir(path, mode)`.
    pub fn mkdir(&mut self, path: &str, mode: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct MkdirPkt {
            pathname: [u8; 512],
            mode: i32,
        }
        static mut PKT: MkdirPkt = MkdirPkt {
            pathname: [0; 512],
            mode: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(path.len(), 511);
            pkt.pathname[..n].copy_from_slice(&path.as_bytes()[..n]);
            pkt.mode = mode;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(
                core::ptr::addr_of!(PKT) as *const u8,
                516,
            )
        };
        self.result4(CMD_MKDIR, send)
    }

    /// `fileXioGetdir(pathname, entries)`: directory listing
    /// DMA'd into `entries` by the IOP (buffer must be static
    /// BSS, never EE stack; cache synced/invalidated here).
    pub fn getdir(&mut self, pathname: &str, entries: &mut [FxDirEntry]) -> Result<i32> {
        #[repr(C, align(16))]
        struct GetdirPkt {
            pathname: [u8; 512],
            dir_entry: u32,
            req_entries: u32,
        }
        static mut PKT: GetdirPkt = GetdirPkt {
            pathname: [0; 512],
            dir_entry: 0,
            req_entries: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(pathname.len(), 511);
            pkt.pathname[..n].copy_from_slice(&pathname.as_bytes()[..n]);
            pkt.dir_entry = entries.as_mut_ptr() as u32;
            pkt.req_entries = entries.len() as u32;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 520)
        };
        let result = self.result4(CMD_GETDIR, send)?;
        if !entries.is_empty() {
            prussia_kernel::invalid_dcache(
                entries.as_ptr() as *const u8,
                unsafe { (entries.as_ptr() as *const u8).add(entries.len() * core::mem::size_of::<FxDirEntry>()) },
            );
        }
        Ok(result)
    }

    /// `fileXioCopyfile(source, dest, mode)`.
    pub fn copy_file(&mut self, source: &str, dest: &str, mode: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct CopyfilePkt {
            source: [u8; 512],
            dest: [u8; 512],
            mode: i32,
        }
        static mut PKT: CopyfilePkt = CopyfilePkt {
            source: [0; 512],
            dest: [0; 512],
            mode: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.source = [0; 512];
            let n = core::cmp::min(source.len(), 511);
            pkt.source[..n].copy_from_slice(&source.as_bytes()[..n]);
            pkt.dest = [0; 512];
            let n = core::cmp::min(dest.len(), 511);
            pkt.dest[..n].copy_from_slice(&dest.as_bytes()[..n]);
            pkt.mode = mode;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 1028)
        };
        self.result4(CMD_COPYFILE, send)
    }

    /// `fileXioRmdir(path)`.
    pub fn rmdir(&mut self, path: &str) -> Result<i32> {
        self.pathssel(CMD_RMDIR, path)
    }

    /// `fileXioChdir(path)`.
    pub fn chdir(&mut self, path: &str) -> Result<i32> {
        self.pathssel(CMD_CHDIR, path)
    }

    /// `fileXioSymlink(source, dest)` (rename-shaped packet).
    pub fn symlink(&mut self, source: &str, dest: &str) -> Result<i32> {
        self.two_path(CMD_SYMLINK, source, dest)
    }

    fn two_path(&mut self, cmd: i32, source: &str, dest: &str) -> Result<i32> {
        #[repr(C, align(16))]
        struct TwoPathPkt {
            source: [u8; 512],
            dest: [u8; 512],
        }
        static mut PKT: TwoPathPkt = TwoPathPkt {
            source: [0; 512],
            dest: [0; 512],
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.source = [0; 512];
            let n = core::cmp::min(source.len(), 511);
            pkt.source[..n].copy_from_slice(&source.as_bytes()[..n]);
            pkt.dest = [0; 512];
            let n = core::cmp::min(dest.len(), 511);
            pkt.dest[..n].copy_from_slice(&dest.as_bytes()[..n]);
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 1024)
        };
        self.result4(cmd, send)
    }

    /// `fileXioReadlink(source, buf)`: returns bytes written.
    /// `buf` must be static BSS (IOP DMA destination).
    pub fn readlink(&mut self, source: &str, buf: &mut [u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct ReadlinkPkt {
            source: [u8; 512],
            buffer: u32,
            buflen: u32,
        }
        static mut PKT: ReadlinkPkt = ReadlinkPkt {
            source: [0; 512],
            buffer: 0,
            buflen: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.source = [0; 512];
            let n = core::cmp::min(source.len(), 511);
            pkt.source[..n].copy_from_slice(&source.as_bytes()[..n]);
            pkt.buffer = buf.as_mut_ptr() as u32;
            pkt.buflen = buf.len() as u32;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 520)
        };
        let result = self.result4(CMD_READLINK, send)?;
        if !buf.is_empty() {
            prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
        }
        Ok(result)
    }

    /// `fileXioSync(device, flags)`.
    pub fn sync(&mut self, device: &str, flags: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct SyncPkt {
            device: [u8; 512],
            flags: i32,
        }
        static mut PKT: SyncPkt = SyncPkt {
            device: [0; 512],
            flags: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.device = [0; 512];
            let n = core::cmp::min(device.len(), 511);
            pkt.device[..n].copy_from_slice(&device.as_bytes()[..n]);
            pkt.flags = flags;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 516)
        };
        self.result4(CMD_SYNC, send)
    }

    /// `fileXioGetStat(path, stat)`: stat DMA'd by the IOP
    /// (statically allocated `stat`, never EE stack).
    pub fn getstat(&mut self, path: &str, stat: &mut IoxStat) -> Result<i32> {
        #[repr(C, align(16))]
        struct GetstatPkt {
            pathname: [u8; 512],
            stat: u32,
        }
        static mut PKT: GetstatPkt = GetstatPkt {
            pathname: [0; 512],
            stat: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(path.len(), 511);
            pkt.pathname[..n].copy_from_slice(&path.as_bytes()[..n]);
            pkt.stat = stat as *mut IoxStat as u32;
            prussia_kernel::sync_dcache(
                stat as *const IoxStat as *const u8,
                (stat as *const IoxStat as *const u8).add(core::mem::size_of::<IoxStat>()),
            );
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 516)
        };
        let result = self.result4(CMD_GETSTAT, send)?;
        prussia_kernel::invalid_dcache(
            stat as *const IoxStat as *const u8,
            unsafe { (stat as *const IoxStat as *const u8).add(core::mem::size_of::<IoxStat>()) },
        );
        Ok(result)
    }

    /// `fileXioChStat(path, stat, mask)`.
    pub fn chstat(&mut self, path: &str, stat: &IoxStat, mask: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct ChstatPkt {
            pathname: [u8; 512],
            stat: u32,
            mask: i32,
        }
        static mut PKT: ChstatPkt = ChstatPkt {
            pathname: [0; 512],
            stat: 0,
            mask: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.pathname = [0; 512];
            let n = core::cmp::min(path.len(), 511);
            pkt.pathname[..n].copy_from_slice(&path.as_bytes()[..n]);
            pkt.stat = stat as *const IoxStat as u32;
            pkt.mask = mask;
            prussia_kernel::sync_dcache(
                stat as *const IoxStat as *const u8,
                (stat as *const IoxStat as *const u8).add(core::mem::size_of::<IoxStat>()),
            );
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 520)
        };
        self.result4(CMD_CHSTAT, send)
    }

    /// `fileXioGetDeviceList(entries)`: returns the entry count
    /// written (buffer must be static BSS).
    pub fn get_device_list(&mut self, entries: &mut [FxDevice]) -> Result<i32> {
        #[repr(C, align(16))]
        struct DevlistPkt {
            device_entry: u32,
            req_entries: u32,
        }
        static mut PKT: DevlistPkt = DevlistPkt {
            device_entry: 0,
            req_entries: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.device_entry = entries.as_mut_ptr() as u32;
            pkt.req_entries = entries.len() as u32;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 8)
        };
        let result = self.result4(CMD_GETDEVICELIST, send)?;
        if !entries.is_empty() {
            prussia_kernel::invalid_dcache(
                entries.as_ptr() as *const u8,
                unsafe { (entries.as_ptr() as *const u8).add(entries.len() * core::mem::size_of::<FxDevice>()) },
            );
        }
        Ok(result)
    }

    /// `fileXioSetRWBufferSize(size)`: resize the IOP-side
    /// read/write bounce buffer.
    pub fn set_rw_buffer_size(&mut self, size: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct RwbuffPkt {
            size: i32,
        }
        static mut PKT: RwbuffPkt = RwbuffPkt { size: 0 };
        unsafe {
            (*core::ptr::addr_of_mut!(PKT)).size = size;
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 4)
        };
        self.result4(CMD_SETRWBUFFSIZE, send)
    }

    /// `fileXioStop`: cancels in-flight server work.
    pub fn stop(&mut self) -> Result<()> {
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call(CMD_STOP, &[], recv)?;
        Ok(())
    }

    /// `fileXioLseek(fd, offset, whence)`: 32-bit seek.
    pub fn lseek(&mut self, fd: i32, offset: i32, whence: i32) -> Result<i32> {
        #[repr(C, align(16))]
        struct LseekPkt {
            fd: i32,
            offset: u32,
            whence: i32,
        }
        static mut PKT: LseekPkt = LseekPkt {
            fd: 0,
            offset: 0,
            whence: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.offset = offset as u32;
            pkt.whence = whence;
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 12)
        };
        self.result4(CMD_LSEEK, send)
    }

    /// `fileXioIoctl(fd, cmd, arg)`: argument capped at the
    /// 1024-byte packet (`IOCTL_BUF_SIZE`), zero-padded.
    pub fn ioctl(&mut self, fd: i32, cmd: i32, arg: &[u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct IoctlPkt {
            fd: i32,
            arg: [u8; 1024],
            cmd: i32,
        }
        static mut PKT: IoctlPkt = IoctlPkt {
            fd: 0,
            arg: [0; 1024],
            cmd: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.arg = [0; 1024];
            let n = core::cmp::min(arg.len(), 1024);
            pkt.arg[..n].copy_from_slice(&arg[..n]);
            pkt.cmd = cmd;
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 1032)
        };
        self.result4(CMD_IOCTL, send)
    }

    /// `fileXioRead(fd, buf)`: bulk read; the IOP DMAs file data
    /// into `buf` plus edge bytes through `rests_pkt` (consumed
    /// by the end callback). `buf` must be static BSS, never EE
    /// stack. Returns bytes read. Always synchronous (see the
    /// module deviation note on NOWAIT buffer operations).
    pub fn read(&mut self, fd: i32, buf: &mut [u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct ReadPkt {
            fd: i32,
            buffer: u32,
            size: i32,
            intr_data: u32,
        }
        static mut PKT: ReadPkt = ReadPkt {
            fd: 0,
            buffer: 0,
            size: 0,
            intr_data: 0,
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.buffer = buf.as_mut_ptr() as u32;
            pkt.size = buf.len() as i32;
            pkt.intr_data = core::ptr::addr_of_mut!(RESTS) as u32;
            (*core::ptr::addr_of_mut!(RESTS)).ssize = 0;
            (*core::ptr::addr_of_mut!(RESTS)).esize = 0;
            if !buf.is_empty() {
                prussia_kernel::sync_dcache(buf.as_ptr(), buf.as_ptr().add(buf.len()));
            }
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 16)
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let param = unsafe { core::ptr::addr_of_mut!(RESTS) as *mut core::ffi::c_void };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call_with_end(CMD_READ, send, recv, read_end_callback, param)?;
        if !buf.is_empty() {
            prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(buf.len()) });
        }
        Ok(self.recv4_value())
    }

    /// `fileXioWrite(fd, buf)`: bulk write; the leading
    /// unaligned head bytes ride in the packet (`miss` bytes,
    /// upstream 64-byte staging). Returns bytes written.
    /// Always synchronous (see module deviation note).
    pub fn write(&mut self, fd: i32, buf: &[u8]) -> Result<i32> {
        #[repr(C, align(16))]
        struct WritePkt {
            fd: i32,
            buffer: u32,
            size: i32,
            unaligned_len: u32,
            unaligned_data: [u8; 64],
        }
        static mut PKT: WritePkt = WritePkt {
            fd: 0,
            buffer: 0,
            size: 0,
            unaligned_len: 0,
            unaligned_data: [0; 64],
        };
        let addr = buf.as_ptr() as usize;
        let miss = if addr & 0x3f != 0 {
            core::cmp::min(64 - (addr & 0x3f), buf.len())
        } else {
            0
        };
        unsafe {
            let pkt = &mut *core::ptr::addr_of_mut!(PKT);
            pkt.fd = fd;
            pkt.buffer = buf.as_ptr() as u32;
            pkt.size = buf.len() as i32;
            pkt.unaligned_len = miss as u32;
            pkt.unaligned_data = [0; 64];
            pkt.unaligned_data[..miss].copy_from_slice(&buf[..miss]);
            if !buf.is_empty() {
                prussia_kernel::sync_dcache(buf.as_ptr(), buf.as_ptr().add(buf.len()));
            }
            prussia_kernel::flush_cache(0);
        }
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(PKT) as *const u8, 80)
        };
        self.result4(CMD_WRITE, send)
    }
}
