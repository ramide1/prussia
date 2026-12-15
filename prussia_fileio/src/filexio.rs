//! Extended file I/O client (ps2sdk `fileXio` subset, AFL 2.0):
//! the operations the HDD library (`libhdd`) builds on —
//! devctl/ioctl2 with argument/buffer copies through the
//! control return packet, format, mount/umount, directory
//! open/read/close, open/close/remove/mkdir — over the FILEXIO
//! IOP server (`FILEXIO_IRX`), synchronously (upstream's
//! `FXIO_WAIT` blocking mode). Bulk read/write file data
//! transfer (the `rests_pkt` edge-copy protocol) is not
//! included; the HDD library does not need it.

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
const CMD_OPEN: i32 = 0x09;
const CMD_CLOSE: i32 = 0x0A;
const CMD_FORMAT: i32 = 0x12;
const CMD_DEVCTL: i32 = 0x18;
const CMD_IOCTL2: i32 = 0x1B;
const CMD_MKDIR: i32 = 0x1D;
const CMD_REMOVE: i32 = 0x1E;
const CMD_RENAME: i32 = 0x15;
const CMD_LSEEK64: i32 = 0x1C;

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
}

impl FileXio {
    /// Bind to the FILEXIO server (`fileXioInit` equivalent,
    /// bounded retry instead of lib's endless nopdelay loop).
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
            Some(c) => Ok(Self { client: Some(c) }),
            None => Err(SifError(E_RPC_BIND)),
        }
    }

    fn result4(&mut self, cmd: i32, send: &[u8]) -> Result<i32> {
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.client.as_mut().expect("FileXio not initialised");
        client.call(cmd, send, recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        Ok(i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 }))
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
}
