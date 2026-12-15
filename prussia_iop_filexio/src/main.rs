//! `IOX/File_Manager_Rpc` IOP module (ps2sdk `iop/fs/filexio`
//! port, v1.2): the fileXio RPC server (SID `0x0B0B0B00`) behind
//! the EE `fileXio*` client, forwarding every operation to the
//! IOP `iomanX` kernel API with the upstream RW-buffer head/tail
//! read/write splitting (`rests_pkt`, 64-byte alignment). Wire
//! packets mirror `fileXio.h` verbatim.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o filexio.irx
//! target/iop/release/prussia_iop_filexio`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CpuResumeIntr, CpuSuspendIntr, CreateThread, FreeSysMemory, GetThreadId,
    SleepThread, StartThread,
};
#[cfg(feature = "verbose")]
use prussia_iop_kernel::imports::Kprintf;

/// Upstream `M_DEBUG` tracing (only under the `verbose` flavor).
#[cfg(feature = "verbose")]
macro_rules! mdebug {
    ($fmt:literal) => {
        unsafe {
            Kprintf($fmt.as_ptr());
        }
    };
}
#[cfg(not(feature = "verbose"))]
macro_rules! mdebug {
    ($fmt:literal) => {};
}
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    iomanX_GetDeviceList, iomanX_chdir, iomanX_chstat, iomanX_close,
    iomanX_dclose, iomanX_devctl, iomanX_dopen, iomanX_dread, iomanX_format, iomanX_getstat,
    iomanX_ioctl, iomanX_ioctl2, iomanX_lseek, iomanX_lseek64, iomanX_mkdir, iomanX_mount, iomanX_open,
    iomanX_read, iomanX_readlink, iomanX_remove, iomanX_rename, iomanX_rmdir, iomanX_symlink,
    iomanX_sync, iomanX_umount, iomanX_write, sceSifDmaStat, sceSifGetOtherData, sceSifInitRpc,
    sceSifRegisterRpc, sceSifRpcLoop, sceSifSetDma, sceSifSetRpcQueue, SifDmaTransfer, SifRpcDataQueue,
    SifRpcFunc, SifRpcReceiveData, SifRpcServerData, IoxDirent, IoxStat,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("IOX/File_Manager_Rpc", 1, 2);

/// fileXio RPC service id.
const FILEXIO_IRX: i32 = 0x0B0B_0B00;
/// Default RW buffer size.
const FILEXIO_DEFAULT_RW_BUFFER_SIZE: usize = 16 * 1024;
/// Packet buffer sizes.
const CTL_BUF_SIZE: usize = 2048;
/// IOCTL packet arg size.
const IOCTL_BUF_SIZE: usize = 1024;
/// Max devices in a devlist reply.
const FILEXIO_MAX_DEVICES: usize = 32;

/// `rests_pkt` (fileXio.h), 144 bytes: alignment staging for reads.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RestsPkt {
    /// Head size.
    pub ssize: i32,
    /// Tail size.
    pub esize: i32,
    /// Head EE destination.
    pub sbuf: *mut c_void,
    /// Tail EE destination.
    pub ebuf: *mut c_void,
    /// Head bytes.
    pub sbuffer: [u8; 64],
    /// Tail bytes.
    pub ebuffer: [u8; 64],
}

const _: () = assert!(core::mem::size_of::<RestsPkt>() == 144);

/// `fileXioDirEntry` (fileXio.h), aligned 64.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FxDirEntry {
    /// File size.
    pub file_size: u32,
    /// Properties (FILEXIO_DIRFLAGS_*).
    pub file_properties: u8,
    /// Filename.
    pub filename: [u8; 129],
}

/// `fileXioDevice` (fileXio.h), aligned 64.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FxDevice {
    /// Name.
    pub name: [u8; 16],
    /// Type bits.
    pub typ: u32,
    /// Version word.
    pub version: u32,
    /// Description.
    pub desc: [u8; 128],
}

/// `fxio_ctl_return_pkt` (fileXio.h), 2064 bytes.
#[repr(C)]
pub struct FxCtlReturn {
    /// EE destination of the payload copy.
    pub dest: *mut c_void,
    /// Payload length report.
    pub len: i32,
    /// Payload buffer.
    pub buf: [u8; CTL_BUF_SIZE],
    /// Padding.
    pub padding: [i32; 2],
}

const _: () = assert!(core::mem::size_of::<FxCtlReturn>() == 2064);

struct Inner {
    rwbuf: *mut u8,
    rwbuf_size: u32,
    rests: RestsPkt,
    local_devices: [FxDevice; FILEXIO_MAX_DEVICES],
    local_dir_entry: FxDirEntry,
    local_stat: IoxStat,
    local_dir: IoxDirent,
}

static mut DATA: Inner = Inner {
    rwbuf: core::ptr::null_mut(),
    rwbuf_size: FILEXIO_DEFAULT_RW_BUFFER_SIZE as u32,
    rests: RestsPkt {
        ssize: 0,
        esize: 0,
        sbuf: core::ptr::null_mut(),
        ebuf: core::ptr::null_mut(),
        sbuffer: [0; 64],
        ebuffer: [0; 64],
    },
    local_devices: [FxDevice {
        name: [0; 16],
        typ: 0,
        version: 0,
        desc: [0; 128],
    }; FILEXIO_MAX_DEVICES],
    local_dir_entry: FxDirEntry {
        file_size: 0,
        file_properties: 0,
        filename: [0; 129],
    },
    local_stat: IoxStat {
        mode: 0,
        attr: 0,
        size: 0,
        ctime: [0; 8],
        atime: [0; 8],
        mtime: [0; 8],
        hisize: 0,
        private: [0; 6],
    },
    local_dir: IoxDirent {
        stat: IoxStat {
            mode: 0,
            attr: 0,
            size: 0,
            ctime: [0; 8],
            atime: [0; 8],
            mtime: [0; 8],
            hisize: 0,
            private: [0; 6],
        },
        name: [0; 256],
        privdata: core::ptr::null_mut(),
    },
};

/// Request buffer (`fileXio_rpc_buffer`, 0x4C00 bytes).
#[repr(C, align(16))]
struct RpcBuf([u8; 0x4C00]);
static mut RPC_BUF: RpcBuf = RpcBuf([0; 0x4C00]);
/// Server queue.
static mut QD: SifRpcDataQueue = SifRpcDataQueue::new();
/// Server slot.
static mut SD0: SifRpcServerData = SifRpcServerData::new();

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}
#[inline(never)]
fn rpc_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUF)) as *mut c_void
}
#[inline(never)]
fn qd_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(QD))
}
#[inline(never)]
fn sd0_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD0))
}
#[inline(never)]
fn rwbuf_ptr() -> *mut *mut u8 {
    unsafe { core::ptr::addr_of_mut!((*inner()).rwbuf) }
}
#[inline(always)]
fn nz32(v: i32) -> i32 {
    if v == 0 {
        1
    } else {
        v
    }
}

/// Interrupt-suspended SIF DMA queue (upstream pattern).
#[inline(never)]
fn dma_queue(src: *mut u8, dest: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dmat = SifDmaTransfer {
            src,
            dest: dest as *mut u8,
            size,
            attr: 0,
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let trid = sceSifSetDma(&mut dmat, 1);
        CpuResumeIntr(state);
        trid
    }
}

/// Copy a bounded C string (upstream `strncpy(..., N)`).
#[inline(never)]
fn strncpy_bounded(dst: *mut u8, src: *const u8, n: usize) {
    unsafe {
        let mut i = 0;
        while i < n {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
    }
}

/// `DirEntryCopy` (upstream tail): native dirent -> EE dir entry.
#[inline(never)]
fn dir_entry_copy(out: *mut FxDirEntry, internal: *const IoxDirent) {
    unsafe {
        (*out).file_size = (*internal).stat.size;
        (*out).file_properties = (*internal).stat.attr as u8;
        strncpy_bounded(
            (*out).filename.as_mut_ptr(),
            (*internal).name.as_ptr(),
            127,
        );
        (*out).filename[127] = 0;
        (*out).filename[128] = 0;
    }
}

// --- internal RPC engines (upstream *_RPC helpers) ---

#[inline(never)]
fn get_device_list_rpc(ee_devices: *mut FxDevice, eecount: i32) -> i32 {
    unsafe {
        let d = inner();
        let devices = iomanX_GetDeviceList();
        let mut count: i32 = 0;
        while count < eecount {
            let dev_ptr = *devices.add(count as usize);
            if dev_ptr.is_null() {
                break;
            }
            // iomanX device layout == IopDevice (name/type/version/desc/ops)
            let dev = dev_ptr as *const u8;
            let name_ptr = *(dev as *const *const u8);
            let typ = *(dev.add(4) as *const u32);
            let version = *(dev.add(8) as *const u32);
            let desc_ptr = *(dev.add(12) as *const *const u8);
            let dst = (*d).local_devices.as_mut_ptr().add(count as usize);
            strncpy_bounded((*dst).name.as_mut_ptr(), name_ptr, 15);
            (*dst).name[15] = 0;
            (*dst).typ = typ;
            (*dst).version = version;
            strncpy_bounded((*dst).desc.as_mut_ptr(), desc_ptr, 127);
            (*dst).desc[127] = 0;
            count += 1;
            if count as usize >= FILEXIO_MAX_DEVICES {
                break;
            }
        }
        if count > 0 {
            dma_queue(
                (*d).local_devices.as_mut_ptr() as *mut u8,
                ee_devices as *mut c_void,
                (core::mem::size_of::<FxDevice>() as i32) * count,
            );
        }
        count
    }
}

#[inline(never)]
fn copy_file_rpc(src: *const u8, dest: *const u8, mode: i32) -> i32 {
    unsafe {
        let d = inner();
        let infd = iomanX_open(src, 1, 0o666);
        if infd < 0 {
            return infd;
        }
        // FIO_O_RDWR|FIO_O_CREAT|FIO_O_TRUNC = 3|0x200|0x400
        let outfd = iomanX_open(dest, 3 | 0x0200 | 0x0400, 0o666);
        if outfd < 0 {
            iomanX_close(infd);
            return outfd;
        }
        let size = iomanX_lseek(infd, 0, 2);
        let _ = iomanX_lseek(infd, 0, 0);
        if size == 0 {
            iomanX_close(infd);
            iomanX_close(outfd);
            return 0;
        }
        let rwsize = (*d).rwbuf_size as i32;
        let remain = size % nz32(rwsize);
        let rwbuf = *rwbuf_ptr();
        let mut i = 0;
        while (i as u32) < (size / nz32(rwsize)) as u32 {
            iomanX_read(infd, rwbuf as *mut c_void, rwsize);
            iomanX_write(outfd, rwbuf as *const c_void, rwsize);
            i += 1;
        }
        iomanX_read(infd, rwbuf as *mut c_void, remain);
        iomanX_write(outfd, rwbuf as *const c_void, remain);
        iomanX_close(infd);
        iomanX_close(outfd);
        let mut stat = IoxStat::default();
        stat.mode = mode as u32;
        iomanX_chstat(dest, &stat, 1);
        size
    }
}

#[inline(never)]
fn read_rpc(infd: i32, read_buf: *mut u8, read_size: i32, intr_data: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let mut total: i32 = 0;
        let rb = read_buf as u32;
        let rests = core::ptr::addr_of_mut!((*d).rests);
        let (mut srest, mut erest, mut asize, mut abuffer, aebuffer): (i32, i32, i32, u32, u32);
        if read_size < 64 {
            srest = read_size;
            erest = 0;
            asize = 0;
            abuffer = 0;
            aebuffer = 0;
        } else {
            if rb & 0x3F == 0 {
                srest = 0;
            } else {
                srest = (rb & !0x3F).wrapping_sub(rb) as i32 + 64;
            }
            abuffer = rb + srest as u32;
            aebuffer = (rb + read_size as u32) & !0x3Fu32;
            asize = aebuffer.wrapping_sub(abuffer) as i32;
            erest = (rb + read_size as u32).wrapping_sub(aebuffer) as i32;
        }
        let mut exit_now = false;
        if srest > 0 {
            let rlen = iomanX_read(infd, (*rests).sbuffer.as_mut_ptr() as *mut c_void, srest);
            if srest != rlen {
                if rlen > 0 {
                    total += rlen;
                    srest = rlen;
                } else {
                    srest = 0;
                }
                exit_now = true;
            } else {
                total += srest;
            }
        }
        if !exit_now {
            let mut status: i32 = 0;
            while asize > 0 {
                let mut readlen = (*d).rwbuf_size as i32;
                if readlen > asize {
                    readlen = asize;
                }
                while sceSifDmaStat(status) >= 0 {}
                let rwbuf = *rwbuf_ptr();
                let rlen = iomanX_read(infd, rwbuf as *mut c_void, readlen);
                if readlen != rlen {
                    if rlen <= 0 {
                        break;
                    }
                    dma_queue(rwbuf, abuffer as *mut c_void, rlen);
                    total += rlen;
                    break;
                } else {
                    total += rlen;
                    asize -= rlen;
                    let trid = dma_queue(rwbuf, abuffer as *mut c_void, rlen);
                    status = trid;
                    abuffer += rlen as u32;
                }
            }
            if erest > 0 {
                let rlen = iomanX_read(
                    infd,
                    (*rests).ebuffer.as_mut_ptr() as *mut c_void,
                    erest,
                );
                if rlen > 0 {
                    total += rlen;
                }
            }
        }
        (*rests).ssize = srest;
        (*rests).esize = if exit_now { erest } else { erest };
        (*rests).sbuf = read_buf as *mut c_void;
        (*rests).ebuf = aebuffer as *mut c_void;
        dma_queue(
            rests as *mut u8,
            intr_data,
            core::mem::size_of::<RestsPkt>() as i32,
        );
        total
    }
}

#[inline(never)]
fn write_rpc(outfd: i32, write_buf: *const u8, write_size: i32, mis: i32, misbuf: *const u8) -> i32 {
    unsafe {
        let d = inner();
        let mut total: i32 = 0;
        if mis > 0 {
            let wlen = iomanX_write(outfd, misbuf as *const c_void, mis);
            if wlen != mis {
                if wlen > 0 {
                    total += wlen;
                }
                return total;
            }
            total += wlen;
        }
        let mut left = write_size - mis;
        let mut pos = write_buf.add(mis as usize);
        while left != 0 {
            let mut writelen = (*d).rwbuf_size as i32;
            if writelen > left {
                writelen = left;
            }
            let rwbuf = *rwbuf_ptr();
            let mut rd: SifRpcReceiveData = core::mem::zeroed();
            sceSifGetOtherData(&mut rd, pos as *mut c_void, rwbuf as *mut c_void, writelen, 0);
            let wlen = iomanX_write(outfd, rwbuf as *const c_void, writelen);
            if wlen != writelen {
                if wlen > 0 {
                    total += wlen;
                }
                return total;
            }
            left -= writelen;
            pos = pos.add(writelen as usize);
            total += writelen;
        }
        total
    }
}

#[inline(never)]
fn get_dir_rpc(pathname: *const u8, ee_entries: *mut FxDirEntry, req_entries: u32) -> i32 {
    unsafe {
        let d = inner();
        let mut matched: i32 = 0;
        let fd = iomanX_dopen(pathname);
        if fd <= 0 {
            return fd;
        }
        let mut dma_id: i32 = 0;
        loop {
            // zeroed scratch dirent (upstream memsets dirbuf)
            let dir_local = core::ptr::addr_of_mut!((*d).local_dir);
            core::ptr::write_bytes(dir_local, 0, 1);
            // full zero via field reset (IoxStat Default + name)
            (*dir_local).stat = IoxStat::default();
            core::ptr::write_bytes((*dir_local).name.as_mut_ptr(), 0, 256);
            (*dir_local).privdata = core::ptr::null_mut();
            let res = iomanX_dread(fd, dir_local);
            if res <= 0 {
                break;
            }
            if matched as u32 == req_entries {
                iomanX_close(fd);
                return matched;
            }
            while sceSifDmaStat(dma_id) >= 0 {}
            let entry_out = core::ptr::addr_of_mut!((*d).local_dir_entry);
            dir_entry_copy(entry_out, dir_local);
            dma_id = dma_queue(
                entry_out as *mut u8,
                ee_entries.add(matched as usize) as *mut c_void,
                core::mem::size_of::<FxDirEntry>() as i32,
            );
            matched += 1;
        }
        iomanX_close(fd);
        matched
    }
}

#[inline(never)]
fn chstat_rpc(filename: *const u8, eeptr: *mut c_void, mask: i32) -> i32 {
    unsafe {
        let d = inner();
        let local = core::ptr::addr_of_mut!((*d).local_stat);
        let mut rd: SifRpcReceiveData = core::mem::zeroed();
        sceSifGetOtherData(&mut rd, eeptr, local as *mut c_void, 64, 0);
        iomanX_chstat(filename, local, mask as u32)
    }
}

#[inline(never)]
fn getstat_rpc(filename: *const u8, eeptr: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let local = core::ptr::addr_of_mut!((*d).local_stat);
        let res = iomanX_getstat(filename, local);
        if res >= 0 {
            dma_queue(
                local as *mut u8,
                eeptr,
                core::mem::size_of::<IoxStat>() as i32,
            );
        }
        res
    }
}

#[inline(never)]
fn dread_rpc(fd: i32, eeptr: *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let local = core::ptr::addr_of_mut!((*d).local_dir);
        let res = iomanX_dread(fd, local);
        if res > 0 {
            dma_queue(local as *mut u8, eeptr, 64 + 256);
        }
        res
    }
}


// --- packet handlers (upstream fileXioRpc_*; ret in sbuff[0]) ---

#[inline(always)]
fn set_ret(sbuff: *mut u32, ret: i32) -> *mut c_void {
    unsafe { *sbuff = ret as u32 };
    sbuff as *mut c_void
}

#[inline(never)]
fn rpc_stop() -> *mut c_void {
    core::ptr::null_mut()
}

extern "C" fn filexio_rpc_server(fno: i32, data: *mut c_void, _size: i32) -> *mut c_void {
    let sbuff = data as *mut u32;
    unsafe {
        match fno {
            0x01 => {
                // DOPEN: pathname at 0
                let ret = iomanX_dopen(data as *const u8);
                set_ret(sbuff, ret)
            }
            0x02 => {
                // DREAD: fd at 0, dirent ptr at 4
                let fd = *(data as *const i32);
                let dirent = *(data as *const *const c_void).add(1);
                let ret = dread_rpc(fd, dirent as *mut c_void);
                set_ret(sbuff, ret)
            }
            0x03 => {
                let fd = *(data as *const i32);
                set_ret(sbuff, iomanX_dclose(fd))
            }
            0x04 => {
                mdebug!(b"Mount Request\n\0");
                // MOUNT: blockdevice[512], mountpoint[512], flags
                let blockdev = data as *const u8;
                let mountpoint = (data as *const u8).add(512);
                let flags = *(data as *const i32).add(256);
                let ret = iomanX_mount(mountpoint, blockdev, flags, core::ptr::null_mut(), 0);
                set_ret(sbuff, ret)
            }
            0x05 => {
                mdebug!(b"uMount Request\n\0");
                let ret = iomanX_umount(data as *const u8);
                set_ret(sbuff, ret)
            }
            0x06 => {
                mdebug!(b"GetDir Request\n\0");
                // GETDIR: pathname[512], dirEntry ptr, reqEntries
                let pathname = data as *const u8;
                let dir_entry = *(data as *const *const c_void).add(128) as *mut FxDirEntry;
                let req = *(data as *const u32).add(129);
                let ret = get_dir_rpc(pathname, dir_entry, req);
                set_ret(sbuff, ret)
            }
            0x07 => {
                mdebug!(b"Stop Request\n\0");
                rpc_stop()
            }
            0x08 => {
                // COPYFILE: source[512], dest[512], mode
                let src = data as *const u8;
                let dest = (data as *const u8).add(512);
                let mode = *(data as *const i32).add(256);
                let ret = copy_file_rpc(src, dest, mode);
                set_ret(sbuff, ret)
            }
            0x09 => {
                // OPEN: pathname[512], flags, mode
                let pathname = data as *const u8;
                let flags = *(data as *const i32).add(128);
                let mode = *(data as *const i32).add(129);
                let ret = iomanX_open(pathname, flags, mode);
                set_ret(sbuff, ret)
            }
            0x0A => {
                let fd = *(data as *const i32);
                set_ret(sbuff, iomanX_close(fd))
            }
            0x0B => {
                // READ: fd, buffer ptr, size, intrData ptr
                let fd = *(data as *const i32);
                let buf = *(data as *const *const u8).add(1);
                let size = *(data as *const i32).add(2);
                let intr = *(data as *const *const c_void).add(3);
                let ret = read_rpc(fd, buf as *mut u8, size, intr as *mut c_void);
                set_ret(sbuff, ret)
            }
            0x0C => {
                // WRITE: fd, buffer ptr, size, mis len, mis data[64]
                let fd = *(data as *const i32);
                let buf = *(data as *const *const u8).add(1);
                let size = *(data as *const i32).add(2);
                let mis = *(data as *const u32).add(3) as i32;
                let misbuf = (data as *const u8).add(16);
                let ret = write_rpc(fd, buf, size, mis, misbuf);
                set_ret(sbuff, ret)
            }
            0x0D => {
                let fd = *(data as *const i32);
                let off = *(data as *const u32).add(1) as i32;
                let whence = *(data as *const i32).add(2);
                set_ret(sbuff, iomanX_lseek(fd, off, whence))
            }
            0x0E => {
                // IOCTL: fd, arg[1024], cmd
                let fd = *(data as *const i32);
                let arg = (data as *const u8).add(4);
                let cmd = *(data as *const i32).add(1 + 256);
                let ret = iomanX_ioctl(fd, cmd, arg as *mut c_void);
                set_ret(sbuff, ret)
            }
            0x0F => {
                let ret = iomanX_rmdir(data as *const u8);
                set_ret(sbuff, ret)
            }
            0x10 => {
                // GETSTAT: pathname[512], stat ptr
                let pathname = data as *const u8;
                let stat = *(data as *const *const c_void).add(128);
                let ret = getstat_rpc(pathname, stat as *mut c_void);
                set_ret(sbuff, ret)
            }
            0x11 => {
                // CHSTAT: pathname[512], stat ptr, mask
                let pathname = data as *const u8;
                let stat = *(data as *const *const c_void).add(128);
                let mask = *(data as *const i32).add(129);
                let ret = chstat_rpc(pathname, stat as *mut c_void, mask);
                set_ret(sbuff, ret)
            }
            0x12 => {
                // FORMAT: device[128], blockDevice[512], args[512], arglen
                let device = data as *const u8;
                let blockdev = (data as *const u8).add(128);
                let args = (data as *const u8).add(640);
                let arglen = *(data as *const i32).add(288);
                let ret = iomanX_format(device, blockdev, args as *mut c_void, arglen);
                set_ret(sbuff, ret)
            }
            0x13 => set_ret(sbuff, -1), // ADDDRV: upstream stub
            0x14 => set_ret(sbuff, -1), // DELDRV: upstream stub
            0x15 => {
                mdebug!(b"Rename Request\n\0");
                let src = data as *const u8;
                let dest = (data as *const u8).add(512);
                set_ret(sbuff, iomanX_rename(src, dest))
            }
            0x16 => {
                let ret = iomanX_chdir(data as *const u8);
                set_ret(sbuff, ret)
            }
            0x17 => {
                let device = data as *const u8;
                let flags = *(data as *const i32).add(128);
                set_ret(sbuff, iomanX_sync(device, flags))
            }
            0x18 => {
                // DEVCTL: name[2048], arg[2048], cmd, arglen, buf, buflen, intr_data
                let base = data as *const u8;
                let name = base;
                let arg = base.add(2048) as *mut c_void;
                let cmd = *(data as *const i32).add(1024);
                let arglen = *(data as *const u32).add(1025);
                let bufp = *(data as *const *const c_void).add(1026);
                let buflen = *(data as *const u32).add(1028);
                let intr_data = *(data as *const *const c_void).add(1029);
                let ret = ctl_transfer(
                    devctl_call(name, cmd, arg, arglen, buflen),
                    buflen,
                    bufp,
                    intr_data,
                );
                set_ret(sbuff, ret)
            }
            0x19 => {
                mdebug!(b"SymLink Request\n\0");
                let src = data as *const u8;
                let dest = (data as *const u8).add(512);
                set_ret(sbuff, iomanX_symlink(src, dest))
            }
            0x1A => {
                // READLINK: source[512], buffer ptr, buflen
                let src = data as *const u8;
                let buf = *(data as *const *const u8).add(128);
                let buflen = *(data as *const u32).add(129);
                set_ret(sbuff, iomanX_readlink(src, buf as *mut u8, buflen))
            }
            0x1B => {
                // IOCTL2: fd, arg[2048], cmd, arglen, buf, buflen, intr_data
                let fd = *(data as *const i32);
                let arg = (data as *const u8).add(4) as *mut c_void;
                let cmd = *(data as *const i32).add(513);
                let arglen = *(data as *const u32).add(514);
                let bufp = *(data as *const *const c_void).add(515);
                let buflen = *(data as *const u32).add(1030);
                let intr_data = *(data as *const *const c_void).add(1031);
                let ret = ctl_transfer(ioctl2_call(fd, cmd, arg, arglen, buflen), buflen, bufp, intr_data);
                set_ret(sbuff, ret)
            }
            0x1C => {
                // LSEEK64: fd, offset_lo, offset_hi, whence
                let fd = *(data as *const i32);
                let lo = *(data as *const u32).add(1) as u64;
                let hi = *(data as *const u32).add(2) as u64;
                let whence = *(data as *const i32).add(3);
                let offset = ((hi << 32) | lo) as i64;
                let r = iomanX_lseek64(fd, offset, whence);
                *(data as *mut u32) = (r & 0xFFFF_FFFF) as u32;
                *(data as *mut u32).add(1) = ((r >> 32) & 0xFFFF_FFFF) as u32;
                data
            }
            0x1D => {
                // MKDIR: pathname[512], mode
                let pathname = data as *const u8;
                let mode = *(data as *const i32).add(128);
                set_ret(sbuff, iomanX_mkdir(pathname, mode))
            }
            0x1E => {
                let ret = iomanX_remove(data as *const u8);
                set_ret(sbuff, ret)
            }
            0x1F => {
                // GETDEVICELIST: deviceEntry ptr, reqEntries
                let ee_devices = *(data as *const *const FxDevice);
                let req = *(data as *const u32).add(1) as i32;
                let ret = get_device_list_rpc(ee_devices as *mut FxDevice, req);
                set_ret(sbuff, ret)
            }
            0x20 => {
                // SETRWBUFFSIZE: fxio_rwbuff { int size }
                let d = inner();
                let new_size = *(data as *const i32);
                let old = *rwbuf_ptr();
                if !old.is_null() {
                    let mut st: i32 = 0;
                    CpuSuspendIntr(&mut st);
                    FreeSysMemory(old as *mut c_void);
                    CpuResumeIntr(st);
                }
                (*d).rwbuf_size = new_size as u32;
                let buf = AllocSysMemory(1, new_size, core::ptr::null_mut()) as *mut u8;
                *rwbuf_ptr() = buf;
                let ret = if buf.is_null() { -12 } else { 0 };
                set_ret(sbuff, ret)
            }
            _ => core::ptr::null_mut(),
        }
    }
}

#[inline(never)]
fn devctl_call(
    name: *const u8,
    cmd: i32,
    arg: *mut c_void,
    arglen: u32,
    buflen: u32,
) -> i32 {
    unsafe {
        let ret_buf = *rwbuf_ptr() as *mut FxCtlReturn;
        iomanX_devctl(name, cmd, arg, arglen, (*ret_buf).buf.as_mut_ptr() as *mut c_void, buflen)
    }
}

#[inline(never)]
fn ioctl2_call(fd: i32, cmd: i32, arg: *mut c_void, arglen: u32, buflen: u32) -> i32 {
    unsafe {
        let ret_buf = *rwbuf_ptr() as *mut FxCtlReturn;
        iomanX_ioctl2(fd, cmd, arg, arglen, (*ret_buf).buf.as_mut_ptr() as *mut c_void, buflen)
    }
}

/// Shared devctl/ioctl2 reply transfer (upstream): DMA the
/// fxio_ctl_return_pkt (dest/len/buf) to the EE intr_data pointer.
#[inline(never)]
fn ctl_transfer(ret: i32, buflen: u32, bufp: *const c_void, intr_data: *const c_void) -> i32 {
    unsafe {
        if buflen != 0 {
            let ret_buf = *rwbuf_ptr() as *mut FxCtlReturn;
            (*ret_buf).dest = bufp as *mut c_void;
            (*ret_buf).len = if ret >= 0 { buflen as i32 } else { 0 };
            dma_queue(
                ret_buf as *mut u8,
                intr_data as *mut c_void,
                core::mem::size_of::<FxCtlReturn>() as i32,
            );
        }
    }
    ret
}

// --- server thread + entry ---

extern "C" fn filexio_thread(_param: *mut c_void) {
    unsafe {
        let d = inner();
        sceSifInitRpc(0);
        (*d).rwbuf_size = FILEXIO_DEFAULT_RW_BUFFER_SIZE as u32;
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let buf = AllocSysMemory(1, (*d).rwbuf_size as i32, core::ptr::null_mut()) as *mut u8;
        CpuResumeIntr(state);
        *rwbuf_ptr() = buf;
        if buf.is_null() {
            SleepThread();
        }
        let qd = qd_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = filexio_rpc_server;
        sceSifRegisterRpc(sd0_ptr(), FILEXIO_IRX, f, rpc_buf_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let param = IopThread {
        attr: 0x0200_0000, // TH_C
        option: 0,
        func: filexio_thread as *const c_void,
        stack_size: 0x8000,
        priority: 40,
    };
    unsafe {
        let th = CreateThread(&param as *const IopThread as *mut c_void);
        if th > 0 {
            StartThread(th, core::ptr::null_mut());
            return MODULE_RESIDENT_END;
        }
    }
    MODULE_NO_RESIDENT_END
}
