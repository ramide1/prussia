//! `FILEIO_service` IOP module (ps2sdk `iop/fs/fileio` port, based on
//! the SCE SDK 1.3.4 module): the SIF RPC server (SID `0x80000001`)
//! behind the EE `fio*` client (`prussia_fileio`), dispatching to the
//! IOP `ioman` device drivers (`mc0:`, `host:`, `cdfs:`, ...) through
//! the `io_*` kernel API, plus the `iopheap` RPC server (SID
//! `0x80000003`, heap allocation/load over `mc0:`). Read/write payloads
//! move through a sysmem xfer buffer with 16-byte head/tail splitting
//! exactly as upstream.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o fileio.irx
//! target/iop/release/prussia_iop_fileio`.
//!
//! NOTE on statics access: every access to module statics goes through
//! the `black_box` accessors below. `srxfixup` rejects a `R_MIPS_LO16`
//! without a paired `R_MIPS_HI16` and LLVM otherwise CSEs one `lui`
//! across several `addiu` uses of the same global address within a
//! function (see sio2man/blink).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_AddDrv, io_DelDrv, io_chstat, io_close, io_dclose, io_dopen, io_dread, io_format, io_getstat,
    io_ioctl, io_lseek, io_mkdir, io_open, io_read, io_remove, io_rmdir, io_write, AllocSysMemory,
    CpuEnableIntr, CpuResumeIntr, CpuSuspendIntr, CreateThread, FlushDcache, FreeSysMemory,
    GetThreadId, Kprintf, QueryBootMode, StartThread,
};
use prussia_iop_kernel::ioman::IoStat;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifCheckInit, sceSifDmaStat, sceSifGetOtherData, sceSifInit, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRpcLoop, sceSifSetDma, sceSifSetRpcQueue, SifDmaTransfer, SifRpcDataQueue, SifRpcFunc,
    SifRpcReceiveData, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("FILEIO_service", 1, 1);

/// FILEIO RPC service id.
const SID_FILEIO: i32 = 0x8000_0001u32 as i32;
/// IOP heap RPC service id.
const SID_IOPHEAP: i32 = 0x8000_0003u32 as i32;

/// Default xfer buffer size (`FIO_DEFAULT_XFER_SIZE`).
const FIO_DEFAULT_XFER_SIZE: i32 = 16 * 1024;

/// `_fio_read_data` (fileio-common.h), 48 bytes: head/tail sizes and
/// destinations plus the 16-byte head/tail staging buffers.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FioReadData {
    /// Head size copied through `buf1`.
    pub size1: u32,
    /// Tail size copied through `buf2`.
    pub size2: u32,
    /// Head destination (EE address from the read argument).
    pub dest1: *mut c_void,
    /// Tail destination.
    pub dest2: *mut c_void,
    /// Head staging bytes.
    pub buf1: [u8; 16],
    /// Tail staging bytes.
    pub buf2: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<FioReadData>() == 48);

/// `_fio_open_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioOpenArg {
    /// Open flags.
    pub mode: i32,
    /// Device path.
    pub name: [u8; 256],
}

/// `_fio_read_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioReadArg {
    /// File descriptor.
    pub fd: i32,
    /// EE destination pointer.
    pub ptr: *mut c_void,
    /// Bytes requested.
    pub size: i32,
    /// Head/tail result block (EE address).
    pub read_data: *mut FioReadData,
}

/// `_fio_write_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioWriteArg {
    /// File descriptor.
    pub fd: i32,
    /// EE source pointer.
    pub ptr: *const u8,
    /// Bytes to write.
    pub size: u32,
    /// Inline (aligned) head byte count.
    pub mis: u32,
    /// Inline head bytes.
    pub aligned: [u8; 16],
}

/// `_fio_lseek_arg` (fileio-common.h); the union word is the fd/result.
#[repr(C, align(16))]
pub struct FioLseekArg {
    /// File descriptor.
    pub fd: i32,
    /// Seek offset.
    pub offset: i32,
    /// Seek mode.
    pub whence: i32,
}

/// `_fio_ioctl_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioIoctlArg {
    /// File descriptor.
    pub fd: i32,
    /// Request code.
    pub request: i32,
    /// Parameter block.
    pub data: [u8; 1024],
}

/// `_fio_dread_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioDreadArg {
    /// Directory descriptor.
    pub fd: i32,
    /// EE `io_dirent_t` destination.
    pub buf: *mut c_void,
}

/// `_fio_getstat_arg` (fileio-common.h).
#[repr(C, align(16))]
pub struct FioGetstatArg {
    /// EE `io_stat_t` destination (union with the result word).
    pub result: *mut c_void,
    /// Path to stat.
    pub name: [u8; 256],
}

/// `_fio_chstat_arg` (fileio-common.h; not 16-aligned upstream).
#[repr(C)]
pub struct FioChstatArg {
    /// Stat-mask word (union with the result word).
    pub cbit: i32,
    /// New stat values.
    pub stat: IoStat,
    /// Path to change.
    pub name: [u8; 256],
}

/// `_iop_load_heap_arg` (iopheap-common.h).
#[repr(C)]
pub struct IopLoadHeapArg {
    /// IOP destination address (union with the result word).
    pub addr: *mut c_void,
    /// Path of the heap image on `mc0:` etc.
    pub path: [u8; 252],
}

/// 16-aligned scratch words.
#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct AlignedWords<const N: usize>([u32; N]);

struct Inner {
    xfer_buffer: *mut u8,
    xfer_size: i32,
    read_data_out: FioReadData,
    tmpbuf: AlignedWords<0x4c>,
    outbuf: [i32; 4],
    heap_outbuf: [i32; 4],
}

static mut DATA: Inner = Inner {
    xfer_buffer: core::ptr::null_mut(),
    xfer_size: 0,
    read_data_out: FioReadData {
        size1: 0,
        size2: 0,
        dest1: core::ptr::null_mut(),
        dest2: core::ptr::null_mut(),
        buf1: [0; 16],
        buf2: [0; 16],
    },
    tmpbuf: AlignedWords([0; 0x4c]),
    outbuf: [0; 4],
    heap_outbuf: [0; 4],
};

fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// FILEIO server queue.
static mut FQ: SifRpcDataQueue = SifRpcDataQueue::new();
/// FILEIO server slot.
static mut FSD: SifRpcServerData = SifRpcServerData::new();
/// FILEIO request buffer (`fileio_rpc_service_in_buf`, 0x112 words).
#[repr(C, align(16))]
struct InBufWords<const N: usize>([u32; N]);
static mut FIO_IN_BUF: InBufWords<0x112> = InBufWords([0; 0x112]);

/// IOPHEAP server queue.
static mut HQ: SifRpcDataQueue = SifRpcDataQueue::new();
/// IOPHEAP server slot.
static mut HSD: SifRpcServerData = SifRpcServerData::new();
/// IOPHEAP request buffer (0x40 words).
static mut HEAP_IN_BUF: InBufWords<0x40> = InBufWords([0; 0x40]);

#[inline(never)]
fn fq_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(FQ))
}
#[inline(never)]
fn fsd_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(FSD))
}
#[inline(never)]
fn fio_in_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(FIO_IN_BUF)) as *mut c_void
}
#[inline(never)]
fn hq_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(HQ))
}
#[inline(never)]
fn hsd_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(HSD))
}
#[inline(never)]
fn heap_in_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(HEAP_IN_BUF)) as *mut c_void
}
#[inline(never)]
fn outbuf_ptr() -> *mut i32 {
    unsafe { core::ptr::addr_of_mut!((*data()).outbuf) as *mut i32 }
}
#[inline(never)]
fn heap_outbuf_ptr() -> *mut i32 {
    unsafe { core::ptr::addr_of_mut!((*data()).heap_outbuf) as *mut i32 }
}
#[inline(never)]
fn tmpbuf_ptr() -> *mut u8 {
    unsafe { core::ptr::addr_of_mut!((*data()).tmpbuf) as *mut u8 }
}
#[inline(never)]
fn read_data_out_ptr() -> *mut FioReadData {
    unsafe { core::ptr::addr_of_mut!((*data()).read_data_out) }
}
#[inline(never)]
fn xfer_buffer_ptr() -> *mut *mut u8 {
    unsafe { core::ptr::addr_of_mut!((*data()).xfer_buffer) }
}
#[inline(never)]
fn xfer_size_ptr() -> *mut i32 {
    unsafe { core::ptr::addr_of_mut!((*data()).xfer_size) }
}
#[inline(never)]
fn xfer_buffer_get() -> *mut u8 {
    unsafe { *xfer_buffer_ptr() }
}
#[inline(never)]
fn xfer_buffer_set(p: *mut u8) {
    unsafe { *xfer_buffer_ptr() = p }
}
#[inline(never)]
fn xfer_size_get() -> i32 {
    unsafe { *xfer_size_ptr() }
}
#[inline(never)]
fn xfer_size_set(v: i32) {
    unsafe { *xfer_size_ptr() = v }
}

// --- xfer buffer management ---

#[inline(never)]
fn fileio_allocate_buffer_memory() -> *mut u8 {
    let mut i = 0;
    xfer_size_set(FIO_DEFAULT_XFER_SIZE);
    loop {
        let buf = unsafe { AllocSysMemory(1, xfer_size_get(), core::ptr::null_mut()) } as *mut u8;
        i += 1;
        if !buf.is_null() {
            xfer_buffer_set(buf);
            return buf;
        }
        // halve; `nz` keeps the divisor nonzero (no panic branch).
        xfer_size_set(xfer_size_get() / nz_i32(i + 1));
        if i >= 8 {
            xfer_buffer_set(buf);
            return buf;
        }
    }
}

/// Nonzero guard for the (already positive) halving divisor; keeps a
/// div-by-zero panic branch out of the module.
#[inline(always)]
fn nz_i32(v: i32) -> i32 {
    if v == 0 {
        1
    } else {
        v
    }
}

// --- FILEIO RPC ops ---

#[inline(never)]
fn fileio_rpc_open(buffer: *mut FioOpenArg, outbuffer: *mut i32) {
    unsafe {
        if !xfer_buffer_get().is_null() || !fileio_allocate_buffer_memory().is_null() {
            let fd = io_open((*buffer).name.as_ptr(), (*buffer).mode);
            *outbuffer = fd;
        } else {
            *outbuffer = -1;
        }
    }
}

#[inline(never)]
fn fileio_rpc_read(buffer: *mut FioReadArg, outbuffer: *mut i32) {
    unsafe {
        let size = (*buffer).size;
        let fd = (*buffer).fd;
        let ptr = (*buffer).ptr as u32;
        let mut v6: i32 = 0;
        let (mut v7, mut v8, mut v9, mut v10, v21, mut v22): (i32, u32, i32, i32, u32, u32);
        if size >= 16 {
            let aligned_down = ptr & !0xfu32;
            if ptr & 0xf != 0 {
                v7 = (aligned_down as i32).wrapping_sub((ptr as i32).wrapping_sub(16));
            } else {
                v7 = 0;
            }
            v21 = ptr;
            v8 = ptr.wrapping_add(v7 as u32);
            let end = ptr.wrapping_add(size as u32);
            let end_aligned = end & !0xfu32;
            v9 = (end_aligned.wrapping_sub(v8)) as i32;
            v10 = end.wrapping_sub(end_aligned) as i32;
            v22 = end_aligned;
        } else {
            v7 = size;
            v8 = 0;
            v9 = 0;
            v10 = 0;
            v21 = ptr;
            v22 = 0;
        }
        let rdo = read_data_out_ptr();
        let mut v11: i32 = 0;
        let mut short_read = false;
        if v7 > 0 {
            let v12 = io_read(fd, (*rdo).buf1.as_mut_ptr() as *mut c_void, v7 as u32);
            if v7 != v12 {
                v7 = if v12 > 0 { v12 } else { 0 };
                v6 = v7;
                short_read = true;
            } else {
                v6 = v7;
            }
        }
        if !short_read {
            let mut do_tail = v9 <= 0;
            if v9 > 0 {
                let mut v14: i32 = 0;
                let mut v15: i32 = 0;
                loop {
                    let mut v13 = v9;
                    let xs = xfer_size_get();
                    if xs < v9 {
                        v13 = xs;
                    }
                    while sceSifDmaStat(v11) >= 0 {}
                    v14 = io_read(fd, xfer_buffer_get() as *mut c_void, v13 as u32);
                    v15 = v14;
                    if v13 != v14 {
                        break;
                    }
                    v6 += v14;
                    v9 -= v14;
                    let mut dmat = SifDmaTransfer {
                        src: xfer_buffer_get(),
                        dest: v8 as *mut u8,
                        size: v14,
                        attr: 0, // SIF_DMA_INT_* flags only; upstream leaves 0
                    };
                    v8 = v8.wrapping_add(v14 as u32);
                    let mut state: i32 = 0;
                    CpuSuspendIntr(&mut state);
                    v11 = sceSifSetDma(&mut dmat, 1);
                    CpuResumeIntr(state);
                    if v9 <= 0 {
                        do_tail = true;
                        break;
                    }
                }
                if v9 > 0 && v14 > 0 {
                    let mut dmat = SifDmaTransfer {
                        src: xfer_buffer_get(),
                        dest: v8 as *mut u8,
                        size: v14,
                        attr: 0, // SIF_DMA_INT_* flags only; upstream leaves 0
                    };
                    let mut state: i32 = 0;
                    CpuSuspendIntr(&mut state);
                    sceSifSetDma(&mut dmat, 1);
                    v6 += v15;
                    CpuResumeIntr(state);
                }
            }
            if do_tail && v10 > 0 {
                let v16 = io_read(fd, (*rdo).buf2.as_mut_ptr() as *mut c_void, v10 as u32);
                if v10 != v16 {
                    v10 = if v16 > 0 { v16 } else { 0 };
                }
                v6 += v10;
            }
        }
        (*rdo).size1 = v7 as u32;
        (*rdo).size2 = v10 as u32;
        (*rdo).dest1 = v21 as *mut c_void;
        (*rdo).dest2 = v22 as *mut c_void;
        let mut dmat = SifDmaTransfer {
            src: rdo as *mut u8,
            dest: (*buffer).read_data as *mut u8,
            size: 48,
            attr: 0, // SIF_DMA_INT_* flags only; upstream leaves 0
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        sceSifSetDma(&mut dmat, 1);
        CpuResumeIntr(state);
        *outbuffer = v6;
    }
}

#[inline(never)]
fn fileio_rpc_write(buffer: *mut FioWriteArg, outbuffer: *mut i32) {
    unsafe {
        if xfer_buffer_get().is_null() {
            if fileio_allocate_buffer_memory().is_null() {
                let _ = Kprintf(b"Error:Cannot alloc r/w buffer\n\x00".as_ptr());
                *outbuffer = -1;
                return;
            }
        }
        let size = (*buffer).size as i32;
        let mis = (*buffer).mis as i32;
        let fd = (*buffer).fd;
        let mut total: i32 = 0;
        if mis > 0 {
            let v9 = io_write(fd, (*buffer).aligned.as_ptr() as *const c_void, mis as u32);
            if v9 != mis {
                if v9 > 0 {
                    total += v9;
                }
                *outbuffer = total;
                return;
            }
            total += v9;
        }
        let mut rest = size - mis;
        let mut src = (*buffer).ptr.add(mis as usize);
        if rest == 0 {
            *outbuffer = total;
            return;
        }
        let mut v13: i32 = 0;
        loop {
            let mut v12 = rest;
            let xs = xfer_size_get();
            if xs < rest {
                v12 = xs;
            }
            let mut rd: SifRpcReceiveData = core::mem::zeroed();
            sceSifGetOtherData(&mut rd, src as *mut c_void, xfer_buffer_get() as *mut c_void, v12, 0);
            v13 = io_write(fd, xfer_buffer_get() as *const c_void, v12 as u32);
            rest -= v12;
            if v13 != v12 {
                break;
            }
            src = src.add(v12 as usize);
            total += v12;
            if rest == 0 {
                *outbuffer = total;
                return;
            }
        }
        if v13 > 0 {
            total += v13;
        }
        *outbuffer = total;
    }
}

#[inline(never)]
fn dma_to_ee(src: *mut u8, dest: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dmat = SifDmaTransfer {
            src,
            dest: dest as *mut u8,
            size,
            attr: 0, // SIF_DMA_INT_* flags only; upstream leaves 0
        };
        if sceSifSetDma(&mut dmat, 1) == 0 {
            return -1;
        }
        0
    }
}

/// FILEIO service handler (SID `0x80000001`).
extern "C" fn fileio_rpc_service_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    let outbuffer = outbuf_ptr();
    unsafe {
        match fno {
            0 => fileio_rpc_open(buffer as *mut FioOpenArg, outbuffer),
            1 => *outbuffer = io_close(*(buffer as *const i32)),
            2 => fileio_rpc_read(buffer as *mut FioReadArg, outbuffer),
            3 => fileio_rpc_write(buffer as *mut FioWriteArg, outbuffer),
            4 => {
                let b = buffer as *const FioLseekArg;
                *outbuffer = io_lseek((*b).fd, (*b).offset, (*b).whence)
            }
            5 => {
                let b = buffer as *const FioIoctlArg;
                *outbuffer = io_ioctl(
                    (*b).fd,
                    (*b).request as u32,
                    (*b).data.as_ptr() as *mut c_void,
                )
            }
            6 => *outbuffer = io_remove(buffer as *const u8),
            7 => *outbuffer = io_mkdir(buffer as *const u8),
            8 => *outbuffer = io_rmdir(buffer as *const u8),
            9 => {
                let fd = io_dopen(buffer as *const u8, 0);
                *outbuffer = fd;
            }
            10 => *outbuffer = io_dclose(*(buffer as *const i32)),
            11 => {
                let b = buffer as *const FioDreadArg;
                let mut v6 = io_dread((*b).fd, tmpbuf_ptr() as *mut c_void);
                if v6 >= 0 && dma_to_ee(tmpbuf_ptr(), (*b).buf as *mut c_void, 300) != 0 {
                    v6 = -1;
                }
                *outbuffer = v6;
            }
            12 => {
                let b = buffer as *const FioGetstatArg;
                let mut v6 = io_getstat((*b).name.as_ptr(), tmpbuf_ptr() as *mut c_void);
                if v6 >= 0 && dma_to_ee(tmpbuf_ptr(), (*b).result, 40) != 0 {
                    v6 = -1;
                }
                *outbuffer = v6;
            }
            13 => {
                let b = buffer as *const FioChstatArg;
                *outbuffer = io_chstat(
                    (*b).name.as_ptr(),
                    core::ptr::addr_of!((*b).stat) as *const c_void,
                    (*b).cbit as u32,
                )
            }
            14 => *outbuffer = io_format(buffer as *const u8),
            15 => {
                let dev = *(buffer as *const *const c_void);
                *outbuffer = io_AddDrv(dev);
            }
            16 => *outbuffer = io_DelDrv(buffer as *const u8),
            _ => {}
        }
    }
    outbuffer as *mut c_void
}

extern "C" fn fileio_rpc_start_thread(_param: *mut c_void) {
    unsafe {
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        xfer_buffer_set(core::ptr::null_mut());
        sceSifInitRpc(0);
        let qd = fq_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = fileio_rpc_service_handler;
        sceSifRegisterRpc(fsd_ptr(), SID_FILEIO, f, fio_in_buf_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
}

// --- IOPHEAP RPC service (SID 0x80000003) ---

extern "C" fn heap_rpc_service_handler(fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    let outbuffer = heap_outbuf_ptr();
    unsafe {
        match fno {
            1 => {
                *outbuffer = AllocSysMemory(0, *(buffer as *const i32), core::ptr::null_mut()) as i32;
            }
            2 => {
                let p = *(buffer as *const *mut c_void);
                *outbuffer = FreeSysMemory(p);
            }
            3 => {
                let b = buffer as *const IopLoadHeapArg;
                *outbuffer = -1;
                let fd = io_open((*b).path.as_ptr(), 1);
                if fd >= 0 {
                    let saved_pos = io_lseek(fd, 0, 2);
                    if saved_pos >= 0 {
                        io_lseek(fd, 0, 0);
                        io_read(fd, (*b).addr, saved_pos as u32);
                        *outbuffer = 0;
                    }
                    io_close(fd);
                }
            }
            _ => {}
        }
    }
    outbuffer as *mut c_void
}

extern "C" fn heap_rpc_start_thread(_param: *mut c_void) {
    unsafe {
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        sceSifInitRpc(0);
        let qd = hq_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = heap_rpc_service_handler;
        sceSifRegisterRpc(hsd_ptr(), SID_IOPHEAP, f, heap_in_buf_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
}

/// Module entry. Mirrors the upstream `_start`: boot-mode gate, then
/// the fileio and iopheap RPC threads (upstream attribute `0x2000000`
/// is `TH_C`, priorities 96, stacks 4096/2048).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        FlushDcache();
        let boot_mode = QueryBootMode(3);
        if !boot_mode.is_null() {
            let iop_boot_param = *boot_mode.add(1);
            if iop_boot_param & 1 != 0 {
                return MODULE_NO_RESIDENT_END;
            }
            if iop_boot_param & 2 != 0 {
                return MODULE_NO_RESIDENT_END;
            }
        }
        CpuEnableIntr();
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: fileio_rpc_start_thread as *const c_void,
            stack_size: 4096,
            priority: 96,
        };
        let fileio_rpc_thread = CreateThread(&param as *const IopThread as *mut c_void);
        if fileio_rpc_thread <= 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(fileio_rpc_thread, core::ptr::null_mut());
        let param2 = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: heap_rpc_start_thread as *const c_void,
            stack_size: 2048,
            priority: 96,
        };
        let heap_rpc_thread = CreateThread(&param2 as *const IopThread as *mut c_void);
        if heap_rpc_thread <= 0 {
            return MODULE_NO_RESIDENT_END;
        }
        StartThread(heap_rpc_thread, core::ptr::null_mut());
    }
    MODULE_RESIDENT_END
}
