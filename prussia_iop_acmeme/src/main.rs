//! `Arcade_Memory` IOP module (ps2sdk `iop/arcade/acmeme` port, v1.1):
//! arcade memory service. Serves the `0x76500001` SIF RPC with an init
//! call (allocate/free the transfer buffer) and a transfer call that
//! walks EE-side `ac_mem_vec` descriptors, moving data between EE memory
//! and the arcade devices (RAM 0x4..., SRAM 0x5..., JV 0x6...) through
//! acmem/acram/acsram/acjv. Exports (`acmeme` v1.1): `_start` (0),
//! `_retonly` (1-3), `acMemeModuleRestart` (4), `acMemeModuleStart` (5),
//! `acMemeModuleStatus` (6), `acMemeModuleStop` (7).
//!
//! Transliteration of `acmeme-entry.c` and `meme.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `memset` is a local byte loop; `strtol` is the local
//! base-0 helper shared with the other arcade ports; the `pkt` union has
//! a single member and is modelled as its reply struct.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateThread, DeleteThread, DelayThread, ExitThread, FreeSysMemory,
    GetThreadId, RegisterLibraryEntries, SleepThread, StartThread, WakeupThread,
};
use prussia_iop_rt::imports::{
    acJvRead, acJvWrite, acMemReceive, acMemSend, acMemSetup, acMemWait, acRamRead, acRamSetup,
    acRamWrite, acSramRead, acSramWrite, printf, sceSifExecRequest, sceSifGetNextRequest,
    sceSifRegisterRpc, sceSifSetRpcQueue, IrxExportTable, SifRpcDataQueue, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("Arcade_Memory", 1, 1);

// ---- acmem.h / acram.h / acmeme_internal.h mirrors ---------------------

/// `struct ac_queue`.
#[repr(C)]
pub struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `struct ac_mem` (`acMemData`).
#[repr(C)]
pub struct AcMemData {
    m_buf: *mut c_void,
    m_size: u32,
    m_id: u32,
    m_attr: u32,
}

/// `acMemT`.
type AcMemT = *mut AcMemData;
/// `acMemEEaddr`.
type AcMemEEaddr = u32;

/// `acRamDone`.
type AcRamDone = extern "C" fn(ram: *mut AcRamData, arg: *mut c_void, ret: i32);

/// `struct ac_ram` (`acRamData`).
#[repr(C)]
pub struct AcRamData {
    r_chain: AcQueue,
    r_done: Option<AcRamDone>,
    r_arg: *mut c_void,
    r_buf: *mut c_void,
    r_count: u32,
    r_addr: u32,
    r_tmout: i32,
}

/// `acRamT`.
type AcRamT = *mut AcRamData;

/// `acMemAddr`.
type AcMemAddr = u32;

/// `struct ac_mem_vec` (`acMemVecData`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct AcMemVecData {
    mv_result: i32,
    mv_src: AcMemAddr,
    mv_dst: AcMemAddr,
    mv_size: u32,
}

/// `acMemVecT`.
type AcMemVecT = *mut AcMemVecData;

/// `struct meme_ram`.
#[repr(C)]
struct MemeRam {
    mr_ram: AcRamData,
    mr_thid: i32,
    mr_result: i32,
}

/// `struct ac_memsif_reply`.
#[repr(C)]
pub struct AcMemsifReply {
    error: i32,
    result: i32,
    padding: [u32; 2],
}

/// `union ac_memsif_pkt` (single member: the reply).
#[repr(C)]
struct AcMemsifPkt {
    rpl: AcMemsifReply,
}

/// `struct meme_softc`.
#[repr(C)]
struct MemeSoftc {
    pkt: AcMemsifPkt,
    status: i32,
    thid: i32,
    buf: *mut c_void,
    size: i32,
    mvec: [AcMemVecData; 16],
}

/// `meme_xfer_t`.
type MemeXfer = extern "C" fn(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32;

/// `meme_ops_t`.
type MemeOps = extern "C" fn(
    memec: *mut MemeSoftc,
    rpl: *mut AcMemsifReply,
    arg: *const c_void,
    size: i32,
) -> i32;

/// `struct ac_memsif_init`.
#[repr(C)]
struct AcMemsifInit {
    padding: [u32; 2],
    start: u32,
    size: u32,
}

/// `struct ac_memsif_xfer`.
#[repr(C)]
struct AcMemsifXfer {
    padding: [u32; 2],
    mvec: AcMemVecT,
    item: u32,
}

static mut MEMEC: MemeSoftc = MemeSoftc {
    pkt: AcMemsifPkt {
        rpl: AcMemsifReply {
            error: 0,
            result: 0,
            padding: [0; 2],
        },
    },
    status: 0,
    thid: 0,
    buf: core::ptr::null_mut(),
    size: 0,
    mvec: [AcMemVecData {
        mv_result: 0,
        mv_src: 0,
        mv_dst: 0,
        mv_size: 0,
    }; 16],
};

static mut OPS_48: [Option<MemeOps>; 3] = [None, Some(meme_op_init), Some(meme_op_xfer)];

#[inline(never)]
fn memec() -> *mut MemeSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(MEMEC))
}

#[inline(never)]
fn ops_48() -> *mut Option<MemeOps> {
    core::hint::black_box(core::ptr::addr_of_mut!(OPS_48) as *mut Option<MemeOps>)
}

/// `memset` over `count` bytes.
unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

/// Minimal base-0 `strtol`: optional whitespace/sign, `0x` hex, leading
/// `0` octal, else decimal.
fn strtol(mut s: *const u8, end: *mut *mut u8) -> i32 {
    unsafe {
        while *s == b' ' || (*s >= 9 && *s <= 13) {
            s = s.add(1);
        }
        let mut neg = false;
        if *s == b'-' || *s == b'+' {
            neg = *s == b'-';
            s = s.add(1);
        }
        let mut base = 10u32;
        if *s == b'0' {
            s = s.add(1);
            if *s == b'x' || *s == b'X' {
                base = 16;
                s = s.add(1);
            } else {
                base = 8;
            }
        }
        let mut value: u32 = 0;
        loop {
            let c = *s;
            let digit = match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a' + 10) as u32,
                b'A'..=b'F' => (c - b'A' + 10) as u32,
                _ => break,
            };
            if digit >= base {
                break;
            }
            value = value.wrapping_mul(base).wrapping_add(digit);
            s = s.add(1);
        }
        if !end.is_null() {
            *end = s as *mut u8;
        }
        if neg {
            (value as i32).wrapping_neg()
        } else {
            value as i32
        }
    }
}

// ---- device transfer shims ---------------------------------------------

/// `meme_jv_read`.
extern "C" fn meme_jv_read(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe { acJvRead(addr, buf, size) }
}

/// `meme_jv_write`.
extern "C" fn meme_jv_write(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe { acJvWrite(addr, buf, size) }
}

/// `meme_ram_done`: acram completion callback.
extern "C" fn meme_ram_done(_ram: *mut AcRamData, arg: *mut c_void, result: i32) {
    unsafe {
        if !arg.is_null() {
            let arg = arg as *mut MemeRam;
            let thid = (*arg).mr_thid;
            (*arg).mr_thid = 0;
            (*arg).mr_result = result;
            if thid != 0 {
                WakeupThread(thid);
            }
        }
    }
}

/// `meme_ram_read`.
extern "C" fn meme_ram_read(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut mram_data = MemeRam {
            mr_ram: core::mem::zeroed(),
            mr_thid: GetThreadId(),
            mr_result: 0,
        };
        let ret = acRamSetup(
            &mut mram_data.mr_ram as *mut AcRamData as *mut c_void,
            meme_ram_done as *mut c_void,
            &mut mram_data as *mut MemeRam as *mut c_void,
            1_000_000,
        );
        let ret_v1 = acRamRead(ret, addr, buf, size);
        if ret_v1 < 0 {
            return ret_v1;
        }
        let thid = GetThreadId();
        while thid == mram_data.mr_thid {
            SleepThread();
        }
        mram_data.mr_result
    }
}

/// `meme_ram_write`.
extern "C" fn meme_ram_write(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut mram_data = MemeRam {
            mr_ram: core::mem::zeroed(),
            mr_thid: GetThreadId(),
            mr_result: 0,
        };
        let ret_v1 = acRamWrite(
            acRamSetup(
                &mut mram_data.mr_ram as *mut AcRamData as *mut c_void,
                meme_ram_done as *mut c_void,
                &mut mram_data as *mut MemeRam as *mut c_void,
                1_000_000,
            ),
            addr,
            buf,
            size,
        );
        if ret_v1 < 0 {
            return ret_v1;
        }
        let thid = GetThreadId();
        while thid == mram_data.mr_thid {
            SleepThread();
        }
        mram_data.mr_result
    }
}

/// `meme_sram_read`.
extern "C" fn meme_sram_read(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe { acSramRead(addr, buf, size) }
}

/// `meme_sram_write`.
extern "C" fn meme_sram_write(addr: AcMemAddr, buf: *mut c_void, size: i32) -> i32 {
    unsafe { acSramWrite(addr, buf, size) }
}

/// `meme_xfer_eetodev`: EE memory -> device.
unsafe fn meme_xfer_eetodev(
    memec_p: *mut MemeSoftc,
    mvec: AcMemVecT,
    xfer: MemeXfer,
) -> i32 {
    let mut v5 = 0;
    let mut mv_size = (*mvec).mv_size as i32;
    let buf = (*memec_p).buf;
    let mut dst = (*mvec).mv_dst & 0xFFFF_FFE;
    let mut src = (*mvec).mv_src & 0xFFFF_FFE;
    let mut mem_data: AcMemData = core::mem::zeroed();
    acMemSetup(&mut mem_data as *mut AcMemData as *mut c_void, buf, (*memec_p).size);
    let mut v11 = 0;
    while mv_size > 0 {
        let v10 = acMemReceive(&mut mem_data as *mut AcMemData as *mut c_void, src, mv_size);
        v5 = v10;
        v11 = v10;
        if v10 <= 0 {
            break;
        }
        v5 = xfer(dst, buf, v10);
        src = src.wrapping_add(v11 as u32);
        if v5 <= 0 {
            break;
        }
        mv_size -= v11;
        dst = dst.wrapping_add(v11 as u32);
    }
    (*mvec).mv_result = (*mvec).mv_size as i32 - mv_size;
    v5
}

/// `meme_xfer_ioptodev`: IOP memory -> device.
unsafe fn meme_xfer_ioptodev(
    _memec: *mut MemeSoftc,
    mvec: AcMemVecT,
    xfer: MemeXfer,
) -> i32 {
    let mut ret = 0;
    let mut mv_size = (*mvec).mv_size as i32;
    let mut dst = (*mvec).mv_dst & 0xFFFF_FFE;
    let mut src = ((*mvec).mv_src & 0xFFFF_FFE) as *mut u8;
    let mut v9;
    while mv_size > 0 {
        v9 = 0x20000;
        if mv_size <= 0x20000 {
            v9 = mv_size;
        }
        ret = xfer(dst, src as *mut c_void, v9);
        dst = dst.wrapping_add(v9 as u32);
        if ret <= 0 {
            break;
        }
        mv_size -= v9;
        src = src.add(v9 as usize);
    }
    (*mvec).mv_result = (*mvec).mv_size as i32 - mv_size;
    ret
}

/// `meme_op_xfer`: transfer RPC handler.
extern "C" fn meme_op_xfer(
    memec_p: *mut MemeSoftc,
    rpl: *mut AcMemsifReply,
    arg: *const c_void,
    _size: i32,
) -> i32 {
    unsafe {
        let argt = arg as *const AcMemsifXfer;
        let mut addr = (*argt).mvec;
        let v36 = (*argt).item as i32;
        let mut mem_data: AcMemData = core::mem::zeroed();
        acMemSetup(&mut mem_data as *mut AcMemData as *mut c_void, (*memec_p).mvec.as_mut_ptr() as *mut c_void, 256);
        (*rpl).error = 0;
        let mut ret = 0;
        let mut v37 = v36;
        let v40: u32 = 0xFFFF_FFE;
        let mut v5 = v37;
        while v37 > 0 {
            let v6 = acMemReceive(&mut mem_data as *mut AcMemData as *mut c_void, addr as AcMemEEaddr, 16 * v5);
            ret = v6;
            if v6 < 0 {
                break;
            }
            let mut pos_v35 = 0;
            let buf_vectors = v6 >> 4;
            while pos_v35 < buf_vectors {
                let mvec = (*memec_p).mvec.as_mut_ptr().add(pos_v35 as usize);
                let v8 = (*mvec).mv_src & 0xF000_0000;
                let xfer_src: Option<MemeXfer> = if v8 == 0x5000_0000 {
                    Some(meme_sram_read)
                } else if v8 > 0x5000_0000 {
                    if v8 == 0x6000_0000 {
                        Some(meme_jv_read)
                    } else {
                        None
                    }
                } else if v8 == 0x4000_0000 {
                    Some(meme_ram_read)
                } else {
                    None
                };
                let v10 = (*mvec).mv_dst & 0xF000_0000;
                let xfer_dst: Option<MemeXfer> = if v10 == 0x5000_0000 {
                    Some(meme_sram_write)
                } else if v10 > 0x5000_0000 {
                    if v10 == 0x6000_0000 {
                        Some(meme_jv_write)
                    } else {
                        None
                    }
                } else if v10 == 0x4000_0000 {
                    Some(meme_ram_write)
                } else {
                    None
                };
                ret = 0;
                match xfer_src {
                    Some(_) => {
                        if xfer_dst.is_some() {
                            (*mvec).mv_result = -134;
                            ret = -134;
                        }
                    }
                    None => {
                        if xfer_dst.is_none() {
                            (*mvec).mv_result = -134;
                            ret = -134;
                        }
                    }
                }
                if ret >= 0 {
                    if (*mvec).mv_size == 0 {
                        (*mvec).mv_result = 0;
                    } else if let Some(xfer_src) = xfer_src {
                        let mv_dst = (*mvec).mv_dst;
                        let mut v14 = 0;
                        if (mv_dst & 1) != 0 {
                            let mut dst = (mv_dst & v40) as *mut u8;
                            let mut mv_size = (*mvec).mv_size as i32;
                            let mut src = (*mvec).mv_src & v40;
                            let mut ret_v14 = 0i32;
                            while mv_size > 0 {
                                ret_v14 = 0x20000;
                                if mv_size <= 0x20000 {
                                    ret_v14 = mv_size;
                                }
                                v14 = xfer_src(src, dst as *mut c_void, ret_v14);
                                dst = dst.add(ret_v14 as usize);
                                if v14 <= 0 {
                                    break;
                                }
                                mv_size -= ret_v14;
                                src = src.wrapping_add(ret_v14 as u32);
                            }
                            ret = v14;
                            (*mvec).mv_result = (*mvec).mv_size as i32 - mv_size;
                        } else {
                            let mut dst_v15 = mv_dst & v40;
                            let mut src_v16 = (*mvec).mv_src & v40;
                            let mut pos = 0usize;
                            let buf = (*memec_p).buf as *mut u8;
                            let bsize = (((*memec_p).size / 2) as u32 & 0xFFFF_FFFC) as usize;
                            let mut mem_data_v29: [AcMemData; 2] = core::mem::zeroed();
                            acMemSetup(
                                mem_data_v29.as_mut_ptr() as *mut c_void,
                                buf as *mut c_void,
                                bsize as i32,
                            );
                            acMemSetup(
                                mem_data_v29.as_mut_ptr().add(1) as *mut c_void,
                                buf.add(bsize) as *mut c_void,
                                bsize as i32,
                            );
                            let mut v23 = (*mvec).mv_size as i32;
                            let mut v27 = 0i32;
                            ret = 0;
                            loop {
                                if v23 <= 0 {
                                    break;
                                }
                                let mut xlen = v23;
                                if (bsize as i32) < v23 {
                                    xlen = bsize as i32;
                                }
                                ret = xfer_src(src_v16, buf.add(pos) as *mut c_void, xlen);
                                if ret <= 0 {
                                    break;
                                }
                                let mut v25 = mem_data_v29.as_mut_ptr();
                                if pos == 0 {
                                    v25 = mem_data_v29.as_mut_ptr().add(1);
                                }
                                ret = acMemWait(v25 as *mut c_void, 100, 110);
                                if ret < 0 {
                                    break;
                                }
                                let mut size_v22 = mem_data_v29.as_mut_ptr();
                                if pos != 0 {
                                    size_v22 = mem_data_v29.as_mut_ptr().add(1);
                                }
                                v27 = acMemSend(size_v22 as *mut c_void, dst_v15, xlen, 10);
                                ret = v27;
                                if v27 <= 0 {
                                    break;
                                }
                                pos ^= bsize;
                                src_v16 = src_v16.wrapping_add(v27 as u32);
                                v23 -= v27;
                                dst_v15 = dst_v15.wrapping_add(v27 as u32);
                            }
                            let mut size_v24 = mem_data_v29.as_mut_ptr();
                            if pos == 0 {
                                size_v24 = mem_data_v29.as_mut_ptr().add(1);
                            }
                            acMemWait(size_v24 as *mut c_void, 100, 110);
                            (*mvec).mv_result = (*mvec).mv_size as i32 - v23;
                        }
                    } else if ((*mvec).mv_src & 1) != 0 {
                        ret = meme_xfer_ioptodev(memec_p, mvec, xfer_dst.unwrap());
                    } else {
                        ret = meme_xfer_eetodev(memec_p, mvec, xfer_dst.unwrap());
                    }
                }
                if ret < 0 {
                    break;
                }
                pos_v35 += 1;
            }
            if pos_v35 > 0 {
                let v29 = 16 * pos_v35;
                let reply = acMemSend(&mut mem_data as *mut AcMemData as *mut c_void, addr as AcMemEEaddr, 16 * pos_v35, 10);
                if reply < 0 {
                    if ret < 0 {
                        break;
                    }
                    ret = reply;
                } else {
                    addr = (addr as *mut u8).add(v29 as usize) as AcMemVecT;
                    v37 -= pos_v35;
                    acMemWait(&mut mem_data as *mut AcMemData as *mut c_void, 100, 110);
                }
            }
            if ret < 0 {
                break;
            }
            v5 = v37;
        }
        let mut v31 = ret;
        if v31 > 0 {
            v31 = 0;
        }
        (*rpl).error = v31;
        v36 - v37
    }
}

/// `meme_op_init`: buffer setup RPC handler.
extern "C" fn meme_op_init(
    memec_p: *mut MemeSoftc,
    _rpl: *mut AcMemsifReply,
    arg: *const c_void,
    _size: i32,
) -> i32 {
    unsafe {
        let argt = arg as *const AcMemsifInit;
        let v4 = (*argt).size as i32;
        if (*argt).start == 0 {
            let buf_v1 = (*memec_p).buf;
            (*memec_p).buf = core::ptr::null_mut();
            if !buf_v1.is_null() {
                FreeSysMemory(buf_v1);
            }
            return 0;
        }
        if v4 == 0 {
            if (*memec_p).buf.is_null() {
                return -6;
            }
            return (*memec_p).size;
        }
        let buf_v3 = AllocSysMemory(0, v4, core::ptr::null_mut());
        if buf_v3.is_null() {
            return -12;
        }
        let oldbuf = (*memec_p).buf;
        (*memec_p).buf = buf_v3;
        if !oldbuf.is_null() {
            FreeSysMemory(oldbuf);
        }
        (*memec_p).size = v4;
        v4
    }
}

/// `meme_request`: SIF RPC callback (`SifRpcFunc_t`).
extern "C" fn meme_request(fno: i32, data: *mut c_void, size: i32) -> *mut c_void {
    unsafe {
        let data = data as *mut MemeSoftc;
        (*data).status = 2;
        (*data).pkt.rpl.error = 0;
        let v5;
        if size != 16 {
            v5 = -122;
        } else {
            let fno = fno as u32;
            if fno >= 3 {
                v5 = -88;
            } else {
                match *ops_48().add(fno as usize) {
                    None => v5 = -88,
                    Some(op) => v5 = op(data, &mut (*data).pkt.rpl, data as *const c_void, 16),
                }
            }
        }
        if v5 < 0 {
            (*data).pkt.rpl.error = -v5;
        }
        (*data).pkt.rpl.result = v5;
        (*data).status = 1;
        data as *mut c_void
    }
}

/// `meme_thread`: RPC server loop.
extern "C" fn meme_thread(arg: *mut c_void) {
    unsafe {
        let argt = arg as *mut MemeSoftc;
        let thid = GetThreadId();
        let mut queue_data = SifRpcDataQueue::new();
        let mut serv_data = SifRpcServerData::new();
        sceSifSetRpcQueue(&mut queue_data, thid);
        sceSifRegisterRpc(
            &mut serv_data,
            0x7650_0001,
            meme_request,
            argt as *mut c_void,
            None,
            core::ptr::null_mut(),
            &mut queue_data,
        );
        (*argt).thid = thid;
        loop {
            let s = sceSifGetNextRequest(&mut queue_data);
            if !s.is_null() {
                sceSifExecRequest(s);
            } else {
                SleepThread();
                if thid != (*argt).thid {
                    ExitThread();
                }
            }
        }
    }
}

/// `iop_thread_t` layout used by `meme_thread_init` (thbase.h).
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `meme_thread_init`.
fn meme_thread_init(memec_p: *mut MemeSoftc, prio: i32) -> i32 {
    let mut param = IopThread {
        attr: 0x200_0000,
        option: 0,
        thread: meme_thread as *const c_void,
        stacksize: 4096,
        priority: prio as u32,
    };
    let th = unsafe { CreateThread(&mut param as *mut IopThread as *mut c_void) };
    if th > 0 {
        unsafe {
            StartThread(th, memec_p as *mut c_void);
        }
    }
    th
}

/// `acMemeModuleStatus` (export 6).
#[no_mangle]
pub extern "C" fn acMemeModuleStatus() -> i32 {
    unsafe { (*memec()).status }
}

/// `acMemeModuleStart` (export 5).
#[no_mangle]
pub extern "C" fn acMemeModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        if acMemeModuleStatus() != 0 {
            return -16;
        }
        let mut index = 1;
        let mut prio = 84;
        let mut v8 = argv.add(1);
        while index < argc {
            let opt = *v8;
            if *opt == b'-' {
                let v10 = *opt.add(1);
                let opt_v7 = opt.add(2);
                if v10 == b'p' {
                    let mut next: *mut u8 = core::ptr::null_mut();
                    let value = strtol(opt_v7, &mut next);
                    if next != opt_v7 {
                        prio = value;
                    }
                }
            }
            index += 1;
            v8 = v8.add(1);
        }
        let mc = memec();
        memset(
            mc as *mut u8,
            0,
            core::mem::size_of::<MemeSoftc>(),
        );
        let ret = meme_thread_init(mc, prio);
        let mut v14 = -6;
        if ret > 0 {
            v14 = 0;
            (*mc).thid = ret;
            (*mc).buf = core::ptr::null_mut();
            (*mc).size = 0;
            (*mc).status = 1;
        }
        v14
    }
}

/// `acMemeModuleStop` (export 7).
#[no_mangle]
pub extern "C" fn acMemeModuleStop() -> i32 {
    unsafe {
        if acMemeModuleStatus() == 0 {
            return 0;
        }
        let mc = memec();
        let thid = (*mc).thid;
        if (*mc).thid > 0 {
            (*mc).thid = 0;
            WakeupThread(thid);
            DelayThread(1000);
            let mut ret = 0;
            let mut retry = 9;
            while retry >= 0 {
                ret = DeleteThread(thid);
                if ret == 0 {
                    break;
                }
                DelayThread(1_000_000);
                retry -= 1;
            }
            if retry < 0 {
                printf(b"acmeme:thread:term: TIMEDOUT %d\n\0".as_ptr(), ret);
            }
        }
        let buf = (*mc).buf;
        (*mc).size = 0;
        (*mc).buf = core::ptr::null_mut();
        if !buf.is_null() {
            FreeSysMemory(buf);
        }
        (*mc).status = 0;
        0
    }
}

/// `acMemeModuleRestart` (export 4).
#[no_mangle]
pub extern "C" fn acMemeModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

// ---- entry ------------------------------------------------------------

extern "C" {
    /// `acmeme` v1.1 export table (defined in asm below).
    static _exp_acmeme: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_acmeme))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acMemeEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acMemeModuleStart(argc, argv);
    if ret < 0 {
        return ret;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return -16;
        }
    }
    MODULE_RESIDENT_END
}

// acmeme v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_acmeme\n",
    "_exp_acmeme:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acmeme\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word acMemeModuleRestart\n",
    ".word acMemeModuleStart\n",
    ".word acMemeModuleStatus\n",
    ".word acMemeModuleStop\n",
    ".word 0\n",
);
