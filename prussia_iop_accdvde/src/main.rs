//! `CD/DVD_Compatible/EE` IOP module (ps2sdk `iop/arcade/accdvde`
//! port, v1.1): EE-side RPC server (`0x76500002`) for the arcade CD/DVD
//! stack. Receives `ac_cdvdsif_*` request blocks and dispatches them to
//! the cdc interface exported by accdvd, moving data through acmem /
//! acram when the EE buffers need a bounce. Exports (`accdvde` v1.1):
//! `_start` (0), `_retonly` (1-3).
//!
//! Transliteration of `accdvde-entry.c` and `cde.c` (AFL 2.0, ps2dev).
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `memset`/`strtol` are local helpers; the `Cde_ops` table
//! is indexed behind a non-inlined accessor (srxfixup IRX1).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateThread, CpuResumeIntr, CpuSuspendIntr, DelayThread, DeleteThread, ExitThread,
    GetThreadId, RegisterLibraryEntries, SleepThread, StartThread, WakeupThread,
};
use prussia_iop_rt::imports::{
    acMemReceive, acMemSend, acMemSetup, acMemWait, acRamSetup, acRamWrite, cdc_error,
    cdc_getfno, cdc_getpos, cdc_inits, cdc_lookup, cdc_medium, cdc_module_start,
    cdc_module_status, cdc_module_stop, cdc_pause, cdc_pauses, cdc_read, cdc_reads,
    cdc_readtoc, cdc_ready, cdc_resumes, cdc_seek, cdc_seeks, cdc_standby, cdc_stat, cdc_starts, cdc_stats,
    cdc_stop, cdc_stops, cdc_sync, cdc_tray, CdClock, CdRMode, CdlFile, IrxExportTable,
    sceCdReadClock, SifRpcDataQueue, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("CD/DVD_Compatible/EE", 1, 1);

/// `acMemEEaddr`.
type AcMemEEaddr = u32;
/// `acRamAddr`.
type AcRamAddr = u32;

/// `memset`.
unsafe fn memset(dst: *mut u8, value: u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = value;
        i += 1;
    }
}

/// Minimal base-0 `strtol`.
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

// ---- wire structures (accdvde_internal.h) ------------------------------

/// `struct ac_cdvdsif_reply`.
#[repr(C)]
pub struct AcCdvdsifReply {
    error: i32,
    result: i32,
    padding: [u32; 2],
}

/// `struct ac_cdvdsif_ready`.
#[repr(C)]
struct AcCdvdsifReady {
    mode: i32,
    padding: [u32; 3],
}

/// `struct ac_cdvdsif_init`.
#[repr(C)]
struct AcCdvdsifInit {
    mode: i32,
    padding: [u32; 3],
}

/// `struct ac_cdvdsif_read`.
#[repr(C)]
struct AcCdvdsifRead {
    lsn: u32,
    sectors: u32,
    buf: *mut c_void,
    rmode: CdRMode,
}

/// `struct ac_cdvdsif_readtoc`.
#[repr(C)]
struct AcCdvdsifReadtoc {
    toc: *mut u8,
    size: u32,
    padding: [u32; 2],
}

/// `struct ac_cdvdsif_sync`.
#[repr(C)]
struct AcCdvdsifSync {
    mode: i32,
    padding: [u32; 3],
}

/// `struct ac_cdvdsif_sync_rpl`.
#[repr(C)]
struct AcCdvdsifSyncRpl {
    error: i32,
    result: i32,
    fno: i32,
    rpos: u32,
}

/// `struct ac_cdvdsif_lookup`.
#[repr(C)]
struct AcCdvdsifLookup {
    name: *mut u8,
    namlen: i32,
    padding: [u32; 2],
}

/// `struct ac_cdvdsif_lookup_rpl`.
#[repr(C)]
struct AcCdvdsifLookupRpl {
    error: i32,
    result: i32,
    padding: [u32; 2],
    file: CdlFile,
}

/// `struct ac_cdvdsif_seek`.
#[repr(C)]
struct AcCdvdsifSeek {
    lsn: u32,
    padding: [u32; 3],
}

/// `struct ac_cdvdsif_tray`.
#[repr(C)]
struct AcCdvdsifTray {
    mode: i32,
    padding: u32,
    traycnt: *mut u32,
    padding2: u32,
}

/// `struct ac_cdvdsif_tray_rpl`.
#[repr(C)]
struct AcCdvdsifTrayRpl {
    error: i32,
    result: i32,
    traycnt: *mut u32,
    status: u32,
}

/// `struct ac_cdvdsif_inits`.
#[repr(C)]
struct AcCdvdsifInits {
    size: u32,
    bsize: u32,
    buf: *mut u8,
    padding: u32,
}

/// `struct ac_cdvdsif_reads`.
#[repr(C)]
struct AcCdvdsifReads {
    mode: u32,
    sectors: u32,
    buf: *mut u32,
    err: *mut u32,
}

/// `struct ac_cdvdsif_reads_rpl`.
#[repr(C)]
struct AcCdvdsifReadsRpl {
    error: i32,
    result: u32,
    buf: *mut u32,
    err: *mut u32,
}

/// `struct ac_cdvdsif_seeks`.
#[repr(C)]
struct AcCdvdsifSeeks {
    lsn: u32,
    padding: [u32; 3],
}

/// `struct ac_cdvdsif_starts`.
#[repr(C)]
struct AcCdvdsifStarts {
    lsn: u32,
    padding: [u32; 2],
    rmode: CdRMode,
}

/// `struct ac_cdvdsif_readrtc_rpl`.
#[repr(C)]
struct AcCdvdsifReadrtcRpl {
    error: i32,
    result: u32,
    rtc: CdClock,
}

/// `struct ac_mem` (`acMemData`).
#[repr(C)]
#[derive(Clone, Copy)]
struct AcMemData {
    m_buf: *mut c_void,
    m_size: u32,
    m_id: u32,
    m_attr: u32,
}

/// `struct ac_queue`.
#[repr(C)]
struct AcQueue {
    q_prev: *mut AcQueue,
    q_next: *mut AcQueue,
}

/// `struct ac_ram` (`acRamData`).
#[repr(C)]
struct AcRamData {
    r_chain: AcQueue,
    r_done: Option<*mut c_void>,
    r_arg: *mut c_void,
    r_buf: *mut c_void,
    r_count: u32,
    r_addr: u32,
    r_tmout: i32,
}

/// `struct cde_softc`.
#[repr(C)]
struct CdeSoftc {
    cal: [u8; 16],
    rpl: [u8; 48],
    thid: i32,
    fno: i32,
    padding: u32,
    st_index: i32,
    st_mem: [AcMemData; 2],
    rd_mem: AcMemData,
}

impl CdeSoftc {
    const fn zeroed() -> Self {
        Self {
            cal: [0; 16],
            rpl: [0; 48],
            thid: 0,
            fno: 0,
            padding: 0,
            st_index: 0,
            st_mem: [
                AcMemData {
                    m_buf: core::ptr::null_mut(),
                    m_size: 0,
                    m_id: 0,
                    m_attr: 0,
                },
                AcMemData {
                    m_buf: core::ptr::null_mut(),
                    m_size: 0,
                    m_id: 0,
                    m_attr: 0,
                },
            ],
            rd_mem: AcMemData {
                m_buf: core::ptr::null_mut(),
                m_size: 0,
                m_id: 0,
                m_attr: 0,
            },
        }
    }
}

static mut CDEC: CdeSoftc = CdeSoftc::zeroed();

#[inline(never)]
fn cdec() -> *mut CdeSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(CDEC))
}

/// `cde_ops_t`.
type CdeOps = extern "C" fn(arg: *mut c_void) -> i32;

static mut CDE_OPS: [Option<CdeOps>; 27] = [
    None,
    None,
    Some(cde_op_ready),
    Some(cde_op_type),
    Some(cde_op_error),
    Some(cde_op_getpos),
    Some(cde_op_readtoc),
    Some(cde_op_init),
    Some(cde_op_pause),
    Some(cde_op_read),
    Some(cde_op_readi),
    Some(cde_op_sync),
    Some(cde_op_lookup),
    Some(cde_op_seek),
    Some(cde_op_standby),
    Some(cde_op_stat),
    Some(cde_op_stop),
    Some(cde_op_tray),
    Some(cde_op_inits),
    Some(cde_op_reads),
    Some(cde_op_seeks),
    Some(cde_op_starts),
    Some(cde_op_stats),
    Some(cde_op_stops),
    Some(cde_op_pauses),
    Some(cde_op_resumes),
    Some(cde_op_readrtc),
];

#[inline(never)]
fn cde_ops() -> *mut Option<CdeOps> {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(CDE_OPS) as *mut Option<CdeOps> })
}

// ---- RPC operation handlers -------------------------------------------

extern "C" fn cde_op_ready(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifReady;
        let argr = arg as *mut AcCdvdsifReply;
        (*argr).result = cdc_ready((*argt).mode);
        1
    }
}

extern "C" fn cde_op_type(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        (*argr).result = cdc_medium();
        1
    }
}

extern "C" fn cde_op_error(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        (*argr).result = cdc_error();
        1
    }
}

extern "C" fn cde_op_getpos(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        (*argr).result = cdc_getpos();
        0
    }
}

extern "C" fn cde_op_init(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifInit;
        let argr = arg as *mut AcCdvdsifReply;
        let mode = (*argt).mode;
        let ret;
        if mode < 0 {
            ret = 0;
        } else if mode < 2 {
            if cdc_module_status() > 0 {
                cdc_module_stop();
            }
            let ret_v2 = cdc_module_start(0, core::ptr::null_mut());
            if ret_v2 >= 0 {
                ret = 1;
                if mode == 0 {
                    cdc_ready(0);
                }
            } else {
                prussia_iop_rt::imports::printf(b"cde:init: START error %d\n\0".as_ptr(), ret_v2);
                ret = 0;
            }
        } else {
            ret = (mode == 5 && cdc_module_stop() >= 0) as i32;
        }
        (*argr).result = ret;
        ret
    }
}

extern "C" fn cde_op_pause(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_pause(core::ptr::null_mut());
        (*argr).result = result;
        result
    }
}

/// `cde_read_xfer`: bounce EE-bound reads through acmem.
extern "C" fn cde_read_xfer(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32 {
    unsafe {
        if dir == 0 {
            return len;
        }
        if acMemWait(&mut (*cdec()).rd_mem as *mut AcMemData as *mut c_void, 100, 120) < 0 {
            return -116;
        }
        acMemSetup(&mut (*cdec()).rd_mem as *mut AcMemData as *mut c_void, src, len);
        acMemSend(&mut (*cdec()).rd_mem as *mut AcMemData as *mut c_void, dst as AcMemEEaddr, len, 10)
    }
}

extern "C" fn cde_op_read(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifRead;
        let argr = arg as *mut AcCdvdsifReply;
        acMemSetup(&mut (*cdec()).rd_mem as *mut AcMemData as *mut c_void, core::ptr::null_mut(), 0);
        let result = cdc_read(
            (*argt).lsn,
            (*argt).buf,
            (*argt).sectors as i32,
            &(*argt).rmode,
            cde_read_xfer as *mut c_void,
            core::ptr::null_mut(),
        );
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_readtoc(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifReadtoc;
        let argr = arg as *mut AcCdvdsifReply;
        acMemSetup(&mut (*cdec()).rd_mem as *mut AcMemData as *mut c_void, core::ptr::null_mut(), 0);
        let result = cdc_readtoc((*argt).toc, cde_read_xfer as *mut c_void);
        (*argr).result = result;
        result
    }
}

/// `cde_read_acram_cb`: acram completion.
extern "C" fn cde_read_acram_cb(_ram: *mut c_void, arg: *mut c_void, _result: i32) {
    unsafe {
        let thid = *(arg as *mut i32);
        *(arg as *mut i32) = 0;
        if thid != 0 {
            WakeupThread(thid);
        }
    }
}

/// `cde_read_acram`: bounce reads through arcade RAM.
extern "C" fn cde_read_acram(dst: *mut c_void, src: *mut c_void, len: i32, _dir: i32) -> i32 {
    unsafe {
        let mut thid = GetThreadId();
        let mut ram_data: AcRamData = core::mem::zeroed();
        let v7 = acRamSetup(
            &mut ram_data as *mut AcRamData as *mut c_void,
            cde_read_acram_cb as *mut c_void,
            &mut thid as *mut i32 as *mut c_void,
            0,
        );
        let ret = acRamWrite(v7, dst as AcRamAddr, src, len);
        if ret < 0 {
            return ret;
        }
        while thid != 0 {
            SleepThread();
        }
        ret
    }
}

extern "C" fn cde_op_readi(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifRead;
        let argr = arg as *mut AcCdvdsifReply;
        let mut flg = 0;
        let mut v2 = (*argt).buf as u32;
        if (v2 & 0xF000_0001) == 0x4000_0000 {
            v2 &= 0xFFFF_FFE;
            flg = 1;
        }
        let result = cdc_read(
            (*argt).lsn,
            v2 as *mut c_void,
            (*argt).sectors as i32,
            &(*argt).rmode,
            if flg != 0 {
                cde_read_acram as *mut c_void
            } else {
                core::ptr::null_mut()
            },
            core::ptr::null_mut(),
        );
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_sync(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifSync;
        let argr = arg as *mut AcCdvdsifSyncRpl;
        let mode = (*argt).mode;
        (*argr).fno = cdc_getfno();
        let v3 = cdc_sync(mode);
        (*argr).result = v3;
        if mode < 0 && v3 != 0 {
            (*argr).rpos = cdc_getpos() as u32;
        } else {
            (*argr).rpos = 0;
        }
        0
    }
}

/// `cde_lookup_xfer`: pull the name from EE memory.
extern "C" fn cde_lookup_xfer(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32 {
    unsafe {
        if dir == 0 {
            return len;
        }
        let mut mem_data: AcMemData = core::mem::zeroed();
        acMemSetup(&mut mem_data as *mut AcMemData as *mut c_void, dst, len);
        acMemReceive(&mut mem_data as *mut AcMemData as *mut c_void, src as AcMemEEaddr, len)
    }
}

extern "C" fn cde_op_lookup(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifLookup;
        let argr = arg as *mut AcCdvdsifLookupRpl;
        let result = cdc_lookup(
            &mut (*argr).file as *mut CdlFile as *mut c_void,
            (*argt).name,
            (*argt).namlen,
            cde_lookup_xfer as *mut c_void,
        );
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_seek(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifSeek;
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_seek((*argt).lsn, core::ptr::null_mut());
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_standby(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_standby(core::ptr::null_mut());
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_stat(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        (*argr).result = cdc_stat();
        1
    }
}

extern "C" fn cde_op_stop(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_stop(core::ptr::null_mut());
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_tray(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifTray;
        let argr = arg as *mut AcCdvdsifTrayRpl;
        let result = cdc_tray((*argt).mode, &mut (*argr).status as *mut u32);
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_inits(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifInits;
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_inits((*argt).buf as *mut c_void, (*argt).size, (*argt).bsize);
        (*argr).result = result;
        result
    }
}

/// `cde_reads_xfer`: bounce streamed reads through the two acmem banks.
extern "C" fn cde_reads_xfer(dst: *mut c_void, src: *mut c_void, len: i32, dir: i32) -> i32 {
    unsafe {
        if dir == 0 {
            let mut index_v3 = (*cdec()).st_index - 1;
            if (*cdec()).st_index - 1 < 0 {
                index_v3 = 1;
            }
            if acMemWait(
                &mut (*cdec()).st_mem[index_v3 as usize] as *mut AcMemData as *mut c_void,
                100,
                120,
            ) < 0
            {
                return -116;
            }
            return 9;
        }
        let index = (*cdec()).st_index;
        let mem = &mut (*cdec()).st_mem[index as usize] as *mut AcMemData;
        if acMemWait(mem as *mut c_void, 100, 120) < 0 {
            return -116;
        }
        acMemSetup(mem as *mut c_void, src, len);
        let mut index_v2 = index + 1;
        if acMemSend(mem as *mut c_void, dst as AcMemEEaddr, len, 10) < 0 {
            return -116;
        }
        if index_v2 as u32 >= 2 {
            index_v2 = 0;
        }
        (*cdec()).st_index = index_v2;
        len
    }
}

extern "C" fn cde_op_reads(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifReads;
        let argr = arg as *mut AcCdvdsifReadsRpl;
        let result = cdc_reads(
            (*argt).buf as *mut c_void,
            (*argt).sectors as i32,
            (*argt).mode as i32,
            &mut (*argr).error as *mut i32,
            cde_reads_xfer as *mut c_void,
        );
        (*argr).result = result as u32;
        result
    }
}

extern "C" fn cde_op_seeks(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifSeeks;
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_seeks((*argt).lsn);
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_starts(arg: *mut c_void) -> i32 {
    unsafe {
        let argt = arg as *mut AcCdvdsifStarts;
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_starts((*argt).lsn, &(*argt).rmode);
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_stats(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_stats();
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_stops(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_stops();
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_pauses(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_pauses();
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_resumes(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReply;
        let result = cdc_resumes();
        (*argr).result = result;
        result
    }
}

extern "C" fn cde_op_readrtc(arg: *mut c_void) -> i32 {
    unsafe {
        let argr = arg as *mut AcCdvdsifReadrtcRpl;
        let result = sceCdReadClock(&mut (*argr).rtc);
        (*argr).result = result as u32;
        result
    }
}

// ---- RPC server --------------------------------------------------------

/// `cde_request`: RPC dispatch for `0x76500002`.
extern "C" fn cde_request(fno: i32, data: *mut c_void, size: i32) -> *mut c_void {
    unsafe {
        let data = data as *mut CdeSoftc;
        let rpl = (*data).rpl.as_mut_ptr() as *mut AcCdvdsifReply;
        if size != 16 {
            (*rpl).error = 33;
            (*rpl).result = -1;
            return rpl as *mut c_void;
        }
        let fno = fno as u32;
        if fno >= 27 {
            (*rpl).error = 16;
            (*rpl).result = -1;
            return rpl as *mut c_void;
        }
        let func = match *cde_ops().add(fno as usize) {
            Some(f) => f,
            None => {
                (*rpl).error = 16;
                (*rpl).result = -1;
                return rpl as *mut c_void;
            }
        };
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ret;
        if (*data).fno != 0 {
            ret = 1;
        } else {
            (*data).fno = fno as i32;
            ret = 0;
        }
        CpuResumeIntr(state);
        if ret != 0 {
            (*rpl).error = 19;
            (*rpl).result = -1;
            return rpl as *mut c_void;
        }
        (*rpl).error = core::ptr::read_unaligned((*data).cal.as_ptr() as *const u32) as i32;
        (*rpl).result = core::ptr::read_unaligned((*data).cal.as_ptr().add(4) as *const u32) as i32;
        (*rpl).padding[0] = core::ptr::read_unaligned((*data).cal.as_ptr().add(8) as *const u32);
        (*rpl).padding[1] = core::ptr::read_unaligned((*data).cal.as_ptr().add(12) as *const u32);
        let v11 = func(rpl as *mut c_void);
        if v11 >= 0 {
            if v11 != 0 {
                (*rpl).error = 0;
            } else {
                (*rpl).error = cdc_error();
            }
        }
        (*data).fno = 0;
        rpl as *mut c_void
    }
}

/// `cde_thread`: RPC server loop.
extern "C" fn cde_thread(arg: *mut c_void) {
    unsafe {
        let argt = arg as *mut CdeSoftc;
        let thid = GetThreadId();
        let mut queue_data = SifRpcDataQueue::new();
        let mut serv_data = SifRpcServerData::new();
        prussia_iop_rt::imports::sceSifSetRpcQueue(&mut queue_data, thid);
        prussia_iop_rt::imports::sceSifRegisterRpc(
            &mut serv_data,
            0x7650_0002,
            cde_request,
            argt as *mut c_void,
            None,
            core::ptr::null_mut(),
            &mut queue_data,
        );
        (*argt).thid = thid;
        loop {
            let s = prussia_iop_rt::imports::sceSifGetNextRequest(&mut queue_data);
            if !s.is_null() {
                prussia_iop_rt::imports::sceSifExecRequest(s);
            } else {
                SleepThread();
                if thid != (*argt).thid {
                    ExitThread();
                }
            }
        }
    }
}

/// `cde_term_thread`.
fn cde_term_thread(cdec: *mut CdeSoftc) {
    unsafe {
        let thid = (*cdec).thid;
        if thid > 0 {
            (*cdec).thid = 0;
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
                prussia_iop_rt::imports::printf(
                    b"accdvde:term_thread: TIMEDOUT %d\n\0".as_ptr(),
                    ret,
                );
            }
        }
    }
}

/// `iop_thread_t` layout.
#[repr(C)]
struct IopThread {
    attr: u32,
    option: u32,
    thread: *const c_void,
    stacksize: u32,
    priority: u32,
}

/// `cde_init_thread`.
fn cde_init_thread(cdec: *mut CdeSoftc, prio: i32) -> i32 {
    let mut param = IopThread {
        attr: 0x200_0000,
        option: 0,
        thread: cde_thread as *const c_void,
        stacksize: 4096,
        priority: prio as u32,
    };
    let th = unsafe { CreateThread(&mut param as *mut IopThread as *mut c_void) };
    if th > 0 {
        unsafe {
            StartThread(th, cdec as *mut c_void);
        }
    }
    th
}

// ---- module lifecycle --------------------------------------------------

/// `acCdvdeModuleStatus`.
#[no_mangle]
pub extern "C" fn acCdvdeModuleStatus() -> i32 {
    unsafe {
        let cdec = cdec();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let ret;
        if (*cdec).fno != 0 {
            ret = 2;
        } else {
            ret = (if (*cdec).thid != 0 { 1 } else { 0 }) as i32;
        }
        CpuResumeIntr(state);
        ret
    }
}

/// `acCdvdeModuleStart`.
#[no_mangle]
pub extern "C" fn acCdvdeModuleStart(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        if acCdvdeModuleStatus() != 0 {
            return -16;
        }
        let mut index = 1;
        let mut prio = 80;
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
        let cdec = cdec();
        memset(cdec as *mut u8, 0, core::mem::size_of::<CdeSoftc>());
        let inited = cde_init_thread(cdec, prio);
        if inited <= 0 {
            return -6;
        }
        0
    }
}

/// `acCdvdeModuleStop`.
#[no_mangle]
pub extern "C" fn acCdvdeModuleStop() -> i32 {
    if acCdvdeModuleStatus() != 0 {
        cde_term_thread(unsafe { cdec() });
    }
    0
}

/// `acCdvdeModuleRestart`.
#[no_mangle]
pub extern "C" fn acCdvdeModuleRestart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

// ---- entry -------------------------------------------------------------

extern "C" {
    /// `accdvde` v1.1 export table (defined in asm below).
    static _exp_accdvde: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_accdvde))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int acCdvdeEntry(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    let ret = acCdvdeModuleStart(argc, argv);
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

// accdvde v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_accdvde\n",
    "_exp_accdvde:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"accdvde\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);
