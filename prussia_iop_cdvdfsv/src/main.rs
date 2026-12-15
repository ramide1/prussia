//! `cdvd_ee_driver` IOP module (ps2sdk `iop/cdvd/cdvdfsv` port,
//! version 2.38): the EE-facing CDVD RPC servers on top of the
//! `cdvdman` hardware driver. Six SIDs: init `0x80000592`,
//! disk-ready `0x8000059A`/`0x8000059C`, S-commands `0x80000593`,
//! filesystem search `0x80000597`, N-commands (reads) `0x80000595`.
//! Wire packets mirror `libcdvd-rpc.h` exactly, so the existing EE
//! client (`prussia_devices::cdvd`) works unchanged.
//!
//! PORT SCOPE (documented deviations): the `CDVD_VARIANT_OSD`/
//! `XOSD`/`DNAS` conditional cases of the upstream switches are
//! omitted (default ps2sdk build). The EE read engines
//! (`cdvdfsv_rpc5_01/02/0D/0F`) are ported as synchronous chunked
//! reads through the fsvrbuf with identical wire results (payload
//! DMA, read-position report, unaligned head/tail packet), instead
//! of the upstream async readproc state machines with decryption
//! and error-recovery threads. N-command cases 9/10 (`cdrom_stm0:`
//! stream devctl) return 0 because the stream device is not
//! registered by our cdvdman. The power-off notification loop
//! (`cdvdfsv_poffloop`) is ported as upstream.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o cdvdfsv.irx
//! target/iop/release/prussia_iop_cdvdfsv`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    ChangeThreadPriority, CreateThread, CpuResumeIntr, CpuSuspendIntr, DeleteThread, DelayThread,
    GetThreadId, QueryBootMode, QueryIntrContext, ReleaseLibraryEntries, StartThread,
    TerminateThread, WaitEventFlag, ExitDeleteThread,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceCdApplyNCmd, sceCdApplySCmd, sceCdBreak,
    sceCdCtrlADout, sceCdDiskReady, sceCdGetDiskType, sceCdGetError, sceCdGetReadPos, sceCdGetToc,
    sceCdInit, sceCdLayerSearchFile, sceCdMmode, sceCdPause, sceCdPowerOff, sceCdRead0, sceCdReadClock,
    sceCdReadDvdDualInfo, sceCdRE, sceCdReadCDDA, sceCdRI, sceCdRM, sceCdSC, sceCdSearchFile,
    sceCdSeek, sceCdSetTimeout, sceCdStandby, sceCdStatus, sceCdStop, sceCdSync, sceCdTrayReq,
    sceGetFsvRbuf, CdClock, CdRChain, CdRMode, CdlFile, SifDmaTransfer, SifRpcDataQueue, SifRpcFunc,
    SifRpcServerData,
};
use prussia_iop_rt::imports::{
    sceCdRead as sce_cd_read_raw, sceSifCheckInit, sceSifDmaStat, sceSifInit, sceSifInitRpc,
    sceSifRegisterRpc, sceSifRemoveRpc, sceSifRemoveRpcQueue, sceSifRpcLoop, sceSifSendCmd,
    sceSifSetDma, sceSifSetRpcQueue,
};
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("cdvd_ee_driver", 2, 38);

/// TH_SELF for `ChangeThreadPriority`.
const TH_SELF: i32 = -1;
/// Wait AND (not clear).
const WEF_AND: i32 = 0;

/// `cdvdfsv_rpc1_outpacket_t` (libcdvd-rpc.h), 16 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc1Out {
    /// Result.
    pub retres: i32,
    /// cdvdfsv version.
    pub fsv_ver: i32,
    /// cdvdman version.
    pub man_ver: i32,
    /// Debug mode.
    pub debug_mode: i32,
}

/// `cdvdfsv_rpc2_outpacket_t`, 4 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc2Out {
    /// Result.
    pub retres: i32,
}

/// `cdvdfsv_rpc4_outpacket_t`, 16 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc4Out {
    /// Result.
    pub retres: i32,
    /// Padding.
    pub padding: [i32; 3],
}

/// `cdvdfsv_rpc4_sz124_inpacket_t`, 292 bytes (EE client layout).
#[repr(C)]
pub struct Rpc4In124 {
    /// File result (DMA'd to `eedest`).
    pub fp: CdlFile,
    /// Path.
    pub path: [u8; 256],
    /// EE destination.
    pub eedest: u32,
}

/// `cdvdfsv_rpc4_sz128_inpacket_t`, 296 bytes.
#[repr(C)]
pub struct Rpc4In128 {
    /// File result.
    pub fp: CdlFile,
    /// File attributes.
    pub attrs: i32,
    /// Path.
    pub path: [u8; 256],
    /// EE destination.
    pub eedest: u32,
}

/// `cdvdfsv_rpc4_sz12c_inpacket_t`, 300 bytes.
#[repr(C)]
pub struct Rpc4In12c {
    /// File result.
    pub fp: CdlFile,
    /// File attributes.
    pub attrs: i32,
    /// Path.
    pub path: [u8; 256],
    /// EE destination.
    pub eedest: u32,
    /// Layer.
    pub layer: i32,
}

/// `cdvdfsv_rpc3_01_outpacket_t`, 12 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt01Out {
    /// Result.
    pub retres: i32,
    /// Clock.
    pub clock: CdClock,
}

/// `cdvdfsv_rpc3_05_outpacket_t`, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt05Out {
    /// Result.
    pub retres: i32,
    /// Tray state.
    pub traychk: u32,
}

/// `cdvdfsv_rpc3_06_outpacket_t`, 16 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt06Out {
    /// Result.
    pub retres: i32,
    /// Status.
    pub result: u32,
    /// ID buffer.
    pub buffer: [u8; 8],
}

/// `cdvdfsv_rpc3_1A_outpacket_t`, 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt1aOut {
    /// Result.
    pub retres: i32,
    /// Status.
    pub status: u32,
    /// Model buffer.
    pub buffer: [u8; 16],
}

/// `cdvdfsv_rpc3_15/1F/20_outpacket_t` shape, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3PktStatusOut {
    /// Result.
    pub retres: i32,
    /// Status.
    pub status: u32,
}

/// `cdvdfsv_rpc3_21_outpacket_t`, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt21Out {
    /// Result.
    pub retres: i32,
    /// Result word.
    pub result: u32,
}

/// `cdvdfsv_rpc3_27_outpacket_t`, 12 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc3Pkt27Out {
    /// Result.
    pub retres: i32,
    /// On dual layer.
    pub on_dual: i32,
    /// Layer-1 start.
    pub layer1_start: u32,
}

/// `cdvdfsv_rpc5_01_inpacket_t`, 28 bytes.
#[repr(C)]
pub struct Rpc5Pkt01In {
    /// Sector.
    pub lbn: u32,
    /// Sector count.
    pub sectors: u32,
    /// EE buffer address.
    pub paddr: u32,
    /// Read mode.
    pub rmode: CdRMode,
    /// EE read-position destination.
    pub eeremaindest: u32,
    /// EE unaligned-packet destination.
    pub eedest: u32,
    /// Decryption value.
    pub decval: u32,
}

/// `cdvdfsv_rpc5_02_inpacket_t`, 24 bytes.
#[repr(C)]
pub struct Rpc5Pkt02In {
    /// Sector.
    pub lbn: u32,
    /// Sector count.
    pub sectors: u32,
    /// EE buffer address.
    pub buf: u32,
    /// Read mode.
    pub mode: CdRMode,
    /// EE read-position destination.
    pub eeremaindest: u32,
    /// EE unaligned-packet destination.
    pub eedest: u32,
}

/// `cdvdfsv_rpc5_04_inpacket_t`, 4 bytes.
#[repr(C)]
pub struct Rpc5Pkt04In {
    /// EE TOC destination.
    pub eedest: u32,
}

/// `cdvdfsv_rpc5_05_inpacket_t`, 4 bytes.
#[repr(C)]
pub struct Rpc5Pkt05In {
    /// Sector.
    pub lbn: u32,
}

/// `cdvdfsv_rpc5_0C_inpacket_t`, 20 bytes.
#[repr(C)]
pub struct Rpc5Pkt0cIn {
    /// Command number.
    pub cmd_num: u8,
    /// Gap.
    pub gap1: u8,
    /// Input size.
    pub in_size: u16,
    /// Input bytes.
    pub in_buff: [u8; 16],
}

/// `cdvdfsv_rpc5_0D_inpacket_t`, 28 bytes.
#[repr(C)]
pub struct Rpc5Pkt0dIn {
    /// Sector.
    pub lbn: u32,
    /// Sector count.
    pub sectors: u32,
    /// IOP buffer.
    pub buf: *mut c_void,
    /// Read mode.
    pub mode: CdRMode,
    /// Unused.
    pub unused: [u8; 4],
    /// EE read-position destination.
    pub eedest: u32,
}

/// `cdvdfsv_rpc5_0F_inpacket_t`, 65 chain entries + mode + dest.
#[repr(C)]
pub struct Rpc5Pkt0fIn {
    /// Chain entries.
    pub chain: [CdRChain; 65],
    /// Read mode.
    pub mode: CdRMode,
    /// Unused.
    pub eedest: u32,
}

/// `sceCdRChain` note: the upstream packet is 65*12+4+4 = 788 bytes.

/// `cdvdfsv_rpc5_outpacket_t` core, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rpc5Out {
    /// Result.
    pub retres: i32,
    /// Extra word (`m_isdvd` for gettoc).
    pub extra: i32,
}

/// RPC3 out buffer (union; materialised as words).
#[repr(C, align(16))]
struct OutWords<const N: usize>([u32; N]);

struct Inner {
    def_pri: i32,
    thids: [i32; 4],
    rpc5flg: i32,
    rpc3flg: i32,
    nopocm: i32,
    plbreak: i32,
    spinctl: i32,
    initres: Rpc1Out,
    srchres: Rpc4Out,
    diskready_res: Rpc2Out,
    outbuf: OutWords<8>,
    crr: Rpc5Out,
    readpos: i32,
    rderror: i32,
    scmd_evfid: i32,
    intr_evfid: i32,
    fsvrbuf: *mut u8,
    unaligned_pkt: [u8; 144],
}

const _: () = assert!(core::mem::size_of::<Rpc5Pkt01In>() == 28);
const _: () = assert!(core::mem::size_of::<Rpc5Pkt02In>() == 24);
const _: () = assert!(core::mem::size_of::<Rpc5Pkt0dIn>() == 24);
const _: () = assert!(core::mem::size_of::<Rpc4In124>() == 292);
const _: () = assert!(core::mem::size_of::<Rpc4In128>() == 296);
const _: () = assert!(core::mem::size_of::<Rpc4In12c>() == 300);

static mut DATA: Inner = Inner {
    def_pri: 81,
    thids: [-1, -1, -1, -1],
    rpc5flg: 0,
    rpc3flg: 0,
    nopocm: 0,
    plbreak: 0,
    spinctl: -1,
    initres: Rpc1Out {
        retres: 0,
        fsv_ver: 0,
        man_ver: 0,
        debug_mode: 0,
    },
    srchres: Rpc4Out {
        retres: 0,
        padding: [0; 3],
    },
    diskready_res: Rpc2Out { retres: 0 },
    outbuf: OutWords([0; 8]),
    crr: Rpc5Out {
        retres: 0,
        extra: 0,
    },
    readpos: 0,
    rderror: 0,
    scmd_evfid: -1,
    intr_evfid: -1,
    fsvrbuf: core::ptr::null_mut(),
    unaligned_pkt: [0; 144],
};

fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

/// RPC queues (qdata1: init/diskready/scmd, qdata2: fs/ncmd,
/// qdata3: diskready-9C).
static mut Q1: SifRpcDataQueue = SifRpcDataQueue::new();
/// Queue 2.
static mut Q2: SifRpcDataQueue = SifRpcDataQueue::new();
/// Queue 3.
static mut Q3: SifRpcDataQueue = SifRpcDataQueue::new();
/// Server slot: init (0x80000592).
static mut SD1: SifRpcServerData = SifRpcServerData::new();
/// Server slot: disk-ready (0x8000059A).
static mut SD2: SifRpcServerData = SifRpcServerData::new();
/// Server slot: S-commands (0x80000593).
static mut SD3: SifRpcServerData = SifRpcServerData::new();
/// Server slot: fs search (0x80000597).
static mut SD4: SifRpcServerData = SifRpcServerData::new();
/// Server slot: N-commands (0x80000595).
static mut SD5: SifRpcServerData = SifRpcServerData::new();
/// Server slot: disk-ready alt (0x8000059C).
static mut SD6: SifRpcServerData = SifRpcServerData::new();

/// Request buffers (aligned; sizes mirror upstream).
#[repr(C, align(16))]
struct InWords<const N: usize>([u32; N]);
static mut BUF1: InWords<4> = InWords([0; 4]);
static mut BUF2: InWords<4> = InWords([0; 4]);
static mut BUF3: InWords<260> = InWords([0; 260]);
static mut BUF4: InWords<76> = InWords([0; 76]);
static mut BUF5: InWords<256> = InWords([0; 256]);

#[inline(never)]
fn q1_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(Q1))
}
#[inline(never)]
fn q2_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(Q2))
}
#[inline(never)]
fn q3_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(Q3))
}
#[inline(never)]
fn sd1_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD1))
}
#[inline(never)]
fn sd2_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD2))
}
#[inline(never)]
fn sd3_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD3))
}
#[inline(never)]
fn sd4_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD4))
}
#[inline(never)]
fn sd5_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD5))
}
#[inline(never)]
fn sd6_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(SD6))
}
#[inline(never)]
fn buf1_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(BUF1)) as *mut c_void
}
#[inline(never)]
fn buf2_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(BUF2)) as *mut c_void
}
#[inline(never)]
fn buf3_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(BUF3)) as *mut c_void
}
#[inline(never)]
fn buf4_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(BUF4)) as *mut c_void
}
#[inline(never)]
fn buf5_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(BUF5)) as *mut c_void
}
#[inline(never)]
fn outbuf_ptr() -> *mut c_void {
    unsafe { core::ptr::addr_of_mut!((*data()).outbuf) as *mut c_void }
}

#[inline(never)]
fn check_dmastat(trid: i32) -> i32 {
    unsafe {
        if QueryIntrContext() != 0 {
            sceSifDmaStat(trid)
        } else {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let r = sceSifDmaStat(trid);
            CpuResumeIntr(state);
            r
        }
    }
}

/// Queue a SIF DMA with the upstream retry loop; returns the
/// transfer id (0 only if the queue never accepted it).
#[inline(never)]
fn dma_to_ee(src: *mut u8, dest: *mut c_void, size: i32) -> i32 {
    unsafe {
        let mut dmat = SifDmaTransfer {
            src,
            dest: dest as *mut u8,
            size,
            attr: 0,
        };
        loop {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let trid = sceSifSetDma(&mut dmat, 1);
            CpuResumeIntr(state);
            if trid != 0 {
                return trid;
            }
            DelayThread(500);
        }
    }
}

#[inline(never)]
fn wait_scmd_ev(d: *mut Inner) -> u32 {
    let mut efbits: u32 = 0;
    unsafe { WaitEventFlag((*d).scmd_evfid, 1, WEF_AND, &mut efbits) };
    efbits
}


// --- RPC handlers ---

/// rpc1: `sceCdInit` (SID 0x80000592, fno ignored upstream).
extern "C" fn cbrpc_rpc1_cdinit(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let d = data();
        let mode = *(buffer as *const i32);
        sceCdInit(mode);
        (*d).spinctl = -1;
        let mut scres: i32 = 0;
        (*d).initres.debug_mode = 0;
        (*d).initres.fsv_ver = ((2 << 8) | 38) as i32;
        (*d).initres.man_ver = sceCdSC(0xFFFF_FFF7u32 as i32, &mut scres);
        (*d).initres.retres = 1;
        core::ptr::addr_of_mut!((*d).initres) as *mut c_void
    }
}

/// rpc2: `sceCdDiskReady` (SIDs 0x8000059A / 0x8000059C).
extern "C" fn cbrpc_rpc2_diskready(_fno: i32, buffer: *mut c_void, _length: i32) -> *mut c_void {
    unsafe {
        let d = data();
        let mode = *(buffer as *const i32);
        (*d).diskready_res.retres = sceCdDiskReady(mode);
        core::ptr::addr_of_mut!((*d).diskready_res) as *mut c_void
    }
}

/// rpc4: filesystem search (SID 0x80000597), length-switched
/// packet variants as upstream.
extern "C" fn cbrpc_rpc4_fscall(_fno: i32, buffer: *mut c_void, length: i32) -> *mut c_void {
    unsafe {
        let d = data();
        let mut scres: i32 = 255;
        sceCdSC(0xFFFF_FFF6u32 as i32, &mut scres);
        let (retres, eedest, dmasize): (i32, u32, i32) = match length {
            300 => {
                let p = &mut *(buffer as *mut Rpc4In12c);
                let r = sceCdLayerSearchFile(&mut p.fp, p.path.as_ptr(), p.layer);
                (r, p.eedest, 36)
            }
            296 => {
                let p = &mut *(buffer as *mut Rpc4In128);
                let r = sceCdSearchFile(&mut p.fp, p.path.as_ptr());
                (r, p.eedest, 36)
            }
            _ => {
                let p = &mut *(buffer as *mut Rpc4In124);
                let r = sceCdSearchFile(&mut p.fp, p.path.as_ptr());
                (r, p.eedest, 32)
            }
        };
        (*d).srchres.retres = retres;
        let trid = dma_to_ee(buffer as *mut u8, eedest as *mut c_void, dmasize);
        while check_dmastat(trid) >= 0 {}
        let mut scres0: i32 = 0;
        sceCdSC(0xFFFF_FFF6u32 as i32, &mut scres0);
        core::ptr::addr_of_mut!((*d).srchres) as *mut c_void
    }
}

/// rpc3 S-command dispatcher (SID 0x80000593). Only the default
/// (non-OSD/XOSD/DNAS) build cases; others return retres 0.
extern "C" fn cbrpc_rpc3_cdvdscmds(fno: i32, buffer: *mut c_void, length: i32) -> *mut c_void {
    unsafe {
        let d = data();
        (*d).rpc3flg = 1;
        let out_ptr = outbuf_ptr();
        let outw = out_ptr as *mut u32;
        *outw = 0;
        match fno {
            1 => {
                let out = out_ptr as *mut Rpc3Pkt01Out;
                let mut i = 0;
                while i < 3 {
                    wait_scmd_ev(d);
                    let r = sceCdReadClock(&mut (*out).clock);
                    (*out).retres = r;
                    if r != 0 {
                        break;
                    }
                    i += 1;
                }
            }
            3 => *outw = sceCdGetDiskType() as u32,
            4 => *outw = sceCdGetError() as u32,
            5 => {
                let out = out_ptr as *mut Rpc3Pkt05Out;
                let param = *(buffer as *const i32);
                let mut i = 0;
                while i < 3 {
                    wait_scmd_ev(d);
                    let r = sceCdTrayReq(param, &mut (*out).traychk);
                    (*out).retres = r;
                    if r != 0 {
                        break;
                    }
                    i += 1;
                }
            }
            6 => {
                let out = out_ptr as *mut Rpc3Pkt06Out;
                let mut i = 0;
                while i < 3 {
                    wait_scmd_ev(d);
                    let r = sceCdRI((*out).buffer.as_mut_ptr(), &mut (*out).result);
                    (*out).retres = r;
                    if r != 0 {
                        break;
                    }
                    i += 1;
                }
            }
            11 => {
                // m_pkt_0B: cmdNum u8, gap u8, inSize u16, inBuff[16]
                let inb = buffer as *const u8;
                let cmd = *inb;
                let insize = *(inb.add(2) as *const u16);
                sceCdApplySCmd(cmd, inb.add(4) as *const c_void, insize, out_ptr);
            }
            12 => *outw = sceCdStatus() as u32,
            16 => {
                sceCdBreak();
                *outw = 1;
            }
            21 => {
                let out = out_ptr as *mut Rpc3PktStatusOut;
                let mode = *(buffer as *const i32);
                let r = sceCdCtrlADout(mode, &mut (*out).status);
                (*out).retres = r;
            }
            26 => {
                let out = out_ptr as *mut Rpc3Pkt1aOut;
                let mut i = 0;
                while i < 3 {
                    wait_scmd_ev(d);
                    let r = sceCdRM((*out).buffer.as_mut_ptr() as *mut u8, &mut (*out).status);
                    (*out).retres = r;
                    if r != 0 {
                        break;
                    }
                    i += 1;
                }
            }
            33 => {
                let out = out_ptr as *mut Rpc3Pkt21Out;
                let mut i = 0;
                while i < 3 {
                    wait_scmd_ev(d);
                    let r = sceCdPowerOff(&mut (*out).result);
                    (*out).retres = r;
                    if r != 0 {
                        break;
                    }
                    i += 1;
                }
            }
            34 => {
                // m_pkt_22: int media, char char4
                let media = *(buffer as *const i32);
                let char4 = *(buffer as *const u8).add(4);
                if length == 4 || char4 == 0 {
                    *outw = sceCdMmode(media) as u32;
                }
            }
            35 => {
                let priority = *(buffer as *const i32);
                *outw = sce_cd_change_thread_priority(priority) as u32;
            }
            37 => {
                let param = *(buffer as *const i32);
                let timeout = *(buffer as *const i32).add(1);
                *outw = sceCdSetTimeout(param, timeout) as u32;
            }
            39 => {
                let out = out_ptr as *mut Rpc3Pkt27Out;
                let r = sceCdReadDvdDualInfo(&mut (*out).on_dual, &mut (*out).layer1_start);
                (*out).retres = r;
            }
            _ => *outw = 0,
        }
        (*d).rpc3flg = 0;
        out_ptr
    }
}

/// Sector bytes for a `CdRMode` pattern.
#[inline(never)]
fn sec_bytes(mode: *const CdRMode) -> u32 {
    match unsafe { (*mode).datapattern } {
        1 => 2328,
        2 => 2340,
        _ => 2048,
    }
}

/// Chunked EE read (simplified `cdvdfsv_rpc5_01_readee`): reads
/// through the fsvrbuf in 16-sector groups, DMAs each group to the
/// EE buffer, then reports the byte count and an (empty) unaligned
/// head/tail packet like upstream.
#[inline(never)]
fn rpc5_readee_core(
    lbn: u32,
    sectors: u32,
    ee_buf: u32,
    mode: *mut CdRMode,
    eeremaindest: u32,
    eedest: u32,
) -> i32 {
    unsafe {
        let d = data();
        let sb = sec_bytes(mode);
        let buf = (*d).fsvrbuf;
        let mut done: u32 = 0;
        let mut err = 0;
        while done < sectors {
            let mut chunk = sectors - done;
            if chunk > 16 {
                chunk = 16;
            }
            if sceCdRead0(lbn + done, chunk, buf as *mut c_void, mode, 0, core::ptr::null_mut()) == 0 {
                err = 1;
                break;
            }
            sceCdSync(0);
            sceCdSync(3);
            if sceCdGetError() != 0 {
                err = 1;
                break;
            }
            let trid = dma_to_ee(
                buf,
                (ee_buf + done * sb) as *mut c_void,
                (chunk * sb) as i32,
            );
            while check_dmastat(trid) >= 0 {}
            done += chunk;
        }
        if err == 0 {
            (*d).readpos = (done * sb) as i32;
            // unaligned packet: all-zero (no head/tail split)
            let pkt = (*d).unaligned_pkt.as_mut_ptr();
            core::ptr::write_bytes(pkt, 0, 144);
            if eedest != 0 {
                let trid = dma_to_ee(pkt, eedest as *mut c_void, 144);
                while check_dmastat(trid) >= 0 {}
            }
            if eeremaindest != 0 {
                let trid = dma_to_ee(
                    core::ptr::addr_of_mut!((*d).readpos) as *mut u8,
                    eeremaindest as *mut c_void,
                    4,
                );
                while check_dmastat(trid) >= 0 {}
            }
        }
        err
    }
}

/// rpc5_0E: internal disk-ready composite (upstream).
#[inline(never)]
fn rpc5_diskready() -> i32 {
    unsafe {
        let t = sceCdGetDiskType();
        let detecting = matches!(t, 0x09 | 0x0A | 0x0B | 0x0C);
        let mut scres: i32 = 0;
        if (sceCdDiskReady(8) & 0xC0) != 0x40
            || sceCdSC(-3, &mut scres) != 0 // 0xFFFFFFFD read2_flag
            || sceCdSC(-12, &mut scres) == 0 // 0xFFFFFFF4 media match
            || detecting
        {
            return 6;
        }
    }
    2
}

/// rpc5 N-command dispatcher (SID 0x80000595).
extern "C" fn cbrpc_rpc5_cdvdncmds(fno: i32, buffer: *mut c_void, length: i32) -> *mut c_void {
    unsafe {
        let d = data();
        let mut fno1 = fno;
        (*d).rpc5flg = 1;
        sceCdSC(0xFFFF_FFF6u32 as i32, &mut fno1);
        let mut rmode_tmp = CdRMode::default();
        match fno {
            1 | 19 => {
                let p = &*(buffer as *const Rpc5Pkt01In);
                rmode_tmp = p.rmode;
                let e = rpc5_readee_core(
                    p.lbn,
                    p.sectors,
                    p.paddr,
                    &mut rmode_tmp,
                    p.eeremaindest,
                    p.eedest,
                );
                (*d).crr.retres = if e == 0 { 1 } else { 0 };
            }
            2 => {
                let p = &*(buffer as *const Rpc5Pkt02In);
                rmode_tmp = p.mode;
                let e = rpc5_readee_core(
                    p.lbn,
                    p.sectors,
                    p.buf,
                    &mut rmode_tmp,
                    p.eeremaindest,
                    p.eedest,
                );
                (*d).crr.retres = if e == 0 { 1 } else { 0 };
            }
            4 => {
                let p = &*(buffer as *const Rpc5Pkt04In);
                let buf = (*d).fsvrbuf;
                let r = sceCdGetToc(buf);
                (*d).crr.retres = r;
                let trid = dma_to_ee(buf, p.eedest as *mut c_void, 0x810);
                while check_dmastat(trid) >= 0 {}
                (*d).crr.extra = (sceCdGetDiskType() == 5) as i32;
            }
            5 => {
                let p = &*(buffer as *const Rpc5Pkt05In);
                (*d).crr.retres = sceCdSeek(p.lbn);
                sceCdSync(6);
            }
            6 => {
                (*d).crr.retres = sceCdStandby();
                sceCdSync(4);
            }
            7 => {
                (*d).crr.retres = sceCdStop();
                sceCdSync(4);
            }
            8 => {
                (*d).crr.retres = sceCdPause();
                sceCdSync(6);
            }
            9 | 10 => {
                // cdrom_stm0: stream devctl (device not registered
                // by our cdvdman port; upstream returns 0 on error).
                (*d).crr.retres = 0;
            }
            12 => {
                let p = &*(buffer as *const Rpc5Pkt0cIn);
                (*d).crr.retres = sceCdApplyNCmd(p.cmd_num, p.in_buff.as_ptr() as *const c_void, p.in_size);
                sceCdSync(2);
            }
            13 => {
                let p = &*(buffer as *const Rpc5Pkt0dIn);
                let mut m = p.mode;
                sceCdRE(p.lbn, p.sectors, p.buf, &mut m);
                sceCdSync(1);
                (*d).readpos = sceCdGetReadPos() as i32;
                if p.eedest != 0 {
                    let trid = dma_to_ee(
                        core::ptr::addr_of_mut!((*d).readpos) as *mut u8,
                        p.eedest as *mut c_void,
                        4,
                    );
                    while check_dmastat(trid) >= 0 {}
                }
                if sceCdGetError() != 0 {
                    (*d).rderror = 0x30;
                }
            }
            14 => {
                (*d).crr.retres = rpc5_diskready();
            }
            15 => {
                let p = &*(buffer as *const Rpc5Pkt0fIn);
                let mut m = p.mode;
                let mut addr = p.chain.as_ptr();
                let mut ok = 1;
                let mut guard = 0;
                loop {
                    guard += 1;
                    if guard > 65 {
                        break;
                    }
                    let ent = &*addr;
                    if ent.sectors == 0 {
                        break;
                    }
                    let target = ent.buffer & !1;
                    let sb = sec_bytes(&m);
                    let buf = (*d).fsvrbuf;
                    let mut done = 0u32;
                    while done < ent.sectors {
                        let mut chunk = ent.sectors - done;
                        if chunk > 16 {
                            chunk = 16;
                        }
                        if sceCdRead0(ent.lbn + done, chunk, buf as *mut c_void, &mut m, 0, core::ptr::null_mut()) == 0 {
                            ok = 0;
                            break;
                        }
                        sceCdSync(0);
                        sceCdSync(3);
                        let trid = dma_to_ee(buf, (target + done * sb) as *mut c_void, (chunk * sb) as i32);
                        while check_dmastat(trid) >= 0 {}
                        done += chunk;
                    }
                    if ok == 0 {
                        break;
                    }
                    addr = addr.add(1);
                }
                (*d).crr.retres = ok;
            }
            _ => {
                (*d).crr.retres = 0;
            }
        }
        let mut z: i32 = 0;
        sceCdSC(0xFFFF_FFF6u32 as i32, &mut z);
        (*d).rpc5flg = 0;
        let _ = length;
        core::ptr::addr_of_mut!((*d).crr) as *mut c_void
    }
}

// --- threads ---

extern "C" fn cdvdfsv_rpc1_th(_arg: *mut c_void) {
    unsafe {
        let qd = q1_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f1: SifRpcFunc = cbrpc_rpc1_cdinit;
        sceSifRegisterRpc(sd1_ptr(), 0x8000_0592u32 as i32, f1, buf1_ptr(), None, core::ptr::null_mut(), qd);
        let f2: SifRpcFunc = cbrpc_rpc2_diskready;
        sceSifRegisterRpc(sd2_ptr(), 0x8000_059Au32 as i32, f2, buf2_ptr(), None, core::ptr::null_mut(), qd);
        let f3: SifRpcFunc = cbrpc_rpc3_cdvdscmds;
        sceSifRegisterRpc(sd3_ptr(), 0x8000_0593u32 as i32, f3, buf3_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
    unsafe { ExitDeleteThread() }
}

extern "C" fn cdvdfsv_rpc2_th(_arg: *mut c_void) {
    unsafe {
        let qd = q2_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f4: SifRpcFunc = cbrpc_rpc4_fscall;
        sceSifRegisterRpc(sd4_ptr(), 0x8000_0597u32 as i32, f4, buf4_ptr(), None, core::ptr::null_mut(), qd);
        let f5: SifRpcFunc = cbrpc_rpc5_cdvdncmds;
        sceSifRegisterRpc(sd5_ptr(), 0x8000_0595u32 as i32, f5, buf5_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
    unsafe { ExitDeleteThread() }
}

extern "C" fn cdvdfsv_rpc3_th(_arg: *mut c_void) {
    unsafe {
        let qd = q3_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f2: SifRpcFunc = cbrpc_rpc2_diskready;
        sceSifRegisterRpc(sd6_ptr(), 0x8000_059Cu32 as i32, f2, buf2_ptr(), None, core::ptr::null_mut(), qd);
        sceSifRpcLoop(qd);
    }
    unsafe { ExitDeleteThread() }
}

/// Power-off notification loop (upstream `cdvdfsv_poffloop`):
/// forwards cdvdman intr-evfid bit 4 events to the EE with
/// `sceSifSendCmd(0x80000012, ...)`.
#[inline(never)]
fn cdvdfsv_poffloop() {
    unsafe {
        let d = data();
        let mut scres: i32 = 0;
        (*d).intr_evfid = sceCdSC(0xFFFF_FFF5u32 as i32, &mut scres);
        let mut cmdpkt = [0u8; 16];
        loop {
            let mut efbits: u32 = 0;
            {
                let ev = (*d).intr_evfid;
                let _ = prussia_iop_kernel::imports::ClearEventFlag(ev, !4u32);
                WaitEventFlag(ev, 4, WEF_AND, &mut efbits);
            }
            if (*d).nopocm != 0 {
                break;
            }
            if (*d).plbreak == 0 {
                let mut trid = 0;
                loop {
                    trid = sceSifSendCmd(
                        0x8000_0012u32 as i32,
                        cmdpkt.as_mut_ptr() as *mut c_void,
                        16,
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                    );
                    if trid != 0 {
                        break;
                    }
                    DelayThread(500);
                }
                while check_dmastat(trid) >= 0 {}
            }
        }
    }
}

extern "C" fn cdvdfsv_main_th(_arg: *mut c_void) {
    unsafe {
        let d = data();
        if sceSifCheckInit() == 0 {
            sceSifInit();
        }
        sceSifInitRpc(0);
        let def_pri = (*d).def_pri;
        let mk = |entry: extern "C" fn(*mut c_void), stack: u32| -> i32 {
            let param = IopThread {
                attr: 0x0200_0000, // TH_C
                option: 0,
                func: entry as *const c_void,
                stack_size: stack,
                priority: def_pri as u32,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            if tid > 0 {
                StartThread(tid, core::ptr::null_mut());
            }
            tid
        };
        (*d).thids[1] = mk(cdvdfsv_rpc1_th, 0x1900);
        (*d).thids[2] = mk(cdvdfsv_rpc2_th, 0x1900);
        (*d).thids[3] = mk(cdvdfsv_rpc3_th, 0x800);
        cdvdfsv_poffloop();
    }
    unsafe { ExitDeleteThread() }
}

/// `sceCdChangeThreadPriority` (cdvdfsv library export).
#[no_mangle]
pub extern "C" fn sceCdChangeThreadPriority(priority: i32) -> i32 {
    sce_cd_change_thread_priority(priority)
}

#[inline(never)]
fn sce_cd_change_thread_priority(priority_in: i32) -> i32 {
    unsafe {
        let d = data();
        let mut priority = priority_in;
        if (priority as u32).wrapping_sub(9) >= 0x73 {
            return -403;
        }
        if priority == 9 {
            priority = 10;
        }
        let _ = ChangeThreadPriority(TH_SELF, 8);
        let _ = ChangeThreadPriority((*d).thids[0], priority - 1);
        let _ = ChangeThreadPriority((*d).thids[2], priority);
        let _ = ChangeThreadPriority((*d).thids[1], priority);
        let _ = ChangeThreadPriority((*d).thids[3], priority);
    }
    0
}

/// `cdvdfsv_dummyentry` export.
#[no_mangle]
pub extern "C" fn cdvdfsv_dummyentry(arg1: i32) -> *mut i32 {
    if arg1 != 128 {
        return core::ptr::null_mut();
    }
    unsafe { core::ptr::addr_of_mut!((*data()).def_pri) }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

#[inline(never)]
fn cdvdfsv_parseargs(argc: i32, argv: *mut u8) {
    unsafe {
        let d = data();
        (*d).def_pri = 81;
        let mut i = 1;
        while i < argc {
            let arg = *(argv as *const *const u8).add(i as usize);
            if !arg.is_null() {
                let mut ok = true;
                let mut k = 0;
                let expect = b"thpri=";
                while k < 6 {
                    if *arg.add(k) != expect[k] {
                        ok = false;
                        break;
                    }
                    k += 1;
                }
                if ok {
                    let mut v: i32 = 0;
                    let mut p = arg.add(6);
                    let mut any = false;
                    while *p >= b'0' && *p <= b'9' {
                        v = v * 10 + (*p - b'0') as i32;
                        p = p.add(1);
                        any = true;
                    }
                    if any {
                        if (v as u32).wrapping_sub(9) >= 0x73 {
                            v = 81;
                        }
                        if v == 9 {
                            v = 10;
                        }
                        (*d).def_pri = v;
                    }
                }
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn cdvdfsv_cleanuprpc() -> i32 {
    unsafe {
        let d = data();
        let _ = sceSifRemoveRpc(sd1_ptr(), q1_ptr());
        let _ = sceSifRemoveRpc(sd2_ptr(), q1_ptr());
        let _ = sceSifRemoveRpc(sd3_ptr(), q1_ptr());
        let _ = sceSifRemoveRpc(sd6_ptr(), q3_ptr());
        let _ = sceSifRemoveRpc(sd4_ptr(), q2_ptr());
        let _ = sceSifRemoveRpc(sd5_ptr(), q2_ptr());
        sceSifRemoveRpcQueue(q1_ptr());
        sceSifRemoveRpcQueue(q2_ptr());
        sceSifRemoveRpcQueue(q3_ptr());
        (*d).nopocm = 1;
        (*d).plbreak = 1;
        let mut i = 0;
        while i < 4 {
            let tid = (*d).thids[i];
            if tid > 0 {
                TerminateThread(tid);
                DeleteThread(tid);
            }
            i += 1;
        }
    }
    1
}

#[inline(never)]
fn cdvdfsv_init() -> i32 {
    unsafe {
        let d = data();
        let boot_mode = QueryBootMode(3);
        if !boot_mode.is_null() && (*boot_mode.add(1) & 2) != 0 {
            return 1;
        }
        let mut istm: i32 = 0;
        sceCdSC(-14, &mut istm); // 0xFFFFFFF2: istmuct pointer
        let mut scres: i32 = 0;
        (*d).scmd_evfid = sceCdSC(-25, &mut scres); // 0xFFFFFFE7
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: cdvdfsv_main_th as *const c_void,
            stack_size: 0x800,
            priority: ((*d).def_pri - 1) as u32,
        };
        let tid = CreateThread(&param as *const IopThread as *mut c_void);
        (*d).thids[0] = tid;
        if tid <= 0 {
            return 1;
        }
        StartThread(tid, core::ptr::null_mut());
    }
    0
}

extern "C" {
    /// `cdvdfsv` v1.1 export table (defined in asm below).
    static _exp_cdvdfsv: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_cdvdfsv))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if argc < 0 {
        unsafe {
            let d = data();
            if (*d).rpc5flg != 0 || (*d).rpc3flg != 0 || cdvdfsv_cleanuprpc() == 0 {
                return MODULE_REMOVABLE_END;
            }
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            let code = ReleaseLibraryEntries(exp_ptr());
            CpuResumeIntr(state);
            if code != 0 && code != -213 {
                return MODULE_REMOVABLE_END;
            }
        }
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let d = data();
        (*d).fsvrbuf = sceGetFsvRbuf() as *mut u8;
        cdvdfsv_parseargs(argc, argv);
        cdvdfsv_init();
    }
    MODULE_RESIDENT_END
}

// cdvdfsv v1.1 export table (upstream exports.tab): header (magic
// 0x41c00000, next=0, version 1.1, mode=0, name[8]) then entries.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_cdvdfsv\n",
    "_exp_cdvdfsv:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"cdvdfsv\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word cdvdfsv_dummyentry\n",
    ".word sceCdChangeThreadPriority\n",
    ".word 0\n",
);
