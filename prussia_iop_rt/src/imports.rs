//! IRX import tables (ps2sdk `irx.h` format) and extern declarations
//! for the IOP library functions a module can call.
//!
//! Each table lives in `.text` as: packed header (`magic`, `next`,
//! `version`, `mode`, `name[8]`) followed by 8-byte stubs
//! (`jr $ra` + `ori $zero, $zero, ordinal` encoding), terminated by
//! two zero words. The IOP loadcore patches each stub's jump word to
//! the resolved library function at load time. Ordinals and table
//! versions mirror the ps2sdk headers for each library.
//!
//! NOTE: a table is only emitted into the module when referenced
//! (its functions are actually called); declare the `extern "C"`
//! functions you use.

/// SIF DMA transfer descriptor (`SifDmaTransfer_t` in ps2sdk `sifman.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SifDmaTransfer {
    /// Source address.
    pub src: *mut u8,
    /// Destination address.
    pub dest: *mut u8,
    /// Transfer size in bytes.
    pub size: i32,
    /// Transfer attributes (0 for a plain IOP-to-EE transfer).
    pub attr: i32,
}

extern "C" {
    /// Initialise SIF (`sceSifInit`, sifman ordinal 5).
    pub fn sceSifInit() -> ();
    /// Queue SIF DMA transfers (`sceSifSetDma`, sifman ordinal 7);
    /// returns a nonzero transfer id, or 0 while the queue is busy.
    pub fn sceSifSetDma(dmat: *const SifDmaTransfer, count: i32) -> i32;
    /// Query a queued transfer (`sceSifDmaStat`, sifman ordinal 8);
    /// negative once the transfer has completed.
    pub fn sceSifDmaStat(trid: i32) -> i32;
    /// Whether SIF is initialised (`sceSifCheckInit`, sifman
    /// ordinal 29); nonzero when ready.
    pub fn sceSifCheckInit() -> i32;
}

// sifman import table (version 1.1): sceSifSetDma=7, sceSifDmaStat=8.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sifman\n",
    "_imp_sifman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sifman\\0\\0\"\n",
    ".globl sceSifSetDma\n",
    "sceSifSetDma:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceSifDmaStat\n",
    "sceSifDmaStat:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceSifInit\n",
    "sceSifInit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl sceSifCheckInit\n",
    "sceSifCheckInit:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001d\n",
    ".word 0, 0\n",
);

use core::ffi::c_void;

/// IOP RPC server handler (`SifRpcFunc_t`): process function
/// `fno` over `buffer`/`length`, return the response buffer.
pub type SifRpcFunc = extern "C" fn(i32, *mut c_void, i32) -> *mut c_void;

/// RPC completion callback (`SifRpcEndFunc_t`).
pub type SifRpcEndFunc = extern "C" fn(*mut c_void) -> ();

/// `SifRpcServerData_t` (sifrpc-common.h), 68 bytes; layout is
/// shared with the EE server slots.
#[repr(C)]
pub struct SifRpcServerData {
    /// Service id.
    pub sid: i32,
    /// Handler function.
    pub func: Option<SifRpcFunc>,
    /// Request buffer (EE send data is DMA'd here).
    pub buf: *mut c_void,
    /// Request buffer size.
    pub size: i32,
    /// Completion callback (unused).
    pub cfunc: Option<SifRpcFunc>,
    /// Completion buffer.
    pub cbuf: *mut c_void,
    /// Completion buffer size.
    pub size2: i32,
    /// In-flight client data.
    pub client: *mut c_void,
    /// Call packet address.
    pub pkt_addr: *mut c_void,
    /// In-flight RPC number.
    pub rpc_number: i32,
    /// Response destination.
    pub recvbuf: *mut c_void,
    /// Response size.
    pub rsize: i32,
    /// Response mode.
    pub rmode: i32,
    /// Request record id.
    pub rid: i32,
    /// Next server in the queue list.
    pub link: *mut SifRpcServerData,
    /// Next queued request.
    pub next: *mut SifRpcServerData,
    /// Owning queue.
    pub base: *mut SifRpcDataQueue,
}

const _: () = assert!(core::mem::size_of::<SifRpcServerData>() == 68);

impl SifRpcServerData {
    /// Zero-initialised slot (const-constructible for statics).
    pub const fn new() -> Self {
        Self {
            sid: 0,
            func: None,
            buf: core::ptr::null_mut(),
            size: 0,
            cfunc: None,
            cbuf: core::ptr::null_mut(),
            size2: 0,
            client: core::ptr::null_mut(),
            pkt_addr: core::ptr::null_mut(),
            rpc_number: 0,
            recvbuf: core::ptr::null_mut(),
            rsize: 0,
            rmode: 0,
            rid: 0,
            link: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
            base: core::ptr::null_mut(),
        }
    }
}

/// `SifRpcDataQueue_t` (sifrpc-common.h), 24 bytes.
#[repr(C)]
pub struct SifRpcDataQueue {
    /// Loop thread id, or -1.
    pub thread_id: i32,
    /// Non-zero while a request is executing.
    pub active: i32,
    /// Registered servers.
    pub link: *mut SifRpcServerData,
    /// Request FIFO head.
    pub start: *mut SifRpcServerData,
    /// Request FIFO tail.
    pub end: *mut SifRpcServerData,
    /// Next queue in the active list.
    pub next: *mut SifRpcDataQueue,
}

const _: () = assert!(core::mem::size_of::<SifRpcDataQueue>() == 24);

impl SifRpcDataQueue {
    /// Zero-initialised queue (const-constructible for statics).
    pub const fn new() -> Self {
        Self {
            thread_id: -1,
            active: 0,
            link: core::ptr::null_mut(),
            start: core::ptr::null_mut(),
            end: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
        }
    }
}

/// `SifRpcClientData_t` (sifrpc-common.h), 40 bytes (IOP client side).
#[repr(C)]
pub struct SifRpcClientData {
    /// Packet address.
    pub pkt_addr: *mut c_void,
    /// RPC id.
    pub rpc_id: u32,
    /// Semaphore id.
    pub sema_id: i32,
    /// Mode.
    pub mode: u32,
    /// Command.
    pub command: u32,
    /// Send buffer.
    pub buf: *mut c_void,
    /// Completion buffer.
    pub cbuf: *mut c_void,
    /// Completion callback.
    pub end_function: Option<SifRpcEndFunc>,
    /// Completion parameter.
    pub end_param: *mut c_void,
    /// Bound server (null until the EE/IOP server registers).
    pub server: *mut SifRpcServerData,
}

const _: () = assert!(core::mem::size_of::<SifRpcClientData>() == 40);

/// `SifRpcReceiveData_t` (sifrpc-common.h) for `sceSifGetOtherData`.
#[repr(C)]
pub struct SifRpcReceiveData {
    /// Packet address.
    pub pkt_addr: *mut c_void,
    /// RPC id.
    pub rpc_id: u32,
    /// Semaphore id.
    pub sema_id: i32,
    /// Mode.
    pub mode: u32,
    /// Source address.
    pub src: *mut c_void,
    /// Destination address.
    pub dest: *mut c_void,
    /// Transfer size.
    pub size: i32,
}

const _: () = assert!(core::mem::size_of::<SifRpcReceiveData>() == 28);

extern "C" {
    /// Initialise the RPC layer (`sceSifInitRpc`, sifcmd ordinal 14).
    pub fn sceSifInitRpc(mode: i32) -> ();
    /// Bind to a server (`sceSifBindRpc`, sifcmd ordinal 15).
    pub fn sceSifBindRpc(cd: *mut SifRpcClientData, sid: i32, mode: i32) -> i32;
    /// Call a bound server (`sceSifCallRpc`, sifcmd ordinal 16).
    pub fn sceSifCallRpc(
        cd: *mut SifRpcClientData,
        rpc_number: i32,
        mode: i32,
        sendbuf: *const c_void,
        ssize: i32,
        recvbuf: *mut c_void,
        rsize: i32,
        end_function: Option<SifRpcEndFunc>,
        end_param: *mut c_void,
    ) -> i32;
    /// Register a server on a queue (`sceSifRegisterRpc`, sifcmd
    /// ordinal 17).
    pub fn sceSifRegisterRpc(
        sd: *mut SifRpcServerData,
        sid: i32,
        func: SifRpcFunc,
        buf: *mut c_void,
        cfunc: Option<SifRpcFunc>,
        cbuf: *mut c_void,
        qd: *mut SifRpcDataQueue,
    ) -> ();
    /// Poll a bound client's request state (`sceSifCheckStatRpc`,
    /// sifcmd ordinal 18).
    pub fn sceSifCheckStatRpc(cd: *mut SifRpcClientData) -> i32;
    /// Attach a queue to the calling thread (`sceSifSetRpcQueue`,
    /// sifcmd ordinal 19).
    pub fn sceSifSetRpcQueue(qd: *mut SifRpcDataQueue, thread_id: i32) -> ();
    /// Fetch the next queued request (`sceSifGetNextRequest`,
    /// sifcmd ordinal 20); null when idle.
    pub fn sceSifGetNextRequest(qd: *mut SifRpcDataQueue) -> *mut SifRpcServerData;
    /// Execute one request (`sceSifExecRequest`, sifcmd ordinal 21).
    pub fn sceSifExecRequest(sd: *mut SifRpcServerData) -> ();
    /// Run the queue's dispatch loop (`sceSifRpcLoop`, sifcmd
    /// ordinal 22); never returns.
    pub fn sceSifRpcLoop(qd: *mut SifRpcDataQueue) -> ();
    /// Pull/push bulk data to the peer (`sceSifGetOtherData`,
    /// sifcmd ordinal 23).
    pub fn sceSifGetOtherData(
        rd: *mut SifRpcReceiveData,
        src: *mut c_void,
        dest: *mut c_void,
        size: i32,
        mode: i32,
    ) -> i32;
    /// Unregister a server (`sceSifRemoveRpc`, sifcmd ordinal 24).
    pub fn sceSifRemoveRpc(
        sd: *mut SifRpcServerData,
        qd: *mut SifRpcDataQueue,
    ) -> *mut SifRpcServerData;
    /// Unregister a queue (`sceSifRemoveRpcQueue`, sifcmd ordinal 25).
    pub fn sceSifRemoveRpcQueue(qd: *mut SifRpcDataQueue) -> ();
    /// Register a SIF command handler (`sceSifAddCmdHandler`,
    /// sifcmd ordinal 10).
    pub fn sceSifAddCmdHandler(
        cmd: i32,
        handler: SifCmdHandler,
        common: *mut c_void,
    ) -> ();
    /// Unregister a SIF command handler (`sceSifRemoveCmdHandler`, 11).
    pub fn sceSifRemoveCmdHandler(cmd: i32) -> ();
    /// Send a command packet to the EE (`sceSifSendCmd`, sifcmd
    /// ordinal 12); returns a nonzero transfer id.
    pub fn sceSifSendCmd(
        cmd: i32,
        buf: *const c_void,
        size: i32,
        x0: *mut c_void,
        x1: *mut c_void,
        x2: *mut c_void,
    ) -> i32;
}

// sifcmd import table (version 1.1): sceSifInitRpc=14, sceSifBindRpc=15,
// sceSifCallRpc=16, sceSifRegisterRpc=17, sceSifSetRpcQueue=19,
// sceSifGetNextRequest=20, sceSifExecRequest=21, sceSifRpcLoop=22,
// sceSifGetOtherData=23, sceSifRemoveRpc=24, sceSifRemoveRpcQueue=25.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sifcmd\n",
    "_imp_sifcmd:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sifcmd\\0\\0\"\n",
    ".globl sceSifInitRpc\n",
    "sceSifInitRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl sceSifBindRpc\n",
    "sceSifBindRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl sceSifCallRpc\n",
    "sceSifCallRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl sceSifRegisterRpc\n",
    "sceSifRegisterRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl sceSifCheckStatRpc\n",
    "sceSifCheckStatRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".globl sceSifSetRpcQueue\n",
    "sceSifSetRpcQueue:\n",
    ".word 0x03e00008\n",
    ".word 0x24000013\n",
    ".globl sceSifGetNextRequest\n",
    "sceSifGetNextRequest:\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".globl sceSifExecRequest\n",
    "sceSifExecRequest:\n",
    ".word 0x03e00008\n",
    ".word 0x24000015\n",
    ".globl sceSifRpcLoop\n",
    "sceSifRpcLoop:\n",
    ".word 0x03e00008\n",
    ".word 0x24000016\n",
    ".globl sceSifGetOtherData\n",
    "sceSifGetOtherData:\n",
    ".word 0x03e00008\n",
    ".word 0x24000017\n",
    ".globl sceSifRemoveRpc\n",
    "sceSifRemoveRpc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000018\n",
    ".globl sceSifRemoveRpcQueue\n",
    "sceSifRemoveRpcQueue:\n",
    ".word 0x03e00008\n",
    ".word 0x24000019\n",
    ".globl sceSifAddCmdHandler\n",
    "sceSifAddCmdHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceSifRemoveCmdHandler\n",
    "sceSifRemoveCmdHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl sceSifSendCmd\n",
    "sceSifSendCmd:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".word 0, 0\n",
);

/// DMA direction: device -> memory (`DMAC_TO_MEM`).
pub const DMAC_TO_MEM: i32 = 0;
/// DMA direction: memory -> device (`DMAC_FROM_MEM`).
pub const DMAC_FROM_MEM: i32 = 1;

extern "C" {
    /// Program a sliced DMA transfer (`sceSetSliceDMA`, dmacman
    /// ordinal 28).
    pub fn sceSetSliceDMA(channel: u32, addr: *mut c_void, size: u32, count: u32, dir: i32) -> i32;
    /// Start a DMA channel (`sceStartDMA`, dmacman ordinal 32).
    pub fn sceStartDMA(channel: u32) -> ();
    /// Set a channel's DMA priority (`sceSetDMAPriority`, dmacman
    /// ordinal 33).
    pub fn sceSetDMAPriority(channel: u32, val: u32) -> ();
    /// Enable a DMA channel (`sceEnableDMAChannel`, dmacman
    /// ordinal 34).
    pub fn sceEnableDMAChannel(channel: u32) -> ();
    /// Disable a DMA channel (`sceDisableDMAChannel`, dmacman
    /// ordinal 35).
    pub fn sceDisableDMAChannel(channel: u32) -> ();
    /// Set a channel's main address register (`dmac_ch_set_madr`,
    /// dmacman ordinal 4).
    pub fn dmac_ch_set_madr(channel: u32, val: u32) -> ();
    /// Get a channel's main address register (`dmac_ch_get_madr`, 5).
    pub fn dmac_ch_get_madr(channel: u32) -> u32;
    /// Set a channel's block-count register (`dmac_ch_set_bcr`, 6).
    pub fn dmac_ch_set_bcr(channel: u32, val: u32) -> ();
    /// Set a channel's control register (`dmac_ch_set_chcr`, 8).
    pub fn dmac_ch_set_chcr(channel: u32, val: u32) -> ();
    /// Get a channel's control register (`dmac_ch_get_chcr`, 9).
    pub fn dmac_ch_get_chcr(channel: u32) -> u32;
    /// Set the DMA priority control register (`dmac_set_dpcr`, 14).
    pub fn dmac_set_dpcr(val: u32) -> ();
    /// Get the DMA priority control register (`dmac_get_dpcr`, 15).
    pub fn dmac_get_dpcr() -> u32;
    /// Set DMA priority control register 2 (`dmac_set_dpcr2`, 16).
    pub fn dmac_set_dpcr2(val: u32) -> ();
    /// Get DMA priority control register 2 (`dmac_get_dpcr2`, 17).
    pub fn dmac_get_dpcr2() -> u32;
    /// Get a channel's block-count register (`dmac_ch_get_bcr`, 7).
    pub fn dmac_ch_get_bcr(channel: u32) -> u32;
    /// Set a channel's tag-address register (`dmac_ch_set_tadr`, 10).
    pub fn dmac_ch_set_tadr(channel: u32, val: u32) -> ();
    /// Get a channel's tag-address register (`dmac_ch_get_tadr`, 11).
    pub fn dmac_ch_get_tadr(channel: u32) -> u32;
    /// Set register 4/9 A (`dmac_set_4_9_a`, 12).
    pub fn dmac_set_4_9_a(channel: u32, val: u32) -> ();
    /// Get register 4/9 A (`dmac_get_4_9_a`, 13).
    pub fn dmac_get_4_9_a(channel: u32) -> u32;
    /// Set DMA priority control register 3 (`dmac_set_dpcr3`, 18).
    pub fn dmac_set_dpcr3(val: u32) -> ();
    /// Get DMA priority control register 3 (`dmac_get_dpcr3`, 19).
    pub fn dmac_get_dpcr3() -> u32;
    /// Set the interrupt control register (`dmac_set_dicr`, 20).
    pub fn dmac_set_dicr(val: u32) -> ();
    /// Get the interrupt control register (`dmac_get_dicr`, 21).
    pub fn dmac_get_dicr() -> u32;
    /// Set interrupt control register 2 (`dmac_set_dicr2`, 22).
    pub fn dmac_set_dicr2(val: u32) -> ();
    /// Get interrupt control register 2 (`dmac_get_dicr2`, 23).
    pub fn dmac_get_dicr2() -> u32;
    /// Set register BF80157C (`dmac_set_BF80157C`, 24).
    pub fn dmac_set_BF80157C(val: u32) -> ();
    /// Get register BF80157C (`dmac_get_BF80157C`, 25).
    pub fn dmac_get_BF80157C() -> u32;
    /// Set register BF801578 (`dmac_set_BF801578`, 26).
    pub fn dmac_set_BF801578(val: u32) -> ();
    /// Get register BF801578 (`dmac_get_BF801578`, 27).
    pub fn dmac_get_BF801578() -> u32;
    /// Chained SPU/SIF0 transfer setup (`dmac_set_dma_chained_spu_sif0`, 29).
    pub fn dmac_set_dma_chained_spu_sif0(channel: u32, size: u32, tadr: u32) -> i32;
    /// SIF0 transfer setup (`dmac_set_dma_sif0`, 30).
    pub fn dmac_set_dma_sif0(channel: u32, size: u32, tadr: u32) -> i32;
    /// SIF1 transfer setup (`dmac_set_dma_sif1`, 31).
    pub fn dmac_set_dma_sif1(channel: u32, size: u32) -> i32;
}

// dmacman import table (version 1.1): register accessors
// 4..27 (madr/bcr/chcr/tadr/4_9_a/dpcr1-3/dicr1-2/BF80157x),
// sceSetSliceDMA=28, chained/sif setups 29..31, sceStartDMA=32,
// sceSetDMAPriority=33, sceEnableDMAChannel=34,
// sceDisableDMAChannel=35.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_dmacman\n",
    "_imp_dmacman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"dmacman\\0\"\n",
    ".globl sceSetSliceDMA\n",
    "sceSetSliceDMA:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001c\n",
    ".globl sceStartDMA\n",
    "sceStartDMA:\n",
    ".word 0x03e00008\n",
    ".word 0x24000020\n",
    ".globl sceSetDMAPriority\n",
    "sceSetDMAPriority:\n",
    ".word 0x03e00008\n",
    ".word 0x24000021\n",
    ".globl sceEnableDMAChannel\n",
    "sceEnableDMAChannel:\n",
    ".word 0x03e00008\n",
    ".word 0x24000022\n",
    ".globl sceDisableDMAChannel\n",
    "sceDisableDMAChannel:\n",
    ".word 0x03e00008\n",
    ".word 0x24000023\n",
    ".globl dmac_ch_set_madr\n",
    "dmac_ch_set_madr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl dmac_ch_get_madr\n",
    "dmac_ch_get_madr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl dmac_ch_set_bcr\n",
    "dmac_ch_set_bcr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl dmac_ch_set_chcr\n",
    "dmac_ch_set_chcr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl dmac_ch_get_chcr\n",
    "dmac_ch_get_chcr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl dmac_set_dpcr\n",
    "dmac_set_dpcr:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl dmac_get_dpcr\n",
    "dmac_get_dpcr:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl dmac_set_dpcr2\n",
    "dmac_set_dpcr2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl dmac_get_dpcr2\n",
    "dmac_get_dpcr2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl dmac_ch_get_bcr\ndmac_ch_get_bcr:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl dmac_ch_set_tadr\ndmac_ch_set_tadr:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl dmac_ch_get_tadr\ndmac_ch_get_tadr:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl dmac_set_4_9_a\ndmac_set_4_9_a:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl dmac_get_4_9_a\ndmac_get_4_9_a:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl dmac_set_dpcr3\ndmac_set_dpcr3:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl dmac_get_dpcr3\ndmac_get_dpcr3:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl dmac_set_dicr\ndmac_set_dicr:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl dmac_get_dicr\ndmac_get_dicr:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl dmac_set_dicr2\ndmac_set_dicr2:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl dmac_get_dicr2\ndmac_get_dicr2:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl dmac_set_BF80157C\ndmac_set_BF80157C:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl dmac_get_BF80157C\ndmac_get_BF80157C:\n.word 0x03e00008\n.word 0x24000019\n",
    ".globl dmac_set_BF801578\ndmac_set_BF801578:\n.word 0x03e00008\n.word 0x2400001a\n",
    ".globl dmac_get_BF801578\ndmac_get_BF801578:\n.word 0x03e00008\n.word 0x2400001b\n",
    ".globl dmac_set_dma_chained_spu_sif0\ndmac_set_dma_chained_spu_sif0:\n.word 0x03e00008\n.word 0x2400001d\n",
    ".globl dmac_set_dma_sif0\ndmac_set_dma_sif0:\n.word 0x03e00008\n.word 0x2400001e\n",
    ".globl dmac_set_dma_sif1\ndmac_set_dma_sif1:\n.word 0x03e00008\n.word 0x2400001f\n",
    ".word 0, 0\n",
);

/// Export-table header (`struct irx_export_table` in irx.h); the
/// function-pointer entries follow it in memory.
#[repr(C)]
pub struct IrxExportTable {
    /// `EXPORT_MAGIC` (0x41c00000).
    pub magic: u32,
    /// Next table in the library list.
    pub next: *mut IrxExportTable,
    /// Version packed as `(major & 0xff) << 8 | (minor & 0xff)`.
    pub version: u16,
    /// Mode (0).
    pub mode: u16,
    /// Library name (8 bytes, NUL-padded).
    pub name: [u8; 8],
}

// NOTE: the loadcore import table itself lives in
// prussia_iop_kernel::imports (it already carries FlushIcache/
// FlushDcache); RegisterLibraryEntries/ReleaseLibraryEntries are
// declared there to avoid a duplicate `_imp_loadcore` table.

#[cfg(feature = "sio2-imports")]
extern "C" {
    /// Start a remote-control SIO2 transfer
    /// (`sio2_rm_transfer_init`, sio2man ordinal 49 in the
    /// rsio2man v2.3 table; against `prussia_iop_sio2man` this
    /// resolves to the pad transfer init alias, which upstream
    /// shares the same semaphore-wait body).
    pub fn sio2_rm_transfer_init() -> ();
    /// Start a memory-card SIO2 transfer (`sio2_mc_transfer_init`,
    /// sio2man ordinal 24).
    pub fn sio2_mc_transfer_init() -> ();
    /// Run a queued SIO2 transfer (`sio2_transfer`, sio2man
    /// ordinal 25); the argument is an opaque
    /// `sio2_transfer_data_t` owned by the caller.
    pub fn sio2_transfer(td: *mut c_void) -> i32;
    /// Release the SIO2 transfer (`sio2_transfer_reset`, sio2man
    /// ordinal 26).
    pub fn sio2_transfer_reset() -> ();
    /// Select the multitap slot for a transfer
    /// (`sio2_mtap_change_slot`, sio2man ordinal 57).
    pub fn sio2_mtap_change_slot(arg: *mut i32) -> i32;
    /// `sio2_stat70_get2` (sio2man ordinal 34).
    pub fn sio2_stat70_get2() -> u32;
    /// `sio2_pad_transfer_init2` (sio2man ordinal 46).
    pub fn sio2_pad_transfer_init2() -> ();
    /// `sio2_transfer2` (sio2man ordinal 51); argument is an
    /// opaque `sio2_transfer_data_t`.
    pub fn sio2_transfer2(td: *mut c_void) -> i32;
    /// `sio2_transfer_reset2` (sio2man ordinal 52).
    pub fn sio2_transfer_reset2() -> ();
    /// `sio2_mtap_get_slot_max` (sio2man ordinal 58).
    pub fn sio2_mtap_get_slot_max(port: i32) -> i32;
    /// `sio2_mtap_update_slots` (sio2man ordinal 60).
    pub fn sio2_mtap_update_slots() -> ();
    /// `sio2_mtap_transfer_init` (sio2man ordinal 48).
    pub fn sio2_mtap_transfer_init() -> ();
    /// Register the multitap change-slot callback
    /// (`sio2_mtap_change_slot_set`, ordinal 53).
    pub fn sio2_mtap_change_slot_set(cb: Option<MtapChangeSlotCb>) -> ();
    /// Register the multitap slot-max callback
    /// (`sio2_mtap_get_slot_max_set`, ordinal 54).
    pub fn sio2_mtap_get_slot_max_set(cb: Option<MtapGetSlotMaxCb>) -> ();
    /// Register the second multitap slot-max callback
    /// (`sio2_mtap_get_slot_max2_set`, ordinal 55).
    pub fn sio2_mtap_get_slot_max2_set(cb: Option<MtapGetSlotMaxCb>) -> ();
    /// Register the multitap slot-update callback
    /// (`sio2_mtap_update_slots_set`, ordinal 56).
    pub fn sio2_mtap_update_slots_set(cb: Option<MtapUpdateSlotsCb>) -> ();
}

/// Multitap change-slot callback (`sio2_mtap_change_slot_cb_t`):
/// `arg[0..4]` = requested slots (-1 = untouched port),
/// `arg[4..8]` = results (1 ok, -1 fail, 0 untouched);
/// returns nonzero when every requested change succeeded.
pub type MtapChangeSlotCb = extern "C" fn(*mut i32) -> i32;

/// Multitap slot-max callback (`sio2_mtap_get_slot_max_cb_t`).
pub type MtapGetSlotMaxCb = extern "C" fn(i32) -> i32;

/// Multitap slot-update callback (`sio2_mtap_update_slots_t`).
pub type MtapUpdateSlotsCb = extern "C" fn();

#[cfg(feature = "sio2-imports")]
// rsio2man import table (version 2.3): sio2_mc_transfer_init=24,
// sio2_transfer=25, sio2_transfer_reset=26, sio2_mtap_change_slot=57.
// Ordinals are the sio2man v2.7 export indices (see xsio2man.h /
// rsio2man.h in ps2sdk).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sio2man\n",
    "_imp_sio2man:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0203\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\"\n",
    ".globl sio2_rm_transfer_init\n",
    "sio2_rm_transfer_init:\n",
    ".word 0x03e00008\n",
    ".word 0x24000031\n",
    ".globl sio2_mc_transfer_init\n",
    "sio2_mc_transfer_init:\n",
    ".word 0x03e00008\n",
    ".word 0x24000018\n",
    ".globl sio2_transfer\n",
    "sio2_transfer:\n",
    ".word 0x03e00008\n",
    ".word 0x24000019\n",
    ".globl sio2_transfer_reset\n",
    "sio2_transfer_reset:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001a\n",
    ".globl sio2_mtap_change_slot\n",
    "sio2_mtap_change_slot:\n",
    ".word 0x03e00008\n",
    ".word 0x24000039\n",
    ".globl sio2_stat70_get2\n",
    "sio2_stat70_get2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000022\n",
    ".globl sio2_pad_transfer_init2\n",
    "sio2_pad_transfer_init2:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002e\n",
    ".globl sio2_transfer2\n",
    "sio2_transfer2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000033\n",
    ".globl sio2_transfer_reset2\n",
    "sio2_transfer_reset2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000034\n",
    ".globl sio2_mtap_get_slot_max\n",
    "sio2_mtap_get_slot_max:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003a\n",
    ".globl sio2_mtap_update_slots\n",
    "sio2_mtap_update_slots:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003c\n",
    ".globl sio2_mtap_transfer_init\n",
    "sio2_mtap_transfer_init:\n",
    ".word 0x03e00008\n",
    ".word 0x24000030\n",
    ".globl sio2_mtap_change_slot_set\n",
    "sio2_mtap_change_slot_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000035\n",
    ".globl sio2_mtap_get_slot_max_set\n",
    "sio2_mtap_get_slot_max_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000036\n",
    ".globl sio2_mtap_get_slot_max2_set\n",
    "sio2_mtap_get_slot_max2_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000037\n",
    ".globl sio2_mtap_update_slots_set\n",
    "sio2_mtap_update_slots_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000038\n",
    ".word 0, 0\n",
);

#[cfg(feature = "sio2-imports-v1")]
extern "C" {
    /// `sio2_stat70_get2` (xsio2man v1.2 ordinal 34).
    pub fn sio2_stat70_get2() -> u32;
    /// `sio2_pad_transfer_init2` (xsio2man v1.2 ordinal 46).
    pub fn sio2_pad_transfer_init2() -> ();
    /// `sio2_mc_transfer_init2` (xsio2man v1.2 ordinal 47).
    pub fn sio2_mc_transfer_init2() -> ();
    /// `sio2_mtap_transfer_init` (xsio2man v1.2 ordinal 48).
    pub fn sio2_mtap_transfer_init() -> ();
    /// `sio2_transfer2` (xsio2man v1.2 ordinal 49); argument
    /// is an opaque `sio2_transfer_data_t`.
    pub fn sio2_transfer2(td: *mut c_void) -> i32;
    /// `sio2_transfer_reset2` (xsio2man v1.2 ordinal 50).
    pub fn sio2_transfer_reset2() -> ();
    /// Register the multitap change-slot callback
    /// (`sio2_mtap_change_slot_set`, xsio2man v1.2 ordinal 51).
    pub fn sio2_mtap_change_slot_set(cb: Option<MtapChangeSlotCb>) -> ();
    /// Register the multitap slot-max callback
    /// (`sio2_mtap_get_slot_max_set`, xsio2man v1.2 ordinal 52).
    pub fn sio2_mtap_get_slot_max_set(cb: Option<MtapGetSlotMaxCb>) -> ();
    /// Register the second multitap slot-max callback
    /// (`sio2_mtap_get_slot_max2_set`, xsio2man v1.2 ordinal 53).
    pub fn sio2_mtap_get_slot_max2_set(cb: Option<MtapGetSlotMaxCb>) -> ();
    /// Register the multitap slot-update callback
    /// (`sio2_mtap_update_slots_set`, xsio2man v1.2 ordinal 54).
    pub fn sio2_mtap_update_slots_set(cb: Option<MtapUpdateSlotsCb>) -> ();
    /// `sio2_mtap_change_slot` (xsio2man v1.2 ordinal 55).
    pub fn sio2_mtap_change_slot(arg: *mut i32) -> i32;
    /// `sio2_mtap_get_slot_max` (xsio2man v1.2 ordinal 56).
    pub fn sio2_mtap_get_slot_max(port: i32) -> i32;
    /// `sio2_mtap_get_slot_max2` (xsio2man v1.2 ordinal 57).
    pub fn sio2_mtap_get_slot_max2(port: i32) -> i32;
    /// `sio2_mtap_update_slots` (xsio2man v1.2 ordinal 58).
    pub fn sio2_mtap_update_slots() -> ();
}

// xsio2man import table (version 1.2, SDK 1.4): stat70_get2=34,
// pad_transfer_init2=46, mc_transfer_init2=47,
// mtap_transfer_init=48, transfer2=49, reset2=50,
// change_slot_set=51, get_slot_max_set=52, get_slot_max2_set=53,
// update_slots_set=54, change_slot=55, get_slot_max=56,
// get_slot_max2=57, update_slots=58. Ordinals are the v1.2 export
// indices (`I_*` in xsio2man.h); consumed by the mtapman-1400
// flavor (built without SIO2MAN_V2).
#[cfg(feature = "sio2-imports-v1")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sio2man\n",
    "_imp_sio2man:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"sio2man\\0\\0\"\n",
    ".globl sio2_stat70_get2\n",
    "sio2_stat70_get2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000022\n",
    ".globl sio2_pad_transfer_init2\n",
    "sio2_pad_transfer_init2:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002e\n",
    ".globl sio2_mc_transfer_init2\n",
    "sio2_mc_transfer_init2:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002f\n",
    ".globl sio2_mtap_transfer_init\n",
    "sio2_mtap_transfer_init:\n",
    ".word 0x03e00008\n",
    ".word 0x24000030\n",
    ".globl sio2_transfer2\n",
    "sio2_transfer2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000031\n",
    ".globl sio2_transfer_reset2\n",
    "sio2_transfer_reset2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000032\n",
    ".globl sio2_mtap_change_slot_set\n",
    "sio2_mtap_change_slot_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000033\n",
    ".globl sio2_mtap_get_slot_max_set\n",
    "sio2_mtap_get_slot_max_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000034\n",
    ".globl sio2_mtap_get_slot_max2_set\n",
    "sio2_mtap_get_slot_max2_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000035\n",
    ".globl sio2_mtap_update_slots_set\n",
    "sio2_mtap_update_slots_set:\n",
    ".word 0x03e00008\n",
    ".word 0x24000036\n",
    ".globl sio2_mtap_change_slot\n",
    "sio2_mtap_change_slot:\n",
    ".word 0x03e00008\n",
    ".word 0x24000037\n",
    ".globl sio2_mtap_get_slot_max\n",
    "sio2_mtap_get_slot_max:\n",
    ".word 0x03e00008\n",
    ".word 0x24000038\n",
    ".globl sio2_mtap_get_slot_max2\n",
    "sio2_mtap_get_slot_max2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000039\n",
    ".globl sio2_mtap_update_slots\n",
    "sio2_mtap_update_slots:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003a\n",
    ".word 0, 0\n",
);

/// Memory-card command handler signature registered with secrman
/// (`McCommandHandler_t` in ps2sdk `secrman.h`); the transfer
/// argument is an opaque `sio2_transfer_data_t`.
pub type McCommandHandler = extern "C" fn(i32, i32, *mut c_void) -> i32;

/// Memory-card device-id handler (`McDevIDHandler_t`).
pub type McDevIdHandler = extern "C" fn(i32, i32) -> i32;

#[cfg(feature = "secrman-imports")]
extern "C" {
    /// Register the card command handler (`SecrSetMcCommandHandler`,
    /// secrman ordinal 4).
    pub fn SecrSetMcCommandHandler(handler: Option<McCommandHandler>) -> ();
    /// Register the card device-id handler (`SecrSetMcDevIDHandler`,
    /// secrman ordinal 5).
    pub fn SecrSetMcDevIdHandler(handler: Option<McDevIdHandler>) -> ();
    /// Authenticate a memory card (`SecrAuthCard`, secrman
    /// ordinal 6); nonzero on success.
    pub fn SecrAuthCard(port: i32, slot: i32, cnum: i32) -> i32;
    /// `SecrDiskBootHeader` (secrman ordinal 11).
    pub fn SecrDiskBootHeader(buffer: *mut c_void, bittable: *mut c_void, psize: *mut i32) -> i32;
    /// `SecrDiskBootBlock` (secrman ordinal 12).
    pub fn SecrDiskBootBlock(src: *const c_void, dst: *mut c_void, size: u32) -> i32;
    /// `SecrDownloadHeader` (secrman ordinal 14).
    pub fn SecrDownloadHeader(
        port: i32,
        slot: i32,
        buffer: *mut c_void,
        bittable: *mut c_void,
        psize: *mut i32,
    ) -> i32;
    /// `SecrDownloadBlock` (secrman ordinal 15).
    pub fn SecrDownloadBlock(block: *const c_void, size: u32) -> i32;
    /// `SecrDownloadGetKbit` (secrman ordinal 17).
    pub fn SecrDownloadGetKbit(port: i32, slot: i32, kbit: *mut c_void) -> i32;
    /// `SecrDownloadGetKc` (secrman ordinal 18).
    pub fn SecrDownloadGetKc(port: i32, slot: i32, kc: *mut c_void) -> i32;
    /// `SecrDownloadGetICVPS2` (secrman ordinal 19).
    pub fn SecrDownloadGetICVPS2(icvps2: *mut c_void) -> i32;
}

// secrman import table (version 1.4): SecrSetMcCommandHandler=4,
// SecrSetMcDevIDHandler=5, SecrAuthCard=6.
#[cfg(feature = "secrman-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_secrman\n",
    "_imp_secrman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0104\n",
    ".short 0\n",
    ".ascii \"secrman\\0\"\n",
    ".globl SecrSetMcCommandHandler\n",
    "SecrSetMcCommandHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl SecrSetMcDevIdHandler\n",
    "SecrSetMcDevIdHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl SecrAuthCard\n",
    "SecrAuthCard:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl SecrDiskBootHeader\n",
    "SecrDiskBootHeader:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl SecrDiskBootBlock\n",
    "SecrDiskBootBlock:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl SecrDownloadHeader\n",
    "SecrDownloadHeader:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl SecrDownloadBlock\n",
    "SecrDownloadBlock:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl SecrDownloadGetKbit\n",
    "SecrDownloadGetKbit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl SecrDownloadGetKc\n",
    "SecrDownloadGetKc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".globl SecrDownloadGetICVPS2\n",
    "SecrDownloadGetICVPS2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000013\n",
    ".word 0, 0\n",
);

/// CDVD real-time clock (`sceCdCLOCK` in libcdvd-common.h), 8 bytes
/// in packed BCD.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdClock {
    /// Status flags.
    pub stat: u8,
    /// Second (BCD).
    pub second: u8,
    /// Minute (BCD).
    pub minute: u8,
    /// Hour (BCD).
    pub hour: u8,
    /// Padding.
    pub pad: u8,
    /// Day (BCD).
    pub day: u8,
    /// Month (BCD).
    pub month: u8,
    /// Year since 2000 (BCD).
    pub year: u8,
}

#[cfg(feature = "cdvdman-imports")]
extern "C" {
    /// `sceCdInit` (cdvdman ordinal 4).
    pub fn sceCdInit(mode: i32) -> i32;
    /// `sceCdStandby` (cdvdman ordinal 5).
    pub fn sceCdStandby() -> i32;
    /// `sceCdRead` (cdvdman ordinal 6).
    pub fn sceCdRead(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32;
    /// `sceCdReadDVDV` (cdvdman ordinal 20). Upstream ps2sdk's
    /// exports.tab leaves slot 20 as `_retzero`, so this resolves
    /// to a zero return against ps2sdk-derived cdvdman builds.
    pub fn sceCdReadDVDV(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32;
    /// `sceCdSeek` (cdvdman ordinal 7).
    pub fn sceCdSeek(lbn: u32) -> i32;
    /// `sceCdGetError` (cdvdman ordinal 8).
    pub fn sceCdGetError() -> i32;
    /// `sceCdGetToc` (cdvdman ordinal 9).
    pub fn sceCdGetToc(toc: *mut u8) -> i32;
    /// `sceCdSearchFile` (cdvdman ordinal 10).
    pub fn sceCdSearchFile(file: *mut CdlFile, name: *const u8) -> i32;
    /// `sceCdSync` (cdvdman ordinal 11).
    pub fn sceCdSync(mode: i32) -> i32;
    /// `sceCdGetDiskType` (cdvdman ordinal 12).
    pub fn sceCdGetDiskType() -> i32;
    /// `sceCdDiskReady` (cdvdman ordinal 13).
    pub fn sceCdDiskReady(mode: i32) -> i32;
    /// `sceCdTrayReq` (cdvdman ordinal 14).
    pub fn sceCdTrayReq(param: i32, traychk: *mut u32) -> i32;
    /// `sceCdStop` (cdvdman ordinal 15).
    pub fn sceCdStop() -> i32;
    /// `sceCdPosToInt` (cdvdman ordinal 16).
    pub fn sceCdPosToInt(p: *const CdlLocCd) -> u32;
    /// `sceCdIntToPos` (cdvdman ordinal 17).
    pub fn sceCdIntToPos(i: u32, p: *mut CdlLocCd) -> *mut CdlLocCd;
    /// `sceCdRI` (cdvdman ordinal 22).
    pub fn sceCdRI(buffer: *mut u8, status: *mut u32) -> i32;
    /// `sceCdWI` (cdvdman ordinal 23).
    pub fn sceCdWI(buffer: *mut u8, status: *mut u32) -> i32;
    /// `sceCdReadClock` (cdvdman ordinal 24).
    pub fn sceCdReadClock(clock: *mut CdClock) -> i32;
    /// `sceCdWriteClock` (cdvdman ordinal 25).
    pub fn sceCdWriteClock(clock: *mut CdClock) -> i32;
    /// `sceCdStatus` (cdvdman ordinal 28).
    pub fn sceCdStatus() -> i32;
    /// `sceCdApplySCmd` (cdvdman ordinal 29).
    pub fn sceCdApplySCmd(cmd_num: u8, in_buff: *const c_void, in_size: u16, out_buff: *mut c_void) -> i32;
    /// `sceCdPause` (cdvdman ordinal 38).
    pub fn sceCdPause() -> i32;
    /// `sceCdBreak` (cdvdman ordinal 39).
    pub fn sceCdBreak() -> i32;
    /// `sceCdReadCDDA` (cdvdman ordinal 40).
    pub fn sceCdReadCDDA(lbn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode) -> i32;
    /// `sceCdGetReadPos` (cdvdman ordinal 44).
    pub fn sceCdGetReadPos() -> u32;
    /// `sceCdCtrlADout` (cdvdman ordinal 45).
    pub fn sceCdCtrlADout(mode: i32, status: *mut u32) -> i32;
    /// `sceCdNop` (cdvdman ordinal 46).
    pub fn sceCdNop() -> i32;
    /// `sceGetFsvRbuf` (cdvdman ordinal 47).
    pub fn sceGetFsvRbuf() -> *mut c_void;
    /// `sceCdSC` (cdvdman ordinal 50).
    pub fn sceCdSC(code: i32, param: *mut i32) -> i32;
    /// `sceCdstm0Cb` (cdvdman ordinal 48).
    pub fn sceCdstm0Cb(p: Option<CdstmCb>) -> i32;
    /// `sceCdstm1Cb` (cdvdman ordinal 49).
    pub fn sceCdstm1Cb(p: Option<CdstmCb>) -> i32;
    /// `sceCdStStop` (cdvdman ordinal 61).
    pub fn sceCdStStop() -> i32;
    /// `sceCdApplyNCmd` (cdvdman ordinal 54).
    pub fn sceCdApplyNCmd(cmd_num: u8, in_buff: *const c_void, in_size: u16) -> i32;
    /// `sceCdRead0` (cdvdman ordinal 62).
    pub fn sceCdRead0(lsn: u32, sectors: u32, buffer: *mut c_void, mode: *mut CdRMode, csec: i32, callback: *mut c_void) -> i32;
    /// `sceCdRV` (cdvdman ordinal 63).
    pub fn sceCdRV(lsn: u32, sectors: u32, buf: *mut c_void, mode: *mut CdRMode, arg5: i32, callback: *mut c_void) -> i32;
    /// `sceCdRM` (cdvdman ordinal 64).
    pub fn sceCdRM(buffer: *mut u8, status: *mut u32) -> i32;
    /// `sceCdReadChain` (cdvdman ordinal 66).
    pub fn sceCdReadChain(tag: *mut CdRChain, mode: *mut CdRMode) -> i32;
    /// `sceCdPowerOff` (cdvdman ordinal 74).
    pub fn sceCdPowerOff(status: *mut u32) -> i32;
    /// `sceCdMmode` (cdvdman ordinal 75).
    pub fn sceCdMmode(media: i32) -> i32;
    /// `sceCdReadGUID` (cdvdman ordinal 80).
    pub fn sceCdReadGUID(guid: *mut u64) -> i32;
    /// `sceCdSetTimeout` (cdvdman ordinal 81).
    pub fn sceCdSetTimeout(param: i32, timeout: i32) -> i32;
    /// `sceCdReadModelID` (cdvdman ordinal 82).
    pub fn sceCdReadModelID(id: *mut u32) -> i32;
    /// `sceCdReadDvdDualInfo` (cdvdman ordinal 83).
    pub fn sceCdReadDvdDualInfo(on_dual: *mut i32, layer1_start: *mut u32) -> i32;
    /// `sceCdLayerSearchFile` (cdvdman ordinal 84).
    pub fn sceCdLayerSearchFile(file: *mut CdlFile, name: *const u8, layer: i32) -> i32;
    /// `sceCdRE` (cdvdman ordinal 114).
    pub fn sceCdRE(lsn: u32, sectors: u32, buf: *mut c_void, mode: *mut CdRMode) -> i32;
    /// `sceCdDoesUniqueKeyExist` (cdvdman ordinal 179).
    pub fn sceCdDoesUniqueKeyExist(status: *mut u32) -> i32;
    /// `sceCdChgSys` (cdvdman ordinal 154).
    pub fn sceCdChgSys(sys: i32) -> i32;
    /// `sceCdBuzzerCtl` (cdvdman ordinal 165).
    pub fn sceCdBuzzerCtl(status: *mut u32) -> i32;
    /// `cdvdman_167_atapi2dragon` (cdvdman ordinal 167).
    pub fn cdvdman_167_atapi2dragon(inbuf: *mut u8, status: *mut u32) -> i32;
    /// `cdvdman_169_dragon2atapi` (cdvdman ordinal 169).
    pub fn cdvdman_169_dragon2atapi(outbuf: *mut u8, status: *mut u32) -> i32;
    /// `sceCdSetAtapiEjectCallback` (cdvdman ordinal 173).
    pub fn sceCdSetAtapiEjectCallback(
        cb: Option<extern "C" fn(i32, *mut c_void) -> i32>,
        userdata: *mut c_void,
    ) -> *mut c_void;
    /// `sceCdSetMediumRemoval` (cdvdman ordinal 175).
    pub fn sceCdSetMediumRemoval(wanted_val: u8, status: *mut u32) -> i32;
    /// `sceCdGetMediumRemoval` (cdvdman ordinal 177).
    pub fn sceCdGetMediumRemoval(param: *mut u32, status: *mut u32) -> i32;
    /// Read the CDVD clock without updating the cached copy
    /// (`sceCdRC`, cdvdman ordinal 51).
    pub fn sceCdRC(clock: *mut CdClock) -> i32;
}


/// CDVD read mode (`sceCdRMode` in libcdvd-common.h), 4 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdRMode {
    /// Retry count.
    pub trycount: u8,
    /// Spin control.
    pub spindlctrl: u8,
    /// Sector pattern.
    pub datapattern: u8,
    /// Padding.
    pub pad: u8,
}

/// Streaming-chunk callback (`sceCdstm0Cb`/`sceCdstm1Cb` argument).
pub type CdstmCb = extern "C" fn(i32);

/// `sceCdlFILE` (libcdvd-common.h), 32 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdlFile {
    /// File LSN.
    pub lsn: u32,
    /// File size.
    pub size: u32,
    /// File name.
    pub name: [u8; 16],
    /// Date bytes.
    pub date: [u8; 8],
}

const _: () = assert!(core::mem::size_of::<CdlFile>() == 32);

/// `sceCdlLOCCD` (libcdvd-common.h), 4 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CdlLocCd {
    /// Minute (BCD).
    pub minute: u8,
    /// Second (BCD).
    pub second: u8,
    /// Sector (BCD).
    pub sector: u8,
    /// Track.
    pub track: u8,
}

/// `sceCdRChain` (libcdvd-common.h), 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CdRChain {
    /// Sector to start from.
    pub lbn: u32,
    /// Sectors to read.
    pub sectors: u32,
    /// Buffer (bit 0: 1 = IOP).
    pub buffer: u32,
}

// cdvdman import table (version 1.1): sceCdRC=51; sceCdInit=4, sceCdStandby=5, sceCdRead=6, sceCdSeek=7, sceCdGetError=8, sceCdGetToc=9, sceCdSearchFile=10, sceCdSync=11, sceCdGetDiskType=12, sceCdDiskReady=13, sceCdTrayReq=14, sceCdStop=15, sceCdPosToInt=16, sceCdIntToPos=17, sceCdRI=22, sceCdReadClock=24, sceCdStatus=28, sceCdApplySCmd=29, sceCdPause=38, sceCdBreak=39, sceCdReadCDDA=40, sceCdGetReadPos=44, sceCdCtrlADout=45, sceCdNop=46, sceGetFsvRbuf=47, sceCdSC=50, sceCdApplyNCmd=54, sceCdRead0=62, sceCdRV=63, sceCdRM=64, sceCdReadChain=66, sceCdPowerOff=74, sceCdMmode=75, sceCdReadGUID=80, sceCdSetTimeout=81, sceCdReadModelID=82, sceCdReadDvdDualInfo=83, sceCdLayerSearchFile=84, sceCdRE=114, sceCdChgSys=154, sceCdBuzzerCtl=165, cdvdman_167_atapi2dragon=167, cdvdman_169_dragon2atapi=169, sceCdSetAtapiEjectCallback=173, sceCdSetMediumRemoval=175, sceCdGetMediumRemoval=177, sceCdDoesUniqueKeyExist=179.
#[cfg(feature = "cdvdman-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_cdvdman\n",
    "_imp_cdvdman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"cdvdman\\0\"\n",
    ".globl sceCdRC\n",
    "sceCdRC:\n",
    ".word 0x03e00008\n",
    ".word 0x24000033\n",
    ".globl sceCdInit\n",
    "sceCdInit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl sceCdStandby\n",
    "sceCdStandby:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl sceCdRead\n",
    "sceCdRead:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl sceCdSeek\n",
    "sceCdSeek:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceCdGetError\n",
    "sceCdGetError:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceCdGetToc\n",
    "sceCdGetToc:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl sceCdSearchFile\n",
    "sceCdSearchFile:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceCdSync\n",
    "sceCdSync:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl sceCdGetDiskType\n",
    "sceCdGetDiskType:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl sceCdDiskReady\n",
    "sceCdDiskReady:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl sceCdTrayReq\n",
    "sceCdTrayReq:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl sceCdStop\n",
    "sceCdStop:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl sceCdPosToInt\n",
    "sceCdPosToInt:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl sceCdIntToPos\n",
    "sceCdIntToPos:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl sceCdReadDVDV\n",
    "sceCdReadDVDV:\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".globl sceCdRI\n",
    "sceCdRI:\n",
    ".word 0x03e00008\n",
    ".word 0x24000016\n",
    ".globl sceCdWI\n",
    "sceCdWI:\n",
    ".word 0x03e00008\n",
    ".word 0x24000017\n",
    ".globl sceCdReadClock\n",
    "sceCdReadClock:\n",
    ".word 0x03e00008\n",
    ".word 0x24000018\n",
    ".globl sceCdWriteClock\n",
    "sceCdWriteClock:\n",
    ".word 0x03e00008\n",
    ".word 0x24000019\n",
    ".globl sceCdStatus\n",
    "sceCdStatus:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001c\n",
    ".globl sceCdApplySCmd\n",
    "sceCdApplySCmd:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001d\n",
    ".globl sceCdPause\n",
    "sceCdPause:\n",
    ".word 0x03e00008\n",
    ".word 0x24000026\n",
    ".globl sceCdBreak\n",
    "sceCdBreak:\n",
    ".word 0x03e00008\n",
    ".word 0x24000027\n",
    ".globl sceCdReadCDDA\n",
    "sceCdReadCDDA:\n",
    ".word 0x03e00008\n",
    ".word 0x24000028\n",
    ".globl sceCdGetReadPos\n",
    "sceCdGetReadPos:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002c\n",
    ".globl sceCdCtrlADout\n",
    "sceCdCtrlADout:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002d\n",
    ".globl sceCdNop\n",
    "sceCdNop:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002e\n",
    ".globl sceGetFsvRbuf\n",
    "sceGetFsvRbuf:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002f\n",
    ".globl sceCdSC\n",
    "sceCdSC:\n",
    ".word 0x03e00008\n",
    ".word 0x24000032\n",
    ".globl sceCdstm0Cb\n",
    "sceCdstm0Cb:\n",
    ".word 0x03e00008\n",
    ".word 0x24000030\n",
    ".globl sceCdstm1Cb\n",
    "sceCdstm1Cb:\n",
    ".word 0x03e00008\n",
    ".word 0x24000031\n",
    ".globl sceCdStStop\n",
    "sceCdStStop:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003d\n",
    ".globl sceCdApplyNCmd\n",
    "sceCdApplyNCmd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000036\n",
    ".globl sceCdRead0\n",
    "sceCdRead0:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003e\n",
    ".globl sceCdRV\n",
    "sceCdRV:\n",
    ".word 0x03e00008\n",
    ".word 0x2400003f\n",
    ".globl sceCdRM\n",
    "sceCdRM:\n",
    ".word 0x03e00008\n",
    ".word 0x24000040\n",
    ".globl sceCdReadChain\n",
    "sceCdReadChain:\n",
    ".word 0x03e00008\n",
    ".word 0x24000042\n",
    ".globl sceCdPowerOff\n",
    "sceCdPowerOff:\n",
    ".word 0x03e00008\n",
    ".word 0x2400004a\n",
    ".globl sceCdMmode\n",
    "sceCdMmode:\n",
    ".word 0x03e00008\n",
    ".word 0x2400004b\n",
    ".globl sceCdReadGUID\n",
    "sceCdReadGUID:\n",
    ".word 0x03e00008\n",
    ".word 0x24000050\n",
    ".globl sceCdSetTimeout\n",
    "sceCdSetTimeout:\n",
    ".word 0x03e00008\n",
    ".word 0x24000051\n",
    ".globl sceCdReadModelID\n",
    "sceCdReadModelID:\n",
    ".word 0x03e00008\n",
    ".word 0x24000052\n",
    ".globl sceCdReadDvdDualInfo\n",
    "sceCdReadDvdDualInfo:\n",
    ".word 0x03e00008\n",
    ".word 0x24000053\n",
    ".globl sceCdLayerSearchFile\n",
    "sceCdLayerSearchFile:\n",
    ".word 0x03e00008\n",
    ".word 0x24000054\n",
    ".globl sceCdRE\n",
    "sceCdRE:\n",
    ".word 0x03e00008\n",
    ".word 0x24000072\n",
    ".globl sceCdChgSys\n",
    "sceCdChgSys:\n",
    ".word 0x03e00008\n",
    ".word 0x2400009a\n",
    ".globl sceCdBuzzerCtl\n",
    "sceCdBuzzerCtl:\n",
    ".word 0x03e00008\n",
    ".word 0x240000a5\n",
    ".globl cdvdman_167_atapi2dragon\n",
    "cdvdman_167_atapi2dragon:\n",
    ".word 0x03e00008\n",
    ".word 0x240000a7\n",
    ".globl cdvdman_169_dragon2atapi\n",
    "cdvdman_169_dragon2atapi:\n",
    ".word 0x03e00008\n",
    ".word 0x240000a9\n",
    ".globl sceCdSetAtapiEjectCallback\n",
    "sceCdSetAtapiEjectCallback:\n",
    ".word 0x03e00008\n",
    ".word 0x240000ad\n",
    ".globl sceCdSetMediumRemoval\n",
    "sceCdSetMediumRemoval:\n",
    ".word 0x03e00008\n",
    ".word 0x240000af\n",
    ".globl sceCdGetMediumRemoval\n",
    "sceCdGetMediumRemoval:\n",
    ".word 0x03e00008\n",
    ".word 0x240000b1\n",
    ".globl sceCdDoesUniqueKeyExist\n",
    "sceCdDoesUniqueKeyExist:\n",
    ".word 0x03e00008\n",
    ".word 0x240000b3\n",
    ".word 0, 0\n",
);

/// Kelf-path check callback (`CheckKelfPath_callback_t` in
/// `modload.h`): decide whether `filename` is handled, and if
/// so report its card port/slot.
pub type CheckKelfPathCallback = extern "C" fn(*const u8, *mut i32, *mut i32) -> i32;

/// `ModuleStatus` (xmodload.h): module status snapshot.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ModuleStatus {
    /// Module name.
    pub name: [u8; 56],
    /// Version word.
    pub version: u16,
    /// Flags word.
    pub flags: u16,
    /// Module id.
    pub id: i32,
    /// Entry address.
    pub entry_addr: u32,
    /// GP value.
    pub gp_value: u32,
    /// Text address.
    pub text_addr: u32,
    /// Text size.
    pub text_size: u32,
    /// Data size.
    pub data_size: u32,
    /// BSS size.
    pub bss_size: u32,
    /// Reserved words.
    pub lreserve: [u32; 2],
}

extern "C" {
    /// Load and start a module (`LoadStartModule`, modload
    /// ordinal 7).
    pub fn LoadStartModule(name: *const u8, arglen: i32, args: *const u8, result: *mut i32) -> i32;
    /// Query module status (`ReferModuleStatus`, xmodload
    /// ordinal 17).
    pub fn ReferModuleStatus(modid: i32, status: *mut ModuleStatus) -> i32;
    /// Stop a module (`StopModule`, ordinal 20).
    pub fn StopModule(modid: i32, arglen: i32, args: *const u8, result: *mut i32) -> i32;
    /// Unload a module (`UnloadModule`, ordinal 21).
    pub fn UnloadModule(modid: i32) -> i32;
    /// Register the kelf path callback (`SetCheckKelfPathCallback`,
    /// modload ordinal 13).
    pub fn SetCheckKelfPathCallback(callback: Option<CheckKelfPathCallback>) -> ();
    /// Register secrman's KELF boot callbacks
    /// (`SetSecrmanCallbacks`, modload ordinal 12): card-boot-file,
    /// disk-boot-file and loadfile-callbacks getter fn pointers.
    pub fn SetSecrmanCallbacks(
        card_boot_file: *mut c_void,
        disk_boot_file: *mut c_void,
        get_callbacks: *mut c_void,
    ) -> ();
}

// modload import table (version 1.1): SetCheckKelfPathCallback=13.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_modload\n",
    "_imp_modload:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"modload\\0\"\n",
    ".globl LoadStartModule\n",
    "LoadStartModule:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl ReferModuleStatus\n",
    "ReferModuleStatus:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl StopModule\n",
    "StopModule:\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".globl UnloadModule\n",
    "UnloadModule:\n",
    ".word 0x03e00008\n",
    ".word 0x24000015\n",
    ".globl SetCheckKelfPathCallback\n",
    "SetCheckKelfPathCallback:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl SetSecrmanCallbacks\n",
    "SetSecrmanCallbacks:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".word 0, 0\n",
);

#[cfg(feature = "mcman-imports")]
extern "C" {
    /// `McDetectCard` (mcman ordinal 5).
    pub fn McDetectCard(port: i32, slot: i32) -> i32;
    /// `McOpen` (6).
    pub fn McOpen(port: i32, slot: i32, name: *const u8, flags: i32) -> i32;
    /// `McClose` (7).
    pub fn McClose(fd: i32) -> i32;
    /// `McRead` (8).
    pub fn McRead(fd: i32, buf: *mut u8, length: i32) -> i32;
    /// `McWrite` (9).
    pub fn McWrite(fd: i32, buf: *const u8, length: i32) -> i32;
    /// `McSeek` (10).
    pub fn McSeek(fd: i32, offset: i32, origin: i32) -> i32;
    /// `McFormat` (11).
    pub fn McFormat(port: i32, slot: i32) -> i32;
    /// `McGetDir` (12).
    pub fn McGetDir(
        port: i32,
        slot: i32,
        dirname: *const u8,
        flags: i32,
        maxent: i32,
        info: *mut c_void,
    ) -> i32;
    /// `McDelete` (13).
    pub fn McDelete(port: i32, slot: i32, name: *const u8, flags: i32) -> i32;
    /// `McFlush` (14).
    pub fn McFlush(fd: i32) -> i32;
    /// `McChDir` (15).
    pub fn McChDir(port: i32, slot: i32, newdir: *const u8, currentdir: *mut u8) -> i32;
    /// `McSetFileInfo` (16).
    pub fn McSetFileInfo(
        port: i32,
        slot: i32,
        name: *const u8,
        info: *mut c_void,
        flags: i32,
    ) -> i32;
    /// `McEraseBlock2` (17).
    pub fn McEraseBlock2(
        port: i32,
        slot: i32,
        block: i32,
        pagebuf: *mut *mut c_void,
        eccbuf: *mut c_void,
    ) -> i32;
    /// `McReadPage` (18).
    pub fn McReadPage(port: i32, slot: i32, page: i32, buf: *mut u8) -> i32;
    /// `McWritePage` (19).
    pub fn McWritePage(port: i32, slot: i32, page: i32, pagebuf: *const u8, eccbuf: *const u8) -> i32;
    /// `McDataChecksum` (20).
    pub fn McDataChecksum(buf: *const u8, ecc: *mut u8) -> ();
    /// `McDetectCard2` (21).
    pub fn McDetectCard2(port: i32, slot: i32) -> i32;
    /// `McGetFormat` (22).
    pub fn McGetFormat(port: i32, slot: i32) -> i32;
    /// `McGetEntSpace` (23).
    pub fn McGetEntSpace(port: i32, slot: i32, dirname: *const u8) -> i32;
    /// `McReplaceBadBlock` (24).
    pub fn McReplaceBadBlock() -> i32;
    /// `McReadPS1PDACard` (29).
    pub fn McReadPS1PDACard(port: i32, slot: i32, page: i32, buf: *mut u8) -> i32;
    /// `McWritePS1PDACard` (30).
    pub fn McWritePS1PDACard(port: i32, slot: i32, page: i32, buf: *const u8) -> i32;
    /// `McUnformat` (36).
    pub fn McUnformat(port: i32, slot: i32) -> i32;
    /// `McRetOnly` (37).
    pub fn McRetOnly(fd: i32) -> i32;
    /// `McGetFreeClusters` (38).
    pub fn McGetFreeClusters(port: i32, slot: i32) -> i32;
    /// `McGetMcType` (39).
    pub fn McGetMcType(port: i32, slot: i32) -> i32;
    /// `McGetModuleInfo` (42).
    pub fn McGetModuleInfo() -> *const crate::IrxId;
    /// `McCheckBlock` (45).
    pub fn McCheckBlock(port: i32, slot: i32, block: i32) -> i32;
}

// mcman import table (version 2.3, XMCMAN): ordinals per
// ps2sdk mcman.h (see the extern block above).
#[cfg(feature = "mcman-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_mcman\n",
    "_imp_mcman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0203\n",
    ".short 0\n",
    ".ascii \"mcman\\0\\0\\0\"\n",
    ".globl McDetectCard\nMcDetectCard:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl McOpen\nMcOpen:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl McClose\nMcClose:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl McRead\nMcRead:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl McWrite\nMcWrite:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl McSeek\nMcSeek:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl McFormat\nMcFormat:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl McGetDir\nMcGetDir:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl McDelete\nMcDelete:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl McFlush\nMcFlush:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl McChDir\nMcChDir:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl McSetFileInfo\nMcSetFileInfo:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl McEraseBlock2\nMcEraseBlock2:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl McReadPage\nMcReadPage:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl McWritePage\nMcWritePage:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl McDataChecksum\nMcDataChecksum:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl McDetectCard2\nMcDetectCard2:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl McGetFormat\nMcGetFormat:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl McGetEntSpace\nMcGetEntSpace:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl McReplaceBadBlock\nMcReplaceBadBlock:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl McReadPS1PDACard\nMcReadPS1PDACard:\n.word 0x03e00008\n.word 0x2400001d\n",
    ".globl McWritePS1PDACard\nMcWritePS1PDACard:\n.word 0x03e00008\n.word 0x2400001e\n",
    ".globl McUnformat\nMcUnformat:\n.word 0x03e00008\n.word 0x24000024\n",
    ".globl McRetOnly\nMcRetOnly:\n.word 0x03e00008\n.word 0x24000025\n",
    ".globl McGetFreeClusters\nMcGetFreeClusters:\n.word 0x03e00008\n.word 0x24000026\n",
    ".globl McGetMcType\nMcGetMcType:\n.word 0x03e00008\n.word 0x24000027\n",
    ".globl McGetModuleInfo\nMcGetModuleInfo:\n.word 0x03e00008\n.word 0x2400002a\n",
    ".globl McCheckBlock\nMcCheckBlock:\n.word 0x03e00008\n.word 0x2400002d\n",
    ".word 0, 0\n",
);

/// Vblank handler (`vblank.h`): called (start=0) at vblank start
/// and (start=1) at vblank end with the registered userdata;
/// returns a nonzero/letter value propagated by the vblank lib.
pub type VblankHandler = extern "C" fn(*mut c_void) -> i32;

extern "C" {
    /// Block until the next vblank start (`WaitVblankStart`,
    /// vblank ordinal 4).
    pub fn WaitVblankStart() -> ();
    /// Block until the end of the current vblank
    /// (`WaitVblankEnd`, vblank ordinal 5).
    pub fn WaitVblankEnd() -> ();
    /// Block until the next vblank (full cycle, `WaitVblank`,
    /// vblank ordinal 6).
    pub fn WaitVblank() -> ();
    /// Block until vblank ends (`WaitNonVblank`, vblank ordinal 7).
    pub fn WaitNonVblank() -> ();
    /// Register a vblank handler (`RegisterVblankHandler`,
    /// vblank ordinal 8).
    pub fn RegisterVblankHandler(
        startend: i32,
        priority: i32,
        handler: VblankHandler,
        userdata: *mut c_void,
    ) -> i32;
    /// Release a registered handler (`ReleaseVblankHandler`,
    /// vblank ordinal 9).
    pub fn ReleaseVblankHandler(startend: i32, handler: VblankHandler) -> i32;
}

// vblank import table (version 1.1): RegisterVblankHandler=8,
// ReleaseVblankHandler=9.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_vblank\n",
    "_imp_vblank:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"vblank\\0\\0\"\n",
    ".globl WaitVblankStart\n",
    "WaitVblankStart:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl WaitVblankEnd\nWaitVblankEnd:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl WaitVblank\nWaitVblank:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl WaitNonVblank\nWaitNonVblank:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl RegisterVblankHandler\n",
    "RegisterVblankHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl ReleaseVblankHandler\n",
    "ReleaseVblankHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".word 0, 0\n",
);

/// `iox_stat_t` (iox_stat.h), 64 bytes, 64-aligned.
#[repr(C, align(64))]
#[derive(Clone, Copy, Default)]
pub struct IoxStat {
    /// Mode bits.
    pub mode: u32,
    /// Attributes.
    pub attr: u32,
    /// Size (low).
    pub size: u32,
    /// Creation time bytes.
    pub ctime: [u8; 8],
    /// Access time bytes.
    pub atime: [u8; 8],
    /// Modification time bytes.
    pub mtime: [u8; 8],
    /// Size (high).
    pub hisize: u32,
    /// Private words.
    pub private: [u32; 6],
}

const _: () = assert!(core::mem::size_of::<IoxStat>() == 64);

/// `iox_dirent_t` (iox_stat.h): stat + name[256] + privdata.
#[repr(C)]
pub struct IoxDirent {
    /// Entry stat.
    pub stat: IoxStat,
    /// Entry name.
    pub name: [u8; 256],
    /// Driver-private pointer.
    pub privdata: *mut c_void,
}

/// Opaque iomanX device (`iomanX_iop_device_t`); layout mirrors
/// `iop_device_t` (name/type/version/desc/ops pointers).
pub type IoxDevice = c_void;

extern "C" {
    /// `iomanX_GetDeviceList` (iomanx ordinal 3): null-terminated
    /// device pointer array.
    pub fn iomanX_GetDeviceList() -> *mut *mut IoxDevice;
    /// `iomanX_open` (4). Variadic upstream; mode passed here.
    pub fn iomanX_open(name: *const u8, flags: i32, mode: i32) -> i32;
    /// `iomanX_close` (5).
    pub fn iomanX_close(fd: i32) -> i32;
    /// `iomanX_read` (6).
    pub fn iomanX_read(fd: i32, ptr: *mut c_void, size: i32) -> i32;
    /// `iomanX_write` (7).
    pub fn iomanX_write(fd: i32, ptr: *const c_void, size: i32) -> i32;
    /// `iomanX_lseek` (8).
    pub fn iomanX_lseek(fd: i32, offset: i32, mode: i32) -> i32;
    /// `iomanX_ioctl` (9).
    pub fn iomanX_ioctl(fd: i32, cmd: i32, param: *mut c_void) -> i32;
    /// `iomanX_remove` (10).
    pub fn iomanX_remove(name: *const u8) -> i32;
    /// `iomanX_mkdir` (11).
    pub fn iomanX_mkdir(path: *const u8, mode: i32) -> i32;
    /// `iomanX_rmdir` (12).
    pub fn iomanX_rmdir(path: *const u8) -> i32;
    /// `iomanX_dopen` (13).
    pub fn iomanX_dopen(path: *const u8) -> i32;
    /// `iomanX_dclose` (14).
    pub fn iomanX_dclose(fd: i32) -> i32;
    /// `iomanX_dread` (15); buffer is an `IoxDirent`.
    pub fn iomanX_dread(fd: i32, buf: *mut IoxDirent) -> i32;
    /// `iomanX_getstat` (16); buffer is an `IoxStat`.
    pub fn iomanX_getstat(name: *const u8, stat: *mut IoxStat) -> i32;
    /// `iomanX_chstat` (17).
    pub fn iomanX_chstat(name: *const u8, stat: *const IoxStat, mask: u32) -> i32;
    /// `iomanX_format` (18).
    pub fn iomanX_format(dev: *const u8, blockdev: *const u8, arg: *mut c_void, arglen: i32) -> i32;
    /// `iomanX_AddDrv` (20).
    pub fn iomanX_AddDrv(device: *const c_void) -> i32;
    /// `iomanX_DelDrv` (21).
    pub fn iomanX_DelDrv(name: *const u8) -> i32;
    /// `iomanX_rename` (25).
    pub fn iomanX_rename(old: *const u8, new_: *const u8) -> i32;
    /// `iomanX_chdir` (26).
    pub fn iomanX_chdir(name: *const u8) -> i32;
    /// `iomanX_sync` (27).
    pub fn iomanX_sync(dev: *const u8, flag: i32) -> i32;
    /// `iomanX_mount` (28).
    pub fn iomanX_mount(fsname: *const u8, devname: *const u8, flag: i32, arg: *mut c_void, arglen: i32) -> i32;
    /// `iomanX_umount` (29).
    pub fn iomanX_umount(fsname: *const u8) -> i32;
    /// `iomanX_lseek64` (30).
    pub fn iomanX_lseek64(fd: i32, offset: i64, whence: i32) -> i64;
    /// `iomanX_devctl` (31).
    pub fn iomanX_devctl(name: *const u8, cmd: i32, arg: *mut c_void, arglen: u32, buf: *mut c_void, buflen: u32) -> i32;
    /// `iomanX_symlink` (32).
    pub fn iomanX_symlink(old: *const u8, new_: *const u8) -> i32;
    /// `iomanX_readlink` (33).
    pub fn iomanX_readlink(path: *const u8, buf: *mut u8, buflen: u32) -> i32;
    /// `iomanX_ioctl2` (34).
    pub fn iomanX_ioctl2(fd: i32, cmd: i32, arg: *mut c_void, arglen: u32, buf: *mut c_void, buflen: u32) -> i32;
    /// `iomanX_GetDevType` (22).
    pub fn iomanX_GetDevType(fd: i32) -> u32;
    /// `iomanX_StdioInit` (23).
    pub fn iomanX_StdioInit(mode: i32);
}

// iomanx import table (version 1.1): GetDeviceList=3, open=4, close=5,
// read=6, write=7, lseek=8, ioctl=9, remove=10, mkdir=11, rmdir=12,
// dopen=13, dclose=14, dread=15, getstat=16, chstat=17, format=18,
// AddDrv=20, DelDrv=21, rename=25, chdir=26, sync=27, mount=28,
// umount=29, lseek64=30, devctl=31, symlink=32, readlink=33, ioctl2=34.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_iomanx\n",
    "_imp_iomanx:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"iomanx\\0\\0\"\n",
    ".globl iomanX_GetDeviceList\n",
    "iomanX_GetDeviceList:\n",
    ".word 0x03e00008\n",
    ".word 0x24000003\n",
    ".globl iomanX_open\n",
    "iomanX_open:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl iomanX_close\n",
    "iomanX_close:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl iomanX_read\n",
    "iomanX_read:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl iomanX_write\n",
    "iomanX_write:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl iomanX_lseek\n",
    "iomanX_lseek:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl iomanX_ioctl\n",
    "iomanX_ioctl:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl iomanX_remove\n",
    "iomanX_remove:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl iomanX_mkdir\n",
    "iomanX_mkdir:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl iomanX_rmdir\n",
    "iomanX_rmdir:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl iomanX_dopen\n",
    "iomanX_dopen:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl iomanX_dclose\n",
    "iomanX_dclose:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl iomanX_dread\n",
    "iomanX_dread:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl iomanX_getstat\n",
    "iomanX_getstat:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl iomanX_chstat\n",
    "iomanX_chstat:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl iomanX_format\n",
    "iomanX_format:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".globl iomanX_AddDrv\n",
    "iomanX_AddDrv:\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".globl iomanX_DelDrv\n",
    "iomanX_DelDrv:\n",
    ".word 0x03e00008\n",
    ".word 0x24000015\n",
    ".globl iomanX_rename\n",
    "iomanX_rename:\n",
    ".word 0x03e00008\n",
    ".word 0x24000019\n",
    ".globl iomanX_chdir\n",
    "iomanX_chdir:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001a\n",
    ".globl iomanX_sync\n",
    "iomanX_sync:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001b\n",
    ".globl iomanX_mount\n",
    "iomanX_mount:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001c\n",
    ".globl iomanX_umount\n",
    "iomanX_umount:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001d\n",
    ".globl iomanX_lseek64\n",
    "iomanX_lseek64:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001e\n",
    ".globl iomanX_devctl\n",
    "iomanX_devctl:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001f\n",
    ".globl iomanX_symlink\n",
    "iomanX_symlink:\n",
    ".word 0x03e00008\n",
    ".word 0x24000020\n",
    ".globl iomanX_readlink\n",
    "iomanX_readlink:\n",
    ".word 0x03e00008\n",
    ".word 0x24000021\n",
    ".globl iomanX_ioctl2\n",
    "iomanX_ioctl2:\n",
    ".word 0x03e00008\n",
    ".word 0x24000022\n",
    ".globl iomanX_GetDevType\niomanX_GetDevType:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl iomanX_StdioInit\niomanX_StdioInit:\n.word 0x03e00008\n.word 0x24000017\n",
    ".word 0, 0\n",
);

/// `flash_info_t` (fls.h): DEV9 expansion-bay flash geometry.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct FlashInfo {
    /// Device ID byte.
    pub id: u32,
    /// Capacity in Mbit.
    pub mbits: u32,
    /// Bytes per page.
    pub page_bytes: u32,
    /// Pages per block.
    pub block_pages: u32,
    /// Total blocks.
    pub blocks: u32,
}

const _: () = assert!(core::mem::size_of::<FlashInfo>() == 20);

#[cfg(feature = "extflash-imports")]
extern "C" {
    /// `flash_detect` (fls ordinal 4).
    pub fn flash_detect() -> i32;
    /// `flash_get_info` (fls ordinal 6).
    pub fn flash_get_info(info: *mut FlashInfo) -> i32;
    /// `flash_page_erase` (fls ordinal 7).
    pub fn flash_page_erase(info: *const FlashInfo, page: u32) -> i32;
    /// `flash_page_read` (fls ordinal 8).
    pub fn flash_page_read(info: *const FlashInfo, page: u32, count: u32, buf: *mut c_void) -> i32;
    /// `flash_page_write` (fls ordinal 9).
    pub fn flash_page_write(info: *const FlashInfo, page: u32, buf: *const c_void) -> i32;
}

// fls import table (version 1.1): detect=4, get_info=6,
// page_erase=7, page_read=8, page_write=9 (device_reset=5
// unused by consumers so far).
#[cfg(feature = "extflash-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_fls\n",
    "_imp_fls:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"fls\\0\\0\\0\\0\\0\"\n",
    ".globl flash_detect\n",
    "flash_detect:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl flash_get_info\n",
    "flash_get_info:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl flash_page_erase\n",
    "flash_page_erase:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl flash_page_read\n",
    "flash_page_read:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl flash_page_write\n",
    "flash_page_write:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".word 0, 0\n",
);

/// Block device (`struct block_device` in bdm.h).
#[repr(C)]
pub struct BlockDevice {
    /// Driver-private data.
    pub priv_: *mut c_void,
    /// Device name.
    pub name: *const u8,
    /// Device number.
    pub dev_nr: u32,
    /// Partition number (0 = whole device).
    pub par_nr: u32,
    /// Partition id/type byte.
    pub par_id: u8,
    /// Sector size in bytes.
    pub sector_size: u32,
    /// Starting sector.
    pub sector_offset: u64,
    /// Usable sector count.
    pub sector_count: u64,
    /// Sector read callback.
    pub read: Option<extern "C" fn(*mut BlockDevice, u64, *mut c_void, u16) -> i32>,
    /// Sector write callback.
    pub write: Option<extern "C" fn(*mut BlockDevice, u64, *const c_void, u16) -> i32>,
    /// Flush callback.
    pub flush: Option<extern "C" fn(*mut BlockDevice)>,
    /// Stop callback.
    pub stop: Option<extern "C" fn(*mut BlockDevice) -> i32>,
    /// Desired path prefix (e.g. "usb", "ata"); null = legacy only.
    pub path: *const u8,
}

/// Filesystem driver (`struct file_system` in bdm.h).
#[repr(C)]
pub struct FileSystem {
    /// Driver-private data.
    pub priv_: *mut c_void,
    /// Filesystem name.
    pub name: *const u8,
    /// Mount hook: 0 on success.
    pub connect_bd: extern "C" fn(*mut BlockDevice) -> i32,
    /// Unmount hook.
    pub disconnect_bd: extern "C" fn(*mut BlockDevice),
}

/// Block-device event callback (`bdm_cb`): 1 = mount, 0 = unmount.
pub type BdmCb = extern "C" fn(i32);

#[cfg(feature = "bdm-imports")]
extern "C" {
    /// `bdm_connect_bd` (bdm ordinal 4).
    pub fn bdm_connect_bd(bd: *mut BlockDevice) -> ();
    /// `bdm_disconnect_bd` (5).
    pub fn bdm_disconnect_bd(bd: *mut BlockDevice) -> ();
    /// `bdm_connect_fs` (6).
    pub fn bdm_connect_fs(fs: *mut FileSystem) -> ();
    /// `bdm_disconnect_fs` (7).
    pub fn bdm_disconnect_fs(fs: *mut FileSystem) -> ();
    /// `bdm_get_bd` (8): fill `pbd` array with connected devices.
    pub fn bdm_get_bd(pbd: *mut *mut BlockDevice, count: u32) -> ();
    /// `bdm_RegisterCallback` (9).
    pub fn bdm_RegisterCallback(cb: Option<BdmCb>) -> ();
}

// bdm import table (version 1.1): connect_bd=4, disconnect_bd=5,
// connect_fs=6, disconnect_fs=7, get_bd=8, RegisterCallback=9.
#[cfg(feature = "bdm-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_bdm\n",
    "_imp_bdm:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"bdm\\0\\0\\0\\0\\0\"\n",
    ".globl bdm_connect_bd\n",
    "bdm_connect_bd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl bdm_disconnect_bd\n",
    "bdm_disconnect_bd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl bdm_connect_fs\n",
    "bdm_connect_fs:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl bdm_disconnect_fs\n",
    "bdm_disconnect_fs:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl bdm_get_bd\n",
    "bdm_get_bd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl bdm_RegisterCallback\n",
    "bdm_RegisterCallback:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".word 0, 0\n",
);

/// `UsbDeviceRequest` (usbd.h), 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbDeviceRequest {
    /// Request type.
    pub requesttype: u8,
    /// Request.
    pub request: u8,
    /// Value.
    pub value: u16,
    /// Index.
    pub index: u16,
    /// Length.
    pub length: u16,
}

/// `sceUsbdDoneCallback` (usbd.h).
pub type UsbdDoneCallback = extern "C" fn(i32, i32, *mut c_void);

/// `sceUsbdLddOps` (usbd.h): USB logical device driver record.
#[repr(C)]
pub struct LddOps {
    /// Next driver.
    pub next: *mut LddOps,
    /// Previous driver.
    pub prev: *mut LddOps,
    /// Driver name.
    pub name: *const u8,
    /// Probe hook.
    pub probe: Option<extern "C" fn(i32) -> i32>,
    /// Connect hook.
    pub connect: Option<extern "C" fn(i32) -> i32>,
    /// Disconnect hook.
    pub disconnect: Option<extern "C" fn(i32) -> i32>,
    /// Reserved 1.
    pub reserved1: u32,
    /// Reserved 2.
    pub reserved2: u32,
    /// Reserved 3.
    pub reserved3: u32,
    /// Reserved 4.
    pub reserved4: u32,
    /// Reserved 5.
    pub reserved5: u32,
    /// GP segment.
    pub gp: *mut c_void,
}

/// `UsbDeviceDescriptor` (usbd.h), 18 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbDeviceDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// USB release.
    pub bcd_usb: u16,
    /// Class.
    pub b_device_class: u8,
    /// Subclass.
    pub b_device_sub_class: u8,
    /// Protocol.
    pub b_device_protocol: u8,
    /// Max packet 0.
    pub b_max_packet_size0: u8,
    /// Vendor.
    pub id_vendor: u16,
    /// Product.
    pub id_product: u16,
    /// Device release.
    pub bcd_device: u16,
    /// Manufacturer string index.
    pub i_manufacturer: u8,
    /// Product string index.
    pub i_product: u8,
    /// Serial string index.
    pub i_serial_number: u8,
    /// Num configurations.
    pub b_num_configurations: u8,
}

/// `UsbConfigDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbConfigDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Total length.
    pub w_total_length: u16,
    /// Num interfaces.
    pub b_num_interfaces: u8,
    /// Config value.
    pub b_configuration_value: u8,
    /// Config string index.
    pub i_configuration: u8,
    /// Attributes.
    pub bm_attributes: u8,
    /// Max power (2mA units).
    pub max_power: u8,
}

/// `UsbInterfaceDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbInterfaceDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Interface number.
    pub b_interface_number: u8,
    /// Alternate setting.
    pub b_alternate_setting: u8,
    /// Num endpoints.
    pub b_num_endpoints: u8,
    /// Class.
    pub b_interface_class: u8,
    /// Subclass.
    pub b_interface_sub_class: u8,
    /// Protocol.
    pub b_interface_protocol: u8,
    /// Interface string index.
    pub i_interface: u8,
}

/// `UsbEndpointDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbEndpointDescriptor {
    /// Length.
    pub b_length: u8,
    /// Descriptor type (upstream field is misspelled `bDescritorLength`).
    pub b_descriptor_length: u8,
    /// Endpoint address.
    pub b_endpoint_address: u8,
    /// Attributes.
    pub bm_attributes: u8,
    /// Max packet size low byte.
    pub w_max_packet_size_lb: u8,
    /// Max packet size high byte.
    pub w_max_packet_size_hb: u8,
    /// Polling interval.
    pub b_interval: u8,
}

/// `UsbHubDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbHubDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Num ports.
    pub b_nbr_ports: u8,
    /// Characteristics low.
    pub w_hub_characteristics_lb: u8,
    /// Characteristics high.
    pub w_hub_characteristics_hb: u8,
    /// Power-on to power-good time.
    pub b_pwr_on2_pwr_good: u8,
    /// Hub controller current.
    pub b_hub_contr_current: u8,
    /// Device removable bitmap.
    pub device_removable: [u8; 32],
}

#[cfg(feature = "usbd-imports")]
extern "C" {
    /// `sceUsbdRegisterLdd` (usbd ordinal 4).
    pub fn sceUsbdRegisterLdd(driver: *mut LddOps) -> i32;
    /// `sceUsbdUnregisterLdd` (5).
    pub fn sceUsbdUnregisterLdd(driver: *mut LddOps) -> i32;
    /// `sceUsbdScanStaticDescriptor` (6).
    pub fn sceUsbdScanStaticDescriptor(dev_id: i32, data: *mut c_void, typ: u8) -> *mut c_void;
    /// `sceUsbdSetPrivateData` (7).
    pub fn sceUsbdSetPrivateData(dev_id: i32, data: *mut c_void) -> i32;
    /// `sceUsbdGetPrivateData` (8).
    pub fn sceUsbdGetPrivateData(dev_id: i32) -> *mut c_void;
    /// `sceUsbdOpenPipe` (9).
    pub fn sceUsbdOpenPipe(dev_id: i32, desc: *const UsbEndpointDescriptor) -> i32;
    /// `sceUsbdClosePipe` (10).
    pub fn sceUsbdClosePipe(id: i32) -> i32;
    /// `sceUsbdTransferPipe` (11). Callback is a
    /// `sceUsbdDoneCallback` passed as a raw pointer.
    pub fn sceUsbdTransferPipe(
        id: i32,
        data: *mut c_void,
        len: u32,
        option: *mut c_void,
        callback: *mut c_void,
        cb_arg: *mut c_void,
    ) -> i32;
    /// `sceUsbdOpenPipeAligned` (12).
    pub fn sceUsbdOpenPipeAligned(dev_id: i32, desc: *const UsbEndpointDescriptor) -> i32;
    /// `sceUsbdGetDeviceLocation` (13).
    pub fn sceUsbdGetDeviceLocation(dev_id: i32, path: *mut u8) -> i32;
    /// `sceUsbdRegisterAutoloader` (14).
    pub fn sceUsbdRegisterAutoloader(drv: *mut LddOps) -> i32;
    /// `sceUsbdUnregisterAutoloader` (15).
    pub fn sceUsbdUnregisterAutoloader() -> i32;
    /// `sceUsbdChangeThreadPriority` (16).
    pub fn sceUsbdChangeThreadPriority(prio1: i32, prio2: i32) -> i32;
    /// `sceUsbdGetReportDescriptor` (17).
    pub fn sceUsbdGetReportDescriptor(
        dev_id: i32,
        cfg_num: i32,
        if_num: i32,
        desc: *mut *mut c_void,
        len: *mut u32,
    ) -> i32;
    /// `sceUsbdMultiIsochronousTransfer` (18).
    pub fn sceUsbdMultiIsochronousTransfer(
        pipe_id: i32,
        request: *mut c_void,
        callback: *mut c_void,
        cb_arg: *mut c_void,
    ) -> i32;
}

// usbd import table (version 1.2): RegisterLdd=4, UnregisterLdd=5,
// ScanStaticDescriptor=6, SetPrivateData=7, GetPrivateData=8,
// OpenPipe=9, ClosePipe=10, TransferPipe=11, OpenPipeAligned=12,
// GetDeviceLocation=13, RegisterAutoloader=14,
// UnregisterAutoloader=15, ChangeThreadPriority=16,
// GetReportDescriptor=17, MultiIsochronousTransfer=18.
// Ordinals are the usbd v1.2 export indices (usbd.h DECLARE_IMPORT).
#[cfg(feature = "usbd-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_usbd\n",
    "_imp_usbd:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"usbd\\0\\0\\0\\0\"\n",
    ".globl sceUsbdRegisterLdd\n",
    "sceUsbdRegisterLdd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl sceUsbdUnregisterLdd\n",
    "sceUsbdUnregisterLdd:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl sceUsbdScanStaticDescriptor\n",
    "sceUsbdScanStaticDescriptor:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl sceUsbdSetPrivateData\n",
    "sceUsbdSetPrivateData:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceUsbdGetPrivateData\n",
    "sceUsbdGetPrivateData:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceUsbdOpenPipe\n",
    "sceUsbdOpenPipe:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl sceUsbdClosePipe\n",
    "sceUsbdClosePipe:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceUsbdTransferPipe\n",
    "sceUsbdTransferPipe:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl sceUsbdOpenPipeAligned\n",
    "sceUsbdOpenPipeAligned:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl sceUsbdGetDeviceLocation\n",
    "sceUsbdGetDeviceLocation:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl sceUsbdRegisterAutoloader\n",
    "sceUsbdRegisterAutoloader:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl sceUsbdUnregisterAutoloader\n",
    "sceUsbdUnregisterAutoloader:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl sceUsbdChangeThreadPriority\n",
    "sceUsbdChangeThreadPriority:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl sceUsbdGetReportDescriptor\n",
    "sceUsbdGetReportDescriptor:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl sceUsbdMultiIsochronousTransfer\n",
    "sceUsbdMultiIsochronousTransfer:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".word 0, 0\n",
);

/// `sceSdEffectAttr` (libsd-common.h), 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SdEffectAttr {
    /// Core.
    pub core: i32,
    /// Effect mode.
    pub mode: i32,
    /// Left depth.
    pub depth_l: i16,
    /// Right depth.
    pub depth_r: i16,
    /// Delay.
    pub delay: i32,
    /// Feedback.
    pub feedback: i32,
}

/// `sceSdBatch` (libsd-common.h), 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SdBatch {
    /// Batch function code (`SD_BATCH_*`).
    pub func: u16,
    /// Entry/reg.
    pub entry: u16,
    /// Value.
    pub value: u32,
}

/// SPU2 interrupt handler (`sceSdSpu2IntrHandler`).
pub type SdSpu2IntrHandler = extern "C" fn(i32, *mut c_void) -> i32;
/// Transfer interrupt handler (`sceSdTransIntrHandler`).
pub type SdTransIntrHandler = extern "C" fn(i32, *mut c_void) -> i32;
/// Interrupt callback (`SdIntrCallback`).
pub type SdIntrCallback = extern "C" fn(*mut c_void) -> i32;

#[cfg(feature = "libsd-imports")]
extern "C" {
    /// `sceSdQuit` (libsd ordinal 2).
    pub fn sceSdQuit() -> i32;
    /// `sceSdInit` (4).
    pub fn sceSdInit(flag: i32) -> i32;
    /// `sceSdSetParam` (5).
    pub fn sceSdSetParam(reg: u16, val: u16) -> ();
    /// `sceSdGetParam` (6).
    pub fn sceSdGetParam(reg: u16) -> u16;
    /// `sceSdSetSwitch` (7).
    pub fn sceSdSetSwitch(reg: u16, val: u32) -> ();
    /// `sceSdGetSwitch` (8).
    pub fn sceSdGetSwitch(reg: u16) -> u32;
    /// `sceSdSetAddr` (9).
    pub fn sceSdSetAddr(reg: u16, val: u32) -> ();
    /// `sceSdGetAddr` (10).
    pub fn sceSdGetAddr(reg: u16) -> u32;
    /// `sceSdSetCoreAttr` (11).
    pub fn sceSdSetCoreAttr(entry: u16, val: u16) -> ();
    /// `sceSdGetCoreAttr` (12).
    pub fn sceSdGetCoreAttr(entry: u16) -> u16;
    /// `sceSdNote2Pitch` (13).
    pub fn sceSdNote2Pitch(center_note: u16, center_fine: u16, note: u16, fine: i16) -> u16;
    /// `sceSdPitch2Note` (14).
    pub fn sceSdPitch2Note(center_note: u16, center_fine: u16, pitch: u16) -> u16;
    /// `sceSdProcBatch` (15).
    pub fn sceSdProcBatch(batch: *const SdBatch, rets: *mut u32, num: u32) -> i32;
    /// `sceSdProcBatchEx` (16).
    pub fn sceSdProcBatchEx(batch: *const SdBatch, rets: *mut u32, num: u32, voice: u32) -> i32;
    /// `sceSdVoiceTrans` (17).
    pub fn sceSdVoiceTrans(chan: i16, mode: u16, iopaddr: *mut u8, spuaddr: *mut u32, size: u32) -> i32;
    /// `sceSdBlockTrans` (18). Variadic upstream (WRITE_FROM tail).
    pub fn sceSdBlockTrans(chan: i16, mode: u16, iopaddr: *mut u8, size: u32, startaddr: *mut u8) -> i32;
    /// `sceSdVoiceTransStatus` (19).
    pub fn sceSdVoiceTransStatus(chan: i16, flag: i16) -> u32;
    /// `sceSdBlockTransStatus` (20).
    pub fn sceSdBlockTransStatus(chan: i16, flag: i16) -> u32;
    /// `sceSdSetTransCallback` (21).
    pub fn sceSdSetTransCallback(core: i32, cb: Option<SdIntrCallback>) -> Option<SdIntrCallback>;
    /// `sceSdSetIRQCallback` (22).
    pub fn sceSdSetIRQCallback(cb: Option<SdIntrCallback>) -> Option<SdIntrCallback>;
    /// `sceSdSetEffectAttr` (23).
    pub fn sceSdSetEffectAttr(core: i32, attr: *const SdEffectAttr) -> i32;
    /// `sceSdGetEffectAttr` (24).
    pub fn sceSdGetEffectAttr(core: i32, attr: *mut SdEffectAttr) -> ();
    /// `sceSdClearEffectWorkArea` (25).
    pub fn sceSdClearEffectWorkArea(core: i32, chan: i32, effect_type: i32) -> i32;
    /// `sceSdSetTransIntrHandler` (26).
    pub fn sceSdSetTransIntrHandler(chan: i32, func: Option<SdTransIntrHandler>, data: *mut c_void) -> Option<SdTransIntrHandler>;
    /// `sceSdSetSpu2IntrHandler` (27).
    pub fn sceSdSetSpu2IntrHandler(handler: Option<SdSpu2IntrHandler>, data: *mut c_void) -> Option<SdSpu2IntrHandler>;
    /// `sceSdGetTransIntrHandlerArgument` (28).
    pub fn sceSdGetTransIntrHandlerArgument(chan: i32) -> *mut c_void;
    /// `sceSdGetSpu2IntrHandlerArgument` (29).
    pub fn sceSdGetSpu2IntrHandlerArgument() -> *mut c_void;
    /// `sceSdStopTrans` (30).
    pub fn sceSdStopTrans(chan: i32) -> u32;
    /// `sceSdCleanEffectWorkArea` (31).
    pub fn sceSdCleanEffectWorkArea(core: i32, chan: i32, effect_type: i32) -> i32;
    /// `sceSdSetEffectMode` (32).
    pub fn sceSdSetEffectMode(core: i32, attr: *const SdEffectAttr) -> i32;
    /// `sceSdSetEffectModeParams` (33).
    pub fn sceSdSetEffectModeParams(core: i32, attr: *const SdEffectAttr) -> i32;
}

// libsd import table (version 1.5): ordinals per libsd.h.
#[cfg(feature = "libsd-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_libsd\n",
    "_imp_libsd:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0105\n",
    ".short 0\n",
    ".ascii \"libsd\\0\\0\\0\"\n",
    ".globl sceSdQuit\n",
    "sceSdQuit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000002\n",
    ".globl sceSdInit\n",
    "sceSdInit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl sceSdSetParam\n",
    "sceSdSetParam:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl sceSdGetParam\n",
    "sceSdGetParam:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl sceSdSetSwitch\n",
    "sceSdSetSwitch:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceSdGetSwitch\n",
    "sceSdGetSwitch:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceSdSetAddr\n",
    "sceSdSetAddr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl sceSdGetAddr\n",
    "sceSdGetAddr:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceSdSetCoreAttr\n",
    "sceSdSetCoreAttr:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl sceSdGetCoreAttr\n",
    "sceSdGetCoreAttr:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl sceSdNote2Pitch\n",
    "sceSdNote2Pitch:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl sceSdPitch2Note\n",
    "sceSdPitch2Note:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl sceSdProcBatch\n",
    "sceSdProcBatch:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl sceSdProcBatchEx\n",
    "sceSdProcBatchEx:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl sceSdVoiceTrans\n",
    "sceSdVoiceTrans:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl sceSdBlockTrans\n",
    "sceSdBlockTrans:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".globl sceSdVoiceTransStatus\n",
    "sceSdVoiceTransStatus:\n",
    ".word 0x03e00008\n",
    ".word 0x24000013\n",
    ".globl sceSdBlockTransStatus\n",
    "sceSdBlockTransStatus:\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".globl sceSdSetTransCallback\n",
    "sceSdSetTransCallback:\n",
    ".word 0x03e00008\n",
    ".word 0x24000015\n",
    ".globl sceSdSetIRQCallback\n",
    "sceSdSetIRQCallback:\n",
    ".word 0x03e00008\n",
    ".word 0x24000016\n",
    ".globl sceSdSetEffectAttr\n",
    "sceSdSetEffectAttr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000017\n",
    ".globl sceSdGetEffectAttr\n",
    "sceSdGetEffectAttr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000018\n",
    ".globl sceSdClearEffectWorkArea\n",
    "sceSdClearEffectWorkArea:\n",
    ".word 0x03e00008\n",
    ".word 0x24000019\n",
    ".globl sceSdSetTransIntrHandler\n",
    "sceSdSetTransIntrHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001a\n",
    ".globl sceSdSetSpu2IntrHandler\n",
    "sceSdSetSpu2IntrHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001b\n",
    ".globl sceSdGetTransIntrHandlerArgument\n",
    "sceSdGetTransIntrHandlerArgument:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001c\n",
    ".globl sceSdGetSpu2IntrHandlerArgument\n",
    "sceSdGetSpu2IntrHandlerArgument:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001d\n",
    ".globl sceSdStopTrans\n",
    "sceSdStopTrans:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001e\n",
    ".globl sceSdCleanEffectWorkArea\n",
    "sceSdCleanEffectWorkArea:\n",
    ".word 0x03e00008\n",
    ".word 0x2400001f\n",
    ".globl sceSdSetEffectMode\n",
    "sceSdSetEffectMode:\n",
    ".word 0x03e00008\n",
    ".word 0x24000020\n",
    ".globl sceSdSetEffectModeParams\n",
    "sceSdSetEffectModeParams:\n",
    ".word 0x03e00008\n",
    ".word 0x24000021\n",
    ".word 0, 0\n",
);

/// DEV9 interrupt callback (`dev9_intr_cb_t`): flag=1 on card change.
pub type Dev9IntrCb = extern "C" fn(i32) -> i32;
/// DEV9 shutdown callback (`dev9_shutdown_cb_t`).
pub type Dev9ShutdownCb = extern "C" fn();
/// DEV9 DMA callback (`dev9_dma_cb_t`).
pub type Dev9DmaCb = extern "C" fn(i32, i32);

#[cfg(feature = "dev9-imports")]
extern "C" {
    /// `SpdRegisterIntrHandler` (dev9 ordinal 4).
    pub fn SpdRegisterIntrHandler(intr: i32, cb: Option<Dev9IntrCb>) -> ();
    /// `SpdDmaTransfer` (5).
    pub fn SpdDmaTransfer(device: i32, buf: *mut c_void, bcr: i32, dir: i32) -> i32;
    /// `Dev9CardStop` (6).
    pub fn Dev9CardStop() -> ();
    /// `SpdIntrEnable` (7).
    pub fn SpdIntrEnable(mask: i32) -> ();
    /// `SpdIntrDisable` (8).
    pub fn SpdIntrDisable(mask: i32) -> ();
    /// `SpdGetEthernetID` (9): fills MAC+checksum words.
    pub fn SpdGetEthernetID(buf: *mut u16) -> i32;
    /// `SpdSetLED` (10).
    pub fn SpdSetLED(ctl: i32) -> ();
    /// `Dev9RegisterPowerOffHandler` (11).
    pub fn Dev9RegisterPowerOffHandler(idx: i32, cb: Option<Dev9ShutdownCb>) -> i32;
    /// `dev9RegisterPreDmaCb` (12).
    pub fn dev9RegisterPreDmaCb(ctrl: i32, cb: Option<Dev9DmaCb>) -> ();
    /// `dev9RegisterPostDmaCb` (13).
    pub fn dev9RegisterPostDmaCb(ctrl: i32, cb: Option<Dev9DmaCb>) -> ();
    /// `dev9ControlPIO3` (14).
    pub fn dev9ControlPIO3(ctl: i32) -> ();
    /// `dev9LED2Ctl` (15).
    pub fn dev9LED2Ctl(ctl: i32) -> ();
}

// dev9 import table (version 1.1): SpdRegisterIntrHandler=4,
// SpdDmaTransfer=5, Dev9CardStop=6, SpdIntrEnable=7,
// SpdIntrDisable=8, SpdGetEthernetID=9, SpdSetLED=10,
// Dev9RegisterPowerOffHandler=11, dev9RegisterPreDmaCb=12,
// dev9RegisterPostDmaCb=13, dev9ControlPIO3=14, dev9LED2Ctl=15.
#[cfg(feature = "dev9-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_dev9\n",
    "_imp_dev9:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"dev9\\0\\0\\0\\0\\0\"\n",
    ".globl SpdRegisterIntrHandler\n",
    "SpdRegisterIntrHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl SpdDmaTransfer\n",
    "SpdDmaTransfer:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl Dev9CardStop\n",
    "Dev9CardStop:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl SpdIntrEnable\n",
    "SpdIntrEnable:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl SpdIntrDisable\n",
    "SpdIntrDisable:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl SpdGetEthernetID\n",
    "SpdGetEthernetID:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl SpdSetLED\n",
    "SpdSetLED:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl Dev9RegisterPowerOffHandler\n",
    "Dev9RegisterPowerOffHandler:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl dev9RegisterPreDmaCb\n",
    "dev9RegisterPreDmaCb:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl dev9RegisterPostDmaCb\n",
    "dev9RegisterPostDmaCb:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl dev9ControlPIO3\n",
    "dev9ControlPIO3:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl dev9LED2Ctl\n",
    "dev9LED2Ctl:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".word 0, 0\n",
);

/// Modem device operations (`sceModemOps_t`, modem.h): the
/// doubly-linked registry node a modem driver (e.g. spduart)
/// fills in and registers. Function slots are raw addresses here
/// (the PPP/stack consumer dereferences them through its own
/// typed view); offsets/sizes mirror the C struct exactly.
#[repr(C)]
pub struct ModemOps {
    /// Next registered device.
    pub forw: *mut ModemOps,
    /// Previous registered device.
    pub back: *mut ModemOps,
    /// Module name.
    pub module_name: *const u8,
    /// Vendor name.
    pub vendor_name: *const u8,
    /// Device name.
    pub device_name: *const u8,
    /// Bus type (`sceModemBus_*`).
    pub bus_type: u8,
    /// Bus location bytes.
    pub bus_loc: [u8; 31],
    /// Protocol version.
    pub prot_ver: u16,
    /// Implementation version.
    pub impl_ver: u16,
    /// Driver-private data (`userdata` for the ops below).
    pub priv_: *mut c_void,
    /// Event flag id owned by the upper layer (0 until set).
    pub evfid: i32,
    /// Receive buffer length reported to the upper layer.
    pub rcv_len: i32,
    /// Send buffer space reported to the upper layer.
    pub snd_len: i32,
    /// `start(priv, flags)` address.
    pub start: usize,
    /// `stop(priv, flags)` address.
    pub stop: usize,
    /// `recv(priv, ptr, len)` address.
    pub recv: usize,
    /// `send(priv, ptr, len)` address.
    pub send: usize,
    /// `control(priv, code, ptr, len)` address.
    pub control: usize,
    /// Reserved words.
    pub reserved: [usize; 4],
}

const _: () = assert!(core::mem::size_of::<ModemOps>() == 108);
const _: () = assert!(core::mem::offset_of!(ModemOps, start) == 72);
const _: () = assert!(core::mem::offset_of!(ModemOps, control) == 88);

#[cfg(feature = "modem-imports")]
extern "C" {
    /// `sceModemRegisterDevice` (modem ordinal 4).
    pub fn sceModemRegisterDevice(ops: *mut ModemOps) -> i32;
    /// `sceModemUnregisterDevice` (modem ordinal 5).
    pub fn sceModemUnregisterDevice(ops: *mut ModemOps) -> i32;
}

// modem import table (version 1.1): sceModemRegisterDevice=4,
// sceModemUnregisterDevice=5. The provider table layout follows
// the usual _start/_retonly/_exit/_retonly header used by ps2sdk
// export tables (provided by prussia_iop_dev9 here, since the
// ps2sdk tree does not ship the BIOS modem registration).
#[cfg(feature = "modem-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_modem\n",
    "_imp_modem:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"modem\\0\\0\\0\"\n",
    ".globl sceModemRegisterDevice\n",
    "sceModemRegisterDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl sceModemUnregisterDevice\n",
    "sceModemUnregisterDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".word 0, 0\n",
);

#[cfg(feature = "atad-imports")]
extern "C" {
    /// `sceAtaInit` (atad ordinal 4); returns `ata_devinfo_t*`
    /// (opaque here — consumers define their own mirror layout).
    pub fn sceAtaInit(device: i32) -> *mut c_void;
    /// `sceAtaDmaTransfer` (9).
    pub fn sceAtaDmaTransfer(device: i32, buf: *mut c_void, lba: u32, nsectors: u32, dir: i32) -> i32;
    /// `sceAtaSecurityUnLock` (11).
    pub fn sceAtaSecurityUnLock(device: i32, password: *const c_void) -> i32;
    /// `sceAtaIdle` (13).
    pub fn sceAtaIdle(device: i32, period: i32) -> i32;
    /// `sceAtaGetSceId` (14).
    pub fn sceAtaGetSceId(device: i32, data: *mut c_void) -> i32;
    /// `sceAtaSmartReturnStatus` (15).
    pub fn sceAtaSmartReturnStatus(device: i32) -> i32;
    /// `sceAtaSmartSaveAttr` (16).
    pub fn sceAtaSmartSaveAttr(device: i32) -> i32;
    /// `sceAtaFlushCache` (17).
    pub fn sceAtaFlushCache(device: i32) -> i32;
    /// `sceAtaIdleImmediate` (18).
    pub fn sceAtaIdleImmediate(device: i32) -> i32;
}

#[cfg(feature = "aifdev9-imports")]
extern "C" {
    /// `aifIsDetected` (aifdev9 ordinal 4).
    pub fn aifIsDetected() -> i32;
    /// `aifIntrEnable` (5).
    pub fn aifIntrEnable(mask: i32);
    /// `aifIntrDisable` (6).
    pub fn aifIntrDisable(mask: i32);
    /// `aifRegisterIntrCb` (7).
    pub fn aifRegisterIntrCb(intr: i32, cb: Option<extern "C" fn() -> i32>);
    /// `aifRegisterShutdownCb` (8).
    pub fn aifRegisterShutdownCb(idx: i32, cb: Option<extern "C" fn()>);
}

// aifdev9 import table (version 1.1, DEV9_ENABLE_AIF): ordinals 0-3
// are the usual header, aifIsDetected=4, aifIntrEnable=5,
// aifIntrDisable=6, aifRegisterIntrCb=7, aifRegisterShutdownCb=8.
// Provided by prussia_iop_dev9 with the `aif` feature.
#[cfg(feature = "aifdev9-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_aifdev9\n",
    "_imp_aifdev9:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"aifdev9\\0\"\n",
    ".word 0x03e00008\n",
    ".word 0x24000000\n",
    ".word 0x03e00008\n",
    ".word 0x24000001\n",
    ".word 0x03e00008\n",
    ".word 0x24000002\n",
    ".word 0x03e00008\n",
    ".word 0x24000003\n",
    ".globl aifIsDetected\n",
    "aifIsDetected:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl aifIntrEnable\n",
    "aifIntrEnable:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl aifIntrDisable\n",
    "aifIntrDisable:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl aifRegisterIntrCb\n",
    "aifRegisterIntrCb:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl aifRegisterShutdownCb\n",
    "aifRegisterShutdownCb:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".word 0, 0\n",
);

// atad import table (version 1.3): sceAtaInit=4, sceAtaSoftReset=5,
// sceAtaExecCmd=6, sceAtaWaitResult=7, sceAtaGetError=8,
// sceAtaDmaTransfer=9, sceAtaSecuritySetPassword=10,
// sceAtaSecurityUnLock=11, sceAtaSecurityEraseUnit=12, sceAtaIdle=13,
// sceAtaGetSceId=14, sceAtaSmartReturnStatus=15,
// sceAtaSmartSaveAttr=16, sceAtaFlushCache=17, sceAtaIdleImmediate=18,
// ata_device_sector_io64=19, ata_set_command_type=20. Only the
// five functions libapa/hdck/apa use get extern declarations; the
// other slots are bare stubs preserving ordinal positions.
#[cfg(feature = "atad-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_atad\n",
    "_imp_atad:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0103\n",
    ".short 0\n",
    ".ascii \"atad\\0\\0\\0\\0\"\n",
    ".globl sceAtaInit\n",
    "sceAtaInit:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceAtaDmaTransfer\n",
    "sceAtaDmaTransfer:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceAtaSecurityUnLock\n",
    "sceAtaSecurityUnLock:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl sceAtaIdle\n",
    "sceAtaIdle:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl sceAtaGetSceId\n",
    "sceAtaGetSceId:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl sceAtaSmartReturnStatus\n",
    "sceAtaSmartReturnStatus:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl sceAtaSmartSaveAttr\n",
    "sceAtaSmartSaveAttr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl sceAtaFlushCache\n",
    "sceAtaFlushCache:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl sceAtaIdleImmediate\n",
    "sceAtaIdleImmediate:\n",
    ".word 0x03e00008\n",
    ".word 0x24000012\n",
    ".word 0x03e00008\n",
    ".word 0x24000013\n",
    ".word 0x03e00008\n",
    ".word 0x24000014\n",
    ".word 0, 0\n",
);

/// SIF command header (`SifCmdHeader_t`, sifcmd-common.h).
#[repr(C)]
pub struct SifCmdHeader {
    /// Packed sizes word (psize:8, dsize:24).
    pub sizes: u32,
    /// Payload destination.
    pub dest: *mut c_void,
    /// Command id.
    pub cid: i32,
    /// Free-use word.
    pub opt: u32,
}

/// SIF command handler signature.
pub type SifCmdHandler = extern "C" fn(*mut SifCmdHeader, *mut c_void);

/// Modular SMAP hook table (`SmapModularHookTable_t`, smap_modular.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SmapModularHookTable {
    /// Version (1).
    pub version: i32,
    /// Next TX packet.
    pub tx_packet_next: Option<extern "C" fn(*mut *mut c_void) -> i32>,
    /// Dequeue TX packet.
    pub tx_packet_deq: Option<extern "C" fn(*mut *mut c_void) -> i32>,
    /// Link down.
    pub link_state_down: Option<extern "C" fn() -> i32>,
    /// Link up.
    pub link_state_up: Option<extern "C" fn() -> i32>,
    /// RX packet allocation.
    pub stack_alloc_rx_packet: Option<extern "C" fn(u16, *mut *mut c_void) -> *mut c_void>,
    /// Enqueue RX packet.
    pub enq_rx_packet: Option<extern "C" fn(*mut c_void) -> i32>,
}

/// Modular SMAP export table (`SmapModularExportTable_t`).
#[repr(C)]
pub struct SmapModularExportTable {
    /// Version (1).
    pub version: i32,
    /// MAC address getter.
    pub get_mac_address: extern "C" fn(*mut u8) -> i32,
    /// Transmit trigger.
    pub xmit: extern "C" fn(),
    /// Debug dump.
    pub output_debug_information: extern "C" fn(),
    /// Hook registration.
    pub register_hook: extern "C" fn(*const SmapModularHookTable, i32) -> i32,
    /// Pointer to the driver's RxBDIndex byte.
    pub rx_bd_index_ptr: *mut u8,
    /// Pointer to runtime stats (layout shared with netman).
    pub runtime_stats_ptr: *mut c_void,
}

#[cfg(feature = "smapmodu-imports")]
extern "C" {
    /// `SmapModularGetExportTable` (smapmodu ordinal 4).
    pub fn SmapModularGetExportTable() -> *const SmapModularExportTable;
}

// smapmodu import table (version 1.1): GetExportTable=4.
#[cfg(feature = "smapmodu-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_smapmodu\n",
    "_imp_smapmodu:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"smapmodu\"\n",
    ".globl SmapModularGetExportTable\n",
    "SmapModularGetExportTable:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".word 0, 0\n",
);

#[cfg(feature = "ssbusc-imports")]
extern "C" {
    /// `SetDelay` (ssbusc ordinal 4): set a device's delay word.
    pub fn SetDelay(device: i32, value: u32) -> i32;
    /// `GetDelay` (5).
    pub fn GetDelay(device: i32) -> i32;
    /// `SetBaseAddress` (6).
    pub fn SetBaseAddress(device: i32, value: u32) -> i32;
    /// `GetBaseAddress` (7).
    pub fn GetBaseAddress(device: i32) -> i32;
    /// `SetRecoveryTime` (8).
    pub fn SetRecoveryTime(value: u32) -> i32;
    /// `GetRecoveryTime` (9).
    pub fn GetRecoveryTime() -> i32;
    /// `SetHoldTime` (10).
    pub fn SetHoldTime(value: u32) -> i32;
    /// `GetHoldTime` (11).
    pub fn GetHoldTime() -> i32;
    /// `SetFloatTime` (12).
    pub fn SetFloatTime(value: u32) -> i32;
    /// `GetFloatTime` (13).
    pub fn GetFloatTime() -> i32;
    /// `SetStrobeTime` (14).
    pub fn SetStrobeTime(value: u32) -> i32;
    /// `GetStrobeTime` (15).
    pub fn GetStrobeTime() -> i32;
    /// `SetCommonDelay` (16).
    pub fn SetCommonDelay(value: u32) -> i32;
    /// `GetCommonDelay` (17).
    pub fn GetCommonDelay() -> i32;
}

// ssbusc import table (version 1.1): SetDelay=4, GetDelay=5,
// SetBaseAddress=6, GetBaseAddress=7, SetRecoveryTime=8,
// GetRecoveryTime=9, SetHoldTime=10, GetHoldTime=11,
// SetFloatTime=12, GetFloatTime=13, SetStrobeTime=14,
// GetStrobeTime=15, SetCommonDelay=16, GetCommonDelay=17.
#[cfg(feature = "ssbusc-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_ssbusc\n",
    "_imp_ssbusc:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"ssbusc\\0\\0\"\n",
    ".globl SetDelay\n",
    "SetDelay:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl GetDelay\n",
    "GetDelay:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl SetBaseAddress\n",
    "SetBaseAddress:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl GetBaseAddress\n",
    "GetBaseAddress:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl SetRecoveryTime\n",
    "SetRecoveryTime:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl GetRecoveryTime\n",
    "GetRecoveryTime:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl SetHoldTime\n",
    "SetHoldTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl GetHoldTime\n",
    "GetHoldTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl SetFloatTime\n",
    "SetFloatTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl GetFloatTime\n",
    "GetFloatTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl SetStrobeTime\n",
    "SetStrobeTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl GetStrobeTime\n",
    "GetStrobeTime:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".globl SetCommonDelay\n",
    "SetCommonDelay:\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".globl GetCommonDelay\n",
    "GetCommonDelay:\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".word 0, 0\n",
);

#[cfg(feature = "romdrv-imports")]
extern "C" {
    /// `romAddDevice` (romdrv ordinal 4): register a ROMFS image
    /// as unit `unit` at `image`.
    pub fn romAddDevice(unit: i32, image: *const c_void) -> i32;
    /// `romDelDevice` (romdrv ordinal 5).
    pub fn romDelDevice(unit: i32) -> i32;
    /// `romGetDevice` (romdrvX ordinal 6): image info for a unit.
    pub fn romGetDevice(unit: i32) -> *const c_void;
}

// romdrv import table (version 2.1): romAddDevice=4, romDelDevice=5.
#[cfg(feature = "romdrv-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_romdrv\n",
    "_imp_romdrv:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0201\n",
    ".short 0\n",
    ".ascii \"romdrv\\0\\0\"\n",
    ".globl romAddDevice\n",
    "romAddDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl romDelDevice\n",
    "romDelDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".word 0, 0\n",
);

// romdrvX import table (version 1.1): romGetDevice=6.
#[cfg(feature = "romdrv-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_romdrvX\n",
    "_imp_romdrvX:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"romdrvX\\0\"\n",
    ".globl romGetDevice\n",
    "romGetDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".word 0, 0\n",
);

#[cfg(feature = "ps2ip-imports")]
extern "C" {
    /// `lwip_accept` (ps2ip ordinal 4).
    pub fn lwip_accept(fd: i32, addr: *mut u8, addrlen: *mut i32) -> i32;
    /// `lwip_bind` (5).
    pub fn lwip_bind(fd: i32, name: *const u8, namelen: i32) -> i32;
    /// `lwip_close` (6).
    pub fn lwip_close(fd: i32) -> i32;
    /// `lwip_connect` (7).
    pub fn lwip_connect(fd: i32, name: *const u8, namelen: i32) -> i32;
    /// `lwip_listen` (8).
    pub fn lwip_listen(fd: i32, backlog: i32) -> i32;
    /// `lwip_recv` (9).
    pub fn lwip_recv(fd: i32, mem: *mut u8, len: i32, flags: u32) -> i32;
    /// `lwip_recvfrom` (10).
    pub fn lwip_recvfrom(fd: i32, mem: *mut u8, len: i32, flags: u32, from: *mut u8, fromlen: *mut i32) -> i32;
    /// `lwip_send` (11).
    pub fn lwip_send(fd: i32, dataptr: *const u8, size: i32, flags: u32) -> i32;
    /// `lwip_sendto` (12).
    pub fn lwip_sendto(fd: i32, dataptr: *const u8, size: i32, flags: u32, to: *const u8, tolen: i32) -> i32;
    /// `lwip_socket` (13).
    pub fn lwip_socket(domain: i32, typ: i32, protocol: i32) -> i32;
    /// `lwip_select` (14).
    pub fn lwip_select(maxfdp1: i32, readset: *mut u8, writeset: *mut u8, exceptset: *mut u8, timeout: *mut i32) -> i32;
    /// `lwip_setsockopt` (19).
    pub fn lwip_setsockopt(fd: i32, level: i32, optname: i32, optval: *const u8, optlen: i32) -> i32;
    /// `ipaddr_addr` (24); C `inet_addr` macro target.
    pub fn ipaddr_addr(cp: *const u8) -> u32;
    /// `lwip_shutdown` (46).
    pub fn lwip_shutdown(fd: i32, how: i32) -> i32;
    /// `lwip_gethostbyname` (48).
    pub fn lwip_gethostbyname(name: *const u8) -> *mut c_void;
}

// ps2ip import table (version 2.6): only the consumer-facing
// socket surface (ordinals encoded in each stub).
#[cfg(feature = "ps2ip-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_ps2ip\n",
    "_imp_ps2ip:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0206\n",
    ".short 0\n",
    ".ascii \"ps2ip\\0\\0\\0\"\n",
    ".globl lwip_accept\n",
    "lwip_accept:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl lwip_bind\n",
    "lwip_bind:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl lwip_close\n",
    "lwip_close:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl lwip_connect\n",
    "lwip_connect:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl lwip_listen\n",
    "lwip_listen:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl lwip_recv\n",
    "lwip_recv:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl lwip_recvfrom\n",
    "lwip_recvfrom:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl lwip_send\n",
    "lwip_send:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl lwip_sendto\n",
    "lwip_sendto:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl lwip_socket\n",
    "lwip_socket:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl lwip_select\n",
    "lwip_select:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".globl lwip_setsockopt\n",
    "lwip_setsockopt:\n",
    ".word 0x03e00008\n",
    ".word 0x24000013\n",
    ".globl ipaddr_addr\n",
    "ipaddr_addr:\n",
    ".word 0x03e00008\n",
    ".word 0x24000018\n",
    ".globl lwip_shutdown\n",
    "lwip_shutdown:\n",
    ".word 0x03e00008\n",
    ".word 0x2400002e\n",
    ".globl lwip_gethostbyname\n",
    "lwip_gethostbyname:\n",
    ".word 0x03e00008\n",
    ".word 0x24000030\n",
    ".word 0, 0\n",
);

#[cfg(feature = "stdio-imports")]
extern "C" {
    /// `printf` (stdio ordinal 4; variadic).
    pub fn printf(fmt: *const u8, ...) -> i32;
    /// `getchar` (5).
    pub fn getchar() -> i32;
    /// `putchar` (6).
    pub fn putchar(c: i32) -> i32;
    /// `puts` (7).
    pub fn puts(s: *const u8) -> i32;
    /// `gets` (8): reads a line into `s`, returns `s` or null at EOF.
    pub fn gets(s: *mut u8) -> *mut u8;
    /// `fdprintf` (9; variadic).
    pub fn fdprintf(fd: i32, fmt: *const u8, ...) -> i32;
    /// `fdgetc` (10).
    pub fn fdgetc(fd: i32) -> i32;
    /// `fdputc` (11).
    pub fn fdputc(fd: i32, c: i32) -> i32;
    /// `fdputs` (12).
    pub fn fdputs(fd: i32, s: *const u8) -> i32;
    /// `fdgets` (13).
    pub fn fdgets(s: *mut u8, fd: i32) -> *mut u8;
    /// `vfdprintf` (14).
    pub fn vfdprintf(fd: i32, fmt: *const u8, ap: *mut c_void) -> i32;
}

// stdio import table (version 1.2): printf=4, getchar=5,
// putchar=6, puts=7, gets=8, fdprintf=9, fdgetc=10,
// fdputc=11, fdputs=12, fdgets=13, vfdprintf=14.
#[cfg(feature = "stdio-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_stdio\n",
    "_imp_stdio:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"stdio\\0\\0\\0\"\n",
    ".globl printf\n",
    "printf:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl getchar\n",
    "getchar:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl putchar\n",
    "putchar:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl puts\n",
    "puts:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl gets\n",
    "gets:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl fdprintf\n",
    "fdprintf:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl fdgetc\n",
    "fdgetc:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl fdputc\n",
    "fdputc:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl fdputs\n",
    "fdputs:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl fdgets\n",
    "fdgets:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".globl vfdprintf\n",
    "vfdprintf:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".word 0, 0\n",
);

/// `sceInetPkt_t` (netdev.h).
#[cfg(feature = "netdev-imports")]
#[repr(C)]
pub struct SceInetPkt {
    /// Forward link.
    pub forw: *mut SceInetPkt,
    /// Back link.
    pub back: *mut SceInetPkt,
    /// Reserved 1.
    pub m_reserved1: *mut c_void,
    /// Reserved 2.
    pub m_reserved2: *mut c_void,
    /// Read pointer.
    pub rp: *mut u8,
    /// Write pointer.
    pub wp: *mut u8,
}

/// `sceInetPktQ_t`.
#[cfg(feature = "netdev-imports")]
#[repr(C)]
pub struct SceInetPktQ {
    /// Queue head.
    pub head: *mut SceInetPkt,
    /// Queue tail.
    pub tail: *mut SceInetPkt,
}

/// Start/stop/xmit callback type (`sceInetDevOps`).
#[cfg(feature = "netdev-imports")]
pub type SceInetDevFn = extern "C" fn(*mut c_void, i32) -> i32;
/// Control callback type.
#[cfg(feature = "netdev-imports")]
pub type SceInetControlFn = extern "C" fn(*mut c_void, i32, *mut c_void, i32) -> i32;

/// `sceInetDevOps_t` (netdev.h).
#[cfg(feature = "netdev-imports")]
#[repr(C)]
pub struct SceInetDevOps {
    /// List forward.
    pub forw: *mut SceInetDevOps,
    /// List back.
    pub back: *mut SceInetDevOps,
    /// Interface name.
    pub interface: [u8; 9],
    /// Module name.
    pub module_name: *const u8,
    /// Vendor name.
    pub vendor_name: *const u8,
    /// Device name.
    pub device_name: *const u8,
    /// Bus type.
    pub bus_type: u8,
    /// Bus location.
    pub bus_loc: [u8; 31],
    /// Protocol version.
    pub prot_ver: u16,
    /// Implementation version.
    pub impl_ver: u16,
    /// Driver private data.
    pub priv_: *mut c_void,
    /// Device flags.
    pub flags: i32,
    /// Event flag id.
    pub evfid: i32,
    /// Receive queue.
    pub rcvq: SceInetPktQ,
    /// Send queue.
    pub sndq: SceInetPktQ,
    /// Start callback.
    pub start: Option<SceInetDevFn>,
    /// Stop callback.
    pub stop: Option<SceInetDevFn>,
    /// Xmit callback.
    pub xmit: Option<SceInetDevFn>,
    /// Control callback.
    pub control: Option<SceInetControlFn>,
    /// IP address.
    pub ip_addr: u32,
    /// IP mask.
    pub ip_mask: u32,
    /// Broadcast address.
    pub broad_addr: u32,
    /// Gateway address.
    pub gw_addr: u32,
    /// DNS 1.
    pub ns_addr1: u32,
    /// MTU.
    pub mtu: i32,
    /// Hardware address.
    pub hw_addr: [u8; 16],
    /// DHCP hostname.
    pub dhcp_hostname: [u8; 256],
    /// DHCP hostname length.
    pub dhcp_hostname_len: i32,
    /// DHCP flags.
    pub dhcp_flags: i32,
    /// Reserved.
    pub reserved: [*mut c_void; 4],
    /// DNS 2.
    pub ns_addr2: u32,
    /// PPPoE private.
    pub pppoe_priv: *mut c_void,
}

#[cfg(feature = "netdev-imports")]
extern "C" {
    /// `sceInetRegisterNetDevice` (netdev ordinal 4).
    pub fn sceInetRegisterNetDevice(ops: *mut SceInetDevOps) -> i32;
    /// `sceInetUnregisterNetDevice` (5).
    pub fn sceInetUnregisterNetDevice(ops: *mut SceInetDevOps) -> i32;
    /// `sceInetAllocMem` (6).
    pub fn sceInetAllocMem(ops: *mut SceInetDevOps, size: i32) -> *mut c_void;
    /// `sceInetFreeMem` (7).
    pub fn sceInetFreeMem(ops: *mut SceInetDevOps, ptr: *mut c_void);
    /// `sceInetPktEnQ` (8).
    pub fn sceInetPktEnQ(que: *mut SceInetPktQ, pkt: *mut SceInetPkt);
    /// `sceInetPktDeQ` (9).
    pub fn sceInetPktDeQ(que: *mut SceInetPktQ) -> *mut SceInetPkt;
    /// `sceInetRand` (10).
    pub fn sceInetRand() -> u32;
    /// `sceInetPrintf` (11; variadic upstream).
    pub fn sceInetPrintf(fmt: *const u8, ...) -> i32;
    /// `sceInetAllocPkt` (12).
    pub fn sceInetAllocPkt(ops: *mut SceInetDevOps, size: i32) -> *mut SceInetPkt;
    /// `sceInetFreePkt` (13).
    pub fn sceInetFreePkt(ops: *mut SceInetDevOps, pkt: *mut SceInetPkt);
}

// netdev import table (version 1.1): sceInetRegisterNetDevice=4,
// sceInetUnregisterNetDevice=5, sceInetAllocMem=6, sceInetFreeMem=7,
// sceInetPktEnQ=8, sceInetPktDeQ=9, sceInetRand=10, sceInetPrintf=11,
// sceInetAllocPkt=12, sceInetFreePkt=13, PPPoE stubs at 14/15.
#[cfg(feature = "netdev-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_netdev\n",
    "_imp_netdev:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"netdev\\0\\0\"\n",
    ".globl sceInetRegisterNetDevice\n",
    "sceInetRegisterNetDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".globl sceInetUnregisterNetDevice\n",
    "sceInetUnregisterNetDevice:\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".globl sceInetAllocMem\n",
    "sceInetAllocMem:\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".globl sceInetFreeMem\n",
    "sceInetFreeMem:\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".globl sceInetPktEnQ\n",
    "sceInetPktEnQ:\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".globl sceInetPktDeQ\n",
    "sceInetPktDeQ:\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".globl sceInetRand\n",
    "sceInetRand:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".globl sceInetPrintf\n",
    "sceInetPrintf:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".globl sceInetAllocPkt\n",
    "sceInetAllocPkt:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".globl sceInetFreePkt\n",
    "sceInetFreePkt:\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".word 0, 0\n",
);

/// `sceNetCnfList_t` (netcnf.h), 520 bytes.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfList {
    /// Entry type.
    pub typ: i32,
    /// Status.
    pub stat: i32,
    /// System name.
    pub sys_name: [u8; 256],
    /// User name.
    pub usr_name: [u8; 256],
}

/// `sceNetCnfAddress_t` (20 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceNetCnfAddress {
    /// Reserved.
    pub reserved: i32,
    /// Address bytes.
    pub data: [u8; 16],
}

/// `sceNetCnfCommand_t`.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfCommand {
    /// Next command.
    pub forw: *mut SceNetCnfCommand,
    /// Previous command.
    pub back: *mut SceNetCnfCommand,
    /// Command code.
    pub code: i32,
}

/// `sceNetCnfUnknown_t`.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfUnknown {
    /// Next.
    pub forw: *mut SceNetCnfUnknown,
    /// Previous.
    pub back: *mut SceNetCnfUnknown,
}

/// `sceNetCnfUnknownList_t`.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Default)]
pub struct SceNetCnfUnknownList {
    /// Head.
    pub head: *mut SceNetCnfUnknown,
    /// Tail.
    pub tail: *mut SceNetCnfUnknown,
}

/// Netcnf open callback type.
#[cfg(feature = "netcnf-imports")]
pub type SceNetCnfOpenFn = extern "C" fn(*const u8, *const u8, i32, i32, *mut i32) -> i32;
/// Netcnf read callback type.
#[cfg(feature = "netcnf-imports")]
pub type SceNetCnfReadFn =
    extern "C" fn(i32, *const u8, *const u8, *mut c_void, i32, i32) -> i32;
/// Netcnf close callback type.
#[cfg(feature = "netcnf-imports")]
pub type SceNetCnfCloseFn = extern "C" fn(i32) -> i32;

/// `sceNetCnfCallback_t`.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceNetCnfCallback {
    /// Callback type.
    pub typ: i32,
    /// Open hook.
    pub open: Option<SceNetCnfOpenFn>,
    /// Read hook.
    pub read: Option<SceNetCnfReadFn>,
    /// Close hook.
    pub close: Option<SceNetCnfCloseFn>,
}

/// `sceNetCnfInterface_want_allow` (76 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SceNetCnfWantAllow {
    /// MRU negotiation flag.
    pub mru_nego: u8,
    /// ACCM negotiation flag.
    pub accm_nego: u8,
    /// Magic negotiation flag.
    pub magic_nego: u8,
    /// PRC negotiation flag.
    pub prc_nego: u8,
    /// ACC negotiation flag.
    pub acc_nego: u8,
    /// Address negotiation flag.
    pub address_nego: u8,
    /// VJCOMP negotiation flag.
    pub vjcomp_nego: u8,
    /// DNS1 negotiation flag.
    pub dns1_nego: u8,
    /// DNS2 negotiation flag.
    pub dns2_nego: u8,
    /// Reserved nego bytes.
    pub reserved_nego: [u8; 7],
    /// MRU value.
    pub mru: u16,
    /// Padding.
    pub _pad: u16,
    /// ACCM value.
    pub accm: u32,
    /// Auth method.
    pub auth: u8,
    /// f_mru flag.
    pub f_mru: u8,
    /// f_accm flag.
    pub f_accm: u8,
    /// f_auth flag.
    pub f_auth: u8,
    /// IP address string.
    pub ip_address: *mut u8,
    /// IP mask string.
    pub ip_mask: *mut u8,
    /// DNS1 string.
    pub dns1: *mut u8,
    /// DNS2 string.
    pub dns2: *mut u8,
    /// Reserved values.
    pub reserved_value: [u32; 8],
}

/// `sceNetCnfInterface_t` (352 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfInterface {
    /// Interface type.
    pub typ: i32,
    /// Vendor string.
    pub vendor: *mut u8,
    /// Product string.
    pub product: *mut u8,
    /// Location string.
    pub location: *mut u8,
    /// DHCP enable.
    pub dhcp: u8,
    /// DHCP host name string.
    pub dhcp_host_name: *mut u8,
    /// DHCP host name NUL-terminated flag.
    pub dhcp_host_name_null_terminated: u8,
    /// DHCP release-on-stop flag.
    pub dhcp_release_on_stop: u8,
    /// Address string.
    pub address: *mut u8,
    /// Netmask string.
    pub netmask: *mut u8,
    /// Chat additional string.
    pub chat_additional: *mut u8,
    /// Redial count.
    pub redial_count: i32,
    /// Redial interval.
    pub redial_interval: i32,
    /// Outside number string.
    pub outside_number: *mut u8,
    /// Outside delay string.
    pub outside_delay: *mut u8,
    /// Phone numbers (10).
    pub phone_numbers: [*mut u8; 10],
    /// Answer mode.
    pub answer_mode: u8,
    /// Answer timeout.
    pub answer_timeout: i32,
    /// Dialing type.
    pub dialing_type: i32,
    /// Chat login string.
    pub chat_login: *mut u8,
    /// Auth name string.
    pub auth_name: *mut u8,
    /// Auth key string.
    pub auth_key: *mut u8,
    /// Peer name string.
    pub peer_name: *mut u8,
    /// Peer key string.
    pub peer_key: *mut u8,
    /// LCP timeout.
    pub lcp_timeout: i32,
    /// IPCP timeout.
    pub ipcp_timeout: i32,
    /// Idle timeout.
    pub idle_timeout: i32,
    /// Connect timeout.
    pub connect_timeout: i32,
    /// Want side.
    pub want: SceNetCnfWantAllow,
    /// Allow side.
    pub allow: SceNetCnfWantAllow,
    /// Log flags.
    pub log_flags: i32,
    /// Force CHAP type.
    pub force_chap_type: u8,
    /// Omit empty frame flag.
    pub omit_empty_frame: u8,
    /// PPPoE flag.
    pub pppoe: u8,
    /// PPPoE host-uniq auto flag.
    pub pppoe_host_uniq_auto: u8,
    /// PPPoE reserved.
    pub pppoe_reserved: [u8; 2],
    /// PPPoE service name.
    pub pppoe_service_name: *mut u8,
    /// PPPoE AC name.
    pub pppoe_ac_name: *mut u8,
    /// MTU.
    pub mtu: i32,
    /// LCP max configure.
    pub lcp_max_configure: u8,
    /// LCP max terminate.
    pub lcp_max_terminate: u8,
    /// IPCP max configure.
    pub ipcp_max_configure: u8,
    /// IPCP max terminate.
    pub ipcp_max_terminate: u8,
    /// Auth timeout.
    pub auth_timeout: u8,
    /// Auth max failure.
    pub auth_max_failure: u8,
    /// Reserved.
    pub reserved: [u8; 6],
    /// PHY config.
    pub phy_config: i32,
    /// Command list head.
    pub cmd_head: *mut SceNetCnfCommand,
    /// Command list tail.
    pub cmd_tail: *mut SceNetCnfCommand,
    /// Unknown keywords.
    pub unknown_list: SceNetCnfUnknownList,
}

/// `sceNetCnfDial_t` (36 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Default)]
pub struct SceNetCnfDial {
    /// Tone dial string.
    pub tone_dial: *mut u8,
    /// Pulse dial string.
    pub pulse_dial: *mut u8,
    /// Any dial string.
    pub any_dial: *mut u8,
    /// Chat init string.
    pub chat_init: *mut u8,
    /// Chat dial string.
    pub chat_dial: *mut u8,
    /// Chat answer string.
    pub chat_answer: *mut u8,
    /// Redial string.
    pub redial_string: *mut u8,
    /// Unknown keywords.
    pub unknown_list: SceNetCnfUnknownList,
}

/// `sceNetCnfCtl_t`.
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfCtl {
    /// Dial section.
    pub dial: *mut SceNetCnfDial,
    /// Interface section.
    pub ifc: *mut SceNetCnfInterface,
    /// Pair id.
    pub id: i32,
    /// Phone index.
    pub phone_index: i32,
    /// Redial index.
    pub redial_index: i32,
    /// Interface name.
    pub interface: [u8; 9],
}

/// `sceNetCnfPair_t` (40 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfPair {
    /// Next pair.
    pub forw: *mut SceNetCnfPair,
    /// Previous pair (root when tail).
    pub back: *mut SceNetCnfPair,
    /// Display name.
    pub display_name: *mut u8,
    /// Attach interface file name.
    pub attach_ifc: *mut u8,
    /// Attach device file name.
    pub attach_dev: *mut u8,
    /// Loaded interface.
    pub ifc: *mut SceNetCnfInterface,
    /// Loaded device interface.
    pub dev: *mut SceNetCnfInterface,
    /// Unknown keywords.
    pub unknown_list: SceNetCnfUnknownList,
    /// Control section.
    pub ctl: *mut SceNetCnfCtl,
}

/// `sceNetCnfRoot_t` (44 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfRoot {
    /// Pair head.
    pub pair_head: *mut SceNetCnfPair,
    /// Pair tail.
    pub pair_tail: *mut SceNetCnfPair,
    /// Format version.
    pub version: i32,
    /// Chat additional string.
    pub chat_additional: *mut u8,
    /// Redial count.
    pub redial_count: i32,
    /// Redial interval.
    pub redial_interval: i32,
    /// Outside number string.
    pub outside_number: *mut u8,
    /// Outside delay string.
    pub outside_delay: *mut u8,
    /// Dialing type.
    pub dialing_type: i32,
    /// Unknown keywords.
    pub unknown_list: SceNetCnfUnknownList,
}

/// `sceNetCnfEnv_t` (2160 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
pub struct SceNetCnfEnv {
    /// Directory name.
    pub dir_name: *const u8,
    /// Argument file name.
    pub arg_fname: *const u8,
    /// Arena base.
    pub mem_base: *mut c_void,
    /// Arena bump pointer.
    pub mem_ptr: *mut c_void,
    /// Arena end.
    pub mem_last: *mut c_void,
    /// Request kind.
    pub req: i32,
    /// Parsed root.
    pub root: *mut SceNetCnfRoot,
    /// Parsed interface.
    pub ifc: *mut SceNetCnfInterface,
    /// Skip magic check flag.
    pub f_no_check_magic: i32,
    /// Skip XOR decode flag.
    pub f_no_decode: i32,
    /// Verbose flag.
    pub f_verbose: i32,
    /// File error count.
    pub file_err: i32,
    /// Alloc error count.
    pub alloc_err: i32,
    /// Syntax error count.
    pub syntax_err: i32,
    /// Current file name.
    pub fname: *const u8,
    /// Current line number.
    pub lno: i32,
    /// Line buffer.
    pub lbuf: [u8; 1024],
    /// String scratch buffer.
    pub dbuf: [u8; 1024],
    /// Token count.
    pub ac: i32,
    /// Token pointers.
    pub av: [*const u8; 11],
}

/// `sceNetCnfRoutingEntry_t` (84 bytes).
#[cfg(feature = "netcnf-imports")]
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SceNetCnfRoutingEntry {
    /// Destination address.
    pub dstaddr: SceNetCnfAddress,
    /// Gateway address.
    pub gateway: SceNetCnfAddress,
    /// Genmask address.
    pub genmask: SceNetCnfAddress,
    /// Flags.
    pub flags: i32,
    /// MSS.
    pub mss: i32,
    /// Window.
    pub window: i32,
    /// Interface name.
    pub interface: [u8; 9],
}

#[cfg(feature = "netcnf-imports")]
extern "C" {
    /// `sceNetCnfGetCount` (netcnf ordinal 4).
    pub fn sceNetCnfGetCount(fname: *const u8, typ: i32) -> i32;
    /// `sceNetCnfGetList` (5).
    pub fn sceNetCnfGetList(fname: *const u8, typ: i32, p: *mut SceNetCnfList) -> i32;
    /// `sceNetCnfLoadEntry` (6).
    pub fn sceNetCnfLoadEntry(fname: *const u8, typ: i32, usr_name: *const u8, e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfAddEntry` (7).
    pub fn sceNetCnfAddEntry(fname: *const u8, typ: i32, usr_name: *const u8, e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfDeleteEntry` (8).
    pub fn sceNetCnfDeleteEntry(fname: *const u8, typ: i32, usr_name: *const u8) -> i32;
    /// `sceNetCnfSetLatestEntry` (9).
    pub fn sceNetCnfSetLatestEntry(fname: *const u8, typ: i32, usr_name: *const u8) -> i32;
    /// `sceNetCnfAllocMem` (10).
    pub fn sceNetCnfAllocMem(e: *mut SceNetCnfEnv, size: i32, align: i32) -> *mut c_void;
    /// `sceNetCnfInitIFC` (11).
    pub fn sceNetCnfInitIFC(ifc: *mut SceNetCnfInterface) -> i32;
    /// `sceNetCnfLoadConf` (12).
    pub fn sceNetCnfLoadConf(e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfLoadDial` (13).
    pub fn sceNetCnfLoadDial(e: *mut SceNetCnfEnv, pair: *mut SceNetCnfPair) -> i32;
    /// `sceNetCnfMergeConf` (14).
    pub fn sceNetCnfMergeConf(e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfName2Address` (15).
    pub fn sceNetCnfName2Address(paddr: *mut SceNetCnfAddress, buf: *const u8) -> i32;
    /// `sceNetCnfAddress2String` (16).
    pub fn sceNetCnfAddress2String(buf: *mut u8, len: i32, paddr: *const SceNetCnfAddress) -> i32;
    /// `sceNetCnfEditEntry` (17).
    pub fn sceNetCnfEditEntry(fname: *const u8, typ: i32, usr_name: *const u8, new_usr_name: *const u8, e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfDeleteAll` (18).
    pub fn sceNetCnfDeleteAll(dev: *const u8) -> i32;
    /// `sceNetCnfCheckCapacity` (19).
    pub fn sceNetCnfCheckCapacity(fname: *const u8) -> i32;
    /// `sceNetCnfConvA2S` (20).
    pub fn sceNetCnfConvA2S(sp_: *mut u8, dp_: *mut u8, len: i32) -> i32;
    /// `sceNetCnfConvS2A` (21).
    pub fn sceNetCnfConvS2A(sp_: *mut u8, dp_: *mut u8, len: i32) -> i32;
    /// `sceNetCnfCheckSpecialProvider` (22).
    pub fn sceNetCnfCheckSpecialProvider(fname: *const u8, typ: i32, usr_name: *const u8, e: *mut SceNetCnfEnv) -> i32;
    /// `sceNetCnfSetCallback` (23).
    pub fn sceNetCnfSetCallback(pcallback: *const SceNetCnfCallback);
}

// netcnf import table (version 1.32): sceNetCnf* at ordinals 4..23.
#[cfg(feature = "netcnf-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_netcnf\n",
    "_imp_netcnf:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0120\n",
    ".short 0\n",
    ".ascii \"netcnf\\0\\0\"\n",
    ".globl sceNetCnfGetCount\nsceNetCnfGetCount:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl sceNetCnfGetList\nsceNetCnfGetList:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl sceNetCnfLoadEntry\nsceNetCnfLoadEntry:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl sceNetCnfAddEntry\nsceNetCnfAddEntry:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl sceNetCnfDeleteEntry\nsceNetCnfDeleteEntry:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl sceNetCnfSetLatestEntry\nsceNetCnfSetLatestEntry:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl sceNetCnfAllocMem\nsceNetCnfAllocMem:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl sceNetCnfInitIFC\nsceNetCnfInitIFC:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl sceNetCnfLoadConf\nsceNetCnfLoadConf:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl sceNetCnfLoadDial\nsceNetCnfLoadDial:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl sceNetCnfMergeConf\nsceNetCnfMergeConf:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl sceNetCnfName2Address\nsceNetCnfName2Address:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl sceNetCnfAddress2String\nsceNetCnfAddress2String:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl sceNetCnfEditEntry\nsceNetCnfEditEntry:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl sceNetCnfDeleteAll\nsceNetCnfDeleteAll:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl sceNetCnfCheckCapacity\nsceNetCnfCheckCapacity:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl sceNetCnfConvA2S\nsceNetCnfConvA2S:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl sceNetCnfConvS2A\nsceNetCnfConvS2A:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl sceNetCnfCheckSpecialProvider\nsceNetCnfCheckSpecialProvider:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl sceNetCnfSetCallback\nsceNetCnfSetCallback:\n.word 0x03e00008\n.word 0x24000017\n",
    ".word 0, 0\n",
);

// --- netman import table (version 3.1) ---
// netman v3.1 exports (upstream exports.tab): 4 RegisterNetworkStack,
// 5 UnregisterNetworkStack, 6 NetIFXmit, 7 Ioctl,
// 8 NetProtStackAllocRxPacket, 9 NetProtStackFreeRxPacket,
// 10 NetProtStackEnQRxPacket, 11 RegisterNetIF, 12 UnregisterNetIF,
// 13 ToggleNetIFLinkState, 14 GetGlobalNetIFLinkState,
// 15 SetMainIF, 16 QueryMainIF, 17 SetLinkMode, 18 TxPacketNext,
// 19 TxPacketDeQ. Off by default so the netman provider crate
// itself can link this runtime without duplicate symbols.
#[cfg(feature = "netman-imports")]
extern "C" {
    /// `NetManRegisterNetworkStack` (netman ordinal 4).
    pub fn NetManRegisterNetworkStack(stack: *const c_void) -> i32;
    /// `NetManUnregisterNetworkStack` (5).
    pub fn NetManUnregisterNetworkStack();
    /// `NetManNetIFXmit` (6).
    pub fn NetManNetIFXmit();
    /// `NetManIoctl` (7).
    pub fn NetManIoctl(
        fd: i32,
        command: i32,
        arg: *mut c_void,
        arglen: i32,
        buf: *mut c_void,
        buflen: i32,
    ) -> i32;
    /// `NetManNetProtStackAllocRxPacket` (8).
    pub fn NetManNetProtStackAllocRxPacket(length: u32, payload: *mut *mut c_void) -> *mut c_void;
    /// `NetManNetProtStackFreeRxPacket` (9).
    pub fn NetManNetProtStackFreeRxPacket(packet: *mut c_void);
    /// `NetManNetProtStackEnQRxPacket` (10).
    pub fn NetManNetProtStackEnQRxPacket(packet: *mut c_void);
    /// `NetManRegisterNetIF` (11).
    pub fn NetManRegisterNetIF(netif: *const c_void) -> i32;
    /// `NetManUnregisterNetIF` (12).
    pub fn NetManUnregisterNetIF(name: *const u8);
    /// `NetManToggleNetIFLinkState` (13).
    pub fn NetManToggleNetIFLinkState(netif_id: i32, state: u8);
    /// `NetManGetGlobalNetIFLinkState` (14).
    pub fn NetManGetGlobalNetIFLinkState() -> i32;
    /// `NetManSetMainIF` (15).
    pub fn NetManSetMainIF(interface_name: *const u8) -> i32;
    /// `NetManQueryMainIF` (16).
    pub fn NetManQueryMainIF(name: *mut u8, len: i32) -> i32;
    /// `NetManSetLinkMode` (17).
    pub fn NetManSetLinkMode(interface_name: *const u8, mode: i32) -> i32;
    /// `NetManTxPacketNext` (18).
    pub fn NetManTxPacketNext(payload: *mut *mut c_void) -> i32;
    /// `NetManTxPacketDeQ` (19).
    pub fn NetManTxPacketDeQ();
}

#[cfg(feature = "netman-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_netman\n",
    "_imp_netman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0301\n",
    ".short 0\n",
    ".ascii \"netman\\0\\0\"\n",
    ".globl NetManRegisterNetworkStack\nNetManRegisterNetworkStack:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl NetManUnregisterNetworkStack\nNetManUnregisterNetworkStack:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl NetManNetIFXmit\nNetManNetIFXmit:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl NetManIoctl\nNetManIoctl:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl NetManNetProtStackAllocRxPacket\nNetManNetProtStackAllocRxPacket:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl NetManNetProtStackFreeRxPacket\nNetManNetProtStackFreeRxPacket:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl NetManNetProtStackEnQRxPacket\nNetManNetProtStackEnQRxPacket:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl NetManRegisterNetIF\nNetManRegisterNetIF:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl NetManUnregisterNetIF\nNetManUnregisterNetIF:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl NetManToggleNetIFLinkState\nNetManToggleNetIFLinkState:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl NetManGetGlobalNetIFLinkState\nNetManGetGlobalNetIFLinkState:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl NetManSetMainIF\nNetManSetMainIF:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl NetManQueryMainIF\nNetManQueryMainIF:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl NetManSetLinkMode\nNetManSetLinkMode:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl NetManTxPacketNext\nNetManTxPacketNext:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl NetManTxPacketDeQ\nNetManTxPacketDeQ:\n.word 0x03e00008\n.word 0x24000013\n",
    ".word 0, 0\n",
);

// ---- iopdebug (IOP debug library) import table -------------------------

#[cfg(feature = "iopdebug-imports")]
extern "C" {
    /// `iop_dbg_install` (iopdebug ordinal 5).
    pub fn iop_dbg_install() -> i32;
    /// `iop_dbg_remove` (6).
    pub fn iop_dbg_remove() -> i32;
    /// `iop_dbg_get_handler` (7): returns the handler pointer.
    pub fn iop_dbg_get_handler(cause: i32) -> *mut c_void;
    /// `iop_dbg_set_handler` (8): returns the previous handler.
    pub fn iop_dbg_set_handler(cause: i32, handler: *mut c_void) -> *mut c_void;
    /// `iop_dbg_get_reg_frames` (9).
    pub fn iop_dbg_get_reg_frames(def_frame: *mut *mut c_void, dbg_frame: *mut *mut c_void);
    /// `iop_dbg_get_dcic` (10).
    pub fn iop_dbg_get_dcic() -> u32;
    /// `iop_dbg_set_dcic` (11).
    pub fn iop_dbg_set_dcic(v: u32);
    /// `iop_dbg_get_bpc` (12).
    pub fn iop_dbg_get_bpc() -> u32;
    /// `iop_dbg_set_bpc` (13).
    pub fn iop_dbg_set_bpc(v: u32);
    /// `iop_dbg_get_bpcm` (14).
    pub fn iop_dbg_get_bpcm() -> u32;
    /// `iop_dbg_set_bpcm` (15).
    pub fn iop_dbg_set_bpcm(v: u32);
    /// `iop_dbg_get_bda` (16).
    pub fn iop_dbg_get_bda() -> u32;
    /// `iop_dbg_set_bda` (17).
    pub fn iop_dbg_set_bda(v: u32);
    /// `iop_dbg_get_bdam` (18).
    pub fn iop_dbg_get_bdam() -> u32;
    /// `iop_dbg_set_bdam` (19).
    pub fn iop_dbg_set_bdam(v: u32);
    /// `iop_dbg_set_bpr` (20).
    pub fn iop_dbg_set_bpr(addr: u32, mask: u32, user_mask: u32);
    /// `iop_dbg_set_bpw` (21).
    pub fn iop_dbg_set_bpw(addr: u32, mask: u32, user_mask: u32);
    /// `iop_dbg_set_bpx` (22).
    pub fn iop_dbg_set_bpx(addr: u32, mask: u32, user_mask: u32);
    /// `iop_dbg_clr_bps` (23).
    pub fn iop_dbg_clr_bps();
    /// `iop_dbg_clr_bpda` (24).
    pub fn iop_dbg_clr_bpda();
    /// `iop_dbg_clr_bpx` (25).
    pub fn iop_dbg_clr_bpx();
}

#[cfg(feature = "iopdebug-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_iopdebug\n",
    "_imp_iopdebug:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"iopdebug\\0\\0\"\n",
    ".globl iop_dbg_install\niop_dbg_install:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl iop_dbg_remove\niop_dbg_remove:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl iop_dbg_get_handler\niop_dbg_get_handler:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl iop_dbg_set_handler\niop_dbg_set_handler:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl iop_dbg_get_reg_frames\niop_dbg_get_reg_frames:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl iop_dbg_get_dcic\niop_dbg_get_dcic:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl iop_dbg_set_dcic\niop_dbg_set_dcic:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iop_dbg_get_bpc\niop_dbg_get_bpc:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl iop_dbg_set_bpc\niop_dbg_set_bpc:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl iop_dbg_get_bpcm\niop_dbg_get_bpcm:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl iop_dbg_set_bpcm\niop_dbg_set_bpcm:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl iop_dbg_get_bda\niop_dbg_get_bda:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl iop_dbg_set_bda\niop_dbg_set_bda:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl iop_dbg_get_bdam\niop_dbg_get_bdam:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl iop_dbg_set_bdam\niop_dbg_set_bdam:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl iop_dbg_set_bpr\niop_dbg_set_bpr:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl iop_dbg_set_bpw\niop_dbg_set_bpw:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl iop_dbg_set_bpx\niop_dbg_set_bpx:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl iop_dbg_clr_bps\niop_dbg_clr_bps:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl iop_dbg_clr_bpda\niop_dbg_clr_bpda:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl iop_dbg_clr_bpx\niop_dbg_clr_bpx:\n.word 0x03e00008\n.word 0x24000019\n",
    ".word 0, 0\n",
);

// ---- sbus (SBUS/SIF2 library) import table -----------------------------

#[cfg(feature = "sbus-imports")]
extern "C" {
    /// `SBUS_init` (sbus ordinal 4).
    pub fn SBUS_init() -> i32;
    /// `SBUS_deinit` (5).
    pub fn SBUS_deinit() -> i32;
    /// `SBUS_set_irq_handler` (6); `func` is an `SBUS_IrqHandlerFunc`.
    pub fn SBUS_set_irq_handler(irq: i32, func: *mut c_void, param: *mut c_void) -> *mut c_void;
    /// `SBUS_rem_irq_handler` (7).
    pub fn SBUS_rem_irq_handler(irq: i32) -> i32;
    /// `SBUS_get_reg` (8).
    pub fn SBUS_get_reg(reg_no: i32) -> u32;
    /// `SBUS_set_reg` (9).
    pub fn SBUS_set_reg(reg_no: i32, val: u32);
    /// `SBUS_interrupt_remote` (10).
    pub fn SBUS_interrupt_remote(irq: i32) -> i32;
    /// `SBUS_check_intr` (11).
    pub fn SBUS_check_intr();
    /// `SIF2_init` (12).
    pub fn SIF2_init() -> i32;
    /// `SIF2_deinit` (13).
    pub fn SIF2_deinit() -> i32;
    /// `SIF2_set_dma` (14).
    pub fn SIF2_set_dma(addr: u32, size: u32, attr: u32) -> i32;
    /// `SIF2_sync_dma` (15).
    pub fn SIF2_sync_dma();
    /// `SIF2_init_cmd` (16).
    pub fn SIF2_init_cmd() -> i32;
    /// `SIF2_set_cmd_handler` (17); `func` is a `SIF2_CmdHandlerFunc`.
    pub fn SIF2_set_cmd_handler(cid: i32, func: *mut c_void, param: *mut c_void) -> i32;
    /// `SIF2_rem_cmd_handler` (18).
    pub fn SIF2_rem_cmd_handler(cid: i32) -> i32;
    /// `SIF2_send_cmd` (19).
    pub fn SIF2_send_cmd(cid: u32, extra: *mut c_void, extra_size: i32);
}

#[cfg(feature = "sbus-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_sbus\n",
    "_imp_sbus:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sbus\\0\\0\\0\\0\"\n",
    ".globl SBUS_init\nSBUS_init:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl SBUS_deinit\nSBUS_deinit:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl SBUS_set_irq_handler\nSBUS_set_irq_handler:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl SBUS_rem_irq_handler\nSBUS_rem_irq_handler:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl SBUS_get_reg\nSBUS_get_reg:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl SBUS_set_reg\nSBUS_set_reg:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl SBUS_interrupt_remote\nSBUS_interrupt_remote:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl SBUS_check_intr\nSBUS_check_intr:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl SIF2_init\nSIF2_init:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl SIF2_deinit\nSIF2_deinit:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl SIF2_set_dma\nSIF2_set_dma:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl SIF2_sync_dma\nSIF2_sync_dma:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl SIF2_init_cmd\nSIF2_init_cmd:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl SIF2_set_cmd_handler\nSIF2_set_cmd_handler:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl SIF2_rem_cmd_handler\nSIF2_rem_cmd_handler:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl SIF2_send_cmd\nSIF2_send_cmd:\n.word 0x03e00008\n.word 0x24000013\n",
    ".word 0, 0\n",
);

// ---- acdev (arcade device service) import table ------------------------

#[cfg(feature = "acdev-imports")]
extern "C" {
    /// `SetAcMemDelayReg` (acdev ordinal 4).
    pub fn SetAcMemDelayReg(value: u32) -> i32;
    /// `GetAcMemDelayReg` (5).
    pub fn GetAcMemDelayReg() -> i32;
    /// `SetAcIoDelayReg` (6).
    pub fn SetAcIoDelayReg(value: u32) -> i32;
    /// `GetAcIoDelayReg` (7).
    pub fn GetAcIoDelayReg() -> i32;
}

#[cfg(feature = "acdev-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acdev\n",
    "_imp_acdev:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acdev\\0\\0\\0\"\n",
    ".globl SetAcMemDelayReg\nSetAcMemDelayReg:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl GetAcMemDelayReg\nGetAcMemDelayReg:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl SetAcIoDelayReg\nSetAcIoDelayReg:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl GetAcIoDelayReg\nGetAcIoDelayReg:\n.word 0x03e00008\n.word 0x24000007\n",
    ".word 0, 0\n",
);

// ---- accore (arcade core: DMA queue + interrupt dispatch) table -------

#[cfg(feature = "accore-imports")]
extern "C" {
    /// `acDmaModuleRestart` (accore ordinal 4).
    pub fn acDmaModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acDmaModuleStart` (5).
    pub fn acDmaModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acDmaModuleStatus` (6).
    pub fn acDmaModuleStatus() -> i32;
    /// `acDmaModuleStop` (7).
    pub fn acDmaModuleStop() -> i32;
    /// `acDmaSetup` (8): queue `dma` with `ops` and return its handle.
    pub fn acDmaSetup(
        dma: *mut core::ffi::c_void,
        ops: *mut core::ffi::c_void,
        priority: i32,
        slice: i32,
        output: i32,
    ) -> *mut core::ffi::c_void;
    /// `acDmaRequest` (9).
    pub fn acDmaRequest(dma: *mut core::ffi::c_void) -> i32;
    /// `acDmaRequestI` (10), from interrupt context.
    pub fn acDmaRequestI(dma: *mut core::ffi::c_void) -> i32;
    /// `acDmaCancel` (11).
    pub fn acDmaCancel(dma: *mut core::ffi::c_void, result: i32) -> i32;
    /// `acDmaCancelI` (12), from interrupt context.
    pub fn acDmaCancelI(dma: *mut core::ffi::c_void, result: i32) -> i32;
    /// `acIntrModuleRestart` (13).
    pub fn acIntrModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acIntrModuleStart` (14).
    pub fn acIntrModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acIntrModuleStatus` (15).
    pub fn acIntrModuleStatus() -> i32;
    /// `acIntrModuleStop` (16).
    pub fn acIntrModuleStop() -> i32;
    /// `acIntrRegister` (17).
    pub fn acIntrRegister(inum: i32, func: *mut core::ffi::c_void, arg: *mut core::ffi::c_void) -> i32;
    /// `acIntrRelease` (18).
    pub fn acIntrRelease(inum: i32) -> i32;
    /// `acIntrEnable` (19).
    pub fn acIntrEnable(inum: i32) -> i32;
    /// `acIntrDisable` (20).
    pub fn acIntrDisable(inum: i32) -> i32;
    /// `acIntrClear` (21).
    pub fn acIntrClear(inum: i32) -> i32;
}

#[cfg(feature = "accore-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_accore\n",
    "_imp_accore:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"accore\\0\\0\"\n",
    ".globl acDmaModuleRestart\nacDmaModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acDmaModuleStart\nacDmaModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acDmaModuleStatus\nacDmaModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acDmaModuleStop\nacDmaModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acDmaSetup\nacDmaSetup:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acDmaRequest\nacDmaRequest:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl acDmaRequestI\nacDmaRequestI:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl acDmaCancel\nacDmaCancel:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl acDmaCancelI\nacDmaCancelI:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl acIntrModuleRestart\nacIntrModuleRestart:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl acIntrModuleStart\nacIntrModuleStart:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl acIntrModuleStatus\nacIntrModuleStatus:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl acIntrModuleStop\nacIntrModuleStop:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl acIntrRegister\nacIntrRegister:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl acIntrRelease\nacIntrRelease:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl acIntrEnable\nacIntrEnable:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl acIntrDisable\nacIntrDisable:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl acIntrClear\nacIntrClear:\n.word 0x03e00008\n.word 0x24000015\n",
    ".word 0, 0\n",
);

// ---- actimer (arcade timer service) import table ----------------------

#[cfg(feature = "actimer-imports")]
extern "C" {
    /// `acTimerModuleStart` (actimer ordinal 4).
    pub fn acTimerModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acTimerModuleRestart` (5).
    pub fn acTimerModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acTimerModuleStop` (6).
    pub fn acTimerModuleStop() -> i32;
    /// `acTimerModuleStatus` (7).
    pub fn acTimerModuleStatus() -> i32;
    /// `acTimerAdd` (8): arm `timer` for `us` microseconds.
    pub fn acTimerAdd(
        timer: *mut core::ffi::c_void,
        done: *mut core::ffi::c_void,
        arg: *mut core::ffi::c_void,
        us: u32,
    ) -> i32;
    /// `acTimerRemove` (9).
    pub fn acTimerRemove(timer: *mut core::ffi::c_void) -> i32;
}

#[cfg(feature = "actimer-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_actimer\n",
    "_imp_actimer:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"actimer\\0\"\n",
    ".globl acTimerModuleStart\nacTimerModuleStart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acTimerModuleRestart\nacTimerModuleRestart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acTimerModuleStop\nacTimerModuleStop:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acTimerModuleStatus\nacTimerModuleStatus:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acTimerAdd\nacTimerAdd:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acTimerRemove\nacTimerRemove:\n.word 0x03e00008\n.word 0x24000009\n",
    ".word 0, 0\n",
);

// ---- acata (arcade ATA/ATAPI driver) import table ---------------------

#[cfg(feature = "acata-imports")]
extern "C" {
    /// `acAtaModuleRestart` (acata ordinal 4).
    pub fn acAtaModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acAtaModuleStart` (5).
    pub fn acAtaModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acAtaModuleStatus` (6).
    pub fn acAtaModuleStatus() -> i32;
    /// `acAtaModuleStop` (7).
    pub fn acAtaModuleStop() -> i32;
    /// `acAtaSetup` (8).
    pub fn acAtaSetup(
        ata: *mut core::ffi::c_void,
        done: *mut core::ffi::c_void,
        arg: *mut core::ffi::c_void,
        tmout: u32,
    ) -> *mut core::ffi::c_void;
    /// `acAtaRequest` (9).
    pub fn acAtaRequest(
        ata: *mut core::ffi::c_void,
        flag: i32,
        cmd: *mut u16,
        item: i32,
        buf: *mut core::ffi::c_void,
        size: i32,
    ) -> i32;
    /// `acAtaRequestI` (10).
    pub fn acAtaRequestI(
        ata: *mut core::ffi::c_void,
        flag: i32,
        cmd: *mut u16,
        item: i32,
        buf: *mut core::ffi::c_void,
        size: i32,
    ) -> i32;
    /// `acAtaReply` (11).
    pub fn acAtaReply(ata: *mut core::ffi::c_void) -> *mut u16;
    /// `acAtaStatus` (12).
    pub fn acAtaStatus(ata: *mut core::ffi::c_void) -> i32;
    /// `acAtapiSetup` (13).
    pub fn acAtapiSetup(
        atapi: *mut core::ffi::c_void,
        done: *mut core::ffi::c_void,
        arg: *mut core::ffi::c_void,
        tmout: u32,
    ) -> *mut core::ffi::c_void;
    /// `acAtapiRequest` (14).
    pub fn acAtapiRequest(
        atapi: *mut core::ffi::c_void,
        flag: i32,
        pkt: *mut core::ffi::c_void,
        buf: *mut core::ffi::c_void,
        size: i32,
    ) -> i32;
    /// `acAtapiRequestI` (15).
    pub fn acAtapiRequestI(
        atapi: *mut core::ffi::c_void,
        flag: i32,
        pkt: *mut core::ffi::c_void,
        buf: *mut core::ffi::c_void,
        size: i32,
    ) -> i32;
    /// `acAtapiStatus` (16).
    pub fn acAtapiStatus(atapi: *mut core::ffi::c_void) -> i32;
    /// `ata_probe` (17).
    pub fn ata_probe(atareg: *mut u16) -> i32;
}

#[cfg(feature = "acata-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acata\n",
    "_imp_acata:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acata\\0\\0\\0\"\n",
    ".globl acAtaModuleRestart\nacAtaModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acAtaModuleStart\nacAtaModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acAtaModuleStatus\nacAtaModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acAtaModuleStop\nacAtaModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acAtaSetup\nacAtaSetup:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acAtaRequest\nacAtaRequest:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl acAtaRequestI\nacAtaRequestI:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl acAtaReply\nacAtaReply:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl acAtaStatus\nacAtaStatus:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl acAtapiSetup\nacAtapiSetup:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl acAtapiRequest\nacAtapiRequest:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl acAtapiRequestI\nacAtapiRequestI:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl acAtapiStatus\nacAtapiStatus:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl ata_probe\nata_probe:\n.word 0x03e00008\n.word 0x24000011\n",
    ".word 0, 0\n",
);

// ---- acjv (arcade JV window) import table -----------------------------

#[cfg(feature = "acjv-imports")]
extern "C" {
    /// `acJvModuleRestart` (acjv ordinal 4).
    pub fn acJvModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acJvModuleStart` (5).
    pub fn acJvModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acJvModuleStatus` (6).
    pub fn acJvModuleStatus() -> i32;
    /// `acJvModuleStop` (7).
    pub fn acJvModuleStop() -> i32;
    /// `acJvRead` (8).
    pub fn acJvRead(addr: u32, buf: *mut core::ffi::c_void, size: i32) -> i32;
    /// `acJvWrite` (9).
    pub fn acJvWrite(addr: u32, buf: *mut core::ffi::c_void, size: i32) -> i32;
    /// `acJvGet` (10).
    pub fn acJvGet(addr: u32) -> i32;
    /// `acJvPut` (11).
    pub fn acJvPut(addr: u32, value: i32) -> i32;
}

#[cfg(feature = "acjv-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acjv\n",
    "_imp_acjv:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acjv\\0\\0\\0\\0\"\n",
    ".globl acJvModuleRestart\nacJvModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acJvModuleStart\nacJvModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acJvModuleStatus\nacJvModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acJvModuleStop\nacJvModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acJvRead\nacJvRead:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acJvWrite\nacJvWrite:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl acJvGet\nacJvGet:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl acJvPut\nacJvPut:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".word 0, 0\n",
);

// ---- acmem (arcade memory/EE transfer) import table ------------------

#[cfg(feature = "acmem-imports")]
extern "C" {
    /// `acMemModuleRestart` (acmem ordinal 4).
    pub fn acMemModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acMemModuleStart` (5).
    pub fn acMemModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acMemModuleStatus` (6).
    pub fn acMemModuleStatus() -> i32;
    /// `acMemModuleStop` (7).
    pub fn acMemModuleStop() -> i32;
    /// `acMemSetup` (8).
    pub fn acMemSetup(
        mem: *mut core::ffi::c_void,
        buf: *mut core::ffi::c_void,
        size: i32,
    ) -> *mut core::ffi::c_void;
    /// `acMemSend` (9).
    pub fn acMemSend(
        mem: *mut core::ffi::c_void,
        addr: u32,
        size: i32,
        retry: i32,
    ) -> i32;
    /// `acMemReceive` (10).
    pub fn acMemReceive(mem: *mut core::ffi::c_void, addr: u32, size: i32) -> i32;
    /// `acMemWait` (11).
    pub fn acMemWait(mem: *mut core::ffi::c_void, threshold: i32, retry: i32) -> i32;
}

#[cfg(feature = "acmem-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acmem\n",
    "_imp_acmem:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acmem\\0\\0\\0\"\n",
    ".globl acMemModuleRestart\nacMemModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acMemModuleStart\nacMemModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acMemModuleStatus\nacMemModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acMemModuleStop\nacMemModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acMemSetup\nacMemSetup:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acMemSend\nacMemSend:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl acMemReceive\nacMemReceive:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl acMemWait\nacMemWait:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".word 0, 0\n",
);

// ---- acram (arcade extended memory) import table ----------------------

#[cfg(feature = "acram-imports")]
extern "C" {
    /// `acRamModuleRestart` (acram ordinal 4).
    pub fn acRamModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acRamModuleStart` (5).
    pub fn acRamModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acRamModuleStatus` (6).
    pub fn acRamModuleStatus() -> i32;
    /// `acRamModuleStop` (7).
    pub fn acRamModuleStop() -> i32;
    /// `acRamSetup` (8).
    pub fn acRamSetup(
        ram: *mut core::ffi::c_void,
        done: *mut core::ffi::c_void,
        arg: *mut core::ffi::c_void,
        tmout: i32,
    ) -> *mut core::ffi::c_void;
    /// `acRamRead` (9).
    pub fn acRamRead(
        ram: *mut core::ffi::c_void,
        addr: u32,
        buf: *mut core::ffi::c_void,
        count: i32,
    ) -> i32;
    /// `acRamReadI` (10).
    pub fn acRamReadI(
        ram: *mut core::ffi::c_void,
        addr: u32,
        buf: *mut core::ffi::c_void,
        count: i32,
    ) -> i32;
    /// `acRamWrite` (11).
    pub fn acRamWrite(
        ram: *mut core::ffi::c_void,
        addr: u32,
        buf: *mut core::ffi::c_void,
        count: i32,
    ) -> i32;
    /// `acRamWriteI` (12).
    pub fn acRamWriteI(
        ram: *mut core::ffi::c_void,
        addr: u32,
        buf: *mut core::ffi::c_void,
        count: i32,
    ) -> i32;
}

#[cfg(feature = "acram-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acram\n",
    "_imp_acram:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acram\\0\\0\\0\"\n",
    ".globl acRamModuleRestart\nacRamModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acRamModuleStart\nacRamModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acRamModuleStatus\nacRamModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acRamModuleStop\nacRamModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acRamSetup\nacRamSetup:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acRamRead\nacRamRead:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl acRamReadI\nacRamReadI:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl acRamWrite\nacRamWrite:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl acRamWriteI\nacRamWriteI:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

// ---- acsram (arcade SRAM) import table --------------------------------

#[cfg(feature = "acsram-imports")]
extern "C" {
    /// `acSramModuleRestart` (acsram ordinal 4).
    pub fn acSramModuleRestart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acSramModuleStart` (5).
    pub fn acSramModuleStart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `acSramModuleStatus` (6).
    pub fn acSramModuleStatus() -> i32;
    /// `acSramModuleStop` (7).
    pub fn acSramModuleStop() -> i32;
    /// `acSramRead` (8).
    pub fn acSramRead(addr: u32, buf: *mut core::ffi::c_void, size: i32) -> i32;
    /// `acSramWrite` (9).
    pub fn acSramWrite(addr: u32, buf: *mut core::ffi::c_void, size: i32) -> i32;
}

#[cfg(feature = "acsram-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_acsram\n",
    "_imp_acsram:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"acsram\\0\\0\"\n",
    ".globl acSramModuleRestart\nacSramModuleRestart:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl acSramModuleStart\nacSramModuleStart:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl acSramModuleStatus\nacSramModuleStatus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl acSramModuleStop\nacSramModuleStop:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl acSramRead\nacSramRead:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl acSramWrite\nacSramWrite:\n.word 0x03e00008\n.word 0x24000009\n",
    ".word 0, 0\n",
);

// ---- s147mdev (System 147 multi-device manager) import table ----------

#[cfg(feature = "s147mdev-imports")]
extern "C" {
    /// `s147mdev_4_addfs` (s147mdev ordinal 4): register a device.
    pub fn s147mdev_4_addfs(drv: *mut core::ffi::c_void, unit10: i32) -> i32;
    /// `s147mdev_5_delfs` (5).
    pub fn s147mdev_5_delfs(unit10: i32) -> i32;
}

#[cfg(feature = "s147mdev-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_s147mdev\n",
    "_imp_s147mdev:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"s147mdev\\0\"\n",
    ".globl s147mdev_4_addfs\ns147mdev_4_addfs:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl s147mdev_5_delfs\ns147mdev_5_delfs:\n.word 0x03e00008\n.word 0x24000005\n",
    ".word 0, 0\n",
);

// ---- s147nand (System 147 NAND flash filesystem) import table --------

#[cfg(feature = "s147nand-imports")]
extern "C" {
    /// `s147nand_4_dumpprintinfo` (4).
    pub fn s147nand_4_dumpprintinfo(part: i32) -> i32;
    /// `s147nand_5_outerinit` (5).
    pub fn s147nand_5_outerinit() -> i32;
    /// `s147nand_6_checkformat` (6).
    pub fn s147nand_6_checkformat();
    /// `s147nand_7_multi_read_dma` (7).
    pub fn s147nand_7_multi_read_dma(ptr: *mut core::ffi::c_void, pageoffs: i32, pagecnt: i32) -> i32;
    /// `s147nand_8_multi_write_dma` (8).
    pub fn s147nand_8_multi_write_dma(ptr: *mut core::ffi::c_void, pageoffs: i32, pagecnt: i32) -> i32;
    /// `s147nand_9_get_nand_partition` (9).
    pub fn s147nand_9_get_nand_partition(part: i32) -> i32;
    /// `s147nand_10_get_nand_partition_size` (10).
    pub fn s147nand_10_get_nand_partition_size(part: i32) -> i32;
    /// `s147nand_11_erasetranslatepageoffs` (11).
    pub fn s147nand_11_erasetranslatepageoffs(pageoffs: i32) -> i32;
    /// `s147nand_12_load_logaddrtable` (12).
    pub fn s147nand_12_load_logaddrtable() -> i32;
    /// `s147nand_13_translate_blockoffs` (13).
    pub fn s147nand_13_translate_blockoffs(blockoffs: i32) -> i32;
    /// `s147nand_14_translate_pageoffs` (14).
    pub fn s147nand_14_translate_pageoffs(pageoffs: i32) -> i32;
    /// `s147nand_15_nandinit` (15).
    pub fn s147nand_15_nandinit() -> i32;
    /// `s147nand_16_getnandinfo` (16).
    pub fn s147nand_16_getnandinfo() -> *mut core::ffi::c_void;
    /// `s147nand_17_get_sema` (17).
    pub fn s147nand_17_get_sema() -> i32;
    /// `s147nand_18_enable_nand_watchdog` (18).
    pub fn s147nand_18_enable_nand_watchdog();
    /// `s147nand_19_logaddr_read` (19).
    pub fn s147nand_19_logaddr_read(tbl: *mut u16, pageoffs: i32, bytecnt: i32) -> i32;
    /// `s147nand_20_nand_read_dma` (20).
    pub fn s147nand_20_nand_read_dma(ptr: *mut core::ffi::c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32;
    /// `s147nand_21_nand_read_pio` (21).
    pub fn s147nand_21_nand_read_pio(ptr: *mut core::ffi::c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32;
    /// `s147nand_22_nand_write_dma` (22).
    pub fn s147nand_22_nand_write_dma(ptr: *mut core::ffi::c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32;
    /// `s147nand_23_nand_write_pio` (23).
    pub fn s147nand_23_nand_write_pio(ptr: *mut core::ffi::c_void, pageoffs: i32, byteoffs: i32, bytecnt: i32) -> i32;
    /// `s147nand_24_eraseoffset` (24).
    pub fn s147nand_24_eraseoffset(pageoffs: i32) -> i32;
    /// `s147nand_25_nand_blockerase` (25).
    pub fn s147nand_25_nand_blockerase(pageoffs: i32) -> i32;
    /// `s147nand_26_nand_readid` (26).
    pub fn s147nand_26_nand_readid(ptr: *mut core::ffi::c_void) -> i32;
    /// `s147nand_27_blocks2pages` (27).
    pub fn s147nand_27_blocks2pages(blocks: i32) -> i32;
    /// `s147nand_28_pages2blocks` (28).
    pub fn s147nand_28_pages2blocks(pages: i32) -> i32;
    /// `s147nand_29_pages2blockround` (29).
    pub fn s147nand_29_pages2blockround(pages: i32) -> i32;
    /// `s147nand_30_bytes2pagesnoeccround` (30).
    pub fn s147nand_30_bytes2pagesnoeccround(bytes: i32) -> i32;
}

#[cfg(feature = "s147nand-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_s147nand\n",
    "_imp_s147nand:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0402\n",
    ".short 0\n",
    ".ascii \"s147nand\"\n",
    ".globl s147nand_4_dumpprintinfo\ns147nand_4_dumpprintinfo:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl s147nand_5_outerinit\ns147nand_5_outerinit:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl s147nand_6_checkformat\ns147nand_6_checkformat:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl s147nand_7_multi_read_dma\ns147nand_7_multi_read_dma:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl s147nand_8_multi_write_dma\ns147nand_8_multi_write_dma:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl s147nand_9_get_nand_partition\ns147nand_9_get_nand_partition:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl s147nand_10_get_nand_partition_size\ns147nand_10_get_nand_partition_size:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl s147nand_11_erasetranslatepageoffs\ns147nand_11_erasetranslatepageoffs:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl s147nand_12_load_logaddrtable\ns147nand_12_load_logaddrtable:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl s147nand_13_translate_blockoffs\ns147nand_13_translate_blockoffs:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl s147nand_14_translate_pageoffs\ns147nand_14_translate_pageoffs:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl s147nand_15_nandinit\ns147nand_15_nandinit:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl s147nand_16_getnandinfo\ns147nand_16_getnandinfo:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl s147nand_17_get_sema\ns147nand_17_get_sema:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl s147nand_18_enable_nand_watchdog\ns147nand_18_enable_nand_watchdog:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl s147nand_19_logaddr_read\ns147nand_19_logaddr_read:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl s147nand_20_nand_read_dma\ns147nand_20_nand_read_dma:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl s147nand_21_nand_read_pio\ns147nand_21_nand_read_pio:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl s147nand_22_nand_write_dma\ns147nand_22_nand_write_dma:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl s147nand_23_nand_write_pio\ns147nand_23_nand_write_pio:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl s147nand_24_eraseoffset\ns147nand_24_eraseoffset:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl s147nand_25_nand_blockerase\ns147nand_25_nand_blockerase:\n.word 0x03e00008\n.word 0x24000019\n",
    ".globl s147nand_26_nand_readid\ns147nand_26_nand_readid:\n.word 0x03e00008\n.word 0x2400001a\n",
    ".globl s147nand_27_blocks2pages\ns147nand_27_blocks2pages:\n.word 0x03e00008\n.word 0x2400001b\n",
    ".globl s147nand_28_pages2blocks\ns147nand_28_pages2blocks:\n.word 0x03e00008\n.word 0x2400001c\n",
    ".globl s147nand_29_pages2blockround\ns147nand_29_pages2blockround:\n.word 0x03e00008\n.word 0x2400001d\n",
    ".globl s147nand_30_bytes2pagesnoeccround\ns147nand_30_bytes2pagesnoeccround:\n.word 0x03e00008\n.word 0x2400001e\n",
    ".word 0, 0\n",
);

// ---- accdvd (arcade CD/DVD control core) import table -----------------

#[cfg(feature = "accdvd-imports")]
extern "C" {
    /// `cdc_module_restart` (accdvd ordinal 41).
    pub fn cdc_module_restart(argc: i32, argv: *mut *mut u8) -> i32;
    /// `cdc_module_start` (42).
    pub fn cdc_module_start(argc: i32, argv: *mut *mut u8) -> i32;
    /// `cdc_module_status` (43).
    pub fn cdc_module_status() -> i32;
    /// `cdc_module_stop` (44).
    pub fn cdc_module_stop() -> i32;
    /// `cdc_geterrno` (45).
    pub fn cdc_geterrno() -> i32;
    /// `cdc_getfno` (46).
    pub fn cdc_getfno() -> i32;
    /// `cdc_seterrno` (47).
    pub fn cdc_seterrno(ret: i32) -> i32;
    /// `cdc_xfer` (48).
    pub fn cdc_xfer(
        dst: *mut core::ffi::c_void,
        src: *mut core::ffi::c_void,
        len: i32,
        dir: i32,
    ) -> i32;
    /// `cdc_error` (49).
    pub fn cdc_error() -> i32;
    /// `cdc_lookup` (50).
    pub fn cdc_lookup(
        fp: *mut core::ffi::c_void,
        name: *const u8,
        namlen: i32,
        xfer: *mut core::ffi::c_void,
    ) -> i32;
    /// `cdc_medium` (51).
    pub fn cdc_medium() -> i32;
    /// `cdc_readtoc` (52).
    pub fn cdc_readtoc(toc: *mut u8, xfer: *mut core::ffi::c_void) -> i32;
    /// `cdc_ready` (53).
    pub fn cdc_ready(nonblocking: i32) -> i32;
    /// `cdc_sync` (54).
    pub fn cdc_sync(nonblocking: i32) -> i32;
    /// `cdc_pause` (55).
    pub fn cdc_pause(done: *mut core::ffi::c_void) -> i32;
    /// `cdc_standby` (56).
    pub fn cdc_standby(done: *mut core::ffi::c_void) -> i32;
    /// `cdc_stat` (57).
    pub fn cdc_stat() -> i32;
    /// `cdc_stop` (58).
    pub fn cdc_stop(done: *mut core::ffi::c_void) -> i32;
    /// `cdc_tray` (59).
    pub fn cdc_tray(mode: i32, traycnt: *mut u32) -> i32;
    /// `cdc_seek` (60).
    pub fn cdc_seek(lsn: u32, done: *mut core::ffi::c_void) -> i32;
    /// `cdc_read` (61).
    pub fn cdc_read(
        lsn: u32,
        buf: *mut core::ffi::c_void,
        sectors: i32,
        mode: *const CdRMode,
        xfer: *mut core::ffi::c_void,
        done: *mut core::ffi::c_void,
    ) -> i32;
    /// `cdc_getpos` (62).
    pub fn cdc_getpos() -> i32;
    /// `cdc_inits` (63).
    pub fn cdc_inits(buf: *mut core::ffi::c_void, size: u32, bsize: u32) -> i32;
    /// `cdc_seeks` (64).
    pub fn cdc_seeks(lsn: u32) -> i32;
    /// `cdc_reads` (65).
    pub fn cdc_reads(
        buf: *mut core::ffi::c_void,
        sectors: i32,
        mode: i32,
        errp: *mut i32,
        xfer: *mut core::ffi::c_void,
    ) -> i32;
    /// `cdc_starts` (66).
    pub fn cdc_starts(lsn: u32, mode: *const CdRMode) -> i32;
    /// `cdc_stats` (67).
    pub fn cdc_stats() -> i32;
    /// `cdc_stops` (68).
    pub fn cdc_stops() -> i32;
    /// `cdc_pauses` (69).
    pub fn cdc_pauses() -> i32;
    /// `cdc_resumes` (70).
    pub fn cdc_resumes() -> i32;
}

#[cfg(feature = "accdvd-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_accdvd\n",
    "_imp_accdvd:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"accdvd\\0\\0\"\n",
    ".globl cdc_module_restart\ncdc_module_restart:\n.word 0x03e00008\n.word 0x24000029\n",
    ".globl cdc_module_start\ncdc_module_start:\n.word 0x03e00008\n.word 0x2400002a\n",
    ".globl cdc_module_status\ncdc_module_status:\n.word 0x03e00008\n.word 0x2400002b\n",
    ".globl cdc_module_stop\ncdc_module_stop:\n.word 0x03e00008\n.word 0x2400002c\n",
    ".globl cdc_geterrno\ncdc_geterrno:\n.word 0x03e00008\n.word 0x2400002d\n",
    ".globl cdc_getfno\ncdc_getfno:\n.word 0x03e00008\n.word 0x2400002e\n",
    ".globl cdc_seterrno\ncdc_seterrno:\n.word 0x03e00008\n.word 0x2400002f\n",
    ".globl cdc_xfer\ncdc_xfer:\n.word 0x03e00008\n.word 0x24000030\n",
    ".globl cdc_error\ncdc_error:\n.word 0x03e00008\n.word 0x24000031\n",
    ".globl cdc_lookup\ncdc_lookup:\n.word 0x03e00008\n.word 0x24000032\n",
    ".globl cdc_medium\ncdc_medium:\n.word 0x03e00008\n.word 0x24000033\n",
    ".globl cdc_readtoc\ncdc_readtoc:\n.word 0x03e00008\n.word 0x24000034\n",
    ".globl cdc_ready\ncdc_ready:\n.word 0x03e00008\n.word 0x24000035\n",
    ".globl cdc_sync\ncdc_sync:\n.word 0x03e00008\n.word 0x24000036\n",
    ".globl cdc_pause\ncdc_pause:\n.word 0x03e00008\n.word 0x24000037\n",
    ".globl cdc_standby\ncdc_standby:\n.word 0x03e00008\n.word 0x24000038\n",
    ".globl cdc_stat\ncdc_stat:\n.word 0x03e00008\n.word 0x24000039\n",
    ".globl cdc_stop\ncdc_stop:\n.word 0x03e00008\n.word 0x2400003a\n",
    ".globl cdc_tray\ncdc_tray:\n.word 0x03e00008\n.word 0x2400003b\n",
    ".globl cdc_seek\ncdc_seek:\n.word 0x03e00008\n.word 0x2400003c\n",
    ".globl cdc_read\ncdc_read:\n.word 0x03e00008\n.word 0x2400003d\n",
    ".globl cdc_getpos\ncdc_getpos:\n.word 0x03e00008\n.word 0x2400003e\n",
    ".globl cdc_inits\ncdc_inits:\n.word 0x03e00008\n.word 0x2400003f\n",
    ".globl cdc_seeks\ncdc_seeks:\n.word 0x03e00008\n.word 0x24000040\n",
    ".globl cdc_reads\ncdc_reads:\n.word 0x03e00008\n.word 0x24000041\n",
    ".globl cdc_starts\ncdc_starts:\n.word 0x03e00008\n.word 0x24000042\n",
    ".globl cdc_stats\ncdc_stats:\n.word 0x03e00008\n.word 0x24000043\n",
    ".globl cdc_stops\ncdc_stops:\n.word 0x03e00008\n.word 0x24000044\n",
    ".globl cdc_pauses\ncdc_pauses:\n.word 0x03e00008\n.word 0x24000045\n",
    ".globl cdc_resumes\ncdc_resumes:\n.word 0x03e00008\n.word 0x24000046\n",
    ".word 0, 0\n",
);

// ---- pvrdrv (Personal Video Recorder driver) import table ------------

#[cfg(feature = "pvrdrv-imports")]
extern "C" {
    /// `DvrdrvResetSystem` (pvrdrv ordinal 4).
    pub fn DvrdrvResetSystem() -> i32;
    /// `DvrdrvEnableIntr` (5).
    pub fn DvrdrvEnableIntr(a1: u16) -> i32;
    /// `DvrdrvDisableIntr` (6).
    pub fn DvrdrvDisableIntr(a1: i16) -> i32;
    /// `DvrdrvRegisterIntrHandler` (7).
    pub fn DvrdrvRegisterIntrHandler(
        a1: i32,
        arg: *mut core::ffi::c_void,
        a3: *mut core::ffi::c_void,
    ) -> i32;
    /// `DvrdrvUnregisterIntrHandler` (8).
    pub fn DvrdrvUnregisterIntrHandler(a1: *mut core::ffi::c_void) -> i32;
    /// `DvrdrvExecCmdAck` (9).
    pub fn DvrdrvExecCmdAck(a1: *mut core::ffi::c_void) -> i32;
    /// `DvrdrvExecCmdAckComp` (10).
    pub fn DvrdrvExecCmdAckComp(a1: *mut core::ffi::c_void) -> i32;
    /// `DvrdrvExecCmdAckDmaSendComp` (11).
    pub fn DvrdrvExecCmdAckDmaSendComp(a1: *mut core::ffi::c_void) -> i32;
    /// `DvrdrvExecCmdAckDmaRecvComp` (12).
    pub fn DvrdrvExecCmdAckDmaRecvComp(a1: *mut core::ffi::c_void) -> i32;
    /// `DvrdrvExecCmdAckDma2Comp` (13).
    pub fn DvrdrvExecCmdAckDma2Comp(a1: *mut core::ffi::c_void) -> i32;
}

#[cfg(feature = "pvrdrv-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_pvrdrv\n",
    "_imp_pvrdrv:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"pvrdrv\\0\\0\"\n",
    ".globl DvrdrvResetSystem\nDvrdrvResetSystem:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DvrdrvEnableIntr\nDvrdrvEnableIntr:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl DvrdrvDisableIntr\nDvrdrvDisableIntr:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl DvrdrvRegisterIntrHandler\nDvrdrvRegisterIntrHandler:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl DvrdrvUnregisterIntrHandler\nDvrdrvUnregisterIntrHandler:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl DvrdrvExecCmdAck\nDvrdrvExecCmdAck:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl DvrdrvExecCmdAckComp\nDvrdrvExecCmdAckComp:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl DvrdrvExecCmdAckDmaSendComp\nDvrdrvExecCmdAckDmaSendComp:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl DvrdrvExecCmdAckDmaRecvComp\nDvrdrvExecCmdAckDmaRecvComp:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl DvrdrvExecCmdAckDma2Comp\nDvrdrvExecCmdAckDma2Comp:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".word 0, 0\n",
);

// ---- iLinkman (IEEE 1394 / i.Link manager) import table ---------------

#[cfg(feature = "ilinkman-imports")]
extern "C" {
    /// `iLinkEnableSBus` (iLinkman ordinal 4).
    pub fn iLinkEnableSBus();
    /// `iLinkResetSBus` (6).
    pub fn iLinkResetSBus();
    /// `iLinkSetNodeCapabilities` (7).
    pub fn iLinkSetNodeCapabilities(capabilities: u32) -> u32;
    /// `iLinkSetTrCallbackHandler` (8): install a transaction callback,
    /// returning the previous one.
    pub fn iLinkSetTrCallbackHandler(
        function: *mut core::ffi::c_void,
    ) -> *mut core::ffi::c_void;
    /// `iLinkGetGenerationNumber` (9).
    pub fn iLinkGetGenerationNumber() -> i32;
    /// `iLinkGetLocalNodeID` (10).
    pub fn iLinkGetLocalNodeID() -> i32;
    /// `iLinkGetNodeCount` (11).
    pub fn iLinkGetNodeCount() -> i32;
    /// `iLinkTrAlloc` (12): reserve a transaction context.
    pub fn iLinkTrAlloc(node_id: u16, speed: u8) -> i32;
    /// `iLinkTrFree` (13).
    pub fn iLinkTrFree(tr_context: i32);
    /// `iLinkTrWrite` (14).
    pub fn iLinkTrWrite(
        tr_context: i32,
        offset_high: u16,
        offset_low: u32,
        buffer: *mut core::ffi::c_void,
        n_bytes: u32,
    ) -> i32;
    /// `iLinkTrRead` (15).
    pub fn iLinkTrRead(
        tr_context: i32,
        offset_high: u16,
        offset_low: u32,
        buffer: *mut core::ffi::c_void,
        n_bytes: u32,
    ) -> i32;
    /// `iLinkGetNodeMaxSpeed` (20).
    pub fn iLinkGetNodeMaxSpeed(node_id: u16) -> i32;
    /// `iLinkGetNodeTrSpeed` (21).
    pub fn iLinkGetNodeTrSpeed(tr_context: i32) -> i32;
    /// `iLinkSetNodeTrSpeed` (22).
    pub fn iLinkSetNodeTrSpeed(tr_context: i32, speed: u8) -> i32;
    /// `iLinkFindUnit` (23).
    pub fn iLinkFindUnit(unit_in_list: i32, unit_spec: u32, unit_sw_version: u32) -> i32;
    /// `iLinkReadCROM` (24).
    pub fn iLinkReadCROM(
        node_id: u16,
        offset: u32,
        n_quads: u32,
        buffer: *mut u32,
    ) -> i32;
}

#[cfg(feature = "ilinkman-imports")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_iLinkman\n",
    "_imp_iLinkman:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"iLinkman\"\n",
    ".globl iLinkEnableSBus\niLinkEnableSBus:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl iLinkResetSBus\niLinkResetSBus:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl iLinkSetNodeCapabilities\niLinkSetNodeCapabilities:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl iLinkSetTrCallbackHandler\niLinkSetTrCallbackHandler:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl iLinkGetGenerationNumber\niLinkGetGenerationNumber:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl iLinkGetLocalNodeID\niLinkGetLocalNodeID:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl iLinkGetNodeCount\niLinkGetNodeCount:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iLinkTrAlloc\niLinkTrAlloc:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl iLinkTrFree\niLinkTrFree:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl iLinkTrWrite\niLinkTrWrite:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl iLinkTrRead\niLinkTrRead:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl iLinkGetNodeMaxSpeed\niLinkGetNodeMaxSpeed:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl iLinkGetNodeTrSpeed\niLinkGetNodeTrSpeed:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl iLinkSetNodeTrSpeed\niLinkSetNodeTrSpeed:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl iLinkFindUnit\niLinkFindUnit:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl iLinkReadCROM\niLinkReadCROM:\n.word 0x03e00008\n.word 0x24000018\n",
    ".word 0, 0\n",
);
