//! `Network_Manager` IOP module (ps2sdk `iop/network/netman`
//! port, v2.1): the NETMAN core — network-interface registry,
//! link-state tracking, the EE RPC server (SID `0x4239`), and
//! the EE packet-ring client that feeds frames between the
//! Network IF driver (SMAP, via the modular hook table) and
//! the EE network stack. Transliteration of netman.c +
//! rpc_server.c + rpc_client.c. The module wires itself to a
//! modular SMAP driver when present.
//!
//! The `netdev` provider (`netdev.c`, sceInet* device ops for
//! drivers such as the USB `an986`) is also ported and
//! registered as the second export table: registration wraps
//! the driver into a `NetManNetIF` adaptor, packet alloc/enq/
//! deq bridge to the registered protocol stack's packet funcs,
//! and AllocMem/Rand/Printf keep upstream's stubbed behavior.
//! Limitation (V3.7 decision stands): in upstream that path
//! feeds lwIP via `tcpip.irx`, which Prussia excludes in
//! favor of the self-contained `ps2ips` stack, so netdev
//! drivers register and queue correctly but frames only reach
//! an EE-registered protocol stack, not ps2ips directly.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! netman.irx target/iop/release/prussia_iop_netman`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CancelAlarm, ClearEventFlag, CreateEventFlag, CreateSema, CreateThread,
    CpuResumeIntr,
    CpuSuspendIntr, DelayThread, DeleteEventFlag, DeleteSema, DeleteThread, FreeSysMemory,
    GetThreadId,
    RegisterLibraryEntries, SetAlarm, SetEventFlag, SignalSema, StartThread, TerminateThread,
    WaitEventFlag, WaitSema, SysClock,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifAddCmdHandler, sceSifBindRpc, sceSifCallRpc, sceSifInitRpc, sceSifRegisterRpc,
    sceSifRemoveCmdHandler, sceSifRemoveRpc, sceSifRemoveRpcQueue, sceSifRpcLoop, sceSifSetDma,
    sceSifSetRpcQueue, SifCmdHandler, SifCmdHeader, SifDmaTransfer, SifRpcClientData,
    SifRpcDataQueue, SifRpcFunc, SifRpcServerData, SmapModularExportTable, SmapModularHookTable,
    SmapModularGetExportTable,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("Network_Manager", 2, 1);

/// NETMAN RPC service id.
const NETMAN_RPC_NUMBER: i32 = 0x4239;
/// SIF command id for EE->IOP frame notifications.
const NETMAN_SIFCMD_ID: i32 = 0x8000_000Du32 as i32;
/// Max frame size in the EE ring.
const NETMAN_MAX_FRAME_SIZE: usize = 1536;
/// EE ring blocks.
const NETMAN_RPC_BLOCK_SIZE: usize = 64;
/// Frames grouped per DMA batch.
const NETMAN_FRAME_GROUP_SIZE: usize = 8;
/// Grouping delay (sysclock units ≈ 1ms at IOP clock).
const FRAME_GROUPING_INTERVAL: u32 = 36864;

/// Max NETIF entries.
const NETMAN_MAX_NETIF_COUNT: usize = 2;

/// NETIF flags.
const NETMAN_NETIF_IN_USE: u16 = 0x80;
/// ETHERNET.
const NETMAN_NETIF_ETHERNET: u16 = 1;
/// LINK_UP.
const NETMAN_NETIF_LINK_UP: u16 = 4;
/// EVF_UP.
const NETMAN_NETIF_EVF_UP: u32 = 0x01;
/// EVF_DOWN.
const NETMAN_NETIF_EVF_DOWN: u32 = 0x02;

/// errno values.
const ENOMEM: i32 = 12;
/// EIO.
const EIO: i32 = 5;
/// ENXIO.
const ENXIO: i32 = 6;

/// `struct NetManBD` (netman_rpc.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct NetManBd {
    /// Length (0 = free).
    pub length: u16,
    /// Alignment offset.
    pub offset: u16,
    /// Packet token (unused EE->IOP).
    pub packet: *mut c_void,
    /// Payload pointer (unused EE->IOP).
    pub payload: *mut c_void,
    /// Unused.
    pub unused: u32,
}

const _: () = assert!(core::mem::size_of::<NetManBd>() == 16);

/// `struct NetManNetProtStack` (netman.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct NetProtStack {
    /// Link up callback.
    pub link_state_up: Option<extern "C" fn()>,
    /// Link down callback.
    pub link_state_down: Option<extern "C" fn()>,
    /// RX alloc.
    pub alloc_rx_packet: Option<extern "C" fn(u32, *mut *mut c_void) -> *mut c_void>,
    /// RX free.
    pub free_rx_packet: Option<extern "C" fn(*mut c_void)>,
    /// RX enqueue.
    pub enq_rx_packet: Option<extern "C" fn(*mut c_void)>,
    /// TX next.
    pub next_tx_packet: Option<extern "C" fn(*mut *mut c_void) -> i32>,
    /// TX dequeue.
    pub deq_tx_packet: Option<extern "C" fn()>,
    /// EE-only after (null on IOP).
    pub after_tx_packet: *mut c_void,
    /// EE-only realloc (null on IOP).
    pub realloc_rx_packet: *mut c_void,
}

const STACK_EMPTY: NetProtStack = NetProtStack {
    link_state_up: None,
    link_state_down: None,
    alloc_rx_packet: None,
    free_rx_packet: None,
    enq_rx_packet: None,
    next_tx_packet: None,
    deq_tx_packet: None,
    after_tx_packet: core::ptr::null_mut(),
    realloc_rx_packet: core::ptr::null_mut(),
};

/// `struct NetManNetIF` (netman.h).
#[repr(C)]
pub struct NetManNetIf {
    /// Name (4 bytes).
    pub name: [u8; 4],
    /// Flags.
    pub flags: u16,
    /// Id (internal).
    pub id: i16,
    /// Init.
    pub init: extern "C" fn() -> i32,
    /// Deinit.
    pub deinit: extern "C" fn(),
    /// Xmit.
    pub xmit: extern "C" fn(),
    /// Ioctl.
    pub ioctl: extern "C" fn(u32, *mut c_void, u32, *mut c_void, u32) -> i32,
    /// EventFlag id.
    pub event_flag_id: i32,
}

const _: () = assert!(core::mem::size_of::<NetManNetIf>() == 28);

/// EE packet buffer descriptor (rpc_client.c NetManPacketBuffer).
#[derive(Clone, Copy)]
struct PacketBuffer {
    handle: *mut c_void,
    payload: *mut c_void,
    length: u32,
}

struct Inner {
    main_stack: NetProtStack,
    netifs: [NetManNetIf; NETMAN_MAX_NETIF_COUNT],
    main_netif: *mut NetManNetIf,
    initialized: bool,
    nif_link_state: u8,
    next_netif_id: u8,
    io_sema: i32,
    // rpc_client state
    ee_client: SifRpcClientData,
    ee_frame_buffer: *mut u8,
    ee_frame_status: *mut NetManBd,
    ee_frame_status_ee: *mut NetManBd,
    ee_wr_ptr: u16,
    num_frames: u16,
    dmat_reqs: [SifDmaTransfer; NETMAN_FRAME_GROUP_SIZE * 2],
    pbufs: [PacketBuffer; NETMAN_RPC_BLOCK_SIZE],
    client_sema: i32,
    // rpc_server state
    tx_frame_buffer: *mut u8,
    tx_frame_status: *mut NetManBd,
    ee_tx_frame_status: *mut NetManBd,
    iop_rd_ptr: u16,
    rpc_thread_id: i32,
    rpc_initialized: bool,
    rpc_stack_initialized: bool,
    result_value: i32,
    tx_buffer: [u8; 80],
    smap_export: *const SmapModularExportTable,
    smap_netif_id: i32,
    smap_link_up: bool,
}

const BD_EMPTY: NetManBd = NetManBd {
    length: 0,
    offset: 0,
    packet: core::ptr::null_mut(),
    payload: core::ptr::null_mut(),
    unused: 0,
};

const NETIF_EMPTY: NetManNetIf = NetManNetIf {
    name: [0; 4],
    flags: 0,
    id: 0,
    init: noop_init,
    deinit: noop_deinit,
    xmit: noop_xmit,
    ioctl: noop_ioctl,
    event_flag_id: -1,
};

extern "C" fn noop_init() -> i32 {
    0
}
extern "C" fn noop_deinit() {}
extern "C" fn noop_xmit() {}
extern "C" fn noop_ioctl(_c: u32, _a: *mut c_void, _al: u32, _o: *mut c_void, _l: u32) -> i32 {
    -1
}

#[allow(clippy::declare_interior_mutable_const)]
static mut DATA: Inner = Inner {
    main_stack: STACK_EMPTY,
    netifs: [NETIF_EMPTY, NETIF_EMPTY],
    main_netif: core::ptr::null_mut(),
    initialized: false,
    nif_link_state: 0,
    next_netif_id: 0,
    io_sema: -1,
    ee_client: SifRpcClientData {
        pkt_addr: core::ptr::null_mut(),
        rpc_id: 0,
        sema_id: 0,
        mode: 0,
        command: 0,
        buf: core::ptr::null_mut(),
        cbuf: core::ptr::null_mut(),
        end_function: None,
        end_param: core::ptr::null_mut(),
        server: core::ptr::null_mut(),
    },
    ee_frame_buffer: core::ptr::null_mut(),
    ee_frame_status: core::ptr::null_mut(),
    ee_frame_status_ee: core::ptr::null_mut(),
    ee_wr_ptr: 0,
    num_frames: 0,
    dmat_reqs: [SifDmaTransfer {
        src: core::ptr::null_mut(),
        dest: core::ptr::null_mut(),
        size: 0,
        attr: 0,
    }; NETMAN_FRAME_GROUP_SIZE * 2],
    pbufs: [PacketBuffer {
        handle: core::ptr::null_mut(),
        payload: core::ptr::null_mut(),
        length: 0,
    }; NETMAN_RPC_BLOCK_SIZE],
    client_sema: -1,
    tx_frame_buffer: core::ptr::null_mut(),
    tx_frame_status: core::ptr::null_mut(),
    ee_tx_frame_status: core::ptr::null_mut(),
    iop_rd_ptr: 0,
    rpc_thread_id: -1,
    rpc_initialized: false,
    rpc_stack_initialized: false,
    result_value: 0,
    tx_buffer: [0; 80],
    smap_export: core::ptr::null(),
    smap_netif_id: -1,
    smap_link_up: false,
};

fn inner() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn nm_malloc(size: i32) -> *mut u8 {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let r = AllocSysMemory(1, size, core::ptr::null_mut()) as *mut u8;
        CpuResumeIntr(state);
        r
    }
}

#[inline(never)]
fn nm_free(p: *mut c_void) {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        FreeSysMemory(p);
        CpuResumeIntr(state);
    }
}

#[inline(never)]
fn io_wait() {
    unsafe {
        let d = inner();
        if (*d).io_sema >= 0 {
            WaitSema((*d).io_sema);
        }
    }
}
#[inline(never)]
fn io_signal() {
    unsafe {
        let d = inner();
        if (*d).io_sema >= 0 {
            SignalSema((*d).io_sema);
        }
    }
}

// --- NETMAN core (netman.c) ---

#[inline(never)]
fn update_stack_link_state() {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if (*d).nif_link_state != 0 {
                if let Some(f) = (*d).main_stack.link_state_up {
                    f();
                }
            } else if let Some(f) = (*d).main_stack.link_state_down {
                f();
            }
        }
    }
}

/// `NetManToggleGlobalNetIFLinkState` (netman ordinal 13 helper).
#[no_mangle]
pub extern "C" fn NetManToggleGlobalNetIFLinkState(state: u8) {
    unsafe {
        let d = inner();
        (*d).nif_link_state = state;
        update_stack_link_state();
    }
}

/// `NetManGetGlobalNetIFLinkState` (netman ordinal 14).
#[no_mangle]
pub extern "C" fn NetManGetGlobalNetIFLinkState() -> i32 {
    unsafe { (*inner()).nif_link_state as i32 }
}

#[inline(never)]
fn update_netif_status() {
    unsafe {
        let d = inner();
        if !(*d).main_netif.is_null() && (*(*d).main_netif).flags & NETMAN_NETIF_IN_USE == 0 {
            (*d).main_netif = core::ptr::null_mut();
        }
        if (*d).main_netif.is_null() {
            let mut i = 0;
            while i < NETMAN_MAX_NETIF_COUNT {
                if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE != 0 {
                    (*d).main_netif = (*d).netifs.as_mut_ptr().add(i);
                    break;
                }
                i += 1;
            }
        }
        let up = !(*d).main_netif.is_null()
            && ((*(*d).main_netif).flags & NETMAN_NETIF_LINK_UP != 0);
        NetManToggleGlobalNetIFLinkState(if up { 1 } else { 0 });
    }
}

/// `NetManRegisterNetworkStack` (netman ordinal 4).
#[no_mangle]
pub extern "C" fn NetManRegisterNetworkStack(stack: *const NetProtStack) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        if !(*d).initialized {
            (*d).main_stack = *stack;
            (*d).initialized = true;
            let _ = d;
            update_stack_link_state();
        }
        io_signal();
    }
    0
}

/// `NetManUnregisterNetworkStack` (netman ordinal 5).
#[no_mangle]
pub extern "C" fn NetManUnregisterNetworkStack() {
    unsafe {
        let d = inner();
        io_wait();
        let mut i = 0;
        while i < NETMAN_MAX_NETIF_COUNT {
            if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE != 0 {
                (*d).netifs[i].flags = 0;
                let deinit = (*d).netifs[i].deinit;
                deinit();
            }
            i += 1;
        }
        update_netif_status();
        (*d).main_stack = STACK_EMPTY;
        (*d).initialized = false;
        io_signal();
    }
}

/// `NetManNetIFXmit` (netman ordinal 6).
#[no_mangle]
pub extern "C" fn NetManNetIFXmit() {
    unsafe {
        let d = inner();
        if !(*d).main_netif.is_null() {
            let x = (*(*d).main_netif).xmit;
            x();
        }
    }
}

/// `NetManIoctl` (netman ordinal 7).
#[no_mangle]
pub extern "C" fn NetManIoctl(
    command: u32,
    args: *mut c_void,
    args_len: u32,
    output: *mut c_void,
    length: u32,
) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        let result = if !(*d).main_netif.is_null() {
            let f = (*(*d).main_netif).ioctl;
            f(command, args, args_len, output, length)
        } else {
            -1
        };
        io_signal();
        result
    }
}

/// `NetManNetProtStackAllocRxPacket` (netman ordinal 8).
#[no_mangle]
pub extern "C" fn NetManNetProtStackAllocRxPacket(length: u32, payload: *mut *mut c_void) -> *mut c_void {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if let Some(f) = (*d).main_stack.alloc_rx_packet {
                return f(length, payload);
            }
        }
    }
    core::ptr::null_mut()
}

/// `NetManNetProtStackFreeRxPacket` (netman ordinal 9).
#[no_mangle]
pub extern "C" fn NetManNetProtStackFreeRxPacket(packet: *mut c_void) {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if let Some(f) = (*d).main_stack.free_rx_packet {
                f(packet);
            }
        }
    }
}

/// `NetManNetProtStackEnQRxPacket` (netman ordinal 10).
#[no_mangle]
pub extern "C" fn NetManNetProtStackEnQRxPacket(packet: *mut c_void) {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if let Some(f) = (*d).main_stack.enq_rx_packet {
                f(packet);
            }
        }
    }
}

/// `NetManTxPacketNext` (netman ordinal 18).
#[no_mangle]
pub extern "C" fn NetManTxPacketNext(payload: *mut *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if let Some(f) = (*d).main_stack.next_tx_packet {
                return f(payload);
            }
        }
    }
    0
}

/// `NetManTxPacketDeQ` (netman ordinal 19).
#[no_mangle]
pub extern "C" fn NetManTxPacketDeQ() {
    unsafe {
        let d = inner();
        if (*d).initialized {
            if let Some(f) = (*d).main_stack.deq_tx_packet {
                f();
            }
        }
    }
}

/// `NetManRegisterNetIF` (netman ordinal 11).
#[no_mangle]
pub extern "C" fn NetManRegisterNetIF(netif: *mut NetManNetIf) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        let mut result = -ENOMEM;
        let mut i = 0;
        while i < NETMAN_MAX_NETIF_COUNT {
            if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE == 0 {
                if ((*netif).init)() == 0 {
                    let ev = IopEvent {
                        attr: 0,
                        option: 0,
                        bits: 0,
                    };
                    let ef = CreateEventFlag(core::ptr::addr_of!(ev) as *const c_void);
                    if ef >= 0 {
                        (*netif).event_flag_id = ef;
                        (*d).netifs[i] = core::ptr::read(netif);
                        (*d).netifs[i].flags |= NETMAN_NETIF_IN_USE;
                        let id = (((*d).next_netif_id as u32) << 8) | i as u32;
                        (*d).netifs[i].id = id as i16;
                        result = id as i32;
                        update_netif_status();
                        (*d).next_netif_id += 1;
                    } else {
                        result = ef;
                    }
                } else {
                    result = -EIO;
                }
                break;
            }
            i += 1;
        }
        io_signal();
        result
    }
}

/// `NetManUnregisterNetIF` (netman ordinal 12).
#[no_mangle]
pub extern "C" fn NetManUnregisterNetIF(name: *const u8) {
    unsafe {
        let d = inner();
        io_wait();
        let mut i = 0;
        while i < NETMAN_MAX_NETIF_COUNT {
            if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE != 0
                && str_eq((*d).netifs[i].name.as_ptr(), name)
            {
                (*d).netifs[i].flags = 0;
                let deinit = (*d).netifs[i].deinit;
                deinit();
                DeleteEventFlag((*d).netifs[i].event_flag_id);
                update_netif_status();
                break;
            }
            i += 1;
        }
        io_signal();
    }
}

#[inline(always)]
fn str_eq(a: *const u8, b: *const u8) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            if ca != *b.add(i) {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}

/// `NetManToggleNetIFLinkState` (netman ordinal 13).
#[no_mangle]
pub extern "C" fn NetManToggleNetIFLinkState(netif_id: i32, state: u8) {
    unsafe {
        let d = inner();
        io_wait();
        let idx = (netif_id & 0xFF) as usize;
        if idx < NETMAN_MAX_NETIF_COUNT
            && netif_id == (*d).netifs[idx].id as i32
            && (*d).netifs[idx].flags & NETMAN_NETIF_IN_USE != 0
        {
            let ef = (*d).netifs[idx].event_flag_id;
            ClearEventFlag(ef, !(NETMAN_NETIF_EVF_UP | NETMAN_NETIF_EVF_DOWN));
            if state != 0 {
                (*d).netifs[idx].flags |= NETMAN_NETIF_LINK_UP;
                SetEventFlag(ef, NETMAN_NETIF_EVF_UP);
            } else {
                (*d).netifs[idx].flags &= !NETMAN_NETIF_LINK_UP;
                SetEventFlag(ef, NETMAN_NETIF_EVF_DOWN);
            }
            update_netif_status();
        }
        io_signal();
    }
}

/// `NetManSetMainIF` (netman ordinal 15).
#[no_mangle]
pub extern "C" fn NetManSetMainIF(name: *const u8) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        let mut result = -ENXIO;
        let mut i = 0;
        while i < NETMAN_MAX_NETIF_COUNT {
            if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE != 0
                && str_eq((*d).netifs[i].name.as_ptr(), name)
            {
                (*d).main_netif = (*d).netifs.as_mut_ptr().add(i);
                result = 0;
                break;
            }
            i += 1;
        }
        io_signal();
        result
    }
}

/// `NetManQueryMainIF` (netman ordinal 16).
#[no_mangle]
pub extern "C" fn NetManQueryMainIF(name: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        let result = if !(*d).main_netif.is_null()
            && (*(*d).main_netif).flags & NETMAN_NETIF_IN_USE != 0
        {
            let src = (*(*d).main_netif).name.as_ptr();
            let mut k = 0;
            while k < 4 {
                *name.add(k) = *src.add(k);
                k += 1;
            }
            *name.add(4) = 0;
            0
        } else {
            -ENXIO
        };
        io_signal();
        result
    }
}

/// `NetManSetLinkMode` (netman ordinal 17).
#[no_mangle]
pub extern "C" fn NetManSetLinkMode(mode: i32) -> i32 {
    unsafe {
        let d = inner();
        io_wait();
        let (result, evfid) = if !(*d).main_netif.is_null() {
            let evfid = (*(*d).main_netif).event_flag_id;
            ClearEventFlag(evfid, !NETMAN_NETIF_EVF_DOWN);
            let f = (*(*d).main_netif).ioctl;
            let mut mode_val = mode;
            let r = f(
                0x100B, // NETMAN_NETIF_IOCTL_ETH_SET_LINK_MODE
                core::ptr::addr_of_mut!(mode_val) as *mut c_void,
                4,
                core::ptr::null_mut(),
                0,
            );
            (r, evfid)
        } else {
            (-1, -1)
        };
        io_signal();
        if result == 0 && evfid >= 0 {
            WaitEventFlag(evfid, NETMAN_NETIF_EVF_DOWN, WEF_OR_CONST, core::ptr::null_mut());
        }
        result
    }
}

const WEF_OR_CONST: i32 = 1;


// --- EE RPC client (rpc_client.c) ---

/// `NetManInitRPCClient`: allocate the EE frame ring and bind.
#[inline(never)]
fn init_rpc_client() -> i32 {
    unsafe {
        let d = inner();
        if (*d).ee_frame_buffer.is_null() {
            (*d).ee_frame_buffer = nm_malloc((NETMAN_RPC_BLOCK_SIZE * NETMAN_MAX_FRAME_SIZE) as i32);
        }
        if (*d).ee_frame_status.is_null() {
            (*d).ee_frame_status =
                nm_malloc((NETMAN_RPC_BLOCK_SIZE * core::mem::size_of::<NetManBd>()) as i32)
                    as *mut NetManBd;
        }
        if (*d).ee_frame_buffer.is_null() || (*d).ee_frame_status.is_null() {
            return -ENOMEM;
        }
        core::ptr::write_bytes((*d).ee_frame_buffer, 0, NETMAN_RPC_BLOCK_SIZE * NETMAN_MAX_FRAME_SIZE);
        core::ptr::write_bytes(
            (*d).ee_frame_status as *mut u8,
            0,
            NETMAN_RPC_BLOCK_SIZE * core::mem::size_of::<NetManBd>(),
        );
        (*d).ee_wr_ptr = 0;
        (*d).num_frames = 0;
        let mut i = 0;
        while i < NETMAN_RPC_BLOCK_SIZE {
            (*(*d).ee_frame_status.add(i)).length = u16::MAX;
            i += 1;
        }
        let cd = core::ptr::addr_of_mut!((*d).ee_client);
        let mut result: i32;
        loop {
            result = sceSifBindRpc(cd, NETMAN_RPC_NUMBER, 0);
            if result >= 0 && !(*cd).server.is_null() {
                break;
            }
            DelayThread(500);
        }
        // EEInitResult { result, FrameBufferStatus }
        let mut rx = [0u8; 16];
        let frame_status_ptr = (*d).ee_frame_status as *mut c_void;
        result = sceSifCallRpc(
            cd,
            0, // NETMAN_EE_RPC_FUNC_INIT
            0,
            core::ptr::addr_of!(frame_status_ptr) as *const c_void,
            4,
            rx.as_mut_ptr() as *mut c_void,
            16,
            None,
            core::ptr::null_mut(),
        );
        if result >= 0 {
            result = i32::from_le_bytes([rx[0], rx[1], rx[2], rx[3]]);
            if result == 0 {
                (*d).ee_frame_status_ee =
                    core::ptr::read_unaligned(rx.as_ptr().add(4) as *const *mut NetManBd);
                let sp = IopSema {
                    attr: 0,
                    option: b"NetMan\0".as_ptr() as u32,
                    initial: 1,
                    max: 1,
                };
                (*d).client_sema = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
            }
        }
        result
    }
}

#[inline(never)]
fn deinit_rpc_client() {
    unsafe {
        let d = inner();
        if !(*d).ee_frame_buffer.is_null() {
            nm_free((*d).ee_frame_buffer as *mut c_void);
            (*d).ee_frame_buffer = core::ptr::null_mut();
        }
        if !(*d).ee_frame_status.is_null() {
            nm_free((*d).ee_frame_status as *mut c_void);
            (*d).ee_frame_status = core::ptr::null_mut();
        }
        if (*d).client_sema >= 0 {
            DeleteSema((*d).client_sema);
            (*d).client_sema = -1;
        }
        (*d).ee_client = core::mem::zeroed();
    }
}

#[inline(never)]
fn rpc_toggle_global_link_state(state: i32) {
    unsafe {
        let d = inner();
        if (*d).client_sema >= 0 {
            WaitSema((*d).client_sema);
        }
        let mut tx = [0u8; 16];
        core::ptr::copy_nonoverlapping(
            &state as *const i32 as *const u8,
            tx.as_mut_ptr(),
            4,
        );
        sceSifCallRpc(
            core::ptr::addr_of_mut!((*d).ee_client),
            3, // NETMAN_EE_RPC_FUNC_HANDLE_LINK_STATUS_CHANGE
            0,
            tx.as_ptr() as *const c_void,
            4,
            core::ptr::null_mut(),
            0,
            None,
            core::ptr::null_mut(),
        );
        if (*d).client_sema >= 0 {
            SignalSema((*d).client_sema);
        }
    }
}

// EE frame-ring alloc/enq (rpc_client.c)

extern "C" fn rpc_alloc_rx_packet(length: u32, payload: *mut *mut c_void) -> *mut c_void {
    unsafe {
        let d = inner();
        let bd = (*d).ee_frame_status.add((*d).ee_wr_ptr as usize);
        while (*bd).length != 0 {}
        let result = (*d).pbufs.as_mut_ptr().add((*d).ee_wr_ptr as usize);
        (*result).handle = bd as *mut c_void;
        (*result).payload = (*d).ee_frame_buffer.add(
            (*d).ee_wr_ptr as usize * NETMAN_MAX_FRAME_SIZE,
        ) as *mut c_void;
        (*result).length = length;
        *payload = (*result).payload;
        result as *mut c_void
    }
}

extern "C" fn rpc_free_rx_packet(packet: *mut c_void) {
    unsafe {
        if !packet.is_null() {
            (*(packet as *mut PacketBuffer)).handle = core::ptr::null_mut();
        }
    }
}

extern "C" fn frame_send_cb(_arg: *mut c_void) -> u32 {
    if send_frames_to_ee(1) == 0 {
        0
    } else {
        FRAME_GROUPING_INTERVAL
    }
}

#[inline(never)]
fn frame_cb_ptr() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(frame_send_cb)
}

#[inline(never)]
fn send_frames_to_ee(mode: i32) -> i32 {
    unsafe {
        let d = inner();
        if (*d).num_frames > 0 {
            // mark last entry with interrupt-on-complete attr
            let last = (*d).dmat_reqs.as_mut_ptr().add(((*d).num_frames as usize - 1) * 2 + 1);
            (*last).attr = 0x8000_0000u32 as i32; // SIF_DMA_INT_O
            let mut res: i32;
            loop {
                let mut state: i32 = 0;
                if mode == 0 {
                    CpuSuspendIntr(&mut state);
                }
                res = sceSifSetDma((*d).dmat_reqs.as_ptr(), 2 * (*d).num_frames as i32);
                if mode == 0 {
                    CpuResumeIntr(state);
                }
                if mode != 0 && res == 0 {
                    return -1;
                }
                if res != 0 {
                    break;
                }
            }
            (*d).num_frames = 0;
        }
    }
    0
}

#[inline(never)]
fn enq_frame(frame: *const c_void, length: u32) {
    unsafe {
        let d = inner();
        CancelAlarm(frame_cb_ptr(), core::ptr::null_mut());
        if (*d).num_frames as usize >= NETMAN_FRAME_GROUP_SIZE {
            send_frames_to_ee(0);
        }
        let bd = (*d).ee_frame_status.add((*d).ee_wr_ptr as usize);
        (*bd).length = length as u16;
        let dmat = (*d).dmat_reqs.as_mut_ptr().add((*d).num_frames as usize * 2);
        (*dmat).src = frame as *mut u8;
        (*dmat).dest = (*bd).payload as *mut u8;
        (*dmat).size = ((length + 3) & !3) as i32;
        (*dmat).attr = 0;
        (*dmat.add(1)).src = (*d).ee_frame_status.add((*d).ee_wr_ptr as usize) as *mut u8;
        (*dmat.add(1)).dest = (*d)
            .ee_frame_status_ee
            .add((*d).ee_wr_ptr as usize) as *mut u8;
        (*dmat.add(1)).size = core::mem::size_of::<NetManBd>() as i32;
        (*dmat.add(1)).attr = 0;
        (*d).num_frames += 1;
        (*d).ee_wr_ptr = ((*d).ee_wr_ptr + 1) % (NETMAN_RPC_BLOCK_SIZE as u16);
        if (*d).num_frames as usize >= NETMAN_FRAME_GROUP_SIZE {
            send_frames_to_ee(0);
        } else {
            let clock = SysClock {
                lo: FRAME_GROUPING_INTERVAL,
                hi: 0,
            };
            SetAlarm(&clock, frame_cb_ptr(), core::ptr::null_mut());
        }
    }
}

extern "C" fn rpc_enq_rx_packet(packet: *mut c_void) {
    unsafe {
        let pb = packet as *const PacketBuffer;
        enq_frame((*pb).payload, (*pb).length);
    }
}

// --- EE RPC server (rpc_server.c) ---

extern "C" fn rpc_link_state_up() {
    rpc_toggle_global_link_state(1);
}
extern "C" fn rpc_link_state_down() {
    rpc_toggle_global_link_state(0);
}

extern "C" fn rpc_next_tx_packet(payload: *mut *mut c_void) -> i32 {
    unsafe {
        let d = inner();
        let idx = (*d).iop_rd_ptr as usize;
        if (*d).tx_frame_buffer.is_null() || (*d).tx_frame_status.is_null() {
            return 0;
        }
        let bd = (*d).tx_frame_status.add(idx);
        *payload = (*d)
            .tx_frame_buffer
            .add(idx * NETMAN_MAX_FRAME_SIZE + (*bd).offset as usize) as *mut c_void;
        (*bd).length as i32
    }
}

#[inline(never)]
fn clear_buffer_len(index: usize) {
    unsafe {
        let d = inner();
        if (*d).ee_tx_frame_status.is_null() {
            // EE never registered its status array; still clear ours.
            if !(*d).tx_frame_status.is_null() {
                (*(*d).tx_frame_status.add(index)).length = 0;
            }
            return;
        }
        let zero = BD_EMPTY;
        (*(*d).tx_frame_status.add(index)).length = 0;
        let mut dmat = SifDmaTransfer {
            src: core::ptr::addr_of!(zero) as *mut u8,
            dest: (*d).ee_tx_frame_status.add(index) as *mut u8,
            size: core::mem::size_of::<NetManBd>() as i32,
            attr: 0,
        };
        let mut id: i32;
        loop {
            let mut state: i32 = 0;
            CpuSuspendIntr(&mut state);
            id = sceSifSetDma(&mut dmat, 1);
            CpuResumeIntr(state);
            if id != 0 {
                break;
            }
        }
    }
}

extern "C" fn rpc_deq_tx_packet() {
    unsafe {
        let d = inner();
        let idx = (*d).iop_rd_ptr as usize;
        clear_buffer_len(idx);
        (*d).iop_rd_ptr = (((*d).iop_rd_ptr + 1) % (NETMAN_RPC_BLOCK_SIZE as u16)) as u16;
    }
}

static mut RPC_SDATA: SifRpcServerData = SifRpcServerData::new();
static mut RPC_QDATA: SifRpcDataQueue = SifRpcDataQueue::new();
#[repr(C, align(16))]
struct RpcBuf80([u8; 80]);
static mut RPC_BUF: RpcBuf80 = RpcBuf80([0; 80]);

#[inline(never)]
fn rpc_sdata_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_SDATA))
}
#[inline(never)]
fn rpc_qdata_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_QDATA))
}
#[inline(never)]
fn rpc_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUF)) as *mut c_void
}

extern "C" fn handle_rx_event(packet: *mut SifCmdHeader, _common: *mut c_void) {
    unsafe {
        let d = inner();
        let opt = (*packet).opt;
        let id = (opt & 0xFF) as usize;
        let offset = ((opt >> 8) & 0xFF) as u16;
        let len = ((opt >> 16) & 0xFFFF) as u16;
        if !(*d).tx_frame_status.is_null() && id < NETMAN_RPC_BLOCK_SIZE {
            (*(*d).tx_frame_status.add(id)).length = len;
            (*(*d).tx_frame_status.add(id)).offset = offset;
        }
        NetManNetIFXmit();
    }
}

extern "C" fn netman_rpc_handler(fno: i32, buffer: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let d = inner();
        match fno {
            0 => {
                (*d).result_value = init_rpc_client();
                core::ptr::addr_of_mut!((*d).result_value) as *mut c_void
            }
            1 => {
                // DEINIT
                if (*d).rpc_stack_initialized {
                    (*d).rpc_stack_initialized = false;
                    NetManUnregisterNetworkStack();
                    if !(*d).tx_frame_buffer.is_null() {
                        nm_free((*d).tx_frame_buffer as *mut c_void);
                        (*d).tx_frame_buffer = core::ptr::null_mut();
                    }
                    if !(*d).tx_frame_status.is_null() {
                        nm_free((*d).tx_frame_status as *mut c_void);
                        (*d).tx_frame_status = core::ptr::null_mut();
                    }
                    (*d).ee_tx_frame_status = core::ptr::null_mut();
                }
                sceSifRemoveCmdHandler(NETMAN_SIFCMD_ID);
                deinit_rpc_client();
                core::ptr::null_mut()
            }
            2 => {
                // REG_NETWORK_STACK
                if (*d).tx_frame_buffer.is_null() {
                    (*d).tx_frame_buffer =
                        nm_malloc((NETMAN_MAX_FRAME_SIZE * NETMAN_RPC_BLOCK_SIZE) as i32);
                }
                if (*d).tx_frame_status.is_null() {
                    (*d).tx_frame_status = nm_malloc(
                        (NETMAN_RPC_BLOCK_SIZE * core::mem::size_of::<NetManBd>()) as i32,
                    ) as *mut NetManBd;
                }
                let mut result = -ENOMEM;
                if !(*d).tx_frame_buffer.is_null() && !(*d).tx_frame_status.is_null() {
                    (*d).ee_tx_frame_status = *(buffer as *const *mut NetManBd);
                    core::ptr::write_bytes(
                        (*d).tx_frame_status as *mut u8,
                        0,
                        NETMAN_RPC_BLOCK_SIZE * core::mem::size_of::<NetManBd>(),
                    );
                    core::ptr::write_bytes(
                        (*d).tx_frame_buffer,
                        0,
                        NETMAN_MAX_FRAME_SIZE * NETMAN_RPC_BLOCK_SIZE,
                    );
                    (*d).iop_rd_ptr = 0;
                    let stack = NetProtStack {
                        link_state_up: Some(rpc_link_state_up),
                        link_state_down: Some(rpc_link_state_down),
                        alloc_rx_packet: Some(rpc_alloc_rx_packet),
                        free_rx_packet: Some(rpc_free_rx_packet),
                        enq_rx_packet: Some(rpc_enq_rx_packet),
                        next_tx_packet: Some(rpc_next_tx_packet),
                        deq_tx_packet: Some(rpc_deq_tx_packet),
                        after_tx_packet: core::ptr::null_mut(),
                        realloc_rx_packet: core::ptr::null_mut(),
                    };
                    result = NetManRegisterNetworkStack(&stack);
                    if result == 0 {
                        sceSifAddCmdHandler(NETMAN_SIFCMD_ID, handle_rx_event, core::ptr::null_mut());
                    }
                }
                (*d).rpc_stack_initialized = true;
                (*d).result_value = result;
                // RegNetworkStackResult { result, FrameBuffer, FrameBufferStatus }
                let txb = (*d).tx_buffer.as_mut_ptr();
                core::ptr::write_unaligned(txb as *mut i32, result);
                core::ptr::write_unaligned(txb.add(4) as *mut *mut c_void, (*d).tx_frame_buffer as *mut c_void);
                core::ptr::write_unaligned(txb.add(8) as *mut *mut c_void, (*d).tx_frame_status as *mut c_void);
                txb as *mut c_void
            }
            3 => {
                if (*d).rpc_stack_initialized {
                    (*d).rpc_stack_initialized = false;
                    NetManUnregisterNetworkStack();
                    if !(*d).tx_frame_buffer.is_null() {
                        nm_free((*d).tx_frame_buffer as *mut c_void);
                        (*d).tx_frame_buffer = core::ptr::null_mut();
                    }
                    if !(*d).tx_frame_status.is_null() {
                        nm_free((*d).tx_frame_status as *mut c_void);
                        (*d).tx_frame_status = core::ptr::null_mut();
                    }
                    (*d).ee_tx_frame_status = core::ptr::null_mut();
                }
                sceSifRemoveCmdHandler(NETMAN_SIFCMD_ID);
                core::ptr::null_mut()
            }
            4 => {
                // IOCTL: command u32, args[64], args_len, output ptr, length
                let command = *(buffer as *const u32);
                let args = (buffer as *const u8).add(4) as *mut c_void;
                let args_len = *(buffer as *const u32).add(17);
                let output = *(buffer as *const *mut c_void).add(18);
                let length = *(buffer as *const u32).add(19);
                let r = NetManIoctl(command, args, args_len, output, length);
                let txb = (*d).tx_buffer.as_mut_ptr();
                core::ptr::write_unaligned(txb as *mut i32, r);
                txb as *mut c_void
            }
            5 => {
                // SET_MAIN_NETIF: name at buffer
                let r = NetManSetMainIF(buffer as *const u8);
                let txb = (*d).tx_buffer.as_mut_ptr();
                core::ptr::write_unaligned(txb as *mut i32, r);
                txb as *mut c_void
            }
            6 => {
                // QUERY_MAIN_NETIF: { result, name[4] } into tx buffer
                let txb = (*d).tx_buffer.as_mut_ptr() as *mut u8;
                let r = NetManQueryMainIF(txb.add(4));
                core::ptr::write_unaligned(txb as *mut i32, r);
                txb as *mut c_void
            }
            7 => {
                (*d).result_value = NetManSetLinkMode(*(buffer as *const i32));
                core::ptr::addr_of_mut!((*d).result_value) as *mut c_void
            }
            _ => {
                (*d).result_value = -1;
                core::ptr::addr_of_mut!((*d).result_value) as *mut c_void
            }
        }
    }
}

extern "C" fn netman_rpc_srv(_args: *mut c_void) {
    unsafe {
        let d = inner();
        let qd = rpc_qdata_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let f: SifRpcFunc = netman_rpc_handler;
        sceSifRegisterRpc(
            rpc_sdata_ptr(),
            NETMAN_RPC_NUMBER,
            f,
            rpc_buf_ptr(),
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
        let _ = d;
    }
}

#[inline(never)]
fn init_rpc_server() -> i32 {
    unsafe {
        let d = inner();
        if !(*d).rpc_initialized {
            let param = IopThread {
                attr: 0x0200_0000,
                option: 0,
                func: netman_rpc_srv as *const c_void,
                stack_size: 0x600,
                priority: 0x27,
            };
            let tid = CreateThread(&param as *const IopThread as *mut c_void);
            if tid < 0 {
                return tid;
            }
            StartThread(tid, core::ptr::null_mut());
            (*d).rpc_thread_id = tid;
            (*d).rpc_initialized = true;
        }
    }
    0
}

#[inline(never)]
fn deinit_rpc_server() {
    unsafe {
        let d = inner();
        if (*d).rpc_initialized {
            sceSifRemoveRpc(rpc_sdata_ptr(), rpc_qdata_ptr());
            sceSifRemoveRpcQueue(rpc_qdata_ptr());
            TerminateThread((*d).rpc_thread_id);
            DeleteThread((*d).rpc_thread_id);
            (*d).rpc_thread_id = -1;
            (*d).rpc_initialized = false;
        }
    }
}


// --- modular SMAP glue ---

extern "C" fn smap_link_up_hook() -> i32 {
    unsafe {
        let d = inner();
        (*d).smap_link_up = true;
        if (*d).smap_netif_id >= 0 {
            NetManToggleNetIFLinkState((*d).smap_netif_id, 1);
        }
        rpc_toggle_global_link_state(1);
    }
    0
}

extern "C" fn smap_link_down_hook() -> i32 {
    unsafe {
        let d = inner();
        (*d).smap_link_up = false;
        if (*d).smap_netif_id >= 0 {
            NetManToggleNetIFLinkState((*d).smap_netif_id, 0);
        }
        rpc_toggle_global_link_state(0);
    }
    0
}

extern "C" fn smap_hook_tx_next(payload: *mut *mut c_void) -> i32 {
    rpc_next_tx_packet(payload)
}

extern "C" fn smap_hook_tx_deq(data: *mut *mut c_void) -> i32 {
    let _ = data;
    rpc_deq_tx_packet();
    1
}

static SMAP_HOOKS: SmapModularHookTable = SmapModularHookTable {
    version: 1,
    tx_packet_next: Some(smap_hook_tx_next),
    tx_packet_deq: Some(smap_hook_tx_deq),
    link_state_down: Some(smap_link_down_hook),
    link_state_up: Some(smap_link_up_hook),
    stack_alloc_rx_packet: Some(rpc_alloc_rx_packet_wrap),
    enq_rx_packet: Some(rpc_enq_rx_packet_wrap),
};

extern "C" fn rpc_alloc_rx_packet_wrap(length: u16, payload: *mut *mut c_void) -> *mut c_void {
    rpc_alloc_rx_packet(length as u32, payload)
}

extern "C" fn rpc_enq_rx_packet_wrap(packet: *mut c_void) -> i32 {
    rpc_enq_rx_packet(packet);
    1
}

extern "C" fn smap_if_init() -> i32 {
    0
}

extern "C" fn smap_if_deinit() {}

extern "C" fn smap_if_xmit() {
    unsafe {
        let d = inner();
        if !(*d).smap_export.is_null() {
            let f = (*(*d).smap_export).xmit;
            f();
        }
    }
}

extern "C" fn smap_if_ioctl(
    command: u32,
    _args: *mut c_void,
    _args_len: u32,
    output: *mut c_void,
    length: u32,
) -> i32 {
    unsafe {
        let d = inner();
        let exp = (*d).smap_export;
        let stats = if exp.is_null() {
            core::ptr::null()
        } else {
            (*exp).runtime_stats_ptr as *const RuntimeStatsView
        };
        let stat_u32 = |v: u32, out: *mut c_void, len: u32| -> i32 {
            if !out.is_null() && len >= 4 {
                core::ptr::write_unaligned(out as *mut u32, v);
            }
            v as i32
        };
        match command {
            0x1000 => {
                // ETH_GET_MAC
                if !exp.is_null() && !output.is_null() {
                    let f = (*exp).get_mac_address;
                    f(output as *mut u8);
                }
                0
            }
            0x1001 => 0, // GET_LINK_MODE: AUTO (modular has no getter)
            0x1002 => stat_val(stats, 0, output, length),
            0x1003 => stat_val(stats, 1, output, length),
            0x1004 => stat_val(stats, 2, output, length),
            0x1005 => stat_val(stats, 3, output, length),
            0x1006 => stat_val(stats, 4, output, length),
            0x1007 => stat_val(stats, 5, output, length),
            0x1008 => stat_val(stats, 6, output, length),
            0x1009 => stat_val(stats, 7, output, length),
            0x100A => {
                // ETH_GET_STATUS: {u8 link_status, u8 link_mode, stats}
                if !output.is_null() && length >= 4 {
                    *(output as *mut u8) = (*d).smap_link_up as u8;
                    *(output as *mut u8).add(1) = 0; // AUTO
                    if !stats.is_null() && length >= 40 {
                        core::ptr::copy_nonoverlapping(
                            stats as *const u8,
                            (output as *mut u8).add(4),
                            36,
                        );
                    }
                }
                0
            }
            0x100B => 0, // SET_LINK_MODE: ignored in modular glue
            0x3000 => {
                let state = (*d).smap_link_up as i32;
                if !output.is_null() && length >= 4 {
                    core::ptr::write_unaligned(output as *mut i32, state);
                }
                state
            }
            0x3001 => stat_val(stats, 8, output, length),
            0x3002 => stat_val(stats, 9, output, length),
            _ => 0,
        }
    }
}

/// RuntimeStats layout mirror (smap_modular.h).
#[repr(C)]
#[derive(Clone, Copy)]
struct RuntimeStatsView {
    rx_dropped: u32,
    rx_error: u32,
    rx_overrun: u16,
    rx_badlen: u16,
    rx_badfcs: u16,
    rx_badalign: u16,
    tx_dropped: u32,
    tx_error: u32,
    tx_loss_cr: u16,
    tx_edefer: u16,
    tx_collision: u16,
    tx_underrun: u16,
    rx_alloc_fail: u16,
}

#[inline(never)]
fn stat_val(stats: *const RuntimeStatsView, which: u32, output: *mut c_void, length: u32) -> i32 {
    unsafe {
        let v: u32 = if stats.is_null() {
            0
        } else {
            match which {
                0 => (*stats).rx_overrun as u32,
                1 => (*stats).rx_badlen as u32,
                2 => (*stats).rx_badfcs as u32,
                3 => (*stats).rx_badalign as u32,
                4 => (*stats).tx_loss_cr as u32,
                5 => (*stats).tx_edefer as u32,
                6 => ((*stats).tx_collision
                    + (*stats).tx_loss_cr
                    + (*stats).tx_edefer) as u32,
                7 => (*stats).tx_underrun as u32,
                8 => (*stats).tx_dropped,
                _ => (*stats).rx_dropped,
            }
        };
        if !output.is_null() && length >= 4 {
            core::ptr::write_unaligned(output as *mut u32, v);
        }
        v as i32
    }
}

static mut SMAP_NETIF: NetManNetIf = NetManNetIf {
    name: *b"SMAP",
    flags: NETMAN_NETIF_ETHERNET,
    id: 0,
    init: smap_if_init,
    deinit: smap_if_deinit,
    xmit: smap_if_xmit,
    ioctl: smap_if_ioctl,
    event_flag_id: -1,
};

#[inline(never)]
fn init_smap_glue() {
    unsafe {
        let d = inner();
        let exp = SmapModularGetExportTable();
        if exp.is_null() || (*exp).version != 1 {
            return;
        }
        (*d).smap_export = exp;
        let reg = (*exp).register_hook;
        let _ = reg(core::ptr::addr_of!(SMAP_HOOKS), 0);
        let id = NetManRegisterNetIF(core::ptr::addr_of_mut!(SMAP_NETIF));
        if id >= 0 {
            (*d).smap_netif_id = id;
        }
    }
}

// --- netdev provider (netdev.c) ---

/// `sceInetPktQ_t`.
#[repr(C)]
pub struct SceInetPktQ {
    /// Queue head.
    pub head: *mut SceInetPkt,
    /// Queue tail.
    pub tail: *mut SceInetPkt,
}

/// `sceInetPkt_t`.
#[repr(C)]
pub struct SceInetPkt {
    /// Forward link.
    pub forw: *mut SceInetPkt,
    /// Back link.
    pub back: *mut SceInetPkt,
    /// Reserved (pbuf handle for the netman bridge).
    pub m_reserved1: *mut c_void,
    /// Reserved.
    pub m_reserved2: *mut c_void,
    /// Read pointer.
    pub rp: *mut u8,
    /// Write pointer.
    pub wp: *mut u8,
}

const _: () = assert!(core::mem::size_of::<SceInetPkt>() == 24);
const _: () = assert!(core::mem::size_of::<SceInetPktQ>() == 8);

/// `sceInetDevOps_t` (netdev.h; non-opaque pkt fields).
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
    pub start: Option<extern "C" fn(*mut c_void, i32) -> i32>,
    /// Stop callback.
    pub stop: Option<extern "C" fn(*mut c_void, i32) -> i32>,
    /// Xmit callback.
    pub xmit: Option<extern "C" fn(*mut c_void, i32) -> i32>,
    /// Control callback.
    pub control: Option<extern "C" fn(*mut c_void, i32, *mut c_void, i32) -> i32>,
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

const _: () = assert!(core::mem::offset_of!(SceInetDevOps, module_name) == 20);
const _: () = assert!(core::mem::offset_of!(SceInetDevOps, priv_) == 68);
const _: () = assert!(core::mem::offset_of!(SceInetDevOps, rcvq) == 80);
const _: () = assert!(core::mem::offset_of!(SceInetDevOps, start) == 96);
const _: () = assert!(core::mem::offset_of!(SceInetDevOps, control) == 108);
const _: () = assert!(core::mem::offset_of!(SceInetDevOps, hw_addr) == 136);
const _: () = assert!(core::mem::size_of::<SceInetDevOps>() == 440);

/// `NetManEthRuntimeStats` (netman.h).
#[repr(C)]
#[derive(Default)]
struct EthRuntimeStats {
    rx_dropped: u32,
    rx_error: u32,
    rx_overrun: u16,
    rx_badlen: u16,
    rx_badfcs: u16,
    rx_badalign: u16,
    tx_dropped: u32,
    tx_error: u32,
    tx_losscr: u16,
    tx_edefer: u16,
    tx_coll: u16,
    tx_underrun: u16,
    rx_alloc_fail: u16,
}

/// `NetManEthStatus`.
#[repr(C)]
#[derive(Default)]
struct EthStatus {
    link_status: u8,
    link_mode: u8,
    stats: EthRuntimeStats,
}

static mut NETDEV_OPS: *mut SceInetDevOps = core::ptr::null_mut();
static mut NETDEV_DEQ_PKT: SceInetPkt = SceInetPkt {
    forw: core::ptr::null_mut(),
    back: core::ptr::null_mut(),
    m_reserved1: core::ptr::null_mut(),
    m_reserved2: core::ptr::null_mut(),
    rp: core::ptr::null_mut(),
    wp: core::ptr::null_mut(),
};
static mut NETDEV_ALLOC_PKT: SceInetPkt = SceInetPkt {
    forw: core::ptr::null_mut(),
    back: core::ptr::null_mut(),
    m_reserved1: core::ptr::null_mut(),
    m_reserved2: core::ptr::null_mut(),
    rp: core::ptr::null_mut(),
    wp: core::ptr::null_mut(),
};

#[inline(never)]
fn netdev_ops() -> *mut SceInetDevOps {
    core::hint::black_box(unsafe { *core::ptr::addr_of!(NETDEV_OPS) })
}

const NDCC_SET_NEGO_MODE: u32 = 0x8102_0000;
const NDCC_GET_LINK_STATUS: u32 = 0x8003_0000;
const NDCC_GET_RX_ERRORS: u32 = 0x8001_0004;
const NDCC_GET_RX_OVER_ER: u32 = 0x8001_1003;
const NDCC_GET_RX_LENGTH_ER: u32 = 0x8001_1002;
const NDCC_GET_RX_CRC_ER: u32 = 0x8001_1004;
const NDCC_GET_RX_FRAME_ER: u32 = 0x8001_1005;
const NDCC_GET_TX_ERRORS: u32 = 0x8001_0005;
const NDCC_GET_TX_CARRIER_ER: u32 = 0x8001_1009;
const NDCC_GET_TX_WINDOW_ER: u32 = 0x8001_100C;
const NDCC_GET_COLLISIONS: u32 = 0x8001_1001;
const NDCC_GET_TX_FIFO_ER: u32 = 0x8001_100A;
const NDCC_GET_RX_DROPPED: u32 = 0x8001_0006;

#[inline(never)]
fn netdev_control(ops: *mut SceInetDevOps, code: u32, ptr: *mut c_void, len: i32) -> i32 {
    unsafe {
        match (*ops).control {
            Some(f) => f((*ops).priv_, code as i32, ptr, len),
            None => -1,
        }
    }
}

extern "C" fn netdev_adaptor_start() -> i32 {
    let ops = netdev_ops();
    if ops.is_null() {
        return 0;
    }
    unsafe {
        if let Some(f) = (*ops).start {
            f((*ops).priv_, 0);
        }
    }
    0
}

extern "C" fn netdev_adaptor_stop() {
    let ops = netdev_ops();
    if ops.is_null() {
        return;
    }
    unsafe {
        if let Some(f) = (*ops).stop {
            f((*ops).priv_, 0);
        }
    }
}

extern "C" fn netdev_adaptor_xmit() {
    let ops = netdev_ops();
    if ops.is_null() {
        return;
    }
    unsafe {
        if let Some(f) = (*ops).xmit {
            f((*ops).priv_, 0);
        }
    }
}

extern "C" fn netdev_adaptor_ioctl(
    command: u32,
    args: *mut c_void,
    _args_len: u32,
    output: *mut c_void,
    length: u32,
) -> i32 {
    const GET_MAC: u32 = 0x1000;
    const GET_LINK_MODE: u32 = 0x1001;
    const GET_RX_EOVERRUN: u32 = 0x1002;
    const GET_RX_EBADLEN: u32 = 0x1003;
    const GET_RX_EBADFCS: u32 = 0x1004;
    const GET_RX_EBADALIGN: u32 = 0x1005;
    const GET_TX_ELOSSCR: u32 = 0x1006;
    const GET_TX_EEDEFER: u32 = 0x1007;
    const GET_TX_ECOLL: u32 = 0x1008;
    const GET_TX_EUNDERRUN: u32 = 0x1009;
    const GET_STATUS: u32 = 0x100A;
    const SET_LINK_MODE: u32 = 0x100B;
    const GET_LINK_STATUS: u32 = 0x3000;
    const GET_TX_DROPPED: u32 = 0x3001;
    const GET_RX_DROPPED: u32 = 0x3002;
    const MODE_10M_HDX: i32 = 1;
    const MODE_10M_FDX: i32 = 2;
    const MODE_100M_HDX: i32 = 3;
    const MODE_100M_FDX: i32 = 4;
    const DISABLE_PAUSE: i32 = 0x40;

    let ops = netdev_ops();
    if ops.is_null() {
        return 0;
    }
    let mut result: i32 = 0;
    let mut ret2: i32 = 0;
    match command {
        GET_MAC => {
            let n = if (length as usize) > 16 { 16 } else { length as usize };
            unsafe {
                core::ptr::copy_nonoverlapping(
                    (*ops).hw_addr.as_ptr(),
                    output as *mut u8,
                    n,
                )
            };
        }
        GET_LINK_MODE => {
            netdev_control(ops, 0x8002_0000, &mut ret2 as *mut i32 as *mut c_void, 4);
            if ret2 & 0x08 != 0 {
                result = MODE_100M_FDX;
            }
            if ret2 & 0x04 != 0 {
                result = MODE_100M_HDX;
            }
            if ret2 & 0x02 != 0 {
                result = MODE_10M_FDX;
            }
            if ret2 & 0x01 != 0 {
                result = MODE_10M_HDX;
            }
            if ret2 & 0x40 == 0 {
                result |= DISABLE_PAUSE;
            }
        }
        GET_LINK_STATUS => {
            netdev_control(ops, NDCC_GET_LINK_STATUS, &mut ret2 as *mut i32 as *mut c_void, 4);
            result = if ret2 > 0 { 1 } else { 0 };
        }
        GET_TX_DROPPED => {
            netdev_control(ops, NDCC_GET_TX_ERRORS, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_RX_DROPPED => {
            netdev_control(ops, NDCC_GET_RX_ERRORS, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_RX_EOVERRUN => {
            netdev_control(ops, NDCC_GET_RX_OVER_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_RX_EBADLEN => {
            netdev_control(ops, NDCC_GET_RX_LENGTH_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_RX_EBADFCS => {
            netdev_control(ops, NDCC_GET_RX_CRC_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_RX_EBADALIGN => {
            netdev_control(ops, NDCC_GET_RX_FRAME_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_TX_ELOSSCR => {
            netdev_control(ops, NDCC_GET_TX_CARRIER_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_TX_EEDEFER => {
            netdev_control(ops, NDCC_GET_TX_WINDOW_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_TX_ECOLL => {
            netdev_control(ops, NDCC_GET_COLLISIONS, &mut result as *mut i32 as *mut c_void, 4);
        }
        GET_TX_EUNDERRUN => {
            netdev_control(ops, NDCC_GET_TX_FIFO_ER, &mut result as *mut i32 as *mut c_void, 4);
        }
        SET_LINK_MODE => {
            let mode = unsafe { *(args as *const i32) };
            let base_mode = mode & !DISABLE_PAUSE;
            let mut nego: i32 = 0x80 | 0x08 | 0x04 | 0x02 | 0x01;
            if base_mode != 0 {
                nego = match base_mode {
                    MODE_10M_HDX => 0x01,
                    MODE_10M_FDX => 0x02,
                    MODE_100M_HDX => 0x04,
                    MODE_100M_FDX => 0x08,
                    _ => nego,
                };
            }
            if mode & DISABLE_PAUSE == 0 {
                nego |= 0x40;
            }
            netdev_control(ops, NDCC_SET_NEGO_MODE, &mut nego as *mut i32 as *mut c_void, 4);
        }
        GET_STATUS => {
            let out = output as *mut EthStatus;
            netdev_control(ops, 0x8002_0000, &mut ret2 as *mut i32 as *mut c_void, 4);
            if ret2 & 0x08 != 0 {
                result = MODE_100M_FDX;
            }
            if ret2 & 0x04 != 0 {
                result = MODE_100M_HDX;
            }
            if ret2 & 0x02 != 0 {
                result = MODE_10M_FDX;
            }
            if ret2 & 0x01 != 0 {
                result = MODE_10M_HDX;
            }
            if ret2 & 0x40 == 0 {
                result |= DISABLE_PAUSE;
            }
            unsafe { (*out).link_mode = result as u8 };
            netdev_control(ops, NDCC_GET_LINK_STATUS, &mut ret2 as *mut i32 as *mut c_void, 4);
            result = if ret2 > 0 { 1 } else { 0 };
            unsafe { (*out).link_status = result as u8 };
            let mut v: i32 = 0;
            netdev_control(ops, NDCC_GET_RX_ERRORS, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_dropped = v as u32 };
            unsafe { (*out).stats.rx_error = 0 };
            netdev_control(ops, NDCC_GET_RX_OVER_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_overrun = v as u16 };
            netdev_control(ops, NDCC_GET_RX_LENGTH_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_badlen = v as u16 };
            netdev_control(ops, NDCC_GET_RX_CRC_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_badfcs = v as u16 };
            netdev_control(ops, NDCC_GET_RX_FRAME_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_badalign = v as u16 };
            netdev_control(ops, NDCC_GET_TX_ERRORS, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.tx_dropped = v as u32 };
            unsafe { (*out).stats.tx_error = 0 };
            netdev_control(ops, NDCC_GET_TX_CARRIER_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.tx_losscr = v as u16 };
            netdev_control(ops, NDCC_GET_TX_WINDOW_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.tx_edefer = v as u16 };
            netdev_control(ops, NDCC_GET_COLLISIONS, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.tx_coll = v as u16 };
            netdev_control(ops, NDCC_GET_TX_FIFO_ER, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.tx_underrun = v as u16 };
            netdev_control(ops, NDCC_GET_RX_DROPPED, &mut v as *mut i32 as *mut c_void, 4);
            unsafe { (*out).stats.rx_alloc_fail = v as u16 };
            result = 0;
        }
        _ => result = -1,
    }
    result
}

/// Copy a module name into the 4-byte NetIF name field
/// (upstream `strcpy` overflows into the following fields;
/// bounded deviation, see header docs).
#[inline(never)]
fn netif_name4(module_name: *const u8) -> [u8; 4] {
    let mut name = [0u8; 4];
    let mut i = 0usize;
    while i < 4 {
        let c = unsafe { *module_name.add(i) };
        name[i] = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
    name
}

/// `sceInetRegisterNetDevice` (netdev ordinal 4).
#[no_mangle]
pub extern "C" fn sceInetRegisterNetDevice(ops: *mut SceInetDevOps) -> i32 {
    if !netdev_ops().is_null() {
        return -1;
    }
    let mut device = NetManNetIf {
        name: netif_name4(unsafe { (*ops).module_name }),
        flags: 0,
        id: 0,
        init: netdev_adaptor_start,
        deinit: netdev_adaptor_stop,
        xmit: netdev_adaptor_xmit,
        ioctl: netdev_adaptor_ioctl,
        event_flag_id: 0,
    };
    if NetManRegisterNetIF(&mut device) >= 0 {
        unsafe { *core::ptr::addr_of_mut!(NETDEV_OPS) = ops };
    }
    if netdev_ops().is_null() {
        -1
    } else {
        0
    }
}

/// `sceInetUnregisterNetDevice` (5). Upstream does not clear
/// its `g_ops` here (preserved); the slot is matched on the
/// 4-byte name (see `netif_name4`).
#[no_mangle]
pub extern "C" fn sceInetUnregisterNetDevice(ops: *mut SceInetDevOps) -> i32 {
    if netdev_ops() != ops {
        return -1;
    }
    let want = netif_name4(unsafe { (*ops).module_name });
    unsafe {
        let d = inner();
        io_wait();
        let mut i = 0;
        while i < NETMAN_MAX_NETIF_COUNT {
            if (*d).netifs[i].flags & NETMAN_NETIF_IN_USE != 0
                && (*d).netifs[i].name == want
            {
                (*d).netifs[i].flags = 0;
                let deinit = (*d).netifs[i].deinit;
                deinit();
                DeleteEventFlag((*d).netifs[i].event_flag_id);
                update_netif_status();
                break;
            }
            i += 1;
        }
        io_signal();
    }
    0
}

/// `sceInetAllocMem` (6). Deviation: ps2sdk's `netdev.c`
/// stubs this to NULL, but drivers (an986) allocate their
/// private struct through it and the BIOS netman implements
/// it for real; allocate via `AllocSysMemory` here.
#[no_mangle]
pub extern "C" fn sceInetAllocMem(_ops: *mut SceInetDevOps, size: i32) -> *mut c_void {
    if size <= 0 {
        return core::ptr::null_mut();
    }
    prussia_iop_kernel::mem::alloc(size as usize) as *mut c_void
}

/// `sceInetFreeMem` (7). Deviation: see `sceInetAllocMem`.
#[no_mangle]
pub extern "C" fn sceInetFreeMem(_ops: *mut SceInetDevOps, ptr: *mut c_void) {
    if !ptr.is_null() {
        let _ = unsafe { prussia_iop_kernel::mem::free(ptr as *mut u8) };
    }
}

/// `sceInetPktEnQ` (8): hand the pbuf to the protocol stack.
#[no_mangle]
pub extern "C" fn sceInetPktEnQ(_que: *mut SceInetPktQ, pkt: *mut SceInetPkt) {
    let handle = unsafe { (*pkt).m_reserved1 };
    NetManNetProtStackEnQRxPacket(handle);
}

/// `sceInetPktDeQ` (9): next TX packet as a static pkt.
#[no_mangle]
pub extern "C" fn sceInetPktDeQ(_que: *mut SceInetPktQ) -> *mut SceInetPkt {
    let pkt = core::hint::black_box(core::ptr::addr_of_mut!(NETDEV_DEQ_PKT));
    unsafe {
        core::ptr::write_bytes(pkt, 0, 1);
        let mut data: *mut c_void = core::ptr::null_mut();
        let len = NetManTxPacketNext(&mut data);
        (*pkt).rp = data as *mut u8;
        (*pkt).wp = (data as *mut u8).wrapping_add(len as usize);
        if len != 0 {
            pkt
        } else {
            core::ptr::null_mut()
        }
    }
}

/// `sceInetRand` (10): upstream stub (always 0).
#[no_mangle]
pub extern "C" fn sceInetRand() -> u32 {
    0
}

/// `sceInetPrintf` (11): upstream stub (always 0).
#[no_mangle]
pub unsafe extern "C" fn sceInetPrintf(_fmt: *const u8, _: ...) -> i32 {
    0
}

/// `sceInetAllocPkt` (12): RX payload from the protocol stack.
#[no_mangle]
pub extern "C" fn sceInetAllocPkt(_ops: *mut SceInetDevOps, size: i32) -> *mut SceInetPkt {
    let pkt = core::hint::black_box(core::ptr::addr_of_mut!(NETDEV_ALLOC_PKT));
    unsafe {
        core::ptr::write_bytes(pkt, 0, 1);
        let mut payload: *mut c_void = core::ptr::null_mut();
        let pbuf = NetManNetProtStackAllocRxPacket(size as u32, &mut payload);
        (*pkt).wp = payload as *mut u8;
        // Deviation: ps2sdk's netdev.c leaves `rp` zeroed here,
        // but drivers (an986) index through `rp` assuming it
        // aliases the payload base; initialize it like `wp`.
        (*pkt).rp = payload as *mut u8;
        (*pkt).m_reserved1 = pbuf;
        if pbuf.is_null() {
            core::ptr::null_mut()
        } else {
            pkt
        }
    }
}

/// `sceInetFreePkt` (13).
#[no_mangle]
pub extern "C" fn sceInetFreePkt(_ops: *mut SceInetDevOps, _pkt: *mut SceInetPkt) {
    NetManTxPacketDeQ();
}

extern "C" {
    /// `netman` v3.1 export table (defined in asm below).
    static _exp_netman: IrxExportTable;
    /// `netdev` v1.1 export table (defined in asm below).
    static _exp_netdev: IrxExportTable;
}

#[inline(never)]
fn exp_netdev_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_netdev))
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_netman))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(exp_netdev_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        let sp = IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).io_sema = CreateSema(core::ptr::addr_of!(sp) as *const c_void);
        init_rpc_server();
        init_smap_glue();
        MODULE_RESIDENT_END
    }
}

// netman v3.1 export table (generated from upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_netman\n",
    "_exp_netman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0301\n",
    ".short 0\n",
    ".ascii \"netman\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word NetManRegisterNetworkStack\n",
    ".word NetManUnregisterNetworkStack\n",
    ".word NetManNetIFXmit\n",
    ".word NetManIoctl\n",
    ".word NetManNetProtStackAllocRxPacket\n",
    ".word NetManNetProtStackFreeRxPacket\n",
    ".word NetManNetProtStackEnQRxPacket\n",
    ".word NetManRegisterNetIF\n",
    ".word NetManUnregisterNetIF\n",
    ".word NetManToggleNetIFLinkState\n",
    ".word NetManGetGlobalNetIFLinkState\n",
    ".word NetManSetMainIF\n",
    ".word NetManQueryMainIF\n",
    ".word NetManSetLinkMode\n",
    ".word NetManTxPacketNext\n",
    ".word NetManTxPacketDeQ\n",
    ".word 0\n",
);

// netdev v1.1 export table (generated from upstream exports.tab:
// ordinals 0..3 dummy, sceInet* at 4..13, PPPoE dummies at 14..15).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_netdev\n",
    "_exp_netdev:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"netdev\\0\\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceInetRegisterNetDevice\n",
    ".word sceInetUnregisterNetDevice\n",
    ".word sceInetAllocMem\n",
    ".word sceInetFreeMem\n",
    ".word sceInetPktEnQ\n",
    ".word sceInetPktDeQ\n",
    ".word sceInetRand\n",
    ".word sceInetPrintf\n",
    ".word sceInetAllocPkt\n",
    ".word sceInetFreePkt\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);
